use crate::connections::{ConnectionsError, FramedTcpReceiver, THREAD_POLL, WRITE_POLL};
use std::io::{Read, Write};
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4, TcpStream, UdpSocket};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::mpsc::{channel, Receiver, RecvTimeoutError, Sender};
use std::sync::Arc;

/// Counts a connection thread as it exits so tests can verify that an EOF
/// shuts the connection down without waiting for the owner to drop.
struct ThreadExit(Arc<AtomicUsize>);

impl Drop for ThreadExit {
    fn drop(&mut self) {
        self.0.fetch_add(1, Ordering::SeqCst);
    }
}

pub struct ConnectionClient {
    udp_send: Sender<Vec<u8>>,
    udp_recv: Receiver<Vec<u8>>,

    tcp_conn: (FramedTcpReceiver, Receiver<Vec<u8>>, Sender<Vec<u8>>),
    disconnected: Arc<AtomicBool>,
    stopped: Arc<AtomicBool>,
    #[allow(dead_code)] // observed by the orderly-shutdown tests
    tcp_threads_exited: Arc<AtomicUsize>,
}

impl ConnectionClient {
    pub fn new(addr: SocketAddr) -> Result<Self, ConnectionsError> {
        let udp_sock = UdpSocket::bind(SocketAddr::V4(SocketAddrV4::new(Ipv4Addr::UNSPECIFIED, 0)))
            .map_err(ConnectionsError::UdpBind)?;

        let (udp_send_conn, udp_recv) = channel();
        let (udp_send, udp_recv_conn) = channel();

        udp_sock.connect(addr).map_err(ConnectionsError::UdpBind)?;

        let tcp_stream = TcpStream::connect(addr).map_err(ConnectionsError::TcpBind)?;

        let _ = tcp_stream.set_nodelay(true);

        let (send_from_tcp, recv) = channel::<Vec<u8>>();
        let (send, recv_from_tcp) = channel::<Vec<u8>>();

        let disconnected = Arc::new(AtomicBool::new(false));
        let stopped = Arc::new(AtomicBool::new(false));
        let tcp_threads_exited = Arc::new(AtomicUsize::new(0));

        Self::start_process_threads(
            udp_sock,
            udp_recv,
            udp_send,
            tcp_stream,
            send_from_tcp,
            recv_from_tcp,
            disconnected.clone(),
            stopped.clone(),
            tcp_threads_exited.clone(),
        );

        Ok(Self {
            udp_send: udp_send_conn,
            udp_recv: udp_recv_conn,
            tcp_conn: (FramedTcpReceiver::new(), recv, send),
            disconnected,
            stopped,
            tcp_threads_exited,
        })
    }

    /// Stop the connection threads; dropping the last stream copy sends the
    /// FIN so the peer sees an orderly disconnect.
    pub fn stop(&self) {
        self.stopped.store(true, Ordering::SeqCst);
    }

    pub fn is_disconnected(&self) -> bool {
        self.disconnected.load(Ordering::SeqCst)
    }

    /// True once both per-connection TCP threads have exited. An EOF must
    /// shut them down on its own — without waiting for the owner to drop.
    #[allow(dead_code)] // observed by the orderly-shutdown tests
    pub fn tcp_threads_exited(&self) -> bool {
        self.tcp_threads_exited.load(Ordering::SeqCst) >= 2
    }

    pub fn send_udp(&self, data: Vec<u8>) -> Option<()> {
        self.udp_send.send(data).ok()
    }

    pub fn recv_udp(&self) -> Option<Vec<u8>> {
        self.udp_recv.try_recv().ok()
    }

    pub fn send_tcp(&self, data: Vec<u8>) -> Option<()> {
        self.tcp_conn.2.send(data).ok()
    }

    pub fn recv_tcp(&mut self) -> Vec<Vec<u8>> {
        let mut packets = Vec::new();
        let Ok(v) = self.tcp_conn.1.try_recv() else {
            return packets;
        };

        self.tcp_conn.0.recv(&v, |d| {
            packets.push(d);
        });
        packets
    }

    fn start_process_threads(
        udp_sock: UdpSocket,
        udp_recv: Receiver<Vec<u8>>,
        udp_send: Sender<Vec<u8>>,
        mut tcp_stream: TcpStream,
        tcp_send: Sender<Vec<u8>>,
        tcp_recv: Receiver<Vec<u8>>,
        disconnected: Arc<AtomicBool>,
        stopped: Arc<AtomicBool>,
        tcp_threads_exited: Arc<AtomicUsize>,
    ) {
        let udp_sock_cpy = udp_sock.try_clone().unwrap();
        std::thread::spawn(move || {
            while let Ok(data) = udp_recv.recv() {
                match udp_sock_cpy.send(&data) {
                    Ok(_) => {}
                    Err(e) => {
                        log::error!("udp send error: {}", e);
                    }
                }
            }
        });

        std::thread::spawn(move || {
            let mut buf = [0u8; 65536];
            loop {
                match udp_sock.recv(&mut buf) {
                    Ok(size) => {
                        let data = buf[..size].to_vec();
                        udp_send.send(data).unwrap();
                    }
                    Err(e) => {
                        log::error!("udp recv error: {}", e);
                    }
                }
            }
        });

        let mut stream_cpy = tcp_stream.try_clone().unwrap();
        // Both threads poll the stop flag; each holds its own copy.
        let stopped_for_writer = stopped.clone();
        // An EOF shuts the whole connection down: the reader signals it and
        // the writer stops on its next poll, without waiting for the owner.
        let shutdown = Arc::new(AtomicBool::new(false));
        let shutdown_for_writer = shutdown.clone();
        let exited_for_reader = tcp_threads_exited.clone();
        let exited_for_writer = tcp_threads_exited;
        let disconnected_for_writer = disconnected.clone();

        std::thread::spawn(move || {
            let _exit = ThreadExit(exited_for_reader);
            let mut buf = [0u8; 65536];
            let _ = stream_cpy.set_read_timeout(Some(THREAD_POLL));
            loop {
                if stopped.load(Ordering::SeqCst) || shutdown.load(Ordering::SeqCst) {
                    break;
                }
                match stream_cpy.read(&mut buf) {
                    Ok(0) => {
                        // The peer closed the connection: an orderly disconnect,
                        // not a message. Notify once and let the writer stop.
                        log::info!("tcp peer closed the connection");
                        disconnected.store(true, Ordering::SeqCst);
                        shutdown.store(true, Ordering::SeqCst);
                        break;
                    }
                    Ok(size) => {
                        let data = buf[..size].to_vec();
                        // The owner dropping the connection drops its
                        // receiver; read that as "shut down" instead of
                        // panicking on the closed channel.
                        if tcp_send.send(data).is_err() {
                            break;
                        }
                    }
                    Err(e)
                        if matches!(
                            e.kind(),
                            std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                        ) => {}
                    Err(e) => {
                        log::error!("tcp recv error: {}", e);
                        disconnected.store(true, Ordering::SeqCst);
                        shutdown.store(true, Ordering::SeqCst);
                        break;
                    }
                }
            }
        });

        std::thread::spawn(move || {
            let _exit = ThreadExit(exited_for_writer);
            // A blocked write must not outlive the connection: the write
            // timeout interrupts it instead of ignoring the stop flags.
            let _ = tcp_stream.set_write_timeout(Some(WRITE_POLL));
            loop {
                if stopped_for_writer.load(Ordering::SeqCst)
                    || shutdown_for_writer.load(Ordering::SeqCst)
                {
                    break;
                }
                match tcp_recv.recv_timeout(THREAD_POLL) {
                    Ok(data) if !data.is_empty() => {
                        if tcp_stream
                            .write_all(&(data.len() as u32).to_le_bytes())
                            .is_err()
                            || tcp_stream.write_all(&data).is_err()
                        {
                            // The peer is gone: tell the owner so it stops
                            // trusting the connection instead of letting the
                            // writer exit silently, and shut the reader down
                            // on its next poll.
                            log::error!("tcp send failed; marking the connection dead");
                            disconnected_for_writer.store(true, Ordering::SeqCst);
                            shutdown_for_writer.store(true, Ordering::SeqCst);
                            break;
                        }
                    }
                    Ok(_) => {}
                    Err(RecvTimeoutError::Timeout) => {
                        if stopped_for_writer.load(Ordering::SeqCst)
                            || shutdown_for_writer.load(Ordering::SeqCst)
                        {
                            break;
                        }
                    }
                    Err(RecvTimeoutError::Disconnected) => break,
                }
            }
        });
    }
}

impl Drop for ConnectionClient {
    fn drop(&mut self) {
        // The connection threads hold the stream copies; stopping them lets
        // the last copy drop and the peer observe an orderly disconnect.
        self.stop();
    }
}

#[cfg(test)]
mod orderly_shutdown_tests {
    use super::ConnectionClient;
    use crate::connections::Connections;
    use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4, TcpListener};
    use std::time::{Duration, Instant};

    fn free_addr() -> SocketAddr {
        let port = TcpListener::bind((Ipv4Addr::LOCALHOST, 0))
            .unwrap()
            .local_addr()
            .unwrap()
            .port();
        SocketAddr::V4(SocketAddrV4::new(Ipv4Addr::LOCALHOST, port))
    }

    /// EOF must shut the whole connection down: with the owner retained,
    /// both per-connection TCP threads exit — the reader on the peer's FIN
    /// and the writer on the per-connection shutdown, not on owner drop.
    #[test]
    fn client_eof_stops_both_tcp_threads_with_owner_retained() {
        let addr = free_addr();
        let mut server = Connections::new(addr).unwrap();
        let client = ConnectionClient::new(addr).unwrap();

        let deadline = Instant::now() + Duration::from_secs(5);
        let mut accepted = false;
        while !accepted {
            let (newconns, _) = server.handle_tcp_conns();
            accepted = !newconns.is_empty();
            assert!(
                Instant::now() < deadline,
                "server did not accept the connection"
            );
            std::thread::sleep(Duration::from_millis(10));
        }

        drop(server);

        let deadline = Instant::now() + Duration::from_secs(5);
        while !client.is_disconnected() {
            assert!(
                Instant::now() < deadline,
                "client did not detect the orderly server shutdown"
            );
            std::thread::sleep(Duration::from_millis(10));
        }

        // The owner (`client`) is still alive here: the threads must have
        // exited on the EOF alone, without waiting for it to drop.
        let deadline = Instant::now() + Duration::from_secs(5);
        while !client.tcp_threads_exited() {
            assert!(
                Instant::now() < deadline,
                "a connection thread outlived the EOF with the owner retained"
            );
            std::thread::sleep(Duration::from_millis(10));
        }
    }

    /// A client that departs at once must never be reported dead before it
    /// was seen alive: `Killed` may only follow `New`, never precede it.
    #[test]
    fn server_never_reports_a_dead_conn_before_its_registration() {
        for _ in 0..50 {
            let addr = free_addr();
            let mut server = Connections::new(addr).unwrap();
            let client = ConnectionClient::new(addr).unwrap();
            drop(client); // depart before the accept loop can register it

            let mut seen_new: Option<SocketAddr> = None;
            let mut premature_death: Option<SocketAddr> = None;
            let mut resolved = false;
            let deadline = Instant::now() + Duration::from_secs(5);
            loop {
                let (newconns, deletedconns) = server.handle_tcp_conns();
                if seen_new.is_none() && !newconns.is_empty() {
                    // The server keys connections by peer address.
                    seen_new = newconns.into_iter().next();
                }
                for conn in &deletedconns {
                    match seen_new {
                        Some(seen) if &seen == conn => resolved = true,
                        _ => {
                            premature_death.get_or_insert(*conn);
                        }
                    };
                }
                if resolved || premature_death.is_some() || Instant::now() >= deadline {
                    break;
                }
                std::thread::sleep(Duration::from_millis(5));
            }
            assert!(
                premature_death.is_none(),
                "the server reported the connection {:?} dead before it registered it",
                premature_death.unwrap_or(addr)
            );
            assert!(resolved, "the server never resolved the connection");
        }
    }

    /// The server shuts down: the client must treat the TCP EOF as an
    /// orderly disconnect, notify once, and stop — not spin on endless
    /// empty frames forever.
    #[test]
    fn client_detects_orderly_server_shutdown() {
        let addr = free_addr();
        let mut server = Connections::new(addr).unwrap();
        let client = ConnectionClient::new(addr).unwrap();

        // Wait until the server actually accepted, so the connection owns
        // its own thread copies of the stream before the owner stops.
        let deadline = Instant::now() + Duration::from_secs(5);
        let mut accepted = false;
        while !accepted {
            let (newconns, _) = server.handle_tcp_conns();
            accepted = !newconns.is_empty();
            assert!(
                Instant::now() < deadline,
                "server did not accept the connection"
            );
            std::thread::sleep(Duration::from_millis(10));
        }

        drop(server);

        let deadline = Instant::now() + Duration::from_secs(5);
        while !client.is_disconnected() {
            assert!(
                Instant::now() < deadline,
                "client did not detect the orderly server shutdown"
            );
            std::thread::sleep(Duration::from_millis(10));
        }
    }

    /// The client leaves: the server must treat the TCP EOF as an orderly
    /// disconnect and report the connection removed — not spin on endless
    /// empty frames forever.
    #[test]
    fn server_detects_orderly_client_departure() {
        let addr = free_addr();
        let mut server = Connections::new(addr).unwrap();
        let client = ConnectionClient::new(addr).unwrap();

        let mut seen = None;
        let deadline = Instant::now() + Duration::from_secs(5);
        while seen.is_none() {
            let (newconns, _) = server.handle_tcp_conns();
            seen = newconns.into_iter().next();
            assert!(
                Instant::now() < deadline,
                "server did not accept the connection"
            );
            std::thread::sleep(Duration::from_millis(10));
        }

        drop(client);

        let deadline = Instant::now() + Duration::from_secs(5);
        let mut deleted = false;
        while !deleted {
            let (_, deletedconns) = server.handle_tcp_conns();
            deleted = deletedconns.contains(&seen.unwrap());
            assert!(
                Instant::now() < deadline,
                "server did not detect the orderly client departure"
            );
            std::thread::sleep(Duration::from_millis(10));
        }
    }

    /// A writer that times out because the peer never reads must not exit
    /// silently: the owner has to learn the connection is dead (HOTFIX-B-f2
    /// item 5). The old code broke out of the writer loop and left the
    /// owner believing it was still connected.
    #[test]
    fn client_writer_timeout_disconnects_the_owner() {
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        let addr = listener.local_addr().unwrap();
        // The peer accepts and never reads: the client's send buffer fills
        // and its writer blocks past the one-second write timeout.
        std::thread::spawn(move || {
            let (stream, _) = listener.accept().unwrap();
            std::thread::sleep(Duration::from_secs(60));
            drop(stream);
        });

        let client = ConnectionClient::new(addr).unwrap();
        for _ in 0..32 {
            client.send_tcp(vec![0u8; 1 << 20]);
        }
        let deadline = Instant::now() + Duration::from_secs(20);
        while !client.is_disconnected() {
            assert!(
                Instant::now() < deadline,
                "the writer timeout left the owner believing the connection was alive"
            );
            std::thread::sleep(Duration::from_millis(10));
        }

        // HOTFIX-B-f3: the writer failure must shut the reader down too.
        // With the owner retained, both per-connection threads have to exit
        // — the old code left the reader polling a dead connection forever.
        let deadline = Instant::now() + Duration::from_secs(5);
        while !client.tcp_threads_exited() {
            assert!(
                Instant::now() < deadline,
                "a connection thread outlived the writer failure with the owner retained"
            );
            std::thread::sleep(Duration::from_millis(10));
        }
    }
}
