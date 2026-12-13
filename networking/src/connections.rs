use std::collections::HashMap;
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpListener, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{channel, Receiver, RecvTimeoutError, Sender};
use std::sync::Arc;
use std::time::Duration;

/// How often the connection threads poll the stop flag while blocked on a
/// socket read or channel receive.
pub(crate) const THREAD_POLL: Duration = Duration::from_millis(250);

/// How long a single TCP write may block before it is interrupted, so a
/// stalled peer cannot keep a connection writer alive indefinitely.
pub(crate) const WRITE_POLL: Duration = Duration::from_secs(1);

pub struct Packet {
    pub addr: SocketAddr,
    pub data: Vec<u8>,
}

enum TcpConnEvent {
    New {
        addr: SocketAddr,
        recv: Receiver<Vec<u8>>,
        send: Sender<Vec<u8>>,
    },
    Killed {
        addr: SocketAddr,
    },
}

pub(crate) struct FramedTcpReceiver {
    last_frame_size: u32,
    buf: Vec<u8>,
}

#[allow(clippy::type_complexity)]
pub struct Connections {
    udp_send: Sender<Packet>,
    udp_recv: Receiver<Packet>,

    tcp_conn_events: Receiver<TcpConnEvent>,
    tcp_conns: HashMap<SocketAddr, (FramedTcpReceiver, Receiver<Vec<u8>>, Sender<Vec<u8>>)>,
    stopped: Arc<AtomicBool>,
}

#[derive(Debug)]
pub enum ConnectionsError {
    UdpBind(std::io::Error),
    TcpBind(std::io::Error),
}

impl Connections {
    pub fn new(addr: SocketAddr) -> Result<Self, ConnectionsError> {
        let udp_sock = UdpSocket::bind(addr).map_err(ConnectionsError::UdpBind)?;
        let (udp_send_conn, udp_recv) = channel();
        let (udp_send, udp_recv_conn) = channel();

        let (tcp_conn_events_send, tcp_conn_events_recv) = channel();

        let tcp_listener = TcpListener::bind(addr).map_err(ConnectionsError::TcpBind)?;

        let stopped = Arc::new(AtomicBool::new(false));

        Self::start_process_threads(
            udp_sock,
            udp_recv,
            udp_send,
            tcp_listener,
            tcp_conn_events_send,
            stopped.clone(),
        );

        Ok(Self {
            udp_send: udp_send_conn,
            udp_recv: udp_recv_conn,
            tcp_conn_events: tcp_conn_events_recv,
            tcp_conns: HashMap::new(),
            stopped,
        })
    }

    /// Stop every connection thread; dropping the last stream copy sends the
    /// FIN so peers see an orderly disconnect.
    pub fn stop(&self) {
        self.stopped.store(true, Ordering::SeqCst);
    }

    pub fn send_udp(&self, addr: SocketAddr, data: Vec<u8>) -> Option<()> {
        self.udp_send.send(Packet { addr, data }).ok()
    }

    pub fn recv_udp(&self) -> Option<Packet> {
        self.udp_recv.try_recv().ok()
    }

    pub fn send_tcp(&self, addr: SocketAddr, frame: Vec<u8>) -> Option<()> {
        if let Some((_, _, send)) = self.tcp_conns.get(&addr) {
            return send.send(frame).ok();
        }
        None
    }

    pub fn remove_tcp(&mut self, addr: SocketAddr) {
        self.tcp_conns.remove(&addr);
    }

    // returns new and deleted conns
    pub fn handle_tcp_conns(&mut self) -> (Vec<SocketAddr>, Vec<SocketAddr>) {
        let mut newconns = vec![];
        let mut deletedconns = vec![];
        for event in self.tcp_conn_events.try_iter() {
            match event {
                TcpConnEvent::New { send, recv, addr } => {
                    self.tcp_conns
                        .insert(addr, (FramedTcpReceiver::new(), recv, send));
                    newconns.push(addr);
                }
                TcpConnEvent::Killed { addr } => {
                    deletedconns.push(addr);
                    self.tcp_conns.remove(&addr);
                }
            }
        }
        (newconns, deletedconns)
    }

    pub fn recv_tcp(&mut self) -> Vec<Packet> {
        let mut packets = Vec::new();
        for (addr, (frame, recv, _)) in self.tcp_conns.iter_mut() {
            let Ok(v) = recv.try_recv() else { continue };

            frame.recv(&v, |d| {
                packets.push(Packet {
                    addr: *addr,
                    data: d,
                })
            });
        }
        packets
    }

    fn start_process_threads(
        udp_sock: UdpSocket,
        udp_recv: Receiver<Packet>,
        udp_send: Sender<Packet>,
        tcp: TcpListener,
        tcp_conn_events_send: Sender<TcpConnEvent>,
        stopped: Arc<AtomicBool>,
    ) {
        let udp_sock_cpy = udp_sock.try_clone().unwrap();
        std::thread::spawn(move || {
            while let Ok(Packet { addr, data }) = udp_recv.recv() {
                match udp_sock_cpy.send_to(&data, addr) {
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
                match udp_sock.recv_from(&mut buf) {
                    Ok((size, addr)) => {
                        let data = buf[..size].to_vec();
                        udp_send.send(Packet { addr, data }).unwrap();
                    }
                    Err(e) => {
                        log::error!("udp recv error: {}", e);
                    }
                }
            }
        });

        std::thread::spawn(move || loop {
            match tcp.accept() {
                Ok((mut stream, addr)) => {
                    let _ = stream.set_nodelay(true);

                    let (send_from_tcp, recv) = channel::<Vec<u8>>();
                    let (send, recv_from_tcp) = channel::<Vec<u8>>();

                    let mut stream_cpy = stream.try_clone().unwrap();
                    let send_cpy = tcp_conn_events_send.clone();
                    let stopped_read = stopped.clone();
                    let stopped_write = stopped.clone();
                    // An EOF shuts the whole connection down: the reader
                    // signals it and the writer stops on its next poll.
                    let shutdown = Arc::new(AtomicBool::new(false));
                    let shutdown_for_writer = shutdown.clone();
                    let send_for_writer = tcp_conn_events_send.clone();

                    // Register before spawning: a client that departs at once
                    // must never be reported dead before it was seen alive.
                    let _ = tcp_conn_events_send.send(TcpConnEvent::New { addr, recv, send });

                    std::thread::spawn(move || {
                        let mut buf = [0u8; 65536];
                        let _ = stream_cpy.set_read_timeout(Some(THREAD_POLL));
                        loop {
                            if stopped_read.load(Ordering::SeqCst)
                                || shutdown.load(Ordering::SeqCst)
                            {
                                break;
                            }
                            match stream_cpy.read(&mut buf) {
                                Ok(0) => {
                                    // The peer closed the connection: an orderly
                                    // disconnect, not a message. Report once and
                                    // let the writer stop.
                                    log::info!("tcp peer {addr} closed the connection");
                                    let _ = send_cpy.send(TcpConnEvent::Killed { addr });
                                    shutdown.store(true, Ordering::SeqCst);
                                    break;
                                }
                                Ok(size) => {
                                    let data = buf[..size].to_vec();
                                    // The owner may have removed this connection
                                    // (e.g. after a write timeout): its receiver
                                    // is gone, which reads as "shut down" — stop
                                    // quietly instead of panicking on the closed
                                    // channel.
                                    if send_from_tcp.send(data).is_err() {
                                        shutdown.store(true, Ordering::SeqCst);
                                        break;
                                    }
                                }
                                Err(e)
                                    if matches!(
                                        e.kind(),
                                        std::io::ErrorKind::WouldBlock
                                            | std::io::ErrorKind::TimedOut
                                    ) => {}
                                Err(e) => {
                                    log::error!("tcp recv error: {}", e);
                                    let _ = send_cpy.send(TcpConnEvent::Killed { addr });
                                    shutdown.store(true, Ordering::SeqCst);
                                    break;
                                }
                            }
                        }
                    });

                    std::thread::spawn(move || {
                        // A blocked write must not outlive the connection.
                        let _ = stream.set_write_timeout(Some(WRITE_POLL));
                        loop {
                            if stopped_write.load(Ordering::SeqCst)
                                || shutdown_for_writer.load(Ordering::SeqCst)
                            {
                                break;
                            }
                            match recv_from_tcp.recv_timeout(THREAD_POLL) {
                                Ok(data) if !data.is_empty() => {
                                    if stream
                                        .write_all(&(data.len() as u32).to_le_bytes())
                                        .is_err()
                                        || stream.write_all(&data).is_err()
                                    {
                                        // The peer is gone: report the connection
                                        // dead so the owner removes it instead of
                                        // trusting a silent writer exit, and shut
                                        // the reader down on its next poll.
                                        log::error!("tcp send to {addr} failed; reporting it dead");
                                        let _ = send_for_writer.send(TcpConnEvent::Killed { addr });
                                        shutdown_for_writer.store(true, Ordering::SeqCst);
                                        break;
                                    }
                                }
                                Ok(_) => {}
                                Err(RecvTimeoutError::Timeout) => {
                                    if stopped_write.load(Ordering::SeqCst)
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
                Err(e) => {
                    log::error!("tcp accept error: {}", e);
                }
            }
        });
    }
}

impl Drop for Connections {
    fn drop(&mut self) {
        // The connection threads hold stream copies; stopping them lets the
        // last copy drop and the peer observe an orderly disconnect.
        self.stop();
    }
}

impl FramedTcpReceiver {
    pub fn new() -> Self {
        Self {
            last_frame_size: 0,
            buf: Vec::with_capacity(65565),
        }
    }

    pub fn recv(&mut self, mut data: &[u8], mut frame_callback: impl FnMut(Vec<u8>)) {
        loop {
            if self.last_frame_size == 0 {
                if data.len() + self.buf.len() < 4 {
                    self.buf.extend(data);
                    return;
                }

                let mut size_bytes = [0u8; 4];
                let buf_len = self.buf.len();
                size_bytes[..buf_len].copy_from_slice(&self.buf);
                size_bytes[buf_len..4].copy_from_slice(&data[..4 - buf_len]);
                self.last_frame_size = u32::from_le_bytes(size_bytes);
                self.buf.clear();

                data = &data[4 - buf_len..];
            }

            let data_remaining = self.last_frame_size as usize - self.buf.len();
            if data.len() < data_remaining {
                self.buf.extend(data);
                return;
            }

            let mut frame = Vec::with_capacity(self.last_frame_size as usize);
            frame.extend(&self.buf);
            self.buf.clear();
            frame.extend(&data[..data_remaining]);
            data = &data[data_remaining..];
            self.last_frame_size = 0;
            frame_callback(frame);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn test_framed_tcp_receiver() {
        let mut receiver = FramedTcpReceiver::new();

        let mut data = vec![0u8; 1000];
        data[0..4].copy_from_slice(&996u32.to_le_bytes());
        data[4..].copy_from_slice(&vec![1u8; 996]);

        receiver.recv(&data, |d| assert_eq!(d, vec![1u8; 996]));
        receiver.recv(&[0u8; 0], |_| panic!("should not be called"));

        receiver = FramedTcpReceiver::new();

        let s = 5u32.to_le_bytes();
        receiver.recv(&s[..2], |_| panic!("should not be called"));
        receiver.recv(&s[2..], |_| panic!("should not be called"));
        receiver.recv(&[1u8; 3], |_| panic!("should not be called"));
        receiver.recv(&[2u8; 3], |d| assert_eq!(d, vec![1u8, 1u8, 1u8, 2u8, 2u8]));
        assert_eq!(receiver.buf, vec![2u8]);
        assert_eq!(receiver.last_frame_size, 0);

        receiver = FramedTcpReceiver::new();
        let mut i = 0;
        receiver.recv(&[3, 0, 0, 0, 1, 2, 3, 2, 0, 0, 0, 1, 5, 3, 0, 0, 0], |d| {
            if i == 0 {
                assert_eq!(d, vec![1, 2, 3])
            } else if i == 1 {
                assert_eq!(d, vec![1, 5])
            } else {
                panic!("should not be called");
            }
            i += 1;
        });
        assert_eq!(receiver.buf, vec![0u8; 0]);
        assert_eq!(receiver.last_frame_size, 3);
    }
    /// The server-side writer that times out because its peer never reads
    /// must report the connection dead (HOTFIX-B-f2 item 5): the owner only
    /// learns through `handle_tcp_conns`, and the old code's writer exited
    /// silently, leaving the connection listed as alive forever.
    #[test]
    fn server_writer_timeout_reports_the_connection_dead() {
        use std::net::{Ipv4Addr, SocketAddrV4, TcpStream};
        use std::time::Instant;

        let port = {
            let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
            listener.local_addr().unwrap().port()
        };
        let addr = SocketAddrV4::new(Ipv4Addr::LOCALHOST, port).into();
        let mut server = Connections::new(addr).unwrap();
        // Raw peer: connects and never reads, so the server's writer blocks
        // past the one-second write timeout.
        let peer = TcpStream::connect(addr).unwrap();

        let mut conn = None;
        let deadline = Instant::now() + Duration::from_secs(5);
        while conn.is_none() {
            let (new, _) = server.handle_tcp_conns();
            conn = new.into_iter().next();
            assert!(Instant::now() < deadline, "server did not accept the peer");
            std::thread::sleep(Duration::from_millis(10));
        }
        let conn = conn.unwrap();

        for _ in 0..32 {
            let _ = server.send_tcp(conn, vec![0u8; 1 << 20]);
        }
        let deadline = Instant::now() + Duration::from_secs(20);
        let mut deleted = false;
        while !deleted {
            let (_, gone) = server.handle_tcp_conns();
            deleted = gone.contains(&conn);
            assert!(
                Instant::now() < deadline,
                "server never reported the timed-out writer's connection"
            );
            std::thread::sleep(Duration::from_millis(10));
        }
        drop(peer);
    }

    /// HOTFIX-B-f3: when the owner removes a dead connection, its receiver
    /// is dropped. A reader that keeps running panics on the next
    /// `send(...).unwrap()`; the closed channel must read as "shut down"
    /// (and the writer's failure must signal the shared shutdown), so no
    /// panic may be recorded here even while the owner is retained.
    #[test]
    fn server_reader_survives_owner_removal_without_panicking() -> Result<(), String> {
        use std::net::{Ipv4Addr, SocketAddrV4, TcpStream};
        use std::sync::atomic::{AtomicUsize, Ordering};
        use std::time::Instant;

        static SEND_ERROR_PANICS: AtomicUsize = AtomicUsize::new(0);
        // Restore the default hook even if an assert below fails.
        struct RestorePanicHook(Option<Box<dyn Fn(&std::panic::PanicHookInfo<'_>) + Send + Sync>>);
        impl Drop for RestorePanicHook {
            fn drop(&mut self) {
                if let Some(hook) = self.0.take() {
                    std::panic::set_hook(hook);
                }
            }
        }
        let _restore = RestorePanicHook(Some(std::panic::take_hook()));
        std::panic::set_hook(Box::new(|info| {
            if info.payload_as_str().unwrap_or("").contains("SendError") {
                SEND_ERROR_PANICS.fetch_add(1, Ordering::SeqCst);
            }
        }));

        let port = {
            let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
            listener.local_addr().unwrap().port()
        };
        let addr = SocketAddrV4::new(Ipv4Addr::LOCALHOST, port).into();
        let mut server = Connections::new(addr).unwrap();
        // Raw peer: connects and never reads, so the server's writer blocks
        // past the one-second write timeout and reports the connection dead.
        let mut peer = TcpStream::connect(addr).unwrap();

        let mut conn = None;
        let deadline = Instant::now() + Duration::from_secs(5);
        while conn.is_none() {
            let (new, _) = server.handle_tcp_conns();
            conn = new.into_iter().next();
            assert!(Instant::now() < deadline, "server did not accept the peer");
            std::thread::sleep(Duration::from_millis(10));
        }
        let conn = conn.unwrap();

        for _ in 0..32 {
            let _ = server.send_tcp(conn, vec![0u8; 1 << 20]);
        }
        let deadline = Instant::now() + Duration::from_secs(20);
        let mut deleted = false;
        while !deleted {
            let (_, gone) = server.handle_tcp_conns();
            deleted = gone.contains(&conn);
            assert!(
                Instant::now() < deadline,
                "server never reported the timed-out writer's connection"
            );
            std::thread::sleep(Duration::from_millis(10));
        }
        // The owner removed the connection: its receivers are dropped while
        // the peer keeps talking. A live reader panics on the closed
        // channel; a reader that honours the writer's shutdown is already gone.
        for _ in 0..8 {
            let _ = peer.write_all(&[1, 2, 3, 4, 5, 6, 7, 8]);
            std::thread::sleep(Duration::from_millis(50));
        }
        std::thread::sleep(Duration::from_millis(600));

        let panics = SEND_ERROR_PANICS.load(Ordering::SeqCst);
        drop(peer);
        drop(server);
        // Return Err instead of asserting: a main-thread panic here runs
        // through this test's panic hook and (observed on the host) aborts
        // the process while a background reader panic unwinds.
        if panics != 0 {
            return Err(format!(
                "a reader panicked on the removed connection's closed channel ({panics}x)"
            ));
        }
        Ok(())
    }
}
