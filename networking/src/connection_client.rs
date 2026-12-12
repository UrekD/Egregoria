use crate::connections::{ConnectionsError, FramedTcpReceiver, THREAD_POLL};
use std::io::{Read, Write};
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4, TcpStream, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{channel, Receiver, RecvTimeoutError, Sender};
use std::sync::Arc;

pub struct ConnectionClient {
    udp_send: Sender<Vec<u8>>,
    udp_recv: Receiver<Vec<u8>>,

    tcp_conn: (FramedTcpReceiver, Receiver<Vec<u8>>, Sender<Vec<u8>>),
    disconnected: Arc<AtomicBool>,
    stopped: Arc<AtomicBool>,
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

        Self::start_process_threads(
            udp_sock,
            udp_recv,
            udp_send,
            tcp_stream,
            send_from_tcp,
            recv_from_tcp,
            disconnected.clone(),
            stopped.clone(),
        );

        Ok(Self {
            udp_send: udp_send_conn,
            udp_recv: udp_recv_conn,
            tcp_conn: (FramedTcpReceiver::new(), recv, send),
            disconnected,
            stopped,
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

        std::thread::spawn(move || {
            let mut buf = [0u8; 65536];
            let _ = stream_cpy.set_read_timeout(Some(THREAD_POLL));
            loop {
                if stopped.load(Ordering::SeqCst) {
                    break;
                }
                match stream_cpy.read(&mut buf) {
                    Ok(0) => {
                        // The peer closed the connection: an orderly disconnect,
                        // not a message. Notify once and let the writer stop.
                        log::info!("tcp peer closed the connection");
                        disconnected.store(true, Ordering::SeqCst);
                        break;
                    }
                    Ok(size) => {
                        let data = buf[..size].to_vec();
                        tcp_send.send(data).unwrap();
                    }
                    Err(e)
                        if matches!(
                            e.kind(),
                            std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                        ) => {}
                    Err(e) => {
                        log::error!("tcp recv error: {}", e);
                        disconnected.store(true, Ordering::SeqCst);
                        break;
                    }
                }
            }
        });

        std::thread::spawn(move || loop {
            match tcp_recv.recv_timeout(THREAD_POLL) {
                Ok(data) if !data.is_empty() => {
                    if tcp_stream.write_all(&(data.len() as u32).to_le_bytes()).is_err()
                        || tcp_stream.write_all(&data).is_err()
                    {
                        break;
                    }
                }
                Ok(_) => {}
                Err(RecvTimeoutError::Timeout) => {
                    if stopped_for_writer.load(Ordering::SeqCst) {
                        break;
                    }
                }
                Err(RecvTimeoutError::Disconnected) => break,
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
}
