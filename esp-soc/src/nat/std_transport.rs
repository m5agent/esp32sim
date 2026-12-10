//! The native NAT transport, ordinary host sockets. Unrestricted connects use bounded workers.
//! Allowlisted connects use sockets owned by the emulator even before the handshake completes.
//! `--hostfwd` listeners, TCP and UDP, live here too: a browser has no sockets to listen on.

use std::collections::{HashMap, VecDeque};
use std::io::{self, ErrorKind, Read, Write};
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4, TcpListener, TcpStream, UdpSocket};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc::{channel, Receiver, TryRecvError};
use std::time::{Duration, Instant};
use super::transport::{Connect, FlowId, NatTransport};
use super::HostFwdSpec;

pub(super) const MAX_CONNECTS: usize = 8;
const MAX_HOSTFWD: usize = 8;
/// Datagrams one `--hostfwd udp:` sender may have waiting for the NAT; more are dropped, as a
/// full socket buffer drops them.
const UDP_QUEUE: usize = 16;
/// Datagrams read from a `--hostfwd udp:` port per `udp_accept`, so a flood cannot stall a poll;
/// the rest wait in the socket.
const UDP_READS: usize = 64;

// A permit belongs to the blocking connect worker, not its guest flow. Removing a flow with RST
// must not free a slot while connect_timeout is still running on the host.
static CONNECTING: AtomicUsize = AtomicUsize::new(0);
pub(super) struct ConnectPermit<'a>(&'a AtomicUsize);
impl<'a> ConnectPermit<'a> {
    pub(super) fn acquire(counter: &'a AtomicUsize) -> Option<Self> {
        counter.try_update(Ordering::Relaxed, Ordering::Relaxed, |n| (n < MAX_CONNECTS).then_some(n + 1)).ok().map(|_| Self(counter))
    }
}
impl Drop for ConnectPermit<'_> {
    fn drop(&mut self) { self.0.fetch_sub(1, Ordering::Relaxed); }
}

// Abortive close discards queued output and resets the host TCP connection.
#[cfg(any(target_os = "linux", target_os = "macos"))]
fn abortive_close(sock: &TcpStream) {
    use std::os::fd::AsRawFd;
    use std::ffi::{c_int, c_void};

    unsafe extern "C" {
        fn setsockopt(fd: c_int, level: c_int, name: c_int, value: *const c_void, len: u32) -> c_int;
    }
    #[cfg(target_os = "linux")]
    const OPTIONS: (c_int, c_int) = (1, 13); // SOL_SOCKET, SO_LINGER
    #[cfg(target_os = "macos")]
    const OPTIONS: (c_int, c_int) = (0xffff, 0x0080); // SOL_SOCKET, SO_LINGER
    let linger: [c_int; 2] = [1, 0];
    // SAFETY: Linux and Darwin define struct linger as two ints, copied by setsockopt.
    unsafe {
        setsockopt(sock.as_raw_fd(), OPTIONS.0, OPTIONS.1, linger.as_ptr().cast(), std::mem::size_of_val(&linger) as u32);
    }
}

#[cfg(not(any(target_os = "linux", target_os = "macos")))]
fn abortive_close(_sock: &TcpStream) {}

/// A nonblocking connection owned by the scheduler. Dropping its descriptor
/// also cancels the handshake, so revocation has no detached dial worker.
#[cfg(any(target_os = "linux", target_os = "macos"))]
fn start_allowlisted_connect(addr: SocketAddrV4) -> io::Result<TcpStream> {
    use std::ffi::{c_int, c_void};
    use std::os::fd::{AsRawFd, FromRawFd};

    unsafe extern "C" {
        fn socket(domain: c_int, kind: c_int, protocol: c_int) -> c_int;
        fn connect(fd: c_int, address: *const c_void, len: u32) -> c_int;
        fn fcntl(fd: c_int, cmd: c_int, ...) -> c_int;
    }
    const AF_INET: c_int = 2;
    const SOCK_STREAM: c_int = 1;
    const F_SETFD: c_int = 2;
    const FD_CLOEXEC: c_int = 1;
    #[cfg(target_os = "linux")]
    const EINPROGRESS: c_int = 115;
    #[cfg(target_os = "macos")]
    const EINPROGRESS: c_int = 36;

    // Linux uses a two-byte sin_family. Darwin uses sin_len and sin_family.
    #[repr(C, align(4))]
    struct InetAddress {
        family: [u8; 2],
        port: [u8; 2],
        host: [u8; 4],
        padding: [u8; 8],
    }
    #[cfg(target_os = "linux")]
    let family = (AF_INET as u16).to_ne_bytes();
    #[cfg(target_os = "macos")]
    let family = [16, AF_INET as u8];
    let address = InetAddress { family, port: addr.port().to_be_bytes(), host: addr.ip().octets(), padding: [0; 8] };

    // SAFETY: AF_INET/SOCK_STREAM creates an owned TCP descriptor on Linux and Darwin.
    let fd = unsafe { socket(AF_INET, SOCK_STREAM, 0) };
    if fd < 0 { return Err(io::Error::last_os_error()); }
    // SAFETY: fd was just created and is transferred to TcpStream exactly once.
    let stream = unsafe { TcpStream::from_raw_fd(fd) };
    // SAFETY: F_SETFD reads one c_int and the stream owns the descriptor.
    if unsafe { fcntl(stream.as_raw_fd(), F_SETFD, FD_CLOEXEC) } < 0 {
        return Err(io::Error::last_os_error());
    }
    stream.set_nonblocking(true)?;
    stream.set_nodelay(true)?;
    // SAFETY: address holds the initialized, 16-byte sockaddr_in for the target.
    if unsafe { connect(stream.as_raw_fd(), (&raw const address).cast(), std::mem::size_of_val(&address) as u32) } < 0 {
        let error = io::Error::last_os_error();
        if error.raw_os_error() != Some(EINPROGRESS) { return Err(error); }
    }
    Ok(stream)
}

#[cfg(not(any(target_os = "linux", target_os = "macos")))]
fn start_allowlisted_connect(_addr: SocketAddrV4) -> io::Result<TcpStream> {
    Err(ErrorKind::Unsupported.into())
}

fn connect(addr: SocketAddr) -> Option<Receiver<io::Result<TcpStream>>> {
    let permit = ConnectPermit::acquire(&CONNECTING)?;
    let (tx, rx) = channel();
    std::thread::Builder::new().name("nat-connect".into()).spawn(move || {
        let _permit = permit;
        let result = TcpStream::connect_timeout(&addr, std::time::Duration::from_secs(4))
            .and_then(|sock| { sock.set_nonblocking(true)?; sock.set_nodelay(true)?; Ok(sock) });
        let _ = tx.send(result);
    }).ok()?;
    Some(rx)
}

pub(super) enum StdTcp {
    Connecting(Receiver<io::Result<TcpStream>>),
    AllowlistedConnect(TcpStream, Instant),
    Connected(TcpStream),
    Failed(ErrorKind),
}

/// One `--hostfwd` listener and where its connections or datagrams go.
struct HostFwd {
    listener: Listener,
    guest_ip: [u8; 4],
    guest_port: u16,
}
enum Listener { Tcp(TcpListener), Udp(UdpSocket) }

/// A UDP flow: a socket connected to the guest's destination, or one sender at a `--hostfwd
/// udp:` port (`forwards[fwd]`) with the datagrams it sent that the NAT has not read yet.
enum StdUdp { Out(UdpSocket), In { fwd: usize, peer: SocketAddr, queue: VecDeque<Vec<u8>> } }

/// `NatTransport` over `std::net`: what `Nat::new` uses.
pub struct StdTransport {
    tcp: HashMap<FlowId, StdTcp>,
    udp: HashMap<FlowId, StdUdp>,
    forwards: Vec<HostFwd>,
    next: FlowId,
    resolver: [u8; 4],
    allowlisted: bool,
}

impl Default for StdTransport {
    fn default() -> Self { Self::new() }
}

impl StdTransport {
    pub fn new() -> Self { Self { tcp: HashMap::new(), udp: HashMap::new(), forwards: Vec::new(), next: 0, resolver: host_resolver(), allowlisted: false } }

    pub(super) fn allowlisted() -> Self { Self { allowlisted: true, ..Self::new() } }

    /// Bind one host TCP port; its connections reach the NAT through `tcp_accept`, which delivers
    /// each as a SYN to `spec.guest_ip:guest_port`. A UDP port's senders reach it through
    /// `udp_accept`, each a flow of its own.
    pub fn listen(&mut self, spec: &HostFwdSpec) -> io::Result<SocketAddr> {
        if self.forwards.len() >= MAX_HOSTFWD {
            return Err(io::Error::other("too many --hostfwd listeners"));
        }
        let (listener, bound) = if spec.udp {
            let sock = UdpSocket::bind(spec.bind)?;
            sock.set_nonblocking(true)?;
            let bound = sock.local_addr()?;
            (Listener::Udp(sock), bound)
        } else {
            let sock = TcpListener::bind(spec.bind)?;
            sock.set_nonblocking(true)?;
            let bound = sock.local_addr()?;
            (Listener::Tcp(sock), bound)
        };
        self.forwards.push(HostFwd { listener, guest_ip: spec.guest_ip, guest_port: spec.guest_port });
        Ok(bound)
    }

    /// Read what waits at the `--hostfwd udp:` ports into their senders' flows, starting a flow
    /// for a sender not seen yet (or no longer: the NAT closed its flow). Reading stops at `max`
    /// new senders; what is behind them stays in the socket.
    fn read_udp_forwards(&mut self, max: usize) -> Vec<(FlowId, [u8; 4], u16)> {
        let mut new = Vec::new();
        let mut buf = [0; 2048];
        for fwd in 0..self.forwards.len() {
            let Listener::Udp(sock) = &self.forwards[fwd].listener else { continue };
            for _ in 0..UDP_READS {
                if new.len() >= max { return new; }
                let (n, peer) = match sock.recv_from(&mut buf) {
                    Ok(got) => got,
                    Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                    // WouldBlock, or an ICMP error from an earlier reply: nothing more now
                    Err(_) => break,
                };
                let known = self.udp.iter_mut().find_map(|(_, f)| match f {
                    StdUdp::In { fwd: f_fwd, peer: f_peer, queue } if *f_fwd == fwd && *f_peer == peer => Some(queue),
                    _ => None,
                });
                if let Some(queue) = known {
                    if queue.len() < UDP_QUEUE { queue.push_back(buf[..n].to_vec()); }
                    continue;
                }
                self.next = self.next.wrapping_add(1);
                let id = self.next;
                self.udp.insert(id, StdUdp::In { fwd, peer, queue: VecDeque::from([buf[..n].to_vec()]) });
                let f = &self.forwards[fwd];
                new.push((id, f.guest_ip, f.guest_port));
            }
        }
        new
    }

    fn id(&mut self) -> FlowId {
        self.next = self.next.wrapping_add(1);
        self.next
    }

    /// A flow from a test's own socket or connect result.
    #[cfg(test)]
    pub(super) fn insert(&mut self, tcp: StdTcp) -> FlowId {
        let id = self.id();
        self.tcp.insert(id, tcp);
        id
    }

    fn stream(&mut self, id: FlowId) -> io::Result<&mut TcpStream> {
        match self.tcp.get_mut(&id) {
            Some(StdTcp::Connected(sock)) => Ok(sock),
            Some(StdTcp::Connecting(_) | StdTcp::AllowlistedConnect(..)) => Err(ErrorKind::WouldBlock.into()),
            _ => Err(ErrorKind::NotConnected.into()),
        }
    }

    fn socket(&self, id: FlowId) -> io::Result<&UdpSocket> {
        match self.udp.get(&id) { Some(StdUdp::Out(sock)) => Ok(sock), _ => Err(ErrorKind::NotConnected.into()) }
    }
}

impl NatTransport for StdTransport {
    fn tcp_connect(&mut self, dst: SocketAddrV4) -> Option<FlowId> {
        let flow = if self.allowlisted {
            match start_allowlisted_connect(dst) {
                Ok(sock) => StdTcp::AllowlistedConnect(sock, Instant::now() + Duration::from_secs(4)),
                Err(error) => StdTcp::Failed(error.kind()),
            }
        } else {
            StdTcp::Connecting(connect(SocketAddr::V4(dst))?)
        };
        let id = self.id();
        self.tcp.insert(id, flow);
        Some(id)
    }

    fn tcp_state(&mut self, id: FlowId) -> Connect {
        let Some(flow) = self.tcp.get_mut(&id) else { return Connect::Failed(ErrorKind::NotConnected) };
        if let StdTcp::Connecting(rx) = flow {
            let result = match rx.try_recv() {
                Ok(result) => result,
                Err(TryRecvError::Disconnected) => Err(ErrorKind::ConnectionAborted.into()),
                Err(TryRecvError::Empty) => return Connect::Pending,
            };
            *flow = match result { Ok(sock) => StdTcp::Connected(sock), Err(e) => StdTcp::Failed(e.kind()) };
        }
        if let StdTcp::AllowlistedConnect(socket, deadline) = flow {
            let failure = match socket.take_error() {
                Ok(None) if socket.peer_addr().is_ok() => None,
                Ok(None) if Instant::now() < *deadline => return Connect::Pending,
                Ok(None) => Some(ErrorKind::TimedOut),
                Ok(Some(error)) | Err(error) => Some(error.kind()),
            };
            let previous = std::mem::replace(flow, StdTcp::Failed(ErrorKind::NotConnected));
            if let StdTcp::AllowlistedConnect(socket, _) = previous {
                *flow = if let Some(kind) = failure {
                    abortive_close(&socket);
                    StdTcp::Failed(kind)
                } else {
                    StdTcp::Connected(socket)
                };
            }
        }
        match flow {
            StdTcp::Connecting(_) | StdTcp::AllowlistedConnect(..) => Connect::Pending,
            StdTcp::Connected(_) => Connect::Open,
            StdTcp::Failed(kind) => Connect::Failed(*kind),
        }
    }

    fn tcp_read(&mut self, id: FlowId, buf: &mut [u8]) -> io::Result<usize> { self.stream(id)?.read(buf) }
    fn tcp_write(&mut self, id: FlowId, data: &[u8]) -> io::Result<usize> { self.stream(id)?.write(data) }

    fn tcp_shutdown(&mut self, id: FlowId) {
        if let Ok(sock) = self.stream(id) { let _ = sock.shutdown(std::net::Shutdown::Write); }
    }

    fn tcp_close(&mut self, id: FlowId, abort: bool) {
        let flow = self.tcp.remove(&id);
        if let Some(StdTcp::Connected(socket) | StdTcp::AllowlistedConnect(socket, _)) = flow {
            if abort && self.allowlisted { abortive_close(&socket); }
        }
    }

    /// A connected socket, which accepts replies only from its peer.
    fn udp_open(&mut self, dst: SocketAddrV4) -> io::Result<FlowId> {
        let sock = UdpSocket::bind("0.0.0.0:0")?;
        sock.connect(dst)?;
        sock.set_nonblocking(true)?;
        let id = self.id();
        self.udp.insert(id, StdUdp::Out(sock));
        Ok(id)
    }

    /// An inbound flow answers its sender from the forwarded port, as the sender expects.
    fn udp_send(&mut self, id: FlowId, data: &[u8]) -> io::Result<usize> {
        if let Some(StdUdp::In { fwd, peer, .. }) = self.udp.get(&id) {
            let Some(Listener::Udp(sock)) = self.forwards.get(*fwd).map(|f| &f.listener) else { return Err(ErrorKind::NotConnected.into()) };
            return sock.send_to(data, *peer);
        }
        self.socket(id)?.send(data)
    }
    /// A datagram longer than `buf` is cut short, as `recv` on a socket cuts it.
    fn udp_recv(&mut self, id: FlowId, buf: &mut [u8]) -> io::Result<usize> {
        if let Some(StdUdp::In { queue, .. }) = self.udp.get_mut(&id) {
            let d = queue.pop_front().ok_or(ErrorKind::WouldBlock)?;
            let n = d.len().min(buf.len());
            buf[..n].copy_from_slice(&d[..n]);
            return Ok(n);
        }
        self.socket(id)?.recv(buf)
    }
    fn udp_close(&mut self, id: FlowId) { self.udp.remove(&id); }

    fn resolver(&self) -> [u8; 4] { self.resolver }

    fn tcp_accept(&mut self) -> Option<(FlowId, [u8; 4], u16)> {
        for i in 0..self.forwards.len() {
            loop {
                let fwd = &self.forwards[i];
                let Listener::Tcp(listener) = &fwd.listener else { break };
                match listener.accept() {
                    Ok((sock, _)) => {
                        if sock.set_nonblocking(true).is_err() || sock.set_nodelay(true).is_err() { continue; }
                        let (guest_ip, guest_port) = (fwd.guest_ip, fwd.guest_port);
                        let id = self.id();
                        self.tcp.insert(id, StdTcp::Connected(sock));
                        return Some((id, guest_ip, guest_port));
                    }
                    Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                    Err(_) => break,
                }
            }
        }
        None
    }

    fn udp_accept(&mut self, max: usize) -> Vec<(FlowId, [u8; 4], u16)> { self.read_udp_forwards(max) }
}

fn host_resolver() -> [u8; 4] {
    if let Ok(conf) = std::fs::read_to_string("/etc/resolv.conf") {
        for line in conf.lines() {
            if let Some(rest) = line.trim().strip_prefix("nameserver ") {
                if let Ok(a) = rest.trim().parse::<Ipv4Addr>() { return a.octets(); }
            }
        }
    }
    [1, 1, 1, 1]
}
