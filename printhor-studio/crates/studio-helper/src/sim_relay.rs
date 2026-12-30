//! The relay of the browser simulator (the `wasm` board, `printhor-hwi_wasm`): a page cannot listen
//! on a socket, so the simulator running in Printhor Studio attaches its USB serial port to the
//! helper ([SIM_DEVICE_PATH], a WebSocket), and the helper offers it to the host programs:
//!
//! - **TCP and WebSocket on one port** ([DEFAULT_SIM_PORT], `--sim-port`): a client that opens with
//!   a WebSocket handshake (`GET`) gets a WebSocket (Universal G-code Sender `ws://127.0.0.1:8899`),
//!   any other one the raw bytes (Pronterface `127.0.0.1:8899`, UGS `tcp://127.0.0.1:8899`). A web
//!   page may only connect from an allowed origin (the studio's own)
//! - **a pseudo-terminal** (Linux, macOS): a serial device for the programs that only open those,
//!   with a link of a stable name to it. No socat needed
//!
//! What the simulator sends goes to every client; what any client sends goes to the simulator, as
//! it comes (one host at a time makes sense: the replies are not told apart). Without a simulator
//! attached the clients stay connected and what they send is dropped.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use axum::body::Bytes;
use axum::extract::State;
use axum::extract::ws::{Message, WebSocket, WebSocketUpgrade};
use axum::response::Response;
use axum::Json;
use futures_util::{SinkExt, StreamExt};
use studio_core::helper::SimRelayStatus;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{TcpListener, TcpStream};
use tokio::sync::{broadcast, mpsc, watch};
use tokio_tungstenite::tungstenite;

#[allow(unused_imports)]
use studio_core::helper::{DEFAULT_SIM_PORT, SIM_DEVICE_PATH};

use crate::Shared;
use crate::security::normalize_origin;

/// The output chunks kept for a slow client: past them it misses some
const BACKLOG: usize = 4096;
/// How long a client may take to open with a WebSocket handshake: a raw TCP one may say nothing
/// until it gets something (Pronterface sends `M105` at once)
const SNIFF: Duration = Duration::from_millis(300);

/// One per helper: the simulator attached and the clients
#[derive(Debug)]
pub struct Relay {
    /// The simulator attached: its id and where the bytes for its USB port go
    device: Mutex<Option<(u64, mpsc::UnboundedSender<Bytes>)>>,
    next_device: AtomicU64,
    /// What the USB port of the simulator sends, to every client
    output: broadcast::Sender<Bytes>,
    status: watch::Sender<SimRelayStatus>,
    /// The browser origins whose pages may connect as clients (the studio's)
    allowed_origins: Vec<String>,
}

impl Relay {
    pub fn new(allowed_origins: Vec<String>) -> Arc<Self> {
        Arc::new(Relay {
            device: Mutex::default(),
            next_device: AtomicU64::new(1),
            output: broadcast::channel(BACKLOG).0,
            status: watch::channel(SimRelayStatus::default()).0,
            allowed_origins,
        })
    }

    pub fn status(&self) -> SimRelayStatus {
        self.status.borrow().clone()
    }

    fn update(&self, f: impl FnOnce(&mut SimRelayStatus)) {
        self.status.send_modify(f);
    }

    fn device(&self) -> std::sync::MutexGuard<'_, Option<(u64, mpsc::UnboundedSender<Bytes>)>> {
        self.device.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// What a client sends, for the USB port of the simulator (dropped without one attached)
    fn to_device(&self, bytes: Bytes) {
        if let Some((_, tx)) = &*self.device() {
            let _ = tx.send(bytes);
        }
    }

    /// Listens for the host programs on `127.0.0.1:port` (`0`: not at all). Where it listens, or
    /// why not, goes to the status
    pub async fn listen(self: &Arc<Self>, port: u16) {
        if port == 0 {
            self.update(|s| s.listen_error = Some("disabled (--sim-port 0)".into()));
            return;
        }
        match TcpListener::bind(("127.0.0.1", port)).await {
            Ok(listener) => {
                self.update(|s| s.address = Some(format!("127.0.0.1:{port}")));
                let relay = self.clone();
                tokio::spawn(async move {
                    loop {
                        match listener.accept().await {
                            Ok((stream, _)) => {
                                tokio::spawn(serve_client(relay.clone(), stream));
                            }
                            Err(_) => tokio::time::sleep(Duration::from_millis(100)).await,
                        }
                    }
                });
            }
            Err(e) => self.update(|s| s.listen_error = Some(format!("cannot listen on 127.0.0.1:{port}: {e} (try --sim-port)"))),
        }
    }

    /// Opens the pseudo-terminal (see [pty]) and links `link` to its serial device
    #[cfg(unix)]
    pub fn open_pty(self: &Arc<Self>, link: Option<&std::path::Path>) -> Result<(), String> {
        let device = pty::open(self.clone())?;
        let linked = link.and_then(|link| {
            let _ = std::fs::remove_file(link);
            std::os::unix::fs::symlink(&device, link).ok().map(|_| link.display().to_string())
        });
        self.update(|s| {
            s.serial_device = Some(device);
            s.serial_link = linked;
        });
        Ok(())
    }
}

/// Counts a client while it is connected
struct ClientGuard(Arc<Relay>);

impl ClientGuard {
    fn new(relay: &Arc<Relay>) -> Self {
        relay.update(|s| s.clients += 1);
        ClientGuard(relay.clone())
    }
}

impl Drop for ClientGuard {
    fn drop(&mut self) {
        self.0.update(|s| s.clients = s.clients.saturating_sub(1));
    }
}

/// Whether a new client opens with a WebSocket handshake
async fn opens_websocket(stream: &TcpStream) -> bool {
    let deadline = tokio::time::Instant::now() + SNIFF;
    let mut head = [0u8; 4];
    loop {
        let peeked = tokio::time::timeout_at(deadline, stream.peek(&mut head)).await;
        match peeked {
            Ok(Ok(n)) if n >= head.len() => return &head == b"GET ",
            // Closed, or not the start of `GET `
            Ok(Ok(0)) | Ok(Err(_)) => return false,
            Ok(Ok(n)) if !b"GET ".starts_with(&head[..n]) => return false,
            // A part of it: wait for the rest
            Ok(Ok(_)) => tokio::time::sleep(Duration::from_millis(5)).await,
            Err(_) => return false,
        }
        if tokio::time::Instant::now() >= deadline {
            return false;
        }
    }
}

async fn serve_client(relay: Arc<Relay>, stream: TcpStream) {
    let _ = stream.set_nodelay(true);
    if opens_websocket(&stream).await {
        serve_websocket(relay, stream).await;
    } else {
        serve_tcp(relay, stream).await;
    }
}

async fn serve_tcp(relay: Arc<Relay>, stream: TcpStream) {
    let _client = ClientGuard::new(&relay);
    let mut output = relay.output.subscribe();
    let (mut reader, mut writer) = stream.into_split();
    let mut buffer = vec![0u8; 4096];
    loop {
        tokio::select! {
            read = reader.read(&mut buffer) => match read {
                Ok(0) | Err(_) => break,
                Ok(n) => relay.to_device(Bytes::copy_from_slice(&buffer[..n])),
            },
            sent = output.recv() => match sent {
                Ok(bytes) => {
                    if writer.write_all(&bytes).await.is_err() {
                        break;
                    }
                }
                Err(broadcast::error::RecvError::Lagged(_)) => {}
                Err(broadcast::error::RecvError::Closed) => break,
            },
        }
    }
}

/// The check of the WebSocket handshake: a page of another site may not drive the simulator
/// (programs send no `Origin`)
struct OriginCheck {
    allowed: Vec<String>,
}

impl tungstenite::handshake::server::Callback for OriginCheck {
    fn on_request(
        self,
        request: &tungstenite::handshake::server::Request,
        response: tungstenite::handshake::server::Response,
    ) -> Result<tungstenite::handshake::server::Response, tungstenite::handshake::server::ErrorResponse> {
        match request.headers().get("origin").and_then(|o| o.to_str().ok()).map(normalize_origin) {
            Some(origin) if !self.allowed.contains(&origin) => {
                let mut refused = tungstenite::handshake::server::ErrorResponse::new(Some(format!("origin {origin} not allowed")));
                *refused.status_mut() = tungstenite::http::StatusCode::FORBIDDEN;
                Err(refused)
            }
            _ => Ok(response),
        }
    }
}

async fn serve_websocket(relay: Arc<Relay>, stream: TcpStream) {
    let check = OriginCheck { allowed: relay.allowed_origins.clone() };
    let Ok(socket) = tokio_tungstenite::accept_hdr_async(stream, check).await else { return };
    let _client = ClientGuard::new(&relay);
    let mut output = relay.output.subscribe();
    let (mut sink, mut incoming) = socket.split();
    loop {
        tokio::select! {
            message = incoming.next() => match message {
                Some(Ok(tungstenite::Message::Text(text))) => relay.to_device(Bytes::copy_from_slice(text.as_bytes())),
                Some(Ok(tungstenite::Message::Binary(bytes))) => relay.to_device(bytes),
                Some(Ok(tungstenite::Message::Close(_))) | Some(Err(_)) | None => break,
                Some(Ok(_)) => {}
            },
            sent = output.recv() => match sent {
                Ok(bytes) => {
                    // Text frames (the output is ASCII): what most clients expect
                    let message = match std::str::from_utf8(&bytes) {
                        Ok(text) => tungstenite::Message::text(text),
                        Err(_) => tungstenite::Message::binary(bytes),
                    };
                    if sink.send(message).await.is_err() {
                        break;
                    }
                }
                Err(broadcast::error::RecvError::Lagged(_)) => {}
                Err(broadcast::error::RecvError::Closed) => break,
            },
        }
    }
}

/// `GET /api/sim`: where the host programs reach the simulator
pub async fn status(State(state): State<Shared>) -> Json<SimRelayStatus> {
    Json(state.relay.status())
}

/// `GET` [SIM_DEVICE_PATH]: the simulator of the studio attaches its USB serial port. A newer one
/// takes the place of the older
pub async fn device(State(state): State<Shared>, upgrade: WebSocketUpgrade) -> Response {
    let relay = state.relay.clone();
    upgrade.on_upgrade(move |socket| attach(relay, socket))
}

async fn attach(relay: Arc<Relay>, socket: WebSocket) {
    let (tx, mut to_device) = mpsc::unbounded_channel();
    let id = relay.next_device.fetch_add(1, Ordering::Relaxed);
    // The one attached before sees its channel closed, and leaves
    *relay.device() = Some((id, tx));
    relay.update(|s| s.attached = true);
    let mut status = relay.status.subscribe();
    status.mark_changed();
    let (mut sink, mut incoming) = socket.split();
    loop {
        tokio::select! {
            message = incoming.next() => match message {
                Some(Ok(Message::Binary(bytes))) => {
                    let _ = relay.output.send(bytes);
                }
                Some(Ok(Message::Close(_))) | Some(Err(_)) | None => break,
                Some(Ok(_)) => {}
            },
            bytes = to_device.recv() => match bytes {
                Some(bytes) => {
                    if sink.send(Message::Binary(bytes)).await.is_err() {
                        break;
                    }
                }
                None => break,
            },
            changed = status.changed() => {
                if changed.is_err() {
                    break;
                }
                let json = serde_json::to_string(&*status.borrow_and_update()).unwrap_or_default();
                if sink.send(Message::Text(json.into())).await.is_err() {
                    break;
                }
            }
        }
    }
    let mut device = relay.device();
    if device.as_ref().is_some_and(|(attached, _)| *attached == id) {
        *device = None;
        drop(device);
        relay.update(|s| s.attached = false);
    }
}

/// The pseudo-terminal: its master side is the simulator's end, its serial device (the slave side)
/// the program's. Raw (no echo, no line editing): a program sees the bytes as a serial port gives
/// them. The helper keeps the serial device open itself, so that the master side never hangs up
/// between programs; while no program reads, the output of the simulator is dropped
#[cfg(unix)]
mod pty {
    use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
    use std::sync::Arc;

    use axum::body::Bytes;
    use tokio::io::unix::AsyncFd;
    use tokio::sync::broadcast;

    use super::Relay;

    fn last_error(what: &str) -> String {
        format!("{what}: {}", std::io::Error::last_os_error())
    }

    /// Opens it and starts relaying: its serial device
    pub fn open(relay: Arc<Relay>) -> Result<String, String> {
        let (mut master, mut slave) = (-1, -1);
        // SAFETY: openpty writes the two descriptors; the name, the settings and the window size
        // are optional (null)
        let opened = unsafe {
            libc::openpty(&mut master, &mut slave, std::ptr::null_mut(), std::ptr::null_mut(), std::ptr::null_mut())
        };
        if opened != 0 {
            return Err(last_error("openpty"));
        }
        // SAFETY: two descriptors just opened, owned from here on
        let (master, slave) = unsafe { (OwnedFd::from_raw_fd(master), OwnedFd::from_raw_fd(slave)) };
        // SAFETY: a termios is plain data, filled by tcgetattr
        let mut settings: libc::termios = unsafe { std::mem::zeroed() };
        // SAFETY: a valid descriptor and a termios to fill
        if unsafe { libc::tcgetattr(slave.as_raw_fd(), &mut settings) } != 0 {
            return Err(last_error("tcgetattr"));
        }
        // SAFETY: the termios just read
        unsafe { libc::cfmakeraw(&mut settings) };
        // SAFETY: a valid descriptor and settings
        if unsafe { libc::tcsetattr(slave.as_raw_fd(), libc::TCSANOW, &settings) } != 0 {
            return Err(last_error("tcsetattr"));
        }
        let mut name = [0 as libc::c_char; 256];
        // SAFETY: the buffer and its length
        if unsafe { libc::ttyname_r(slave.as_raw_fd(), name.as_mut_ptr(), name.len()) } != 0 {
            return Err(last_error("ttyname_r"));
        }
        // SAFETY: ttyname_r wrote a NUL-terminated name into the buffer
        let device = unsafe { std::ffi::CStr::from_ptr(name.as_ptr()) }.to_string_lossy().into_owned();
        // SAFETY: a valid descriptor; its flags with O_NONBLOCK added
        let nonblocking = unsafe {
            let flags = libc::fcntl(master.as_raw_fd(), libc::F_GETFL);
            flags >= 0 && libc::fcntl(master.as_raw_fd(), libc::F_SETFL, flags | libc::O_NONBLOCK) == 0
        };
        if !nonblocking {
            return Err(last_error("fcntl"));
        }
        // SAFETY: an OwnedFd: its descriptor stays open, the same one, until the AsyncFd drops it
        let master = unsafe { AsyncFd::register(master) }.map_err(|e| format!("the pseudo-terminal: {e}"))?;
        tokio::spawn(run(relay, master, slave));
        Ok(device)
    }

    async fn run(relay: Arc<Relay>, master: AsyncFd<OwnedFd>, slave: OwnedFd) {
        let mut output = relay.output.subscribe();
        let mut buffer = [0u8; 4096];
        loop {
            tokio::select! {
                ready = master.readable() => {
                    let Ok(mut guard) = ready else { break };
                    let read = guard.try_io(|fd| {
                        // SAFETY: a valid descriptor and the buffer with its length
                        let n = unsafe { libc::read(fd.as_raw_fd(), buffer.as_mut_ptr().cast(), buffer.len()) };
                        if n < 0 { Err(std::io::Error::last_os_error()) } else { Ok(n as usize) }
                    });
                    match read {
                        Ok(Ok(0)) => tokio::time::sleep(std::time::Duration::from_millis(50)).await,
                        Ok(Ok(n)) => relay.to_device(Bytes::copy_from_slice(&buffer[..n])),
                        // EIO: no program at the other side (Linux): wait for one
                        Ok(Err(e)) if e.raw_os_error() == Some(libc::EIO) => {
                            tokio::time::sleep(std::time::Duration::from_millis(200)).await
                        }
                        Ok(Err(_)) => break,
                        Err(_would_block) => {}
                    }
                }
                sent = output.recv() => match sent {
                    Ok(bytes) => write(&master, &slave, &bytes),
                    Err(broadcast::error::RecvError::Lagged(_)) => {}
                    Err(broadcast::error::RecvError::Closed) => break,
                },
            }
        }
    }

    /// Writes without waiting: when the serial device is full (no program reads it), what it holds
    /// is stale: dropped, and the bytes written again
    fn write(master: &AsyncFd<OwnedFd>, slave: &OwnedFd, bytes: &[u8]) {
        let fd = master.get_ref().as_raw_fd();
        let mut rest = bytes;
        let mut flushed = false;
        while !rest.is_empty() {
            // SAFETY: a valid descriptor and the bytes with their length
            let n = unsafe { libc::write(fd, rest.as_ptr().cast(), rest.len()) };
            if n > 0 {
                rest = &rest[n as usize..];
            } else if !flushed {
                // SAFETY: a valid descriptor
                unsafe { libc::tcflush(slave.as_raw_fd(), libc::TCIFLUSH) };
                flushed = true;
            } else {
                break;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn relays_tcp_clients() {
        let relay = Relay::new(vec!["http://127.0.0.1:8080".into()]);
        let listener = TcpListener::bind(("127.0.0.1", 0)).await.unwrap();
        let port = listener.local_addr().unwrap().port();
        drop(listener);
        relay.listen(port).await;
        assert_eq!(relay.status().address, Some(format!("127.0.0.1:{port}")));
        // A simulator attached: what the clients send reaches it
        let (tx, mut to_device) = mpsc::unbounded_channel();
        *relay.device() = Some((1, tx));
        let mut client = TcpStream::connect(("127.0.0.1", port)).await.unwrap();
        client.write_all(b"M105\n").await.unwrap();
        let got = tokio::time::timeout(Duration::from_secs(2), to_device.recv()).await.unwrap().unwrap();
        assert_eq!(&got[..], b"M105\n");
        assert_eq!(relay.status().clients, 1);
        // ... and what it sends reaches them
        relay.output.send(Bytes::from_static(b"ok T:25.0\n")).unwrap();
        let mut reply = [0u8; 10];
        tokio::time::timeout(Duration::from_secs(2), client.read_exact(&mut reply)).await.unwrap().unwrap();
        assert_eq!(&reply, b"ok T:25.0\n");
        drop(client);
        tokio::time::sleep(Duration::from_millis(100)).await;
        assert_eq!(relay.status().clients, 0);
    }

    #[tokio::test]
    async fn refuses_other_sites() {
        let relay = Relay::new(vec!["http://127.0.0.1:8080".into()]);
        let listener = TcpListener::bind(("127.0.0.1", 0)).await.unwrap();
        let port = listener.local_addr().unwrap().port();
        drop(listener);
        relay.listen(port).await;
        let url = format!("ws://127.0.0.1:{port}/");
        // A program (no origin), and the studio
        assert!(tokio_tungstenite::connect_async(&url).await.is_ok());
        let mut request = tungstenite::client::IntoClientRequest::into_client_request(url.as_str()).unwrap();
        request.headers_mut().insert("origin", "http://127.0.0.1:8080".parse().unwrap());
        assert!(tokio_tungstenite::connect_async(request).await.is_ok());
        // Another site
        let mut request = tungstenite::client::IntoClientRequest::into_client_request(url.as_str()).unwrap();
        request.headers_mut().insert("origin", "https://example.org".parse().unwrap());
        assert!(tokio_tungstenite::connect_async(request).await.is_err());
    }

    #[cfg(unix)]
    #[tokio::test]
    async fn pseudo_terminal() {
        let relay = Relay::new(Vec::new());
        relay.open_pty(None).unwrap();
        let device = relay.status().serial_device.unwrap();
        let (tx, mut to_device) = mpsc::unbounded_channel();
        *relay.device() = Some((1, tx));
        let mut port = tokio::fs::OpenOptions::new().read(true).write(true).open(&device).await.unwrap();
        port.write_all(b"G28\n").await.unwrap();
        let got = tokio::time::timeout(Duration::from_secs(2), to_device.recv()).await.unwrap().unwrap();
        assert_eq!(&got[..], b"G28\n");
        relay.output.send(Bytes::from_static(b"ok\n")).unwrap();
        let mut reply = [0u8; 3];
        tokio::time::timeout(Duration::from_secs(2), port.read_exact(&mut reply)).await.unwrap().unwrap();
        assert_eq!(&reply, b"ok\n");
    }
}
