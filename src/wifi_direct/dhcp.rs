// The group's DHCP (RFC 2131): the owner's leases on its /24, as dimos-desktop's `wifi-direct host` answers them.
use std::net::Ipv4Addr;

const MAGIC: [u8; 4] = [99, 130, 83, 99];
pub const DISCOVER: u8 = 1;
pub const OFFER: u8 = 2;
pub const REQUEST: u8 = 3;
pub const ACK: u8 = 5;
pub const NAK: u8 = 6;
pub const RELEASE: u8 = 7;
const OPTION_MASK: u8 = 1;
const OPTION_ROUTER: u8 = 3;
const OPTION_REQUESTED: u8 = 50;
const OPTION_LEASE: u8 = 51;
const OPTION_TYPE: u8 = 53;
const OPTION_SERVER: u8 = 54;
const OPTION_END: u8 = 255;
/// RFC 2131's infinite lease: an address is the client's for as long as the host runs (it keeps them in memory).
pub const LEASE_SECS: u32 = u32::MAX;

/// A DHCP message: the fields this uses, and its options in order.
#[derive(Debug, Clone, PartialEq)]
pub struct Message {
    /// 1 = request (client to server), 2 = reply
    pub op: u8,
    pub xid: u32,
    pub flags: u16,
    pub ciaddr: Ipv4Addr,
    pub yiaddr: Ipv4Addr,
    pub siaddr: Ipv4Addr,
    pub chaddr: [u8; 6],
    pub options: Vec<(u8, Vec<u8>)>,
}

impl Message {
    pub fn option(&self, code: u8) -> Option<&[u8]> {
        self.options.iter().find(|(c, _)| *c == code).map(|(_, value)| value.as_slice())
    }

    pub fn kind(&self) -> Option<u8> {
        self.option(OPTION_TYPE).and_then(|value| value.first().copied())
    }

    fn address_option(&self, code: u8) -> Option<Ipv4Addr> {
        let value: [u8; 4] = self.option(code)?.try_into().ok()?;
        Some(Ipv4Addr::from(value))
    }

    pub fn server(&self) -> Option<Ipv4Addr> {
        self.address_option(OPTION_SERVER)
    }

    pub fn encode(&self) -> Vec<u8> {
        let mut out = vec![0u8; 236];
        out[0] = self.op;
        out[1] = 1; // ethernet
        out[2] = 6;
        out[4..8].copy_from_slice(&self.xid.to_be_bytes());
        out[10..12].copy_from_slice(&self.flags.to_be_bytes());
        out[12..16].copy_from_slice(&self.ciaddr.octets());
        out[16..20].copy_from_slice(&self.yiaddr.octets());
        out[20..24].copy_from_slice(&self.siaddr.octets());
        out[28..34].copy_from_slice(&self.chaddr);
        out.extend_from_slice(&MAGIC);
        for (code, value) in &self.options {
            out.push(*code);
            out.push(value.len() as u8);
            out.extend_from_slice(value);
        }
        out.push(OPTION_END);
        // some clients drop replies shorter than BOOTP's 300 bytes
        out.resize(out.len().max(300), 0);
        out
    }

    pub fn decode(bytes: &[u8]) -> Option<Message> {
        if bytes.len() < 240 || bytes[236..240] != MAGIC || bytes[1] != 1 || bytes[2] != 6 {
            return None;
        }
        let address = |at: usize| Ipv4Addr::new(bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]);
        let mut options = Vec::new();
        let mut at = 240;
        while at < bytes.len() {
            match bytes[at] {
                0 => at += 1,
                OPTION_END => break,
                code => {
                    let length = *bytes.get(at + 1)? as usize;
                    options.push((code, bytes.get(at + 2..at + 2 + length)?.to_vec()));
                    at += 2 + length;
                }
            }
        }
        Some(Message {
            op: bytes[0],
            xid: u32::from_be_bytes(bytes[4..8].try_into().ok()?),
            flags: u16::from_be_bytes(bytes[10..12].try_into().ok()?),
            ciaddr: address(12),
            yiaddr: address(16),
            siaddr: address(20),
            chaddr: bytes[28..34].try_into().ok()?,
            options,
        })
    }
}

/// A client's DISCOVER, and its REQUEST for what it was offered (no broadcast flag, as Android's): what the tests send.
pub fn discover(xid: u32, mac: [u8; 6]) -> Message {
    Message {
        op: 1,
        xid,
        flags: 0,
        ciaddr: Ipv4Addr::UNSPECIFIED,
        yiaddr: Ipv4Addr::UNSPECIFIED,
        siaddr: Ipv4Addr::UNSPECIFIED,
        chaddr: mac,
        options: vec![(OPTION_TYPE, vec![DISCOVER])],
    }
}

pub fn request(offer: &Message, mac: [u8; 6]) -> Message {
    let mut options = vec![(OPTION_TYPE, vec![REQUEST]), (OPTION_REQUESTED, offer.yiaddr.octets().to_vec())];
    if let Some(server) = offer.server() {
        options.push((OPTION_SERVER, server.octets().to_vec()));
    }
    Message { options, ..discover(offer.xid, mac) }
}

/// The group owner's leases: one address per client, kept for as long as the host runs.
pub struct Leases {
    server: Ipv4Addr,
    leases: Vec<([u8; 6], Ipv4Addr)>,
}

impl Leases {
    /// For a group owner at `server` on its /24.
    pub fn new(server: Ipv4Addr) -> Leases {
        Leases { server, leases: Vec::new() }
    }

    /// The reply to a client's message, if it gets one.
    pub fn reply(&mut self, message: &Message) -> Option<Message> {
        if message.op != 1 {
            return None;
        }
        let (kind, address) = match message.kind()? {
            DISCOVER => (OFFER, self.address_for(message.chaddr)?),
            REQUEST => {
                if message.server().is_some_and(|server| server != self.server) {
                    // it took another server's offer
                    return None;
                }
                let wanted = message.address_option(OPTION_REQUESTED).unwrap_or(message.ciaddr);
                match self.address_for(message.chaddr) {
                    Some(address) if address == wanted => (ACK, address),
                    _ => (NAK, Ipv4Addr::UNSPECIFIED),
                }
            }
            RELEASE => {
                self.leases.retain(|(mac, _)| *mac != message.chaddr);
                return None;
            }
            _ => return None,
        };
        let mut options = vec![(OPTION_TYPE, vec![kind]), (OPTION_SERVER, self.server.octets().to_vec())];
        if kind != NAK {
            options.push((OPTION_LEASE, LEASE_SECS.to_be_bytes().to_vec()));
            options.push((OPTION_MASK, vec![255, 255, 255, 0]));
            options.push((OPTION_ROUTER, self.server.octets().to_vec()));
        }
        Some(Message {
            op: 2,
            xid: message.xid,
            flags: message.flags,
            ciaddr: Ipv4Addr::UNSPECIFIED,
            yiaddr: address,
            siaddr: self.server,
            chaddr: message.chaddr,
            options,
        })
    }

    /// The client's address, or the lowest free one (none when all 253 are taken).
    fn address_for(&mut self, mac: [u8; 6]) -> Option<Ipv4Addr> {
        if let Some((_, address)) = self.leases.iter().find(|(m, _)| *m == mac) {
            return Some(*address);
        }
        let [a, b, c, own] = self.server.octets();
        let address = (1..=254u8)
            .filter(|host| *host != own)
            .map(|host| Ipv4Addr::new(a, b, c, host))
            .find(|address| !self.leases.iter().any(|(_, taken)| taken == address))?;
        self.leases.push((mac, address));
        Some(address)
    }
}

/// A UDP socket on `port` that only `interface` reaches, able to broadcast: DHCP's, before anyone has an address.
#[cfg(target_os = "linux")]
pub fn socket(interface: &str, port: u16) -> anyhow::Result<tokio::net::UdpSocket> {
    use std::os::fd::FromRawFd;
    let check = |result: libc::c_int, what: &str| {
        if result < 0 {
            anyhow::bail!("DHCP on {interface}: {what}: {}", std::io::Error::last_os_error());
        }
        Ok(result)
    };
    // SAFETY: a new socket, owned by the UdpSocket made from it below (or closed on an error)
    let fd = check(unsafe { libc::socket(libc::AF_INET, libc::SOCK_DGRAM | libc::SOCK_CLOEXEC, 0) }, "socket")?;
    let socket = unsafe { std::net::UdpSocket::from_raw_fd(fd) };
    let on: libc::c_int = 1;
    let set = |option: libc::c_int, value: *const libc::c_void, length: usize| {
        // SAFETY: `value` points at `length` readable bytes for the call
        unsafe { libc::setsockopt(fd, libc::SOL_SOCKET, option, value, length as libc::socklen_t) }
    };
    let int = std::mem::size_of::<libc::c_int>();
    check(set(libc::SO_BROADCAST, (&on as *const libc::c_int).cast(), int), "SO_BROADCAST")?;
    // another DHCP client or server (NetworkManager's on wlan0) may hold the port on its own interface
    check(set(libc::SO_REUSEADDR, (&on as *const libc::c_int).cast(), int), "SO_REUSEADDR")?;
    check(set(libc::SO_BINDTODEVICE, interface.as_ptr().cast(), interface.len()), "SO_BINDTODEVICE")?;
    let address = libc::sockaddr_in {
        sin_family: libc::AF_INET as libc::sa_family_t,
        sin_port: port.to_be(),
        sin_addr: libc::in_addr { s_addr: 0 },
        sin_zero: [0; 8],
    };
    // SAFETY: `address` is a sockaddr_in of the size given
    let bound = unsafe {
        libc::bind(
            fd,
            (&address as *const libc::sockaddr_in).cast(),
            std::mem::size_of_val(&address) as libc::socklen_t,
        )
    };
    check(bound, &format!("binding port {port}"))?;
    socket.set_nonblocking(true)?;
    Ok(tokio::net::UdpSocket::from_std(socket)?)
}

/// DHCP's port opened in firewalld (SteamOS's zones refuse ports under 1024) while this lives; none without firewalld.
pub struct FirewallOpening {
    zone: String,
    port: String,
}

impl FirewallOpening {
    pub fn open(interface: &str, port: u16) -> Option<FirewallOpening> {
        let ask = |args: &[&str]| {
            let output = std::process::Command::new("firewall-cmd").args(args).output().ok()?;
            output.status.success().then(|| String::from_utf8_lossy(&output.stdout).trim().to_string())
        };
        ask(&["--state"])?;
        let zone = ask(&[&format!("--get-zone-of-interface={interface}")]).or_else(|| ask(&["--get-default-zone"]))?;
        let port = format!("{port}/udp");
        ask(&[&format!("--zone={zone}"), &format!("--add-port={port}")])?;
        eprintln!("DHCP: opened {port} in firewalld's {zone} zone (runtime only)");
        Some(FirewallOpening { zone, port })
    }
}

impl Drop for FirewallOpening {
    fn drop(&mut self) {
        let _ = std::process::Command::new("firewall-cmd")
            .args([format!("--zone={}", self.zone), format!("--remove-port={}", self.port)])
            .output();
    }
}

/// Answers DHCP on the group's interface until the socket fails.
#[cfg(target_os = "linux")]
pub async fn serve(interface: &str, server: Ipv4Addr) -> anyhow::Result<()> {
    let socket = socket(interface, 67)?;
    let _opening = FirewallOpening::open(interface, 67);
    let mut leases = Leases::new(server);
    let mut buffer = vec![0u8; 1500];
    loop {
        let (length, _) = socket.recv_from(&mut buffer).await?;
        let Some(message) = Message::decode(&buffer[..length]) else { continue };
        if let Some(reply) = leases.reply(&message) {
            let mac = reply.chaddr.iter().map(|b| format!("{b:02x}")).collect::<Vec<_>>().join(":");
            eprintln!("DHCP: {} {} to {mac}", if reply.kind() == Some(NAK) { "NAK" } else { "lease" }, reply.yiaddr);
            socket.send_to(&reply.encode(), (destination(interface, &reply)?, 68)).await?;
        }
    }
}

/// RFC 2131 4.1: broadcast if asked (or a NAK), else unicast to the client's MAC (the Go S GO's broadcasts get lost).
#[cfg(target_os = "linux")]
fn destination(interface: &str, reply: &Message) -> anyhow::Result<Ipv4Addr> {
    if reply.flags & 0x8000 != 0 || reply.kind() == Some(NAK) {
        return Ok(Ipv4Addr::BROADCAST);
    }
    let mac = reply.chaddr.iter().map(|b| format!("{b:02x}")).collect::<Vec<_>>().join(":");
    let address = reply.yiaddr.to_string();
    // it can't answer ARP before it has the address
    let status = std::process::Command::new("ip")
        .args(["neigh", "replace", &address, "lladdr", &mac, "dev", interface, "nud", "reachable"])
        .status()?;
    if !status.success() {
        anyhow::bail!("ip neigh replace {address} lladdr {mac} failed");
    }
    Ok(reply.yiaddr)
}

#[cfg(test)]
mod tests {
    use super::*;

    const PHONE: [u8; 6] = [2, 0, 0, 0, 0, 1];
    const LAPTOP: [u8; 6] = [2, 0, 0, 0, 0, 2];
    const GO: Ipv4Addr = Ipv4Addr::new(192, 168, 49, 1);

    #[test]
    fn round_trip() {
        let message = request(
            &Message {
                yiaddr: Ipv4Addr::new(192, 168, 49, 2),
                options: vec![(OPTION_SERVER, vec![192, 168, 49, 1])],
                ..discover(7, PHONE)
            },
            PHONE,
        );
        let bytes = message.encode();
        assert!(bytes.len() >= 300);
        assert_eq!(Message::decode(&bytes), Some(message));
        assert_eq!(Message::decode(&bytes[..100]), None);
    }

    #[test]
    fn discover_request_ack() {
        let mut leases = Leases::new(GO);
        let offer = leases.reply(&Message::decode(&discover(9, PHONE).encode()).unwrap()).unwrap();
        assert_eq!((offer.kind(), offer.yiaddr, offer.xid), (Some(OFFER), Ipv4Addr::new(192, 168, 49, 2), 9));
        assert_eq!(offer.server(), Some(GO));
        assert_eq!(offer.option(OPTION_MASK), Some(&[255, 255, 255, 0][..]));
        let ack = leases.reply(&request(&offer, PHONE)).unwrap();
        assert_eq!((ack.kind(), ack.yiaddr), (Some(ACK), offer.yiaddr));
        // a second client gets the next address; the first keeps its own
        assert_eq!(leases.reply(&discover(10, LAPTOP)).unwrap().yiaddr, Ipv4Addr::new(192, 168, 49, 3));
        assert_eq!(leases.reply(&discover(11, PHONE)).unwrap().yiaddr, offer.yiaddr);
    }

    #[test]
    fn wrong_requests() {
        let mut leases = Leases::new(GO);
        let offer = leases.reply(&discover(1, PHONE)).unwrap();
        // asking for someone else's address
        let wrong = Message { yiaddr: Ipv4Addr::new(192, 168, 49, 9), ..offer.clone() };
        assert_eq!(leases.reply(&request(&wrong, PHONE)).unwrap().kind(), Some(NAK));
        // taking another server's offer: no answer
        let elsewhere = Message { options: vec![(OPTION_SERVER, vec![10, 0, 0, 1])], ..offer.clone() };
        assert_eq!(leases.reply(&request(&elsewhere, PHONE)), None);
        // a reply is never answered
        assert_eq!(leases.reply(&offer), None);
    }

    #[test]
    fn release_frees_the_address() {
        let mut leases = Leases::new(GO);
        leases.reply(&discover(1, PHONE)).unwrap();
        let release = Message { options: vec![(OPTION_TYPE, vec![RELEASE])], ..discover(2, PHONE) };
        assert_eq!(leases.reply(&release), None);
        assert_eq!(leases.reply(&discover(3, LAPTOP)).unwrap().yiaddr, Ipv4Addr::new(192, 168, 49, 2));
    }
}
