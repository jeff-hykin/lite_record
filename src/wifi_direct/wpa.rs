// wpa_supplicant's control socket (wpa_cli's protocol): a datagram per command; an ATTACHed socket also gets events.
use anyhow::{bail, Context, Result};
use std::path::{Path, PathBuf};

/// Where NetworkManager's wpa_supplicant (`-O /run/wpa_supplicant`) puts its interfaces' sockets.
pub const SOCKETS: &str = "/run/wpa_supplicant";

pub struct Ctrl {
    socket: tokio::net::UnixDatagram,
    local: PathBuf,
}

impl Ctrl {
    pub fn open(server: &Path) -> Result<Ctrl> {
        static COUNT: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        let n = COUNT.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let local = std::env::temp_dir().join(format!("lite_record_wpa_{}_{n}", std::process::id()));
        let _ = std::fs::remove_file(&local);
        let socket = tokio::net::UnixDatagram::bind(&local).with_context(|| format!("binding {}", local.display()))?;
        socket.connect(server).with_context(|| format!("connecting to {}", server.display()))?;
        Ok(Ctrl { socket, local })
    }

    /// A socket that gets wpa_supplicant's events.
    pub async fn attach(server: &Path) -> Result<Ctrl> {
        let ctrl = Ctrl::open(server)?;
        ctrl.ok("ATTACH").await?;
        Ok(ctrl)
    }

    /// The reply to `command` (events that arrive first are skipped). wpa_cli gives up after 10 s, and so does this.
    pub async fn request(&self, command: &str) -> Result<String> {
        self.socket.send(command.as_bytes()).await?;
        let mut buffer = vec![0u8; 8192];
        loop {
            let length = tokio::time::timeout(std::time::Duration::from_secs(10), self.socket.recv(&mut buffer))
                .await
                .with_context(|| format!("wpa_supplicant didn't answer {command}"))??;
            let reply = String::from_utf8_lossy(&buffer[..length]).to_string();
            if !reply.starts_with('<') {
                return Ok(reply);
            }
        }
    }

    pub async fn ok(&self, command: &str) -> Result<()> {
        let reply = self.request(command).await?;
        if reply.trim() != "OK" {
            bail!("wpa_supplicant: {command} → {}", reply.trim());
        }
        Ok(())
    }

    /// The next event's text (without its `<level>`); an error once wpa_supplicant is gone.
    pub async fn event(&self) -> Result<String> {
        let mut buffer = vec![0u8; 8192];
        let length = self.socket.recv(&mut buffer).await?;
        let text = String::from_utf8_lossy(&buffer[..length]).to_string();
        Ok(text.split_once('>').filter(|_| text.starts_with('<')).map_or(text.clone(), |(_, rest)| rest.to_string()))
    }
}

impl Drop for Ctrl {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.local);
    }
}

/// The P2P device's socket (`p2p-dev-<wifi>`), when wpa_supplicant has one.
pub fn p2p_device() -> Option<PathBuf> {
    let entries = std::fs::read_dir(SOCKETS).ok()?;
    let mut found: Vec<PathBuf> = entries
        .flatten()
        .map(|entry| entry.path())
        .filter(|path| path.file_name().is_some_and(|name| name.to_string_lossy().starts_with("p2p-dev-")))
        .collect();
    found.sort();
    found.into_iter().next()
}

/// A wpa_supplicant string value: quoted, as set_network takes SSIDs and passphrases.
pub fn quoted(value: &str) -> String {
    format!("\"{value}\"")
}

/// `P2P-GROUP-STARTED p2p-wlan0-0 GO ssid="DIRECT-xy" freq=2437 ...`: the interface and frequency, for our SSID.
pub fn group_started(event: &str, ssid: &str) -> Option<(String, u32)> {
    let rest = event.strip_prefix("P2P-GROUP-STARTED ")?;
    let mut words = rest.split_whitespace();
    let interface = words.next()?.to_string();
    if !rest.contains(&format!("ssid=\"{ssid}\"")) {
        return None;
    }
    let freq = rest.split_whitespace().find_map(|word| word.strip_prefix("freq="))?.parse().ok()?;
    Some((interface, freq))
}

/// `LIST_NETWORKS`'s ids for `ssid`.
pub fn networks_named(list: &str, ssid: &str) -> Vec<String> {
    list.lines()
        .skip(1)
        .filter_map(|line| {
            let mut columns = line.split('\t');
            let id = columns.next()?;
            (columns.next()? == ssid).then(|| id.to_string())
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn events() {
        let started = r#"P2P-GROUP-STARTED p2p-wlan0-4 GO ssid="DIRECT-dm-test" freq=2437 go_dev_addr=c4:13:75:37:b7:39 [PERSISTENT]"#;
        assert_eq!(group_started(started, "DIRECT-dm-test"), Some(("p2p-wlan0-4".into(), 2437)));
        assert_eq!(group_started(started, "DIRECT-other"), None);
        assert_eq!(group_started("P2P-GROUP-REMOVED p2p-wlan0-4 GO reason=REQUESTED", "x"), None);
        let list = "network id / ssid / bssid / flags\n0\tDIRECT-dm-test\tany\t[DISABLED][P2P-PERSISTENT]\n1\tother\tany\t\n2\tDIRECT-dm-test\tc4:13:75:37:b7:39\t[DISABLED][P2P-PERSISTENT]\n";
        assert_eq!(networks_named(list, "DIRECT-dm-test"), ["0", "2"]);
    }
}
