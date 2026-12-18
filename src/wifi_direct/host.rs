// `wifi_direct host` (root): a persistent wpa_supplicant group with DHCP, kept up, written to HOST_STATE_FILE.
use super::{dhcp, wpa, State, GO_ADDRESS, HOST_STATE_FILE};
use anyhow::{bail, Context, Result};
use std::net::Ipv4Addr;
use std::path::Path;

/// Hosts the group until SIGTERM; the passphrase is the one `wifi_direct setup` kept beside `settings_file`.
pub async fn run(settings_file: &Path) -> Result<()> {
    let file = super::passphrase_file(settings_file);
    let Some(passphrase) = super::read_passphrase(&file)? else {
        bail!("no Wi-Fi Direct passphrase in {}: run `lite_record wifi-direct setup`", file.display());
    };
    let ssid = super::ssid(&crate::handshake::name(), &crate::handshake::machine_id());
    // the state file holds the passphrase, so it is readable by the passphrase file's owner (the recorder's user) only
    let owner = owner_of(&file)?;
    let group = Group { ssid, passphrase, owner };
    let mut stop = shutdown_signal()?;
    loop {
        let Some(socket) = wpa::p2p_device() else {
            eprintln!("Wi-Fi Direct: wpa_supplicant has no P2P device ({}/p2p-dev-*); waiting for one", wpa::SOCKETS);
            tokio::select! {
                result = appears(Path::new(wpa::SOCKETS), || wpa::p2p_device().is_some()) => result?,
                _ = stop.recv() => return Ok(()),
            }
            continue;
        };
        match group.host(&socket, &mut stop).await {
            Ok(Ended::Stopped) => return Ok(()),
            Ok(Ended::GroupGone) => eprintln!("Wi-Fi Direct: the group went away; starting it again"),
            // wpa_supplicant went away, or refused: the service restarts this (Restart=on-failure)
            Err(error) => return Err(error),
        }
    }
}

struct Group {
    ssid: String,
    passphrase: String,
    /// Who may read the state file (it holds the passphrase).
    owner: (u32, u32),
}

enum Ended {
    Stopped,
    GroupGone,
}

impl Group {
    async fn host(&self, socket: &Path, stop: &mut tokio::sync::mpsc::UnboundedReceiver<()>) -> Result<Ended> {
        let ctrl = wpa::Ctrl::open(socket)?;
        let events = wpa::Ctrl::attach(socket).await?;
        // a group and network left by a run that didn't stop cleanly
        if let Some(old) = super::read_state(Path::new(HOST_STATE_FILE)) {
            let _ = ctrl.request(&format!("P2P_GROUP_REMOVE {}", old.interface)).await;
        }
        for id in wpa::networks_named(&ctrl.request("LIST_NETWORKS").await?, &self.ssid) {
            ctrl.ok(&format!("REMOVE_NETWORK {id}")).await?;
        }
        let id = ctrl.request("ADD_NETWORK").await?.trim().to_string();
        let settings = [
            ("ssid", wpa::quoted(&self.ssid)),
            ("psk", wpa::quoted(&self.passphrase)),
            // a persistent P2P group owner
            ("mode", "3".into()),
            ("disabled", "2".into()),
            ("key_mgmt", "WPA-PSK".into()),
            ("proto", "RSN".into()),
            ("pairwise", "CCMP".into()),
        ];
        for (key, value) in settings {
            ctrl.ok(&format!("SET_NETWORK {id} {key} {value}")).await?;
        }
        // wpa_supplicant picks the channel
        ctrl.ok(&format!("P2P_GROUP_ADD persistent={id}")).await?;
        let (interface, freq) = loop {
            let event = tokio::time::timeout(std::time::Duration::from_secs(30), events.event())
                .await
                .context("wpa_supplicant started no group in 30 s")??;
            if let Some(started) = wpa::group_started(&event, &self.ssid) {
                break started;
            }
        };
        let result = self.serve(&events, &interface, freq, stop).await;
        let _ = std::fs::remove_file(HOST_STATE_FILE);
        if matches!(result, Ok(Ended::Stopped)) {
            let _ = ctrl.request(&format!("P2P_GROUP_REMOVE {interface}")).await;
            // ours, and the copy wpa_supplicant keeps of the persistent group
            for id in wpa::networks_named(&ctrl.request("LIST_NETWORKS").await.unwrap_or_default(), &self.ssid) {
                let _ = ctrl.request(&format!("REMOVE_NETWORK {id}")).await;
            }
            eprintln!("Wi-Fi Direct: stopped {}", self.ssid);
        }
        result
    }

    async fn serve(
        &self,
        events: &wpa::Ctrl,
        interface: &str,
        freq: u32,
        stop: &mut tokio::sync::mpsc::UnboundedReceiver<()>,
    ) -> Result<Ended> {
        let address = Ipv4Addr::from(GO_ADDRESS);
        command("ip", &["addr", "replace", &format!("{address}/24"), "dev", interface])?;
        command("ip", &["link", "set", interface, "up"])?;
        let state = State {
            ssid: self.ssid.clone(),
            passphrase: self.passphrase.clone(),
            freq,
            ip: address.to_string(),
            interface: interface.to_string(),
        };
        write_state(&state, self.owner)?;
        eprintln!("Wi-Fi Direct: hosting {} on {interface} ({freq} MHz), {address}", self.ssid);
        let dhcp = dhcp::serve(interface, address);
        tokio::pin!(dhcp);
        loop {
            tokio::select! {
                result = &mut dhcp => return Err(result.err().unwrap_or_else(|| anyhow::anyhow!("DHCP stopped"))),
                _ = stop.recv() => return Ok(Ended::Stopped),
                event = events.event() => {
                    let event = event.context("wpa_supplicant went away")?;
                    if event.starts_with(&format!("P2P-GROUP-REMOVED {interface} ")) {
                        return Ok(Ended::GroupGone);
                    }
                    if event.starts_with("AP-STA-CONNECTED") || event.starts_with("AP-STA-DISCONNECTED") {
                        eprintln!("Wi-Fi Direct: {event}");
                    }
                }
            }
        }
    }
}

/// The state file, readable by the recorder's user only: it holds the passphrase.
fn write_state(state: &State, (uid, gid): (u32, u32)) -> Result<()> {
    use std::os::unix::fs::OpenOptionsExt;
    let temporary = format!("{HOST_STATE_FILE}.tmp");
    let _ = std::fs::remove_file(&temporary);
    let mut file = std::fs::OpenOptions::new().write(true).create_new(true).mode(0o600).open(&temporary)?;
    std::io::Write::write_all(&mut file, &serde_json::to_vec_pretty(state)?)?;
    std::os::unix::fs::chown(&temporary, Some(uid), Some(gid))?;
    std::fs::rename(&temporary, HOST_STATE_FILE)?;
    Ok(())
}

fn owner_of(path: &Path) -> Result<(u32, u32)> {
    use std::os::unix::fs::MetadataExt;
    let metadata = std::fs::metadata(path).with_context(|| format!("reading {}", path.display()))?;
    Ok((metadata.uid(), metadata.gid()))
}

fn command(program: &str, args: &[&str]) -> Result<()> {
    let output =
        std::process::Command::new(program).args(args).output().with_context(|| format!("running {program}"))?;
    if !output.status.success() {
        bail!("{program} {}: {}", args.join(" "), String::from_utf8_lossy(&output.stderr).trim());
    }
    Ok(())
}

/// SIGTERM (systemd) or Ctrl-C, as a channel.
fn shutdown_signal() -> Result<tokio::sync::mpsc::UnboundedReceiver<()>> {
    use tokio::signal::unix::{signal, SignalKind};
    let (send, receive) = tokio::sync::mpsc::unbounded_channel();
    let mut term = signal(SignalKind::terminate())?;
    let mut interrupt = signal(SignalKind::interrupt())?;
    tokio::spawn(async move {
        loop {
            tokio::select! {
                _ = term.recv() => {}
                _ = interrupt.recv() => {}
            }
            if send.send(()).is_err() {
                return;
            }
        }
    });
    Ok(receive)
}

/// Returns once `ready()` is true, looking again on every change in `dir` (or its parent, while `dir` doesn't exist).
async fn appears(dir: &Path, ready: impl Fn() -> bool) -> Result<()> {
    loop {
        // watching before looking, so a change between the two isn't missed
        let mut changed = watch(dir)?;
        if ready() {
            return Ok(());
        }
        changed.1.recv().await;
    }
}

fn watch(dir: &Path) -> Result<(notify::RecommendedWatcher, tokio::sync::mpsc::UnboundedReceiver<()>)> {
    use notify::Watcher;
    let watched = if dir.exists() { dir } else { dir.parent().unwrap_or(Path::new("/")) };
    let (send, receive) = tokio::sync::mpsc::unbounded_channel();
    let mut watcher = notify::recommended_watcher(move |_: notify::Result<notify::Event>| {
        let _ = send.send(());
    })?;
    watcher.watch(watched, notify::RecursiveMode::NonRecursive)?;
    Ok((watcher, receive))
}
