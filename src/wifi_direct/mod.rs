//! The Wi-Fi Direct group the handshake hands out, ported from dimos-desktop
//! (its docs/wifi_direct.md): `wifi_direct host` (root, Linux) keeps a group up
//! and writes HOST_STATE_FILE; the recorder reads it, or says why there is none.

// dhcp and wpa build everywhere so their tests run on a Mac; only Linux runs them
pub mod dhcp;
#[cfg(target_os = "linux")]
pub mod host;
#[cfg(target_os = "linux")]
pub mod setup;
pub mod wpa;

use anyhow::{Context, Result};
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

/// The group owner's address on its group, as every Wi-Fi Direct group owner (Android's too) uses.
pub const GO_ADDRESS: [u8; 4] = [192, 168, 49, 1];
/// `wifi_direct host`'s state file.
pub const HOST_STATE_FILE: &str = "/run/lite_record-wifi-direct.json";
/// The systemd unit `wifi_direct setup` installs.
pub const SERVICE: &str = "lite_record-wifi-direct.service";

/// What the Wi-Fi Direct characteristic says.
#[derive(Debug, Clone, PartialEq)]
pub enum WifiDirect {
    Available { ssid: String, passphrase: String, freq: u32, host: String, port: u16 },
    Unavailable { reason: String },
}

impl WifiDirect {
    pub fn available(&self) -> bool {
        matches!(self, WifiDirect::Available { .. })
    }
}

/// A hosted group, as its state file has it (dimos-desktop's keys).
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
pub struct State {
    pub ssid: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub passphrase: String,
    pub freq: u32,
    pub ip: String,
    /// The group's network interface; a file naming one that is gone is left over from a host that died.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub interface: String,
}

/// Whether this machine has a Wi-Fi radio that can host a group while it stays on its own network.
#[derive(Debug, Clone, PartialEq)]
pub enum Radio {
    CanHost,
    CantHost,
    Unknown(String),
}

/// What to hand out now, for the recorder serving on `port`.
pub fn status(port: u16) -> WifiDirect {
    let state = read_state(Path::new(HOST_STATE_FILE));
    let set_up = set_up();
    // `iw phy` only when there is no group and none set up
    let radio = if state.is_some() || set_up { Radio::CanHost } else { radio() };
    decide(state, radio, set_up, port)
}

/// The Wi-Fi Direct object from what was found (status, without the looking).
pub fn decide(state: Option<State>, radio: Radio, set_up: bool, port: u16) -> WifiDirect {
    let Some(state) = state else {
        let reason = match radio {
            Radio::CantHost if !cfg!(target_os = "linux") => "lite_record hosts Wi-Fi Direct on Linux only".into(),
            Radio::CantHost => "no Wi-Fi radio here can host a Wi-Fi Direct group".into(),
            Radio::Unknown(why) => why,
            Radio::CanHost if !set_up => {
                "this machine's Wi-Fi can host a Wi-Fi Direct group, but it isn't set up (lite_record wifi-direct setup)"
                    .into()
            }
            Radio::CanHost => format!("the Wi-Fi Direct group isn't up (journalctl -u {SERVICE})"),
        };
        return WifiDirect::Unavailable { reason };
    };
    WifiDirect::Available { ssid: state.ssid, passphrase: state.passphrase, freq: state.freq, host: state.ip, port }
}

/// The state file's group, unless it names an interface that is gone.
pub fn read_state(file: &Path) -> Option<State> {
    let state: State = serde_json::from_slice(&std::fs::read(file).ok()?).ok()?;
    let gone = !state.interface.is_empty() && !Path::new("/sys/class/net").join(&state.interface).exists();
    (!state.ssid.is_empty() && !state.passphrase.is_empty() && !(cfg!(target_os = "linux") && gone)).then_some(state)
}

/// Whether `wifi_direct setup` installed the host's service.
fn set_up() -> bool {
    cfg!(target_os = "linux") && Path::new(&format!("/etc/systemd/system/{SERVICE}")).exists()
}

/// This machine's radios, from `iw phy`.
fn radio() -> Radio {
    if !cfg!(target_os = "linux") {
        return Radio::CantHost;
    }
    match std::process::Command::new("iw").arg("phy").output() {
        Ok(output) if output.status.success() => {
            if can_host(&String::from_utf8_lossy(&output.stdout)) {
                Radio::CanHost
            } else {
                Radio::CantHost
            }
        }
        Ok(output) => Radio::Unknown(format!(
            "can't tell whether this machine's Wi-Fi can host Wi-Fi Direct: `iw phy` failed ({})",
            String::from_utf8_lossy(&output.stderr).trim()
        )),
        Err(_) => {
            Radio::Unknown("can't tell whether this machine's Wi-Fi can host Wi-Fi Direct: `iw` isn't installed (apt install iw)".into())
        }
    }
}

/// Whether `iw phy` has an interface combination with a P2P group owner beside a station (so its Wi-Fi stays up).
pub fn can_host(iw_phy: &str) -> bool {
    let mut combinations = Vec::new();
    let mut inside = false;
    for line in iw_phy.lines() {
        let trimmed = line.trim();
        if trimmed.starts_with("valid interface combinations") {
            inside = true;
        } else if inside && trimmed.starts_with("* ") {
            combinations.push(trimmed.to_string());
        } else if inside && !trimmed.is_empty() && line.starts_with("\t\t ") && !combinations.is_empty() {
            // a combination's continuation line ("total <= 3, #channels <= 2")
            combinations.last_mut().unwrap().push_str(trimmed);
        } else {
            inside = false;
        }
    }
    let total = |combination: &str| {
        let after = combination.split("total <=").nth(1)?;
        after.trim().split(|c: char| !c.is_ascii_digit()).next()?.parse::<u32>().ok()
    };
    combinations.iter().any(|combination| {
        combination.contains("P2P-GO") && combination.contains("managed") && total(combination).is_some_and(|n| n >= 2)
    })
}

/// `DIRECT-xy-<name>`: xy from the machine id (stable), cut to an SSID's 32 bytes.
pub fn ssid(name: &str, machine_id: &str) -> String {
    use sha2::{Digest, Sha256};
    const LETTERS: &[u8] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789";
    let digest = Sha256::digest(machine_id.as_bytes());
    let pair: String = digest[..2].iter().map(|byte| LETTERS[*byte as usize % LETTERS.len()] as char).collect();
    let mut ssid = format!("DIRECT-{pair}-");
    for character in name.chars() {
        if ssid.len() + character.len_utf8() > 32 {
            break;
        }
        ssid.push(character);
    }
    ssid
}

/// Where the group's passphrase is kept: beside the settings, so a phone that joined once joins again.
pub fn passphrase_file(settings_file: &Path) -> PathBuf {
    settings_file.with_file_name("lite_record_wifi_direct.json")
}

#[derive(Serialize, Deserialize)]
struct Secret {
    passphrase: String,
}

/// The kept passphrase, if there is one.
pub fn read_passphrase(file: &Path) -> Result<Option<String>> {
    let text = match std::fs::read_to_string(file) {
        Ok(text) => text,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(error) => return Err(error).with_context(|| format!("reading {}", file.display())),
    };
    let secret: Secret = serde_json::from_str(&text).with_context(|| format!("parsing {}", file.display()))?;
    Ok(Some(secret.passphrase).filter(|passphrase| !passphrase.is_empty()))
}

/// The kept passphrase, made (and kept, readable by this user only) the first time.
pub fn passphrase(file: &Path) -> Result<String> {
    if let Some(passphrase) = read_passphrase(file)? {
        return Ok(passphrase);
    }
    use std::io::Write;
    use std::os::unix::fs::OpenOptionsExt;
    let passphrase: String = crate::access::random_bytes(16)?.iter().map(|byte| format!("{byte:02x}")).collect();
    if let Some(parent) = file.parent() {
        std::fs::create_dir_all(parent)?;
    }
    let mut out = std::fs::OpenOptions::new().write(true).create_new(true).mode(0o600).open(file)?;
    out.write_all(&serde_json::to_vec_pretty(&Secret { passphrase: passphrase.clone() })?)?;
    println!("made the group's passphrase (in {})", file.display());
    Ok(passphrase)
}

/// The status, sent anew whenever the state file appears, changes or goes away (a watcher on its folder).
#[cfg(target_os = "linux")]
pub fn follow(port: u16) -> tokio::sync::watch::Receiver<WifiDirect> {
    let (send, receive) = tokio::sync::watch::channel(status(port));
    let (heard, mut hear) = tokio::sync::mpsc::unbounded_channel::<()>();
    let file = Path::new(HOST_STATE_FILE);
    let name = file.file_name().map(|n| n.to_owned());
    let watcher = notify::recommended_watcher(move |event: notify::Result<notify::Event>| {
        let relevant =
            event.map_or(true, |event| event.paths.iter().any(|path| path.file_name() == name.as_deref()));
        if relevant {
            let _ = heard.send(());
        }
    });
    let watcher = watcher.and_then(|mut watcher| {
        use notify::Watcher;
        watcher.watch(file.parent().unwrap_or(Path::new("/")), notify::RecursiveMode::NonRecursive)?;
        Ok(watcher)
    });
    let watcher = match watcher {
        Ok(watcher) => Some(watcher),
        Err(error) => {
            eprintln!("Wi-Fi Direct: can't watch for {HOST_STATE_FILE} ({error}); the handshake reads it on each read");
            None
        }
    };
    tokio::spawn(async move {
        let _watcher = watcher;
        while hear.recv().await.is_some() {
            let now = tokio::task::spawn_blocking(move || status(port)).await.unwrap_or_else(|_| {
                WifiDirect::Unavailable { reason: "couldn't look".into() }
            });
            send.send_if_modified(|was| {
                let changed = *was != now;
                *was = now;
                changed
            });
        }
    });
    receive
}

#[cfg(test)]
mod tests {
    use super::*;

    const LEGION_GO_S: &str = "Wiphy phy0
\tvalid interface combinations:
\t\t * #{ managed, P2P-client } <= 2, #{ P2P-GO } <= 1, #{ P2P-device } <= 1,
\t\t   total <= 3, #channels <= 2
\t\t * #{ managed, P2P-client } <= 2, #{ AP } <= 1, #{ P2P-device } <= 1,
\t\t   total <= 3, #channels <= 1
\tHT Capability overrides:
\t\t * MCS: ff ff ff ff ff ff ff ff ff ff
";

    const STATION_ONLY: &str = "Wiphy phy0
\tSupported interface modes:
\t\t * managed
\t\t * P2P-GO
\tvalid interface combinations:
\t\t * #{ managed } <= 1, #{ AP, P2P-GO } <= 1,
\t\t   total <= 1, #channels <= 1
\tHT Capability overrides:
\t\t * MCS: ff ff
";

    /// dimpi5's (a Pi 5, brcmfmac, Debian 13).
    const PI_5: &str = "Wiphy phy0
\tvalid interface combinations:
\t\t * #{ managed } <= 2, #{ P2P-device } <= 1, #{ P2P-client, P2P-GO } <= 1,
\t\t   total <= 3, #channels <= 2
\tDevice supports scan flush.
";

    #[test]
    fn radios_that_can_host() {
        assert!(can_host(LEGION_GO_S));
        assert!(can_host(PI_5));
        // P2P-GO and managed are listed, but one interface at a time: hosting would take it off its network
        assert!(!can_host(STATION_ONLY));
        assert!(!can_host("Wiphy phy0\n\tSupported interface modes:\n\t\t * managed\n"));
        assert!(!can_host(""));
    }

    fn group() -> State {
        State {
            ssid: "DIRECT-Ab-handheld-1".into(),
            passphrase: "secret-pass".into(),
            freq: 2437,
            ip: "192.168.49.1".into(),
            interface: String::new(),
        }
    }

    fn reason(found: WifiDirect) -> String {
        match found {
            WifiDirect::Unavailable { reason } => reason,
            other => panic!("expected unavailable, got {other:?}"),
        }
    }

    #[test]
    fn no_hardware_says_so() {
        let expected = if cfg!(target_os = "linux") {
            "no Wi-Fi radio here can host a Wi-Fi Direct group"
        } else {
            "lite_record hosts Wi-Fi Direct on Linux only"
        };
        assert_eq!(reason(decide(None, Radio::CantHost, false, 8099)), expected);
    }

    #[test]
    fn the_other_reasons() {
        assert!(reason(decide(None, Radio::CanHost, false, 8099)).contains("wifi-direct setup"));
        assert!(reason(decide(None, Radio::CanHost, true, 8099)).contains("isn't up"));
        assert!(reason(decide(None, Radio::Unknown("no iw".into()), false, 8099)).contains("no iw"));
    }

    #[test]
    fn a_group_is_handed_out() {
        assert_eq!(
            decide(Some(group()), Radio::CanHost, true, 8099),
            WifiDirect::Available {
                ssid: "DIRECT-Ab-handheld-1".into(),
                passphrase: "secret-pass".into(),
                freq: 2437,
                host: "192.168.49.1".into(),
                port: 8099,
            }
        );
    }

    #[test]
    fn state_files() {
        let dir = std::env::temp_dir().join(format!("lite_record_wifi_direct_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = dir.join("go.json");
        std::fs::write(&file, serde_json::to_vec(&State { interface: "lo".into(), ..group() }).unwrap()).unwrap();
        assert_eq!(read_state(&file), Some(State { interface: "lo".into(), ..group() }));
        if cfg!(target_os = "linux") {
            std::fs::write(&file, serde_json::to_vec(&State { interface: "gone0".into(), ..group() }).unwrap())
                .unwrap();
            assert_eq!(read_state(&file), None);
        }
        std::fs::write(&file, "not json").unwrap();
        assert_eq!(read_state(&file), None);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_passphrase_is_made_once_and_kept() {
        let dir = std::env::temp_dir().join(format!("lite_record_passphrase_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let file = passphrase_file(&dir.join("lite_record.json"));
        assert_eq!(read_passphrase(&file).unwrap(), None);
        let made = passphrase(&file).unwrap();
        assert_eq!(made.len(), 32);
        assert_eq!(passphrase(&file).unwrap(), made);
        assert_eq!(read_passphrase(&file).unwrap(), Some(made));
        use std::os::unix::fs::PermissionsExt;
        assert_eq!(std::fs::metadata(&file).unwrap().permissions().mode() & 0o777, 0o600);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn ssids() {
        let ssid = ssid("handheld-1", "0123");
        assert!(ssid.starts_with("DIRECT-") && ssid.ends_with("-handheld-1") && ssid.len() == 20, "{ssid}");
        assert_eq!(ssid, super::ssid("handheld-1", "0123"));
        assert_eq!(super::ssid(&"n".repeat(40), "x").len(), 32);
    }
}
