// `wifi_direct setup` / `remove`: the passphrase (as the user), then with sudo the D-Bus policy and the root service.
use super::SERVICE;
use crate::service::{binary_path, privileged, systemd_quote, write_privileged};
use anyhow::{bail, Result};
use std::path::Path;

const POLICY: &str = "/etc/dbus-1/system.d/lite_record-wifi-direct.conf";

/// Hides wpa_supplicant's GroupStarted from the bus (NetworkManager removes groups it didn't start on it).
const POLICY_TEXT: &str = r#"<!DOCTYPE busconfig PUBLIC "-//freedesktop//DTD D-BUS Bus Configuration 1.0//EN"
 "http://www.freedesktop.org/standards/dbus/1.0/busconfig.dtd">
<!-- lite_record's Wi-Fi Direct group (lite_record wifi-direct setup; `wifi-direct remove` deletes this) -->
<busconfig>
  <policy context="mandatory">
    <deny receive_sender="fi.w1.wpa_supplicant1" receive_interface="fi.w1.wpa_supplicant1.Interface.P2PDevice"
          receive_member="GroupStarted"/>
  </policy>
</busconfig>
"#;

fn unit_text(exe: &Path, settings_file: &Path) -> String {
    let exec_start = [&exe.to_string_lossy(), "--settings-file", &settings_file.to_string_lossy(), "wifi-direct", "host"]
        .iter()
        .map(|argument| systemd_quote(argument))
        .collect::<Vec<_>>()
        .join(" ");
    format!(
        "# lite_record's Wi-Fi Direct group (lite_record wifi-direct setup; `wifi-direct remove` deletes this)\n\
         [Unit]\n\
         Description=lite_record Wi-Fi Direct group\n\
         After=wpa_supplicant.service NetworkManager.service\n\
         \n\
         [Service]\n\
         ExecStart={exec_start}\n\
         Restart=on-failure\n\
         # not systemd's 100 ms: a wpa_supplicant that refuses keeps refusing for a while\n\
         RestartSec=5\n\
         \n\
         [Install]\n\
         WantedBy=multi-user.target\n"
    )
}

pub fn setup(settings_file: &Path) -> Result<()> {
    if unsafe { libc::geteuid() } == 0 {
        bail!("run this as the user lite_record runs as (it asks for sudo itself)");
    }
    super::passphrase(&super::passphrase_file(settings_file))?;
    write_privileged(POLICY, POLICY_TEXT)?;
    write_privileged(&format!("/etc/systemd/system/{SERVICE}"), &unit_text(&binary_path()?, settings_file))?;
    reload_dbus()?;
    privileged("systemctl", &["daemon-reload"])?;
    privileged("systemctl", &["enable", SERVICE])?;
    // restart rather than `enable --now`: a binary swapped under a running service starts anew
    privileged("systemctl", &["restart", SERVICE])?;
    println!("Wi-Fi Direct: {SERVICE} hosts the group (journalctl -u {SERVICE}); {POLICY} keeps NetworkManager from removing it");
    Ok(())
}

pub fn remove() -> Result<()> {
    let _ = privileged("systemctl", &["disable", "--now", SERVICE]);
    privileged("rm", &["-f", &format!("/etc/systemd/system/{SERVICE}"), POLICY])?;
    privileged("systemctl", &["daemon-reload"])?;
    reload_dbus()?;
    println!("Wi-Fi Direct: removed {SERVICE} and {POLICY}");
    Ok(())
}

fn reload_dbus() -> Result<()> {
    privileged(
        "busctl",
        &["call", "org.freedesktop.DBus", "/org/freedesktop/DBus", "org.freedesktop.DBus", "ReloadConfig"],
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_unit_runs_the_host_with_the_settings_file() {
        let unit = unit_text(Path::new("/usr/local/bin/lite_record"), Path::new("/home/dimos/.dimos/lite_record.json"));
        assert!(unit.contains(
            r#"ExecStart="/usr/local/bin/lite_record" "--settings-file" "/home/dimos/.dimos/lite_record.json" "wifi-direct" "host""#
        ));
    }
}
