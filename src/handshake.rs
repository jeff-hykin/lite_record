//! The dimensional Bluetooth handshake's objects, the same protocol dimos-desktop
//! speaks (its docs/bluetooth_handshake.md): the device object (also GET
//! /api/device), the Wi-Fi Direct object (also GET /api/wifi_direct) and the
//! advertisement's manufacturer data. The BlueZ side is `ble`, Linux only.

use crate::wifi_direct::WifiDirect;
use serde_json::{json, Value};
use sha2::{Digest, Sha256};

/// The dimensional service every device advertises; scanners filter on it, never on names.
pub const SERVICE_UUID: &str = "d5ba0d28-37aa-48e4-8f99-234b761afb38";
/// The Wi-Fi Direct characteristic (the phone reads it first).
pub const WIFI_DIRECT_UUID: &str = "01dfaaa8-d840-4734-bf81-74aaac3360c6";
/// The device characteristic.
pub const DEVICE_UUID: &str = "0e54d7e2-eb7d-4510-b0d2-e0c08eb3ebcd";
/// The manufacturer data's company id: the Bluetooth SIG's for testing/internal use.
pub const COMPANY_ID: u16 = 0xFFFF;
/// The handshake's format version, in both characteristics and the manufacturer data.
pub const VERSION: u8 = 1;
/// What a phone is told this is.
pub const KIND: &str = "recorder";
/// The manufacturer data's kind code: 255 is "other, read the device characteristic".
pub const KIND_CODE: u8 = 255;

/// A legacy advertising PDU's data (Bluetooth Core Vol 6 Part B 2.3.1.1); the scan response is one too.
const LEGACY_ADVERTISING_DATA: usize = 31;
/// The scan response less the name's own length and type bytes.
const MAX_LOCAL_NAME: usize = LEGACY_ADVERTISING_DATA - 2;

/// `name` cut (at a character) to fit the scan response.
pub fn local_name(name: &str) -> String {
    let mut out = String::new();
    for character in name.chars() {
        if out.len() + character.len_utf8() > MAX_LOCAL_NAME {
            break;
        }
        out.push(character);
    }
    out
}

/// The hostname without its domain: the name a phone shows.
pub fn name() -> String {
    let mut buffer = [0u8; 256];
    // SAFETY: gethostname writes at most buffer.len() bytes into it
    let result = unsafe { libc::gethostname(buffer.as_mut_ptr().cast(), buffer.len()) };
    if result != 0 {
        return "lite_record".into();
    }
    let end = buffer.iter().position(|byte| *byte == 0).unwrap_or(buffer.len());
    let host = String::from_utf8_lossy(&buffer[..end]).to_string();
    host.split('.').next().unwrap_or_default().to_string()
}

/// systemd's /etc/machine-id (dbus' copy on an older system); the hostname where there is neither (a Mac).
pub fn machine_id() -> String {
    ["/etc/machine-id", "/var/lib/dbus/machine-id"]
        .iter()
        .filter_map(|file| std::fs::read_to_string(file).ok())
        .map(|text| text.trim().to_string())
        .find(|id| !id.is_empty())
        .unwrap_or_else(name)
}

/// The device object, for the lite_record serving on `http_port`.
pub fn device_info(http_port: u16) -> Value {
    info_of(&name(), &machine_id(), http_port)
}

fn info_of(name: &str, machine_id: &str, http_port: u16) -> Value {
    json!({
        "v": VERSION,
        "kind": KIND,
        "app": "lite_record",
        "name": name,
        "machine_id": machine_id,
        "version": env!("CARGO_PKG_VERSION"),
        "http_port": http_port,
    })
}

/// The Wi-Fi Direct object.
pub fn wifi_direct_info(wifi_direct: &WifiDirect) -> Value {
    match wifi_direct {
        WifiDirect::Available { ssid, passphrase, freq, host, port } => json!({
            "v": VERSION, "available": true, "ssid": ssid, "passphrase": passphrase, "freq": freq, "host": host,
            "port": port,
        }),
        WifiDirect::Unavailable { reason } => json!({ "v": VERSION, "available": false, "reason": reason }),
    }
}

/// Manufacturer data, 6 bytes: version<<4 | can-host-Wi-Fi-Direct, SHA-256(machine_id)[..4], kind code.
pub fn manufacturer_data(machine_id: &str, wifi_direct: bool) -> Vec<u8> {
    let mut data = vec![VERSION << 4 | u8::from(wifi_direct)];
    data.extend_from_slice(&Sha256::digest(machine_id.as_bytes())[..4]);
    data.push(KIND_CODE);
    data
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A characteristic's value must fit the largest attribute (512 bytes).
    const MAX_VALUE: usize = 512;

    #[test]
    fn local_names_fit_the_scan_response() {
        assert_eq!(local_name("handheld-1"), "handheld-1");
        assert_eq!(local_name(&"n".repeat(40)).len(), 29);
        // never half a character
        assert_eq!(local_name(&"é".repeat(20)).len(), 28);
    }

    #[test]
    fn device_object() {
        let info = info_of("handheld-1", "0123456789abcdef0123456789abcdef", 8099);
        let expected = format!(
            r#"{{"v":1,"kind":"recorder","app":"lite_record","name":"handheld-1","machine_id":"0123456789abcdef0123456789abcdef","version":"{}","http_port":8099}}"#,
            env!("CARGO_PKG_VERSION")
        );
        assert_eq!(info, serde_json::from_str::<Value>(&expected).unwrap());
        let long = info_of(&"n".repeat(64), &"f".repeat(32), 65535);
        assert!(serde_json::to_vec(&long).unwrap().len() < MAX_VALUE);
        assert!(!machine_id().is_empty());
    }

    #[test]
    fn wifi_direct_objects() {
        let up = WifiDirect::Available {
            ssid: "DIRECT-dm-handheld-1".into(),
            passphrase: "p".repeat(63),
            freq: 5745,
            host: "192.168.49.1".into(),
            port: 8099,
        };
        let text = serde_json::to_string(&wifi_direct_info(&up)).unwrap();
        let expected = format!(
            r#"{{"v":1,"available":true,"ssid":"DIRECT-dm-handheld-1","passphrase":"{}","freq":5745,"host":"192.168.49.1","port":8099}}"#,
            "p".repeat(63)
        );
        assert_eq!(wifi_direct_info(&up), serde_json::from_str::<Value>(&expected).unwrap());
        assert!(text.len() < MAX_VALUE);
        let down = WifiDirect::Unavailable { reason: "no Wi-Fi radio here can host a Wi-Fi Direct group".into() };
        assert_eq!(
            wifi_direct_info(&down),
            json!({"v":1,"available":false,"reason":"no Wi-Fi radio here can host a Wi-Fi Direct group"})
        );
    }

    #[test]
    fn manufacturer_bytes() {
        let data = manufacturer_data("deck2-f6aad1d5cfd1", true);
        assert_eq!(data.len(), 6);
        assert_eq!(data[0], 0x11);
        assert_eq!(&data[1..5], &Sha256::digest(b"deck2-f6aad1d5cfd1")[..4]);
        assert_eq!(data[5], 255);
        // dimos-desktop's fixed bytes for machine_id "abc", less its kind byte
        assert_eq!(manufacturer_data("abc", false), [0x10, 0xba, 0x78, 0x16, 0xbf, 255]);
        // flags (3) + the 128-bit service UUID (18) + this as manufacturer data (2 + 2 + 6) fill a legacy advertisement
        assert_eq!(3 + 18 + 2 + 2 + data.len(), 31);
    }
}
