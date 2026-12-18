//! The handshake's BlueZ peripheral, ported from dimos-desktop's: registered whenever a powered adapter is, never
//! required. A missing bluetoothd or adapter, or Bluetooth being off, is said once and picked up when it changes.

use crate::handshake as device;
use crate::wifi_direct::WifiDirect;
use futures_util::StreamExt;
use std::collections::HashMap;
use std::sync::Arc;
use zbus::zvariant::{ObjectPath, OwnedObjectPath, OwnedValue, Value};

const BLUEZ: &str = "org.bluez";
const APP: &str = "/org/lite_record/handshake";
const SERVICE: &str = "/org/lite_record/handshake/service0";
const ADVERTISEMENT: &str = "/org/lite_record/advertisement0";
/// Apple's accessory guideline interval (152.5 ms) instead of the kernel's 1.28 s; BlueZ before 5.56 ignores it.
const ADVERTISING_INTERVAL_MS: (u32, u32) = (100, 152);

/// Runs the handshake for as long as the recorder serving on `http_port` does.
pub async fn run(http_port: u16) {
    let wifi_direct = crate::wifi_direct::follow(http_port);
    if let Err(error) = serve(http_port, wifi_direct).await {
        eprintln!("Bluetooth handshake: {error:#}; lite_record runs on without it");
    }
}

struct Service;

#[zbus::interface(name = "org.bluez.GattService1")]
impl Service {
    #[zbus(property, name = "UUID")]
    fn uuid(&self) -> String {
        device::SERVICE_UUID.into()
    }

    #[zbus(property)]
    fn primary(&self) -> bool {
        true
    }
}

struct Characteristic {
    uuid: &'static str,
    value: Arc<dyn Fn() -> Vec<u8> + Send + Sync>,
}

#[zbus::interface(name = "org.bluez.GattCharacteristic1")]
impl Characteristic {
    #[zbus(property, name = "UUID")]
    fn uuid(&self) -> String {
        self.uuid.into()
    }

    #[zbus(property)]
    fn service(&self) -> OwnedObjectPath {
        ObjectPath::from_static_str_unchecked(SERVICE).into()
    }

    #[zbus(property)]
    fn flags(&self) -> Vec<String> {
        vec!["read".into()]
    }

    /// The value from `offset` on: a phone whose MTU is smaller than the value reads it in pieces.
    async fn read_value(&self, options: HashMap<String, OwnedValue>) -> zbus::fdo::Result<Vec<u8>> {
        let offset = options.get("offset").and_then(|v| u16::try_from(v).ok()).unwrap_or(0) as usize;
        let value = (self.value)();
        Ok(value.get(offset..).unwrap_or_default().to_vec())
    }
}

struct Advertisement {
    name: String,
    manufacturer_data: Vec<u8>,
}

#[zbus::interface(name = "org.bluez.LEAdvertisement1")]
impl Advertisement {
    #[zbus(property, name = "Type")]
    fn kind(&self) -> String {
        "peripheral".into()
    }

    #[zbus(property, name = "ServiceUUIDs")]
    fn service_uuids(&self) -> Vec<String> {
        vec![device::SERVICE_UUID.into()]
    }

    #[zbus(property)]
    fn manufacturer_data(&self) -> HashMap<u16, Value<'_>> {
        HashMap::from([(device::COMPANY_ID, Value::from(self.manufacturer_data.clone()))])
    }

    #[zbus(property)]
    fn local_name(&self) -> String {
        self.name.clone()
    }

    #[zbus(property)]
    fn min_interval(&self) -> u32 {
        ADVERTISING_INTERVAL_MS.0
    }

    #[zbus(property)]
    fn max_interval(&self) -> u32 {
        ADVERTISING_INTERVAL_MS.1
    }

    fn release(&self) {}
}

/// What should be registered: on which adapter, with which manufacturer data. Err: why nothing can be.
#[derive(Clone, PartialEq, Debug)]
struct Wanted {
    adapter: OwnedObjectPath,
    manufacturer_data: Vec<u8>,
}

async fn serve(http_port: u16, mut wifi_direct: tokio::sync::watch::Receiver<WifiDirect>) -> anyhow::Result<()> {
    let connection = zbus::Connection::system().await?;
    let objects = connection.object_server();
    objects.at(APP, zbus::fdo::ObjectManager).await?;
    objects.at(SERVICE, Service).await?;
    let read = |what: fn(u16) -> serde_json::Value| -> Arc<dyn Fn() -> Vec<u8> + Send + Sync> {
        Arc::new(move || serde_json::to_vec(&what(http_port)).unwrap_or_default())
    };
    let wifi = Characteristic {
        uuid: device::WIFI_DIRECT_UUID,
        value: read(|port| device::wifi_direct_info(&crate::wifi_direct::status(port))),
    };
    objects.at(format!("{SERVICE}/char0"), wifi).await?;
    objects
        .at(format!("{SERVICE}/char1"), Characteristic { uuid: device::DEVICE_UUID, value: read(device::device_info) })
        .await?;
    let mut bluez = drain(bluez_events(&connection).await?);
    let mut registered: Option<Wanted> = None;
    let mut said = String::new();
    loop {
        let available = wifi_direct.borrow_and_update().available();
        let wanted = wanted(&connection, available).await;
        let now = match &wanted {
            Ok(wanted) => Some(wanted.clone()),
            Err(_) => None,
        };
        if now != registered {
            if let Some(old) = registered.take() {
                unregister(&connection, &old).await;
            }
            if let Some(new) = now {
                let name = device::local_name(&device::name());
                match register(&connection, &new, &name).await {
                    Ok(()) => {
                        eprintln!("Bluetooth handshake: advertising as {name} on {}", new.adapter.as_str());
                        said.clear();
                        registered = Some(new);
                    }
                    Err(error) => say(&mut said, format!("BlueZ refused it: {error}")),
                }
            }
        }
        if let Err(problem) = wanted {
            say(&mut said, problem);
        }
        tokio::select! {
            event = bluez.recv() => {
                let Some(event) = event else { anyhow::bail!("the system bus went away") };
                // one look at BlueZ covers everything that queued up meanwhile (a scan's devices come in bursts)
                let mut restarted = matches!(event, Event::BluezRestarted);
                while let Ok(event) = bluez.try_recv() {
                    restarted |= matches!(event, Event::BluezRestarted);
                }
                if restarted {
                    registered = None;
                }
            },
            changed = wifi_direct.changed() => if changed.is_err() { return Ok(()) },
        }
    }
}

/// A problem, said once (until another one, or until it is fixed).
fn say(said: &mut String, problem: String) {
    if *said != problem {
        eprintln!("Bluetooth handshake: not advertising: {problem}");
        *said = problem;
    }
}

async fn wanted(connection: &zbus::Connection, wifi_direct: bool) -> Result<Wanted, String> {
    let manager = zbus::fdo::ObjectManagerProxy::builder(connection)
        .destination(BLUEZ)
        .and_then(|b| b.path("/"))
        .map_err(|e| e.to_string())?
        .build()
        .await
        .map_err(|e| e.to_string())?;
    let objects = manager.get_managed_objects().await.map_err(|_| "bluetoothd isn't running".to_string())?;
    let mut adapters: Vec<_> = objects
        .iter()
        .filter(|(_, interfaces)| {
            ["org.bluez.Adapter1", "org.bluez.GattManager1", "org.bluez.LEAdvertisingManager1"]
                .iter()
                .all(|name| interfaces.keys().any(|key| key.as_str() == *name))
        })
        .collect();
    adapters.sort_by(|a, b| a.0.as_str().cmp(b.0.as_str()));
    let Some((path, interfaces)) = adapters.first() else {
        return Err("no Bluetooth LE adapter".into());
    };
    let powered = interfaces
        .iter()
        .find(|(key, _)| key.as_str() == "org.bluez.Adapter1")
        .and_then(|(_, properties)| properties.get("Powered"))
        .and_then(|value| bool::try_from(value).ok())
        .unwrap_or(false);
    if !powered {
        return Err(format!("Bluetooth is off ({})", path.as_str()));
    }
    Ok(Wanted { adapter: (*path).clone(), manufacturer_data: device::manufacturer_data(&device::machine_id(), wifi_direct) })
}

async fn register(connection: &zbus::Connection, wanted: &Wanted, name: &str) -> zbus::Result<()> {
    let advertisement = Advertisement { name: name.into(), manufacturer_data: wanted.manufacturer_data.clone() };
    connection.object_server().remove::<Advertisement, _>(ADVERTISEMENT).await.ok();
    connection.object_server().at(ADVERTISEMENT, advertisement).await?;
    let none: HashMap<String, Value> = HashMap::new();
    let call = |interface: &'static str, method: &'static str, path: &'static str| {
        let none = &none;
        async move {
            connection
                .call_method(
                    Some(BLUEZ),
                    wanted.adapter.as_str(),
                    Some(interface),
                    method,
                    &(ObjectPath::from_static_str_unchecked(path), none),
                )
                .await
                .map(|_| ())
        }
    };
    // a GATT application already registered there (by this connection, before a re-register) is kept
    if let Err(error) = call("org.bluez.GattManager1", "RegisterApplication", APP).await {
        if !error.to_string().contains("AlreadyExists") {
            return Err(error);
        }
    }
    call("org.bluez.LEAdvertisingManager1", "RegisterAdvertisement", ADVERTISEMENT).await
}

async fn unregister(connection: &zbus::Connection, registered: &Wanted) {
    let adapter = registered.adapter.as_str();
    let path = ObjectPath::from_static_str_unchecked(ADVERTISEMENT);
    let manager = Some("org.bluez.LEAdvertisingManager1");
    let _ = connection.call_method(Some(BLUEZ), adapter, manager, "UnregisterAdvertisement", &(path,)).await;
}

enum Event {
    /// bluetoothd started or stopped: whatever was registered is gone.
    BluezRestarted,
    /// an adapter came, went, or changed (powered on or off)
    Changed,
}

/// Keeps reading `events` (zbus stalls the whole connection, GATT reads too, once a stream holds 64 unread ones).
fn drain<S>(mut events: S) -> tokio::sync::mpsc::UnboundedReceiver<Event>
where
    S: futures_util::Stream<Item = Event> + Unpin + Send + 'static,
{
    let (sender, receiver) = tokio::sync::mpsc::unbounded_channel();
    tokio::spawn(async move {
        while let Some(event) = events.next().await {
            if sender.send(event).is_err() {
                return;
            }
        }
    });
    receiver
}

/// BlueZ's signals that can change what should be registered.
async fn bluez_events(connection: &zbus::Connection) -> anyhow::Result<impl futures_util::Stream<Item = Event> + Unpin> {
    use zbus::message::Type;
    use zbus::MatchRule;
    let bluez = MatchRule::builder().msg_type(Type::Signal).sender(BLUEZ)?.build();
    let owner = MatchRule::builder()
        .msg_type(Type::Signal)
        .sender("org.freedesktop.DBus")?
        .interface("org.freedesktop.DBus")?
        .member("NameOwnerChanged")?
        .add_arg(BLUEZ)?
        .build();
    let bluez = zbus::MessageStream::for_match_rule(bluez, connection, None).await?;
    let owner = zbus::MessageStream::for_match_rule(owner, connection, None).await?;
    let restarts = owner.filter_map(|message| async move { message.ok().map(|_| Event::BluezRestarted) });
    let changes = bluez.filter_map(|message| async move {
        let message = message.ok()?;
        let header = message.header();
        let interface = header.interface()?.as_str().to_string();
        let relevant = match interface.as_str() {
            // an object (an adapter, or a device someone's scan found) came or went
            "org.freedesktop.DBus.ObjectManager" => true,
            "org.freedesktop.DBus.Properties" => {
                message.body().deserialize::<(String, HashMap<String, OwnedValue>, Vec<String>)>().ok()?.0
                    == "org.bluez.Adapter1"
            }
            _ => false,
        };
        relevant.then_some(Event::Changed)
    });
    Ok(futures_util::stream::select(Box::pin(restarts), Box::pin(changes)))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A burst far past zbus's 64-message queue is read while nobody looks at the receiver.
    #[tokio::test]
    async fn events_are_read_while_the_loop_is_busy() {
        let burst = (0..1000).map(|_| Event::Changed).chain(std::iter::once(Event::BluezRestarted));
        let mut receiver = drain(futures_util::stream::iter(burst));
        let mut events = Vec::new();
        while let Some(event) = receiver.recv().await {
            events.push(event);
        }
        assert_eq!(events.len(), 1001);
        assert!(matches!(events.last(), Some(Event::BluezRestarted)));
    }
}
