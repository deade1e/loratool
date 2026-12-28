//! Bluetooth LE link to the host: the same KISS / RNode stream as the USB
//! console, over the Nordic UART Service (NUS) like a real RNode, so
//! Reticulum, Sideband and Columba can connect without a cable.
//!
//! The board supplies any `trouble_host::Controller` and spawns [`run`]; the
//! rest (advertising, pairing, bonds) is here, the same on every board.
//! Boards may use different `bt-hci` versions for their controller: trouble
//! only needs the version-independent `bt-hci-transport` traits
//! (`ExternalController`) or a controller on its own bt-hci.
//!
//! Security: Bluetooth is off until enabled over USB. Reading and writing
//! need an authenticated (PIN) bond. New devices can pair only for
//! [`PAIR_WINDOW_S`] after a "pair" command from USB; the PIN is random for
//! each attempt and shown only there. At most [`MAX_BONDS`] devices are
//! remembered; the oldest is dropped.

use crate::host::{Input, REQUESTS, Request};
use crate::rnode;
use core::cell::RefCell;
use core::fmt::Write as _;
use core::sync::atomic::{AtomicBool, Ordering};
use embassy_futures::join::join;
use embassy_futures::select::{Either, select, select4};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::{CriticalSectionRawMutex, NoopRawMutex};
use embassy_sync::pipe::Pipe;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use log::warn;
use trouble_host::prelude::*;

/// Devices remembered.
pub const MAX_BONDS: usize = 4;
/// How long a "pair" command lets new devices pair.
const PAIR_WINDOW_S: u64 = 120;
/// Only one device can be connected: drop it if it hasn't authenticated by now.
const AUTH_TIMEOUT_S: u64 = 30;

// ---- Stored state: on/off and bonds ----

/// One paired device, as stored.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct Bond {
    addr_kind: u8,
    addr: [u8; 6],
    /// Resolves the device's changing private addresses; 0 = none.
    irk: u128,
    ltk: u128,
}

impl Bond {
    const LEN: usize = 40;

    fn same_device(&self, o: &Bond) -> bool {
        self.addr_kind == o.addr_kind && self.addr == o.addr
    }
}

impl From<&BondInformation> for Bond {
    fn from(b: &BondInformation) -> Self {
        Bond {
            addr_kind: b.identity.addr.kind.as_raw(),
            addr: b.identity.addr.addr.into_inner(),
            irk: b.identity.irk.map_or(0, |k| k.0.get()),
            ltk: b.ltk.0,
        }
    }
}

/// Only authenticated bonds are ever stored (see [`events`]).
impl From<&Bond> for BondInformation {
    fn from(b: &Bond) -> Self {
        let identity = Identity {
            addr: Address { kind: AddrKind::new(b.addr_kind), addr: BdAddr::new(b.addr) },
            irk: IdentityResolvingKey::new(b.irk),
        };
        BondInformation::new(identity, LongTermKey::new(b.ltk), SecurityLevel::EncryptedAuthenticated, true)
    }
}

#[derive(Clone, PartialEq, Eq, Debug)]
struct Store {
    enabled: bool,
    bonds: heapless::Vec<Bond, MAX_BONDS>,
}

/// Stored size; a multiple of 4 so it can be written to NOR flash as is.
pub(crate) const STORED_LEN: usize = 8 + MAX_BONDS * Bond::LEN + 4;
/// Last byte = layout version.
const MAGIC: [u8; 4] = *b"LRB\x01";

impl Store {
    fn to_bytes(&self) -> [u8; STORED_LEN] {
        let mut b = [0u8; STORED_LEN];
        b[..4].copy_from_slice(&MAGIC);
        b[4] = self.enabled as u8;
        b[5] = self.bonds.len() as u8;
        for (r, bond) in b[8..].chunks_exact_mut(Bond::LEN).zip(&self.bonds) {
            r[0] = bond.addr_kind;
            r[1..7].copy_from_slice(&bond.addr);
            r[8..24].copy_from_slice(&bond.irk.to_le_bytes());
            r[24..40].copy_from_slice(&bond.ltk.to_le_bytes());
        }
        let sum = crate::hash(&b[..STORED_LEN - 4]);
        b[STORED_LEN - 4..].copy_from_slice(&sum.to_le_bytes());
        b
    }

    /// `None` for erased flash, garbage or another layout.
    fn from_bytes(b: &[u8; STORED_LEN]) -> Option<Self> {
        let sum = crate::hash(&b[..STORED_LEN - 4]).to_le_bytes();
        if b[..4] != MAGIC || b[STORED_LEN - 4..] != sum || b[5] as usize > MAX_BONDS {
            return None;
        }
        let key = |k: &[u8]| k.try_into().map(u128::from_le_bytes).ok();
        let mut bonds = heapless::Vec::new();
        for r in b[8..].chunks_exact(Bond::LEN).take(b[5] as usize) {
            let bond = Bond { addr_kind: r[0], addr: r[1..7].try_into().ok()?, irk: key(&r[8..24])?, ltk: key(&r[24..40])? };
            let _ = bonds.push(bond);
        }
        Some(Store { enabled: b[4] != 0, bonds })
    }

    /// Remember a device: replaces its old bond, or the oldest one if full.
    fn add(&mut self, bond: Bond) {
        self.bonds.retain(|b| !b.same_device(&bond));
        if self.bonds.is_full() {
            self.bonds.remove(0);
        }
        let _ = self.bonds.push(bond);
    }
}

struct State {
    store: Store,
    /// New devices may pair until then.
    pair_until: Option<Instant>,
}

static STATE: Mutex<CriticalSectionRawMutex, RefCell<State>> =
    Mutex::new(RefCell::new(State { store: Store { enabled: false, bonds: heapless::Vec::new() }, pair_until: None }));

/// Something in `STATE` or `SUSPENDED` changed; only the BLE task waits on it.
static CHANGED: Signal<CriticalSectionRawMutex, ()> = Signal::new();
/// Low battery: stay off the air whatever the setting.
static SUSPENDED: AtomicBool = AtomicBool::new(false);

fn with<R>(f: impl FnOnce(&mut State) -> R) -> R {
    STATE.lock(|s| f(&mut s.borrow_mut()))
}

/// Install the state loaded from flash. Called at boot, before [`run`].
pub(crate) fn init(b: &[u8; STORED_LEN]) {
    if let Some(s) = Store::from_bytes(b) {
        with(|st| st.store = s);
    }
}

/// The state to store (see `storage`).
pub(crate) fn to_bytes() -> [u8; STORED_LEN] {
    with(|s| s.store.to_bytes())
}

pub(crate) fn suspend(on: bool) {
    SUSPENDED.store(on, Ordering::Relaxed);
    CHANGED.signal(());
}

fn on() -> bool {
    !SUSPENDED.load(Ordering::Relaxed) && with(|s| s.store.enabled)
}

/// Commands from the USB host.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Command {
    Off,
    On,
    /// Turn on and let a new device pair.
    Pair,
    /// Forget all devices.
    Unpair,
    Status,
}

/// Carry out a command. Returns whether the state must be saved.
pub(crate) fn command(c: Command) -> bool {
    let save = with(|s| {
        let old = s.store.clone();
        match c {
            Command::Off => {
                s.store.enabled = false;
                s.pair_until = None;
            }
            Command::On => s.store.enabled = true,
            Command::Pair => {
                s.store.enabled = true;
                s.pair_until = Some(Instant::now() + Duration::from_secs(PAIR_WINDOW_S));
            }
            Command::Unpair => s.store.bonds.clear(),
            Command::Status => {}
        }
        s.store != old
    });
    if c != Command::Status {
        CHANGED.signal(());
    }
    save
}

/// Status for the host: on/off, number of paired devices.
pub(crate) fn status() -> [u8; 2] {
    with(|s| [s.store.enabled as u8, s.store.bonds.len() as u8])
}

/// May a new device pair now? The PIN is shown on USB, so somebody must be there.
fn pairing_open() -> bool {
    rnode::console_active() && with(|s| s.pair_until.is_some_and(|t| Instant::now() < t))
}

fn is_bonded(b: &Bond) -> bool {
    with(|s| s.store.bonds.contains(b))
}

// ---- BLE ----

/// Data bytes per write / notification: ATT MTU 247 minus its 3-byte header.
const CHUNK: usize = 244;

#[gatt_server]
struct Server {
    uart: Uart,
}

/// Nordic UART Service, named from the device's side: the host writes `rx`
/// and gets `tx` as notifications.
#[gatt_service(uuid = "6e400001-b5a3-f393-e0a9-e50e24dcca9e")]
struct Uart {
    #[characteristic(
        uuid = "6e400002-b5a3-f393-e0a9-e50e24dcca9e",
        write,
        write_without_response,
        permissions(authenticated)
    )]
    rx: heapless::Vec<u8, CHUNK>,
    #[characteristic(uuid = "6e400003-b5a3-f393-e0a9-e50e24dcca9e", read, notify, permissions(authenticated))]
    tx: heapless::Vec<u8, CHUNK>,
}

/// The service UUID as sent on air (little endian), for advertising.
const NUS_UUID: [u8; 16] = 0x6e400001_b5a3_f393_e0a9_e50e24dcca9e_u128.to_le_bytes();

type Conn<'a, 'b> = GattConnection<'a, 'b, DefaultPacketPool>;

/// Returns once Bluetooth is on. Boards whose controller draws power while
/// idle can wait here before starting it.
pub async fn wait_enabled() {
    while !on() {
        CHANGED.wait().await;
    }
}

/// Run Bluetooth forever (it only advertises while enabled). `node_id` gives
/// the device its fixed address and its name, "RNode XXXX" (RNode apps look
/// for that prefix).
pub async fn run<C: Controller>(controller: C, node_id: u32) -> ! {
    let id = node_id.to_le_bytes();
    // Static random address: the two top bits must be 1.
    let address = Address::random([id[0], id[1], id[2], id[3], 0x4C, 0xF2]);
    let mut name: heapless::String<10> = heapless::String::new();
    let _ = write!(name, "RNode {:04X}", node_id as u16);

    // One connection, two L2CAP channels (signalling and ATT), one
    // advertising set, one spare bond: a new one is added before we drop the oldest.
    let mut resources: HostResources<DefaultPacketPool, 1, 2, 1, { MAX_BONDS + 1 }> = HostResources::new();
    let stack = trouble_host::new(controller, &mut resources)
        .set_random_address(address)
        .set_io_capabilities(IoCapabilities::DisplayOnly)
        .build();
    for b in &with(|s| s.store.bonds.clone()) {
        let _ = stack.add_bond_information(b.into());
    }
    let mut runner = stack.runner();
    let mut peripheral = stack.peripheral();
    let gap = PeripheralConfig { name: &name, appearance: &appearance::UNKNOWN };
    // Fails only if the attribute table above doesn't fit its generated size.
    let server = Server::new_with_config(GapConfig::Peripheral(gap)).expect("GATT table");

    let host = async {
        loop {
            if let Err(e) = runner.run().await {
                warn!("bluetooth error: {:?}", e);
            }
            Timer::after_secs(1).await;
        }
    };
    let serve = async {
        loop {
            forget_removed(&stack);
            if !on() {
                CHANGED.wait().await;
                continue;
            }
            match select(advertise(&name, &mut peripheral, &server), CHANGED.wait()).await {
                Either::First(Ok(conn)) => connection(&server, &conn).await,
                Either::First(Err(e)) => {
                    warn!("bluetooth advertising failed: {:?}", e);
                    Timer::after_secs(1).await;
                }
                Either::Second(()) => {}
            }
        }
    };
    join(host, serve).await.1
}

/// Drop bonds from the BLE stack that we don't have (any more): unpaired,
/// pushed out by a newer one, or made by a pairing we refused.
fn forget_removed<C: Controller>(stack: &Stack<'_, C, DefaultPacketPool>) {
    let gone: heapless::Vec<Identity, { MAX_BONDS + 1 }> =
        stack.with_bond_information(|all| all.iter().filter(|b| !is_bonded(&(*b).into())).map(|b| b.identity).collect());
    for i in gone {
        let _ = stack.remove_bond_information(i);
    }
}

async fn advertise<'v, 's, C: Controller>(
    name: &str,
    peripheral: &mut Peripheral<'v, C, DefaultPacketPool>,
    server: &'s Server<'v>,
) -> Result<Conn<'v, 's>, BleHostError<C::Error>> {
    // The 128-bit UUID leaves no room for the name, which goes in the scan response.
    let (mut adv, mut scan) = ([0u8; 31], [0u8; 31]);
    let flags = AdStructure::Flags(LE_GENERAL_DISCOVERABLE | BR_EDR_NOT_SUPPORTED);
    let n = AdStructure::encode_slice(&[flags, AdStructure::CompleteServiceUuids128(&[NUS_UUID])], &mut adv)?;
    let m = AdStructure::encode_slice(&[AdStructure::CompleteLocalName(name.as_bytes())], &mut scan)?;
    let data = Advertisement::ConnectableScannableUndirected { adv_data: &adv[..n], scan_data: &scan[..m] };
    let params = AdvertisementParameters {
        interval_min: Duration::from_millis(250),
        interval_max: Duration::from_millis(300),
        ..Default::default()
    };
    let advertiser = peripheral.advertise(&params, data).await?;
    Ok(advertiser.accept().await?.with_attribute_server(server)?)
}

fn authenticated(conn: &Conn<'_, '_>) -> bool {
    conn.raw().security_level().is_ok_and(|l| l.authenticated())
}

/// Serve one connected device until it leaves or must go.
async fn connection(server: &Server<'_>, conn: &Conn<'_, '_>) {
    let _ = conn.raw().set_bondable(pairing_open());
    // Between the GATT events and the KISS decoder, which can wait for the
    // radio: BLE events must keep being handled meanwhile.
    let rx: Pipe<NoopRawMutex, 1024> = Pipe::new();
    let input = async {
        let mut input = Input::ble();
        let mut buf = [0u8; 64];
        loop {
            let n = rx.read(&mut buf).await;
            input.feed(&buf[..n]).await;
        }
    };
    let output = async {
        let mut buf = [0u8; CHUNK];
        loop {
            let max = (conn.raw().att_mtu() as usize).saturating_sub(3).clamp(1, CHUNK);
            let n = rnode::BLE_OUT.read(&mut buf[..max]).await;
            if server.uart.tx.notify_raw(conn, &buf[..n], false).await.is_err() {
                return;
            }
        }
    };
    let auth_timeout = async {
        loop {
            Timer::after_secs(AUTH_TIMEOUT_S).await;
            if authenticated(conn) {
                core::future::pending::<()>().await;
            }
            if !pairing_open() {
                return;
            }
        }
    };
    let changed = async {
        loop {
            CHANGED.wait().await;
            // Turned off, or this device was unpaired (no bonds left).
            if !on() || (authenticated(conn) && status()[1] == 0) {
                return;
            }
            let _ = conn.raw().set_bondable(pairing_open());
        }
    };
    select(select4(events(server, conn, &rx), input, output, auth_timeout), changed).await;

    rnode::ble_disconnected();
    if conn.raw().is_connected() {
        conn.raw().disconnect();
        let gone = async { while !matches!(conn.next().await, GattConnectionEvent::Disconnected { .. }) {} };
        let _ = with_timeout(Duration::from_secs(5), gone).await;
    }
}

/// Handle BLE events; returns when the device left or must be disconnected.
async fn events(server: &Server<'_>, conn: &Conn<'_, '_>, rx: &Pipe<NoopRawMutex, 1024>) {
    loop {
        match conn.next().await {
            GattConnectionEvent::Disconnected { .. } => return,
            GattConnectionEvent::PassKeyDisplay(pin) => {
                if !pairing_open() {
                    return;
                }
                rnode::pairing(rnode::Pairing::Pin(pin.value()));
            }
            GattConnectionEvent::PairingComplete { security_level, bond } => {
                // Without a PIN ("just works") the level is not authenticated.
                let Some(bond) = bond.filter(|_| security_level.authenticated() && pairing_open()) else {
                    return;
                };
                with(|s| {
                    s.store.add((&bond).into());
                    s.pair_until = None;
                });
                rnode::pairing(rnode::Pairing::Done);
                REQUESTS.send(Request::SaveBle { reply: false }).await;
            }
            GattConnectionEvent::PairingFailed(_) => {
                // One attempt per "pair" command.
                if pairing_open() {
                    rnode::pairing(rnode::Pairing::Failed);
                    with(|s| s.pair_until = None);
                }
                return;
            }
            GattConnectionEvent::Gatt { event } => {
                let mut data: heapless::Vec<u8, CHUNK> = heapless::Vec::new();
                if let GattEvent::Write(w) = &event
                    && w.handle() == server.uart.rx.handle
                    && authenticated(conn)
                {
                    w.with_data(|_, d| {
                        let _ = data.extend_from_slice(d);
                    });
                }
                // Also answers requests refused for lack of authentication,
                // which makes the phone start pairing.
                if let Ok(reply) = event.accept() {
                    reply.send().await;
                }
                rx.write_all(&data).await;
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bond(n: u8) -> Bond {
        Bond { addr_kind: 1, addr: [n; 6], irk: n as u128 * 3, ltk: u128::MAX - n as u128 }
    }

    #[test]
    fn store_roundtrip_and_rejects() {
        let mut s = Store { enabled: true, bonds: heapless::Vec::new() };
        assert_eq!(Store::from_bytes(&s.to_bytes()), Some(s.clone()));
        (1..=MAX_BONDS as u8).for_each(|n| s.add(bond(n)));
        let b = s.to_bytes();
        assert_eq!(STORED_LEN % 4, 0);
        assert_eq!(Store::from_bytes(&b), Some(s));
        assert_eq!(Store::from_bytes(&[0xFF; STORED_LEN]), None); // erased flash
        let mut bad = b;
        bad[30] ^= 1;
        assert_eq!(Store::from_bytes(&bad), None);
    }

    #[test]
    fn oldest_bond_dropped_and_repairing_replaces() {
        let mut s = Store { enabled: true, bonds: heapless::Vec::new() };
        (1..=MAX_BONDS as u8 + 1).for_each(|n| s.add(bond(n)));
        assert_eq!(s.bonds.len(), MAX_BONDS);
        assert_eq!(s.bonds[0], bond(2));
        s.add(Bond { ltk: 7, ..bond(3) });
        assert_eq!(s.bonds.len(), MAX_BONDS);
        assert_eq!(s.bonds.last().unwrap().ltk, 7);
        assert!(!s.bonds.contains(&bond(3)));
    }

    #[test]
    fn bond_conversion() {
        for b in [bond(5), Bond { irk: 0, ..bond(6) }] {
            assert_eq!(Bond::from(&BondInformation::from(&b)), b);
        }
    }
}
