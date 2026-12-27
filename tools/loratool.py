#!/usr/bin/env python3
"""Configure a loratool board over its serial port.

Talks KISS to the board: loratool's commands travel in KISS SetHardware
(0x06) frames, see loratool-core/src/rnode.rs. Needs pyserial.

  loratool.py PORT info
  loratool.py PORT set freq 869.618 bw 62.5 sf 8 cr 5
  loratool.py PORT preset                  (list)
  loratool.py PORT preset mc-eu-uk-narrow
  loratool.py PORT send hello
  loratool.py PORT bluetooth on | off | pair | unpair | status
  loratool.py PORT reticulum status | transport on | announce on | allow ADDRESS
  loratool.py PORT clear | save | reboot | dfu

Changes are applied and saved unless --no-save is given.
"""

import argparse
import hashlib
import math
import multiprocessing
import struct
import sys
import time

import serial

FEND, FESC, TFEND, TFESC = 0xC0, 0xDB, 0xDC, 0xDD
CMD_HW, CMD_LEAVE = 0x06, 0x0A
HW_INFO, HW_GET, HW_SET, HW_SAVE, HW_SEND, HW_REBOOT, HW_BOOTLOADER, HW_BLUETOOTH, HW_PAIRING, HW_ALLOW = range(1, 11)
BLUETOOTH = {"off": b"\0", "on": b"\1", "pair": b"\2", "unpair": b"\3", "status": b""}
PAIR_WINDOW_S = 120  # ble.rs

BANDWIDTHS_HZ = [7_810, 10_420, 15_630, 20_830, 31_250, 41_670, 62_500, 125_000, 250_000, 500_000]
TEXT_MAX = 255 - 7  # text.rs: MAX_LEN = 255 - HEADER

# Named presets: (name, label, freq Hz, bw Hz, sf, cr, sync word, preamble,
# duty % of the band: 0 = no limit, None = unknown (kept)).
# MeshCore (mc-*): suggested presets from https://api.meshcore.nz/api/v1/config,
# sync 0x12; preamble 32 up to SF8, else 16 (preambleLengthForSF in MeshCore's
# RadioLibWrappers.h, checked 2026-12-27).
# Meshtastic (mt-*): modemPresetToParams (MeshRadio.h), sync 0x2B, default
# channel slot of each preset; only EU_868 and US. Duty from Meshtastic's
# region table (EU 10%, TH 10%, US/ANZ/BR none). Fetched 2026-12-17.
PRESETS = [
    ("mc-australia", "Australia", 915_800_000, 250_000, 10, 5, 0x12, 16, 0),
    ("mc-australia-narrow", "Australia (Narrow)", 916_575_000, 62_500, 7, 7, 0x12, 32, 0),
    ("mc-australia-mid", "Australia (Mid)", 915_075_000, 125_000, 9, 5, 0x12, 16, 0),
    ("mc-australia-sa-wa", "Australia: SA, WA", 923_125_000, 62_500, 8, 8, 0x12, 32, 0),
    ("mc-australia-qld", "Australia: QLD", 923_125_000, 62_500, 8, 5, 0x12, 32, 0),
    ("mc-brazil", "Brazil", 923_125_000, 62_500, 8, 8, 0x12, 32, 0),
    ("mc-canada", "Canada", 910_525_000, 62_500, 7, 5, 0x12, 32, 0),
    ("mc-costa-rica", "Costa Rica", 910_525_000, 125_000, 11, 5, 0x12, 16, None),
    ("mc-eu-uk-narrow", "EU/UK (Narrow)", 869_618_000, 62_500, 8, 8, 0x12, 32, 10),
    ("mc-eu-uk-deprecated", "EU/UK (Deprecated)", 869_525_000, 250_000, 11, 5, 0x12, 16, 10),
    ("mc-czech-republic-narrow", "Czech Republic (Narrow)", 869_432_000, 62_500, 7, 5, 0x12, 32, 10),
    ("mc-eu-433mhz-long-range", "EU 433MHz (Long Range)", 433_650_000, 250_000, 11, 5, 0x12, 16, 10),
    ("mc-eu-433mhz-narrow", "EU 433MHz (Narrow)", 433_650_000, 62_500, 8, 8, 0x12, 32, 10),
    ("mc-hungary", "Hungary", 869_618_000, 62_500, 7, 5, 0x12, 32, 10),
    ("mc-netherlands", "Netherlands", 869_618_000, 62_500, 7, 5, 0x12, 32, 10),
    ("mc-netherlands-limburg", "Netherlands (Limburg)", 869_618_000, 62_500, 8, 8, 0x12, 32, 10),
    ("mc-new-zealand-narrow", "New Zealand (Narrow)", 917_375_000, 62_500, 7, 5, 0x12, 32, 0),
    ("mc-new-zealand-gisborne", "New Zealand (Gisborne)", 917_375_000, 250_000, 11, 5, 0x12, 16, 0),
    ("mc-portugal-433", "Portugal 433", 433_375_000, 62_500, 9, 6, 0x12, 16, 10),
    ("mc-portugal-868", "Portugal 868", 869_618_000, 62_500, 7, 6, 0x12, 32, 10),
    ("mc-slovakia", "Slovakia", 869_618_000, 62_500, 7, 5, 0x12, 32, 10),
    ("mc-switzerland", "Switzerland", 869_618_000, 62_500, 8, 8, 0x12, 32, 10),
    ("mc-thailand", "Thailand", 921_000_000, 62_500, 7, 5, 0x12, 32, 10),
    ("mc-usa", "USA", 910_525_000, 62_500, 7, 5, 0x12, 32, 0),
    ("mc-usa-southern-california", "USA - Southern California", 927_875_000, 62_500, 7, 5, 0x12, 32, 0),
    ("mc-vietnam-narrow", "Vietnam (Narrow)", 920_250_000, 62_500, 8, 5, 0x12, 32, None),
    ("mc-vietnam-deprecated", "Vietnam (Deprecated)", 920_250_000, 250_000, 11, 5, 0x12, 16, None),
    ("mt-shortfast-eu868", "Meshtastic ShortFast (EU_868)", 869_525_000, 250_000, 7, 5, 0x2B, 16, 10),
    ("mt-shortslow-eu868", "Meshtastic ShortSlow (EU_868)", 869_525_000, 250_000, 8, 5, 0x2B, 16, 10),
    ("mt-mediumfast-eu868", "Meshtastic MediumFast (EU_868)", 869_525_000, 250_000, 9, 5, 0x2B, 16, 10),
    ("mt-mediumslow-eu868", "Meshtastic MediumSlow (EU_868)", 869_525_000, 250_000, 10, 5, 0x2B, 16, 10),
    ("mt-longfast-eu868", "Meshtastic LongFast (EU_868)", 869_525_000, 250_000, 11, 5, 0x2B, 16, 10),
    ("mt-longmod-eu868", "Meshtastic LongMod (EU_868)", 869_587_500, 125_000, 11, 8, 0x2B, 16, 10),
    ("mt-longslow-eu868", "Meshtastic LongSlow (EU_868)", 869_462_500, 125_000, 12, 8, 0x2B, 16, 10),
    ("mt-shortturbo-us", "Meshtastic ShortTurbo (US)", 926_750_000, 500_000, 7, 5, 0x2B, 16, 0),
    ("mt-shortfast-us", "Meshtastic ShortFast (US)", 918_875_000, 250_000, 7, 5, 0x2B, 16, 0),
    ("mt-shortslow-us", "Meshtastic ShortSlow (US)", 920_625_000, 250_000, 8, 5, 0x2B, 16, 0),
    ("mt-mediumfast-us", "Meshtastic MediumFast (US)", 913_125_000, 250_000, 9, 5, 0x2B, 16, 0),
    ("mt-mediumslow-us", "Meshtastic MediumSlow (US)", 914_875_000, 250_000, 10, 5, 0x2B, 16, 0),
    ("mt-longfast-us", "Meshtastic LongFast (US)", 906_875_000, 250_000, 11, 5, 0x2B, 16, 0),
    ("mt-longmod-us", "Meshtastic LongMod (US)", 902_687_500, 125_000, 11, 8, 0x2B, 16, 0),
    ("mt-longslow-us", "Meshtastic LongSlow (US)", 905_312_500, 125_000, 12, 8, 0x2B, 16, 0),
    ("mt-longturbo-us", "Meshtastic LongTurbo (US)", 908_750_000, 500_000, 11, 8, 0x2B, 16, 0),
]


# ---- Settings: the board's flash layout (settings.rs, LAYOUT 4) ----

MAGIC, LAYOUT = b"LRS", 4
REPEAT, TRANSPORT = 1, 2  # "forward"
RXSLEEP = 4  # stored in the same byte
ANNOUNCE = 1800  # "announce" on (0 = off)
FIELDS = "<IIBBBbHHIBBBB"  # bytes 4..28
NAMES = ["freq", "bw", "sf", "cr", "sync", "power", "preamble",
         "_rxpre",  # only read by older firmware
         "announce", "forward", "duty", "presetduty_off", "csma"]


def fnv1a(data):
    h = 0x811C9DC5
    for b in data:
        h = ((h ^ b) * 0x01000193) & 0xFFFFFFFF
    return h


def decode(b):
    if len(b) != 32 or b[:3] != MAGIC or b[3] != LAYOUT:
        sys.exit("board uses another settings layout: update this tool")
    s = dict(zip(NAMES, struct.unpack(FIELDS, b[4:28])))
    s["rxsleep"] = s["forward"] & RXSLEEP
    s["forward"] &= ~RXSLEEP
    return s


def encode(s):
    s = {**s, "forward": s["forward"] | s["rxsleep"]}
    body = MAGIC + bytes([LAYOUT]) + struct.pack(FIELDS, *(s[n] for n in NAMES))
    return body + struct.pack("<I", fnv1a(body))


def fmt(s):
    unset = lambda v, f: "unset" if v == 0 else f(v)
    return " ".join([
        "freq=" + unset(s["freq"], lambda v: f"{v / 1e6:.3f} MHz"),
        "bw=" + unset(s["bw"], lambda v: f"{v / 1e3:g} kHz"),
        "sf=" + unset(s["sf"], str),
        "cr=" + unset(s["cr"], lambda v: f"4/{v}"),
        f"sync=0x{s['sync']:02x}", "preamble=" + (f"{rnode_preamble(s)} (auto)" if s["forward"] == TRANSPORT and not missing(s) else str(s["preamble"])),
        f"power={s['power']} dBm",
        "announce=" + ("on" if s["announce"] else "off"),
        "repeat=" + ("on" if s["forward"] == REPEAT else "off"),
        "transport=" + ("on" if s["forward"] == TRANSPORT else "off"),
        "duty=" + ("off" if s["duty"] == 0 else f"{s['duty']}%"),
        "presetduty=" + ("off" if s["presetduty_off"] else "on"),
        "access=" + ("csma" if s["csma"] else "cad"),
        "rxsleep=" + ("on" if s["rxsleep"] else "off"),
    ])


# ---- INFO: status record (status.rs layout) + radio state + radio errors
# + airtime used in the last hour + version (+ 0, transport id, paths, links, forwarded) ----

RESET = ["unknown", "power-on", "reset pin", "watchdog", "software", "lockup"]
RADIO = ["on", "off (not configured)", "off (low battery)",
         "FAILED: doesn't start, the board tries again every minute",
         "on, sleeping between listening windows"]


def fmt_info(r, settings):
    (_, fw, node, up, mv, rx, txc, dup, crc, hdr, qfull, cad, temp, rst, wdt,
     lbs, lbt, duty_drops) = struct.unpack("<3s3sIIH7IhBHIII", r[:61])
    radio = r[61]
    errs, air_ms = struct.unpack("<II", r[62:70])
    version, _, transport = r[70:].partition(b"\0")
    duty = settings["duty"]
    budget = "no duty-cycle limit" if duty == 0 else f"of {duty * 36} s allowed ({duty}%)"
    d, rem = divmod(up, 86400)
    h, rem = divmod(rem, 3600)
    return "\n".join([
        f"loratool {version.decode(errors='replace')}  node id {node:08x}",
        f"uptime      {d}d {h:02}:{rem // 60:02}:{rem % 60:02}",
        f"radio       {RADIO[radio] if radio < len(RADIO) else radio}",
        "battery     " + ("unknown" if mv == 0xFFFF else f"{mv} mV"),
        "temperature " + ("unknown" if temp == 0x7FFF else f"{temp / 4:g} °C"),
        f"last reset  {RESET[rst] if rst < len(RESET) else rst}, watchdog resets {wdt}",
        f"low battery {lbs} shutdowns, {lbt} s off",
        f"radio errs  {errs} (re-inits)",
        f"received    {rx} ok, {crc} CRC errors, {hdr} header errors, {dup} duplicates",
        f"sent        {txc}, {cad} CAD busy back-offs",
        f"dropped     {qfull} queue full, {duty_drops} duty-cycle limit",
        f"airtime     {air_ms / 1000:.1f} s in the last hour, {budget}",
    ] + ([f"transport   id {transport[:16].hex()}, {transport[16]} paths, {transport[17]} links, "
          f"{int.from_bytes(transport[18:22], 'little')} packets forwarded"] if len(transport) == 22 else []))


def missing(s):
    return [k for k in ("freq", "bw", "sf", "cr") if s[k] == 0]


# ---- Value parsing (what `set` accepts) ----

def on_off(v):
    if v in ("on", "1", "true", "yes"):
        return 1
    if v in ("off", "0", "false", "no"):
        return 0
    raise ValueError("use on or off")


def parse_freq(v):
    f = float(v)
    return int(round(f * 1e6)) if f < 10_000 else int(f)


def parse_bw(v):
    f = float(v)
    hz = f if f >= 1000 else f * 1000
    for b in BANDWIDTHS_HZ:
        if abs(hz - b) <= b / 100:
            return b
    raise ValueError("bw must be one of 7.8 10.4 15.6 20.8 31.25 41.7 62.5 125 250 500 kHz")


def parse_cr(v):
    return int(v.split("/")[-1])


def parse_duty(v):
    v = v.rstrip("%")
    return 0 if v == "off" else int(v)


def parse_access(v):
    if v not in ("cad", "csma"):
        raise ValueError("access must be cad or csma")
    return int(v == "csma")


SETTERS = {
    "freq": ("freq", parse_freq),
    "bw": ("bw", parse_bw),
    "sf": ("sf", int),
    "cr": ("cr", parse_cr),
    "sync": ("sync", lambda v: int(v, 0)),
    "preamble": ("preamble", int),
    "power": ("power", int),
    "repeat": ("forward", lambda v: REPEAT * on_off(v)),
    "duty": ("duty", parse_duty),
    "presetduty": ("presetduty_off", lambda v: 1 - on_off(v)),
    "access": ("csma", parse_access),
    "rxsleep": ("rxsleep", lambda v: RXSLEEP * on_off(v)),
}

SET_HELP = """keys:
  freq <MHz|Hz>        e.g. 869.618
  bw <kHz|Hz>          7.8 10.4 15.6 20.8 31.25 41.7 62.5 125 250 500
  sf <7..12>           spreading factor
  cr <5..8|4/5..4/8>   coding rate
  sync <byte>          legacy sync word, e.g. 0x12
  preamble <n>         preamble symbols the network uses, 6..1000 (automatic in
                       transport mode)
  power <dBm>          -9..22
  repeat <on|off>      retransmit received frames (blind repeater), instead of
                       Reticulum transport
  duty <percent|off>   max share of each hour spent transmitting
  presetduty <on|off>  `preset` also sets the band's duty limit
  access <cad|csma>    channel access: back-off + CAD, or RNode-style CSMA
  rxsleep <on|off>     let the radio sleep between checks for a preamble, if the
                       network's is long enough (see `info`)
Reticulum settings are under: reticulum"""

RETICULUM_HELP = """actions:
  status               the node's own address and these settings
  transport <on|off>   Reticulum transport node, instead of repeat
  announce <on|off>    announce the node's own address
  confirm <off|contacts|on>
                       confirm ("delivered") messages sent to the node's own
                       address by allowed contacts, or by anyone
  allow <address>      trust this LXMF address for the time, and read its messages
  remove <address>     stop trusting it"""


# ---- KISS link to the board ----

class Board:
    def __init__(self, port, timeout):
        s = serial.Serial()
        s.port, s.baudrate, s.timeout = port, 115200, 0.05
        # Leave DTR and RTS as the OS sets them (both on at once): ESP32
        # auto-reset circuits reset the chip when only one of them is on,
        # which is what clearing them one after the other does.
        s.open()
        self.s, self.timeout, self.buf = s, timeout, bytearray()
        self.sync()

    def sync(self):
        """Wait until the board answers (in case it was booting, e.g. after
        another program reset it): ping with GET until a reply comes."""
        end = time.time() + self.timeout
        while time.time() < end:
            self.frame(CMD_HW, bytes([HW_GET]))
            t = time.time() + 0.5
            while time.time() < t:
                self.buf += self.s.read(4096)
                if any(f[:2] == bytes([CMD_HW, HW_GET]) for f in self.frames()):
                    return
        sys.exit("no reply from the board (not loratool, wrong port, or in use over Bluetooth?)")

    def frame(self, cmd, data=b""):
        esc = bytearray()
        for c in data:
            esc += bytes([FESC, TFEND]) if c == FEND else bytes([FESC, TFESC]) if c == FESC else bytes([c])
        self.s.write(bytes([FEND, cmd]) + bytes(esc) + bytes([FEND]))

    def frames(self):
        """Complete KISS frames received so far (bytes before the first FEND,
        e.g. queued log text, are dropped)."""
        out = []
        while True:
            start = self.buf.find(FEND)
            if start < 0:
                self.buf.clear()
                return out
            end = self.buf.find(FEND, start + 1)
            if end < 0:
                del self.buf[:start]
                return out
            raw, self.buf = bytes(self.buf[start + 1:end]), self.buf[end:]
            if raw:
                data, e = bytearray(), False
                for c in raw:
                    if e:
                        data.append(FEND if c == TFEND else FESC if c == TFESC else c)
                        e = False
                    elif c == FESC:
                        e = True
                    else:
                        data.append(c)
                out.append(bytes(data))

    def hw(self, op, data=b""):
        """Send a SetHardware command; return the reply data or exit with the
        board's error."""
        self.frame(CMD_HW, bytes([op]) + data)
        return self.reply(op, self.timeout, "no reply from the board (not loratool, or wrong port?)")

    def reply(self, op, timeout, error):
        end = time.time() + timeout
        while time.time() < end:
            self.buf += self.s.read(4096)
            for f in self.frames():
                if len(f) >= 3 and f[0] == CMD_HW and f[1] == op:
                    if f[2] != 0:
                        sys.exit("board: " + f[3:].decode(errors="replace"))
                    return f[3:]
        sys.exit(error)

    def close(self, leave=True):
        if leave:
            self.s.write_timeout = 1  # don't get stuck on a frozen board
            try:
                self.frame(CMD_LEAVE, b"\xff")  # back to text logs
                time.sleep(0.1)
            except serial.SerialTimeoutException:
                self.s.reset_output_buffer()  # else closing waits for it
        self.s.close()


def rnode_preamble(s):
    """Preamble symbols RNodes send with these settings (rnode.rs)."""
    symbol_ms = (1 << s["sf"]) / s["bw"] * 1000
    bitrate = s["sf"] * 4 / s["cr"] / symbol_ms * 1000
    return max(18, math.ceil((6 if bitrate > 30_000 else 24) / symbol_ms))


def warn(text):
    print("WARNING: " + text, file=sys.stderr)


def warn_cad(s, mode):
    if not s["csma"]:
        warn(f"access=cad can lose packets that arrive just before sending; RNodes use CSMA. "
             f"For {mode}: set access csma (uses more power)")


def warn_forward(s):
    """Settings that lose RNode packets."""
    if s["forward"] == TRANSPORT and not missing(s):
        warn_cad(s, "transport mode")


def apply(b, s, save):
    b.hw(HW_SET, encode(s))
    m = missing(s)
    if save:
        b.hw(HW_SAVE)
    state = "saved" if save else "applied, not saved"
    if m:
        print(f"{state}; radio OFF until set: {' '.join(m)}")
        if save:
            print("(incomplete settings: the stored ones were erased)")
    else:
        print(f"{state}: {fmt(s)}")
    warn_forward(s)


def bluetooth(b, action):
    on, bonds = b.hw(HW_BLUETOOTH, BLUETOOTH[action])
    print(f"bluetooth {'on' if on else 'off'}, {bonds} paired")
    if action in ("on", "pair"):
        warn_cad(decode(b.hw(HW_GET)), "RNode mode")
    if action != "pair":
        return
    print("now pair with \"RNode XXXX\" from the phone or PC (Ctrl-C to cancel)")
    while True:
        r = b.reply(HW_PAIRING, PAIR_WINDOW_S, "nobody paired in time")
        if not r:
            print("paired")
            return
        print(f"PIN: {int.from_bytes(r, 'big'):06}")


# ---- The node's own Reticulum address (rns/own.rs) ----

CONTACTS_MAX = 8
STAMP_LEN = 14
STAMP_TARGET = (0x2D413CCCF << 199).to_bytes(32, "big")  # stamp.rs: ANNOUNCE
STAMP_CHUNK = 200_000


def stamp_hash(material, stamp):
    return hashlib.sha256(material + stamp).digest()


def search_stamp(job):
    material, start = job
    base = hashlib.sha256(material)
    for n in range(start, start + STAMP_CHUNK):
        stamp = n.to_bytes(STAMP_LEN, "little")
        h = base.copy()
        h.update(stamp)
        if h.digest() <= STAMP_TARGET:
            return stamp
    return None


def make_stamp(material):
    """The proof of work Reticulum wants on announces: about 12 million
    hashes, needed once per board."""
    print("calculating the proof of work for the node's address (only once)...")
    jobs = ((material, n * STAMP_CHUNK) for n in range(1 << 20))
    with multiprocessing.Pool() as pool:
        return next(s for s in pool.imap_unordered(search_stamp, jobs) if s)


def own_address(b, new=None):
    """The node's own address; `new` = (stamp, confirm, contacts) to set."""
    r = b.hw(HW_ALLOW, b"" if new is None else new[0] + bytes([new[1]]) + b"".join(new[2]))
    n = 64 + 16 + STAMP_LEN
    contacts = [r[i:i + 16] for i in range(n + 5, len(r), 16)]
    return r[:64], r[64:80], r[80:n], int.from_bytes(r[n:n + 4], "little"), r[n + 4], contacts


CONFIRM = {"off": 0, "on": 1, "contacts": 2}  # own.rs: Confirm


def stamped(own, public, stamp):
    """`stamp` if it's good for this address, otherwise a new one."""
    material = own + public + hashlib.sha256(b"lxmf.delivery").digest()[:10]
    return stamp if stamp_hash(material, stamp) <= STAMP_TARGET else make_stamp(material)


def prepare_announce(b):
    """Without the proof of work the node doesn't announce."""
    public, own, stamp, _, confirm, contacts = own_address(b)
    new = stamped(own, public, stamp)
    if new != stamp:
        own_address(b, (new, confirm, contacts))


def parse_address(v):
    try:
        address = bytes.fromhex(v.strip("<>"))
    except ValueError:
        address = b""
    if len(address) != 16:
        raise ValueError("an address is 32 hex digits")
    return address


def parse_confirm(v):
    if v not in CONFIRM:
        raise ValueError("use off, on or contacts")
    return CONFIRM[v]


RETICULUM = {"transport": on_off, "announce": on_off, "confirm": parse_confirm,
             "allow": parse_address, "remove": parse_address}


def reticulum(b, action, value, save):
    """Change one thing; `value` is already parsed (see RETICULUM)."""
    if action in ("transport", "announce"):
        s = decode(b.hw(HW_GET))
        if action == "announce":
            s["announce"] = ANNOUNCE * value
        elif value or s["forward"] == TRANSPORT:  # off must not turn off repeat
            s["forward"] = TRANSPORT * value
        apply(b, s, save)
        if action == "announce" and value:
            prepare_announce(b)
        return
    public, own, stamp, _, confirm, contacts = own_address(b)
    if action == "confirm":
        confirm = value
    elif action == "remove":
        if value not in contacts:
            sys.exit("not in the list")
        contacts.remove(value)
    else:
        if value == own:
            sys.exit("that's the node's own address")
        if value not in contacts:
            contacts.append(value)
        if len(contacts) > CONTACTS_MAX:
            sys.exit(f"at most {CONTACTS_MAX} contacts")
        stamp = stamped(own, public, stamp)
    own_address(b, (stamp, confirm, contacts))
    print("saved")
    reticulum_status(b)


def reticulum_status(b):
    s = decode(b.hw(HW_GET))
    _, own, stamp, clock, confirm, contacts = own_address(b)
    print(f"node address  {own.hex()}")
    print("transport     " + ("on" if s["forward"] == TRANSPORT else "off"))
    print("announce      " + ("off" if not s["announce"] else "on" if any(stamp) else
                              "on, but silent without its proof of work: reticulum announce on"))
    print("confirm       " + ["off", "on, from anyone", "only allowed contacts"][confirm])
    for c in contacts:
        print(f"allowed       {c.hex()}")
    if not contacts:
        print("allowed       nobody")
    if clock:
        print("time          " + time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(clock)))
    else:
        print("time          unknown until it hears an announce from an allowed contact")


def main():
    p = argparse.ArgumentParser(description="Configure a loratool board over USB serial.",
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("port", help="serial port, e.g. /dev/ttyACM0")
    p.add_argument("--no-save", action="store_true", help="apply changes without saving them")
    p.add_argument("--timeout", type=float, default=5.0, help="reply timeout in seconds")
    sub = p.add_subparsers(dest="cmd")
    sub.add_parser("info", help="version, uptime, battery, resets, counters, settings")
    sp = sub.add_parser("set", help="change settings: set KEY VALUE [KEY VALUE ...]",
                        epilog=SET_HELP, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp.add_argument("pairs", nargs="*", metavar="KEY VALUE")
    pp = sub.add_parser("preset", help="list presets, or apply one")
    pp.add_argument("name", nargs="?")
    bt = sub.add_parser("bluetooth", help="Bluetooth on/off, pair a device, forget all devices")
    bt.add_argument("action", nargs="?", choices=BLUETOOTH)
    rp = sub.add_parser("reticulum", help="Reticulum: status, transport, announce, confirm, contacts",
                        epilog=RETICULUM_HELP, formatter_class=argparse.RawDescriptionHelpFormatter)
    rp.add_argument("action", nargs="?", choices=["status", *RETICULUM])
    rp.add_argument("value", nargs="?")
    sub.add_parser("clear", help="unset everything (radio off)")
    sub.add_parser("save", help="save the current settings")
    tp = sub.add_parser("send", help="transmit a text message")
    tp.add_argument("text", nargs="+")
    sub.add_parser("reboot", help="restart the board")
    sub.add_parser("dfu", help="restart into the bootloader (nRF52 UF2)")
    a = p.parse_args()

    # Incomplete command: help.
    for cmd, parser, given in ((None, p, None), ("set", sp, "pairs"), ("bluetooth", bt, "action"),
                               ("reticulum", rp, "action")):
        if a.cmd == cmd and not (given and getattr(a, given)):
            parser.print_help()
            return
    if a.cmd == "preset" and not a.name:
        for n, label, f, bw, sf, cr, sync, _, duty in PRESETS:
            d = "?" if duty is None else "off" if duty == 0 else f"{duty}%"
            print(f"  {n:<28} {f / 1e6:.3f} MHz bw={bw / 1e3:g} sf={sf} cr=4/{cr} sync=0x{sync:02x} duty={d}  {label}")
        return
    if a.cmd == "set" and len(a.pairs) % 2:
        sys.exit("set needs KEY VALUE pairs (see: set --help)")
    if a.cmd == "reticulum" and a.action != "status":
        if a.value is None:
            sys.exit(f"{a.action} needs a value (see: reticulum --help)")
        try:
            a.value = RETICULUM[a.action](a.value)
        except ValueError as e:
            sys.exit(f"{a.action}: {e}")
        if a.no_save and a.action not in ("transport", "announce"):
            sys.exit(f"{a.action} is always saved: leave out --no-save")

    b = Board(a.port, a.timeout)
    leave = True
    try:
        if a.cmd == "info":
            s = decode(b.hw(HW_GET))
            print(fmt_info(b.hw(HW_INFO), s))
            print("settings    " + fmt(s))
        elif a.cmd == "set":
            s = decode(b.hw(HW_GET))
            for k, v in zip(a.pairs[::2], a.pairs[1::2]):
                if k in RETICULUM:
                    sys.exit(f"{k} is under reticulum: reticulum {k} {v}")
                if k not in SETTERS:
                    sys.exit(f"unknown key '{k}' (see: set --help)")
                field, parse = SETTERS[k]
                try:
                    new = parse(v)
                    # 0 = unset, and saving that erases the stored settings.
                    if not new and field in ("freq", "bw", "sf", "cr"):
                        sys.exit(f"{k} can't be {v} (to unset everything: clear)")
                    # `repeat off` must not turn off transport.
                    if field == "forward" and not new and s[field] != REPEAT:
                        continue
                    s[field] = new
                    encode(s)
                except (struct.error, OverflowError):
                    sys.exit(f"{k}: {v} is out of range")
                except ValueError as e:
                    sys.exit(f"{k}: {e}" if str(e) and "literal" not in str(e) else f"{k}: bad value '{v}'")
            apply(b, s, not a.no_save)
        elif a.cmd == "preset":
            pr = next((x for x in PRESETS if x[0] == a.name.lower()), None)
            if pr is None:
                sys.exit(f"unknown preset '{a.name}' (list them with: preset)")
            s = decode(b.hw(HW_GET))
            _, label, s["freq"], s["bw"], s["sf"], s["cr"], s["sync"], pre, duty = pr
            s["preamble"] = pre
            if not s["presetduty_off"] and duty is not None:
                s["duty"] = duty
            print(label)
            apply(b, s, not a.no_save)
        elif a.cmd == "clear":
            s = decode(b.hw(HW_GET))
            s.update(freq=0, bw=0, sf=0, cr=0, sync=0x12, preamble=16, power=22,
                     announce=ANNOUNCE, forward=0, duty=10, presetduty_off=0, csma=0, rxsleep=0)
            apply(b, s, not a.no_save)
        elif a.cmd == "save":
            s = decode(b.hw(HW_GET))
            b.hw(HW_SAVE)
            print("saved" if not missing(s) else "stored settings erased: the board will boot unconfigured")
        elif a.cmd == "bluetooth":
            bluetooth(b, a.action)
        elif a.cmd == "reticulum":
            if a.action == "status":
                reticulum_status(b)
            else:
                reticulum(b, a.action, a.value, not a.no_save)
        elif a.cmd == "send":
            t = " ".join(a.text).encode()
            if len(t) > TEXT_MAX:
                sys.exit(f"text too long ({len(t)} > {TEXT_MAX} bytes)")
            b.hw(HW_SEND, t)
            print("queued, sent after the usual back-off")
        elif a.cmd in ("reboot", "dfu"):
            b.hw(HW_REBOOT if a.cmd == "reboot" else HW_BOOTLOADER)
            leave = False
            print("rebooting" + (" into the bootloader" if a.cmd == "dfu" else ""))
    finally:
        b.close(leave)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit("cancelled")
    except OSError as e:  # includes pyserial's errors: no such port, unplugged...
        sys.exit(f"serial port error: {e}")
