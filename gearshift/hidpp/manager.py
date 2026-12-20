"""Finds Logitech HID++ devices (wired, Lightspeed/Unifying/Bolt receivers, Bluetooth).

Receivers are told to report link changes (HID++ 1.0 notification 0x41), so a
keyboard or mouse that wakes up, is switched on or goes to sleep is picked up
or dropped right away instead of on the next periodic scan.
"""
from __future__ import annotations

import glob
import logging
import os
import re
import time
from struct import error as struct_error
from dataclasses import dataclass, field

from . import features as F
from .device import DIRECT, FeatureMissing, HidppDevice, HidppError
from .transport import REPORT_SHORT, HidrawInfo, HidrawTransport, _dj_parent, enumerate_hidraw

log = logging.getLogger(__name__)

NOTIF_LINK = 0x41          # receiver: device connected / disconnected
REG_NOTIFICATIONS = 0x00   # receiver register: which notifications to send
REG_CONNECTIONS = 0x02     # receiver register: writing 0x02 re-announces connected devices


@dataclass
class GDevice:
    """A connected Logitech device as Gearshift sees it."""
    uid: str                  # stable id used as key in profiles: "<pid>:<slot>"
    name: str
    kind: str
    hid: HidppDevice
    hidraw: HidrawInfo
    via_receiver: bool
    evdev_paths: list[str] = field(default_factory=list)
    features: dict[int, int] = field(default_factory=dict)
    dpi_caps: F.DpiCaps | None = None
    report_rates: list[int] = field(default_factory=list)
    zones: list[F.LightZone] = field(default_factory=list)
    gkeys: int = 0
    mkeys: int = 0                                         # M1..Mn bank keys (0x8020)
    mr_key: bool = False                                   # MR key (0x8030)
    button_names: list[str] = field(default_factory=list)
    legacy_uids: list[str] = field(default_factory=list)   # ids older versions used
    perkey: list[int] = field(default_factory=list)        # per-key lighting key ids
    spy_mapping: list[int] = field(default_factory=list)   # 0x8110: HID button per physical button
    spy_only: list[str] = field(default_factory=list)      # buttons evdev never sees (SPY_<n>)
    sidetone: bool = False                                 # headset: 0x8300
    eq: F.EqInfo | None = None                             # headset: 0x8310 bands
    auto_off: bool = False                                 # headset: 0x1F20 v2 power-off timer
    incomplete: bool = False                               # some of the probe went unanswered

    def refresh_spy(self) -> None:
        """Re-read which buttons evdev misses. Read only: safe to call while probing."""
        if not self.spy_mapping:
            return
        self.spy_mapping = F.spy_mapping(self.hid, len(self.spy_mapping))
        self.spy_only = F.spy_only_buttons(self.spy_mapping, self.button_names)

    def caps_dict(self) -> dict:
        return {
            "uid": self.uid, "name": self.name, "kind": self.kind,
            "wireless": self.via_receiver or bool(self.hidraw.dj_parent) or self.hidraw.bus == "bluetooth",
            "features": [f"0x{f:04X}" for f in sorted(self.features)],
            "dpi": None if not self.dpi_caps else {
                "values": self.dpi_caps.values, "min": self.dpi_caps.min,
                "max": self.dpi_caps.max, "step": self.dpi_caps.step},
            "report_rates": self.report_rates,
            "zones": [{"index": z.index, "location": z.location,
                       "effects": [F.EFFECT_NAMES.get(e, hex(e)) for e in z.effects]}
                      for z in self.zones],
            "gkeys": self.gkeys,
            "mkeys": self.mkeys,
            "mr_key": self.mr_key,
            "perkey_keys": len(self.perkey),
            "button_names": self.button_names,
            "spy_buttons": self.spy_only,
            "buttons": len(self.evdev_paths) > 0,
            "audio": None if not (self.sidetone or self.eq or self.auto_off) else {
                "sidetone": self.sidetone, "auto_off": self.auto_off,
                "eq": None if not self.eq else {
                    "bands": self.eq.bands, "min": self.eq.db_min, "max": self.eq.db_max}},
        }


def _usb_root(sys_path: str) -> str:
    """The USB device a node belongs to:
    .../usb1/1-2/1-2:1.1/0003:..../hidraw/hidraw3     -> .../usb1/1-2
    .../usb1/1-2/1-2.3/1-2.3:1.1/0003:.../hidraw/...  -> .../usb1/1-2/1-2.3 (behind a hub)
    It used to stop at the first port, which behind a hub (many boards have one built
    in) is the hub itself: then a keyboard's nodes included every other device on that
    hub, and grabbing the keyboard grabbed the mouse too."""
    m = re.match(r"(.*/\d+-[\d.]+)/\d+-[\d.]+:\d+\.\d+(?:/|$)", sys_path)
    if m:
        return m.group(1)
    m = re.match(r"(.*/usb\d+/[\d\-\.]+)(?:/|$)", sys_path)
    if m:
        return m.group(1)
    m = re.match(r"(.*/[0-9A-F]{4}:[0-9A-F]{4}:[0-9A-F]{4}\.[0-9A-F]{4})", sys_path)
    return m.group(1) if m else sys_path


# Another tool may grab a device's real input node and re-emit it as a virtual one
# (a debounce filter, say). Only one process can grab a node, so for a pair
# "real name" -> "virtual name" Gearshift hooks the virtual node instead.
EVDEV_PROXIES: dict[str, str] = {}


def _input_name(ev: str) -> str:
    try:
        with open(f"/sys/class/input/{ev}/device/name") as f:
            return f.read().strip()
    except OSError:
        return ""


def _virtual_node(name: str) -> str | None:
    for ev in sorted(glob.glob("/sys/class/input/event*")):
        base = os.path.basename(ev)
        if _input_name(base) == name and "/devices/virtual/" in os.path.realpath(os.path.join(ev, "device")):
            return "/dev/input/" + base
    return None


def use_proxies(nodes: list[str], proxies: dict[str, str], name_of=None, find=None) -> list[str]:
    """Swap each node whose name has a proxy for the proxy's node, when that exists."""
    name_of = name_of or (lambda path: _input_name(os.path.basename(path)))
    find = find or _virtual_node
    out = []
    for path in nodes:
        proxy = proxies.get(name_of(path))
        out.append((proxy and find(proxy)) or path)
    return out


def evdev_nodes_for(hidraw_path: str) -> list[str]:
    node = os.path.basename(hidraw_path)
    real = os.path.realpath(f"/sys/class/hidraw/{node}/device")
    # a receiver-paired device with its own node: only its own input nodes
    root = real if _dj_parent(real) else _usb_root(real)
    out = []
    for ev in glob.glob("/sys/class/input/event*"):
        r = os.path.realpath(os.path.join(ev, "device"))
        if r.startswith(root + "/"):
            out.append("/dev/input/" + os.path.basename(ev))
    return use_proxies(sorted(out), EVDEV_PROXIES) if EVDEV_PROXIES else sorted(out)


class DeviceManager:
    def __init__(self, on_link=None):
        """on_link(path, slot, connected) is called from the reader thread when a
        receiver reports a device coming or going. Don't probe inside it."""
        self.transports: dict[str, HidrawTransport] = {}
        self.infos: dict[str, HidrawInfo] = {}
        self.receivers: set[str] = set()
        self.devices: dict[str, GDevice] = {}
        self.on_link = on_link
        self.scan_errors: list[str] = []

    # ------------------------------------------------------------------ probing
    def _probe(self, t, info: HidrawInfo, index: int, timeout: float = 1.0) -> GDevice | None:
        dev = HidppDevice(t, index)
        try:
            major, _ = dev.ping(timeout=timeout)
        except (TimeoutError, HidppError, OSError) as e:
            log.debug("%s slot 0x%02X: no HID++ 2.0 device (%s)", info.path, index, e)
            return None
        if major < 2:
            return None
        try:
            name = F.device_name(dev)
        except (HidppError, FeatureMissing, TimeoutError, OSError):
            name = info.name
        legacy = list(dict.fromkeys([f"{info.pid:04x}:{index:02x}", f"{info.pid:04x}:ff",
                                     f"{info.pid:04x}:01"]))
        try:
            serial = F.unit_id(dev)
        except (HidppError, FeatureMissing, TimeoutError, OSError):
            serial = None
        g = GDevice(uid=f"sn-{serial}" if serial else legacy[0], name=name, kind=F.device_kind(dev),
                    hid=dev, hidraw=info, via_receiver=index != DIRECT,
                    legacy_uids=[u for u in legacy if serial])
        try:
            g.features = dev.list_features()
        except (HidppError, FeatureMissing, TimeoutError, OSError):
            pass
        self.probe_features(g)
        g.evdev_paths = evdev_nodes_for(info.path)
        try:
            from ..remap import button_names_for
            g.button_names = button_names_for(g.evdev_paths)
        except Exception:
            pass
        try:
            self._probe_spy(g)
        except (HidppError, FeatureMissing, TimeoutError, OSError, IndexError) as e:
            log.debug("%s: button spy: %s", g.name, e)
        return g

    PROBES = ("_probe_dpi", "_probe_rates", "_probe_zones", "_probe_gkeys", "_probe_perkey",
              "_probe_sidetone", "_probe_eq", "_probe_auto_off")

    def probe_features(self, g: GDevice) -> bool:
        """Ask the device what it supports. Read only. A step the device didn't answer
        (timeout, busy, I/O error) leaves g.incomplete set, so it is asked again later:
        a headset that is just switching on answers its name but not much else yet.
        Returns True when something new was found."""
        before = repr(g.caps_dict())
        g.incomplete = False
        for name in self.PROBES:
            try:
                getattr(self, name)(g)
            except FeatureMissing:
                pass
            except HidppError as e:
                if e.v1 or e.code in (4, 5, 8):     # not there yet / hardware / busy
                    g.incomplete = True
                log.debug("%s: %s: %s", g.name, name, e)
            except (TimeoutError, OSError) as e:
                g.incomplete = True
                log.warning("%s: %s didn't answer (%s), asking again later", g.name, name[7:], e)
            except (IndexError, struct_error) as e:
                log.debug("%s: %s: %s", g.name, name, e)
        return repr(g.caps_dict()) != before

    @staticmethod
    def _probe_spy(g):
        count = F.spy_button_count(g.hid)
        if count:
            g.spy_mapping = [0] * min(count, 16)
            g.refresh_spy()

    @staticmethod
    def _probe_dpi(g):
        if g.hid.has(F.F_ADJUSTABLE_DPI):
            g.dpi_caps = F.dpi_caps(g.hid)

    @staticmethod
    def _probe_rates(g):
        g.report_rates = F.report_rates(g.hid)

    @staticmethod
    def _probe_zones(g):
        g.zones = F.light_zones(g.hid)

    @staticmethod
    def _probe_gkeys(g):
        g.gkeys = F.gkey_count(g.hid)
        if g.gkeys:
            g.mkeys = F.mkey_count(g.hid)
            g.mr_key = g.hid.has(F.F_MR_KEY)

    @staticmethod
    def _probe_sidetone(g):
        g.sidetone = g.hid.has(F.F_SIDETONE)

    # Headsets that list the equalizer feature and store gains written to it, but don't
    # apply them to the sound: their EQ runs in G Hub on the PC. Showing sliders that do
    # nothing would only confuse. G733 (0ab5) tested 2026-12-19: every accepted write was
    # read back exactly and the sound never changed, not even after a power cycle; 0afe
    # and 0b1f are later G733 dongles.
    EQ_NOT_APPLIED = {0x0AB5, 0x0AFE, 0x0B1F}

    @classmethod
    def _probe_eq(cls, g):
        if g.hid.has(F.F_EQUALIZER) and g.hidraw.pid not in cls.EQ_NOT_APPLIED:
            g.eq = F.eq_info(g.hid)

    @staticmethod
    def _probe_auto_off(g):
        g.auto_off = F.has_auto_off(g.hid)

    @staticmethod
    def _probe_perkey(g):
        if g.hid.has(F.F_PER_KEY_LIGHTING_V2):
            g.perkey = F.perkey_ids(g.hid)

    def probe_slot(self, path: str, slot: int, tries: int = 3) -> GDevice | None:
        """Probe one receiver slot (after a link notification). A device that just
        connected sometimes needs a moment before it answers."""
        t, info = self.transports.get(path), self.infos.get(path)
        if not t or not info or t.closed:
            return None
        for i in range(tries):
            g = self._probe(t, info, slot)
            if g:
                self.devices[g.uid] = g
                return g
            time.sleep(0.4 * (i + 1))
        return None

    def device_at(self, path: str, slot: int) -> GDevice | None:
        return next((d for d in self.devices.values()
                     if d.hidraw.path == path and d.hid.index == slot), None)

    def remove(self, uid: str) -> None:
        self.devices.pop(uid, None)

    # ------------------------------------------------------------------ receivers
    def _receiver_listener(self, path: str):
        def on_packet(pkt: bytes):
            if pkt[2] == NOTIF_LINK and 1 <= pkt[1] <= 6 and self.on_link:
                connected = not (pkt[4] & 0x40)    # bit 6 = link not established
                self.on_link(path, pkt[1], connected)
        return on_packet

    def _child_listener(self, path: str):
        """A receiver-paired device's own node: link changes arrive here too."""
        def on_packet(pkt: bytes):
            if pkt[2] == NOTIF_LINK and self.on_link:
                self.on_link(path, DIRECT, not (pkt[4] & 0x40))
        return on_packet

    def _setup_receiver(self, path: str, t) -> None:
        self.receivers.add(path)
        t.add_listener(self._receiver_listener(path))
        try:
            # wireless link notifications + "software present"
            t.write(bytes([REPORT_SHORT, DIRECT, 0x80, REG_NOTIFICATIONS, 0x00, 0x09, 0x00]))
            # ask the receiver to announce every currently connected device
            t.write(bytes([REPORT_SHORT, DIRECT, 0x80, REG_CONNECTIONS, 0x02, 0x00, 0x00]))
        except OSError as e:
            log.debug("receiver setup %s: %s", path, e)

    def _is_receiver(self, t) -> bool:
        try:
            HidppDevice(t, DIRECT).ping(timeout=0.8)
            return False
        except HidppError as e:
            return e.v1          # receivers speak HID++ 1.0 and reject the 2.0 ping
        except (TimeoutError, OSError):
            return False

    # ------------------------------------------------------------------ scan
    def _open(self, info: HidrawInfo):
        t = self.transports.get(info.path)
        if t is not None and not t.closed:
            return t, False
        try:
            t = HidrawTransport(info.path)
        except PermissionError:
            log.warning("no permission for %s - is the udev rule installed?", info.path)
            return None, False
        except OSError as e:
            log.warning("cannot open %s: %s", info.path, e)
            return None, False
        if info.long_only:
            t.long_only = True     # HidppDevice then sends only long reports
        self.transports[info.path] = t
        self.infos[info.path] = info
        self.receivers.discard(info.path)
        return t, True

    def scan(self, probe_slots: bool = True) -> list[GDevice]:
        """(Re)scan hidraw nodes. Keeps devices that are already open."""
        infos = [i for i in enumerate_hidraw() if i.supports_hidpp]
        receivers_with_children = {i.dj_parent for i in infos if i.dj_parent}
        present: set[str] = set()
        for info in infos:
            if info.sysdev in receivers_with_children:
                continue   # its devices have their own nodes; probing slots would duplicate them
            try:
                self._scan_one(info, present, probe_slots)
            except Exception as e:
                log.exception("scanning %s (%s) failed", info.path, info.name)
                self.scan_errors.append(f"{info.path} {info.name}: {type(e).__name__}: {e}")
        for uid, d in list(self.devices.items()):
            if d.hidraw.path not in present or d.hid.t.closed:
                log.info("device gone: %s", d.name)
                del self.devices[uid]
        for path in [p for p, t in self.transports.items() if t.closed or p not in present]:
            self.transports.pop(path, None)
            self.receivers.discard(path)
        return list(self.devices.values())

    def _scan_one(self, info, present, probe_slots):
        t, new = self._open(info)
        if t is None:
            return
        present.add(info.path)
        if info.dj_parent:
            # a paired device's own node is never a receiver, even when the device
            # is asleep and the receiver answers for it with a HID++ 1.0 error
            if new:
                t.add_listener(self._child_listener(info.path))
            if (new or probe_slots) and not self.device_at(info.path, DIRECT):
                g = self._probe(t, info, DIRECT, timeout=0.6)
                if g:
                    self.devices[g.uid] = g
            return
        if new:
            if self._is_receiver(t):
                self._setup_receiver(info.path, t)
            else:
                g = self._probe(t, info, DIRECT)
                if g and g.kind != "receiver":
                    self.devices[g.uid] = g
                return
        if info.path not in self.receivers:
            # a wireless headset's own dongle: the headset was off when we looked, so
            # nothing answered. Its dongle sends no link notification: ask again now.
            if probe_slots and not self.device_at(info.path, DIRECT):
                g = self._probe(t, info, DIRECT, timeout=0.5)
                if g and g.kind != "receiver":
                    self.devices[g.uid] = g
            return
        if info.path in self.receivers and (new or probe_slots):
            for slot in range(1, 7):
                if not self.device_at(info.path, slot):
                    g = self._probe(t, info, slot, timeout=0.5)
                    if g:
                        self.devices[g.uid] = g
