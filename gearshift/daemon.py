"""gearshiftd - background service.

  * keeps track of Logitech devices (hotplug, receivers)
  * applies the profile of the focused app (Hyprland)
  * runs button assignments, G-Shift, G-keys and macros
  * serves the GUI over a unix socket (JSON lines)
"""
from __future__ import annotations

import json
import logging
import os
import queue
import re
import signal
import socket
import struct
import threading
import time

from . import appwatch
from .config import Config, bank_key
from .hidpp import features as F
from .hidpp.device import FeatureMissing, HidppError
from .hidpp import manager as M
from .hidpp.manager import DeviceManager, GDevice

log = logging.getLogger("gearshiftd")

SOCKET_PATH = os.path.join(os.environ.get("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}"), "gearshift.sock")
HW_ERRORS = (HidppError, FeatureMissing, TimeoutError, OSError)


def _hex_color(s: str) -> tuple[int, int, int]:
    s = (s or "#FFFFFF").lstrip("#")
    return int(s[0:2], 16), int(s[2:4], 16), int(s[4:6], 16)


EFFECTS_BY_NAME = {v: k for k, v in F.EFFECT_NAMES.items()}


class Daemon:
    def __init__(self, remap: bool = True, lighting: bool = True):
        self.lighting = lighting             # False: never touch the LEDs (another tool owns them)
        self.cfg = Config()
        self.mgr = DeviceManager(on_link=self._on_link)
        self.link_queue: "queue.Queue[tuple[str, int, bool]]" = queue.Queue()
        self.press_seq = 0
        self.last_press: dict = {}
        self.seen_buttons: dict[str, list[str]] = self._load_seen()
        self.spy = None
        self.spy_until = 0.0
        self.record_until = 0.0              # recording stops if the GUI stops asking
        self.watcher = None
        self.errors: list[str] = []
        self.host_mode: set[str] = set()     # devices we switched to host mode
        self.sw_light: set[str] = set()      # devices whose lighting we took over
        self.hw_spy: set[str] = set()        # devices with the 0x8110 button spy running
        self.audio_orig: dict[str, dict] = {}  # headset values from before we changed them
        self.asleep: set[str] = set()        # headsets that are switched off (dongle still there)
        self.lock = threading.RLock()
        self.profile = self.cfg.data["default_profile"]
        self.window = ("", "")
        self.dpi_index: dict[str, int] = {}
        self.dpi_shift_on: dict[str, bool] = {}
        self.battery: dict[str, dict] = {}
        self.gkey_state: dict[str, int] = {}
        self.mbank: dict[str, int] = {}                    # active M-key bank per keyboard (1 = M1)
        self.gkey_held: dict[tuple[str, int], str] = {}    # G-key bit -> name it was pressed under
        self.hooked_transports: set[int] = set()
        self.remapper = None
        if remap:
            try:
                from .remap import Remapper
                self.remapper = Remapper(self.cfg.macro, self._special)
                self.remapper.on_press = self._on_press
            except Exception as ex:  # no /dev/uinput access etc.
                log.error("button remapping disabled: %s", ex)
        try:
            from .remap import ButtonSpy
            self.spy = ButtonSpy(self._on_press)
        except Exception as ex:
            log.warning("press-to-select disabled: %s", ex)
        self._hidraw_snapshot: tuple = ()
        try:
            from .updates import UpdateWatch
            self.updates = UpdateWatch()
        except Exception:
            self.updates = None
        from .softeq import SoftEq
        self.softeq = SoftEq()

    # ------------------------------------------------------------ applying
    def apply_profile(self, profile: str | None = None, only: GDevice | None = None) -> None:
        with self.lock:
            if profile:
                if profile != self.profile:
                    log.info("profile -> %s", profile)
                self.profile = profile
                self.dpi_index.clear()
            devs = [only] if only else list(self.mgr.devices.values())
            for g in devs:
                s = self.cfg.device_settings(self.profile, g.uid)
                self._apply_device(g, s)

    def _apply_device(self, g: GDevice, s: dict) -> None:
        def attempt(what, fn):
            try:
                fn()
            except HW_ERRORS as ex:
                log.warning("%s: %s failed: %s", g.name, what, ex)

        lighting_on = bool(g.zones or g.perkey) and bool(self._active_lighting(s.get("lighting", {})))
        need_host = bool(g.dpi_caps) or lighting_on
        if g.hid.has(F.F_ONBOARD_PROFILES):
            if need_host and g.uid not in self.host_mode:
                attempt("host mode", lambda: F.set_onboard_mode(g.hid, F.HOST_MODE))
                self.host_mode.add(g.uid)
                # the buttons that reach evdev can differ in host mode: check again
                attempt("button check", g.refresh_spy)
                if self._migrate_spy(g):
                    s = self.cfg.device_settings(self.profile, g.uid)
            elif not need_host:
                # keyboards etc. keep running their own profile (and backlight)
                def back_to_onboard():
                    if F.get_onboard_mode(g.hid) != F.ONBOARD_MODE:
                        F.set_onboard_mode(g.hid, F.ONBOARD_MODE)
                attempt("onboard mode", back_to_onboard)
                self.host_mode.discard(g.uid)
        if g.dpi_caps and s.get("dpi_levels"):
            idx = self.dpi_index.setdefault(g.uid, min(s.get("dpi_index", 0), len(s["dpi_levels"]) - 1))
            attempt("dpi", lambda: F.set_dpi(g.hid, g.dpi_caps.clamp(s["dpi_levels"][idx])))
        if g.report_rates and s.get("report_rate") in g.report_rates:
            attempt("report rate", lambda: F.set_report_rate(g.hid, s["report_rate"]))
        self._apply_lighting(g, s.get("lighting", {}))
        self._apply_audio(g, s)
        # buttons
        assigns, shifted = s.get("assignments", {}), s.get("assignments_shift", {})
        if self.remapper:
            if M.EVDEV_PROXIES:      # the virtual node may have appeared since the probe
                g.evdev_paths = M.evdev_nodes_for(g.hidraw.path)
            self.remapper.configure(g.uid, g.evdev_paths, assigns, shifted)
        # G-keys: with remapping available we take them over (unassigned ones act as
        # F1..Fn like G Hub does); without it the keyboard keeps its own behaviour.
        if g.gkeys:
            own = self._own_gkeys(g, assigns, shifted)
            attempt("g-keys", lambda: F.gkeys_software_control(g.hid, own))
            if g.mkeys and own:
                # the firmware no longer lights the bank LEDs once we own the G-keys
                attempt("m-key leds", lambda: F.set_mkey_leds(g.hid, 1 << (self.mbank.get(g.uid, 1) - 1)))
        for name in list(assigns) + list(shifted):
            if name.startswith("CID_"):
                attempt("divert", lambda n=name: F.divert_key(g.hid, int(n[4:], 16), True))
        self._hook_notifications(g)
        self._update_hw_spy(g)

    def _own_gkeys(self, g: GDevice, assigns: dict, shifted: dict) -> bool:
        """Keyboards: G-keys are ours whenever remapping works (unassigned ones send F1..Fn,
        like G Hub). Headsets: their G-keys do something themselves (a G733 has two), so
        they are only taken over while one of them is assigned."""
        if self.remapper is None:
            return False
        if g.kind != "headset":
            return True
        gkey = re.compile(r"^(M\d+/)?G\d+$")
        return any(gkey.match(k) and a.get("type", "default") != "default"
                   for k, a in list(assigns.items()) + list(shifted.items()))

    # ------------------------------------------------------------ button spy (0x8110)
    def _wants_hw_spy(self, g: GDevice) -> bool:
        """Run the spy only while it is needed: a button that evdev never sees has an
        assignment, or the Assignments page is waiting for a press."""
        if not g.spy_only or not self.remapper:
            return False
        if time.time() < self.spy_until:
            return True
        s = self.cfg.device_settings(self.profile, g.uid)
        table = list(s.get("assignments", {}).items()) + list(s.get("assignments_shift", {}).items())
        return any(k in g.spy_only and a.get("type", "default") != "default" for k, a in table)

    def _update_hw_spy(self, g: GDevice) -> None:
        want = self._wants_hw_spy(g)
        if want == (g.uid in self.hw_spy):
            return
        try:
            F.spy_enable(g.hid, want)
        except HW_ERRORS as ex:
            log.warning("%s: button spy %s failed: %s", g.name, "start" if want else "stop", ex)
            return
        if want:
            self._hook_notifications(g)
            self.hw_spy.add(g.uid)
        else:
            self.hw_spy.discard(g.uid)
            self._release_spy_buttons(g.uid)

    def _release_spy_buttons(self, uid: str) -> None:
        """Let go of anything still held, so a stopped spy never leaves a key down."""
        old = self.gkey_state.pop(uid + ":spy", 0)
        for bit in range(16):
            if old & (1 << bit) and self.remapper:
                self.remapper.dispatch(uid, f"{F.SPY_PREFIX}{bit + 1}", 0)

    def _forget_spy(self, uid: str) -> None:
        """Device gone: the spy dies with the link, and starts again when it is back."""
        self.hw_spy.discard(uid)
        self._release_spy_buttons(uid)

    def _on_spy(self, g: GDevice, mask: int) -> None:
        old = self.gkey_state.get(g.uid + ":spy", 0)
        self.gkey_state[g.uid + ":spy"] = mask
        for bit in range(16):
            if not (mask ^ old) & (1 << bit):
                continue
            name, down = f"{F.SPY_PREFIX}{bit + 1}", 1 if mask & (1 << bit) else 0
            if name not in g.spy_only:
                continue          # evdev delivers this one: handled there, never twice
            if down:
                self._on_press(g.uid, name)
            self.remapper.dispatch(g.uid, name, down)

    def _active_lighting(self, lighting: dict) -> dict:
        if not self.lighting:
            return {}
        return {k: v for k, v in (lighting or {}).items() if v and v.get("effect", "fixed") != "onboard"}

    def _apply_lighting(self, g: GDevice, lighting: dict) -> None:
        lighting = self._active_lighting(lighting)
        if not lighting:
            if g.uid in self.sw_light:            # hand the LEDs back to the device
                try:
                    F.lighting_sw_control(g.hid, False)
                except HW_ERRORS as ex:
                    log.warning("%s: releasing lighting failed: %s", g.name, ex)
                self.sw_light.discard(g.uid)
            return
        if g.hid.has(F.F_RGB_EFFECTS):
            try:
                F.lighting_sw_control(g.hid, True)
                self.sw_light.add(g.uid)
            except HW_ERRORS as ex:
                log.warning("%s: taking lighting control failed: %s", g.name, ex)
        all_spec = lighting.get("all")
        if g.perkey and all_spec and all_spec.get("effect") in ("fixed", "off"):
            color = _hex_color(all_spec.get("color")) if all_spec.get("effect") == "fixed" else (0, 0, 0)
            try:
                F.perkey_fill(g.hid, color, g.perkey)
            except HW_ERRORS as ex:
                log.warning("%s: per-key lighting failed: %s", g.name, ex)
        for z in g.zones:
            spec = lighting.get(str(z.index)) or lighting.get("all")
            if not spec:
                continue
            eff = EFFECTS_BY_NAME.get(spec.get("effect", "fixed"), F.EFFECT_STATIC)
            try:
                F.set_zone_effect(g.hid, z, eff, _hex_color(spec.get("color")),
                                  int(spec.get("period", 3000)), int(spec.get("brightness", 100)))
            except HW_ERRORS as ex:
                log.warning("%s: lighting zone %d failed: %s", g.name, z.index, ex)

    # ------------------------------------------------------------ headsets
    AUDIO = ("sidetone", "eq", "auto_off")

    def _audio_ops(self, g: GDevice) -> dict:
        """name -> (read, write) for what this headset has."""
        ops = {}
        if g.sidetone:
            ops["sidetone"] = (lambda: F.get_sidetone(g.hid), lambda v: F.set_sidetone(g.hid, v))
        if g.eq:
            ops["eq"] = (lambda: F.get_eq(g.hid, g.eq), lambda v: F.set_eq(g.hid, g.eq, v))
        if g.auto_off:
            ops["auto_off"] = (lambda: F.get_auto_off(g.hid), lambda v: F.set_auto_off(g.hid, v))
        return ops

    def _soft_eq_target(self, g: GDevice) -> str | None:
        """The headset's PipeWire output, when its EQ has to run on the PC (no working
        equalizer in the headset itself)."""
        if g.kind != "headset" or g.eq or not self.softeq.available:
            return None
        return self.softeq.sink_for(g.hidraw.vid, g.hidraw.pid)

    def _apply_audio(self, g: GDevice, s: dict) -> None:
        """Sidetone, equalizer and power-off timer. Unset (None) means the headset keeps its
        own value: the first time we change one we remember the old value, and put it back
        when a profile without it comes up and when the service stops."""
        target = self._soft_eq_target(g)
        if target or g.uid in self.softeq.running:
            try:
                self.softeq.apply(g.uid, g.name, target, s.get("eq"))
            except Exception as ex:      # PipeWire tools missing or misbehaving
                log.warning("%s: software equalizer failed: %s", g.name, ex)
        if g.uid in self.asleep:
            return
        orig = self.audio_orig.setdefault(g.uid, {})
        for name, (read, write) in self._audio_ops(g).items():
            want = s.get(name)
            try:
                if want is None:
                    if name in orig:
                        write(orig.pop(name))
                    continue
                if name not in orig:
                    orig[name] = read()
                write(want)
            except HW_ERRORS as ex:
                log.warning("%s: %s failed: %s", g.name, name, ex)

    def _restore_audio(self, g: GDevice) -> None:
        orig = self.audio_orig.pop(g.uid, {})
        ops = self._audio_ops(g)
        for name, value in orig.items():
            if name in ops:
                ops[name][1](value)

    def _on_adc(self, g: GDevice, params: bytes) -> None:
        """0x1F20 event (reader thread): switched on or off, or the battery changed."""
        self._headset_power(g, F.adc_battery(params))

    def _headset_power(self, g: GDevice, b) -> None:
        """b: the headset's battery, None while it is switched off. Applying the profile
        runs on its own thread, because this can be called from the reader thread."""
        if b is None:
            if g.uid not in self.asleep:
                log.info("%s: switched off", g.name)
            self.asleep.add(g.uid)
            self.battery.pop(g.uid, None)
            return
        self.battery[g.uid] = {"percent": b.percent, "charging": b.charging, "full": b.full}
        if g.uid in self.asleep:
            self.asleep.discard(g.uid)
            log.info("%s: switched on", g.name)
            # a headset forgets sidetone/EQ when it powers off: set them again
            self.audio_orig.pop(g.uid, None)

            def wake():
                if g.incomplete:
                    self._finish_probe(g)
                self.apply_profile(only=g)
            threading.Thread(target=wake, daemon=True).start()

    # ------------------------------------------------------------ HID++ events
    def _hook_notifications(self, g: GDevice) -> None:
        key = id(g.hid.t)
        if key in self.hooked_transports:
            return
        self.hooked_transports.add(key)
        t = g.hid.t
        t.add_listener(lambda pkt: self._on_hidpp(pkt, t))

    def _on_hidpp(self, pkt: bytes, transport=None) -> None:
        """transport: the node the packet came from. Wired devices and headsets all use
        index 0xFF, so the index alone can't tell a headset's event from a mouse's."""
        if pkt[3] & 0x0F:  # has a software id -> an answer, not a notification
            return
        for g in list(self.mgr.devices.values()):
            if g.hid.index != pkt[1] or (transport is not None and g.hid.t is not transport):
                continue
            fid = next((f for f, i in g.features.items() if i == pkt[2] and i), None)
            if fid == F.F_ADC_MEASUREMENT and pkt[3] >> 4 == 0:
                self._on_adc(g, pkt[4:7])
                continue
            if not self.remapper:
                continue
            if fid == F.F_GKEY:
                mask = int.from_bytes(pkt[4:8], "little")
                old = self.gkey_state.get(g.uid, 0)
                for bit in range(32):
                    if (mask ^ old) & (1 << bit):
                        down = 1 if mask & (1 << bit) else 0
                        if down:
                            name = bank_key(self.mbank.get(g.uid, 1), f"G{bit + 1}")
                            self.gkey_held[(g.uid, bit)] = name
                            self._on_press(g.uid, f"G{bit + 1}")
                        else:   # release under the name it was pressed with, even if M changed
                            name = self.gkey_held.pop((g.uid, bit), f"G{bit + 1}")
                        if not self.remapper.dispatch(g.uid, name, down) and bit < 12:
                            from .evdev_lite import ecodes as ec
                            self.remapper.out.key(ec.KEY_F1 + bit if bit < 10 else ec.KEY_F11 + bit - 10, down)
                self.gkey_state[g.uid] = mask
            elif fid == F.F_MKEYS and pkt[3] >> 4 == 0:
                mask = F.key_bitmap(pkt[4:6])
                old = self.gkey_state.get(g.uid + ":m", 0)
                self.gkey_state[g.uid + ":m"] = mask
                new = mask & ~old
                if new:
                    self.set_bank(g, (new & -new).bit_length())
            elif fid == F.F_MR_KEY and pkt[3] >> 4 == 0:
                down = 1 if F.key_bitmap(pkt[4:6]) else 0
                if down != self.gkey_state.get(g.uid + ":mr", 0):
                    self.gkey_state[g.uid + ":mr"] = down
                    if down:
                        self._on_press(g.uid, "MR")
                    self.remapper.dispatch(g.uid, "MR", down)
            elif fid == F.F_MOUSE_BUTTON_SPY and pkt[3] >> 4 == 0:
                if g.uid in self.hw_spy:
                    self._on_spy(g, F.spy_pressed(pkt[4:6]))
            elif fid == F.F_REPROG_KEYS_V4 and pkt[3] >> 4 == 0:
                now = {struct.unpack(">H", pkt[i:i + 2])[0] for i in (4, 6, 8, 10)} - {0}
                prev = self.gkey_state.get(g.uid + ":cid", set())
                for cid in now - prev:
                    self.remapper.dispatch(g.uid, f"CID_{cid:04X}", 1)
                for cid in prev - now:
                    self.remapper.dispatch(g.uid, f"CID_{cid:04X}", 0)
                self.gkey_state[g.uid + ":cid"] = now

    def set_bank(self, g: GDevice, bank: int) -> None:
        """M1..Mn pressed: switch the set of G-key assignments and light its LED."""
        if not 1 <= bank <= max(g.mkeys, 1):
            return
        self.mbank[g.uid] = bank
        log.info("%s: M%d", g.name, bank)
        try:
            F.set_mkey_leds(g.hid, 1 << (bank - 1))
        except HW_ERRORS as ex:
            log.warning("%s: m-key leds failed: %s", g.name, ex)

    # ------------------------------------------------------------ hotplug
    def _on_link(self, path: str, slot: int, connected: bool) -> None:
        self.link_queue.put((path, slot, connected))   # never probe on the reader thread

    def link_worker(self) -> None:
        while True:
            path, slot, connected = self.link_queue.get()
            self.handle_link(path, slot, connected)

    def handle_link(self, path: str, slot: int, connected: bool) -> None:
            try:
                with self.lock:
                    existing = self.mgr.device_at(path, slot)
                    if connected and not existing:
                        g = self.mgr.probe_slot(path, slot)
                        if g:
                            log.info("connected: %s (%s)", g.name, g.uid)
                            self._migrate(g)
                            self.apply_profile(only=g)
                    elif not connected and existing:
                        log.info("disconnected: %s", existing.name)
                        self._forget_spy(existing.uid)
                        self.softeq.stop(existing.uid)
                        if self.remapper:
                            self.remapper.forget(existing.uid)
                        self.mgr.remove(existing.uid)
            except Exception:
                log.exception("link change")

    def _migrate(self, g: GDevice) -> None:
        if g.legacy_uids and self.cfg.migrate_uid(g.uid, g.legacy_uids):
            log.info("%s: moved settings from %s to %s", g.name, "/".join(g.legacy_uids), g.uid)
        for old in g.legacy_uids:
            if old in self.seen_buttons and g.uid not in self.seen_buttons:
                self.seen_buttons[g.uid] = self.seen_buttons.pop(old)
        self._migrate_spy(g)

    def _migrate_spy(self, g: GDevice) -> bool:
        """Buttons once read through the spy (SPY_<n>) that now arrive through evdev: move
        their assignments to the evdev name, so the list shows G7 once, not G7 and Button 7.
        (Gearshift 0.6.0 before its release ran the spy on G502s that didn't need it.)"""
        if not g.spy_mapping:
            return False
        from .remap import name_of
        renames = {}
        for i, hid in enumerate(g.spy_mapping, 1):
            old = f"{F.SPY_PREFIX}{i}"
            hid = hid or i
            if old not in g.spy_only and 1 <= hid <= 16:
                renames[old] = name_of(0x110 + hid - 1)
        changed = self.cfg.rename_buttons(g.uid, renames)
        if changed:
            log.info("%s: moved button assignments %s", g.name, renames)
        seen = self.seen_buttons.get(g.uid, [])
        if any(n in renames for n in seen):
            self.seen_buttons[g.uid] = [n for n in seen if n not in renames]
            self._save_seen()
        return changed

    def restore_devices(self) -> None:
        """On exit: give lighting and onboard profiles back so devices behave as without us."""
        for g in list(self.mgr.devices.values()):
            try:
                if g.uid in self.sw_light:
                    F.lighting_sw_control(g.hid, False)
                if g.uid in self.audio_orig:
                    self._restore_audio(g)
                self.softeq.stop(g.uid)
                if g.uid in self.hw_spy:
                    F.spy_enable(g.hid, False)
                    self.hw_spy.discard(g.uid)
                if g.uid in self.host_mode:
                    F.set_onboard_mode(g.hid, F.ONBOARD_MODE)
                if g.gkeys:
                    if g.mkeys:
                        F.set_mkey_leds(g.hid, 0x01)    # M1 lit, the bank the firmware uses
                    F.gkeys_software_control(g.hid, False)
            except HW_ERRORS:
                pass

    # ------------------------------------------------------------ press-to-select
    @property
    def SEEN_PATH(self) -> str:
        return os.path.join(os.path.dirname(self.cfg.path), "buttons.json")

    def _load_seen(self) -> dict:
        try:
            with open(self.SEEN_PATH) as f:
                return json.load(f)
        except (OSError, ValueError):
            return {}

    def _on_press(self, uid: str, name: str) -> None:
        self.press_seq += 1
        self.last_press = {"seq": self.press_seq, "uid": uid, "name": name, "t": time.time()}
        seen = self.seen_buttons.setdefault(uid, [])
        if name not in seen:
            seen.append(name)
            self._save_seen()

    def _save_seen(self) -> None:
        try:
            os.makedirs(os.path.dirname(self.SEEN_PATH), exist_ok=True)
            with open(self.SEEN_PATH, "w") as f:
                json.dump(self.seen_buttons, f)
        except OSError:
            pass

    def reset_device(self, uid: str, profile: str) -> None:
        """Back to defaults in one profile, and forget which buttons were pressed."""
        with self.lock:
            self.cfg.reset_device(uid, profile)
            if self.seen_buttons.pop(uid, None) is not None:
                self._save_seen()
            self.apply_profile(self.cfg.profile_for(*self.window))

    def poll_button(self) -> dict:
        """GUI asks this while the Assignments page is open; keeps the spy alive."""
        self.spy_until = time.time() + 2.0
        if self.spy:
            hooked = set(self.remapper.hooks) if self.remapper else set()
            for g in list(self.mgr.devices.values()):
                if g.uid not in hooked and g.evdev_paths:
                    self.spy.watch(g.uid, g.evdev_paths)
        for g in list(self.mgr.devices.values()):
            if g.spy_only:
                self._update_hw_spy(g)
        return self.last_press

    def record_start(self) -> dict:
        """Record from every keyboard Gearshift can grab (its own devices).
        Says why not when it can't, so the GUI can tell the user."""
        if not self.remapper:
            return {"ok": False, "reason": "button remapping is off (--no-remap)"}
        devs = list(self.mgr.devices.values())
        kbds = {g.uid: g.evdev_paths for g in devs if g.kind in ("keyboard", "numpad") and g.evdev_paths}
        if not kbds:
            boards = [g.name for g in devs if g.kind in ("keyboard", "numpad")]
            reason = (f"no input device found for {', '.join(boards)}" if boards
                      else "no Logitech keyboard is connected")
            log.info("key recording: %s", reason)
            return {"ok": False, "reason": reason}
        self.record_until = time.time() + 3.0
        ok = self.remapper.record_start(kbds)
        if not ok:
            reason = "; ".join(self.remapper.record_errors) or "the keyboard couldn't be grabbed"
            log.warning("key recording: %s", reason)
            return {"ok": False, "reason": reason}
        log.info("key recording from %s", ", ".join(p for ps in kbds.values() for p in ps))
        return {"ok": True}

    def _expire_spy(self) -> None:
        if self.remapper and self.remapper.recording is not None and time.time() > self.record_until:
            log.info("key recording stopped: the window went away")
            self.remapper.record_stop()
        if self.spy and self.spy.devs and time.time() > self.spy_until:
            self.spy.unwatch_all()
        if self.hw_spy and time.time() > self.spy_until:
            with self.lock:
                for g in list(self.mgr.devices.values()):
                    if g.uid in self.hw_spy:
                        self._update_hw_spy(g)

    # ------------------------------------------------------------ special actions
    def _special(self, uid: str, action: str, pressed: bool) -> None:
        g = self.mgr.devices.get(uid)
        if action == "profile_cycle":
            if pressed:
                names = self.cfg.profile_names()
                nxt = names[(names.index(self.profile) + 1) % len(names)] if self.profile in names else names[0]
                self.cfg.data["locked_profile"] = nxt
                self.apply_profile(nxt)
            return
        if not g or not g.dpi_caps:
            return
        s = self.cfg.device_settings(self.profile, uid)
        levels = s.get("dpi_levels") or [800]
        idx = self.dpi_index.get(uid, 0)
        if action == "dpi_shift":
            dpi = s.get("dpi_shift", 400) if pressed else levels[min(idx, len(levels) - 1)]
        elif not pressed:
            return
        else:
            if action == "dpi_up":
                idx = min(idx + 1, len(levels) - 1)
            elif action == "dpi_down":
                idx = max(idx - 1, 0)
            elif action == "dpi_cycle":
                idx = (idx + 1) % len(levels)
            self.dpi_index[uid] = idx
            dpi = levels[idx]
        try:
            F.set_dpi(g.hid, g.dpi_caps.clamp(dpi))
        except HW_ERRORS as ex:
            log.warning("dpi change failed: %s", ex)

    # ------------------------------------------------------------ loops
    def on_window(self, cls: str, title: str) -> None:
        self.window = (cls, title)
        prof = self.cfg.profile_for(cls, title)
        if prof != self.profile:
            self.apply_profile(prof)

    def rescan(self, force=False) -> None:
        snap = tuple(sorted(os.listdir("/sys/class/hidraw"))) if os.path.isdir("/sys/class/hidraw") else ()
        if not force and snap == self._hidraw_snapshot:
            return
        self._hidraw_snapshot = snap
        with self.lock:
            before = set(self.mgr.devices)
            self.mgr.scan(probe_slots=force)
            for uid in before - set(self.mgr.devices):
                self._forget_spy(uid)
                self.softeq.stop(uid)
                if self.remapper:
                    self.remapper.forget(uid)
            for uid in set(self.mgr.devices) - before:
                g = self.mgr.devices[uid]
                log.info("device: %s (%s) features=%d", g.name, g.uid, len(g.features))
                self._migrate(g)
                self.apply_profile(only=g)
            if force:
                for g in list(self.mgr.devices.values()):
                    if g.incomplete and g.uid not in (set(self.mgr.devices) - before):
                        self._finish_probe(g)

    def _finish_probe(self, g: GDevice) -> None:
        """Ask a half-probed device again; apply the profile if it now offers more."""
        with self.lock:
            if g.uid in self.asleep or g.uid not in self.mgr.devices:
                return
            if self.mgr.probe_features(g):
                log.info("%s: probe completed%s", g.name, " (still incomplete)" if g.incomplete else "")
                self.apply_profile(only=g)

    def _poll_battery(self) -> None:
        for g in list(self.mgr.devices.values()):
            try:
                b = F.battery(g.hid)
            except HidppError:
                if F.F_ADC_MEASUREMENT in g.features:   # headsets refuse it while off
                    self._headset_power(g, None)
                continue
            except HW_ERRORS:
                continue
            if F.F_ADC_MEASUREMENT in g.features:  # headset: also tells whether it's on
                self._headset_power(g, b)
            elif b:
                self.battery[g.uid] = {"percent": b.percent, "charging": b.charging, "full": b.full}

    def restart_if_updated(self) -> None:
        """New code on disk (install.sh, makepkg, distro update): hand the devices back and
        start again, so the service never keeps running the old version."""
        if self.updates and self.updates.check():
            log.info("Gearshift was updated on disk: restarting the service")
            self.restore_devices()
            if self.remapper:
                self.remapper.close()
            from .updates import restart_self
            restart_self()

    def housekeeping(self) -> None:
        n = 0
        while True:
            try:
                if n % 10 == 5:
                    self.restart_if_updated()
                self._expire_spy()
                if n % 3 == 0:
                    # receivers announce link changes themselves; the 30 s slot scan is a safety net
                    self.rescan(force=(n % 30 == 0))
                if n % 36 == 0:
                    self._poll_battery()
            except Exception as ex:
                self.report_error("housekeeping", ex)
            n += 1
            time.sleep(1)

    # ------------------------------------------------------------ IPC
    def status(self) -> dict:
        devs = []
        for g in self.mgr.devices.values():
            d = g.caps_dict()
            d["battery"] = self.battery.get(g.uid)
            d["dpi_index"] = self.dpi_index.get(g.uid, 0)
            d["seen_buttons"] = self.seen_buttons.get(g.uid, [])
            if g.mkeys:
                d["mbank"] = self.mbank.get(g.uid, 1)
            if g.uid in self.asleep:
                d["asleep"] = True
            target = self._soft_eq_target(g)
            if target:
                from .softeq import BANDS, DB
                d["audio"] = dict(d.get("audio") or {"sidetone": False, "auto_off": False})
                d["audio"]["eq"] = {"bands": BANDS, "min": -DB, "max": DB, "software": True}
            devs.append(d)
        return {"profile": self.profile, "locked": self.cfg.data.get("locked_profile"),
                "app_detection": self.watcher.backend.name if self.watcher and self.watcher.backend else None,
                "errors": (self.errors + self.mgr.scan_errors)[-5:],
                "window": {"class": self.window[0], "title": self.window[1]},
                "devices": devs, "remap": self.remapper is not None}

    def handle(self, req: dict) -> dict:
        cmd, a = req.get("cmd"), req.get("args", {})
        if cmd == "status":
            return self.status()
        if cmd == "get_config":
            return self.cfg.data
        if cmd == "set_config":
            self.cfg.replace(a["config"])
            self.apply_profile(self.cfg.profile_for(*self.window))
            return {"ok": True}
        if cmd == "list_windows":
            w = self.watcher.windows() if self.watcher else appwatch.list_windows()
            return {"windows": w, "backend": self.watcher.backend.name if self.watcher and self.watcher.backend else None}
        if cmd == "set_lock":
            self.cfg.data["locked_profile"] = a.get("profile")
            self.cfg.save()
            self.apply_profile(self.cfg.profile_for(*self.window))
            return {"ok": True}
        if cmd == "preview_dpi":
            g = self.mgr.devices[a["uid"]]
            F.set_dpi(g.hid, g.dpi_caps.clamp(int(a["dpi"])))
            return {"ok": True}
        if cmd == "preview_lighting":
            if not self.lighting:
                return {"ok": False, "reason": "lighting is off (--no-lighting)"}
            self._apply_lighting(self.mgr.devices[a["uid"]], a["lighting"])
            return {"ok": True}
        if cmd == "reset_device":
            self.reset_device(a["uid"], a.get("profile") or self.profile)
            return {"ok": True}
        if cmd == "record_start":
            return self.record_start()
        if cmd == "record_poll":
            self.record_until = time.time() + 3.0
            events = self.remapper.record_take() if self.remapper else []
            return {"events": events, "recording": bool(self.remapper and self.remapper.recording is not None)}
        if cmd == "record_stop":
            if self.remapper:
                self.remapper.record_stop()
            return {"ok": True}
        if cmd == "poll_button":
            return self.poll_button()
        if cmd == "rescan":
            self.rescan(force=True)
            return {"ok": True}
        return {"error": f"unknown command {cmd}"}

    def bind(self) -> socket.socket:
        os.makedirs(os.path.dirname(SOCKET_PATH), exist_ok=True)
        try:
            os.unlink(SOCKET_PATH)
        except FileNotFoundError:
            pass
        srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        srv.bind(SOCKET_PATH)
        os.chmod(SOCKET_PATH, 0o600)
        srv.listen(8)
        return srv

    def accept_loop(self, srv: socket.socket) -> None:
        while True:
            conn, _ = srv.accept()
            threading.Thread(target=self._client, args=(conn,), daemon=True).start()

    def serve(self) -> None:
        self.accept_loop(self.bind())

    def report_error(self, what: str, ex: BaseException) -> None:
        log.exception("%s failed", what)
        import traceback
        tb = traceback.extract_tb(ex.__traceback__)
        where = f"{os.path.basename(tb[-1].filename)}:{tb[-1].lineno}" if tb else ""
        self.errors.append(f"{what}: {type(ex).__name__}: {ex} ({where})")
        self.errors = self.errors[-5:]

    def _client(self, conn: socket.socket) -> None:
        with conn, conn.makefile("rwb") as f:
            for line in f:
                try:
                    resp = self.handle(json.loads(line))
                except Exception as ex:
                    log.exception("ipc")
                    resp = {"error": str(ex)}
                f.write(json.dumps(resp).encode() + b"\n")
                f.flush()


def main() -> None:
    import argparse
    ap = argparse.ArgumentParser(prog="gearshiftd")
    ap.add_argument("-v", "--verbose", action="store_true")
    ap.add_argument("--no-remap", action="store_true", help="don't touch buttons (no evdev/uinput)")
    ap.add_argument("--no-lighting", action="store_true",
                    help="never touch the LEDs, so another tool (OpenRGB) can keep them")
    ap.add_argument("--evdev-proxy", action="append", default=[], metavar="REAL=VIRTUAL",
                    help="another tool grabs the input node named REAL and re-emits it as VIRTUAL: "
                         "hook VIRTUAL instead (repeatable)")
    ap.add_argument("--probe", action="store_true", help="list devices and what they support, then exit")
    ap.add_argument("--app-detection", choices=["hyprland", "kwin", "games"],
                    help="force how the app in front is detected (default: automatic)")
    args = ap.parse_args()
    for pair in args.evdev_proxy:
        real, sep, virtual = pair.partition("=")
        if not sep or not real or not virtual:
            ap.error(f"--evdev-proxy wants REAL=VIRTUAL, got {pair!r}")
        M.EVDEV_PROXIES[real] = virtual
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    if args.probe:
        from .hidpp.transport import enumerate_hidraw
        for h in enumerate_hidraw():
            print(f"{h.path}  {h.vid:04x}:{h.pid:04x}  iface={h.interface}  hidpp={h.supports_hidpp}  {h.name}")
        mgr = DeviceManager()
        for g in mgr.scan():
            print(json.dumps(g.caps_dict(), indent=2))
            print("  evdev:", g.evdev_paths)
            if g.spy_mapping:   # 0x8110: which HID button each physical button sends (0 = none)
                print("  button spy mapping:", g.spy_mapping, " not in evdev:", g.spy_only or "-")
        if not mgr.devices:
            print("No HID++ devices answered. Check the udev rule / permissions (ls -l /dev/hidraw*).")
        os._exit(0)
    d = Daemon(remap=not args.no_remap, lighting=not args.no_lighting)

    def bye(*_):
        d.restore_devices()
        if d.remapper:
            d.remapper.close()
        os._exit(0)
    signal.signal(signal.SIGTERM, bye)
    signal.signal(signal.SIGINT, bye)

    # answer the GUI first, so a hardware problem can never make the service unreachable
    srv = d.bind()
    threading.Thread(target=d.accept_loop, args=(srv,), daemon=True, name="ipc").start()
    log.info("gearshiftd listening on %s", SOCKET_PATH)

    def guarded(what, fn):
        try:
            fn()
        except Exception as ex:
            d.report_error(what, ex)

    guarded("device scan", lambda: d.rescan(force=True))
    guarded("battery", d._poll_battery)
    try:
        d.watcher = appwatch.AppWatcher(d.on_window, force=args.app_detection)
        d.watcher.start()
    except Exception as ex:
        d.report_error("app detection", ex)
    threading.Thread(target=d.housekeeping, daemon=True).start()
    threading.Thread(target=d.link_worker, daemon=True).start()
    log.info("gearshiftd ready, %d device(s)", len(d.mgr.devices))
    signal.pause() if hasattr(signal, "pause") else threading.Event().wait()


if __name__ == "__main__":
    main()
