import os, sys, tempfile
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import gearshift.remap as R
from gearshift import config as C
from gearshift.daemon import Daemon
from gearshift.hidpp import manager as M
from gearshift.hidpp.transport import HidrawInfo
from tests.fake_device import FakeChild, FakeKeyboard, FakeMouse, FakeReceiver
from tests.test_remap import FakeOut

RX = HidrawInfo("/dev/hidraw8", 0x46d, 0xc541, "Logitech USB Receiver", 2, "usb", True,
                "/sys/x/usb1/1-3/1-3:1.2/0003:046D:C541.0008", "")


def daemon(monkeypatch, infos, transports):
    d = tempfile.mkdtemp()
    monkeypatch.setattr(C.Config.__init__, "__defaults__", (os.path.join(d, "c.json"),))
    monkeypatch.setattr(M, "enumerate_hidraw", lambda: infos)
    monkeypatch.setattr(M, "HidrawTransport", lambda path: transports[path])
    monkeypatch.setattr(M, "evdev_nodes_for", lambda p: [])
    R.Output = FakeOut
    return Daemon(remap=True)


def kb_setup(monkeypatch):
    kb = FakeKeyboard(index=1)
    rx = FakeReceiver({1: kb}); rx.awake[1] = True
    dm = daemon(monkeypatch, [RX], {"/dev/hidraw8": rx})
    return dm, kb


def test_keyboard_untouched_without_lighting_settings(monkeypatch):
    dm, kb = kb_setup(monkeypatch)
    kb.mode = 2                                   # left in host mode by an older version
    dm.rescan(force=True)
    g = dm.mgr.devices["sn-1234abcd"]
    assert kb.mode == 1                           # back to its own profile -> backlight on
    assert kb.sw_light is None and kb.effects_set == [] and kb.perkey_fills == []
    assert g.perkey == list(range(1, 19))


def test_keyboard_fixed_color_takes_control_and_paints_keys(monkeypatch):
    dm, kb = kb_setup(monkeypatch)
    dm.rescan(force=True)
    dm.cfg.data["profiles"]["Desktop"]["devices"]["sn-1234abcd"] = {
        "lighting": {"all": {"effect": "fixed", "color": "#FF8000"}}}
    dm.apply_profile("Desktop")
    assert kb.mode == 2 and kb.sw_light == 1
    assert kb.perkey_fills[0] == (bytes([255, 128, 0]), list(range(1, 14)))
    assert kb.perkey_fills[1] == (bytes([255, 128, 0]), list(range(14, 19)))
    assert kb.frames == 1
    assert kb.effects_set[-1][:5] == bytes([1, 1, 255, 128, 0])   # cluster 1, static, colour
    # back to "device default": LEDs and profile handed back
    dm.cfg.data["profiles"]["Desktop"]["devices"]["sn-1234abcd"]["lighting"] = {"all": {"effect": "onboard"}}
    dm.apply_profile("Desktop")
    assert kb.sw_light == 0 and kb.mode == 1


def test_exit_restores_devices(monkeypatch):
    dm, kb = kb_setup(monkeypatch)
    dm.rescan(force=True)
    dm.cfg.data["profiles"]["Desktop"]["devices"]["sn-1234abcd"] = {
        "lighting": {"all": {"effect": "fixed", "color": "#00FF00"}}}
    dm.apply_profile("Desktop")
    dm.restore_devices()
    assert kb.sw_light == 0 and kb.mode == 1 and kb.gkey_sw == 0


def test_settings_move_to_serial_id(monkeypatch):
    kb = FakeKeyboard(index=1)
    rx = FakeReceiver({1: kb}); rx.awake[1] = True
    dm = daemon(monkeypatch, [RX], {"/dev/hidraw8": rx})
    dm.cfg.data["profiles"]["Desktop"]["devices"]["c541:01"] = {"assignments": {"G1": {"type": "disabled"}}}
    dm.seen_buttons["c541:01"] = ["G1"]
    dm.rescan(force=True)
    devs = dm.cfg.data["profiles"]["Desktop"]["devices"]
    assert "c541:01" not in devs and devs["sn-1234abcd"]["assignments"] == {"G1": {"type": "disabled"}}
    assert dm.seen_buttons["sn-1234abcd"] == ["G1"]


def test_sleeping_mouse_node_is_not_a_receiver(monkeypatch):
    rx_dir = "/sys/x/usb1/1-2/1-2:1.2/0003:046D:C539.0003"
    child_info = HidrawInfo("/dev/hidraw4", 0x46d, 0x407f, "Logitech G502", -1, "usb", True,
                            rx_dir + "/0003:046D:407F.0005", rx_dir)
    rx_info = HidrawInfo("/dev/hidraw2", 0x46d, 0xc539, "Logitech USB Receiver", 2, "usb", True, rx_dir, "")
    child = FakeChild(FakeMouse(index=1, name="G502 LIGHTSPEED"))
    dm = daemon(monkeypatch, [rx_info, child_info], {"/dev/hidraw4": child})
    dm.rescan(force=True)
    assert dm.mgr.devices == {} and dm.mgr.receivers == set()
    child.awake = True
    child.notify(bytes([0x10, 0x01, 0x41, 0x04, 0x01, 0x7F, 0x40]))
    dm.handle_link(*dm.link_queue.get_nowait())
    assert list(dm.mgr.devices) == ["407f:ff"]       # same id as when it was awake at start


def test_broken_device_does_not_stop_scan(monkeypatch):
    class Broken:
        closed = False
        def add_listener(self, fn): pass
        def write(self, d): raise OSError(32, "Broken pipe")
        def request(self, data, match, timeout=1.0): raise OSError(5, "Input/output error")
    kb = FakeKeyboard(index=1)
    rx = FakeReceiver({1: kb}); rx.awake[1] = True
    bad = HidrawInfo("/dev/hidraw3", 0x46d, 0xc099, "Weird", 1, "usb", True, "/sys/y/0003:046D:C099.0001", "")
    dm = daemon(monkeypatch, [bad, RX], {"/dev/hidraw3": Broken(), "/dev/hidraw8": rx})
    dm.rescan(force=True)
    assert list(dm.mgr.devices) == ["sn-1234abcd"]      # the good device behind it still found


def test_no_lighting_flag_leaves_the_leds_alone(monkeypatch):
    dm, kb = kb_setup(monkeypatch)
    dm.lighting = False                           # gearshiftd --no-lighting
    dm.rescan(force=True)
    dm.cfg.data["profiles"]["Desktop"]["devices"]["sn-1234abcd"] = {
        "lighting": {"all": {"effect": "fixed", "color": "#FF8000"}}}
    dm.apply_profile("Desktop")
    assert kb.mode == 1                           # keeps its own profile and backlight
    assert kb.sw_light is None and kb.effects_set == [] and kb.perkey_fills == []
    r = dm.handle({"cmd": "preview_lighting", "args": {
        "uid": "sn-1234abcd", "lighting": {"all": {"effect": "fixed", "color": "#FF8000"}}}})
    assert r["ok"] is False and "--no-lighting" in r["reason"]
    assert kb.sw_light is None and kb.perkey_fills == []


def test_evdev_proxy_swaps_a_grabbed_node_for_its_virtual_one():
    names = {"/dev/input/event7": "Logitech G903 LS", "/dev/input/event9": "Logitech G903 LS Keyboard"}
    virtual = {"G903 Debounced": "/dev/input/event18"}
    got = M.use_proxies(sorted(names), {"Logitech G903 LS": "G903 Debounced"},
                        name_of=names.get, find=virtual.get)
    assert got == ["/dev/input/event18", "/dev/input/event9"]
    # the virtual node isn't there (yet): keep the real one
    assert M.use_proxies(sorted(names), {"Logitech G903 LS": "G903 Debounced"},
                         name_of=names.get, find={}.get) == sorted(names)
    assert M.use_proxies(sorted(names), {}, name_of=names.get, find=virtual.get) == sorted(names)
