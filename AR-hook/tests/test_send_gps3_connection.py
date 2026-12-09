#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""AR-hook/send_GPS3.py（main 刷新版）のハードウェア不要テスト.

検証内容:
  * 既定値（USB by-id / 115200 bps / UDP 15769 / 15Hz）と引数解析
  * --device / --baud / --url / --udp-host / --udp-port / --rate / --gps-id /
    --rigid-body-id / --stop-bridge / --no-stop-bridge / --dry-run
  * ArduPilotLink の接続分岐（USB: rtscts=False、ttyAMA*: rtscts=True、--url）
  * GPS_INPUT ペイロード（yaw=0 → 36000 cdeg を含む）と UDP パケットデコード
  * --dry-run の終了コード 0

実行:
    cd AR-hook
    python3 -m pytest -q -p no:cacheprovider tests/test_send_gps3_connection.py
"""
import importlib.util
import socket
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

HERE = Path(__file__).resolve().parents[1]
SCRIPT = HERE / "send_GPS3.py"


def load_module():
    """send_GPS3.py を本物の pymavlink 付きで読み込む（接続はしない）。"""
    saved = {
        name: mod
        for name, mod in list(sys.modules.items())
        if name == "pymavlink" or name.startswith("pymavlink.")
    }
    for name in saved:
        del sys.modules[name]
    try:
        import pymavlink.mavutil  # noqa: F401
        spec = importlib.util.spec_from_file_location("send_gps3_under_test", SCRIPT)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    finally:
        for name in [
            n
            for n in list(sys.modules)
            if n == "pymavlink" or n.startswith("pymavlink.")
        ]:
            del sys.modules[name]
        sys.modules.update(saved)
    return module


class FakeMaster:
    def __init__(self):
        self.target_system = 1
        self.target_component = 1
        self.wait_heartbeat_calls = []
        self.command_long_calls = []
        self.gps_input_calls = []
        self.recv_match_calls = []
        self.closed = False
        self.mav = SimpleNamespace(
            command_long_send=lambda *a, **k: self.command_long_calls.append((a, k)),
            gps_input_send=lambda *a, **k: self.gps_input_calls.append((a, k)),
        )

    def wait_heartbeat(self, timeout=None):
        self.wait_heartbeat_calls.append(timeout)
        return SimpleNamespace(type=2)

    def recv_match(self, *args, **kwargs):
        self.recv_match_calls.append((args, kwargs))
        return SimpleNamespace(flight_sw_version=0)

    def close(self):
        self.closed = True


def make_fake_mavutil():
    calls = []

    def mavlink_connection(*args, **kwargs):
        master = FakeMaster()
        calls.append(SimpleNamespace(args=args, kwargs=kwargs, master=master))
        return master

    fake = SimpleNamespace(
        mavlink_connection=mavlink_connection,
        mavlink=SimpleNamespace(
            MAV_CMD_REQUEST_MESSAGE=512,
            MAVLINK_MSG_ID_AUTOPILOT_VERSION=148,
        ),
    )
    return fake, calls


@pytest.fixture()
def mod():
    return load_module()


@pytest.fixture()
def fake(mod, monkeypatch):
    fake_mavutil, calls = make_fake_mavutil()
    monkeypatch.setattr(mod, "mavutil", fake_mavutil)
    return SimpleNamespace(module=mod, calls=calls)


def test_defaults_and_parser(mod):
    assert "Pixhawk6C" in mod.DEFAULT_DEVICE
    assert mod.DEFAULT_BAUD == 115200
    assert mod.DEFAULT_UDP_HOST == "0.0.0.0"
    assert mod.DEFAULT_UDP_PORT == 15769
    assert mod.DEFAULT_RATE_HZ == 15.0

    args = mod.build_parser().parse_args([])
    assert args.device == mod.DEFAULT_DEVICE
    assert args.baud == 115200
    assert args.url is None
    assert args.udp_host == "0.0.0.0"
    assert args.udp_port == 15769
    assert args.rate == 15.0
    assert args.gps_id == 0
    assert args.stop_bridge is False
    assert args.dry_run is False


def test_parser_options_and_mutual_exclusion(mod):
    parser = mod.build_parser()
    args = parser.parse_args([
        "--device", "/dev/ttyAMA0",
        "--baud", "1000000",
        "--udp-host", "127.0.0.1",
        "--udp-port", "15770",
        "--rate", "20",
        "--gps-id", "1",
        "--rigid-body-id", "1",
        "--stop-bridge",
        "--dry-run",
    ])
    assert args.device == "/dev/ttyAMA0"
    assert args.baud == 1000000
    assert args.udp_host == "127.0.0.1"
    assert args.udp_port == 15770
    assert args.rate == 20.0
    assert args.gps_id == 1
    assert args.rigid_body_id == 1
    assert args.stop_bridge is True
    assert args.dry_run is True

    with pytest.raises(SystemExit):
        parser.parse_args(["--stop-bridge", "--no-stop-bridge"])


def test_resolve_device_auto(mod, monkeypatch):
    monkeypatch.setattr(mod.os.path, "exists", lambda p: p == mod.DEFAULT_DEVICE)
    assert mod.resolve_device("auto") == mod.DEFAULT_DEVICE
    monkeypatch.setattr(mod.os.path, "exists", lambda p: False)
    assert mod.resolve_device("auto") == "/dev/ttyACM1"
    assert mod.resolve_device("/dev/ttyAMA0") == "/dev/ttyAMA0"


def test_link_usb_disables_rtscts_and_uart_enables_rtscts(fake):
    usb_link = fake.module.ArduPilotLink(device="/dev/ttyACM0", baud=115200)
    assert usb_link.rtscts is False
    assert usb_link.connect() is True

    uart_link = fake.module.ArduPilotLink(device="/dev/ttyAMA0", baud=1000000)
    assert uart_link.rtscts is True
    assert uart_link.connect() is True

    assert fake.calls[0].args == ("/dev/ttyACM0",)
    assert fake.calls[0].kwargs == {"baud": 115200, "rtscts": False}
    assert fake.calls[1].args == ("/dev/ttyAMA0",)
    assert fake.calls[1].kwargs == {"baud": 1000000, "rtscts": True}


def test_link_url_ignores_device_and_baud(fake):
    link = fake.module.ArduPilotLink(
        device="/dev/ttyAMA0", baud=1000000, url="udpin:0.0.0.0:14560"
    )
    assert link.connect() is True
    assert len(fake.calls) == 1
    assert fake.calls[0].args == ("udpin:0.0.0.0:14560",)
    assert fake.calls[0].kwargs == {}


def test_send_gps_input_payload_and_yaw_encoding(fake):
    assert fake.module.encode_gps_input_yaw_cdeg(None) == 0
    assert fake.module.encode_gps_input_yaw_cdeg(0) == 36000
    assert fake.module.encode_gps_input_yaw_cdeg(36000) == 36000
    assert fake.module.encode_gps_input_yaw_cdeg(9000) == 9000
    assert fake.module.encode_gps_input_yaw_cdeg(-9000) == 27000

    link = fake.module.ArduPilotLink(device="/dev/ttyACM0", baud=115200, gps_id=0)
    link.connect()
    sample = {
        "rigid_body_id": 1,
        "lat_e7": 360757693,
        "lon_e7": 1362132945,
        "alt_m": 1.5,
        "yaw_cdeg": 0,
        "unix_time_sec": 1700000000.0,
    }
    assert link.send_gps_input(sample) is True
    args = fake.calls[0].master.gps_input_calls[0][0]
    gps_week, gps_week_ms = fake.module.unix_to_gps_week(1700000000.0)
    assert args == (
        1700000000000000,
        0,
        0,
        gps_week_ms,
        gps_week,
        3,
        360757693,
        1362132945,
        1.5,
        0.8,
        1.0,
        0.0,
        0.0,
        0.0,
        0.1,
        0.01,
        0.01,
        12,
        36000,
    )


def test_decode_motive_packet_and_recv_latest(mod):
    pkt1 = mod.MOTIVE_PACKET.pack(1, 360757800, 1362132900, 1000, 4500, 1700000001.0)
    pkt2 = mod.MOTIVE_PACKET.pack(2, 360757801, 1362132901, 2000, 9000, 1700000002.0)
    pkt3 = mod.MOTIVE_PACKET.pack(1, 360757802, 1362132902, 1500, 0, 1700000003.0)

    assert mod.decode_motive_packet(b"short") is None
    decoded = mod.decode_motive_packet(pkt1)
    assert decoded["rigid_body_id"] == 1
    assert decoded["alt_m"] == 1.0

    # ソケットを差し替えて最新取得と rigid_body_id フィルタを検証
    queue = [pkt1, pkt2, pkt3]

    class FakeSocket:
        def setsockopt(self, *a):
            pass

        def bind(self, *a):
            pass

        def setblocking(self, *a):
            pass

        def recvfrom(self, _buf):
            if not queue:
                raise BlockingIOError()
            return queue.pop(0), ("127.0.0.1", 9999)

        def close(self):
            pass

    orig_socket = mod.socket.socket
    mod.socket.socket = lambda *a, **k: FakeSocket()
    try:
        udp = mod.MotiveUDP("127.0.0.1", 15769)
        latest = udp.recv_latest(rigid_body_id=1)
        assert latest is not None
        assert latest["lat_e7"] == 360757802
        assert latest["yaw_cdeg"] == 0
        udp.close()
    finally:
        mod.socket.socket = orig_socket


def test_dry_run_exits_zero(mod, capsys):
    rc = mod.main(["--dry-run", "--url", "udpin:0.0.0.0:14560"])
    assert rc == 0
    out = capsys.readouterr().out
    assert "[dry-run]" in out
    assert "udpin:0.0.0.0:14560" in out
