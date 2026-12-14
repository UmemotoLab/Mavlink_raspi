#!/usr/bin/env python3
"""mavlink_udp_monitor.py — Pi→GCS(UDP) MAVLink の中身を受動的に観測・集計する。

背景:
  RTK/mavlink_bridge.py は Pixhawk の UART から読んだ生バイトを
  そのまま UDP (既定 192.168.137.1:14550) へ転送する。したがって
  「Windows GUI に SYS_STATUS / GLOBAL_POSITION_INT が届いていない」という
  報告は、Pi が Pixhawk UART からそのメッセージを受け取れていないことの
  裏返しである場合が多い。本スクリプトはその UDP フローを横から復号し、
  メッセージ種別ごとの受信レートと SEQUENCE 欠落を集計して、Pi 側に
  何が届いているかを可視化する。

使い方:
  * 既定はパッシブ（受動）モード。AF_PACKET で wlan0 の
    Pixhawk→GCS 方向のパケットを複製受信するだけ。ブリッジや GUI には
    一切影響を与えない（ポートを奪わない）。Linux のみ。
  * ``--bind 0.0.0.0:14550`` を指定すると UDP ソケットを bind して
    受信するアクティブモードになる（GCS と同じホストでのみ意味を持つ。

出力は 1 秒ごとのレートと、終了時のサマリ。Ctrl+C で終了。
"""
import argparse
import os
import socket
import struct
import sys
import time
from collections import defaultdict

# 観測対象（GUI で "--" になっている項目と、比較用の受信済み項目）
FOCUS_TYPES = (
    "SYS_STATUS",
    "GLOBAL_POSITION_INT",
    "LOCAL_POSITION_NED",
    "GPS_RAW_INT",
    "ATTITUDE",
    "HEARTBEAT",
    "EKF_STATUS_REPORT",
    "BATTERY_STATUS",
    "VFR_HUD",
)


def _load_mavlib():
    """pymavlink の mavlink モジュールを読み込む。MAVLINK20=1 を設定。"""
    os.environ.setdefault("MAVLINK20", "1")
    try:
        from pymavlink import mavutil  # type: ignore
    except Exception as exc:  # pragma: no cover
        print(f"[ERROR] pymavlink を読み込めません: {exc}", file=sys.stderr)
        raise SystemExit(2)
    return mavutil.mavlink


class FrameCounter:
    """メッセージ種別ごとの受信数・レート・seq 欠落を集計する。"""

    def __init__(self):
        self.counts = defaultdict(int)
        self.last_seq = {}
        self.seq_loss = defaultdict(int)

    def on_message(self, msg, now):
        mtype = msg.get_type()
        if mtype == "BAD_DATA":
            return
        self.counts[mtype] += 1
        getter = getattr(msg, "get_seq", None)
        if callable(getter):
            seq = getter()
            prev = self.last_seq.get(mtype)
            if prev is not None:
                gap = (seq - prev) & 0xFF
                if gap > 1:
                    self.seq_loss[mtype] += gap - 1
            self.last_seq[mtype] = seq

    def rates(self, window):
        return {k: (v / window if window > 0 else 0.0)
                for k, v in self.counts.items()}


def parse_packet(mav, parser, data, counter, now, stats):
    """1 パケットを復号し、メッセージをカウントする。"""
    for byte in data:
        try:
            msg = parser.parse_char(bytes([byte]))
        except Exception:
            continue
        if msg is None:
            continue
        if msg.get_type() == "BAD_DATA":
            stats["bad_bytes"] += 1
            continue
        try:
            counter.on_message(msg, now)
        except Exception:
            pass


def fmt_row(name, rate, total, loss, width=22):
    return f"  {name:<{width}} {rate:7.2f} Hz  total={total:>7d}  seq_loss={loss:>5d}"


def print_summary(counter, elapsed):
    rates = counter.rates(elapsed)
    print("\n" + "=" * 72)
    print(f"  受信サマリ（観測 {elapsed:.1f}s, Pi→GCS UDP 方向）")
    print("=" * 72)
    print("  --- GUI で問題になっている項目 / 比較用 ---")
    for name in FOCUS_TYPES:
        total = counter.counts.get(name, 0)
        rate = rates.get(name, 0.0)
        loss = counter.seq_loss.get(name, 0)
        mark = "OK" if total else "--(未受信)"
        print(fmt_row(f"{name} {mark}", rate, total, loss))
    others = sorted(
        (k for k in counter.counts if k not in FOCUS_TYPES),
        key=lambda k: counter.counts[k], reverse=True,
    )
    if others:
        print("  --- その他受信メッセージ（累計>0）---")
        for name in others:
            print(fmt_row(name, rates.get(name, 0.0),
                          counter.counts[name], counter.seq_loss.get(name, 0)))
    print("=" * 72)
    missing = [n for n in FOCUS_TYPES if counter.counts.get(n, 0) == 0]
    if missing:
        print("  結論: 次のメッセージは Pi→GCS の UDP に現れていません:")
        for n in missing:
            print(f"         - {n}")
        print("        → Pixhawk がこの UART へ送っていない（SR ストリーム設定）")
        print("          か、帯域不足の可能性。GUI ではなく Pixhawk 側の設定を確認。")
    else:
        print("  結論: 注目メッセージはすべて UDP 上に存在します。GUI 側の復号/")
        print("        表示設定（機体ID・コンポーネントID）を疑ってください。")
    print("=" * 72)


def run_passive(mav, iface, target_ip, target_port, duration, quiet):
    """AF_PACKET で Pixhawk→GCS 方向の UDP パケットを受動的に複製受信する。"""
    if not hasattr(socket, "AF_PACKET"):
        print("[ERROR] AF_PACKET 非対応環境です。--bind モードを使ってください。",
              file=sys.stderr)
        return 1
    try:
        sock = socket.socket(socket.AF_PACKET, socket.SOCK_RAW,
                             socket.htons(0x0003))
    except PermissionError:
        print("[ERROR] 生ソケットには root 権限が必要: sudo python3 "
              "RTK/mavlink_udp_monitor.py --iface wlan0", file=sys.stderr)
        return 1
    sock.bind((iface, 0))
    sock.settimeout(0.5)

    parser = mav.MAVLink(None)
    counter = FrameCounter()
    stats = {"bad_bytes": 0, "packets": 0}
    start = time.time()
    last_report = start
    last_counts = defaultdict(int)

    print(f"[MON] 受動観測: iface={iface} dest={target_ip}:{target_port} "
          f"(Ctrl+C で終了)")
    try:
        while True:
            now = time.time()
            if duration and now - start >= duration:
                break
            try:
                pkt = sock.recv(65535)
            except socket.timeout:
                pkt = None
            if pkt and len(pkt) > 42:
                ethertype = struct.unpack("!H", pkt[12:14])[0]
                if ethertype == 0x0800:
                    ihl = (pkt[14] & 0x0F) * 4
                    dst_ip = socket.inet_ntoa(pkt[30:34])
                    udp_off = 14 + ihl
                    dst_port = struct.unpack(
                        "!H", pkt[udp_off + 2:udp_off + 4])[0]
                    if dst_ip == target_ip and dst_port == target_port:
                        payload = pkt[udp_off + 8:]
                        if payload:
                            stats["packets"] += 1
                            parse_packet(mav, parser, payload, counter,
                                         now, stats)
            if now - last_report >= 1.0 and not quiet:
                win = now - last_report
                parts = []
                for name in FOCUS_TYPES:
                    cur = counter.counts.get(name, 0)
                    delta = cur - last_counts[name]
                    last_counts[name] = cur
                    parts.append(f"{name.split('_')[0]}={delta / win:.1f}")
                print("[MON] " + "  ".join(parts) +
                      f"  pkts={stats['packets']}")
                last_report = now
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()
    print_summary(counter, time.time() - start)
    return 0


def run_bound(mav, bind, duration):
    """指定アドレスに UDP bind して受信する（アクティブモード）。"""
    host, _, port = bind.partition(":")
    port = int(port or 14550)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.bind((host or "0.0.0.0", port))
    except OSError as exc:
        print(f"[ERROR] {bind} を bind できません: {exc} "
              "(ブリッジ/GUI が使用中の可能性)", file=sys.stderr)
        return 1
    sock.settimeout(0.5)
    parser = mav.MAVLink(None)
    counter = FrameCounter()
    stats = {"bad_bytes": 0, "packets": 0}
    start = time.time()
    print(f"[MON] 受信待ち: {bind} (Ctrl+C で終了)")
    try:
        while True:
            now = time.time()
            if duration and now - start >= duration:
                break
            try:
                data, _addr = sock.recvfrom(65535)
            except socket.timeout:
                continue
            if data:
                stats["packets"] += 1
                parse_packet(mav, parser, data, counter, now, stats)
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()
    print_summary(counter, time.time() - start)
    return 0


def build_arg_parser():
    p = argparse.ArgumentParser(
        description="Pi→GCS MAVLink UDP フローを観測し、メッセージ種別ごとの"
                    "受信レートを表示する（既定はパッシブ）"
    )
    p.add_argument("--iface", default="wlan0",
                   help="パッシブ観測に使う NIC（既定: wlan0）")
    p.add_argument("--target-host", default="192.168.137.1",
                   help="GCS の IP（既定: 192.168.137.1）")
    p.add_argument("--target-port", type=int, default=14550,
                   help="GCS の UDP ポート（既定: 14550）")
    p.add_argument("--bind", default=None,
                   help="アクティブモード: この addr:port に bind して受信 "
                        "(例: 0.0.0.0:14550)")
    p.add_argument("--duration", type=float, default=0.0,
                   help="観測秒数（0 で無制限）")
    p.add_argument("--quiet", action="store_true",
                   help="PD 出力を抑止しサマリのみ")
    return p


def main() -> int:
    args = build_arg_parser().parse_args()
    mav = _load_mavlib()
    if args.bind:
        return run_bound(mav, args.bind, args.duration)
    return run_passive(mav, args.iface, args.target_host, args.target_port,
                       args.duration, args.quiet)


if __name__ == "__main__":
    sys.exit(main())
