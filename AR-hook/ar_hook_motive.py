"""Motive UDP パケットの読み取りと座標変換。"""

import math
import socket
import struct
from contextlib import closing

from local_frame import gps_to_local_xyz

GPS_PACKET = struct.Struct("<BiiiHd")
LEGACY_PACKET = struct.Struct("<BiiiHffffd")
POSE_PACKET = struct.Struct("<4sBiii4fd")
POSE_MAGIC = b"RBPS"


def motive_position_to_ned(lat_e7, lon_e7, alt_mm):
    """Motive の REF 基準にそろった緯度・経度・高度を NED に変換する。"""
    return gps_to_local_xyz(lat_e7 / 1e7, lon_e7 / 1e7, alt_mm / 1000.0)


def decode_pose_packet(data, rigid_body_ids):
    """姿勢・時刻を検証し、生のクォータニオンと正規化した値を返す。"""
    magic, body_id, lat_e7, lon_e7, alt_mm, qx, qy, qz, qw, timestamp = (
        POSE_PACKET.unpack(data)
    )
    if magic != POSE_MAGIC:
        raise ValueError("パケット識別子が一致しません")
    if body_id not in rigid_body_ids:
        raise ValueError(f"未対応の剛体IDです: {body_id}")
    if not all(math.isfinite(value) for value in (qx, qy, qz, qw, timestamp)):
        raise ValueError("剛体姿勢または時刻に有限値でない値があります")
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if not math.isfinite(norm) or norm == 0:
        raise ValueError("剛体姿勢クォータニオンが不正です")
    return (
        body_id, (lat_e7, lon_e7, alt_mm), (qx, qy, qz, qw), timestamp,
        (qx / norm, qy / norm, qz / norm, qw / norm),
    )


def receive_pose_packets(port, rigid_body_ids, is_running):
    """受信ソケットを管理し、検証を通過した剛体姿勢パケットを渡す。"""
    with closing(socket.socket(socket.AF_INET, socket.SOCK_DGRAM)) as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind(("0.0.0.0", port))
        except OSError as exc:
            print(f"[Motive Pose UDP] Bind failed on {port}: {exc}")
            return

        sock.settimeout(0.5)
        print(f"[Motive Pose UDP] Receiver thread started on port {port}")
        while is_running():
            try:
                data, _ = sock.recvfrom(1024)
            except socket.timeout:
                continue
            except OSError as exc:
                if is_running():
                    print(f"[Motive Pose UDP] Receive failed: {exc}")
                break

            if len(data) != POSE_PACKET.size:
                print(
                    f"[Motive Pose UDP] Invalid packet size: "
                    f"{len(data)} (expected {POSE_PACKET.size})"
                )
                continue
            try:
                packet = decode_pose_packet(data, rigid_body_ids)
            except (struct.error, ValueError, OverflowError) as exc:
                print(f"[Motive Pose UDP] Invalid packet: {exc}")
                continue
            yield packet

    print("[Motive Pose UDP] Receiver thread stopped")
