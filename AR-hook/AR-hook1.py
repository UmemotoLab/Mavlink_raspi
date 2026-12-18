#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import io,os,sys,select,time,math,threading,termios,tty,datetime,signal,argparse
from pathlib import Path
from bisect import bisect_right
from collections import deque
import numpy as np
# ✅ SITL / 接続先確認だけを行う PC では OpenCV が無いことがあります。
#    --help や通信部の起動までを妨げないよう、カメラ依存は遅延エラーにします。
try:
    import cv2
    from cv2 import aruco
except ImportError:  # pragma: no cover - カメラ無し環境向け
    cv2 = None
    aruco = None
from ar_hook_aruco import (
    ARUCO_API_DETECTOR,
    ARUCO_API_LEGACY,
    _aruco_normalize_detection,
    aruco_create_detector_params as _create_detector_params,
    aruco_ids_to_list,
    build_aruco_detector as _build_aruco_detector,
)
from ar_hook_camera import (
    load_camera_calibration,
    open_camera,
    read_camera_frame,
)
from ar_hook_display import draw_marker_poses, start_camera_stream_server as serve_camera_stream
from ar_hook_motive import (
    GPS_PACKET,
    LEGACY_PACKET,
    motive_position_to_ned,
    receive_pose_packets,
)
from ar_hook_recording import build_csv_row, write_recording
from marker_pose_calibration import (
    apply_pose_offset,
    interpolate_pose,
    load_marker_pose_offsets,
    quaternion_to_rotation_matrix_xyzw,
    rotation_matrix_to_quaternion_xyzw,
)
# ✅ ローカルNED原点と高度変換は local_frame.py の 1 箇所に集約しています。
#    原点は固定の REF_LAT/REF_LON/REF_ALT で、起動時原点による正規化は行いません
#    （理由は local_frame.py の docstring を参照）。
from local_frame import (
    REF_ALT,
    REF_LAT,
    REF_LON,
    alt_above_home_to_local_down,
    gps_to_local_xyz,
    home_down_from_position,
    local_down_to_home_relative_alt,
    local_xyz_to_gps,
)
from attitude_freshness import (
    AttitudeFreshness,
    attitude_fallback_used_for_target,
    attitude_stale_timeout_s_from_env,
)
# ✅ MAVLink の接続・受信・送信は mavlink_comm.MavlinkComm が唯一の所有者です。
#    本ファイルは mavutil / recv_match / wait_heartbeat / m.mav.*_send を直接使いません
#    （19d3881 の通信部移行。pymavlink 依存は通信部モジュール側に閉じ込める）。
from mavlink_comm import (
    DEFAULT_LINK_TIMEOUT_S,
    LAND_CUSTOM_MODE,
    STABILIZE_CUSTOM_MODE,
    MavlinkComm,
    MavlinkConnectionError,
    MavlinkSendError,
    MavlinkTimeoutError,
)
# ✅ Motive 位置から GPS_INPUT を生成する GPS 供給部（第 3 段階）。
#    1 シリアル運用で send_GPS3.py とポートを奪い合わないよう、AR-hook 自身が
#    15Hz で送れるようにします。既定は無効（AR_HOOK_GPS_INPUT_ENABLE=1 で有効）。
from gps_supplier import (
    GPS_INPUT_ENV_VAR,
    GpsInputSupplier,
)
# ✅ 接続先は本番デフォルト（/dev/ttyAMA0, 1000000bps, RTS/CTS）のまま、
#    環境変数 / 起動引数 / 対話入力で SITL（UDP）へ切り替えられます。
#    既定値とプロンプトの既定（1=Serial）は connection_config.py が保持します。
from connection_config import (
    PRODUCTION_BAUD,
    PRODUCTION_DEVICE,
    SITL_CONNECTION,
    add_connection_arguments,
    connection_selection_forced,
    resolve_connection_from_args,
)
from target_limiter import (
    clamp_target_deviation,
    frame_step_limit,
    limit_target,
    lost_target_desired,
)
try:
    import pytz
except ImportError:  # pragma: no cover - 標準ライブラリで代替
    class _PytzFallback:
        """pytz が無い環境向けの最小限の timezone 代替。"""

        @staticmethod
        def timezone(name):
            if name == "Asia/Tokyo":
                return datetime.timezone(datetime.timedelta(hours=9))
            return datetime.timezone.utc

    pytz = _PytzFallback()
# Raspberry Pi 5 カメラサポート
try:
    # pyrefly: ignore [missing-import]
    from picamera2 import Picamera2
    HAS_PICAMERA2 = True
except ImportError:
    HAS_PICAMERA2 = False
# ───── ユーザー設定 ─────
STEP = 0.10
# 離陸目標高度 [m]（床＝EKF home 相対）。既定 1.50 m。
# 実験運用は「スペースキーで離陸 → 床から 1.5 m まで自動上昇 → 手動キーで移動」。
# 環境変数 AR_HOOK_TAKEOFF_ALT_M（0.3〜5.0）で起動時に上書きできます。
TAKEOFF_ALT = 1.50
TAKEOFF_ALT_ENV_VAR = "AR_HOOK_TAKEOFF_ALT_M"
TAKEOFF_ALT_MIN_M = 0.30
TAKEOFF_ALT_MAX_M = 5.00
TAKEOFF_STABLE_DURATION_S = 2.0
TAKEOFF_STABLE_MAX_TILT_RAD = math.radians(5.0)
TAKEOFF_STABLE_MAX_SPEED_MPS = 0.10
TAKEOFF_STABLE_ALT_ERROR_M = 0.10
TAKEOFF_POSITION_MAX_AGE_S = 0.5
HOME_STABLE_DURATION_S = 2.0
HOME_MAX_ALT_SPAN_M = 0.10
HOME_MAX_REL_ALT_M = 0.20
# GUIDED+armed を検出して 3 秒後に自動で NAV_TAKEOFF を送る従来動作。
# スペースキー離陸を既定の運用にするため、既定は無効（0）。AR_HOOK_AUTO_TAKEOFF=1 で復活。
AUTO_TAKEOFF_ENV_VAR = "AR_HOOK_AUTO_TAKEOFF"
SEND_HZ = 10  # 従来の状態監視周期（10Hz）。現在は MAVLINK_POLL_INTERVAL_S（5ms）を使用。
AR_MEASUREMENT_FPS = 40
AR_LOG_HZ = 40
AR_FRAME_DURATION_US = round(1_000_000 / AR_MEASUREMENT_FPS)
# ───── 目標更新のクランプ・レート制限設定 ─────
# カメラ追従は毎フレーム「現在位置 + 相対ベクトル」で目標を上書きするため、
# カメラのオフセット誤差や計測遅れがあると誤差が毎フレーム再注入され、
# 指令がじわじわ流れる（積分ドリフト）方向に働きます。
# ここでは 1 フレームあたりの移動量と、現在位置から目標までの偏差を制限します。
TARGET_MAX_SPEED_MPS = 0.50  # 目標指令の最大移動速度 [m/s]（LOIT_SPEED_MS 相当）
TARGET_MAX_STEP_M = frame_step_limit(
    TARGET_MAX_SPEED_MPS, AR_MEASUREMENT_FPS
)  # 1 フレームあたりの最大移動量 [m]
TARGET_MAX_OFFSET_M = 1.20  # 水平方向の最大偏差（現在位置からの半径）[m]
TARGET_MAX_ALT_UP_M = 0.30  # 上昇方向（NED Down の負側）の最大偏差 [m]
TARGET_MAX_ALT_DOWN_M = 0.20  # 下降方向（NED Down の正側）の最大偏差 [m]
# 検出ロスト時: 最大 TARGET_LOST_HOLD_S 秒は目標を保持し、その後は
# TARGET_LOST_DECAY_MPS で現在位置（水平）へ戻して自動復帰します。
TARGET_LOST_HOLD_S = 1.00  # 目標を保持する最大時間 [s]
AR_CARGO_LOSS_TIMEOUT_S = 10.0
AR_CARGO_STABLE_S = 0.30
AR_CARGO_MAX_SAMPLE_GAP_S = 0.15
AR_CARGO_STABLE_RADIUS_M = 0.05
AR_CARGO_MIN_TARGET_CHANGE_M = 0.10
AR_CARGO_MIN_SEND_INTERVAL_S = 0.50
AR_CARGO_ARRIVAL_RADIUS_M = 0.10
AR_CARGO_ARRIVAL_STABLE_S = 1.0
AR_CARGO_CLEARANCE_M = 0.50
AR_CARGO_MIN_HOME_HEIGHT_M = 0.30
AR_CARGO_VERTICAL_STEP_M = 0.10
AR_CARGO_VERTICAL_TOLERANCE_M = 0.08
AR_CARGO_DWELL_S = 10.0
AR_CARGO_DESCENT_TIMEOUT_S = 30.0
TARGET_LOST_DECAY_MPS = 0.15  # 保持時間超過後に現在位置へ戻る速度 [m/s]
# 座標系の前提: クランプは target / gps_now と同じ「REF原点基準のローカル NED（Down）」で
# 評価します。home 相対高度への変換は送信時（send_local_target）だけなので、
# ここの上限値は f6152 の原点・高度基準と矛盾しません。
MASK = 0x09F8
# SET_POSITION_TARGET_GLOBAL_INT の type_mask（デフォルト 0x09F8 は yaw 有効）
# 固定ヨー角 [deg]（MAVLink NED yaw: 0=北, 90=東, 180=南）
# デフォルト 0.0 は従来通り北向き。EKF/circle_params.json の fixed_yaw_deg と
# 同じ扱いで、環境変数 AR_HOOK_TARGET_YAW_DEG により起動時に上書きできる。
TARGET_YAW_DEG = 0.0
TARGET_YAW_ENV_VAR = "AR_HOOK_TARGET_YAW_DEG"
MASK_ENV_VAR = "AR_HOOK_MASK"
CAMERA_WIDTH = 1640
CAMERA_HEIGHT = 1232

# ───── 環境変数による上書き（固定ヨー角・type_mask） ─────
# 既定値（TARGET_YAW_DEG = 0.0, MASK = 0x09F8）は維持したまま、実行時だけ
# 切り替えたい場合に使う。標準ライブラリの os のみを使い、外部依存は増やさない。
#   AR_HOOK_TARGET_YAW_DEG=180.0  → 南向き固定
#   AR_HOOK_MASK=0x0DF8           → yaw を無効化（機体任せ）
def _env_float_param(env_name, default, label, minimum, maximum):
    """環境変数の実数値を読み、範囲を検証する（未設定ならデフォルト）。"""
    raw = os.environ.get(env_name)
    if raw is None or not raw.strip():
        return float(default), "デフォルト"
    try:
        value = float(raw.strip())
    except ValueError:
        sys.exit(
            f"❌ 環境変数 {env_name} の値が数値ではありません: '{raw}'"
            f"（{label}は {minimum} 〜 {maximum} で指定してください）"
        )
    if not math.isfinite(value) or not (minimum <= value <= maximum):
        sys.exit(
            f"❌ 環境変数 {env_name} の値が範囲外です: {raw}"
            f"（{label}は {minimum} 〜 {maximum} で指定してください）"
        )
    return value, f"環境変数 {env_name}"


def _env_mask_param(env_name, default):
    """type_mask を環境変数から読む（'0x09F8' のような16進表記も可）。"""
    raw = os.environ.get(env_name)
    if raw is None or not raw.strip():
        return int(default), "デフォルト"
    try:
        value = int(raw.strip(), 0)
    except ValueError:
        sys.exit(
            f"❌ 環境変数 {env_name} の値が整数ではありません: '{raw}'"
            "（例: 0x09F8）"
        )
    if not (0 <= value <= 0xFFFF):
        sys.exit(
            f"❌ 環境変数 {env_name} の値が範囲外です: {raw}"
            "（0x0000 〜 0xFFFF で指定してください）"
        )
    return value, f"環境変数 {env_name}"


def _env_flag_param(env_name, default):
    """0/1 のスイッチを環境変数から読む（true/false・on/off も可）。"""
    raw = os.environ.get(env_name)
    if raw is None or not raw.strip():
        return bool(default), "デフォルト"
    value = raw.strip().lower()
    if value in ("1", "true", "yes", "on"):
        return True, f"環境変数 {env_name}"
    if value in ("0", "false", "no", "off"):
        return False, f"環境変数 {env_name}"
    sys.exit(
        f"❌ 環境変数 {env_name} の値が 0/1 ではありません: '{raw}'"
        "（0 または 1 で指定してください）"
    )


def _env_int_param(env_name, default, label, minimum, maximum):
    """環境変数の整数値を読み、範囲を検証する（未設定ならデフォルト）。"""
    raw = os.environ.get(env_name)
    if raw is None or not raw.strip():
        return int(default), "デフォルト"
    try:
        value = int(raw.strip(), 10)
    except ValueError:
        sys.exit(
            f"❌ 環境変数 {env_name} の値が整数ではありません: '{raw}'"
            f"（{label}は {minimum} 〜 {maximum} で指定してください）"
        )
    if not (minimum <= value <= maximum):
        sys.exit(
            f"❌ 環境変数 {env_name} の値が範囲外です: {raw}"
            f"（{label}は {minimum} 〜 {maximum} で指定してください）"
        )
    return value, f"環境変数 {env_name}"


TARGET_YAW_DEG, TARGET_YAW_SOURCE = _env_float_param(
    TARGET_YAW_ENV_VAR, TARGET_YAW_DEG, "目標ヨー角 [deg]", 0.0, 360.0
)
MASK, MASK_SOURCE = _env_mask_param(MASK_ENV_VAR, MASK)
# ───── 離陸高度・自動離陸の環境変数上書き ─────
# AR_HOOK_TAKEOFF_ALT_M: 離陸目標高度 [m]（床＝EKF home 相対、0.3〜5.0）。
#   既定 1.50 m。範囲外・数値でない値は起動時にエラー終了する（明示的に止める）。
# AR_HOOK_AUTO_TAKEOFF: GUIDED+armed 3 秒後の自動離陸（従来動作）。既定 0（無効）。
#   実験運用はスペースキー離陸のみを使うため、既定では自動離陸を送らない。
TAKEOFF_ALT, TAKEOFF_ALT_SOURCE = _env_float_param(
    TAKEOFF_ALT_ENV_VAR,
    TAKEOFF_ALT,
    "離陸目標高度（床＝EKF home から）[m]",
    TAKEOFF_ALT_MIN_M,
    TAKEOFF_ALT_MAX_M,
)
AUTO_TAKEOFF_ENABLED, AUTO_TAKEOFF_SOURCE = _env_flag_param(
    AUTO_TAKEOFF_ENV_VAR, 0
)
# ───── カメラ追従の既定設定（カメラ接続時にここを書き換える）─────
# カメラを接続して ArUco 追従を使うときは True に変更する
# （起動時の --camera / --no-camera や環境変数 AR_HOOK_NO_CAMERA でも切替可）。
CAMERA_ENABLED_DEFAULT = True
NO_CAMERA_ENV_VAR = "AR_HOOK_NO_CAMERA"
NO_CAMERA_DEFAULT = 0 if CAMERA_ENABLED_DEFAULT else 1
NO_CAMERA_ENABLED, NO_CAMERA_SOURCE = _env_flag_param(
    NO_CAMERA_ENV_VAR, NO_CAMERA_DEFAULT
)
# ───── ヨー診断表示 ─────
# True: 1HzのTracker表示に、Pixhawk ATTITUDE yawとMotive各剛体のNEDヨー、
#       およびその差（一定オフセットか）を [YawDebug] 行で追加表示する。
DEBUG_YAW = True
# ───── CSV 記録方式 ─────
# 既定（0）: 起動から終了まで常時自動記録し、終了時に保存する。
# 手動（1）: r キーで記録開始・s キーで停止して保存する（AR_HOOK_MANUAL_RECORDING=1）。
MANUAL_RECORDING_ENV_VAR = "AR_HOOK_MANUAL_RECORDING"
MANUAL_RECORDING_ENABLED, MANUAL_RECORDING_SOURCE = _env_flag_param(
    MANUAL_RECORDING_ENV_VAR, 0
)
# ───── GUIDED setpoint の定期再送（送信が途切れたときの保険）─────
# カメラ追従（40Hz）とキー入力（押した瞬間だけ）では、手動キー運用や離陸直後
# （キーを離している間）に setpoint が途切れ、ArduPilot の GUIDED 目標タイムアウト
# （GUID_TIMEOUT）に掛かる可能性があります。GUIDED かつ離陸到達後
# （initial_target_set）は、control_loop が「クランプ済みの target」を一定周期で
# 再送します（target は変更しません）。
#   AR_HOOK_SETPOINT_RESEND_HZ=0  → 無効（既定。GUID_OPTIONS=64 の S-Curve 軌道再初期化による振動を防ぐ）
#   AR_HOOK_SETPOINT_RESEND_HZ=5  → 0.2 秒ごとに再送（必要な場合のみ明示指定）
# 範囲 0〜20 の外・数値でない値は起動時にエラー終了します。
SETPOINT_RESEND_HZ_ENV_VAR = "AR_HOOK_SETPOINT_RESEND_HZ"
SETPOINT_RESEND_HZ_DEFAULT = 0.0
SETPOINT_RESEND_HZ_MIN = 0.0
SETPOINT_RESEND_HZ_MAX = 20.0
SETPOINT_RESEND_HZ, SETPOINT_RESEND_HZ_SOURCE = _env_float_param(
    SETPOINT_RESEND_HZ_ENV_VAR,
    SETPOINT_RESEND_HZ_DEFAULT,
    "setpoint 再送周期 [Hz]（0 で無効）",
    SETPOINT_RESEND_HZ_MIN,
    SETPOINT_RESEND_HZ_MAX,
)
# 再送間隔 [s]。0（無効）のときは inf にして「再送しない」を表す。
SETPOINT_RESEND_INTERVAL_S = (
    1.0 / SETPOINT_RESEND_HZ if SETPOINT_RESEND_HZ > 0 else float("inf")
)
# 経過時間の比較に使う許容差 [s]。time.monotonic() の丸め（例: 0.4 - 0.2 が
# 0.19999999999999996 になる）で 1 周期ぶん送信が遅れるのを防ぎます。
SETPOINT_RESEND_TOLERANCE_S = 1e-6
# ───── GPS_INPUT 供給（Motive → Pixhawk）─────
# 実機はシリアル 1 本（/dev/ttyAMA0）しか使えないため、send_GPS3.py と同じ
# ポートを奪い合わないよう、AR-hook 自身が Motive 位置から GPS_INPUT を
# 15Hz で送れるようにします。既定は無効（従来どおり一切送らない）。
#   AR_HOOK_GPS_INPUT_ENABLE=1 → 有効（Motive の ID1 位置を受信してから送信開始）
#   AR_HOOK_GPS_INPUT_ENABLE=0 → 無効（一切送らない）
# 注意: 有効時は send_GPS3.py を同時に動かさないでください（二重送信で EKF 混乱）。
GPS_INPUT_DEFAULT = 0
GPS_INPUT_ENABLED, GPS_INPUT_SOURCE = _env_flag_param(
    GPS_INPUT_ENV_VAR, GPS_INPUT_DEFAULT
)
# 供給部の実体（main() で生成・起動。Motive 受信スレッドはこの変数を参照する）
gps_input_supplier = None
# ───── ArUco・カメラ追跡設定 ─────
CARGO_MARKER_SIZE = 0.040
CARGO_MARKER_IDS = (1, 2, 3, 4)
CARGO_MARKER_PITCH = 0.150
HOOK_MARKER_SIZE = 0.025
HOOK_MARKER_IDS = (5, 6, 7, 8)
HOOK_MARKER_PITCH = 0.040
# Plate center to hook tip in the plate frame, in meters.
# X points right, Y up, and Z out of the printed face.
HOOK_TIP_OFFSET_M = (0.0, 0.0, 0.0)
# ───── カメラ Motive rigid body 設定 ─────
DRONE_RIGID_BODY_ID = 1
CARGO_RIGID_BODY_ID = 2
HAND_RIGID_BODY_ID = 3
CAMERA_RIGID_BODY_ID = DRONE_RIGID_BODY_ID
# カメラ取り付け方向の設定
# 'front' : 前向きカメラ（テスト用）  OpenCV Z(前)=body X, X(右)=body Y, Y(下)=body Z
# 'down'  : 下向きカメラ（実機用）   OpenCV Z(下)=body Z, X(右)=body Y, Y(画像下=機体後方)=-body X
CAMERA_MOUNT_DIRECTION = 'down'
# ───── 下向きカメラの取付ヨーと yaw 指令の関係 ─────
# CAMERA_MOUNT_DIRECTION = 'down' のとき、画像座標系と機体座標系のずれ
# （カメラの取付ヨー）は座標変換側ですでに吸収している:
#   * _camera_to_ned_rotation_from_euler() / _camera_rotation_from_motive() の
#     R_cv_to_body が「OpenCV +X = body +Y、画像下 = 機体後方」を表現している
#   * Motive カメラ rigid body の姿勢、および CAMERA_ROT_OFFSET
#   * camera_extrinsics.json（光学中心オフセット）、
#     marker_pose_offsets.json（マーカーと剛体の固定姿勢）
# そのため TARGET_YAW_DEG は「機体の向き（NED heading, 0=北）」だけを指定し、
# 画像側の目標方向は上記の変換結果から求まる。ここへ取付ヨーを再加算すると
# 上記の座標変換・校正値と二重補正になり、marker_pose_offsets.json /
# camera_extrinsics.json の校正内容と矛盾するので、追加オフセットは
# 既定で 0.0（= 補正なし）とする。
# 上記の校正で吸収しきれない残留分がある場合に限り、この定数へ残留角 [deg] を
# 設定して TARGET_YAW_SEND_DEG として指令へ反映する（校正ファイル側の値を
# 変更したうえで併用しないこと）。
CAMERA_MOUNT_YAW_OFFSET_DEG = 0.0
# SET_POSITION_TARGET_GLOBAL_INT に載せる実際の目標ヨー [deg]
TARGET_YAW_SEND_DEG = TARGET_YAW_DEG + CAMERA_MOUNT_YAW_OFFSET_DEG
# Camera optical origin relative to the selected pose/GPS reference, expressed
# in the OpenCV camera frame (meters). camera_extrinsics.json can override it.
CAMERA_OPTICAL_OFFSET = np.array([0.0, 0.0, 0.0], dtype=np.float32)
# ───── カメラ座標系オフセット設定 ─────
# verify_displacement.py から算出された誤差 (Motive - AR生値) を設定します
# 補正後座標 = 回転オフセット @ 生の検出座標 + 並進オフセット
# 単位: メートル / 行列

# カメラ取り付け回転オフセット (3x3 行列)
CAMERA_ROT_OFFSET = np.eye(3, dtype=np.float32)

# カメラから手先（ID1）へのオフセット (回転 + 並進)
HAND_ROT_OFFSET = np.eye(3, dtype=np.float32)
HAND_OFFSET_CAM_X = 0.0
HAND_OFFSET_CAM_Y = 0.0
HAND_OFFSET_CAM_Z = 0.0

# カメラから荷物中心へのオフセット (回転 + 並進)
CARGO_ROT_OFFSET = np.eye(3, dtype=np.float32)
CARGO_OFFSET_CAM_X = 0.0
CARGO_OFFSET_CAM_Y = 0.0
CARGO_OFFSET_CAM_Z = 0.0

SCRIPT_DIR = Path(__file__).resolve().parent if "__file__" in locals() else Path.cwd()
CAMERA_EXTRINSICS_FILE = SCRIPT_DIR / "camera_extrinsics.json"
CAMERA_OPTICAL_OFFSETS = {"motive": CAMERA_OPTICAL_OFFSET.copy(),
                          "ardupilot": CAMERA_OPTICAL_OFFSET.copy()}
if CAMERA_EXTRINSICS_FILE.exists():
    try:
        import json
        with CAMERA_EXTRINSICS_FILE.open("r", encoding="utf-8") as f:
            _camera_extrinsics = json.load(f)
        _profiles = _camera_extrinsics.get("profiles", {})
        if not _profiles and "camera_optical_offset_cv_m" in _camera_extrinsics:
            _profiles = {"motive": _camera_extrinsics}
        for _source in CAMERA_OPTICAL_OFFSETS:
            if _source in _profiles:
                _offset = np.asarray(
                    _profiles[_source]["camera_optical_offset_cv_m"], dtype=np.float64
                ).reshape(3)
                if not np.all(np.isfinite(_offset)):
                    raise ValueError(f"{_source} camera optical offset must be finite")
                CAMERA_OPTICAL_OFFSETS[_source] = _offset.astype(np.float32)
        CAMERA_OPTICAL_OFFSET = CAMERA_OPTICAL_OFFSETS["motive"]
        print(
            "✓ カメラ光学中心の外部オフセットをロードしました "
            f"({CAMERA_EXTRINSICS_FILE}): {CAMERA_OPTICAL_OFFSET.tolist()} m"
        )
    except Exception as exc:
        print(f"⚠ {CAMERA_EXTRINSICS_FILE.name}を読めません ({exc}); 0 mで続行")
else:
    print(f"ℹ 外部補正なし: {CAMERA_EXTRINSICS_FILE.name} (0 m)")

print(f"ℹ カメラ取付方向: {CAMERA_MOUNT_DIRECTION}")

MARKER_POSE_OFFSET_FILE = Path(__file__).parent / "marker_pose_offsets.json"
MARKER_POSE_OFFSETS = (
    load_marker_pose_offsets(MARKER_POSE_OFFSET_FILE)
    if MARKER_POSE_OFFSET_FILE.exists()
    else {}
)
if MARKER_POSE_OFFSETS:
    print(f"✓ ARマーカーとMotive剛体の固定姿勢オフセットをロードしました: {MARKER_POSE_OFFSET_FILE.name}")
else:
    print(f"ℹ 固定姿勢オフセットなし（未校正）: {MARKER_POSE_OFFSET_FILE.name}")

# ───── 基準点設定 ─────
# ✅ ローカル NED 原点（REF_LAT/REF_LON/REF_ALT）の定義は local_frame.py の
#    1 箇所だけです。Motive SDKの固定GPS基準点と一致させ、異なるCSV間で
#    NED原点を共有するため、ここでは再定義しません（同名で import 済み）。
# ✅ TARGET_HEIGHT_ABOVE_TAKEOFF は「離陸地点（EKF home）からの高さ」[m] です。
#    target['z']（REF基準のDown）へ設定するときは
#    alt_above_home_to_local_down() で変換します。
# ✅ 既定値を 1.10 m から 1.50 m へ変更しました（離陸目標 TAKEOFF_ALT = 1.50 m と整合）。
#    カメラ追従の基準高さ・キーボード t（基準点復帰）・自動移動の高さが同じ値を使います。
TARGET_HEIGHT_ABOVE_TAKEOFF = 1.50
# ───── 実験開始位置（単一定義） ─────
# 離陸後に自動で移動する開始位置、およびキーボード t（基準点復帰）が使う座標です。
# 既定値は従来の t キーと同じ座標・同じ高さ（離陸地点から TARGET_HEIGHT_ABOVE_TAKEOFF）
# なので、環境変数を設定しない限り既定挙動は変わりません。
#   AR_HOOK_START_LAT / AR_HOOK_START_LON   : 緯度・経度 [deg]
#   AR_HOOK_START_HEIGHT_M                  : 離陸地点からの高さ [m]
EXPERIMENT_START_LAT = 36.0757693
EXPERIMENT_START_LON = 136.2132945
EXPERIMENT_START_HEIGHT_ABOVE_TAKEOFF = TARGET_HEIGHT_ABOVE_TAKEOFF
EXPERIMENT_START_LAT_ENV_VAR = "AR_HOOK_START_LAT"
EXPERIMENT_START_LON_ENV_VAR = "AR_HOOK_START_LON"
EXPERIMENT_START_HEIGHT_ENV_VAR = "AR_HOOK_START_HEIGHT_M"
EXPERIMENT_START_LAT, EXPERIMENT_START_LAT_SOURCE = _env_float_param(
    EXPERIMENT_START_LAT_ENV_VAR,
    EXPERIMENT_START_LAT,
    "実験開始位置の緯度 [deg]",
    -90.0,
    90.0,
)
EXPERIMENT_START_LON, EXPERIMENT_START_LON_SOURCE = _env_float_param(
    EXPERIMENT_START_LON_ENV_VAR,
    EXPERIMENT_START_LON,
    "実験開始位置の経度 [deg]",
    -180.0,
    180.0,
)
EXPERIMENT_START_HEIGHT_ABOVE_TAKEOFF, EXPERIMENT_START_HEIGHT_SOURCE = (
    _env_float_param(
        EXPERIMENT_START_HEIGHT_ENV_VAR,
        EXPERIMENT_START_HEIGHT_ABOVE_TAKEOFF,
        "実験開始位置の高さ（離陸地点から）[m]",
        0.05,
        10.0,
    )
)
# REF フレームでの開始位置（自動移動の目標）。gps_to_local_xyz() は純関数なので
# 起動時に 1 回だけ求めれば十分です。
EXPERIMENT_START_X_M, EXPERIMENT_START_Y_M, _ = gps_to_local_xyz(
    EXPERIMENT_START_LAT, EXPERIMENT_START_LON, REF_ALT
)
# ───── 離陸後の自動移動（開始位置へ整列） ─────
# 既定は無効。AR_HOOK_AUTO_START=1 で水平保持が安定してから自動移動します。
# 有効時は IDLE → TAKEOFF_WAIT → AUTO_TO_START → ARRIVED → TRACK の順に遷移し、
# TRACK に入るまでカメラ追従による target の書き換えを抑止します。
AUTO_START_ENV_VAR = "AR_HOOK_AUTO_START"
AUTO_START_ENABLED, AUTO_START_SOURCE = _env_flag_param(AUTO_START_ENV_VAR, 0)
AUTO_START_ARRIVE_XY_ENV_VAR = "AR_HOOK_AUTO_START_ARRIVE_XY_M"
AUTO_START_ARRIVE_Z_ENV_VAR = "AR_HOOK_AUTO_START_ARRIVE_Z_M"
AUTO_START_ARRIVE_FRAMES_ENV_VAR = "AR_HOOK_AUTO_START_ARRIVE_FRAMES"
AUTO_START_TIMEOUT_ENV_VAR = "AR_HOOK_AUTO_START_TIMEOUT_S"
AUTO_START_ARRIVE_XY_M, AUTO_START_ARRIVE_XY_SOURCE = _env_float_param(
    AUTO_START_ARRIVE_XY_ENV_VAR,
    0.15,
    "自動移動の到着判定（水平距離）[m]",
    0.01,
    5.0,
)
AUTO_START_ARRIVE_Z_M, AUTO_START_ARRIVE_Z_SOURCE = _env_float_param(
    AUTO_START_ARRIVE_Z_ENV_VAR,
    0.10,
    "自動移動の到着判定（高さ差）[m]",
    0.01,
    5.0,
)
AUTO_START_ARRIVE_FRAMES, AUTO_START_ARRIVE_FRAMES_SOURCE = _env_int_param(
    AUTO_START_ARRIVE_FRAMES_ENV_VAR,
    2,
    "自動移動の到着判定（連続フレーム数）",
    1,
    1000,
)
AUTO_START_TIMEOUT_S, AUTO_START_TIMEOUT_SOURCE = _env_float_param(
    AUTO_START_TIMEOUT_ENV_VAR,
    30.0,
    "自動移動のタイムアウト [s]",
    0.1,
    600.0,
)
CSV_DIR = Path.home() / "LOGS_Pixhawk6c"
CSV_DIR.mkdir(exist_ok=True)
# ───── カメラ向きソース設定 ─────
# "motive" = Motive rigid body (デフォルト), "ardupilot" = ArduPilot磁気センサー(IMU姿勢)
CAMERA_ORIENTATION_SOURCE = "motive"
# ───── MAVLink ATTITUDE 鮮度設定 ─────
# CAMERA_ORIENTATION_SOURCE == "ardupilot" では姿勢を MAVLink ATTITUDE から取得する。
# "motive" でも Motive 姿勢（カメラ rigid body / ID1 rigid body）が未受信のときは
# ATTITUDE へフォールバックする（_active_camera_to_ned_rotation 参照）。
# 古い ATTITUDE でフォールバック目標を作り続けると誤誘導になるため、受信からの
# 経過時間がしきい値を超えたら自動誘導目標の更新を停止し、前回目標を保持する。
# しきい値の既定は 100ms。環境変数 ARHOOK_ATTITUDE_STALE_TIMEOUT_MS で変更可能。
ATTITUDE_STALE_TIMEOUT_S = attitude_stale_timeout_s_from_env()
ATTITUDE_STALE_WARN_INTERVAL_S = 1.0  # 警告ログのレート制限（1秒に1回）
_attitude_freshness = AttitudeFreshness(
    stale_timeout_s=ATTITUDE_STALE_TIMEOUT_S,
    warning_interval_s=ATTITUDE_STALE_WARN_INTERVAL_S,
)
CAMERA_STREAM_PORT = 8765
_camera_stream_lock = threading.Lock()
_camera_stream_jpeg = None
# ───── 状態変数 ─────
running = True
ar_tracking_lock = threading.Lock()
ar_tracking_request = None
recording = True  # ← 既定は常に記録（AR_HOOK_MANUAL_RECORDING=1 で r/s 手動切替）
recording_lock = threading.Lock()
recording_session = None
pixhawk_attitude_time_s = float('nan')  # ATTITUDEを最後に受信したホスト時刻
pixhawk_attitude_received = False
target = {'x':0.0, 'y':0.0, 'z':0.0}
gps_now = {'x':0.0, 'y':0.0, 'z':0.0}  # ✅ REF原点基準のローカルNED（起動時正規化なし）
# ✅ gps_origin は「離陸地点（EKF home）を REF フレームで表した参照点」です。
#    原点そのものは local_frame.REF_LAT/REF_LON/REF_ALT の 1 箇所だけで、
#    ここには同じ原点で表した座標を保持します（位置の減算・正規化には使いません）。
#    z は REF基準の Down [m] で、target/送信高度の変換に使います。
#    未確定を表すため初期値は nan（NaN の間は高度変換・送信を行いません）。
gps_origin = {'x':0.0, 'y':0.0, 'z':float('nan')}
current_roll_rad = 0.0   # MAVLinkから取得する実時間ロール角（ラジアン）
current_pitch_rad = 0.0  # MAVLinkから取得する実時間ピッチ角（ラジアン）
current_yaw_rad = 0.0    # MAVLinkから取得する実時間ヨー角（ラジアン）
current_yaw_deg = 180.0  # MAVLinkから取得する実時間ヨー角（度）
data_records = []
origin = None
io_lock = threading.Lock()
# ───── MAVLink 送信の排他（通信部へ移設済み） ─────
# 95501 で導入した mav_send_lock は、19d3881 の通信部移行に伴い
# MavlinkComm._send_lock へ移設しました（このファイルには送信ロックを置きません）。
# ・pymavlink の書き込み（m.mav.*_send）は通信部だけが行い、そこ 1 本のロックで直列化します。
# ・取得順序は「io_lock → 通信部の _send_lock」の一方向のみです。
# ・io_lock を保持したまま送信ラッパーを呼ばないこと（保持区間で送信しない）。
# ・送信は必ず「MAVLink 送受信ラッパー」セクションの関数経由で行います。
initial_target_set = False
takeoff_hold_active = False
takeoff_hold_xy = None
last_gps_position_s = None
guided_mode_active = False  # Guidedモード判定用
# GUIDED setpoint を最後に送った時刻（time.monotonic）。カメラスレッドと
# キーボードスレッドが共有し、定期再送の重複送信を避けるために io_lock 配下で
# 読み書きします（None は未送信）。書き換えは send_local_target() の 1 箇所です。
_last_setpoint_sent_s = None
# ───── スペースキー離陸（手動離陸）の状態 ─────
# 「スペースキーで離陸 → 床から TAKEOFF_ALT まで自動上昇 → キーで手動移動」の運用で使います。
#   * SPACE_TAKEOFF_KEY: キーボードスレッドが離陸指令として扱うキー（半角スペース）。
#   * space_takeoff_sent: 送信済みフラグ。押し続け・キーリピートでも 1 回だけ送ります。
#   * space_takeoff_alt: 実際に送った高度 [m]（ログ・テスト用。未送信は nan）。
#   * vehicle_armed_confirmed: monitor_vehicle() が HEARTBEAT から確定した armed
#     （通信部の 2 連続フレーム確定値）。スペース離陸の前提条件に使います。
SPACE_TAKEOFF_KEY = " "
space_takeoff_sent = False
# 端末はキーを離したイベントを返さないため、直前のスペース入力からの間隔で判定する。
SPACE_LAND_KEY_GAP_S = 1.0
LAND_CONFIRM_TIMEOUT_S = 5.0
landing_requested_at_s = None
landing_confirmed = False

space_takeoff_alt = float('nan')
vehicle_armed_confirmed = False
# 最後に確定した荷物中心と回転ベクトル（カメラ座標系）を保持
last_center_cam = None
last_rvec_cargo = None
cargo_center_world = {'x':0.0, 'y':0.0, 'z':0.0}
cargo_detected = False
id1_detected = False
dist_id1_to_cargo_x = float('nan')
dist_id1_to_cargo_y = float('nan')
dist_id1_to_cargo_z = float('nan')
cargo_center_cam_x = float('nan')
cargo_center_cam_y = float('nan')

# ✅ 目標のクランプ・レート制限の作動状況（CSV記録用）
# commit_target_command() が唯一の書き換え元で、record_data() が io_lock 内で読む
target_limit_log = {
    'desired': (0.0, 0.0, 0.0),   # 制限前の計測目標 [m]（NED）
    'limited': (0.0, 0.0, 0.0),   # 制限後の目標 [m]（NED）
    'rate_active': False,         # レートリミッタが作動した
    'xy_clamp_active': False,     # 水平偏差クランプが作動した
    'z_clamp_up_active': False,   # 上昇側（NED Down の負側）の上限に達した
    'z_clamp_down_active': False, # 下降側（NED Down の正側）の上限に達した
    'invalid': False,             # 計測値が NaN/inf で前回目標を維持した
    'hold_active': False,         # 検出ロストで目標を保持中
    'hold_elapsed_s': 0.0,        # 検出ロストからの経過時間 [s]
    'decay_active': False,        # 保持時間超過後に現在位置へ減衰復帰中
    'source': "none",             # 更新元: camera / keyboard / lost_hold / lost_decay
}
_target_lost_started_s = None  # 検出ロスト開始時刻（time.monotonic）
# 一度でもカメラ追従で目標を更新したか（未追従時のロスト処理を無効にする）
_target_tracked_once = False

# ───── 離陸後の自動移動（開始位置へ整列）の状態機械 ─────
# 無効時は "DISABLED" のまま何も変更しません（従来挙動を維持）。
AUTO_START_PHASE_DISABLED = "DISABLED"
AUTO_START_PHASE_IDLE = "IDLE"
AUTO_START_PHASE_TAKEOFF_WAIT = "TAKEOFF_WAIT"
AUTO_START_PHASE_AUTO_TO_START = "AUTO_TO_START"
AUTO_START_PHASE_ARRIVED = "ARRIVED"
AUTO_START_PHASE_TRACK = "TRACK"
AUTO_START_PHASE_TIMEOUT = "TIMEOUT"
AUTO_START_PHASE_ABORTED = "ABORTED"
AUTO_START_ACTIVE_PHASES = (
    AUTO_START_PHASE_TAKEOFF_WAIT,
    AUTO_START_PHASE_AUTO_TO_START,
    AUTO_START_PHASE_ARRIVED,
)
auto_start_phase = (
    AUTO_START_PHASE_IDLE if AUTO_START_ENABLED else AUTO_START_PHASE_DISABLED
)
auto_start_started_s = None      # AUTO_TO_START 開始時刻（time.monotonic）
auto_start_elapsed_s = 0.0       # AUTO_TO_START 開始からの経過 [s]（CSV）
auto_start_dist_m = float('nan') # 開始位置までの水平距離 [m]（CSV）
auto_start_arrival_count = 0     # 到着条件を連続で満たしたフレーム数
auto_start_arrived_logged = False
auto_start_timeout_warned = False
auto_start_abort_logged = False

# カメラ座標系での位置情報（CSV記録用、オフセット適用前の生値）
cargo_cam_raw = [float('nan'), float('nan'), float('nan')]
hand_cam_raw = [float('nan'), float('nan'), float('nan')]
motive_cargo_cam = [float('nan'), float('nan'), float('nan')]
motive_hand_cam = [float('nan'), float('nan'), float('nan')]
ar_hand_attitude_cam = [float('nan'), float('nan'), float('nan')]
ar_hand_attitude_world = [float('nan'), float('nan'), float('nan')]

# ───── 新規追加: Motive UDP受信スレッド ─────
import socket, struct
MOTIVE_POSE_PORT = 15770
# ✅ Drone Motive Position & Attitude (ID1マーカー + センサ)
motive_drone_x = 0.0
motive_drone_y = 0.0
motive_drone_z = 0.0
motive_roll_rad = 0.0
motive_pitch_rad = 0.0
motive_yaw_rad = 0.0
motive_attitude_received = False
motive_drone_pos_received = False
MOTIVE_RIGID_BODY_IDS = (DRONE_RIGID_BODY_ID, CARGO_RIGID_BODY_ID, HAND_RIGID_BODY_ID)
MOTIVE_POSE_HISTORY_SECONDS = 10.0
MOTIVE_POSE_INTERPOLATION_MAX_GAP_S = 0.1
MOTIVE_POSE_MATCH_WAIT_S = 0.05
MOTIVE_CLOCK_OFFSET_WINDOW = deque(maxlen=400)
motive_clock_offset_s = float("nan")
motive_rigid_body_quaternions = {
    rigid_body_id: [float('nan')] * 4
    for rigid_body_id in MOTIVE_RIGID_BODY_IDS
}
motive_rigid_body_attitudes_ned = {
    rigid_body_id: [float('nan')] * 3
    for rigid_body_id in MOTIVE_RIGID_BODY_IDS
}
motive_rigid_body_attitude_received = {
    rigid_body_id: False
    for rigid_body_id in MOTIVE_RIGID_BODY_IDS
}
motive_rigid_body_positions_ned = {
    rigid_body_id: [float('nan')] * 3
    for rigid_body_id in MOTIVE_RIGID_BODY_IDS
}
motive_rigid_body_pose_quaternions = {
    rigid_body_id: [float('nan')] * 4
    for rigid_body_id in MOTIVE_RIGID_BODY_IDS
}
motive_rigid_body_pose_times_s = {
    rigid_body_id: float('nan')
    for rigid_body_id in MOTIVE_RIGID_BODY_IDS
}
motive_rigid_body_pose_received = {
    rigid_body_id: False
    for rigid_body_id in MOTIVE_RIGID_BODY_IDS
}
motive_rigid_body_pose_history = {
    rigid_body_id: []
    for rigid_body_id in MOTIVE_RIGID_BODY_IDS
}
ar_marker_pose_log = {
    name: {
        "no_offset_position_ned": [float('nan')] * 3,
        "pre_offset_position_ned": [float('nan')] * 3,
        "pre_offset_quaternion_ned": [float('nan')] * 4,
        "position_ned": [float('nan')] * 3,
        "quaternion_ned": [float('nan')] * 4,
        "timestamp_s": float('nan'),
        "camera_timestamp_s": float('nan'),
        "received": False,
    }
    for name in ("hand", "cargo")
}

# ✅ Cargo Motive Position & Orientation (ID2-5マーカー)
motive_cargo_x = 0.0
motive_cargo_y = 0.0
motive_cargo_z = 0.0
motive_cargo_qx = 0.0
motive_cargo_qy = 0.0
motive_cargo_qz = 0.0
motive_cargo_qw = 1.0
motive_cargo_received = False
motive_cargo_pos_received = False

# ✅ Camera Motive Position & Orientation (カメラ rigid body, ID=CAMERA_RIGID_BODY_ID)
motive_camera_x = 0.0
motive_camera_y = 0.0
motive_camera_z = 0.0
motive_camera_qx = 0.0
motive_camera_qy = 0.0
motive_camera_qz = 0.0
motive_camera_qw = 1.0
motive_camera_received = False
motive_camera_pose_time_s = 0.0

# カメラ座標系 → NED ワールド座標系の合成回転行列と並進ベクトル
# motive_udp_listener() がリアルタイムに更新する
R_cam_to_world = np.eye(3, dtype=np.float32)   # 初期値: 単位行列
t_cam_world    = np.zeros(3, dtype=np.float32)  # 初期値: 原点

# Ground truth relative distance (Drone relative to cargo center, in cargo local frame)
motive_rel_x = float('nan')
motive_rel_y = float('nan')
motive_rel_z = float('nan')

MOTIVE_TO_NED_ROTATION = np.array([
    [1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0],
    [0.0, -1.0, 0.0],
], dtype=np.float32)
MOTIVE_TO_NED_QUATERNION_XYZW = (
    -math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5)
)


def _quaternion_multiply_xyzw(left, right):
    lx, ly, lz, lw = left
    rx, ry, rz, rw = right
    return (
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    )


def _motive_quaternion_to_ned_xyzw(qx, qy, qz, qw):
    quaternion_norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if not math.isfinite(quaternion_norm) or quaternion_norm == 0:
        raise ValueError("Motive quaternion must be finite and nonzero")
    motive_quaternion = tuple(
        component / quaternion_norm for component in (qx, qy, qz, qw)
    )
    frame_x, frame_y, frame_z, frame_w = MOTIVE_TO_NED_QUATERNION_XYZW
    inverse_frame_quaternion = (-frame_x, -frame_y, -frame_z, frame_w)
    return _quaternion_multiply_xyzw(
        _quaternion_multiply_xyzw(
            MOTIVE_TO_NED_QUATERNION_XYZW, motive_quaternion
        ),
        inverse_frame_quaternion,
    )


def quaternion_to_euler_ned(qx, qy, qz, qw):
    roll  = math.atan2(2*(qw*qx+qy*qz), 1-2*(qx**2+qy**2))
    pitch = math.asin(max(-1,min(1, 2*(qw*qy-qz*qx))))
    yaw   = math.atan2(2*(qw*qz+qx*qy), 1-2*(qy**2+qz**2))
    return roll, pitch, yaw


def _angle_difference_deg(target_rad, reference_rad):
    """2つの角度[rad]の差を (-180, 180] 度で返す。"""
    return math.degrees(math.atan2(
        math.sin(target_rad - reference_rad),
        math.cos(target_rad - reference_rad),
    ))


def format_yaw_debug_line(pixhawk_yaw_rad, pixhawk_received, motive_attitudes):
    """PixhawkヨーとMotive各剛体ヨーの比較文字列を作る（診断専用）。

    Args:
        pixhawk_yaw_rad: MAVLink ATTITUDE の yaw [rad]。
        pixhawk_received: ATTITUDE を受信済みなら True。
        motive_attitudes: {rigid_body_id: (attitude, quaternion, received)}。
            attitude は (roll, pitch, yaw)[rad]、quaternion は (qx, qy, qz, qw)。

    Returns:
        1行の文字列。Pixhawk差が一定なら、PixhawkヨーがMotiveヨーと無関係
        （コンパス由来など）であることを示す。再計算差は変換式の自己診断で、
        正常時は 0 deg になる。
    """
    if pixhawk_received:
        header = (
            "[YawDebug] Pixhawk ATTITUDE yaw="
            f"{math.degrees(pixhawk_yaw_rad):+7.2f}deg "
            "(MAVLink生値・Motive変換ではない)"
        )
    else:
        header = "[YawDebug] Pixhawk ATTITUDE yaw=N/A (ATTITUDE未受信)"

    parts = []
    for rigid_body_id, (attitude, quaternion, received) in motive_attitudes.items():
        if not received:
            parts.append(f"RB{rigid_body_id}=N/A")
            continue
        body_yaw_rad = attitude[2]
        try:
            recomputed_yaw_rad = quaternion_to_euler_ned(
                *_motive_quaternion_to_ned_xyzw(*quaternion)
            )[2]
        except ValueError:
            parts.append(
                f"RB{rigid_body_id} NEDyaw="
                f"{math.degrees(body_yaw_rad):+7.2f}deg (再計算不能)"
            )
            continue
        recompute_error_deg = _angle_difference_deg(
            recomputed_yaw_rad, body_yaw_rad
        )
        pixhawk_offset_deg = _angle_difference_deg(
            pixhawk_yaw_rad, body_yaw_rad
        )
        parts.append(
            f"RB{rigid_body_id} NEDyaw={math.degrees(body_yaw_rad):+7.2f}deg "
            f"(再計算差={recompute_error_deg:+.1e}deg, "
            f"Pixhawk差={pixhawk_offset_deg:+7.2f}deg)"
        )
    if not parts:
        return header
    return header + " | " + " | ".join(parts)


def _motive_yaw_south_positive(yaw_ned_rad):
    yaw = (yaw_ned_rad + math.pi) % (2 * math.pi)
    if yaw > math.pi:
        yaw -= 2 * math.pi
    return yaw


def _store_motive_rigid_body_attitude(rigid_body_id, qx, qy, qz, qw):
    global motive_roll_rad, motive_pitch_rad, motive_yaw_rad
    global motive_attitude_received
    if rigid_body_id not in MOTIVE_RIGID_BODY_IDS:
        return

    quat_norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if not math.isfinite(quat_norm) or quat_norm == 0:
        raise ValueError(f"invalid rigid-body quaternion for ID {rigid_body_id}")
    raw_quaternion = [component / quat_norm for component in (qx, qy, qz, qw)]
    ned_quaternion = _motive_quaternion_to_ned_xyzw(
        *raw_quaternion
    )
    attitude_ned = quaternion_to_euler_ned(*ned_quaternion)

    with io_lock:
        motive_rigid_body_quaternions[rigid_body_id] = raw_quaternion
        motive_rigid_body_attitudes_ned[rigid_body_id] = list(attitude_ned)
        motive_rigid_body_attitude_received[rigid_body_id] = True
        if rigid_body_id == 1:
            motive_roll_rad, motive_pitch_rad = attitude_ned[:2]
            motive_yaw_rad = attitude_ned[2]
            motive_attitude_received = True

def quaternion_to_rotation_matrix(qx, qy, qz, qw):
    """クォータニオン → 3x3 回転行列 (右手系, 標準形式)"""
    return np.array([
        [1 - 2*(qy**2 + qz**2),     2*(qx*qy - qw*qz),       2*(qx*qz + qw*qy)],
        [2*(qx*qy + qw*qz),         1 - 2*(qx**2 + qz**2),   2*(qy*qz - qw*qx)],
        [2*(qx*qz - qw*qy),         2*(qy*qz + qw*qx),       1 - 2*(qx**2 + qy**2)]
    ], dtype=np.float32)


def _apply_marker_pose_offset(name, position_camera, rotation_camera):
    offset = MARKER_POSE_OFFSETS.get(name)
    position = np.asarray(position_camera, dtype=np.float64)
    rotation = np.asarray(rotation_camera, dtype=np.float64)
    if offset is None:
        return position.astype(np.float32), rotation.astype(np.float32)
    offset_position, offset_quaternion = offset
    quaternion = rotation_matrix_to_quaternion_xyzw(rotation)
    corrected_position, corrected_quaternion = apply_pose_offset(
        position, quaternion, offset_position, offset_quaternion
    )
    corrected_rotation = quaternion_to_rotation_matrix_xyzw(
        corrected_quaternion
    )
    return corrected_position.astype(np.float32), corrected_rotation.astype(np.float32)


def rotation_matrix_to_quaternion_xyzw(rotation):
    """Convert a proper rotation matrix to a normalized (x, y, z, w) quaternion."""
    trace = float(np.trace(rotation))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        quaternion = (
            (rotation[2, 1] - rotation[1, 2]) / scale,
            (rotation[0, 2] - rotation[2, 0]) / scale,
            (rotation[1, 0] - rotation[0, 1]) / scale,
            0.25 * scale,
        )
    elif rotation[0, 0] > rotation[1, 1] and rotation[0, 0] > rotation[2, 2]:
        scale = math.sqrt(
            1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]
        ) * 2.0
        quaternion = (
            0.25 * scale,
            (rotation[0, 1] + rotation[1, 0]) / scale,
            (rotation[0, 2] + rotation[2, 0]) / scale,
            (rotation[2, 1] - rotation[1, 2]) / scale,
        )
    elif rotation[1, 1] > rotation[2, 2]:
        scale = math.sqrt(
            1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]
        ) * 2.0
        quaternion = (
            (rotation[0, 1] + rotation[1, 0]) / scale,
            0.25 * scale,
            (rotation[1, 2] + rotation[2, 1]) / scale,
            (rotation[0, 2] - rotation[2, 0]) / scale,
        )
    else:
        scale = math.sqrt(
            1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]
        ) * 2.0
        quaternion = (
            (rotation[0, 2] + rotation[2, 0]) / scale,
            (rotation[1, 2] + rotation[2, 1]) / scale,
            0.25 * scale,
            (rotation[1, 0] - rotation[0, 1]) / scale,
        )
    norm = math.sqrt(sum(component * component for component in quaternion))
    if not math.isfinite(norm) or norm == 0.0:
        raise ValueError("rotation matrix did not produce a valid quaternion")
    return tuple(component / norm for component in quaternion)


def _camera_rotation_from_motive(qx, qy, qz, qw):
    ned_quaternion = _motive_quaternion_to_ned_xyzw(qx, qy, qz, qw)
    R_body_to_ned = quaternion_to_rotation_matrix(*ned_quaternion)
    if CAMERA_MOUNT_DIRECTION == 'front':
        R_cv_to_body = np.array([
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0]
        ], dtype=np.float32)
    else:
        R_cv_to_body = np.array([
            [0.0, -1.0, 0.0],
            [1.0,  0.0, 0.0],
            [0.0,  0.0, 1.0]
        ], dtype=np.float32)
    return R_body_to_ned @ R_cv_to_body @ CAMERA_ROT_OFFSET


def _store_motive_pose_history(rigid_body_id, timestamp, position_ned, quaternion):
    sample = (
        float(timestamp),
        tuple(float(value) for value in position_ned),
        tuple(float(value) for value in quaternion),
    )
    with io_lock:
        history = motive_rigid_body_pose_history[rigid_body_id]
        index = bisect_right([entry[0] for entry in history], sample[0])
        history.insert(index, sample)
        cutoff = history[-1][0] - MOTIVE_POSE_HISTORY_SECONDS
        first_valid = bisect_right([entry[0] for entry in history], cutoff)
        del history[:first_valid]


def _camera_pose_at_frame_time(frame_timestamp_s):
    with io_lock:
        samples = list(motive_rigid_body_pose_history[CAMERA_RIGID_BODY_ID])
    pose = interpolate_pose(
        samples,
        frame_timestamp_s,
        max_gap_s=MOTIVE_POSE_INTERPOLATION_MAX_GAP_S,
    )
    if pose is None:
        return None

    position_ned_raw, quaternion = pose
    rotation = _camera_rotation_from_motive(*quaternion)
    position_ned = position_ned_raw + rotation @ CAMERA_OPTICAL_OFFSET
    sample_times = [sample[0] for sample in samples]
    insertion = bisect_right(sample_times, frame_timestamp_s)
    pose_timestamp_s = (
        frame_timestamp_s
        if insertion and insertion < len(sample_times)
        else sample_times[max(0, min(insertion, len(sample_times) - 1))]
    )
    return rotation, position_ned, pose_timestamp_s, position_ned_raw


def _apply_motive_camera_pose(position_ned, qx, qy, qz, qw, timestamp):
    global motive_camera_x, motive_camera_y, motive_camera_z
    global motive_camera_qx, motive_camera_qy, motive_camera_qz, motive_camera_qw
    global motive_camera_pose_time_s, motive_camera_received
    global R_cam_to_world, t_cam_world
    R_total = _camera_rotation_from_motive(qx, qy, qz, qw)
    cam_pos_corrected = (
        np.asarray(position_ned, dtype=np.float32)
        + R_total @ CAMERA_OPTICAL_OFFSET
    )
    with io_lock:
        motive_camera_x = float(cam_pos_corrected[0])
        motive_camera_y = float(cam_pos_corrected[1])
        motive_camera_z = float(cam_pos_corrected[2])
        motive_camera_qx = qx
        motive_camera_qy = qy
        motive_camera_qz = qz
        motive_camera_qw = qw
        motive_camera_pose_time_s = timestamp
        R_cam_to_world = R_total.copy()
        t_cam_world = cam_pos_corrected.copy()
        motive_camera_received = True


def publish_gps_input_pose(rigid_body_id, position_ned, unix_time_s,
                           yaw_rad=None):
    """Motive 受信スレッドから GPS 供給部へ最新位置を渡す（剛体 ID=1 のみ）。

    供給部が無効（`gps_input_supplier is None` または enabled=False）のときは
    何もせず False を返します。既定動作（GPS_INPUT を送らない）は変わりません。
    io_lock は保持せずに呼び出してください（位置は値のコピー）。
    """
    supplier = gps_input_supplier
    if supplier is None:
        return False
    try:
        is_drone = int(rigid_body_id) == DRONE_RIGID_BODY_ID
    except (TypeError, ValueError):
        return False
    if not is_drone:
        return False
    return supplier.update_pose(position_ned, unix_time_s, yaw_rad=yaw_rad)


def motive_udp_listener():
    global motive_drone_x, motive_drone_y, motive_drone_z
    global motive_roll_rad, motive_pitch_rad, motive_yaw_rad
    global motive_attitude_received, motive_drone_pos_received
    global motive_cargo_x, motive_cargo_y, motive_cargo_z
    global motive_cargo_received, motive_cargo_pos_received
    global motive_cargo_qx, motive_cargo_qy, motive_cargo_qz, motive_cargo_qw
    global motive_camera_x, motive_camera_y, motive_camera_z, motive_camera_received
    global motive_camera_qx, motive_camera_qy, motive_camera_qz, motive_camera_qw
    global R_cam_to_world, t_cam_world
    global motive_rel_x, motive_rel_y, motive_rel_z
    
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
    except AttributeError:
        pass
    
    try:
        sock.bind(('0.0.0.0', 15769))
    except Exception as e:
        print(f"[Motive UDP] Bind failed: {e}")
        return

    sock.settimeout(0.5)
    print("[Motive UDP] Receiver thread started on port 15769")

    while running:
        try:
            data, addr = sock.recvfrom(1024)
            if len(data) == GPS_PACKET.size:
                rigid_body_id, lat_e7, lon_e7, alt_mm, yaw_cdeg, packet_ts = GPS_PACKET.unpack(data)
                if rigid_body_id != DRONE_RIGID_BODY_ID:
                    continue
                position = motive_position_to_ned(lat_e7, lon_e7, alt_mm)
                with io_lock:
                    motive_drone_x, motive_drone_y, motive_drone_z = position
                    motive_drone_pos_received = True
                publish_gps_input_pose(
                    rigid_body_id, position, packet_ts,
                    yaw_rad=math.radians(yaw_cdeg / 100.0),
                )
                continue

            if len(data) == LEGACY_PACKET.size:
                rigid_body_id, lat_e7, lon_e7, alt_mm, yaw_cdeg, qx, qy, qz, qw, packet_ts = (
                    LEGACY_PACKET.unpack(data)
                )
                if rigid_body_id not in MOTIVE_RIGID_BODY_IDS:
                    continue
                position = motive_position_to_ned(lat_e7, lon_e7, alt_mm)
                _store_motive_rigid_body_attitude(rigid_body_id, qx, qy, qz, qw)
                if rigid_body_id == DRONE_RIGID_BODY_ID:
                    with io_lock:
                        motive_drone_x, motive_drone_y, motive_drone_z = position
                        motive_drone_pos_received = True
                    publish_gps_input_pose(
                        rigid_body_id, position, packet_ts,
                        yaw_rad=math.radians(yaw_cdeg / 100.0),
                    )
                if rigid_body_id == CAMERA_RIGID_BODY_ID:
                    _apply_motive_camera_pose(position, qx, qy, qz, qw, packet_ts)
                if rigid_body_id == CARGO_RIGID_BODY_ID:
                    with io_lock:
                        motive_cargo_x, motive_cargo_y, motive_cargo_z = position
                        motive_cargo_qx, motive_cargo_qy, motive_cargo_qz, motive_cargo_qw = qx, qy, qz, qw
                        motive_cargo_received = True
                        motive_cargo_pos_received = True
        except socket.timeout:
            continue
        except Exception as e:
            print(f"[Motive UDP] Error: {e}")
            time.sleep(0.1)
            
    sock.close()
    print("[Motive UDP] Receiver thread stopped")

def motive_rigid_body_pose_udp_listener():
    global motive_drone_x, motive_drone_y, motive_drone_z
    global motive_drone_pos_received
    global motive_cargo_x, motive_cargo_y, motive_cargo_z
    global motive_cargo_qx, motive_cargo_qy, motive_cargo_qz, motive_cargo_qw
    global motive_cargo_received, motive_cargo_pos_received
    global motive_rel_x, motive_rel_y, motive_rel_z
    for packet in receive_pose_packets(MOTIVE_POSE_PORT, MOTIVE_RIGID_BODY_IDS, lambda: running):
        try:
            rigid_body_id, coordinates, (qx, qy, qz, qw), timestamp, normalized_quaternion = packet
            # Motive and the camera may use different wall-clock origins.
            # Estimate their offset from packet arrival times; the minimum
            # over a rolling window limits the effect of variable UDP delay.
            receive_time_s = time.time()
            clock_offset_candidate_s = receive_time_s - timestamp
            with io_lock:
                MOTIVE_CLOCK_OFFSET_WINDOW.append(clock_offset_candidate_s)
                global motive_clock_offset_s
                motive_clock_offset_s = min(MOTIVE_CLOCK_OFFSET_WINDOW)
            _store_motive_rigid_body_attitude(rigid_body_id, qx, qy, qz, qw)
            position_ned = motive_position_to_ned(*coordinates)
            _store_motive_pose_history(
                rigid_body_id, timestamp, position_ned, normalized_quaternion
            )
            with io_lock:
                motive_rigid_body_positions_ned[rigid_body_id] = list(position_ned)
                motive_rigid_body_pose_quaternions[rigid_body_id] = list(
                    normalized_quaternion
                )
                motive_rigid_body_pose_times_s[rigid_body_id] = timestamp
                motive_rigid_body_pose_received[rigid_body_id] = True
            if rigid_body_id == DRONE_RIGID_BODY_ID:
                with io_lock:
                    motive_drone_x, motive_drone_y, motive_drone_z = position_ned
                    motive_drone_pos_received = True
                    # GPS_INPUT の yaw は ID1 の NED 姿勢から作る（0=北）。
                    gps_input_yaw_rad = motive_rigid_body_attitudes_ned[DRONE_RIGID_BODY_ID][2]
                # io_lock を離れてから供給部へ渡す（送信ロックをロック内で取らない）。
                # 供給部が無効なら False を返すだけで、従来動作は変わらない。
                publish_gps_input_pose(
                    rigid_body_id, position_ned, timestamp, yaw_rad=gps_input_yaw_rad
                )
            if rigid_body_id == CARGO_RIGID_BODY_ID:
                with io_lock:
                    motive_cargo_x, motive_cargo_y, motive_cargo_z = position_ned
                    motive_cargo_qx = qx
                    motive_cargo_qy = qy
                    motive_cargo_qz = qz
                    motive_cargo_qw = qw
                    motive_cargo_received = True
                    motive_cargo_pos_received = True
            if rigid_body_id == CAMERA_RIGID_BODY_ID:
                _apply_motive_camera_pose(
                    position_ned, qx, qy, qz, qw, timestamp
                )
            if rigid_body_id in (HAND_RIGID_BODY_ID, CARGO_RIGID_BODY_ID):
                with io_lock:
                    if (motive_rigid_body_pose_received[HAND_RIGID_BODY_ID]
                            and motive_rigid_body_pose_received[CARGO_RIGID_BODY_ID]):
                        hand = np.asarray(motive_rigid_body_positions_ned[HAND_RIGID_BODY_ID])
                        cargo = np.asarray(motive_rigid_body_positions_ned[CARGO_RIGID_BODY_ID])
                        cargo_q = motive_rigid_body_pose_quaternions[CARGO_RIGID_BODY_ID]
                        cargo_rotation = quaternion_to_rotation_matrix(
                            *_motive_quaternion_to_ned_xyzw(*cargo_q)
                        )
                        motive_rel_x, motive_rel_y, motive_rel_z = map(
                            float, cargo_rotation.T @ (hand - cargo)
                        )
        except (struct.error, ValueError, OverflowError) as exc:
            print(f"[Motive Pose UDP] Invalid packet: {exc}")


# ───── キー入力処理 ─────
def get_key():
    """1 文字のキー入力を非ブロッキングで読む（端末が無い場合は None）。

    stdin が TTY でない（/dev/null・パイプ・閉じた fd）場合に
    select/read が例外を出しても、キーボード制御スレッドを落とさない。
    """
    try:
        readable, _, _ = select.select([sys.stdin], [], [], 0)
        if readable:
            try:
                return os.read(sys.stdin.fileno(), 1).decode("ascii", errors="ignore")
            except (io.UnsupportedOperation, AttributeError, OSError, ValueError):
                return sys.stdin.read(1)
    except (OSError, ValueError, AttributeError):
        return None
    return None
# ───── MAVLink接続と設定 ─────
def input_with_timeout(prompt, timeout=5, default='1'):
    try:
        termios.tcflush(sys.stdin.fileno(), termios.TCIFLUSH)
    except Exception:
        pass
    print(prompt, end='', flush=True)
    rlist, _, _ = select.select([sys.stdin], [], [], timeout)
    if rlist:
        try:
            return sys.stdin.readline().strip()
        except Exception:
            return default
    else:
        print(f"\n[タイムアウト] {timeout}秒間入力がなかったため、デフォルト値 '{default}' を使用します。")
        return default

def build_arg_parser():
    """起動引数（MAVLink 接続先の切り替え）を定義します。

    本番デフォルトを変えないため、引数を省略した場合は従来どおり
    対話プロンプト（既定 1=Serial）で接続先を選びます。
    """
    parser = argparse.ArgumentParser(
        description=(
            "AR-hook: ArUco 追従 + MAVLink"
            "（本番シリアル / SITL UDP 切替）"
        )
    )
    add_connection_arguments(parser)
    parser.add_argument(
        "--no-camera",
        action="store_true",
        default=False,
        help=(
            "カメラを開かずに GUIDED 制御・MAVLink・キーボード操作のみを実行する"
            f"（環境変数 {NO_CAMERA_ENV_VAR}=1 でも有効）"
        ),
    )
    parser.add_argument(
        "--camera",
        action="store_true",
        default=False,
        help=(
            "カメラを有効化して ArUco 追従を実行する"
            f"（環境変数 {NO_CAMERA_ENV_VAR}=0 でも有効）"
        ),
    )
    return parser


def _print_connection_menu():
    """従来の接続方法メニュー（既定は 1=Serial のまま）に SITL を追加表示。"""
    print("\n" + "="*50)
    print(" 接続方法を選択してください")
    print(
        f" 1: Serial接続 ({PRODUCTION_DEVICE}, {PRODUCTION_BAUD} baud, "
        "RTS/CTS有効) ※デフォルト"
    )
    print(" 2: USB接続 (/dev/ttyACM0, 115200 baud)")
    print(f" 3: SITL接続 ({SITL_CONNECTION}) ※UDP")
    print("    （--sitl / AR_HOOK_SITL=1 でも選択できます）")
    print("="*50)


def connect_mavlink(connection=None, args=None):
    """MAVLink 通信部を生成して接続する（シリアルを開くのはここ 1 回だけ）。

    実体は mavlink_comm.MavlinkComm が持つため、AR-hook1.py 側では
    mavutil.mavlink_connection / wait_heartbeat を直接呼びません。

    Args:
        connection: connection_config.ConnectionConfig。指定時は対話しない
            （検証スクリプト・自動実行向け）。
        args: argparse の Namespace。--connection / --device / --sitl が
            指定されていれば対話プロンプトを省略します。
    """
    try:
        if connection is None:
            if connection_selection_forced(args):
                connection = resolve_connection_from_args(args)
                print(
                    "\n✓ 接続先（環境変数/起動引数）: "
                    f"{connection.describe()}"
                )
            else:
                _print_connection_menu()
                choice = input_with_timeout(
                    "選択 (1, 2 または 3): ", timeout=5, default='1'
                )
                connection = resolve_connection_from_args(args, choice=choice)
                print(f"✓ 接続先: {connection.describe()}")
        else:
            print(f"\n✓ 接続先: {connection.describe()}")
    except ValueError as exc:
        print(f"❌ 接続設定エラー: {exc}")
        sys.exit(1)

    comm = MavlinkComm(
        connection.device,
        baud=connection.baud,
        rtscts=connection.rtscts,
    )
    try:
        comm.connect()  # 接続・HEARTBEAT 待ちの表示は通信部が行います
    except MavlinkTimeoutError:
        print("❌ ハートビートの受信タイムアウト: Pixhawkからの応答がありません。")
        if connection.is_network:
            print("SITL の起動と接続方向（udpin / udpout）を確認してください。")
        else:
            print("配線やPixhawkの電源、BaudRate設定を確認してください。")
        sys.exit(1)
    except MavlinkConnectionError as exc:
        print(f"❌ MAVLink接続エラー: {exc}")
        print("配線やPixhawkの電源、BaudRate設定を確認してください。")
        sys.exit(1)
    return comm
# ───── MAVLink 送受信ラッパー ─────
# ここから下は「どのスレッドから何を送るか」だけを書きます。実際の送信は
# MavlinkComm の内部ロック（前提タスク 95501 の mav_send_lock を _send_lock へ移設したもの）
# で直列化されます。送信ロックはこの 1 本だけなので二重取得はありません。
# ・m.mav.*_send を直接呼ばないこと。
# ・io_lock を保持したままこれらの関数を呼ばないこと
#   （取得順序は io_lock → 通信部の _send_lock の一方向のみ）。
# ───── MAVLink 受信周期 ─────
# ATTITUDE (id 30): 25000us = 40Hz。
#   AR_MEASUREMENT_FPS = 40Hz で目標を生成するため、従来の 200000us (5Hz) では
#   姿勢が最大 200ms 古くなり、40Hz の Motive 経路と精度差が出る。
#   そこで 40Hz 相当まで引き上げる。ATTITUDE は payload 28 バイト・フレーム全体で
#   40 バイト程度なので 40Hz でも約 1.6kB/s（1Mbps リンクの 1.5% 前後）であり、
#   TELEM1 の帯域に対して十分余裕がある。
#   25000us が通らない/帯域が厳しい環境では 20000us (50Hz) を代替値として使う
#   （姿勢鮮度はさらに上がるが、40Hz のカメラ計測には 25000us で十分）。
# GPS_RAW_INT (24) / GLOBAL_POSITION_INT (33): 200000us (5Hz) を据え置く。
#   位置は従来の状態監視（10Hz）で扱うが、GPS 自体の更新が 5Hz であり、
#   周期を上げても情報が増えずリンク帯域だけ消費するため現状維持とする。
#   （GPS_RAW_INT は本スクリプトの位置計測には使用していない）
ATTITUDE_MSG_INTERVAL_US = 25000
POSITION_MSG_INTERVAL_US = 200000
STARTUP_MODE_TIMEOUT_S = 5.0


def stabilize_on_startup(comm):
    """DISARM を確認して起動時に一度だけ STABILIZE を要求する。"""
    for request_mode in (True, False):
        deadline = time.monotonic() + STARTUP_MODE_TIMEOUT_S
        while time.monotonic() < deadline:
            state = comm.snapshot()
            if state.link_lost:
                print("⚠ 起動時の STABILIZE 確認を中止しました（リンク切断）")
                return False
            if state.armed_raw or state.armed:
                print("⚠ armed のため、起動時のモード切り替えを中止しました")
                return False
            if (state.disarmed_confirmed
                    and 0 <= state.heartbeat_age_s < DEFAULT_LINK_TIMEOUT_S):
                if state.custom_mode == state.custom_mode_confirmed == STABILIZE_CUSTOM_MODE:
                    print("✓ 起動時の STABILIZE モードを確認しました")
                    return True
                if (request_mode and state.custom_mode is not None
                        and state.custom_mode == state.custom_mode_confirmed):
                    try:
                        comm.set_copter_mode(STABILIZE_CUSTOM_MODE)
                    except MavlinkSendError as exc:
                        print(f"⚠ 起動時の STABILIZE 指令を送信できませんでした: {exc}")
                        return False
                    print("ℹ 起動時の STABILIZE 指令を送信しました（確認待ち）")
                    break
            time.sleep(0.05)
        else:
            print("⚠ 起動時に STABILIZE を確認できませんでした。送信機でモードを確認してください")
            return False
    return False


def set_msg_rate(comm):
    """受信頻度の要求（起動時に 1 回だけ呼ぶ）。

    周期の値は 12794（ATTITUDE 40Hz 化）の要求を正とする。
    mavlink_comm の set_message_interval() は周期を決めない薄い送信 API なので、
    40Hz の要求が通信部側から二重に発行されることはない（発行箇所はここ 1 箇所）。
    """
    for mid in (24, 33):
        comm.set_message_interval(mid, POSITION_MSG_INTERVAL_US)
    # ATTITUDE(30) は 40Hz（1 フレーム 25ms）を要求する
    comm.set_message_interval(30, ATTITUDE_MSG_INTERVAL_US)


def send_takeoff_command(comm, alt):
    """離陸指令（MAV_CMD_NAV_TAKEOFF）。"""
    comm.takeoff(alt)


def start_takeoff_hold(comm):
    """離陸位置を固定して離陸を要求する。"""
    global takeoff_hold_active, takeoff_hold_xy
    with io_lock:
        if takeoff_hold_active:
            return False
        if (not math.isfinite(gps_origin['z'])
                or last_gps_position_s is None
                or time.monotonic() - last_gps_position_s > TAKEOFF_POSITION_MAX_AGE_S):
            return False
        takeoff_hold_active = True
        if (last_gps_position_s is not None
                and time.monotonic() - last_gps_position_s <= TAKEOFF_POSITION_MAX_AGE_S
                and all(math.isfinite(gps_now[axis]) for axis in ('x', 'y'))):
            takeoff_hold_xy = gps_now['x'], gps_now['y']
    try:
        send_takeoff_command(comm, TAKEOFF_ALT)
    except MavlinkSendError:
        with io_lock:
            takeoff_hold_active = False
            takeoff_hold_xy = None
        raise
    return True


def request_space_takeoff(comm):
    """スペースキーによる離陸指令（TAKEOFF_ALT、既定 1.50 m）を 1 回だけ送る。

    実験運用は次の手順です（自動離陸は既定で無効）。
        GCS で GUIDED → arm → スペースキーで離陸 → キーで手動移動

    前提条件（どちらも monitor_vehicle() が HEARTBEAT から確定した値）:
        * ``guided_mode_active``: 確定 GUIDED（通信部の 2 連続フレーム確定値）
        * ``vehicle_armed_confirmed``: 確定 armed（同上）
    満たさない場合は送信せず、理由を 1 行だけ表示します。

    押し続け・キーリピートで再送しないよう、送信後は ``space_takeoff_sent`` を
    立てます（1 セッションで 1 回だけ。GUIDED を解除して入り直しても再送しません）。

    Args:
        comm: MAVLink 通信部（MavlinkComm）

    Returns:
        bool: 離陸指令を送ったら True、送らなかったら False。
    """
    global space_takeoff_sent, space_takeoff_alt
    if landing_requested_at_s is not None or landing_confirmed:
        return False
    if space_takeoff_sent:
        print(
            f"ℹ スペース離陸: 送信済みです（{space_takeoff_alt:.1f}m、再送しません）"
        )
        return False
    if not guided_mode_active:
        print("⚠ スペース離陸: GUIDED モードではないため送信しません")
        return False
    if not vehicle_armed_confirmed:
        print("⚠ スペース離陸: 未 armed のため送信しません（先に arm してください）")
        return False
    if not start_takeoff_hold(comm):
        if not takeoff_hold_active:
            print("⚠ 離陸待機: GPS 3D Fix と地上の高度・鉛直速度の安定を確認してください")
        return False
    space_takeoff_sent = True
    space_takeoff_alt = float(TAKEOFF_ALT)
    print(
        f"✓ スペースキーで離陸指令（{TAKEOFF_ALT:.1f}m）"
        f" — 床（EKF home）から {TAKEOFF_ALT:.1f}m まで自動上昇します"
    )
    return True


def request_space_land(comm):
    """離陸到達後の明示入力で LAND を要求し、応答待ちの間は GUIDED 送信を止める。"""
    global landing_requested_at_s
    with io_lock:
        if landing_requested_at_s is not None or landing_confirmed or not initial_target_set:
            return False

    state = comm.snapshot()
    if (state.link_lost or not state.guided or not state.guided_raw
            or not state.armed or not state.armed_raw
            or not 0 <= state.heartbeat_age_s < DEFAULT_LINK_TIMEOUT_S):
        print("⚠ スペース着陸: GUIDED・armed と通信状態を確認できないため送信しません")
        return False

    with io_lock:
        landing_requested_at_s = time.monotonic()
    try:
        comm.land()
    except MavlinkSendError as exc:
        with io_lock:
            landing_requested_at_s = None
        print(f"⚠ スペース着陸: LAND 指令の送信に失敗しました: {exc}")
        return False

    print("✓ スペースキーで着陸指令を送信（LAND モードの確認待ち）")
    return True


def update_landing_status(state):
    """確定 HEARTBEAT の LAND 遷移と応答タイムアウトを記録する。"""
    global landing_requested_at_s, landing_confirmed
    with io_lock:
        if landing_requested_at_s is None:
            return
        confirmed = state.custom_mode_confirmed == LAND_CUSTOM_MODE
        if not confirmed and time.monotonic() - landing_requested_at_s < LAND_CONFIRM_TIMEOUT_S:
            return
        landing_requested_at_s = None
        landing_confirmed = confirmed
    if confirmed:
        print("✓ LAND モードを確認しました")
    else:
        print("⚠ LAND モードを確認できませんでした。GCS でモードを確認してください")


def send_setpoint(comm, lat_i, lon_i, alt, yaw_deg=None):
    """Guided 目標（SET_POSITION_TARGET_GLOBAL_INT）を送信する。

    Args:
        lat_i, lon_i: 緯度・経度（度 × 1e7 の整数）。
        alt: 相対高度 [m]（MAV_FRAME_GLOBAL_RELATIVE_ALT_INT = EKF home 相対）。
        yaw_deg: 目標ヨー角 [deg]（MAVLink NED, 0=北）。省略時は設定値
                 TARGET_YAW_SEND_DEG（既定 0.0、環境変数 AR_HOOK_TARGET_YAW_DEG で
                 上書き可）を使う。9c2a5 の yaw 引数は通信部経由でも維持する。
    """
    if yaw_deg is None:
        yaw_deg = TARGET_YAW_SEND_DEG
    yaw_rad = math.radians(yaw_deg)  # 送信ロック取得前に変換しておく
    comm.setpoint(lat_i, lon_i, alt, yaw_rad=yaw_rad, type_mask=MASK)
# ───── 座標変換 ─────
# ✅ gps_to_local_xyz() / local_xyz_to_gps() の実体は local_frame.py に移しました。
#    ローカル NED 原点は REF_LAT/REF_LON/REF_ALT の 1 箇所だけで、
#    gps_now も gps_origin も同じ原点を参照します（起動時原点の正規化は廃止）。
def send_local_target(comm, x, y, z, home_down_m):
    """REF原点基準のローカル目標を、home相対高度のGLOBAL_INT指令として送信します。

    MAV_FRAME_GLOBAL_RELATIVE_ALT_INT は EKF home（離陸地点）からの高度を要求する
    ため、水平は REF 基準の緯度経度へ、高度は local_down_to_home_relative_alt()
    で home 相対高度へ変換してから送ります（変換はこの 1 関数経由に統一）。

    Args:
        comm: MAVLink 通信部（MavlinkComm）
        x, y: REF原点基準の北・東 [m]
        z: REF原点基準の Down [m]
        home_down_m: 離陸地点の Down 座標 [m]（gps_origin['z']）

    Returns:
        送信した home 相対高度 [m]。着陸要求中または LAND 確認後は None。
    """
    global _last_setpoint_sent_s
    with io_lock:
        if landing_requested_at_s is not None or landing_confirmed:
            return None
        if takeoff_hold_active:
            if not initial_target_set:
                return None
            x, y, z = target['x'], target['y'], target['z']
    lat, lon, _alt_ref = local_xyz_to_gps(x, y, z)
    alt_above_home = local_down_to_home_relative_alt(z, home_down_m)
    # ヨーは固定ヨー設定（TARGET_YAW_DEG / AR_HOOK_TARGET_YAW_DEG、既定 0.0=北向き）
    send_setpoint(
        comm, int(lat * 1e7), int(lon * 1e7), alt_above_home,
        yaw_deg=TARGET_YAW_SEND_DEG,
    )
    # ✅ 送信時刻を io_lock 配下で共有する（定期再送の重複送信防止）。
    #    送信は済んでいるので、ここから io_lock を取っても取得順序
    #    （io_lock → 通信部の _send_lock）に反しない。
    with io_lock:
        _last_setpoint_sent_s = time.monotonic()
    return alt_above_home


def can_send_guided_setpoint(guided_active, target_ready, home_down_m):
    """Guided 目標を送信してよいかを判定する唯一の入口。

    - ``guided_active``: monitor_vehicle() が HEARTBEAT から更新する GUIDED 判定。
      GUIDED 以外（STABILIZE / LOITER / LAND など）では setpoint を送らない。
    - ``target_ready``: 離陸高度到達後に True になる ``initial_target_set``。
      キーボードの u/m/h/l は離陸前から操作できるため ``None`` を渡して
      この条件を課さない。
    - ``home_down_m``: 離陸地点の Down 座標。未確定（nan/None）の間は、
      home 相対高度へ変換できないため送らない。

    カメラ追従・検出ロスト時・キーボード操作の 3 経路すべてがこの関数を使い、
    「GUIDED 以外では送らない」を 1 箇所で保証する。
    """
    if not guided_active or landing_requested_at_s is not None or landing_confirmed:
        return False
    if target_ready is not None and not target_ready:
        return False
    return home_down_m is not None and math.isfinite(home_down_m)


def resend_target_if_due(comm, now_s=None):
    """確定済み target を一定周期で再送する（GUIDED 目標タイムアウト対策）。

    カメラ追従（40Hz）とキーボード操作（押した瞬間だけ）では、手動キー運用や
    離陸直後に setpoint が途切れ、ArduPilot の GUIDED 目標タイムアウト
    （GUID_TIMEOUT）に掛かる可能性があります。ここでは target を変更せず
    （commit_target_command() は呼ばない）、クランプ済みの現在 target を
    send_local_target() で送るだけにします。

    送信条件:
        * ``AR_HOOK_SETPOINT_RESEND_HZ`` > 0（既定 0 = 無効）
        * 直近の送信（カメラ／キーボード経路を含む）から 1/Hz 秒以上経過
          → カメラが 40Hz で送っている間やキー入力直後は重複送信しない
        * can_send_guided_setpoint() が真（GUIDED かつ ``initial_target_set``
          かつ home 高度確定）。GUIDED 以外・未離陸・home 未確定では送らない。

    呼び出し側は io_lock を保持せずに呼び出してください（この関数が内部で取る）。

    Args:
        comm: MAVLink 通信部（MavlinkComm）
        now_s: 現在時刻 [s]（省略時は time.monotonic()。テスト用に注入できる）

    Returns:
        bool: 送信したら True、条件を満たさず送らなかったら False。
    """
    if SETPOINT_RESEND_HZ <= 0:
        return False
    now = time.monotonic() if now_s is None else float(now_s)
    with io_lock:
        if target_limit_log["source"] in (
                "camera", "camera_hold", "camera_descend", "camera_return"):
            return False
        last_sent_s = _last_setpoint_sent_s
        guided_active = guided_mode_active
        target_ready = initial_target_set
        home_down_m = gps_origin['z']
        send_x, send_y, send_z = target['x'], target['y'], target['z']
    if not can_send_guided_setpoint(guided_active, target_ready, home_down_m):
        return False
    if not all(math.isfinite(value) for value in (send_x, send_y, send_z)):
        return False
    elapsed_s = None if last_sent_s is None else now - last_sent_s
    if elapsed_s is not None and elapsed_s < (
        SETPOINT_RESEND_INTERVAL_S - SETPOINT_RESEND_TOLERANCE_S
    ):
        return False
    return send_local_target(comm, send_x, send_y, send_z, home_down_m) is not None


def rotation_matrix_to_euler_rpy(rotation):
    """Extract intrinsic ZYX yaw-pitch-roll as (roll, pitch, yaw) in radians."""
    pitch = math.asin(max(-1.0, min(1.0, -float(rotation[2, 0]))))
    if abs(math.cos(pitch)) > 1e-6:
        roll = math.atan2(float(rotation[2, 1]), float(rotation[2, 2]))
        yaw = math.atan2(float(rotation[1, 0]), float(rotation[0, 0]))
    else:
        roll = math.atan2(-float(rotation[1, 2]), float(rotation[1, 1]))
        yaw = 0.0
    return roll, pitch, yaw


def _unwrap_angle_near(angle, reference):
    """Return an equivalent angle (modulo 2*pi) nearest to reference."""
    return angle + 2.0 * math.pi * round((reference - angle) / (2.0 * math.pi))


def rotation_matrix_to_euler_rpy_continuous(rotation, previous_rpy=None):
    """Convert to a temporally continuous Euler representation for display/logging.

    Euler angles have multiple equivalent representations. Select the candidate
    nearest to the previous frame, including the alternate ZYX branch, then
    unwrap each component. This function is for visualization/logging only;
    quaternion rotations remain the source for pose transforms and comparisons.
    """
    roll, pitch, yaw = rotation_matrix_to_euler_rpy(rotation)
    if previous_rpy is None or not all(
        math.isfinite(value) for value in previous_rpy
    ):
        return roll, pitch, yaw

    candidates = (
        (roll, pitch, yaw),
        (roll + math.pi, math.pi - pitch, yaw + math.pi),
    )
    continuous_candidates = [
        tuple(_unwrap_angle_near(value, previous) for value, previous in zip(
            candidate, previous_rpy
        ))
        for candidate in candidates
    ]
    return min(
        continuous_candidates,
        key=lambda candidate: sum(
            (value - previous) ** 2
            for value, previous in zip(candidate, previous_rpy)
        ),
    )


def ar_marker_front_facing_reference_rotation():
    return HAND_ROT_OFFSET @ np.diag(
        [1.0, -1.0, -1.0]
    ).astype(np.float32)


def ar_marker_relative_attitude_rpy(
    rotation, reference_rotation, previous_rpy=None
):
    rotation_q = rotation_matrix_to_quaternion_xyzw(rotation)
    reference_q = rotation_matrix_to_quaternion_xyzw(reference_rotation)
    inverse_reference_q = (
        -reference_q[0], -reference_q[1], -reference_q[2], reference_q[3]
    )
    relative_q = _quaternion_multiply_xyzw(
        inverse_reference_q, rotation_q
    )
    return rotation_matrix_to_euler_rpy_continuous(
        quaternion_to_rotation_matrix(*relative_q), previous_rpy
    )


def _camera_to_ned_rotation_from_euler(roll_rad, pitch_rad, yaw_rad):
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
    R_body_to_ned = np.array([
        [cp*cy,  sr*sp*cy - cr*sy,  cr*sp*cy + sr*sy],
        [cp*sy,  sr*sp*sy + cr*cy,  cr*sp*sy - sr*cy],
        [-sp,    sr*cp,            cr*cp]
    ], dtype=np.float32)
    if CAMERA_MOUNT_DIRECTION == 'front':
        R_cv_to_body = np.array([
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0]
        ], dtype=np.float32)
    else:
        R_cv_to_body = np.array([
            [0.0, -1.0, 0.0],
            [1.0,  0.0, 0.0],
            [0.0,  0.0, 1.0]
        ], dtype=np.float32)
    return R_body_to_ned @ R_cv_to_body


def _active_camera_to_ned_rotation():
    """現在の姿勢ソースからカメラ→NED回転行列を返す。

    motive モードで Motive カメラ rigid body / ID1 rigid body の姿勢が受信できて
    いる場合は Motive 姿勢を使う。それらが無い場合と ardupilot モードでは
    MAVLink ATTITUDE（current_roll/pitch/yaw）にフォールバックする。
    フォールバックを使う経路だけが ATTITUDE 鮮度判定の対象になる
    （attitude_fallback_used_for_target() 参照）。
    """
    with io_lock:
        if CAMERA_ORIENTATION_SOURCE == "motive":
            camera_received = motive_camera_received
            R_camera_to_ned = R_cam_to_world.copy()
            motive_attitude_received_local = motive_attitude_received
            roll = motive_roll_rad
            pitch = motive_pitch_rad
            yaw = _motive_yaw_south_positive(motive_yaw_rad)
        else:
            camera_received = False
            R_camera_to_ned = None
            motive_attitude_received_local = False
            roll = current_roll_rad
            pitch = current_pitch_rad
            # MAVLink ATTITUDE yaw is already NED heading (0 = North).
            yaw = current_yaw_rad

        if camera_received:
            return R_camera_to_ned
        if CAMERA_ORIENTATION_SOURCE == "motive" and not motive_attitude_received_local:
            roll = current_roll_rad
            pitch = current_pitch_rad
            yaw = current_yaw_rad

    return _camera_to_ned_rotation_from_euler(roll, pitch, yaw)


def _selected_camera_optical_offset():
    return CAMERA_OPTICAL_OFFSETS.get(
        CAMERA_ORIENTATION_SOURCE, CAMERA_OPTICAL_OFFSETS["motive"]
    )


def auto_target_blocked_by_stale_attitude(attitude_fallback_used, attitude_is_stale):
    """古い ATTITUDE で自動誘導目標を更新・送信してよいかのゲート。

    ``attitude_fallback_used`` が True のときだけ ATTITUDE が目標姿勢のソース
    なので、その経路で古い（``attitude_is_stale``）場合に目標更新と setpoint
    送信を止める。Motive 姿勢で直接変換できる場合は対象外（False）。
    """
    return bool(attitude_fallback_used) and bool(attitude_is_stale)


def _print_stale_attitude_warning(age_s):
    """ATTITUDE が古く目標更新を止めたことを警告する（呼び出し側でレート制限）。"""
    if math.isfinite(age_s):
        age_text = f"{age_s * 1000.0:.0f}ms"
    else:
        age_text = "未受信"
    print(
        "⚠ MAVLink ATTITUDE が古いため自動誘導目標の更新を停止し、前回目標を保持します "
        f"(age={age_text}, しきい値={ATTITUDE_STALE_TIMEOUT_S * 1000.0:.0f}ms, "
        f"source={CAMERA_ORIENTATION_SOURCE})"
    )


# ───── カメラ座標系から世界座標系（北・東・下）への座標変換 ─────
_debug_cargo_log_time = 0.0  # デバッグログ用タイムスタンプ

def camera_to_world_xyz_motive(tvec, debug=False, camera_pose=None):
    """
    【推奨】Motive で計測したカメラ位置・姿勢を用いて
    OpenCV カメラ座標系のベクトルを NED ワールド座標に変換する。

    R_cam_to_world と t_cam_world は motive_udp_listener() がリアルタイムに更新する。
    Motive カメラデータが未受信の場合は None を返す（フォールバック用）。

    Args:
        tvec : カメラ座標系での3Dベクトル (numpy配列 or リスト, shape=(3,))
        debug: True のとき中間値をコンソール出力（傾き補正の検証用）
    Returns:
        (north, east, down) in NED [m], または None（未受信時）

    【世界座標が変わる場合のチェック項目】
      Motiveから毎フレーム取得するカメラ姿勢データ（クォータニオン）から直接リアルタイム変換しています。
      カメラ傾き時に cargo_center_world が変化する場合は以下を確認してください:
      1. Motiveソフトウェア上でカメラリジッドボディの「Reset Orientation」を行った際のカメラの向き
      2. CAMERA_MOUNT_DIRECTION（'front' または 'down'）が実際のカメラ取り付けと一致しているか
    """
    global _debug_cargo_log_time
    if camera_pose is not None:
        R, t, _ = camera_pose[:3]
        received = True
    else:
        with io_lock:
            received = motive_camera_received
            R = R_cam_to_world.copy()
            t = t_cam_world.copy()

    if not received:
        return None  # データ未受信のためフォールバックへ

    tvec_arr = np.array(tvec, dtype=np.float32)
    R_rot = R.dot(tvec_arr)  # カメラ→ワールドの回転成分
    p_world = R_rot + t

    if debug:
        now = time.time()
        if now - _debug_cargo_log_time > 2.0:
            _debug_cargo_log_time = now
            print(f"[CamDebug] tvec_cam=[{tvec_arr[0]:.3f},{tvec_arr[1]:.3f},{tvec_arr[2]:.3f}] "
                  f"R_rot=[{R_rot[0]:.3f},{R_rot[1]:.3f},{R_rot[2]:.3f}] "
                  f"cam_pos_NED=[{t[0]:.3f},{t[1]:.3f},{t[2]:.3f}] "
                  f"p_world_NED=[{p_world[0]:.3f},{p_world[1]:.3f},{p_world[2]:.3f}]")

    return float(p_world[0]), float(p_world[1]), float(p_world[2])

def camera_to_world_xyz(tvec, roll_rad, pitch_rad, yaw_rad, gps_drone):
    """
    【前向きテスト用】
    前向きカメラ座標系の相対ベクトル [x_cam, y_cam, z_cam] を、
    機体姿勢（Roll, Pitch, Yaw）の3D回転行列を用いて世界座標系（North-East-Down）の目標値に変換します。
    """
    R_camera_to_ned = _camera_to_ned_rotation_from_euler(
        roll_rad, pitch_rad, yaw_rad
    )
    p_ned = R_camera_to_ned.dot(
        np.asarray(tvec, dtype=np.float32) + _selected_camera_optical_offset()
    )
    
    target_x = gps_drone['x'] + p_ned[0]
    target_y = gps_drone['y'] + p_ned[1]
    target_z = gps_drone['z'] + p_ned[2]
    
    return target_x, target_y, target_z
# ───── ポーズ推定関数 ─────
def aruco_create_detector_params(aruco_module=None):
    return _create_detector_params(aruco if aruco_module is None else aruco_module)


def build_aruco_detector(aruco_module=None):
    return _build_aruco_detector(aruco if aruco_module is None else aruco_module)


# ───── 状態監視スレッド ─────
# ATTITUDE を 40Hz 要求で受けるため、監視ループは 5ms 周期（200Hz）で回す。
# 5ms は 40Hz の 25ms 周期に対して十分細かく、姿勢の取り込み遅れを数msに抑える。
MAVLINK_POLL_INTERVAL_S = 0.005
# 受信キューを 1 パスで空にして種別ごとの最新値を残す処理（12794 の drain 受信）は、
# 19d3881 の通信部移行で MavlinkComm._rx_loop へ移設しました。ここでは
# comm.snapshot() が返す最新値キャッシュの seq 変化だけを見ます。

# ※ m の受信（recv_msg / wait_heartbeat）は通信部の受信スレッド 1 本だけが行います。
#    送信は通信部の _send_lock のみを取得し、受信側は _send_lock を取得しないため、
#    送信ロック内で受信待ちに入ることはありません。
def takeoff_is_stable(state, alt_rel):
    """新しい位置・姿勢で、水平保持中の静止条件を判定する。"""
    att, pos = state.attitude, state.position
    return (
        att is not None
        and 0 <= state.attitude_age_s <= ATTITUDE_STALE_TIMEOUT_S
        and 0 <= state.position_age_s <= TAKEOFF_POSITION_MAX_AGE_S
        and math.hypot(att.roll, att.pitch) <= TAKEOFF_STABLE_MAX_TILT_RAD
        and math.hypot(pos.vx, pos.vy, pos.vz) / 100 <= TAKEOFF_STABLE_MAX_SPEED_MPS
        and abs(alt_rel - TAKEOFF_ALT) <= TAKEOFF_STABLE_ALT_ERROR_M
    )


def monitor_vehicle(comm):
    """Pixhawk の状態監視（200Hz ポーリング）。受信そのものは MAVLink 通信部の 1 スレッドが行い、
    ここでは最新値キャッシュ（comm.snapshot()）を読むだけです。

    シーケンス番号（heartbeat_seq / attitude_seq / position_seq）が変わったときだけ
    処理するため、同じメッセージを二重に処理しません（従来の recv_match 1 件ずつと等価）。
    """
    global running, gps_now, gps_origin, origin, initial_target_set, guided_mode_active, current_yaw_deg
    global current_roll_rad, current_pitch_rad, current_yaw_rad
    global pixhawk_attitude_time_s, pixhawk_attitude_received
    global vehicle_armed_confirmed, takeoff_hold_active, takeoff_hold_xy, last_gps_position_s
    guided, armed, takeoff_sent, takeoff_reached = False, False, False, False
    start_time = 0
    home_samples = deque()
    last_heartbeat_seq = -1
    last_attitude_seq = -1
    last_position_seq = -1
    stable_since_s = None
    print("ℹ 離陸待機: 地上でGPS 3D Fixと高度・鉛直速度の安定を確認します")
    while running:
        state = comm.snapshot()
        if state.link_lost:
            print("❌ MAVLinkリンク切断を検出 → プログラムを終了します")
            auto_start_abort("リンク切断")
            running = False
            break
        update_landing_status(state)
        gps_fix_valid = (
            state.gps_fix_type >= 3
            and state.gps_fix_age_s <= TAKEOFF_POSITION_MAX_AGE_S
        )
        if not gps_fix_valid:
            with io_lock:
                if not (takeoff_hold_active or takeoff_sent or space_takeoff_sent):
                    home_samples.clear()
                    gps_origin['z'] = float('nan')
        if state.heartbeat_seq != last_heartbeat_seq:
            last_heartbeat_seq = state.heartbeat_seq
            hb = state.heartbeat
            if hb:
                # state.guided / state.armed は通信部が確定した値（既定 2 連続フレーム）。
                # 単発の破損フレーム（偽 armed）では立ち上がらない。生値は
                # state.armed_raw / state.guided_raw で参照できる。
                # 離陸カウントの開始もこの確定値だけで行う。
                is_guided = state.guided
                new_armed = state.armed
                guided_mode_active = is_guided  # ← 状態を記録用に更新
                # スペース離陸の前提条件に使う「確定 armed」（通信部の 2 連続確定値）
                vehicle_armed_confirmed = new_armed
                if is_guided and new_armed and not guided:
                    print("✓ Guidedモード検出 → 離陸準備")
                    start_time, guided = time.time(), True
                    print(
                        f"✓ 目標Yawを {TARGET_YAW_SEND_DEG:.1f}° に固定"
                        f"（設定ソース: {TARGET_YAW_SOURCE}）"
                    )
                    # 自動移動が有効なときだけ IDLE/ABORTED/TRACK → TAKEOFF_WAIT。
                    auto_start_on_guided_armed()
                    if not AUTO_TAKEOFF_ENABLED:
                        # 既定（無効）は自動離陸を送らない。オペレータのスペースキーで離陸する。
                        print(
                            "ℹ 自動離陸は無効です"
                            f"（{AUTO_TAKEOFF_ENV_VAR}={AUTO_TAKEOFF_SOURCE}）。"
                            "スペースキーで離陸してください"
                            f"（目標 {TAKEOFF_ALT:.1f}m）"
                        )
                # 従来動作（GUIDED+armed の 3 秒後に自動離陸）。
                # 既定は無効で、AR_HOOK_AUTO_TAKEOFF=1 を指定したときだけ送ります。
                if (AUTO_TAKEOFF_ENABLED and guided and not takeoff_sent
                        and not space_takeoff_sent
                        and landing_requested_at_s is None and not landing_confirmed
                        and time.time() - start_time > 3
                        and start_takeoff_hold(comm)):
                    print(f"✓ 離陸指令（{TAKEOFF_ALT:.1f}m）")
                    takeoff_sent = True
                if not is_guided:
                    # 移動中なら即中断（現在の目標を保持）。安全動作を優先する。
                    auto_start_on_guided_lost()
                    guided, takeoff_sent, takeoff_reached = False, False, False
                    with io_lock:
                        initial_target_set = takeoff_hold_active = False
                        takeoff_hold_xy = None
                    stable_since_s = None
                if armed and not new_armed:  # アームされていた状態からディスアームされた場合のみ終了
                    print("\n✓ ディスアーム検出")
                    auto_start_abort("disarm")
                    running = False  # プログラム停止（記録は最後に保存）
                armed = new_armed  # アーム状態を更新
        # 実時間の機体姿勢(ロール、ピッチ、ヨー角)情報の取得
        # ATTITUDE は通信部が 40Hz で受信（drain）し、ここは seq の変化だけを見る。
        # ATTITUDE を受信した時刻を monotonic で記録し、鮮度判定に使う（要件2）。
        if state.attitude_seq != last_attitude_seq:
            last_attitude_seq = state.attitude_seq
            att = state.attitude
            if att:
                with io_lock:
                    current_roll_rad = att.roll
                    current_pitch_rad = att.pitch
                    current_yaw_rad = att.yaw
                    current_yaw_deg = (math.degrees(att.yaw) + 360) % 360
                    pixhawk_attitude_time_s = time.time()
                    pixhawk_attitude_received = True
                # seq が進んだ直後を「ATTITUDE を受信した時刻」として鮮度判定に使う
                _attitude_freshness.mark_received()
        if state.position_seq != last_position_seq:
            last_position_seq = state.position_seq
            pos = state.position
            if pos:
                lat, lon = pos.lat / 1e7, pos.lon / 1e7
                # ✅ 高度は REF_ALT と同じスケール（AMSL）で扱います。
                #    relative_alt（EKF home 相対）をそのまま Down にすると、起動が
                #    離陸後だと z 基準がずれるため、REF基準の Down は alt(AMSL) から求めます。
                alt_amsl = pos.alt / 1000
                alt_rel = pos.relative_alt / 1000
                if origin is None:
                    # ✅ origin は起動時の GPS メッセージを残すだけのログ用変数です。
                    #    ローカル座標の原点は local_frame.REF_* 固定（ここでは作りません）。
                    origin = pos
                    print(f"✓ 起動時のGPS位置（ログ用）: lat={lat:.7f}, lon={lon:.7f}")
                # ✅ 起動時原点による正規化は廃止しました（原点は local_frame.REF_* 固定）。
                #    旧実装は初回位置を gps_origin として減算していたため、離陸地点と REF の
                #    差が追従目標に一定バイアスとして乗っていました。
                north, east, down = gps_to_local_xyz(lat, lon, alt_amsl)
                origin_log = None
                takeoff_log = None
                now_s = time.monotonic()
                with io_lock:
                    # ✅ 原点関連（gps_origin / gps_now / target）の読み書きは必ずこのロック内
                    if not (takeoff_hold_active or takeoff_sent or space_takeoff_sent):
                        if (not gps_fix_valid or (pos.lat == 0 and pos.lon == 0)
                                or not math.isfinite(alt_amsl)
                                or not abs(alt_rel) <= HOME_MAX_REL_ALT_M
                                or not abs(getattr(pos, 'vz', math.inf) / 100) <= TAKEOFF_STABLE_MAX_SPEED_MPS
                                or not state.position_age_s <= TAKEOFF_POSITION_MAX_AGE_S):
                            home_samples.clear()
                            gps_origin['z'] = float('nan')
                        else:
                            if (home_samples and now_s - home_samples[-1][0]
                                    > TAKEOFF_POSITION_MAX_AGE_S):
                                home_samples.clear()
                                gps_origin['z'] = float('nan')
                            home_down = home_down_from_position(alt_amsl, alt_rel)
                            if (math.isfinite(gps_origin['z'])
                                    and abs(home_down - gps_origin['z']) > HOME_MAX_ALT_SPAN_M):
                                home_samples.clear()
                                gps_origin['z'] = float('nan')
                            home_samples.append((now_s, alt_amsl, alt_rel, home_down))
                            while (len(home_samples) > 1
                                   and now_s - home_samples[1][0] >= HOME_STABLE_DURATION_S):
                                home_samples.popleft()
                            if any(max(values) - min(values) > HOME_MAX_ALT_SPAN_M
                                   for values in list(zip(*home_samples))[1:]):
                                gps_origin['z'] = float('nan')
                            elif now_s - home_samples[0][0] >= HOME_STABLE_DURATION_S:
                                if not math.isfinite(gps_origin['z']):
                                    gps_origin.update(x=north, y=east, z=home_down)
                                    origin_log = (north, east, home_down)
                    gps_now.update({'x': north, 'y': east, 'z': down})
                    if (last_gps_position_s is None
                            or now_s - last_gps_position_s > TAKEOFF_POSITION_MAX_AGE_S):
                        stable_since_s = None
                    last_gps_position_s = now_s
                    if takeoff_hold_active and takeoff_hold_xy is None:
                        takeoff_hold_xy = north, east
                    # ✅ 離陸判定は home 相対高度（上正）で行います（高度基準の統一）
                    #    自動離陸（takeoff_sent）とスペースキー離陸（space_takeoff_sent）の
                    #    どちらでも、到達判定のしきい値は TAKEOFF_ALT × 0.9 です。
                    if (takeoff_sent or space_takeoff_sent) and guided and armed \
                            and takeoff_hold_active and not takeoff_reached \
                            and alt_rel >= TAKEOFF_ALT * 0.9:
                        takeoff_reached = True
                        # ✅ TAKEOFF_ALT は「離陸地点からの高さ」なので Down へ変換して設定
                        #    離陸直後の初期高度は追従開始前の基準値なので、
                        #    クランプ・レート制限の対象外（追従は commit_target_command 経由）
                        target['x'], target['y'] = takeoff_hold_xy
                        target['z'] = alt_above_home_to_local_down(
                            TAKEOFF_ALT, gps_origin['z']
                        )
                        initial_target_set = True
                        hold_target = (target['x'], target['y'], target['z'])
                        target_limit_log.update(
                            desired=hold_target, limited=hold_target,
                            rate_active=False, xy_clamp_active=False,
                            z_clamp_up_active=False, z_clamp_down_active=False,
                            invalid=False, hold_active=False, hold_elapsed_s=0.0,
                            decay_active=False, source="takeoff_hold",
                        )
                        takeoff_log = hold_target, gps_origin['z']
                if origin_log is not None:
                    print(
                        f"✓ 離陸地点のREF座標: X={origin_log[0]:.3f}, Y={origin_log[1]:.3f}, "
                        f"Down={origin_log[2]:.3f}"
                    )
                if takeoff_log is not None:
                    hold_target, home_down_m = takeoff_log
                    print(
                        f"✓ 離陸高度到達: home相対 {TAKEOFF_ALT:.2f}m "
                        f"→ 離陸地点を水平保持 (N={hold_target[0]:.2f}, E={hold_target[1]:.2f})"
                    )
                    send_local_target(comm, *hold_target, home_down_m)
                if (guided and armed and takeoff_reached and takeoff_hold_active
                        and landing_requested_at_s is None and not landing_confirmed
                        and takeoff_is_stable(state, alt_rel)):
                    if stable_since_s is None:
                        stable_since_s = now_s
                    elif now_s - stable_since_s >= TAKEOFF_STABLE_DURATION_S:
                        auto_start_on_takeoff_reached(now_s)
                        with io_lock:
                            takeoff_hold_active = False
                        print("✓ 水平保持が安定しました。移動できます")
                else:
                    stable_since_s = None
        if running and takeoff_hold_active and takeoff_reached:
            resend_target_if_due(comm)
        # 従来は 1/SEND_HZ = 100ms 周期だったが、ATTITUDE 40Hz 要求に合わせて
        # 5ms 周期に短縮する。GLOBAL_POSITION_INT は 5Hz のままなので、位置更新の
        # 実効レートは従来と同じ（受信したときだけ更新）である。
        time.sleep(MAVLINK_POLL_INTERVAL_S)
# ───── バックグラウンド・カメラ追跡スレッド ─────
def start_camera_stream_server(port=CAMERA_STREAM_PORT):
    def latest_frame():
        with _camera_stream_lock:
            return _camera_stream_jpeg

    return serve_camera_stream(port, lambda: running, latest_frame)


# ───── 目標更新のクランプ・レート制限（唯一の更新入口） ─────
def commit_target_command(
    desired_x,
    desired_y,
    desired_z,
    source="camera",
    apply_rate_limit=True,
    hold_active=False,
    hold_elapsed_s=0.0,
    decay_active=False,
    preserve_altitude=False,
    require_exact_altitude=False,
):
    """target を書き換える唯一の入口。

    ここにクランプとレート制限を集約する。呼び出し側は io_lock を取らずに
    呼び出し、戻り値の (x, y, z) を送信に使う。

    クランプの適用範囲:
        カメラ追従（source="camera"）とキーボード操作（source="keyboard"）の
        両方に偏差クランプを適用する。キーボードの STEP 操作（0.10 m/回）は
        偏差クランプの上限（TARGET_MAX_OFFSET_M など）に達するまでそのまま
        反映されるため、STEP の意図は阻害されない。オペレータが上限を超えて
        動かそうとした場合だけ、安全側で頭打ちになる。
        一方、レートリミッタはカメラ追従のみに適用する（apply_rate_limit）。
        キーボードの 1 回の STEP を 1 フレーム分の移動量（例: 0.0125 m）に
        分割すると「押した分だけ動かす」という操作意図を壊すため、
        キーボード経路ではレート制限を掛けない。

    Args:
        desired_x, desired_y, desired_z: 制限前の目標 [m]（NED）
        source: 更新元（CSVの Target_Update_Source に記録）
        apply_rate_limit: レートリミッタを適用するか
        hold_active: 検出ロストで目標を保持中か
        hold_elapsed_s: 検出ロストからの経過時間 [s]
        decay_active: 保持時間超過後の減衰復帰中か

    Returns:
        (x, y, z): 制限後の目標 [m]（NED）
    """
    global target, target_limit_log
    global _target_lost_started_s, _target_tracked_once
    with io_lock:
        previous_target = (target['x'], target['y'], target['z'])
        current_position = (gps_now['x'], gps_now['y'], gps_now['z'])

    limited, info = limit_target(
        previous_target,
        (desired_x, desired_y, desired_z),
        current_position,
        TARGET_MAX_STEP_M,
        TARGET_MAX_OFFSET_M,
        TARGET_MAX_ALT_UP_M,
        TARGET_MAX_ALT_DOWN_M,
        apply_rate_limit=apply_rate_limit,
    )

    with io_lock:
        if (preserve_altitude or require_exact_altitude) and (
                info["invalid"] or limited[2] != desired_z
                or (preserve_altitude and target['z'] != desired_z)
                or not gps_now['z'] - TARGET_MAX_ALT_UP_M <= desired_z
                <= gps_now['z'] + TARGET_MAX_ALT_DOWN_M):
            return None
        if takeoff_hold_active:
            return target['x'], target['y'], target['z']
        target['x'], target['y'], target['z'] = limited
        target_limit_log.update({
            'desired': (float(desired_x), float(desired_y), float(desired_z)),
            'limited': limited,
            'rate_active': info['rate_active'],
            'xy_clamp_active': info['xy_clamp_active'],
            'z_clamp_up_active': info['z_clamp_up_active'],
            'z_clamp_down_active': info['z_clamp_down_active'],
            'invalid': info['invalid'],
            'hold_active': hold_active,
            'hold_elapsed_s': hold_elapsed_s,
            'decay_active': decay_active,
            'source': source,
        })
        if source == "camera":
            # 正常に追従できたので、検出ロストの経過時間をリセットする
            _target_lost_started_s = None
            _target_tracked_once = True

    return limited


def update_target_on_detection_lost(comm):
    """検出ロスト時（cargo_detected が False）の目標更新。

    挙動は「保持 → 減衰復帰」の 2 段階とする。
    - ロストから TARGET_LOST_HOLD_S 秒までは直前の目標を保持する。
      短時間のマーカー欠落で指令を動かさないための猶予。
    - 保持時間を超えたら TARGET_LOST_DECAY_MPS で現在位置（水平）へ戻す。
      高度指令は保持する。検出が戻れば通常追従へ自動復帰する。

    保持・減衰中も、通常追従と同じ条件（Guided中かつ離陸後）で
    同じフレーム周期で setpoint を送る（送信周期・モード遷移は変えない）。

    一度もカメラ追従で目標を更新していない場合（離陸直後など）は、
    従来どおり target を変更しない（離陸後の目標を勝手に動かさない）。
    """
    global _target_lost_started_s
    if not _target_tracked_once:
        return
    now_s = time.monotonic()
    with io_lock:
        previous_target = (target['x'], target['y'], target['z'])
        current_position = (gps_now['x'], gps_now['y'], gps_now['z'])
        if _target_lost_started_s is None:
            _target_lost_started_s = now_s
        lost_elapsed_s = now_s - _target_lost_started_s

    decay_step_m = frame_step_limit(TARGET_LOST_DECAY_MPS, AR_MEASUREMENT_FPS)
    desired, hold_active, decay_active = lost_target_desired(
        previous_target,
        current_position,
        lost_elapsed_s,
        TARGET_LOST_HOLD_S,
        decay_step_m,
    )
    target_cmd = commit_target_command(
        desired[0],
        desired[1],
        desired[2],
        source="lost_hold" if hold_active else "lost_decay",
        apply_rate_limit=True,
        hold_active=hold_active,
        hold_elapsed_s=lost_elapsed_s,
        decay_active=decay_active,
    )

    # ✅ 送信可否は can_send_guided_setpoint() に集約（GUIDED 以外では送らない）。
    with io_lock:
        home_down_m = gps_origin['z']
    if can_send_guided_setpoint(guided_mode_active, initial_target_set, home_down_m):
        # ✅ クランプ後の目標（REF基準のNED Down）を、水平=REF基準 / 高度=home相対 に
        #    変換して送る（変換は send_local_target に集約。f6152 の高度基準を維持）。
        send_local_target(
            comm, target_cmd[0], target_cmd[1], target_cmd[2], home_down_m)


# ───── 離陸後の自動移動（開始位置へ整列） ─────
# 状態機械:
#   IDLE --GUIDED+armed--> TAKEOFF_WAIT --離陸後の水平保持が安定--> AUTO_TO_START
#   AUTO_TO_START --到着条件を N フレーム連続--> ARRIVED --次フレーム--> TRACK
#   AUTO_TO_START --タイムアウト--> TIMEOUT（現在目標を保持）
#   TAKEOFF_WAIT / AUTO_TO_START --GUIDED解除・disarm・リンク切断・終了--> ABORTED
# 無効時（AUTO_START_ENABLED=False）は "DISABLED" のままで target も送信も変更しません。
def auto_start_log_snapshot():
    """CSV 記録用に (phase, elapsed_s, dist_m) を io_lock 内でコピーする。"""
    with io_lock:
        return auto_start_phase, auto_start_elapsed_s, auto_start_dist_m


def auto_start_abort(reason):
    """自動移動を中断し、現在の目標を保持する（1 回だけ警告）。"""
    global auto_start_phase, auto_start_abort_logged
    if not AUTO_START_ENABLED:
        return False
    with io_lock:
        aborted = auto_start_phase in AUTO_START_ACTIVE_PHASES
        if aborted:
            auto_start_phase = AUTO_START_PHASE_ABORTED
        should_log = aborted and not auto_start_abort_logged
        if should_log:
            auto_start_abort_logged = True
    if not aborted:
        return False
    if should_log:
        print(
            f"⚠ 自動移動を中断しました（理由: {reason}）。"
            "現在の目標を保持し、既存の安全動作（送信停止／終了処理）を優先します"
        )
    return True


def auto_start_on_guided_armed(now_s=None):
    """GUIDED+armed を検出したとき（離陸準備のタイマー開始時）に呼ぶ。"""
    global auto_start_phase, auto_start_arrival_count
    global auto_start_arrived_logged, auto_start_timeout_warned
    global auto_start_abort_logged, auto_start_started_s, auto_start_elapsed_s
    global auto_start_dist_m
    if not AUTO_START_ENABLED:
        return
    with io_lock:
        if auto_start_phase == AUTO_START_PHASE_TAKEOFF_WAIT:
            return
        auto_start_phase = AUTO_START_PHASE_TAKEOFF_WAIT
        auto_start_started_s = None
        auto_start_elapsed_s = 0.0
        auto_start_dist_m = float('nan')
        auto_start_arrival_count = 0
        auto_start_arrived_logged = False
        auto_start_timeout_warned = False
        auto_start_abort_logged = False
    print("ℹ 自動移動フェーズ: TAKEOFF_WAIT（離陸後の水平保持が安定するまで待ちます）")


def auto_start_on_takeoff_reached(now_s=None):
    """離陸後の水平保持が安定した時点から開始位置への移動を始める。"""
    global auto_start_phase, auto_start_started_s, auto_start_elapsed_s
    global auto_start_dist_m, auto_start_arrival_count
    if not AUTO_START_ENABLED:
        return
    now = time.monotonic() if now_s is None else float(now_s)
    with io_lock:
        if auto_start_phase != AUTO_START_PHASE_TAKEOFF_WAIT:
            return
        auto_start_phase = AUTO_START_PHASE_AUTO_TO_START
        auto_start_started_s = now
        auto_start_elapsed_s = 0.0
        auto_start_dist_m = math.hypot(
            gps_now['x'] - EXPERIMENT_START_X_M,
            gps_now['y'] - EXPERIMENT_START_Y_M,
        )
        auto_start_arrival_count = 0
        current_dist = auto_start_dist_m
    print(
        "✓ 自動移動を開始します: "
        f"開始位置 N={EXPERIMENT_START_X_M:.2f} E={EXPERIMENT_START_Y_M:.2f} "
        f"高さ={EXPERIMENT_START_HEIGHT_ABOVE_TAKEOFF:.2f}m"
        f"（現在の水平距離 {current_dist:.2f}m、"
        f"移動上限 {TARGET_MAX_SPEED_MPS:.2f}m/s で接近）"
    )


def auto_start_on_guided_lost(reason="GUIDED 解除"):
    """GUIDED から外れたときに、移動中なら中断する。"""
    return auto_start_abort(reason)


def auto_start_update(comm, now_s=None):
    """自動移動の 1 フレーム分を進める。

    Returns:
        True: このフレームはカメラ追従による target の書き換えを抑止する。
        False: カメラ追従を通常どおり実行してよい（無効時・TRACK 時）。
    """
    global auto_start_phase, auto_start_elapsed_s, auto_start_dist_m
    global auto_start_arrival_count, auto_start_arrived_logged
    global auto_start_timeout_warned
    if takeoff_hold_active or landing_requested_at_s is not None or landing_confirmed:
        return True
    if not AUTO_START_ENABLED:
        return False
    now = time.monotonic() if now_s is None else float(now_s)
    with io_lock:
        phase = auto_start_phase
        home_down_m = gps_origin['z']
        pos_x, pos_y, pos_z = gps_now['x'], gps_now['y'], gps_now['z']
        current_target = (target['x'], target['y'], target['z'])
        started_s = auto_start_started_s
    if phase in (AUTO_START_PHASE_DISABLED, AUTO_START_PHASE_TRACK):
        return False
    if phase == AUTO_START_PHASE_IDLE:
        return True
    if phase == AUTO_START_PHASE_ARRIVED:
        with io_lock:
            auto_start_phase = AUTO_START_PHASE_TRACK
        print("✓ 自動移動フェーズ: TRACK（カメラ追従を再開します）")
        return False
    if phase == AUTO_START_PHASE_TAKEOFF_WAIT:
        if not running:
            auto_start_abort("終了要求 (running=False)")
        elif not guided_mode_active:
            auto_start_abort("GUIDED 解除")
        return True
    if phase == AUTO_START_PHASE_ABORTED:
        return True
    if phase == AUTO_START_PHASE_TIMEOUT:
        # 移動は中止済み。現在の目標をそのまま再送して保持する
        # （GUIDED の目標タイムアウトで機体が別の動きをしないようにする）。
        if can_send_guided_setpoint(
            guided_mode_active, initial_target_set, home_down_m
        ):
            send_local_target(
                comm,
                current_target[0], current_target[1], current_target[2],
                home_down_m,
            )
        return True

    # ───── AUTO_TO_START ─────
    if not running:
        auto_start_abort("終了要求 (running=False)")
        return True
    if not guided_mode_active:
        auto_start_abort("GUIDED 解除")
        return True
    if not (home_down_m is not None and math.isfinite(home_down_m)):
        # 離陸地点の Down が未確定。送信できないので待つ（移動もしない）。
        return True

    desired_z = alt_above_home_to_local_down(
        EXPERIMENT_START_HEIGHT_ABOVE_TAKEOFF, home_down_m
    )
    elapsed = max(0.0, now - started_s) if started_s is not None else 0.0
    dx = pos_x - EXPERIMENT_START_X_M
    dy = pos_y - EXPERIMENT_START_Y_M
    horizontal_ok = math.isfinite(dx) and math.isfinite(dy)
    dist_m = math.hypot(dx, dy) if horizontal_ok else float('nan')
    z_ok = math.isfinite(pos_z) and math.isfinite(desired_z)
    dz_m = abs(pos_z - desired_z) if z_ok else float('nan')
    condition_met = bool(
        horizontal_ok
        and z_ok
        and dist_m <= AUTO_START_ARRIVE_XY_M
        and dz_m <= AUTO_START_ARRIVE_Z_M
    )
    with io_lock:
        if condition_met:
            auto_start_arrival_count += 1
        else:
            auto_start_arrival_count = 0
        arrival_count = auto_start_arrival_count
        auto_start_elapsed_s = elapsed
        auto_start_dist_m = dist_m
    arrived = arrival_count >= AUTO_START_ARRIVE_FRAMES

    if arrived:
        # 最終目標も commit_target_command() 経由で確定させる（クランプ・レート制限）。
        target_cmd = commit_target_command(
            EXPERIMENT_START_X_M,
            EXPERIMENT_START_Y_M,
            desired_z,
            source="auto_start",
            apply_rate_limit=True,
        )
        with io_lock:
            auto_start_phase = AUTO_START_PHASE_ARRIVED
        if not auto_start_arrived_logged:
            print(
                "✓ 自動移動 到着: "
                f"水平距離 {dist_m:.3f}m（しきい値 {AUTO_START_ARRIVE_XY_M:.2f}m）、"
                f"高さ差 {dz_m:.3f}m（しきい値 {AUTO_START_ARRIVE_Z_M:.2f}m）、"
                f"経過 {elapsed:.2f}s（{arrival_count} フレーム連続）"
                " → カメラ追従を開始します"
            )
            auto_start_arrived_logged = True
        if can_send_guided_setpoint(
            guided_mode_active, initial_target_set, home_down_m
        ):
            send_local_target(
                comm, target_cmd[0], target_cmd[1], target_cmd[2], home_down_m)
        return True

    if elapsed >= AUTO_START_TIMEOUT_S:
        with io_lock:
            auto_start_phase = AUTO_START_PHASE_TIMEOUT
        if not auto_start_timeout_warned:
            print(
                f"⚠ 自動移動がタイムアウト（{AUTO_START_TIMEOUT_S:.1f}秒）しました。"
                "移動を中止し、現在の目標を保持します"
                f"（残り水平距離 {dist_m:.2f}m / 高さ差 {dz_m:.2f}m）。"
                "降下・着陸は行いません"
            )
            auto_start_timeout_warned = True
        if can_send_guided_setpoint(
            guided_mode_active, initial_target_set, home_down_m
        ):
            send_local_target(
                comm,
                current_target[0], current_target[1], current_target[2],
                home_down_m,
            )
        return True

    # 通常の移動フレーム: クランプ・レート制限を必ず通してから送る。
    target_cmd = commit_target_command(
        EXPERIMENT_START_X_M,
        EXPERIMENT_START_Y_M,
        desired_z,
        source="auto_start",
        apply_rate_limit=True,
    )
    if can_send_guided_setpoint(
        guided_mode_active, initial_target_set, home_down_m
    ):
        send_local_target(
            comm, target_cmd[0], target_cmd[1], target_cmd[2], home_down_m)
    return True


def _run_no_camera_wait_loop(comm=None):
    """カメラ無し検証モード（--no-camera / AR_HOOK_NO_CAMERA=1）の待機ループ。

    camera_tracker_loop の代わりにメインスレッドで running=False を待ち、
    monitor_vehicle / control_loop / GPS_INPUT / record_data を継続させる。
    """
    while running:
        if comm is not None and AUTO_START_ENABLED:
            auto_start_update(comm)
            time.sleep(1.0 / AR_MEASUREMENT_FPS)
        else:
            time.sleep(0.1)


def match_camera_pose(detected_ids, frame_timestamp_s, last_camera_pose_match_warning):
    """検出フレームに対応するカメラの NED 姿勢を求める。"""
    needs_world_pose = any(
        marker_id in HOOK_MARKER_IDS or marker_id in CARGO_MARKER_IDS
        for marker_id in detected_ids
    )
    frame_camera_pose = None
    if needs_world_pose:
        with io_lock:
            clock_offset_s = motive_clock_offset_s
        motive_frame_timestamp_s = (
            frame_timestamp_s - clock_offset_s
            if math.isfinite(clock_offset_s)
            else frame_timestamp_s
        )
        if CAMERA_ORIENTATION_SOURCE == "motive":
            match_deadline = time.monotonic() + MOTIVE_POSE_MATCH_WAIT_S
            while True:
                frame_camera_pose = _camera_pose_at_frame_time(
                    motive_frame_timestamp_s
                )
                if (
                    frame_camera_pose is not None
                    or time.monotonic() >= match_deadline
                ):
                    break
                time.sleep(0.002)
        else:
            R_imu_camera_to_ned = _active_camera_to_ned_rotation()
            with io_lock:
                vehicle_position_ned = np.array(
                    [gps_now['x'], gps_now['y'], gps_now['z']],
                    dtype=np.float32,
                )
            camera_position_ned = (
                vehicle_position_ned
                + R_imu_camera_to_ned @ _selected_camera_optical_offset()
            )
            frame_camera_pose = (
                R_imu_camera_to_ned,
                camera_position_ned,
                motive_frame_timestamp_s,
                vehicle_position_ned,
            )

        if (
            frame_camera_pose is None
            and time.monotonic() - last_camera_pose_match_warning >= 5.0
        ):
            with io_lock:
                camera_history = list(
                    motive_rigid_body_pose_history[
                        CAMERA_RIGID_BODY_ID
                    ]
                )
            oldest_camera_timestamp = (
                camera_history[0][0]
                if camera_history
                else float("nan")
            )
            latest_camera_timestamp = (
                camera_history[-1][0]
                if camera_history
                else float("nan")
            )
            print(
                "⚠ 撮影時刻に対応するMotive RB3姿勢を補間できません。"
                f"frame={frame_timestamp_s:.6f}s, "
                f"RB3履歴=[{oldest_camera_timestamp:.6f}, "
                f"{latest_camera_timestamp:.6f}]s, "
                f"待機={MOTIVE_POSE_MATCH_WAIT_S * 1000:.0f}ms, "
                f"許容サンプル間隔="
                f"{MOTIVE_POSE_INTERPOLATION_MAX_GAP_S:.3f}s。"
                "このフレームのAR NED姿勢はCSVに記録されません。"
                "時計同期とMotiveカメラ剛体の受信を確認してください。"
            )
            last_camera_pose_match_warning = time.monotonic()
    return frame_camera_pose, last_camera_pose_match_warning


def estimate_marker_board_pose(detections, marker_ids, marker_size, pitch,
                               camera_matrix, distortion_coeff):
    """Estimate the board-center pose from all its visible marker corners."""
    half_size = marker_size / 2
    half_pitch = pitch / 2
    marker_corners = np.array([
        [-half_size, half_size, 0.0],
        [half_size, half_size, 0.0],
        [half_size, -half_size, 0.0],
        [-half_size, -half_size, 0.0],
    ], dtype=np.float32)
    centers = (
        (half_pitch, half_pitch, 0.0),
        (-half_pitch, half_pitch, 0.0),
        (-half_pitch, -half_pitch, 0.0),
        (half_pitch, -half_pitch, 0.0),
    )
    obj_points = []
    img_points = []
    for marker_id, center in zip(marker_ids, centers):
        if marker_id in detections:
            obj_points.append(marker_corners + np.asarray(center, dtype=np.float32))
            img_points.append(detections[marker_id].reshape(4, 2))
    if not obj_points:
        return None
    success, rvec, tvec = cv2.solvePnP(
        np.vstack(obj_points), np.vstack(img_points),
        camera_matrix, distortion_coeff, flags=cv2.SOLVEPNP_ITERATIVE,
    )
    if not success or not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
        return None
    return tvec.reshape(3), rvec.reshape(3)


def estimate_detected_marker_poses(corners, detected_ids, camera_matrix, distortion_coeff):
    detections = dict(zip(detected_ids, corners))
    hook_pose = estimate_marker_board_pose(
        detections, HOOK_MARKER_IDS, HOOK_MARKER_SIZE, HOOK_MARKER_PITCH,
        camera_matrix, distortion_coeff,
    )
    cargo_pose = estimate_marker_board_pose(
        detections, CARGO_MARKER_IDS, CARGO_MARKER_SIZE, CARGO_MARKER_PITCH,
        camera_matrix, distortion_coeff,
    )
    hook_center, hook_rvec = hook_pose if hook_pose is not None else (None, None)
    has_cargo_markers = any(marker_id in detections for marker_id in CARGO_MARKER_IDS)
    return hook_center, hook_rvec, cargo_pose, has_cargo_markers


class CargoTracking:
    """荷物上方への水平誘導と、到達後の降下・保持・復帰を管理する。"""

    def __init__(self):
        self.request = None
        self.candidate = None
        self.candidate_since = None
        self.last_sample_at = None
        self.last_valid_at = None
        self.last_detection_at = None
        self.holding = False
        self.last_goal = None
        self.last_sent_at = None
        self.arrival_since = None
        self.cycle = None
        self.cycle_started_at = None
        self.dwell_since = None
        self.returning = False

    def update(self, comm, cargo_ned, suppressed=False, hook_goal=None):
        with ar_tracking_lock:
            if self.request is not ar_tracking_request:
                self.__init__()
                self.request = ar_tracking_request
            if self.request is None:
                return
            now = time.monotonic()
            with io_lock:
                home_down = gps_origin['z']
                current = gps_now['x'], gps_now['y'], gps_now['z']
                position_fresh = (
                    last_gps_position_s is not None
                    and now - last_gps_position_s <= TAKEOFF_POSITION_MAX_AGE_S
                )
                ready = initial_target_set and not takeoff_hold_active
            if (suppressed or not vehicle_armed_confirmed
                    or not can_send_guided_setpoint(guided_mode_active, ready, home_down)
                    or not position_fresh or not all(map(math.isfinite, current))):
                self.stop("飛行状態または位置データが追従条件を満たしていません")
                return
            follow_hook = self.request[-1] == "hook"
            detection_name = "荷物とフックの両方" if follow_hook else "荷物"
            if follow_hook:
                cargo_ned = hook_goal
            detected = cargo_ned is not None and all(map(math.isfinite, cargo_ned))
            if self.last_detection_at is None:
                self.last_detection_at = now
            if self.cycle is not None:
                if detected:
                    self.last_detection_at = now
                self.update_vertical_cycle(comm, current, cargo_ned if detected else None,
                                           home_down, now)
                return

            down = self.request[0]
            if not current[2] - TARGET_MAX_ALT_UP_M <= down <= current[2] + TARGET_MAX_ALT_DOWN_M:
                self.stop("保持高度を維持できる範囲を外れました")
                return
            if now - self.last_detection_at >= AR_CARGO_LOSS_TIMEOUT_S:
                self.stop(f"{detection_name}を10秒間連続で検出できませんでした")
                return

            if detected:
                self.last_detection_at = now

            # 機体の静止確認は位置・速度で継続し、カメラの一時欠測でリセットしない。
            if self.last_goal is not None and self.position_is_stable(
                    comm, current, (*self.last_goal, down)):
                if self.arrival_since is None:
                    self.arrival_since = now
            else:
                self.arrival_since = None

            if (not self.holding and self.last_valid_at is not None
                    and now - self.last_valid_at >= TARGET_LOST_HOLD_S):
                self.candidate = None
                if self.send_goal(comm, current[:2], home_down, "camera_hold") is not None:
                    self.holding = True
                    print(f"ℹ {detection_name}の検出が途切れたため水平位置を保持します（再検出待ち）")
                return

            if not detected:
                self.candidate = None
                return
            xy = cargo_ned[:2]
            if (self.candidate is None
                    or now - self.last_sample_at > AR_CARGO_MAX_SAMPLE_GAP_S
                    or math.dist(cargo_ned, self.candidate) > AR_CARGO_STABLE_RADIUS_M):
                self.candidate, self.candidate_since = cargo_ned, now
            self.last_sample_at = now
            if now - self.candidate_since < AR_CARGO_STABLE_S:
                return

            self.last_valid_at = now
            if not follow_hook and self.check_horizontal_arrival(
                    comm, cargo_ned, current, home_down, now):
                return
            limited, _ = clamp_target_deviation(
                (*xy, down), current, TARGET_MAX_OFFSET_M,
                TARGET_MAX_ALT_UP_M, TARGET_MAX_ALT_DOWN_M,
            )
            if not self.holding and self.last_goal is not None and (
                    math.dist(limited[:2], self.last_goal) < AR_CARGO_MIN_TARGET_CHANGE_M
                    or now - self.last_sent_at < AR_CARGO_MIN_SEND_INTERVAL_S):
                return
            goal = self.send_goal(comm, xy, home_down, "camera")
            if goal is not None:
                if (self.last_goal is None
                        or math.dist(goal[:2], self.last_goal) >= AR_CARGO_MIN_TARGET_CHANGE_M):
                    self.arrival_since = None
                self.last_goal, self.last_sent_at = goal[:2], now
                if self.holding:
                    self.holding = False
                    print(f"✓ {detection_name}の再検出が安定したため、AR追従を再開しました")

    @staticmethod
    def position_is_stable(comm, current, goal):
        if (math.dist(current[:2], goal[:2]) > AR_CARGO_ARRIVAL_RADIUS_M
                or abs(current[2] - goal[2]) > AR_CARGO_VERTICAL_TOLERANCE_M):
            return False
        state = comm.snapshot()
        pos = state.position
        return (pos is not None
                and state.position_age_s <= TAKEOFF_POSITION_MAX_AGE_S
                and math.hypot(pos.vx, pos.vy, pos.vz) / 100 <= TAKEOFF_STABLE_MAX_SPEED_MPS)

    def check_horizontal_arrival(self, comm, cargo_ned, current, home_down, now):
        if (self.arrival_since is None
                or now - self.arrival_since < AR_CARGO_ARRIVAL_STABLE_S
                or math.dist(current[:2], cargo_ned[:2]) > AR_CARGO_ARRIVAL_RADIUS_M):
            return False

        low_down = cargo_ned[2] - AR_CARGO_CLEARANCE_M
        if home_down - low_down < AR_CARGO_MIN_HOME_HEIGHT_M:
            self.stop("荷物上方の目標が離陸地点からの最低高度を下回ります")
            return True
        if low_down <= self.request[0] + AR_CARGO_VERTICAL_TOLERANCE_M:
            self.stop("荷物の50 cm上が現在の保持高度と同等か、より高い位置です")
            return True
        self.cycle = cargo_ned
        self.cycle_started_at = now
        print("✓ 荷物の水平位置に到達しました。荷物の50 cm上へ降下します")
        self.update_vertical_cycle(comm, current, cargo_ned, home_down, now)
        return True

    def update_vertical_cycle(self, comm, current, cargo_ned, home_down, now):
        xy = self.cycle[:2]
        low_down = self.cycle[2] - AR_CARGO_CLEARANCE_M
        if not self.returning and (
                now - self.last_detection_at >= TARGET_LOST_HOLD_S
                or now - self.cycle_started_at >= AR_CARGO_DESCENT_TIMEOUT_S
                or (cargo_ned is not None
                    and math.dist(cargo_ned, self.cycle) > AR_CARGO_ARRIVAL_RADIUS_M)):
            self.returning = True
            print("⚠ 降下・保持を中断し、追従開始時の高度に戻ります")

        if not self.returning and (
                cargo_ned is None
                or math.dist(current[:2], xy) > AR_CARGO_ARRIVAL_RADIUS_M):
            self.dwell_since = None
            return

        destination_down = self.request[0] if self.returning else low_down
        destination = (*xy, destination_down)
        with io_lock:
            previous_down = target['z']
        if (abs(previous_down - destination_down) < 1e-6
                and self.position_is_stable(comm, current, destination)):
            if self.returning:
                self.stop("追従開始時の高度まで復帰しました")
                return
            if self.dwell_since is None:
                self.dwell_since = now
                print("✓ 荷物の50 cm上で安定しました。10秒間保持します")
            if now - self.dwell_since < AR_CARGO_DWELL_S:
                return
            self.returning = True
            destination_down = self.request[0]
            print("✓ 10秒間の保持が完了しました。追従開始時の高度に戻ります")
        else:
            self.dwell_since = None

        if now - self.last_sent_at < AR_CARGO_MIN_SEND_INTERVAL_S:
            return
        if abs(current[2] - previous_down) > AR_CARGO_VERTICAL_TOLERANCE_M:
            return
        delta = max(-AR_CARGO_VERTICAL_STEP_M,
                    min(AR_CARGO_VERTICAL_STEP_M, destination_down - previous_down))
        if abs(delta) < 1e-6:
            return
        source = "camera_return" if self.returning else "camera_descend"
        goal = commit_target_command(
            *xy, previous_down + delta, source=source, apply_rate_limit=False,
            require_exact_altitude=True,
        )
        if goal is not None and send_local_target(comm, *goal, home_down) is not None:
            self.last_sent_at = now

    def send_goal(self, comm, xy, home_down, source):
        goal = commit_target_command(
            *xy, self.request[0], source=source, apply_rate_limit=False,
            preserve_altitude=True,
        )
        if goal is None:
            self.stop("保持高度を維持できる範囲を外れました")
            return None
        if send_local_target(comm, *goal, home_down) is not None:
            return goal
        return None

    def stop(self, reason):
        global ar_tracking_request
        ar_tracking_request = None
        self.__init__()
        print(f"⚠ AR追従を停止: {reason}（再開は Enter）")


def camera_tracker_loop(comm, show_window=False, stream_enabled=False, record_enabled=False):
    global running, target, gps_now, current_yaw_deg, initial_target_set, guided_mode_active
    global last_center_cam, last_rvec_cargo
    global cargo_center_world, cargo_detected, id1_detected
    global dist_id1_to_cargo_x, dist_id1_to_cargo_y, dist_id1_to_cargo_z
    global cargo_center_cam_x, cargo_center_cam_y
    global cargo_cam_raw, hand_cam_raw, motive_cargo_cam, motive_hand_cam
    global ar_hand_attitude_cam, ar_hand_attitude_world
    global _coord_source_log
    global _camera_stream_jpeg

    if cv2 is None:
        print(
            "❌ OpenCV (cv2) が見つからないため、カメラ追従を開始できません。"
            "requirements.txt をインストールしてください。"
            "SITL の接続・送信だけを確認する場合は tests/verify_sitl.py を使用します。"
        )
        return

    cameras = open_camera(
        cv2, Picamera2 if HAS_PICAMERA2 else None,
        CAMERA_WIDTH, CAMERA_HEIGHT, AR_MEASUREMENT_FPS, AR_FRAME_DURATION_US,
    )
    if cameras is None:
        return
    picam2, cap = cameras
    video_writer = None
    window_opened = False
    record_video = show_window or record_enabled
    camera_matrix, distortion_coeff = load_camera_calibration(
        Path(__file__).resolve().parent / "camera_params.npz", CAMERA_WIDTH, CAMERA_HEIGHT,
    )
    # ArUcoディテクタの設定
    # ✅ OpenCV 4.6（Debian 12 の python3-opencv）と 4.7+ / 5.x の API 差は
    #    build_aruco_detector() が吸収します（理由は同関数の直前のコメント）。
    #    4.7+ は ArucoDetector、4.6 は detectMarkers を使い、戻り値は常に
    #    (corners, ids, rejected) です。
    try:
        detect_markers, _aruco_params, _aruco_dictionary, aruco_api_label = (
            build_aruco_detector()
        )
    except (AttributeError, RuntimeError) as exc:
        cv2_version = getattr(cv2, "__version__", "unknown")
        print(f"❌ ArUco ディテクタを初期化できません: {exc}")
        print(
            f"   OpenCV {cv2_version} の ArUco API を確認してください"
            "（対応: 4.6〜5.x）。マーカー追跡ループを開始しません。"
        )
        if cap is not None:
            cap.release()
        if picam2 is not None:
            try:
                picam2.stop()
            except Exception:
                pass
        return
    # 起動時にどちらの API を使っているかを 1 行だけ記録する（実機の版確認用）。
    print(f"ArUco: {aruco_api_label}")
    print(f"✓ マーカー追跡開始。荷物ID {CARGO_MARKER_IDS} / フックID {HOOK_MARKER_IDS}")
    print(f"  フックプレート中心→先端オフセット [m]: {HOOK_TIP_OFFSET_M}")
    last_print_time = time.monotonic()
    fps_window_started = last_print_time
    fps_frame_count = 0
    # Euler angles are maintained as a continuous display/log representation.
    # Pose transforms continue to use rotation matrices/quaternions directly.
    previous_ar_attitude_cam = None
    previous_ar_attitude_world = None
    warned_missing_sensor_timestamp = False
    last_camera_pose_match_warning = 0.0
    last_stream_frame_time = 0.0
    cargo_tracking = CargoTracking()
    try:
        while running:
            # ✅ 自動移動（AR_HOOK_AUTO_START=1）の 1 フレーム分を進める。
            #    True の間は TRACK に入るまでカメラ追従による target の書き換えを
            #    抑止する（理由は CSV の Auto_Start_Phase で分かる）。
            #    無効時は常に False を返すだけで、従来の経路は 1 ビットも変わらない。
            auto_start_suppress = auto_start_update(comm)
            ar_cargo_ned = None
            ar_target_ned = None
            tracking_cargo_ned = None
            tracking_hook_goal = None
            ar_hand_camera = None
            ret, img, frame_timestamp_s, warned_missing_sensor_timestamp = read_camera_frame(
                picam2, cap, warned_missing_sensor_timestamp,
            )
            if not ret or img is None:
                cargo_tracking.update(comm, None, auto_start_suppress)
                time.sleep(0.01)
                continue
            fps_frame_count += 1
            # マーカー検出（OpenCV 4.6 の detectMarkers / 4.7+ の ArucoDetector を
            # build_aruco_detector() が吸収済み。戻り値は常に 3 要素）
            corners, ids, rejected = detect_markers(img)
            # ids の形状は OpenCV 4.x の (N,1) と 5.x の (N,) で異なるため、
            # 形状非依存ヘルパに集約する（None / 0 件検出は []）。
            detected_ids = aruco_ids_to_list(ids)
            frame_camera_pose, last_camera_pose_match_warning = match_camera_pose(
                detected_ids, frame_timestamp_s, last_camera_pose_match_warning,
            )
            has_cargo = False
            has_id1 = False
            used_last_center = False
            dist_x, dist_y, dist_z = float('nan'), float('nan'), float('nan')
            center_cam = None
            rvec_cargo = None
            raw_rvec_cargo = None
            id1_cam = None
            id1_rvec_cam = None
            raw_id1_cam = None
            R_cam_marker = None
            R_cam_cargo = None
            
            if ids is not None:
                id1_cam, id1_rvec_cam, cargo_pose, has_cargo_markers = estimate_detected_marker_poses(
                    corners, detected_ids, camera_matrix, distortion_coeff,
                )

                used_last_center = False
                center_cam = None
                rvec_cargo = None
                
                if cargo_pose is not None:
                    center_cam, rvec_cargo = cargo_pose
                    raw_rvec_cargo = rvec_cargo.copy()
                    last_center_cam = center_cam
                    last_rvec_cargo = rvec_cargo
                    has_cargo = True
                elif (
                    not has_cargo_markers
                    and id1_cam is not None
                    and last_center_cam is not None
                    and last_rvec_cargo is not None
                ):
                    # 頂点マーカーが見えず フックだけ見えている場合は直前の荷物姿勢を使う。
                    center_cam = last_center_cam
                    rvec_cargo = last_rvec_cargo
                    raw_rvec_cargo = rvec_cargo.copy()
                    used_last_center = True
                    has_cargo = True

                if id1_cam is not None:
                    has_id1 = True
                    raw_id1_cam = id1_cam.copy()
                    R_cam_marker, _ = cv2.Rodrigues(id1_rvec_cam)
                    R_cam_marker = HAND_ROT_OFFSET @ R_cam_marker
                    id1_cam = (
                        HAND_ROT_OFFSET.dot(id1_cam)
                        + np.array(
                            [HAND_OFFSET_CAM_X, HAND_OFFSET_CAM_Y, HAND_OFFSET_CAM_Z],
                            dtype=np.float32,
                        )
                    )
                    hand_pre_offset_position_cam = id1_cam.copy()
                    hand_pre_offset_rotation_cam = R_cam_marker.copy()
                    # The old single-marker hand calibration uses a different origin.
                    id1_cam = id1_cam + R_cam_marker @ np.asarray(
                        HOOK_TIP_OFFSET_M, dtype=np.float32
                    )
                    R_front_reference = ar_marker_front_facing_reference_rotation()
                    attitude_cam = ar_marker_relative_attitude_rpy(
                        R_cam_marker,
                        R_front_reference,
                        previous_ar_attitude_cam,
                    )
                    previous_ar_attitude_cam = attitude_cam
                    if CAMERA_ORIENTATION_SOURCE == "motive":
                        R_camera_to_ned = (
                            frame_camera_pose[0]
                            if frame_camera_pose is not None
                            else None
                        )
                    else:
                        R_camera_to_ned = _active_camera_to_ned_rotation()
                    if R_camera_to_ned is None:
                        attitude_world = [float("nan")] * 3
                    else:
                        camera_to_ned_q = rotation_matrix_to_quaternion_xyzw(
                            R_camera_to_ned
                        )
                        marker_to_camera_q = rotation_matrix_to_quaternion_xyzw(
                            R_cam_marker
                        )
                        marker_to_ned_q = _quaternion_multiply_xyzw(
                            camera_to_ned_q, marker_to_camera_q
                        )
                        attitude_world = rotation_matrix_to_euler_rpy_continuous(
                            quaternion_to_rotation_matrix(*marker_to_ned_q),
                            previous_ar_attitude_world,
                        )
                        previous_ar_attitude_world = attitude_world
                    with io_lock:
                        id1_detected = True
                        ar_hand_attitude_cam = list(attitude_cam)
                        ar_hand_attitude_world = list(attitude_world)

                # カメラ座標系検出値の生値を保存 (CSV記録用および生マーカー間相対計算用)
                c_cam_raw_val = [float('nan'), float('nan'), float('nan')]
                raw_center_cam = None
                if center_cam is not None:
                    raw_center_cam = center_cam.copy()
                    c_cam_raw_val = [float(center_cam[0]), float(center_cam[1]), float(center_cam[2])]
                    R_cam_cargo, _ = cv2.Rodrigues(rvec_cargo)
                    R_cam_cargo = CARGO_ROT_OFFSET @ R_cam_cargo
                    center_cam = (
                        CARGO_ROT_OFFSET.dot(center_cam)
                        + np.array(
                            [CARGO_OFFSET_CAM_X, CARGO_OFFSET_CAM_Y, CARGO_OFFSET_CAM_Z],
                            dtype=np.float32,
                        )
                    )
                    cargo_pre_offset_position_cam = center_cam.copy()
                    cargo_pre_offset_rotation_cam = R_cam_cargo.copy()
                    center_cam, R_cam_cargo = _apply_marker_pose_offset(
                        "cargo", center_cam, R_cam_cargo
                    )
                    rvec_cargo, _ = cv2.Rodrigues(R_cam_cargo)

                h_cam_raw_val = [float('nan'), float('nan'), float('nan')]
                if id1_cam is not None:
                    h_cam_raw_val = [
                        float(raw_id1_cam[0]),
                        float(raw_id1_cam[1]),
                        float(raw_id1_cam[2]),
                    ]
                    ar_hand_camera = tuple(float(value) for value in id1_cam)

                # Motiveデータのカメラ座標系への逆投影真値の算出
                m_cargo_cam_val = [float('nan'), float('nan'), float('nan')]
                m_hand_cam_val = [float('nan'), float('nan'), float('nan')]
                with io_lock:
                    if motive_camera_received:
                        R_inv = R_cam_to_world.T
                        t_cam = t_cam_world
                        if motive_cargo_pos_received:
                            c_world = np.array([motive_cargo_x, motive_cargo_y, motive_cargo_z], dtype=np.float32)
                            c_cam = R_inv.dot(c_world - t_cam)
                            m_cargo_cam_val = [float(c_cam[0]), float(c_cam[1]), float(c_cam[2])]
                        if motive_rigid_body_pose_received[HAND_RIGID_BODY_ID]:
                            d_world = np.asarray(motive_rigid_body_positions_ned[HAND_RIGID_BODY_ID], dtype=np.float32)
                            d_cam = R_inv.dot(d_world - t_cam)
                            m_hand_cam_val = [float(d_cam[0]), float(d_cam[1]), float(d_cam[2])]

                with io_lock:
                    cargo_cam_raw = c_cam_raw_val
                    hand_cam_raw = h_cam_raw_val
                    motive_cargo_cam = m_cargo_cam_val
                    motive_hand_cam = m_hand_cam_val

                ar_pose_updates = {}
                if frame_camera_pose is not None:
                    (
                        calibration_camera_rotation,
                        calibration_camera_position,
                        calibration_camera_time,
                        no_offset_camera_position,
                    ) = frame_camera_pose
                    for (
                        name,
                        detected,
                        no_offset_position_cam,
                        pre_offset_position,
                        pre_offset_rotation,
                        marker_position,
                        marker_rotation,
                    ) in (
                        (
                            "hand",
                            has_id1,
                            raw_id1_cam if has_id1 else None,
                            hand_pre_offset_position_cam if has_id1 else None,
                            hand_pre_offset_rotation_cam if has_id1 else None,
                            id1_cam,
                            R_cam_marker,
                        ),
                        (
                            "cargo",
                            has_cargo and not used_last_center,
                            raw_center_cam if center_cam is not None else None,
                            cargo_pre_offset_position_cam if center_cam is not None else None,
                            cargo_pre_offset_rotation_cam if center_cam is not None else None,
                            center_cam,
                            R_cam_cargo,
                        ),
                    ):
                        if (
                            detected
                            and no_offset_position_cam is not None
                            and marker_position is not None
                            and marker_rotation is not None
                        ):
                            no_offset_position_ned = (
                                calibration_camera_rotation
                                @ np.asarray(no_offset_position_cam, dtype=np.float64)
                                + no_offset_camera_position
                            )
                            pre_offset_position_ned = (
                                calibration_camera_rotation
                                @ np.asarray(pre_offset_position, dtype=np.float64)
                                + calibration_camera_position
                            )
                            pre_offset_rotation_ned = (
                                calibration_camera_rotation
                                @ np.asarray(pre_offset_rotation, dtype=np.float64)
                            )
                            position_ned = (
                                calibration_camera_rotation
                                @ np.asarray(marker_position, dtype=np.float64)
                                + calibration_camera_position
                            )
                            rotation_ned = (
                                calibration_camera_rotation
                                @ np.asarray(marker_rotation, dtype=np.float64)
                            )
                            ar_pose_updates[name] = {
                                "no_offset_position_ned": no_offset_position_ned.tolist(),
                                "pre_offset_position_ned": pre_offset_position_ned.tolist(),
                                "pre_offset_quaternion_ned": list(
                                    rotation_matrix_to_quaternion_xyzw(
                                        pre_offset_rotation_ned
                                    )
                                ),
                                "position_ned": position_ned.tolist(),
                                "quaternion_ned": list(
                                    rotation_matrix_to_quaternion_xyzw(rotation_ned)
                                ),
                                "timestamp_s": frame_timestamp_s,
                                "camera_timestamp_s": calibration_camera_time,
                                "received": True,
                            }
                with io_lock:
                    for name in ar_marker_pose_log:
                        ar_marker_pose_log[name] = ar_pose_updates.get(
                            name,
                            {
                                "no_offset_position_ned": [float('nan')] * 3,
                                "pre_offset_position_ned": [float('nan')] * 3,
                                "pre_offset_quaternion_ned": [float('nan')] * 4,
                                "position_ned": [float('nan')] * 3,
                                "quaternion_ned": [float('nan')] * 4,
                                "timestamp_s": float('nan'),
                                "camera_timestamp_s": float('nan'),
                                "received": False,
                            },
                        )

                if has_cargo:
                    # ─── MAVLink ATTITUDE の鮮度判定（要件2・要件4） ───
                    # 姿勢ソースが motive で Motive 姿勢（カメラ rigid body または
                    # ID1 rigid body）が受信できている場合は、ATTITUDE を目標計算に
                    # 使わないため本判定の対象外とする。
                    with io_lock:
                        motive_attitude_available_local = motive_attitude_received
                    attitude_fallback_used = attitude_fallback_used_for_target(
                        CAMERA_ORIENTATION_SOURCE,
                        frame_camera_pose is not None,
                        motive_attitude_available_local,
                    )
                    attitude_age_s = _attitude_freshness.age_s()
                    attitude_is_stale = _attitude_freshness.is_stale()
                    stale_fallback_blocks_target = (
                        auto_target_blocked_by_stale_attitude(
                            attitude_fallback_used, attitude_is_stale
                        )
                    )
                    # ✅ テレメトリおよび姿勢（Roll, Pitch, Yaw）データの取得
                    # ID1センサから取得したドローン真値を優先使用
                    with io_lock:
                        drone_gps = gps_now.copy()
                        if motive_attitude_received:
                            # ✅ ID1のNED yawを既存の座標変換用South-positiveへ戻す
                            drone_roll = motive_roll_rad
                            drone_pitch = motive_pitch_rad
                            drone_yaw = _motive_yaw_south_positive(motive_yaw_rad)
                        else:
                            # フォールバック: Pixhawk IMU（MAVLink NED yawをそのまま使用）
                            drone_roll = current_roll_rad
                            drone_pitch = current_pitch_rad
                            drone_yaw = current_yaw_rad

                    # ─── 荷物中心のワールド座標を算出 ───
                    if CAMERA_ORIENTATION_SOURCE == "motive":
                        # Motiveカメラ rigid body による直接変換を優先
                        # debug=True にするとカメラ傾き補正の検証ログが2秒ごとに出力されます
                        result_motive_cargo = (
                            camera_to_world_xyz_motive(
                                center_cam,
                                debug=False,
                                camera_pose=frame_camera_pose,
                            )
                            if frame_camera_pose is not None
                            else None
                        )
                        if result_motive_cargo is not None:
                            cargo_x, cargo_y, cargo_z = result_motive_cargo
                            coord_source = "Motive-Camera"
                        else:
                            # フォールバック: 機体姿勢ベースの座標変換
                            cargo_x, cargo_y, cargo_z = camera_to_world_xyz(
                                center_cam, drone_roll, drone_pitch, drone_yaw, drone_gps)
                            coord_source = "IMU-Fallback"
                    else:
                        # ArduPilot磁気センサー(IMU姿勢)ベースの座標変換
                        with io_lock:
                            ap_roll = current_roll_rad
                            ap_pitch = current_pitch_rad
                            ap_yaw = current_yaw_rad
                        cargo_x, cargo_y, cargo_z = camera_to_world_xyz(
                            center_cam, ap_roll, ap_pitch, ap_yaw, drone_gps)
                        coord_source = "ArduPilot-Mag"

                    # フックが見えていれば、中心との差分を使ってドローン目標を算出、および相対xyz座標を計算
                    if has_id1:
                        # ドローン目標位置の差分ベクトル (ワールド座標補正適用後)
                        tvec_error = center_cam - id1_cam
                        
                        # ✅ マーカー間の純粋な相対距離計算 (カメラ視点オフセットの影響を排除するため生のカメラ座標値を使用)
                        v_cam_raw_vec = raw_id1_cam - raw_center_cam
                        R_cargo, _ = cv2.Rodrigues(rvec_cargo)
                        v_cargo = R_cargo.T.dot(v_cam_raw_vec)
                        
                        # ✅ マーカー座標系の軸定義 (X: 左右方向, Y: 上下/前後方向, Z: 高さ/奥行き方向)
                        dist_x =  float(v_cargo[0])  # ArUco X -> X軸 (左右方向)
                        dist_y = -float(v_cargo[1])  # ArUco -Y -> Y軸 (上下/前後方向)
                        dist_z =  float(v_cargo[2])  # ArUco Z -> Z軸 (高さ/奥行き方向)
                    else:
                        # フックが見えない場合は荷物中心そのものを目標にする（ただしフック相対距離は算出しない）
                        tvec_error = center_cam

                    # ─── ドローン誘導目標のワールド座標を算出 ───
                    if CAMERA_ORIENTATION_SOURCE == "motive":
                        # Motiveカメラ rigid body による直接変換を優先
                        result_motive_target = (
                            camera_to_world_xyz_motive(
                                tvec_error, camera_pose=frame_camera_pose
                            )
                            if frame_camera_pose is not None
                            else None
                        )
                        if result_motive_target is not None:
                            target_x, target_y, target_z = result_motive_target
                        else:
                            # フォールバック: 機体姿勢ベースの座標変換
                            target_x, target_y, target_z = camera_to_world_xyz(
                                tvec_error, drone_roll, drone_pitch, drone_yaw, drone_gps)
                    else:
                        # ArduPilot磁気センサー(IMU姿勢)ベースの座標変換
                        with io_lock:
                            ap_roll = current_roll_rad
                            ap_pitch = current_pitch_rad
                            ap_yaw = current_yaw_rad
                        target_x, target_y, target_z = camera_to_world_xyz(
                            tvec_error, ap_roll, ap_pitch, ap_yaw, drone_gps)

                    # グローバル目標値等の更新
                    if auto_start_suppress:
                        # 自動移動（AUTO_TO_START など）の間は、カメラ追従による
                        # target の書き換えと setpoint 送信を行わない。移動は
                        # auto_start_update() が commit_target_command() 経由で行う。
                        # 抑止理由は CSV の Auto_Start_Phase で確認できる。
                        pass
                    elif stale_fallback_blocks_target:
                        # ATTITUDE がしきい値より古いため、フォールバック姿勢による
                        # 自動誘導目標の更新を停止する。target は前回値を保持し、
                        # setpoint も送らない（ArduPilot は最後の目標を保持する）。
                        # 注意: motive モードで Motive 姿勢が受信できている場合は
                        # attitude_fallback_used が False になり、この分岐には入らない。
                        # 警告は 1 秒に 1 回に制限する（ATTITUDE_STALE_WARN_INTERVAL_S）。
                        if _attitude_freshness.warning_due():
                            _print_stale_attitude_warning(attitude_age_s)
                    else:
                        # 追従待機中もマーカーの計測値を更新する。
                        with io_lock:
                            _coord_source_log = coord_source  # ✅ 座標変換ソースをCSV記録用に保存
                            cargo_center_world['x'] = cargo_x
                            cargo_center_world['y'] = cargo_y
                            cargo_center_world['z'] = cargo_z
                            ar_cargo_ned = (cargo_x, cargo_y, cargo_z)
                            ar_target_ned = (target_x, target_y, target_z)
                            cargo_detected = True
                            id1_detected = has_id1
                            dist_id1_to_cargo_x = dist_x
                            dist_id1_to_cargo_y = dist_y
                            dist_id1_to_cargo_z = dist_z
                            # 荷物中心(center_cam)の画像上のピクセル座標(u, v)を計算し、画面中心からのずれ(px)を求める
                            proj_pts, _ = cv2.projectPoints(
                                np.array([[0.0, 0.0, 0.0]], dtype=np.float32),
                                np.zeros(3, dtype=np.float32),
                                center_cam.reshape(3),
                                camera_matrix,
                                distortion_coeff
                            )
                            u, v = proj_pts[0][0]
                            H, W = img.shape[:2]
                            cargo_center_cam_x = u - W / 2.0
                            cargo_center_cam_y = v - H / 2.0

                        if not used_last_center:
                            tracking_cargo_ned = ar_cargo_ned
                            if has_id1:
                                if coord_source == "Motive-Camera":
                                    rotation = frame_camera_pose[0]
                                elif coord_source == "IMU-Fallback":
                                    rotation = _camera_to_ned_rotation_from_euler(
                                        drone_roll, drone_pitch, drone_yaw
                                    )
                                else:
                                    rotation = _camera_to_ned_rotation_from_euler(
                                        ap_roll, ap_pitch, ap_yaw
                                    )
                                # Relative vectors rotate without the camera-origin offset.
                                delta_ned = rotation @ tvec_error
                                tracking_hook_goal = (
                                    drone_gps['x'] + float(delta_ned[0]),
                                    drone_gps['y'] + float(delta_ned[1]),
                                    cargo_z,
                                )
                            request = ar_tracking_request
                            if request is not None:
                                preview = tracking_hook_goal if request[-1] == "hook" else ar_cargo_ned
                                ar_target_ned = (*preview[:2], request[0]) if preview is not None else None

                else:
                    # 荷物が検出されていない場合
                    with io_lock:
                        cargo_detected = False
                        id1_detected = has_id1
                        dist_id1_to_cargo_x = float('nan')
                        dist_id1_to_cargo_y = float('nan')
                        dist_id1_to_cargo_z = float('nan')
                        cargo_center_cam_x = float('nan')
                        cargo_center_cam_y = float('nan')
                        cargo_cam_raw = [float('nan'), float('nan'), float('nan')]
                        hand_cam_raw = [float('nan'), float('nan'), float('nan')]
                        motive_cargo_cam = [float('nan'), float('nan'), float('nan')]
                        motive_hand_cam = [float('nan'), float('nan'), float('nan')]
            else:
                # ids is None
                with io_lock:
                    cargo_detected = False
                    id1_detected = False
                    dist_id1_to_cargo_x = float('nan')
                    dist_id1_to_cargo_y = float('nan')
                    dist_id1_to_cargo_z = float('nan')
                    cargo_center_cam_x = float('nan')
                    cargo_center_cam_y = float('nan')
                    cargo_cam_raw = [float('nan'), float('nan'), float('nan')]
                    hand_cam_raw = [float('nan'), float('nan'), float('nan')]
                    motive_cargo_cam = [float('nan'), float('nan'), float('nan')]
                    motive_hand_cam = [float('nan'), float('nan'), float('nan')]
            cargo_tracking.update(
                comm, tracking_cargo_ned, auto_start_suppress, hook_goal=tracking_hook_goal
            )
            now = time.monotonic()
            if now - last_print_time >= 1.0:
                measured_fps = fps_frame_count / max(now - fps_window_started, 1e-6)
                with io_lock:
                    motive_attitudes = {
                        rigid_body_id: (
                            motive_rigid_body_attitudes_ned[rigid_body_id].copy(),
                            motive_rigid_body_quaternions[rigid_body_id].copy(),
                            motive_rigid_body_attitude_received[rigid_body_id],
                        )
                        for rigid_body_id in MOTIVE_RIGID_BODY_IDS
                    }
                    ar_attitude_cam_log = ar_hand_attitude_cam.copy()
                    ar_attitude_world_log = ar_hand_attitude_world.copy()
                    motive_cargo = (
                        motive_cargo_x, motive_cargo_y, motive_cargo_z
                    )
                    motive_hook = motive_rigid_body_positions_ned[HAND_RIGID_BODY_ID]
                    motive_hook_available = motive_rigid_body_pose_received[HAND_RIGID_BODY_ID]
                    motive_cargo_available = motive_cargo_pos_received
                    motive_drone = (
                        motive_drone_x, motive_drone_y, motive_drone_z
                    )
                    motive_drone_available = motive_drone_pos_received
                    motive_camera_available = motive_camera_received
                    pixhawk_attitude = (
                        current_roll_rad,
                        current_pitch_rad,
                        current_yaw_rad,
                        pixhawk_attitude_time_s,
                        pixhawk_attitude_received,
                    )
                    motive_cargo_available = (
                        motive_cargo_available
                        or motive_rigid_body_attitude_received[CARGO_RIGID_BODY_ID]
                    )
                    motive_drone_available = (
                        motive_drone_available
                        or motive_rigid_body_attitude_received[DRONE_RIGID_BODY_ID]
                    )
                motive_attitude_text = " | ".join(
                    f"RB{rigid_body_id} NED-RPY[deg]="
                    + (
                        ",".join(f"{math.degrees(angle):.1f}" for angle in attitude)
                        if received
                        else "N/A"
                    )
                    + " q_xyzw(norm)="
                    + (
                        "[" + ",".join(f"{component:+.5f}" for component in quaternion) + "]"
                        if received
                        else "N/A"
                    )
                    for rigid_body_id, (attitude, quaternion, received)
                    in motive_attitudes.items()
                )
                p_roll, p_pitch, p_yaw, p_attitude_time, p_attitude_received = (
                    pixhawk_attitude
                )
                if p_attitude_received:
                    pixhawk_age_s = max(0.0, time.time() - p_attitude_time)
                    pixhawk_attitude_text = (
                        f"RPY[deg]=({math.degrees(p_roll):+.1f},"
                        f"{math.degrees(p_pitch):+.1f},{math.degrees(p_yaw):+.1f}) "
                        f"age={pixhawk_age_s:.3f}s"
                    )
                else:
                    pixhawk_attitude_text = "N/A (no ATTITUDE received)"
                ar_cam_text = ",".join(
                    f"{math.degrees(angle):.1f}" for angle in ar_attitude_cam_log
                )
                ar_world_text = ",".join(
                    f"{math.degrees(angle):.1f}" for angle in ar_attitude_world_log
                )
                ids_text = ",".join(map(str, detected_ids)) or "none"
                ar_hand_position_text = (
                    f"X:{ar_hand_camera[0]:.3f},Y:{ar_hand_camera[1]:.3f},"
                    f"Z:{ar_hand_camera[2]:.3f}"
                    if ar_hand_camera is not None
                    else "N/A"
                )
                ar_cargo_position_text = (
                    f"N:{ar_cargo_ned[0]:.3f},E:{ar_cargo_ned[1]:.3f},"
                    f"D:{ar_cargo_ned[2]:.3f}"
                    if ar_cargo_ned is not None
                    else "N/A"
                )
                ar_target_position_text = (
                    f"N:{ar_target_ned[0]:.3f},E:{ar_target_ned[1]:.3f},"
                    f"D:{ar_target_ned[2]:.3f}"
                    if ar_target_ned is not None
                    else "N/A"
                )
                print(
                    f"[Tracker] AR={measured_fps:.1f}/{AR_MEASUREMENT_FPS}Hz "
                    f"IDs={ids_text} Hook={'visible' if has_id1 else 'not visible'} | "
                    f"AR Hook RPY[deg] Cam=[{ar_cam_text}] "
                    f"NED=[{ar_world_text}]"
                    f"{'' if has_id1 else ' (last)'} | "
                    f"AR Position[m] hand-Cam=[{ar_hand_position_text}] "
                    f"cargo-NED=[{ar_cargo_position_text}] "
                    f"target-NED=[{ar_target_position_text}] | "
                    f"Pixhawk {pixhawk_attitude_text} | "
                    f"Motive {motive_attitude_text} | "
                    f"Position NED[m] drone(RB1)="
                    f"{motive_drone if motive_drone_available else 'N/A'} cargo(RB{CARGO_RIGID_BODY_ID})="
                    f"{motive_cargo if motive_cargo_available else 'N/A'} "
                    f"hook(RB{HAND_RIGID_BODY_ID})={motive_hook if motive_hook_available else 'N/A'} "
                    f"camera={'received' if motive_camera_available else 'N/A'}"
                )
                if DEBUG_YAW:
                    # Pixhawk yawはMAVLink ATTITUDEの生値。Motiveクォータニオン
                    # から計算した値ではないことを、差と併記して切り分けられる
                    # ようにする。再計算差は変換式の自己診断（常に0になるはず）。
                    print(
                        format_yaw_debug_line(
                            p_yaw, p_attitude_received, motive_attitudes
                        )
                    )
                last_print_time = now
                fps_window_started = now
                fps_frame_count = 0

            # 表示・配信・録画で描画済みフレームを共有する。
            if show_window or stream_enabled or record_video:
                hand_pose = (
                    (raw_id1_cam, id1_rvec_cam)
                    if has_id1 and raw_id1_cam is not None and id1_rvec_cam is not None
                    else None
                )
                cargo_pose = (
                    (raw_center_cam, raw_rvec_cargo)
                    if has_cargo and raw_center_cam is not None and raw_rvec_cargo is not None
                    else None
                )
                display = draw_marker_poses(
                    cv2, aruco, img, (corners, ids, detected_ids),
                    (camera_matrix, distortion_coeff), (HOOK_MARKER_SIZE, CARGO_MARKER_PITCH, CARGO_MARKER_IDS),
                    hand_pose, cargo_pose, (dist_x, dist_y, dist_z),
                )

                if stream_enabled and now - last_stream_frame_time >= 0.1:
                    stream_img = cv2.resize(
                        display, (820, 616), interpolation=cv2.INTER_AREA
                    )
                    encoded, jpeg = cv2.imencode(
                        ".jpg",
                        stream_img,
                        [int(cv2.IMWRITE_JPEG_QUALITY), 75],
                    )
                    if encoded:
                        with _camera_stream_lock:
                            _camera_stream_jpeg = jpeg.tobytes()
                    last_stream_frame_time = now

                if record_video:
                    try:
                        if video_writer is None:
                            height, width = display.shape[:2]
                            fourcc = cv2.VideoWriter_fourcc(*'mp4v')
                            now_str = datetime.datetime.now(pytz.timezone("Asia/Tokyo")).strftime("%Y%m%d_%H%M%S")
                            video_path = CSV_DIR / f"{now_str}_video.mp4"
                            video_writer = cv2.VideoWriter(
                                str(video_path), fourcc, float(AR_MEASUREMENT_FPS), (width, height)
                            )
                            if not video_writer.isOpened():
                                raise OSError(f"動画ファイルを開けません: {video_path}")
                            print(f"✓ ビデオ録画を開始しました: {video_path}")
                        video_writer.write(display)
                    except (cv2.error, OSError) as exc:
                        print(f"⚠ ビデオ録画を停止しました ({exc})")
                        record_video = False
                        if video_writer is not None:
                            video_writer.release()
                            video_writer = None

                if show_window:
                    if not window_opened:
                        cv2.namedWindow("AR Camera", cv2.WINDOW_NORMAL)
                        cv2.resizeWindow("AR Camera", 820, 616)
                        window_opened = True
                    cv2.imshow("AR Camera", display)
                    if cv2.waitKey(1) & 0xFF == ord('q'):
                        running = False
                        break

    finally:
        print("カメラ追跡スレッドを終了し、カメラを解放します...")
        if video_writer is not None:
            video_writer.release()
            print("✓ ビデオ録画を終了しました。")
        if cap:
            cap.release()
        if picam2:
            try:
                picam2.stop()
            except:
                pass
        if window_opened:
            cv2.destroyAllWindows()
# ───── キーボード操作 ─────
def cancel_ar_tracking(comm):
    """ARの目標更新を解除し、新鮮な位置を使って保持に切り替える。"""
    global ar_tracking_request
    with ar_tracking_lock:
        if ar_tracking_request is None:
            print("ℹ AR追従は停止しています")
            return
        ar_tracking_request = None
        with io_lock:
            current = tuple(gps_now[axis] for axis in ('x', 'y', 'z'))
            home_down = gps_origin['z']
            ready = initial_target_set and not takeoff_hold_active
            fresh = (last_gps_position_s is not None and
                     time.monotonic() - last_gps_position_s <= TAKEOFF_POSITION_MAX_AGE_S)
        if (vehicle_armed_confirmed and fresh and all(map(math.isfinite, current))
                and can_send_guided_setpoint(guided_mode_active, ready, home_down)):
            goal = commit_target_command(
                *current, source="camera_cancel", apply_rate_limit=False,
                require_exact_altitude=True,
            )
            if goal is not None and send_local_target(comm, *goal, home_down) is not None:
                print("✓ AR追従を解除し、現在位置と高度を保持します")
                return
        print("⚠ AR追従を解除しました。現在位置の保持指令は送信できませんでした")


def control_loop(comm):
    global ar_tracking_request
    global running, target, initial_target_set
    # 端末（TTY）の初期化失敗でスレッドを落とさない。
    # stdin が /dev/null やパイプの場合、termios.tcgetattr() は
    # termios.error: (19, 'Operation not supported by device') を投げる（実測）。
    # 旧実装は try の外で呼んでいたためスレッドが例外終了していた。
    # ここではキーボード制御だけを無効化して即座に戻し、
    # MAVLink・記録・CSV 保存はそのまま継続させる。
    fd = None
    old = None
    try:
        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        tty.setcbreak(fd)
    except (termios.error, OSError, ValueError, AttributeError) as exc:
        print(
            "⚠ キーボード制御を無効化します"
            f"（端末を初期化できません: {exc}）。"
            "MAVLink・記録・CSV 保存は継続します。"
        )
        return
    try:
        print("\n" + "="*60)
        print("キーボード制御モード")
        print("  SPACE : 離陸（NAV_TAKEOFF → 床から {:.1f}m まで自動上昇）".format(
            TAKEOFF_ALT))
        print("          離陸高度到達後は、スペースを離して押し直すと着陸（LAND）")
        print("  u=南(-N) m=北(+N) h=東(+E) l=西(-W)  … 1 回 {:.2f}m（NED ローカル）".format(
            STEP))
        print("  w=上 z=下  t=基準点復帰  q=終了")
        print("  移動キーは「水平保持が安定しました」の表示後に使用できます")
        print("  ※ 機首は目標 yaw で固定（既定 {:.1f}° = 北）。".format(
            TARGET_YAW_SEND_DEG))
        print("    機首を 180°（南）に固定している場合、m=北 は「後退」になります。")
        print("  Enter : 荷物への水平誘導・降下・保持・高度復帰を開始する")
        print("  f : 荷物とフックが同時に見えるとき、フック先端を荷物中心へ水平誘導する")
        print("  x : AR追従と自動昇降を解除し、現在位置を保持する")
        print("="*60)
        if MANUAL_RECORDING_ENABLED:
            print("CSV待機中 (r: 記録開始 / s: 停止して保存 / q: 終了)")
        last_space_at_s = None
        while running:
            key, moved, echo = get_key(), False, None
            if key == 'q': running = False; break
            elif key == 'x':
                cancel_ar_tracking(comm)
            elif key in ('\r', '\n', 'f'):
                with ar_tracking_lock:
                    if ar_tracking_request is None:
                        with io_lock:
                            down = target['z']
                            ready = initial_target_set and not takeoff_hold_active
                            home_down = gps_origin['z']
                        if (vehicle_armed_confirmed and math.isfinite(down)
                                and can_send_guided_setpoint(guided_mode_active, ready, home_down)):
                            mode = "hook" if key == "f" else "cargo"
                            ar_tracking_request = (down, mode)
                            label = "荷物＋フック（水平のみ）" if mode == "hook" else "荷物単独"
                            print(f"✓ AR追従を有効化: {label}の検出安定待ち（保持 D={down:.3f} m）")
                        else:
                            print("⚠ AR追従待機: GUIDEDで離陸し、水平保持が安定してから Enter または f を押してください")
                    else:
                        print("ℹ AR追従中です。x で解除してからモードを選択してください")
            elif MANUAL_RECORDING_ENABLED and key == 'r':
                start_recording()
            elif MANUAL_RECORDING_ENABLED and key == 's':
                stop_recording()
            elif key is None:
                # キー入力なし（通常の待機）。None を 'umhlwzt' の in 判定に渡すと
                # TypeError でスレッドが落ちるため、明示的に何もしない。
                pass
            elif key == SPACE_TAKEOFF_KEY:
                now_s = time.monotonic()
                fresh_press = (
                    last_space_at_s is None
                    or now_s - last_space_at_s >= SPACE_LAND_KEY_GAP_S
                )
                last_space_at_s = now_s
                if initial_target_set:
                    if fresh_press:
                        request_space_land(comm)
                elif landing_requested_at_s is None and not landing_confirmed:
                    request_space_takeoff(comm)
            elif (key in 'umhlwzt'
                  and not takeoff_hold_active
                  and landing_requested_at_s is None and not landing_confirmed):
                # キーボード操作も commit_target_command() を通して偏差クランプを適用する。
                # ただしレートリミッタは掛けない（apply_rate_limit=False）。
                # 1 回の STEP=0.10 m を 1 フレーム分（例: 0.0125 m）に分割すると
                # 「押した分だけ動かす」という操作意図を壊すため。
                # t（基準点復帰）も同じクランプを通るため、現在位置から上限を超える
                # 場合は安全側で頭打ちになり、再度押すと残りへ段階的に近づく。
                # NED の対応: u=南(-N) / m=北(+N) / h=東(+E) / l=西(-W)。
                with ar_tracking_lock:
                    if ar_tracking_request is not None:
                        ar_tracking_request = None
                        print("ℹ キー操作に切り替えたためAR追従を停止しました（再開は Enter）")
                    with io_lock:
                        desired = dict(target)
                if key == 'u': desired['x'] -= STEP; echo = "u South (-N)"
                elif key == 'm': desired['x'] += STEP; echo = "m North (+N)"
                elif key == 'h': desired['y'] += STEP; echo = "h East (+E)"
                elif key == 'l': desired['y'] -= STEP; echo = "l West (-W)"
                elif key == 'w' and initial_target_set: desired['z'] -= STEP; echo = "w Up"
                elif key == 'z' and initial_target_set:
                    # ✅ 降下の下限は「離陸地点からの高さ 0.05 m」で判定します（f6152 の高度基準統一）。
                    #    旧実装は REF基準の Down を直接比較していたため、離陸地点と
                    #    REF の高度差しだいで下限の意味が変わっていました。
                    with io_lock:
                        home_down_m = gps_origin['z']
                    next_down = desired['z'] + STEP
                    if local_down_to_home_relative_alt(next_down, home_down_m) >= 0.05:
                        desired['z'] = next_down
                        echo = "z Down"
                elif key == 't' and initial_target_set:
                    # ✅ 実験開始位置は EXPERIMENT_START_* の 1 箇所だけで定義します
                    #    （自動移動と同じ定義。N/E は REF フレーム、高さは「離陸地点からの
                    #    高さ」を Down へ変換）。環境変数で上書き可能です。
                    with io_lock:
                        home_down_m = gps_origin['z']
                    desired['x'] = EXPERIMENT_START_X_M
                    desired['y'] = EXPERIMENT_START_Y_M
                    desired['z'] = alt_above_home_to_local_down(
                        EXPERIMENT_START_HEIGHT_ABOVE_TAKEOFF, home_down_m)
                    echo = "t"
                if echo:
                    moved = True
                    target_cmd = commit_target_command(
                        desired['x'], desired['y'], desired['z'],
                        source="keyboard",
                        apply_rate_limit=False,
                    )
                    print(
                        f"KEY: {echo} → N={target_cmd[0]:.2f} "
                        f"E={target_cmd[1]:.2f} D={target_cmd[2]:.2f}"
                    )
                # カメラスレッドと同じ接続へ送信するため、send_local_target() → 通信部の _send_lock で直列化される。
                # ここは io_lock を保持していない区間なので、取得順序（io_lock → 通信部の _send_lock）に反しない。
                if moved:
                    # ✅ 目標と原点はロック内で確定させてから送信します
                    with io_lock:
                        key_target_x, key_target_y, key_target_z = target_cmd
                        home_down_m = gps_origin['z']
                    # ✅ キーボード経路も GUIDED 以外では送らない（カメラ経路と同じ判定）。
                    #    離陸前の u/m/h/l を許可するため target_ready は課さない（None）。
                    if can_send_guided_setpoint(
                        guided_mode_active, None, home_down_m
                    ):
                        # 自動追従と同じ固定ヨー設定（TARGET_YAW_DEG, 既定 0.0=北向き）
                        send_local_target(
                            comm, key_target_x, key_target_y, key_target_z, home_down_m)
                    elif not guided_mode_active:
                        print("⚠ Guidedモードではないため目標を送信しません")
                    else:
                        print("⚠ 離陸地点の高度が未確定のため目標を送信しません")
            # ✅ GUIDED かつ離陸到達後は、キー入力もカメラ検出も無い間も
            #    確定済み target を AR_HOOK_SETPOINT_RESEND_HZ（既定 0 = 無効）で再送する。
            #    直近にカメラ／キーボード経路が送っていればスキップする
            #    （＝同じ目標の二重送信をしない）。target は変更しない。
            if not takeoff_hold_active:
                resend_target_if_due(comm)
            # running=False を受けたら最大 50ms でループを抜ける（速やかな終了）。
            # 終了処理は join(timeout=...) で待つ設計だが、ここが長引くと
            # 記録停止と CSV 保存が遅れるため、1 回の待機は 50ms に固定する。
            time.sleep(0.05)  # 100% CPU使用率を防ぐためにスリープを追加
    finally:
        # 例外終了でも TTY 設定を必ず戻す（端末が raw/cbreak のまま残らないように）。
        # 注意: 端末でない stdin（SITL のキー注入・パイプ）では tcgetattr が
        #       本来と異なる型を返すことがあり、tcsetattr が TypeError を出す。
        #       ここで例外を漏らすとキーボード制御スレッドごと落ちるため、
        #       復元の失敗は握りつぶして記録（CSV 保存・メインループ）を守る。
        try:
            if fd is not None and old is not None:
                termios.tcsetattr(fd, termios.TCSADRAIN, old)
        except (termios.error, OSError, ValueError, TypeError):
            pass
# ───── データ記録 ─────
# カメラ座標変換ソースを記録するためのスレッドセーフ変数
_coord_source_log = "N/A"

def start_recording():
    global recording_session
    with recording_lock:
        if recording_session is not None:
            return
        if data_records:
            print("未保存のCSVがあります。sで保存を再試行してください。")
            return
        recording_session = object()
    print("CSV記録を開始しました。sで停止して保存します。")


def stop_recording():
    global recording_session
    with recording_lock:
        was_recording = recording_session is not None
        recording_session = None
    if was_recording or data_records:
        try:
            save_csv(include_microseconds=True, exclusive=True)
        except OSError as exc:
            print(f"CSVの保存に失敗しました: {exc}")
            return
        data_records.clear()


def record_data():
    global _coord_source_log
    while running:
        session = None
        if MANUAL_RECORDING_ENABLED:
            with recording_lock:
                session = recording_session
            if session is None:
                time.sleep(1 / AR_LOG_HZ)
                continue
        with io_lock:
            positions = (gps_now.copy(), target.copy(), cargo_center_world.copy())
            tracking = (
                cargo_detected, id1_detected,
                dist_id1_to_cargo_x, dist_id1_to_cargo_y, dist_id1_to_cargo_z,
                cargo_center_cam_x, cargo_center_cam_y,
            )
            motive_motion = (
                motive_drone_x, motive_drone_y, motive_drone_z,
                motive_cargo_x, motive_cargo_y, motive_cargo_z,
                motive_rel_x, motive_rel_y, motive_rel_z,
                motive_roll_rad, motive_pitch_rad, motive_yaw_rad,
            )
            motive_camera = (
                (motive_camera_x, motive_camera_y, motive_camera_z),
                motive_camera_received,
                (motive_camera_qx, motive_camera_qy, motive_camera_qz, motive_camera_qw),
                motive_camera_pose_time_s,
                R_cam_to_world.flatten().tolist(),
            )
            coordinate_sources = (_coord_source_log, CAMERA_ORIENTATION_SOURCE)
            pixhawk_attitude = (current_roll_rad, current_pitch_rad, current_yaw_rad)
            pixhawk_attitude_meta = (pixhawk_attitude_time_s, pixhawk_attitude_received)
            attitude_freshness = (_attitude_freshness.age_ms(), _attitude_freshness.is_stale())
            camera_measurements = (
                cargo_cam_raw.copy(), hand_cam_raw.copy(),
                motive_cargo_cam.copy(), motive_hand_cam.copy(),
                ar_hand_attitude_cam.copy(), ar_hand_attitude_world.copy(),
            )
            motive_attitude_available = motive_attitude_received
            motive_pose_log = [
                component
                for rigid_body_id in MOTIVE_RIGID_BODY_IDS
                for component in (
                    *motive_rigid_body_quaternions[rigid_body_id],
                    *motive_rigid_body_attitudes_ned[rigid_body_id],
                    1 if motive_rigid_body_attitude_received[rigid_body_id] else 0,
                )
            ]
            motive_pose_calibration_log = [
                component
                for rigid_body_id in MOTIVE_RIGID_BODY_IDS
                for component in (
                    *motive_rigid_body_positions_ned[rigid_body_id],
                    *motive_rigid_body_pose_quaternions[rigid_body_id],
                    motive_rigid_body_pose_times_s[rigid_body_id],
                    1 if motive_rigid_body_pose_received[rigid_body_id] else 0,
                )
            ]
            ar_pose_log_values = [
                component
                for name in ("hand", "cargo")
                for component in (
                    *ar_marker_pose_log[name]["position_ned"],
                    *ar_marker_pose_log[name]["quaternion_ned"],
                    ar_marker_pose_log[name]["timestamp_s"],
                    ar_marker_pose_log[name]["camera_timestamp_s"],
                    1 if ar_marker_pose_log[name]["received"] else 0,
                )
            ]
            ar_pose_pre_offset_log_values = [
                component
                for name in ("hand", "cargo")
                for component in (
                    *ar_marker_pose_log[name]["pre_offset_position_ned"],
                    *ar_marker_pose_log[name]["pre_offset_quaternion_ned"],
                )
            ]
            ar_pose_no_offset_log_values = [
                component
                for name in ("hand", "cargo")
                for component in ar_marker_pose_log[name]["no_offset_position_ned"]
            ]

            target_limits = target_limit_log.copy()
            auto_start = (auto_start_phase, auto_start_elapsed_s, auto_start_dist_m)

        row = build_csv_row(
            timestamp=time.time(),
            positions=positions,
            tracking=tracking,
            motive_motion=motive_motion,
            motive_camera=motive_camera,
            coordinate_sources=coordinate_sources,
            pixhawk_attitude=pixhawk_attitude,
            camera_measurements=camera_measurements,
            motive_attitude_available=motive_attitude_available,
            marker_poses=(
                motive_pose_log, motive_pose_calibration_log,
                ar_pose_log_values, ar_pose_pre_offset_log_values,
            ),
            attitude_freshness=attitude_freshness,
            target_limits=target_limits,
            auto_start=auto_start,
            pixhawk_attitude_meta=pixhawk_attitude_meta,
            ar_no_offset_positions=ar_pose_no_offset_log_values,
        )
        if MANUAL_RECORDING_ENABLED:
            with recording_lock:
                if recording_session is session:
                    data_records.append(row)
        else:
            data_records.append(row)
        time.sleep(1 / AR_LOG_HZ)


def save_csv(*, include_microseconds=False, exclusive=False):
    write_recording(
        CSV_DIR,
        data_records,
        MOTIVE_RIGID_BODY_IDS,
        include_microseconds=include_microseconds,
        exclusive=exclusive,
    )


# ───── 終了処理 ─────
# 終了処理でキーボード制御スレッドを待つ上限 [s]。
# macOS の疑似 TTY では disarm 後に control_thread.join() が戻らず、
# save_csv() に到達しなかった（SITL_RESULT.md 10 章 実行 1）。
# 実機でディスアーム終了時に記録を失わないための安全弁として上限を設ける。
CONTROL_THREAD_JOIN_TIMEOUT_S = 2.0


def finalize_shutdown(comm, control_thread=None, stream_server=None,
                      join_timeout=None, gps_supplier=None):
    """終了処理を 1 箇所にまとめ、CSV 保存を必ず実行する。

    順序は従来どおり変えない:
      1. running=False（各スレッドへ停止を通知）
      2. キーボード制御スレッドの終了待機（join はタイムアウト付き）
      3. GPS_INPUT 供給スレッドの停止（有効時のみ）
      4. comm.stop()（受信スレッド停止・シリアル/UDP を閉じる）
      5. save_csv()（記録の保存）

    2 の join がタイムアウトしても 3〜5 を続行する。save_csv() は finally で
    呼ぶため、join のタイムアウト・comm.stop() の例外でも保存を試みる。
    戻り値は「制御スレッドが期限内に終了したか」（終了不要なら True）。
    """
    global running
    running = False
    timeout = (
        CONTROL_THREAD_JOIN_TIMEOUT_S if join_timeout is None else join_timeout
    )
    control_thread_stopped = True
    try:
        if stream_server is not None:
            try:
                stream_server.shutdown()
                stream_server.server_close()
            except Exception as exc:
                print(f"⚠ 映像配信サーバの停止に失敗しました ({exc})")
        if control_thread is not None and control_thread.is_alive():
            # タイムアウト付き join: 戻らない環境でもここで打ち切る。
            control_thread.join(timeout=timeout)
            if control_thread.is_alive():
                control_thread_stopped = False
                print(
                    "⚠ キーボード制御スレッドが"
                    f" {timeout:.1f} 秒以内に終了しませんでした。"
                    "記録を失わないため待機を打ち切り、CSV 保存へ進みます。"
                )
    finally:
        try:
            # GPS_INPUT の送信スレッドを通信部より先に止める
            # （送信中にシリアルを閉じない）。無効時は None で何もしない。
            if gps_supplier is not None:
                try:
                    gps_supplier.stop()
                except Exception as exc:
                    print(f"⚠ GPS_INPUT 供給部の停止に失敗しました ({exc})")
            if comm is not None:
                comm.stop()
        finally:
            print("\n記録終了、CSV保存中...")
            if MANUAL_RECORDING_ENABLED:
                stop_recording()
            else:
                save_csv()
            print("✓ プログラム終了")
    return control_thread_stopped


# ───── メイン関数 ─────
def main(argv=None):
    global running, gps_input_supplier
    # 接続先の切り替え引数だけを解釈する（引数なしなら従来どおり対話プロンプト）。
    args = build_arg_parser().parse_args(argv)
    stream_server = None
    comm = None
    control_thread = None
    print("="*50)
    print("ArduPilot 精密制御 - 下向きカメラ用 (ID1センサ利用)")
    print("="*50)
    # 実際に送信する yaw と、その設定ソース（デフォルト / 環境変数）を1行で表示
    print(
        f"ℹ 目標ヨー: {TARGET_YAW_SEND_DEG:.1f}deg"
        f" (設定ソース: {TARGET_YAW_SOURCE}"
        f" / 取付ヨーオフセット: {CAMERA_MOUNT_YAW_OFFSET_DEG:.1f}deg)"
        f" | MASK: 0x{MASK:04X} (設定ソース: {MASK_SOURCE})"
    )
    # 離陸の運用（スペースキー離陸が既定 / 自動離陸は既定で無効）を 2 行で表示
    print(
        f"ℹ 離陸高度: {TAKEOFF_ALT:.2f}m（床＝EKF home 相対、"
        f"設定ソース: {TAKEOFF_ALT_SOURCE} / 環境変数 {TAKEOFF_ALT_ENV_VAR}）"
    )
    print(
        "ℹ 離陸の操作: "
        + (
            "スペースキー（既定。GUIDED+armed を確認して 1 回だけ送信）"
            if not AUTO_TAKEOFF_ENABLED
            else "スペースキー／自動離陸"
        )
        + " | 自動離陸（GUIDED+armed 3 秒後）: "
        + (
            f"有効（{AUTO_TAKEOFF_ENV_VAR}={AUTO_TAKEOFF_SOURCE}）"
            if AUTO_TAKEOFF_ENABLED
            else f"無効（{AUTO_TAKEOFF_ENV_VAR}=0、既定）"
        )
    )
    print(
        "ℹ 離陸後の自動移動: "
        + (
            "有効"
            f"（{AUTO_START_ENV_VAR}={AUTO_START_SOURCE}、"
            f"開始位置 lat={EXPERIMENT_START_LAT:.7f} lon={EXPERIMENT_START_LON:.7f} "
            f"高さ={EXPERIMENT_START_HEIGHT_ABOVE_TAKEOFF:.2f}m、"
            f"到着 {AUTO_START_ARRIVE_XY_M:.2f}m/{AUTO_START_ARRIVE_Z_M:.2f}m を"
            f" {AUTO_START_ARRIVE_FRAMES} フレーム連続、"
            f"タイムアウト {AUTO_START_TIMEOUT_S:.1f}s）"
            if AUTO_START_ENABLED
            else f"無効（{AUTO_START_ENV_VAR}=0、水平保持が安定したら手動操作・カメラ追従）"
        )
    )
    # キー入力・カメラ検出が無い間も target を再送する周期（GUID_TIMEOUT 対策）
    print(
        "ℹ setpoint 定期再送: "
        + (
            f"{SETPOINT_RESEND_HZ:.1f}Hz（{SETPOINT_RESEND_INTERVAL_S:.2f}s ごと、"
            f"設定ソース: {SETPOINT_RESEND_HZ_SOURCE}"
            f" / 環境変数 {SETPOINT_RESEND_HZ_ENV_VAR}、0 で無効）"
            if SETPOINT_RESEND_HZ > 0
            else (
                f"無効（{SETPOINT_RESEND_HZ_ENV_VAR}=0、"
                f"設定ソース: {SETPOINT_RESEND_HZ_SOURCE}）"
            )
        )
    )
    
    try:
        # 統合プログラムとしての役割: 接続 → 各機能の起動 → 異常時の終了処理
        # シリアル/UDP を開くのは通信部だけ（1 回）。
        # 接続先は args / 環境変数 → 未指定なら従来の対話プロンプト。
        comm = connect_mavlink(args=args)
        set_msg_rate(comm)            # 受信頻度の要求（送信ロック内）
        comm.start()                  # 受信スレッドを 1 本だけ開始
        stabilize_on_startup(comm)

        # ───── GPS_INPUT 供給（Motive → Pixhawk）─────
        # 有効時だけ送信スレッドを開始する（既定は無効 = 従来どおり送らない）。
        # 起動ログ「GPS_INPUT: 有効（15Hz, REF基準）」と、send_GPS3.py との
        # 同時運用禁止は GpsInputSupplier.start() が 1 行ずつ表示します。
        gps_input_supplier = GpsInputSupplier(comm, enabled=GPS_INPUT_ENABLED)
        gps_input_supplier.start()
        
        # ───── カメラ向きソースの選択 ─────
        global CAMERA_ORIENTATION_SOURCE
        print("\n" + "="*50)
        print(" カメラ向き（姿勢）のソースを選択してください")
        print(" 1: Motive (カメラ rigid body ID={}) ※デフォルト".format(CAMERA_RIGID_BODY_ID))
        print(" 2: ArduPilot 磁気センサー (Pixhawk IMU姿勢)")
        print("="*50)
        ori_choice = input_with_timeout("選択 (1 または 2): ", timeout=10, default='1')
        if ori_choice.strip() == '2':
            CAMERA_ORIENTATION_SOURCE = "ardupilot"
            selected_offset = _selected_camera_optical_offset()
            print("✓ カメラ向きソース: ArduPilot 磁気センサー (Pixhawk IMU)")
            print(f"  IMU用光学中心オフセット: {selected_offset.tolist()} m")
        else:
            CAMERA_ORIENTATION_SOURCE = "motive"
            selected_offset = _selected_camera_optical_offset()
            print("✓ カメラ向きソース: Motive (カメラ rigid body)")
            print(f"  Motive用光学中心オフセット: {selected_offset.tolist()} m")
        
        # スレッド起動（MAVLink 受信は通信部の 1 スレッド、状態監視はその最新値キャッシュを読む）
        threading.Thread(target=monitor_vehicle, args=(comm,), daemon=True).start()
        threading.Thread(target=record_data, daemon=True).start()
        threading.Thread(
            target=motive_rigid_body_pose_udp_listener, daemon=True
        ).start()
        if GPS_INPUT_ENABLED:
            threading.Thread(
                target=motive_udp_listener, daemon=True
            ).start()

        if getattr(args, "no_camera", False):
            no_camera_enabled = True
            no_camera_source = "--no-camera"
        elif getattr(args, "camera", False):
            no_camera_enabled = False
            no_camera_source = "--camera"
        else:
            no_camera_enabled = bool(NO_CAMERA_ENABLED)
            no_camera_source = f"{NO_CAMERA_ENV_VAR}={NO_CAMERA_SOURCE}"
        if no_camera_enabled:
            print(
                f"ℹ カメラ追従: 無効（{no_camera_source}。"
                "GUIDED 制御・MAVLink・GPS_INPUT・キーボード操作のみ実行）"
            )
            show_camera_window = False
            stream_camera = False
            record_camera = False
        else:
            # カメラ映像の出力方法を選択する。
            choice = input_with_timeout(
                "カメラ映像 1:本体画面 2:なし 3:SSH先のブラウザ 4:録画のみ (デフォルト2): ",
                timeout=15,
                default='2',
            )
            show_camera_window = choice.strip() == '1'
            stream_camera = choice.strip() == '3'
            record_camera = choice.strip() == '4'
        if stream_camera:
            try:
                stream_server = start_camera_stream_server()
                print(
                    f"✓ SSH映像配信を開始しました (Pi内: http://127.0.0.1:{CAMERA_STREAM_PORT})"
                )
                print(
                    "PC側でSSHポート転送を設定し、ブラウザで同じURLを開いてください。"
                )
                print(
                    f"例: ssh -L {CAMERA_STREAM_PORT}:127.0.0.1:{CAMERA_STREAM_PORT} "
                    "<ユーザー名>@<Piのアドレス>"
                )
            except OSError as exc:
                stream_camera = False
                print(f"⚠ SSH映像配信を開始できません ({exc})")
        
        # コントロールループをサブスレッドで起動 (キー入力を別スレッドに逃がす)
        # daemon=True: 終了処理の join がタイムアウトしてもプロセス終了を
        # 妨げない（CSV 保存を最優先するため）。
        control_thread = threading.Thread(
            target=control_loop, args=(comm,), daemon=True,
            name="keyboard-control",
        )
        control_thread.start()
        
        if no_camera_enabled:
            _run_no_camera_wait_loop(comm)
        else:
            # カメラ追跡ループをメインスレッドで実行 (OpenCV GUI of main thread workaround)
            camera_tracker_loop(comm, show_camera_window, stream_camera, record_camera)
        
    except KeyboardInterrupt:
        print("\n⚠ ユーザーによる強制終了 (Ctrl+C) を検出しました。")
    finally:
        # 終了処理の順序（running=False → スレッド停止 → comm.stop() →
        # save_csv()）は変えずに finalize_shutdown() へ集約する。
        # スレッド停止は join(timeout) で行うため、戻らない環境
        # （macOS の疑似 TTY 等）でも save_csv() が必ず実行される。
        finalize_shutdown(
            comm, control_thread, stream_server,
            gps_supplier=gps_input_supplier,
        )
if __name__ == "__main__":
    main()

