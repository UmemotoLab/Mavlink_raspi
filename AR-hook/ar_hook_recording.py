"""AR-hook の CSV 列順とファイル書き出し。"""

import csv
from datetime import datetime, timedelta, timezone


def csv_header(motive_rigid_body_ids):
    return [
        'Time_s',
        'GPS_Drone_X_m', 'GPS_Drone_Y_m', 'GPS_Drone_Z_m',
        'Target_Drone_X_m', 'Target_Drone_Y_m', 'Target_Drone_Z_m',
        'Est_Cargo_X_m', 'Est_Cargo_Y_m', 'Est_Cargo_Z_m',
        'Cargo_Detected', 'ID1_Detected',
        'ID1_to_Cargo_DX_m', 'ID1_to_Cargo_DY_m', 'ID1_to_Cargo_DZ_m',
        'Cargo_Center_Pixel_Dev_X_px', 'Cargo_Center_Pixel_Dev_Y_px',
        # ✅ Motive ID1センサ（ドローン真値）
        'Motive_Drone_X_m', 'Motive_Drone_Y_m', 'Motive_Drone_Z_m',
        'Motive_Cargo_X_m', 'Motive_Cargo_Y_m', 'Motive_Cargo_Z_m',
        'Motive_Rel_X_m', 'Motive_Rel_Y_m', 'Motive_Rel_Z_m',
        'Motive_Roll_rad', 'Motive_Pitch_rad', 'Motive_Yaw_rad',
        # ✅ カメラ Motive センサ（カメラ rigid body）
        'Motive_Camera_X_m', 'Motive_Camera_Y_m', 'Motive_Camera_Z_m',
        'Motive_Camera_Received',
        'Motive_Camera_QX', 'Motive_Camera_QY',
        'Motive_Camera_QZ', 'Motive_Camera_QW',
        'Motive_Camera_Pose_Time_s',
        'Motive_Camera_R00', 'Motive_Camera_R01', 'Motive_Camera_R02',
        'Motive_Camera_R10', 'Motive_Camera_R11', 'Motive_Camera_R12',
        'Motive_Camera_R20', 'Motive_Camera_R21', 'Motive_Camera_R22',
        'Coord_Source', 'Camera_Orientation_Source',
        'Pixhawk_Roll_rad', 'Pixhawk_Pitch_rad', 'Pixhawk_Yaw_rad',
        # ✅ カメラ座標系 生データ
        'Cargo_Cam_Raw_X_m', 'Cargo_Cam_Raw_Y_m', 'Cargo_Cam_Raw_Z_m',
        'Hand_Cam_Raw_X_m', 'Hand_Cam_Raw_Y_m', 'Hand_Cam_Raw_Z_m',
        # ✅ カメラ座標系 Motive真値（逆投影）
        'Motive_Cargo_Cam_X_m', 'Motive_Cargo_Cam_Y_m', 'Motive_Cargo_Cam_Z_m',
        'Motive_Hand_Cam_X_m', 'Motive_Hand_Cam_Y_m', 'Motive_Hand_Cam_Z_m',
        # ✅ AR ID1マーカー姿勢（rvecから算出したRoll/Pitch/Yaw）
        'AR_Hand_Roll_Cam_rad', 'AR_Hand_Pitch_Cam_rad', 'AR_Hand_Yaw_Cam_rad',
        'AR_Hand_Roll_W_NED_rad', 'AR_Hand_Pitch_W_NED_rad', 'AR_Hand_Yaw_W_NED_rad',
        'Motive_Attitude_Received',
        *[
            column
            for rigid_body_id in motive_rigid_body_ids
            for column in (
                f'Motive_RB{rigid_body_id}_QX',
                f'Motive_RB{rigid_body_id}_QY',
                f'Motive_RB{rigid_body_id}_QZ',
                f'Motive_RB{rigid_body_id}_QW',
                f'Motive_RB{rigid_body_id}_Roll_NED_rad',
                f'Motive_RB{rigid_body_id}_Pitch_NED_rad',
                f'Motive_RB{rigid_body_id}_Yaw_NED_rad',
                f'Motive_RB{rigid_body_id}_Attitude_Received',
            )
        ],
        *[
            column
            for rigid_body_id in motive_rigid_body_ids
            for column in (
                f'Motive_RB{rigid_body_id}_X_NED_m',
                f'Motive_RB{rigid_body_id}_Y_NED_m',
                f'Motive_RB{rigid_body_id}_Z_NED_m',
                f'Motive_RB{rigid_body_id}_Pose_QX',
                f'Motive_RB{rigid_body_id}_Pose_QY',
                f'Motive_RB{rigid_body_id}_Pose_QZ',
                f'Motive_RB{rigid_body_id}_Pose_QW',
                f'Motive_RB{rigid_body_id}_Pose_Time_s',
                f'Motive_RB{rigid_body_id}_Pose_Received',
            )
        ],
        *[
            column
            for name in ("Hand", "Cargo")
            for column in (
                f'AR_{name}_X_NED_m',
                f'AR_{name}_Y_NED_m',
                f'AR_{name}_Z_NED_m',
                f'AR_{name}_QX_NED',
                f'AR_{name}_QY_NED',
                f'AR_{name}_QZ_NED',
                f'AR_{name}_QW_NED',
                f'AR_{name}_Pose_Time_s',
                f'AR_{name}_Camera_Pose_Time_s',
                f'AR_{name}_Pose_Received',
            )
        ],
        *[
            column
            for name in ("Hand", "Cargo")
            for column in (
                f'AR_{name}_PreOffset_X_NED_m',
                f'AR_{name}_PreOffset_Y_NED_m',
                f'AR_{name}_PreOffset_Z_NED_m',
                f'AR_{name}_PreOffset_QX_NED',
                f'AR_{name}_PreOffset_QY_NED',
                f'AR_{name}_PreOffset_QZ_NED',
                f'AR_{name}_PreOffset_QW_NED',
            )
        ],
        # ✅ 新規追加：MAVLink ATTITUDE の鮮度（既存列は変更しない）
        # Attitude_Age_ms は未受信時 nan、Attitude_Stale は古い/未受信なら 1。
        # motive モードで Motive 姿勢を受信できている場合は参考情報。
        'Attitude_Age_ms',
        'Attitude_Stale',
        # ✅ 新規追加：目標のクランプ・レート制限の作動状況（末尾に追加）
        'Target_Desired_X_m', 'Target_Desired_Y_m', 'Target_Desired_Z_m',
        'Target_Limit_Rate_Active',
        'Target_Limit_XY_Clamp_Active',
        'Target_Limit_Z_Clamp_Up', 'Target_Limit_Z_Clamp_Down',
        'Target_Limit_Invalid',
        'Target_Hold_Active', 'Target_Hold_Elapsed_s',
        'Target_Lost_Decay_Active',
        'Target_Update_Source',
        # ✅ 新規追加：離陸後の自動移動（末尾に追加。既存列は変更しない）
        'Auto_Start_Phase',
        'Auto_Start_Elapsed_s',
        'Auto_Start_Dist_m',
        # ✅ 新規追加：main統合分（Pixhawk ATTITUDE 受信メタデータ・オフセット適用前 AR NED 位置）
        'Pixhawk_Attitude_Time_s',
        'Pixhawk_Attitude_Received',
        *[
            f'AR_{name}_NoOffset_{axis}_NED_m'
            for name in ("Hand", "Cargo")
            for axis in ("X", "Y", "Z")
        ],
    ]


def build_csv_row(
    *, timestamp, positions, tracking, motive_motion, motive_camera,
    coordinate_sources, pixhawk_attitude, camera_measurements,
    motive_attitude_available, marker_poses, attitude_freshness,
    target_limits, auto_start,
    pixhawk_attitude_meta=(float('nan'), False),
    ar_no_offset_positions=(float('nan'),) * 6,
):
    """取得済みの状態を csv_header() と同じ順序で 1 行にまとめる。"""
    gps, target, cargo = positions
    cargo_detected, hand_detected, *tracking_measurements = tracking
    camera_position, camera_received, camera_quaternion, camera_time, camera_rotation = motive_camera
    attitude_age_ms, attitude_stale = attitude_freshness
    pixhawk_attitude_time_s, pixhawk_attitude_received = pixhawk_attitude_meta
    return [
        timestamp,
        gps["x"], gps["y"], gps["z"],
        target["x"], target["y"], target["z"],
        cargo["x"], cargo["y"], cargo["z"],
        int(bool(cargo_detected)), int(bool(hand_detected)),
        *tracking_measurements,
        *motive_motion,
        *camera_position, int(bool(camera_received)),
        *camera_quaternion, camera_time, *camera_rotation,
        *coordinate_sources,
        *pixhawk_attitude,
        *(value for measurement in camera_measurements for value in measurement[:3]),
        int(bool(motive_attitude_available)),
        *(value for pose in marker_poses for value in pose),
        attitude_age_ms, int(bool(attitude_stale)),
        *target_limits["desired"],
        int(bool(target_limits["rate_active"])),
        int(bool(target_limits["xy_clamp_active"])),
        int(bool(target_limits["z_clamp_up_active"])),
        int(bool(target_limits["z_clamp_down_active"])),
        int(bool(target_limits["invalid"])),
        int(bool(target_limits["hold_active"])),
        target_limits["hold_elapsed_s"],
        int(bool(target_limits["decay_active"])),
        target_limits["source"],
        *auto_start,
        pixhawk_attitude_time_s,
        int(bool(pixhawk_attitude_received)),
        *ar_no_offset_positions,
    ]


def write_recording(
    csv_dir,
    data_records,
    motive_rigid_body_ids,
    *,
    include_microseconds=False,
    exclusive=False,
):
    if not data_records:
        print("⚠ 記録なし")
        return
    fmt = "%Y%m%d_%H%M%S_%f" if include_microseconds else "%Y%m%d_%H%M%S"
    now = datetime.now(timezone(timedelta(hours=9))).strftime(fmt)
    path = csv_dir / f"{now}_1.csv"
    mode = "x" if exclusive else "w"
    with path.open(mode, newline="") as file:
        writer = csv.writer(file)
        writer.writerow(csv_header(motive_rigid_body_ids))
        writer.writerows(data_records)
    print(f"\n✓ CSV保存完了: {path} ({len(data_records)} 行)")
