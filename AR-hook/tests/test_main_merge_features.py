#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""main 統合で追加・統合した機能のユニットテスト（ハードウェア不要）.

対象:
  * AR_HOOK_MANUAL_RECORDING=0（既定）の常時記録 vs =1 の r/s 手動開始・停止
  * format_yaw_debug_line() と monitor_vehicle() の Pixhawk ATTITUDE 受信メタデータ
  * CSV 181 列目までの NoOffset / Pixhawk_Attitude_* 出力
  * _camera_pose_at_frame_time() の 4 要素戻り値と camera_to_world_xyz_motive() の互換
"""
import contextlib
import importlib.util
import io
import itertools
import math
import os
import sys
import tempfile
import types
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parents[1]
AR_HOOK = HERE / "AR-hook1.py"
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from ar_hook_recording import csv_header  # noqa: E402
from test_failsafe_injection import (  # noqa: E402
    FakeClock,
    RecordingComm,
    _install_mock_modules,
)
from test_space_takeoff import _run_control_loop  # noqa: E402

_MODULE_COUNTER = itertools.count()
_ENV_KEYS = (
    "AR_HOOK_MANUAL_RECORDING",
    "AR_HOOK_NO_CAMERA",
    "AR_HOOK_AUTO_TAKEOFF",
    "AR_HOOK_GPS_INPUT_ENABLE",
)


def _load_module(env=None, clock=None):
    _install_mock_modules()
    saved_env = {key: os.environ.get(key) for key in _ENV_KEYS}
    for key in _ENV_KEYS:
        os.environ.pop(key, None)
    for key, value in (env or {}).items():
        os.environ[key] = str(value)
    original_home = Path.__dict__["home"]
    tmp_home = tempfile.mkdtemp(prefix="arhook_merge_test_")
    Path.home = classmethod(lambda cls: Path(tmp_home))
    try:
        name = f"ar_hook1_merge_under_test_{next(_MODULE_COUNTER)}"
        spec = importlib.util.spec_from_file_location(name, AR_HOOK)
        module = importlib.util.module_from_spec(spec)
        with contextlib.redirect_stdout(io.StringIO()):
            spec.loader.exec_module(module)
    finally:
        Path.home = original_home
        for key, value in saved_env.items():
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value
    module.running = True
    if clock is not None:
        module.time = clock
    return module


def _run_record_once(module, clock):
    real_sleep = clock.sleep

    def stop_after_one(seconds):
        real_sleep(seconds)
        module.running = False

    clock.sleep = stop_after_one
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            module.record_data()
    finally:
        clock.sleep = real_sleep


def test_manual_recording_disabled_by_default_records_immediately():
    clock = FakeClock(10.0)
    module = _load_module({}, clock=clock)
    assert module.MANUAL_RECORDING_ENABLED is False
    module.data_records.clear()
    _run_record_once(module, clock)
    assert len(module.data_records) == 1
    assert len(module.data_records[0]) == 181


def test_manual_recording_waits_for_start_and_saves_on_stop(tmp_path):
    clock = FakeClock(20.0)
    module = _load_module({"AR_HOOK_MANUAL_RECORDING": "1"}, clock=clock)
    assert module.MANUAL_RECORDING_ENABLED is True
    module.CSV_DIR = tmp_path
    module.data_records.clear()

    # start_recording() 前は記録されない
    _run_record_once(module, clock)
    assert module.data_records == []

    # 開始後は記録され、stop_recording() でファイル保存・クリアされる
    module.running = True
    with contextlib.redirect_stdout(io.StringIO()):
        module.start_recording()
    _run_record_once(module, clock)
    assert len(module.data_records) == 1

    with contextlib.redirect_stdout(io.StringIO()):
        module.stop_recording()
    assert module.data_records == []
    files = list(tmp_path.glob("*_1.csv"))
    assert len(files) == 1


def test_manual_recording_r_and_s_keys_in_control_loop(tmp_path):
    clock = FakeClock(30.0)
    module = _load_module({"AR_HOOK_MANUAL_RECORDING": "1"}, clock=clock)
    module.CSV_DIR = tmp_path
    comm = RecordingComm(clock)
    output = _run_control_loop(module, comm, ["r", "s"])
    assert "CSV待機中" in output
    assert "CSV記録を開始しました" in output


def test_format_yaw_debug_line_states():
    module = _load_module()
    line_unreceived = module.format_yaw_debug_line(0.0, False, {})
    assert "N/A (ATTITUDE未受信)" in line_unreceived

    motive_attitudes = {
        1: ([0.0, 0.0, math.radians(45.0)], [0.0, 0.0, 0.0, 1.0], True),
        2: ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0], False),
    }
    line_ok = module.format_yaw_debug_line(math.radians(90.0), True, motive_attitudes)
    assert "Pixhawk ATTITUDE yaw= +90.00deg" in line_ok
    assert "RB1 NEDyaw= +45.00deg" in line_ok
    assert "RB2=N/A" in line_ok

    # クォータニオン norm=0 のときも落ちずに (再計算不能) を返す
    bad_motive = {1: ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0], True)}
    line_bad = module.format_yaw_debug_line(0.0, True, bad_motive)
    assert "(再計算不能)" in line_bad


def test_csv_row_records_pixhawk_meta_and_no_offset_positions():
    clock = FakeClock(1234.5)
    module = _load_module({}, clock=clock)
    module.data_records.clear()
    with module.io_lock:
        module.pixhawk_attitude_time_s = 1234.0
        module.pixhawk_attitude_received = True
        module.ar_marker_pose_log["hand"]["no_offset_position_ned"] = [1.1, 2.2, -3.3]
        module.ar_marker_pose_log["cargo"]["no_offset_position_ned"] = [4.4, 5.5, -6.6]

    _run_record_once(module, clock)
    header = csv_header(module.MOTIVE_RIGID_BODY_IDS)
    row = module.data_records[0]
    assert len(row) == len(header) == 181
    assert row[header.index("Pixhawk_Attitude_Time_s")] == 1234.0
    assert row[header.index("Pixhawk_Attitude_Received")] == 1
    assert row[header.index("AR_Hand_NoOffset_X_NED_m"):header.index("AR_Cargo_NoOffset_Z_NED_m") + 1] == [
        1.1, 2.2, -3.3, 4.4, 5.5, -6.6,
    ]


def test_camera_pose_returns_4_tuple_and_camera_to_world_accepts_it():
    module = _load_module()
    with module.io_lock:
        module.motive_rigid_body_pose_history[module.CAMERA_RIGID_BODY_ID] = [
            (100.0, (1.0, 2.0, -3.0), (0.0, 0.0, 0.0, 1.0)),
            (100.05, (1.0, 2.0, -3.0), (0.0, 0.0, 0.0, 1.0)),
        ]
    pose = module._camera_pose_at_frame_time(100.02)
    assert pose is not None
    assert len(pose) == 4
    rot, pos, ts, raw_pos = pose
    assert np.allclose(raw_pos, [1.0, 2.0, -3.0])
    world = module.camera_to_world_xyz_motive(np.array([0.0, 0.0, 0.0]), camera_pose=pose)
    assert world is not None
    assert len(world) == 3
