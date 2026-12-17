#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""カメラ無し検証モード（--no-camera / AR_HOOK_NO_CAMERA=1）の回帰テスト。

対象（AR-hook1.py、コミット 0856636 で追加された仕様。revert しません）:
  * モジュールレベル: NO_CAMERA_ENV_VAR / NO_CAMERA_ENABLED / NO_CAMERA_SOURCE
  * CLI: build_arg_parser() の --no-camera（store_true、既定 False）
  * main() がカメラ無しモード（--no-camera または AR_HOOK_NO_CAMERA）のとき
      - カメラ映像の対話（1:本体画面 2:なし 3:SSH先のブラウザ）を出さない
      - show_camera_window / stream_camera を False に固定する
      - 「ℹ カメラ追従: 無効（...）」を 1 行表示する
      - camera_tracker_loop の代わりに _run_no_camera_wait_loop() を
        メインスレッドで実行する
      - monitor_vehicle / control_loop / record_data / GPS_INPUT は従来どおり
  * 既定（環境変数なし・フラグなし）は従来動作のまま（回帰）
  * CVS の列数・順序が変わらない（test_csv_compat.py と同じ 181 列）

実行:
    cd AR-hook
    python3 -m pytest -q -p no:cacheprovider tests/test_no_camera_mode.py

pymavlink / cv2 / pytz はモックし、実機・カメラ・Motive・SITL は使いません。
共通モック（FakeClock / RecordingComm）は test_failsafe_injection.py、
control_loop のキー注入は test_space_takeoff.py、CSV ヘッダーの取り出しは
test_csv_compat.py から再利用しています。
"""
import contextlib
import importlib.util
import io
import itertools
import os
import sys
import tempfile
import types
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parents[1]
AR_HOOK = HERE / "AR-hook1.py"
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

# pymavlink / cv2 / pytz のモックと仮想時計・通信モックを既存試験から再利用する。
from test_failsafe_injection import (  # noqa: E402
    FakeClock,
    RecordingComm,
    _install_mock_modules,
)
# control_loop へキー入力列を注入するヘルパー（既存のスペースキー離陸テスト）。
from test_space_takeoff import _run_control_loop  # noqa: E402

ENV_KEYS = (
    "AR_HOOK_NO_CAMERA",
    "AR_HOOK_AUTO_TAKEOFF",
    "AR_HOOK_TAKEOFF_ALT_M",
    "AR_HOOK_AUTO_START",
    "AR_HOOK_GPS_INPUT_ENABLE",
    "AR_HOOK_SETPOINT_RESEND_HZ",
    "AR_HOOK_START_LAT",
    "AR_HOOK_START_LON",
    "AR_HOOK_START_HEIGHT_M",
    "AR_HOOK_TARGET_YAW_DEG",
    "AR_HOOK_MASK",
    "ARHOOK_ATTITUDE_STALE_TIMEOUT_MS",
)
_MODULE_COUNTER = itertools.count()

TRUE_VALUES = ("1", "true", "TRUE", "yes", "on", " On ")
FALSE_VALUES = ("0", "false", "NO", "off")
INVALID_VALUES = ("abc", "2", "enabled", "-1")

# main() がカメラ無しモードで表示する 1 行（0856636 の実装そのまま）
NO_CAMERA_FLAG_LINE = (
    "ℹ カメラ追従: 無効（--no-camera。"
    "GUIDED 制御・MAVLink・GPS_INPUT・キーボード操作のみ実行）"
)
NO_CAMERA_ENV_LINE = (
    "ℹ カメラ追従: 無効（AR_HOOK_NO_CAMERA=環境変数 AR_HOOK_NO_CAMERA。"
    "GUIDED 制御・MAVLink・GPS_INPUT・キーボード操作のみ実行）"
)
CAMERA_PROMPT_HEAD = "カメラ映像 1:本体画面 2:なし 3:SSH先のブラウザ"


def _load_module(env=None, clock=None):
    """環境変数を一時的に設定して AR-hook1.py を読み込む（main() は実行しない）。

    既定では本番と同じ（環境変数なし）状態で読み込みます。AR_HOOK_NO_CAMERA に
    不正値を与えたときは import 時評価で sys.exit するため、呼び出し側で
    pytest.raises(SystemExit) を使ってください。
    """
    _install_mock_modules()
    saved_env = {key: os.environ.get(key) for key in ENV_KEYS}
    for key in ENV_KEYS:
        os.environ.pop(key, None)
    for key, value in (env or {}).items():
        os.environ[key] = str(value)
    original_home = Path.__dict__["home"]
    tmp_home = tempfile.mkdtemp(prefix="arhook_no_camera_")
    Path.home = classmethod(lambda cls: Path(tmp_home))
    try:
        name = f"ar_hook1_no_camera_under_test_{next(_MODULE_COUNTER)}"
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


def _call_silently(func, *args, **kwargs):
    with contextlib.redirect_stdout(io.StringIO()):
        return func(*args, **kwargs)


# ───── main() を実機・カメラ・実スレッド無しで動かすための差し替え ─────
class _FakeThread:
    """threading.Thread の差し替え（実スレッドを 1 本も起動しない）。"""

    def __init__(self, target=None, args=(), kwargs=None, daemon=None,
                 name=None):
        self.target = target
        self.args = args
        self.kwargs = kwargs or {}
        self.daemon = daemon
        self.name = name
        self.started = False

    def start(self):
        self.started = True

    def is_alive(self):
        return False

    def join(self, timeout=None):
        return None


class _FakeComm:
    """MavlinkComm の差し替え（シリアル/UDP を開かない）。"""

    def __init__(self):
        self.started = False
        self.stopped = False

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True


class _FakeGpsInputSupplier:
    """GpsInputSupplier の差し替え（送信スレッドを作らない）。"""

    def __init__(self, comm=None, enabled=False):
        self.comm = comm
        self.enabled = bool(enabled)
        self.started = False
        self.stopped = False

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True


class _FakeStreamServer:
    """SSH 映像配信サーバの差し替え（ソケットを開かない）。"""

    def __init__(self):
        self.shutdown_called = False
        self.closed = False

    def shutdown(self):
        self.shutdown_called = True

    def server_close(self):
        self.closed = True


def _sentinel(name):
    """スレッドの target として記録するだけのダミー関数を作る。"""
    def _target(*args, **kwargs):
        return None
    _target.__name__ = name
    return _target


def _started_target_names(state):
    """start() されたスレッドの target 名（main() が起動したスレッドの一覧）。"""
    return [
        getattr(thread.target, "__name__", repr(thread.target))
        for thread in state.threads
        if thread.started
    ]


def _run_main(module, argv=None, camera_choice="2"):
    """main() を 1 回実行し、対話・スレッド・カメラループの記録を返す。

    Args:
        module: _load_module() が返したモジュール。
        argv: main() に渡す引数（None なら引数なし＝従来起動。pytest 自身の
              コマンドライン引数を拾わないよう、明示的に空リストを渡す）。
        camera_choice: カメラ映像の対話に対する回答（既定モードのみ到達）。

    Returns:
        types.SimpleNamespace: 記録（output / prompts / camera_calls など）。
    """
    state = types.SimpleNamespace(
        output="",
        prompts=[],
        camera_prompts=0,
        comm=_FakeComm(),
        gps_supplier=None,
        stream_server=None,
        threads=[],
        camera_calls=[],
        wait_loop_calls=[],
        stream_starts=0,
        set_msg_rate_calls=0,
        stabilize_on_startup_calls=0,
        save_csv_calls=0,
    )

    def fake_input(prompt, timeout=5, default='1'):
        state.prompts.append(prompt)
        if "カメラ映像" in prompt:
            state.camera_prompts += 1
            return camera_choice
        # カメラ向き（姿勢）ソースの対話などは既定値で答える
        return default

    def fake_connect(connection=None, args=None):
        state.connect_args = args
        return state.comm

    def fake_gps_factory(comm, enabled=False):
        supplier = _FakeGpsInputSupplier(comm, enabled)
        state.gps_supplier = supplier
        return supplier

    def fake_set_msg_rate(comm):
        state.set_msg_rate_calls += 1

    def fake_stabilize_on_startup(comm):
        assert comm.started is True, "comm.start() より前に stabilize_on_startup が呼ばれました"
        state.stabilize_on_startup_calls += 1
        return True

    def fake_thread(target=None, args=(), kwargs=None, daemon=None, name=None):
        thread = _FakeThread(target, args, kwargs, daemon, name)
        state.threads.append(thread)
        return thread

    def camera_tracker_recorder(comm, show_window=False, stream_enabled=False, record_enabled=False):
        state.camera_calls.append((comm, show_window, stream_enabled, record_enabled))
        # 実装ではこのループがメインスレッドを占有するため、記録したら終了させる
        module.running = False

    def wait_loop_recorder(comm):
        state.wait_loop_calls.append(True)
        module.running = False

    def fake_stream_server():
        state.stream_starts += 1
        state.stream_server = _FakeStreamServer()
        return state.stream_server

    def fake_save_csv():
        state.save_csv_calls += 1

    monitor_target = _sentinel("monitor_vehicle")
    record_target = _sentinel("record_data")
    control_target = _sentinel("control_loop")
    replacements = {
        "connect_mavlink": fake_connect,
        "set_msg_rate": fake_set_msg_rate,
        "stabilize_on_startup": fake_stabilize_on_startup,
        "GpsInputSupplier": fake_gps_factory,
        "input_with_timeout": fake_input,
        # 実スレッドを作らない（record_data の無限ループ等を走らせない）
        "threading": types.SimpleNamespace(Thread=fake_thread),
        "monitor_vehicle": monitor_target,
        "record_data": record_target,
        "control_loop": control_target,
        "camera_tracker_loop": camera_tracker_recorder,
        "_run_no_camera_wait_loop": wait_loop_recorder,
        "start_camera_stream_server": fake_stream_server,
        "save_csv": fake_save_csv,
    }
    originals = {
        name: getattr(module, name) for name in replacements
    }
    for name, value in replacements.items():
        setattr(module, name, value)
    module.running = True
    buffer = io.StringIO()
    main_argv = [] if argv is None else list(argv)
    try:
        with contextlib.redirect_stdout(buffer):
            module.main(main_argv)
    finally:
        for name, value in originals.items():
            setattr(module, name, value)
    state.output = buffer.getvalue()
    return state


# ───── 1. 既定はカメラ有効（CAMERA_ENABLED_DEFAULT = True）─────
def test_no_camera_is_disabled_by_default():
    module = _load_module()
    assert module.CAMERA_ENABLED_DEFAULT is True
    assert module.NO_CAMERA_ENV_VAR == "AR_HOOK_NO_CAMERA"
    assert module.NO_CAMERA_ENABLED is False
    assert module.NO_CAMERA_SOURCE == "デフォルト"
    args = module.build_arg_parser().parse_args([])
    assert args.no_camera is False
    assert args.camera is False


def test_no_camera_flag_default_is_false_and_help_mentions_env():
    module = _load_module()
    parser = module.build_arg_parser()
    args = parser.parse_args(["--no-camera"])
    assert args.no_camera is True
    # --no-camera は接続引数（--sitl 等）と併用できること
    combined = parser.parse_args(["--no-camera", "--sitl"])
    assert combined.no_camera is True
    assert combined.sitl is True
    help_text = parser.format_help()
    assert "--no-camera" in help_text
    assert "AR_HOOK_NO_CAMERA" in help_text


# ───── 2. 環境変数の解釈（有効 / 無効 / 不正値）─────
@pytest.mark.parametrize("value", TRUE_VALUES)
def test_env_true_values_enable_no_camera(value):
    module = _load_module({"AR_HOOK_NO_CAMERA": value})
    assert module.NO_CAMERA_ENABLED is True, value
    assert module.NO_CAMERA_SOURCE == "環境変数 AR_HOOK_NO_CAMERA"


@pytest.mark.parametrize("value", FALSE_VALUES)
def test_env_false_values_keep_camera_enabled(value):
    module = _load_module({"AR_HOOK_NO_CAMERA": value})
    assert module.NO_CAMERA_ENABLED is False, value
    # 明示指定なので設定ソースは「デフォルト」ではない（値は 0 として解釈済み）
    assert module.NO_CAMERA_SOURCE == "環境変数 AR_HOOK_NO_CAMERA"


def test_env_empty_value_falls_back_to_default():
    module = _load_module({"AR_HOOK_NO_CAMERA": "  "})
    assert module.NO_CAMERA_ENABLED is False
    assert module.NO_CAMERA_SOURCE == "デフォルト"


@pytest.mark.parametrize("value", INVALID_VALUES)
def test_invalid_env_value_exits_at_startup(value):
    """既定の無効を保ったまま、解釈できない値は起動時に停止する（既存と同じ手法）。"""
    with pytest.raises(SystemExit) as excinfo:
        _load_module({"AR_HOOK_NO_CAMERA": value})
    assert "AR_HOOK_NO_CAMERA" in str(excinfo.value.code)


# ───── 3. メインスレッドの待機ループ（camera_tracker_loop の代わり）─────
def test_wait_loop_returns_after_running_becomes_false():
    clock = FakeClock(0.0)
    module = _load_module(clock=clock)
    sleeps = []

    def fake_sleep(seconds):
        sleeps.append(seconds)
        clock.advance(seconds)
        if len(sleeps) >= 3:
            module.running = False

    module.time = types.SimpleNamespace(
        time=clock.time, monotonic=clock.monotonic, sleep=fake_sleep,
    )
    module.running = True
    module._run_no_camera_wait_loop()
    assert module.running is False
    assert sleeps == [pytest.approx(0.1)] * 3, sleeps


def test_wait_loop_does_nothing_when_running_is_already_false():
    clock = FakeClock(0.0)
    module = _load_module(clock=clock)
    sleeps = []
    module.time = types.SimpleNamespace(
        time=clock.time, monotonic=clock.monotonic,
        sleep=lambda seconds: sleeps.append(seconds),
    )
    module.running = False
    module._run_no_camera_wait_loop()
    assert sleeps == [], "running=False でも待機しています"


# ───── 4. main() 経路（カメラ無しモード = 有効時）─────
def test_main_with_flag_skips_camera_prompt_and_uses_wait_loop():
    module = _load_module()
    state = _run_main(module, argv=["--no-camera"])

    # カメラ映像の対話（1:本体画面 2:なし 3:SSH先）は出さない
    assert state.camera_prompts == 0
    assert not any("カメラ映像" in prompt for prompt in state.prompts)
    # 1 行表示
    assert NO_CAMERA_FLAG_LINE in state.output
    # camera_tracker_loop の代わりに _run_no_camera_wait_loop
    assert state.camera_calls == []
    assert len(state.wait_loop_calls) == 1
    # show_camera_window / stream_camera = False（配信サーバを起動しない）
    assert state.stream_starts == 0
    # 従来どおり動くもの
    started = _started_target_names(state)
    assert "monitor_vehicle" in started, started
    assert "record_data" in started, started
    assert "control_loop" in started, started
    assert state.set_msg_rate_calls == 1
    assert state.comm.started is True and state.comm.stopped is True
    assert state.gps_supplier is not None
    assert state.gps_supplier.started is True
    assert state.gps_supplier.stopped is True
    assert state.save_csv_calls == 1
    assert module.running is False


def test_main_with_env_enables_no_camera_mode_and_reports_source():
    module = _load_module({"AR_HOOK_NO_CAMERA": "1"})
    state = _run_main(module)

    assert state.camera_prompts == 0
    assert NO_CAMERA_ENV_LINE in state.output
    assert state.camera_calls == []
    assert len(state.wait_loop_calls) == 1
    assert "control_loop" in _started_target_names(state)


def test_main_flag_enables_no_camera_even_if_env_is_zero():
    module = _load_module({"AR_HOOK_NO_CAMERA": "0"})
    state = _run_main(module, argv=["--no-camera"])

    assert state.camera_prompts == 0
    # フラグが優先されるので、表示も --no-camera 由来になる
    assert NO_CAMERA_FLAG_LINE in state.output
    assert len(state.wait_loop_calls) == 1
    assert state.camera_calls == []


def test_main_default_runs_camera_prompt_and_tracker():
    """既定（CAMERA_ENABLED_DEFAULT=True）では引数なしでカメラ映像プロンプトと追従ループを通る。"""
    module = _load_module()
    state = _run_main(module, camera_choice="2")

    assert state.camera_prompts == 1
    assert "ℹ カメラ追従: 無効" not in state.output
    assert len(state.camera_calls) == 1
    assert state.wait_loop_calls == []
    assert state.stream_starts == 0


def test_main_camera_flag_enables_camera_loop():
    """--camera 指定時は既定がカメラ無しでもカメラ映像プロンプトと camera_tracker_loop を通る。"""
    module = _load_module()
    state = _run_main(module, argv=["--camera"], camera_choice="2")

    assert state.camera_prompts == 1
    assert len(state.camera_calls) == 1
    assert state.wait_loop_calls == []


# ───── 5. カメラ有効時の回帰テスト（AR_HOOK_NO_CAMERA=0）─────
@pytest.mark.parametrize(
    "choice, expected_window, expected_stream, expected_record",
    [("1", True, False, False), ("2", False, False, False),
     ("3", False, True, False), ("4", False, False, True)],
)
def test_main_default_keeps_camera_prompt_and_tracker(
        choice, expected_window, expected_stream, expected_record):
    module = _load_module({"AR_HOOK_NO_CAMERA": "0"})
    state = _run_main(module, camera_choice=choice)

    # 従来どおり「カメラ映像 1:本体画面 2:なし 3:SSH先のブラウザ」を出す
    assert state.camera_prompts == 1
    assert any(
        CAMERA_PROMPT_HEAD in prompt for prompt in state.prompts
    ), state.prompts
    # 有効化の 1 行は出さない
    assert "ℹ カメラ追従: 無効" not in state.output
    # camera_tracker_loop が show_camera_window / stream_camera 付きで呼ばれる
    assert len(state.camera_calls) == 1, state.camera_calls
    comm, show_window, stream_enabled, record_enabled = state.camera_calls[0]
    assert comm is state.comm
    assert show_window is expected_window
    assert stream_enabled is expected_stream
    assert record_enabled is expected_record
    assert state.wait_loop_calls == []
    assert state.stream_starts == (1 if expected_stream else 0)
    if expected_stream:
        assert state.stream_server is not None
        assert state.stream_server.shutdown_called is True
        assert state.stream_server.closed is True
    # 既定モードでも monitor_vehicle / record_data / control_loop は従来どおり
    started = _started_target_names(state)
    assert "monitor_vehicle" in started, started
    assert "record_data" in started, started
    assert "control_loop" in started, started


# ───── 6. カメラ無しモードで cv2 / ArUco を初期化しない ─────
class _CallableAttribute:
    """スパイが返す「触られた属性」（呼び出し・連鎖アクセスを記録だけする）。"""

    def __init__(self, log, name):
        self._log = log
        self.name = name

    def __call__(self, *args, **kwargs):
        return _CallableAttribute(self._log, self.name + "()")

    def __getattr__(self, attribute):
        if attribute.startswith("__"):
            raise AttributeError(attribute)
        return _CallableAttribute(self._log, f"{self.name}.{attribute}")


class _AttributeSpy:
    """属性アクセスを記録するオブジェクト（cv2 / aruco の差し替え）。"""

    def __init__(self, name, log):
        self._log = log
        self._name = name

    def __getattr__(self, attribute):
        if attribute.startswith("__"):
            raise AttributeError(attribute)
        entry = f"{self._name}.{attribute}"
        self._log.append(entry)
        return _CallableAttribute(self._log, entry)


class _Cv2Spy(_AttributeSpy):
    """cv2 の差し替え（どの属性に触ったかを access_log に残す）。"""

    def __init__(self):
        log = []
        super().__init__("cv2", log)
        self.access_log = log
        self.aruco = _AttributeSpy("aruco", log)
        self.__version__ = "spy"


CAMERA_INIT_NAMES = (
    "VideoCapture",
    "VideoWriter",
    "solvePnP",
    "Rodrigues",
    "projectPoints",
    "drawFrameAxes",
    "DetectorParameters",
    "ArucoDetector",
    "detectMarkers",
)


def test_no_camera_mode_does_not_touch_cv2_or_aruco():
    """camera_tracker_loop を呼ばないので、cv2 / ArUco の初期化も走らない。"""
    module = _load_module()
    spy = _Cv2Spy()
    original_cv2, original_aruco = module.cv2, module.aruco
    module.cv2, module.aruco = spy, spy.aruco
    try:
        # 自己確認: スパイが「触った」ことを検出できる（この記録は捨てる）
        spy.VideoCapture(0)
        spy.aruco.DetectorParameters()
        assert "cv2.VideoCapture" in spy.access_log
        assert "aruco.DetectorParameters" in spy.access_log
        spy.access_log.clear()
        state = _run_main(module, argv=["--no-camera"])
    finally:
        module.cv2, module.aruco = original_cv2, original_aruco

    assert len(state.wait_loop_calls) == 1
    assert state.camera_calls == []
    assert spy.access_log == [], (
        f"カメラ無しモードで cv2 / ArUco を触っています: {spy.access_log}"
    )
    for name in CAMERA_INIT_NAMES:
        assert not any(name in entry for entry in spy.access_log), name


def test_default_mode_still_reaches_the_camera_loop():
    """対照実験: AR_HOOK_NO_CAMERA=0 で camera_tracker_loop（カメラ初期化の入口）を通る。"""
    module = _load_module({"AR_HOOK_NO_CAMERA": "0"})
    state = _run_main(module, camera_choice="2")
    assert len(state.camera_calls) == 1
    assert state.wait_loop_calls == []


# ───── 7. CSV の列数・順序は変わらない ─────
def test_csv_columns_are_unchanged_in_no_camera_mode(tmp_path):
    import csv

    import test_csv_compat

    clock = FakeClock(0.0)
    module = _load_module({"AR_HOOK_NO_CAMERA": "1"}, clock=clock)
    module.running = True
    real_sleep = clock.sleep

    def _stop_after_one_sleep(seconds):
        real_sleep(seconds)
        module.running = False

    # record_data() を 1 行だけ動かす（カメラ無しでも記録は従来どおり）
    clock.sleep = _stop_after_one_sleep
    _call_silently(module.record_data)
    clock.sleep = real_sleep
    assert len(module.data_records) == 1, len(module.data_records)

    module.CSV_DIR = Path(tmp_path)
    _call_silently(module.save_csv)
    files = sorted(Path(tmp_path).glob("*_1.csv"))
    assert len(files) == 1, files
    with files[0].open(newline="", encoding="utf-8") as csv_file:
        rows = list(csv.reader(csv_file))

    expected_header = test_csv_compat.ar_hook_header()
    assert len(expected_header) == 181
    assert rows[0] == expected_header, "CSV の列・順序が変わっています"
    assert len(rows) == 2, rows
    assert len(rows[1]) == len(expected_header)
    # カメラ無しモード用の列は追加しない（列の追加・削除・改名は禁止）
    for column in expected_header:
        assert "no_camera" not in column.lower(), column
    # カメラ系の既存列はそのまま残っている（値は未検出のまま）
    for column in (
        "Time_s",
        "Cargo_Detected",
        "Camera_Orientation_Source",
        "Target_Drone_X_m",
    ):
        assert column in rows[0], column


# ───── 8. カメラ無しモードでもキーボード操作・setpoint 送信は動く ─────
def test_no_camera_mode_keeps_keyboard_setpoint_path():
    clock = FakeClock(0.0)
    module = _load_module({"AR_HOOK_NO_CAMERA": "1"}, clock=clock)
    module.running = True
    module.guided_mode_active = True
    module.initial_target_set = False      # 離陸前の u/m/h/l を許可する条件
    with module.io_lock:
        module.gps_origin.update(x=0.0, y=0.0, z=9.0)
    comm = RecordingComm(clock)
    output = _run_control_loop(module, comm, ["u"])
    assert len(comm.setpoints) == 1, comm.setpoints
    assert "KEY: u South (-N)" in output
