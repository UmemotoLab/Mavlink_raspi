"""Focused test for RTK/setup_RTK_V2.py と RTK/setup_RTK_V3.py (no hardware needed).

2 バージョンを同一テストで検証する:
- V2 = 前回実機で動作した安定版（157項目）
- V3 = V2 を基点に PID / Observer ゲインを変更したベータ版（158項目）

Complete profile: 157 items with key set identical to
EKF/setup_EKF_Observer5.py; value diff limited to 11 items
(9 GPS/CAN/compass/yaw items + 2 PSC gains) — これは V2 の契約。
V3 は PID/Observer 値が変わるため、値の一致は V2 のみで検証する。
Checks against RTK/archive/setup_RTK_V1.py (DroneCAN + 外付コンパス2方位の正典)
and /home/taki/Downloads/Full-Params_ekf_V2.param:
1. Key sets match Observer5 (157); diff limited to 11 declared items.
2. RTK profile values: GPS1_TYPE 9 / GPS2_TYPE 0 / CAN1 / 注入127,
   SERIAL1_BAUD 1000000 (both profiles), YAW1 + USE0/USE2=1/LEARN0.
3. Safety trio maintained: GPS_AUTO_CONFIG=0, GPS_SAVE_CFG=0, GPS1_GNSS_MODE=0.
   Canon values asserted: GPS1_TYPE=9 (DroneCAN), GPS1_CAN_NODEID=125,
   GPS_AUTO_SWITCH=0, CAN_P1_DRIVER=1, CAN_D1_PROTOCOL=1,
   GPS_DRV_OPTIONS=0, GPS_INJECT_TO=127.
4. No CFG_* param is written (never write CFG to the F9P).
5. No gcs/rtk_tools entity is imported or directly called.
6. rtcm_injector.py lives in RTK/archive/ (not in RTK/).
7. setup_RTK_V1.py is untouched (still archived, still DGNSSMODE-era content).
8. verify_all_cached() judges missing items without per-item waiting.
9. No MAV_CMD_PREFLIGHT_STORAGE explicit-save command remains.
10. No misleading EEPROM-saved/persisted success message remains.
11. No-flag run writes (WRITE_MODE = not args.check); --check is the only
    read-only mode, and no interactive USB prompt remains.
12. Default write is diff-only: only params differing from the live cache are
    written; --write-all writes all 157; --only/--skip narrow the target set.
   HARDWARE_PENDING (GPS1_CAN_NODEID, live 124) is skipped unless explicitly
   requested.
13. Armed guard: HEARTBEAT base_mode is checked before writing; abort unless
    --force.
14. 2026-10-17付の実機確認TODOが残っている。
15. Connection baud follows the profile: the /dev/ttyAMA0 (TELEM1) path derives
    its baud from params_to_set['SERIAL1_BAUD'], and no literal baud is left in
    the connection block.
16. UART connection stops mavlink-bridge for the duration of the run and
    restores it on exit (atexit / SIGINT / SIGTERM); --no-stop-bridge disables.
    Param values are untouched by this mechanism.
"""
import ast
import os
import re
import subprocess
import sys
import tempfile
import time

REPO = os.path.dirname(os.path.abspath(__file__))
RTK_V2 = os.path.join(REPO, "archive", "setup_RTK_V2.py")
RTK_V3 = os.path.join(REPO, "archive", "setup_RTK_V3.py")
# モジュール変数。両バージョンを同一テストで回すため with_rtk() で差し替える。
RTKV2 = RTK_V2
OBS5 = os.path.join(REPO, "..", "EKF", "setup_EKF_Observer5.py")
V2 = "/home/taki/Downloads/Full-Params_ekf_V2.param"


def with_rtk(path, fn):
    """RTKV2 を path に差し替えて fn() を実行する（テストを V2/V3 両対応にする）。"""
    global RTKV2
    prev = RTKV2
    RTKV2 = path
    try:
        return fn()
    finally:
        RTKV2 = prev


def load_params(path):
    src = open(path, encoding="utf-8").read()
    tree = ast.parse(src)
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", "") == "params_to_set":
            return ast.literal_eval(node.value)
    raise AssertionError(f"params_to_set not found in {path}")


def load_v2():
    out = {}
    with open(V2, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line and "," in line:
                k, v = line.split(",", 1)
                out[k.strip()] = v.strip()
    return out


def load_verify_fns():
    """Exec only the pure verify helpers (no MAVLink connection)."""
    src = open(RTKV2, encoding="utf-8").read()
    m = re.search(r"(def close_enough.*?)(?=\n\n\n# ===+)", src, re.S)
    assert m, "verify helpers not found"
    ns = {"time": time}
    exec(m.group(1), ns)
    return ns["verify_all_cached"]


def load_resolve_connection():
    """Exec only resolve_connection (no MAVLink connection)."""
    src = open(RTKV2, encoding="utf-8").read()
    m = re.search(r"(def resolve_connection\(.*?)\n\n\n", src, re.S)
    assert m, "resolve_connection not found"
    mdef = re.search(r'DEFAULT_UART_DEVICE = "([^"]+)"', src)
    ns = {"os": os, "DEFAULT_UART_DEVICE": mdef.group(1) if mdef else "/dev/ttyAMA0"}
    exec(m.group(1), ns)
    return ns["resolve_connection"]


def load_bridge_helpers():
    """Exec only the bridge port-holder helper (no MAVLink connection)."""
    src = open(RTKV2, encoding="utf-8").read()
    m = re.search(r"(def find_port_holders.*?)(?=\n\n\n# ===+)", src, re.S)
    assert m, "bridge helpers not found"
    ns = {"os": os, "time": time}
    exec(m.group(1), ns)
    return ns["find_port_holders"]


def load_target_fns():
    """Exec only the pure write-target helpers (no MAVLink connection)."""
    src = open(RTKV2, encoding="utf-8").read()
    m = re.search(r"(def close_enough.*?)(?=\n\n\n# ===+)", src, re.S)
    assert m, "write-target helpers not found"
    ns = {"time": time}
    exec(m.group(1), ns)
    return ns["select_write_targets"], ns["parse_param_list"]


# Complete profile: identical key sets, diff limited to 11 items
# (9 GPS/CAN/compass/yaw items + 2 PSC gains tuned differently for Observer).
EXPECTED_DIFF = {"GPS1_TYPE", "GPS1_CAN_NODEID", "GPS_INJECT_TO",
                 "CAN_P1_DRIVER", "CAN_D1_PROTOCOL", "COMPASS_USE",
                 "COMPASS_USE2", "COMPASS_LEARN", "EK3_SRC1_YAW",
                 "PSC_NE_POS_P", "PSC_D_VEL_D"}


def test_keys_match_observer5_and_diff_limited():
    base = load_params(OBS5)
    v2 = load_params(RTKV2)
    assert len(base) == 157, f"Observer5 changed? {len(base)}"
    assert len(v2) == 157, f"RTK V2 changed? {len(v2)}"
    assert set(base) == set(v2), (
        f"key set mismatch: only obs={sorted(set(base) - set(v2))} "
        f"only rtk={sorted(set(v2) - set(base))}")
    diff = sorted(n for n in base if v2[n][:2] != base[n][:2])
    assert diff == sorted(EXPECTED_DIFF), f"value diff not limited to 11: {diff}"


def test_rtk_profile_values():
    params = load_params(RTKV2)
    assert params["GPS1_TYPE"][:2] == (9, "AP_Int8"), params["GPS1_TYPE"]
    assert params["GPS2_TYPE"][:2] == (0, "AP_Int8"), params["GPS2_TYPE"]
    assert params["CAN_P1_DRIVER"][:2] == (1, "AP_Int8"), params["CAN_P1_DRIVER"]
    assert params["CAN_D1_PROTOCOL"][:2] == (1, "AP_Int8"), params["CAN_D1_PROTOCOL"]
    assert params["GPS_INJECT_TO"][:2] == (127, "AP_Int8"), params["GPS_INJECT_TO"]
    assert params["SERIAL1_BAUD"][:2] == (1000000, "AP_Int32"), params["SERIAL1_BAUD"]
    assert params["EK3_SRC1_YAW"][:2] == (1, "AP_Int8"), params["EK3_SRC1_YAW"]
    assert params["COMPASS_USE"][:2] == (0, "AP_Int8"), params["COMPASS_USE"]
    assert params["COMPASS_USE2"][:2] == (1, "AP_Int8"), params["COMPASS_USE2"]
    assert params["COMPASS_LEARN"][:2] == (0, "AP_Int8"), params["COMPASS_LEARN"]


def test_uart_baud_follows_serial1_baud():
    params = load_params(RTKV2)
    src = open(RTKV2, encoding="utf-8").read()
    assert "UART_BAUD = int(params_to_set['SERIAL1_BAUD'][0])" in src, \
        "接続baudが設定辞書のSERIAL1_BAUDから導出されていない"
    block = src[src.index("def resolve_connection"):src.index("master.wait_heartbeat(")]
    assert "1000000" not in block, "接続ブロックにbaudのハードコードが残っている"
    resolve = load_resolve_connection()
    uart_baud = params["SERIAL1_BAUD"][0]
    # auto は USB シリアルがあれば USB（--baud-usb）、無ければ TELEM1（SERIAL1_BAUD）
    assert resolve("auto", 115200, uart_baud,
                   exists=lambda p: p == "/dev/ttyACM0") == ("/dev/ttyACM0", 115200, False)
    assert resolve("auto", 115200, uart_baud, exists=lambda p: False) == ("/dev/ttyAMA0", 1000000, True)
    # --uart / --usb の明示指定
    assert resolve("uart", 115200, uart_baud) == ("/dev/ttyAMA0", 1000000, True)
    assert resolve("usb", 115200, uart_baud,
                   exists=lambda p: p == "/dev/ttyACM0") == ("/dev/ttyACM0", 115200, False)
    try:
        resolve("usb", 115200, uart_baud, exists=lambda p: False)
    except SystemExit as e:
        assert "--device uart" in str(e)
    else:
        raise AssertionError("USB 不在時は --usb をエラーにする")
    assert resolve("/dev/ttyACM0", 115200, uart_baud) == ("/dev/ttyACM0", 115200, False)
    assert resolve("/dev/ttyAMA0", 115200, uart_baud) == ("/dev/ttyAMA0", 1000000, True)


V1P = os.path.join(REPO, "archive", "setup_RTK_V1.py")


def load_v1_params():
    return load_params(V1P)


def test_rtk_trio_and_v2_match():
    params = load_params(RTKV2)
    if not os.path.isfile(V2):
        print(f"  SKIP: external reference not found: {V2}")
        return
    v2f = load_v2()
    assert params["GPS_AUTO_CONFIG"][0] == 0
    assert params["GPS_SAVE_CFG"][0] == 0
    assert params["GPS1_GNSS_MODE"][0] == 0
    assert params["GPS_INJECT_TO"][0] == 127
    for name in ("GPS_AUTO_CONFIG", "GPS1_GNSS_MODE", "GPS_INJECT_TO"):
        assert name in v2f, f"{name} not in V2 file"
        assert abs(float(params[name][0]) - float(v2f[name])) < 1e-6, (name, params[name][0], v2f[name])
    # GPS_SAVE_CFG intentionally differs from the file (2) toward the safe side (0).
    assert v2f["GPS_SAVE_CFG"] == "2", v2f["GPS_SAVE_CFG"]


def test_canon_matches_v1_dronecan():
    """RTK接続の正典 (V1) と突合: DroneCAN構成と外付コンパス2方位。"""
    params = load_params(RTKV2)
    v1 = load_v1_params()
    for name in ("GPS1_TYPE", "GPS1_CAN_NODEID", "GPS_AUTO_SWITCH",
                 "GPS_DRV_OPTIONS", "CAN_P1_DRIVER", "CAN_D1_PROTOCOL",
                 "GPS_AUTO_CONFIG", "COMPASS_USE", "COMPASS_USE2",
                 "COMPASS_LEARN", "EK3_SRC1_YAW"):
        assert name in v1, f"{name} not in V1 canon"
        assert params[name][0] == v1[name][0], (name, params[name][0], v1[name][0])
        assert params[name][1] == v1[name][1], (name, params[name][1], v1[name][1])
    assert params["GPS1_TYPE"][0] == 9, "must be DroneCAN 9, not MAVLink 14"
    assert params["EK3_SRC1_YAW"][0] == 1, "must be V1 compass yaw 1"
    assert params["COMPASS_USE"][0] == 0 and params["COMPASS_USE2"][0] == 1, "must be V1 ext-compass-2"
    assert params["COMPASS_LEARN"][0] == 0, "must be V1 learn 0"


def test_no_cfg_params():
    def _check():
        params = load_params(RTKV2)
        bad = [n for n in params if n.startswith("CFG_")]
        assert not bad, f"CFG_* present (must never write CFG to F9P): {bad}"
        src = open(RTKV2, encoding="utf-8").read()
        assert "CFG_" not in src.replace("CFG_*", "").replace("CFG保存", ""), "CFG_ reference remains"
    for path in (RTK_V2, RTK_V3):
        with_rtk(path, _check)


def test_no_gcs_rtk_tools_calls():
    # Strip the module docstring and comments: prose mentions of the
    # prohibition are fine; only code-level direct calls are forbidden.
    def _check():
        src = open(RTKV2, encoding="utf-8").read()
        tree = ast.parse(src)
        body = "\n".join(
            ast.get_source_segment(src, n) or ""
            for n in tree.body
            if not (isinstance(n, ast.Expr) and isinstance(n.value, ast.Constant))
        )
        body = re.sub(r"#.*", "", body)
        for token in ("rtk_tools", "rtcm_injector", "gcs/ops", "gcs.ops",
                      "from gcs", "import gcs", "os.system"):
            assert token not in body, f"direct call reference remains: {token}"
        # subprocess は mavlink-bridge の systemctl 制御 (_sudo_systemctl) だけに限定する。
        # GCS/RTK パイプラインの外部呼び出しに使われていないことを関数単位で確認する。
        users = set()
        for node in ast.walk(tree):
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                seg = ast.get_source_segment(src, node) or ""
                if "subprocess" in seg:
                    users.add(node.name)
        assert users <= {"_sudo_systemctl"}, f"unexpected subprocess use: {sorted(users)}"
    for path in (RTK_V2, RTK_V3):
        with_rtk(path, _check)


def test_injector_archived():
    assert os.path.isfile(os.path.join(REPO, "archive", "rtcm_injector.py")), "archive copy missing"
    assert not os.path.isfile(os.path.join(REPO, "rtcm_injector.py")), "old path still present"


def test_v1_untouched():
    p = os.path.join(REPO, "archive", "setup_RTK_V1.py")
    assert os.path.isfile(p), "V1 missing!"
    src = open(p, encoding="utf-8").read()
    assert "GPS1_GNSS_MODE" in src and "127" in src, "V1 content changed?"


def test_missing_items_do_not_block():
    verify_all_cached = load_verify_fns()
    params = load_params(RTKV2)
    cache = {f"P{i}": (1.0, 9) for i in range(5)}
    t0 = time.time()
    ok, mismatch, missing = verify_all_cached(cache, params, 60.0)
    dt = time.time() - t0
    assert len(missing) == len(params), "all uncached items must be instant-missing"
    assert dt < 5.0, f"missing-item判定が遅い: {dt:.1f}s"


def test_no_preflight_storage():
    src = open(RTKV2, encoding="utf-8").read()
    assert "PREFLIGHT_STORAGE" not in src, "明示保存コマンドが残っている"
    assert "command_long_send" not in src, "command_long_sendが残っている"


def test_no_misleading_eeprom_message():
    for path in (RTK_V2, RTK_V3):
        src = open(path, encoding="utf-8").read()
        assert "EEPROMへの保存成功" not in src
        assert "EEPROMに保存されました" not in src
        assert "RAM内に設定されていますが" not in src
        assert "再保存" not in src
        assert "電源再投入後の保持は未検証" in src, "再投入未検証の明記がない"


def test_write_is_default_and_check_flag_is_readonly():
    for path in (RTK_V2, RTK_V3):
        src = open(path, encoding="utf-8").read()
        assert "WRITE_MODE = not args.check" in src, "引数なしの既定が書き込みになっていない"
        for flag in ('"--check"', '"--write"', '"--write-all"', '"--only"', '"--skip"', '"--force"'):
            assert flag in src, f"{flag} がない"
        assert "USB接続を行いますか" not in src, "対話プロンプトが残っている"
        assert "ask=input" not in src, "対話入力が残っている"
        r = subprocess.run([sys.executable, path, "--help"], capture_output=True, text=True, timeout=30)
        assert r.returncode == 0, r.stderr
        for flag in ("--write", "--check", "--write-all", "--only", "--skip"):
            assert flag in r.stdout, f"{flag} が --help にない"


def test_armed_guard_before_write():
    for path in (RTK_V2, RTK_V3):
        src = open(path, encoding="utf-8").read()
        assert "def is_armed(" in src, "armed 判定関数がない"
        assert "motors_armed" in src or "MAV_MODE_FLAG_SAFETY_ARMED" in src, "HEARTBEAT の armed 判定がない"
        assert "if is_armed():" in src, "書き込み前の armed ガードがない"
        assert "armed を検出しました" in src, "armed 中止メッセージがない"
        assert "--force" in src


def test_write_targets_are_diff_only_by_default():
    select_write_targets, _parse = load_target_fns()
    params = load_params(RTKV2)
    cache = {n: (v[0], 9) for n, v in params.items()}
    cache["PSC_NE_POS_P"] = (5.0, 9)
    targets, unchanged, pending, not_in_fc = select_write_targets(
        params, cache, hardware_pending={"GPS1_CAN_NODEID"})
    assert set(targets) == {"PSC_NE_POS_P"}, set(targets)
    assert len(unchanged) == len(params) - 1
    assert not pending and not not_in_fc
    # 実機差分が既知の GPS1_CAN_NODEID は保留して書かない
    cache["GPS1_CAN_NODEID"] = (124.0, 9)
    targets, unchanged, pending, _m = select_write_targets(
        params, cache, hardware_pending={"GPS1_CAN_NODEID"})
    assert set(targets) == {"PSC_NE_POS_P"}, set(targets)
    assert [n for n, _e, _g in pending] == ["GPS1_CAN_NODEID"]
    assert len(unchanged) == len(params) - 2
    # FC に無い項目は書き込み対象にしない
    targets, _u, _p, not_in_fc = select_write_targets(params, {})
    assert not targets and len(not_in_fc) == len(params)


def test_write_all_and_only_skip():
    select_write_targets, parse = load_target_fns()
    params = load_params(RTKV2)
    cache = {n: (v[0], 9) for n, v in params.items()}
    cache["GPS1_CAN_NODEID"] = (124.0, 9)
    targets, _u, pending, _m = select_write_targets(
        params, cache, write_all=True, hardware_pending={"GPS1_CAN_NODEID"})
    assert set(targets) == set(params), "write_all は全項目を対象にする"
    assert not pending
    targets, _u, _p, _m = select_write_targets(
        params, cache, only={"GPS1_CAN_NODEID"}, hardware_pending={"GPS1_CAN_NODEID"})
    assert set(targets) == {"GPS1_CAN_NODEID"}, "only 指定時は保留項目も書く"
    targets, _u, _p, _m = select_write_targets(
        params, cache, only={"GPS1_CAN_NODEID"}, skip={"GPS1_CAN_NODEID"})
    assert not targets, "skip は only より優先される"
    assert parse("PSC_NE_POS_P, GPS1_CAN_NODEID", params, "--only") == {
        "PSC_NE_POS_P", "GPS1_CAN_NODEID"}
    assert parse("", params, "--only") == set()
    try:
        parse("NOPE_PARAM", params, "--only")
    except SystemExit as e:
        assert "NOPE_PARAM" in str(e)
    else:
        raise AssertionError("unknown param must be rejected")


def test_dated_confirmation_todo_present():
    src = open(RTKV2, encoding="utf-8").read()
    assert "2026-10-17" in src, "日付入り確認TODOがない"
    assert "YAW1" in src and "USE2" in src and "LEARN0" in src, "方位確認TODOの内容がない"
    assert "SERIAL1_BAUD 1000000" in src, "ボーレート確認TODOがない"


def test_uart_stops_bridge_and_restores():
    """UART 接続時は mavlink-bridge を一時停止し、終了時に自動復帰する実装であること。

    V2 / V3 の両方で同一の接続制御を持つことを検証する。
    """
    def _check():
        src = open(RTKV2, encoding="utf-8").read()
        assert "AUTO_STOP_BRIDGE = not args.no_stop_bridge" in src, "自動停止の既定が無効"
        for token in ("def find_port_holders(", "def stop_bridge_temporarily(",
                  "def restore_bridge(", "atexit.register(restore_bridge)",
                  "signal.SIGINT", "release_serial_port(dev)",
                  '"--stop-bridge"', '"--no-stop-bridge"'):
            assert token in src, f"{token} がない"
        # 接続（mavlink_connection）より前にポート解放処理を呼ぶ
        assert src.index("release_serial_port(dev)") < src.index(
            "master = mavutil.mavlink_connection("), "接続前の解放処理がない"

    for path in (RTK_V2, RTK_V3):
        with_rtk(path, _check)

    # V2 はこの仕組みでパラメータ値が変わっていないこと（安定版の不変性）
    params = load_params(RTK_V2)
    assert len(params) == 157
    assert params["PSC_NE_POS_P"][:2] == (1.0, "AP_Float")
    assert params["PSC_D_VEL_D"][:2] == (0.015, "AP_Float")
    assert params["GPS1_TYPE"][:2] == (9, "AP_Int8")


def test_find_port_holders_detects_open_fd():
    """find_port_holders が同一プロセスの open FD を検出できること（実機不要）。"""
    if not os.path.isdir("/proc"):
        print("SKIP test_find_port_holders_detects_open_fd (/proc not available)")
        return
    find_port_holders = load_bridge_helpers()
    fh = tempfile.NamedTemporaryFile(delete=False)
    fh.close()
    try:
        with open(fh.name, "r"):
            holders = find_port_holders(fh.name)
        assert any(pid == str(os.getpid()) for pid, _ in holders), holders
        assert find_port_holders("/dev/ttyDOESNOTEXIST") == []
    finally:
        os.unlink(fh.name)


def test_v3_is_beta_with_pid_changes():
    """V3 は V2 を基点に PID / Observer ゲインを変えたベータ版であること。

    - V2 は 157 項目・前回動作値のまま（安定版なので変更しない）
    - V3 は 158 項目（OBS_PHASE_RLL / OBS_PHASE_PIT を追加）
    - V3 の PID / Observer 値は V2 と意図的に異なる
    - RTK 接続の核心（GPS/CAN/方位/安全三種）は V2 と同一であること
    """
    v2 = load_params(RTK_V2)
    v3 = load_params(RTK_V3)

    # 項目数
    assert len(v2) == 157, f"V2 (stable) changed? {len(v2)}"
    assert len(v3) == 158, f"V3 (beta) changed? {len(v3)}"
    assert set(v3) - set(v2) == {"OBS_PHASE_RLL", "OBS_PHASE_PIT"}, set(v3) - set(v2)

    # V3 のベータ値（PID / Observer）
    assert v3["PSC_NE_POS_P"][:2] == (4.0, "AP_Float")
    assert v3["PSC_NE_VEL_P"][:2] == (5.0, "AP_Float")
    assert v3["ATC_RAT_RLL_P"][:2] == (0.05, "AP_Float")
    assert v3["ATC_RAT_PIT_P"][:2] == (0.05, "AP_Float")
    assert v3["ATC_RAT_RLL_D"][:2] == (0.003, "AP_Float")
    assert v3["ATC_RAT_PIT_D"][:2] == (0.003, "AP_Float")
    assert v3["OBS_CORR_GAIN"][:2] == (0.3, "AP_Float")
    assert v3["OBS_W_FREEZE"][:2] == (1, "AP_Int8")
    assert v3["OBS_EKF_W_INIT"][:2] == (3.3929, "AP_Float")

    # V2 の安定値（前回実機で動作した値）
    assert v2["PSC_NE_POS_P"][:2] == (1.0, "AP_Float")
    assert v2["PSC_NE_VEL_P"][:2] == (6.0, "AP_Float")
    assert v2["ATC_RAT_RLL_P"][:2] == (0.04, "AP_Float")
    assert v2["ATC_RAT_PIT_P"][:2] == (0.05, "AP_Float")
    assert v2["OBS_CORR_GAIN"][:2] == (0.0, "AP_Float")
    assert v2["OBS_W_FREEZE"][:2] == (0, "AP_Int8")

    # RTK 接続の核心は両者で同一（V3 が RTK として成立することの担保）
    for key in ("GPS1_TYPE", "GPS2_TYPE", "GPS_INJECT_TO", "CAN_P1_DRIVER",
                "CAN_D1_PROTOCOL", "EK3_SRC1_YAW", "COMPASS_USE", "COMPASS_USE2",
                "COMPASS_LEARN", "SERIAL1_BAUD",
                "GPS_AUTO_CONFIG", "GPS_SAVE_CFG", "GPS1_GNSS_MODE"):
        assert v3[key][:2] == v2[key][:2], f"V3 が RTK 核心項目を変えている: {key}"


def test_v3_docstring_declares_beta():
    """V3 の docstring がベータであることと V2 との関係を明示していること。"""
    src = open(RTK_V3, encoding="utf-8").read()
    head = src.split('"""')[1]
    assert "setup_RTK_V3" in head, "V3 の docstring が V2 のまま"
    assert "ベータ" in head, "ベータである旨の記載がない"
    assert "setup_RTK_V2.py" in head, "V2 (安定版) との関係の記載がない"


def test_both_versions_accept_cli():
    """V2 / V3 の両方が引数解析を通過できること（ハードウェア不要）。"""
    for path in (RTK_V2, RTK_V3):
        assert os.path.isfile(path), f"{os.path.basename(path)} がない"
        r = subprocess.run([sys.executable, path, "--help"],
                           capture_output=True, text=True, timeout=60)
        assert r.returncode == 0, f"{os.path.basename(path)} --help failed: {r.stderr[-300:]}"
        assert "--check" in r.stdout


if __name__ == "__main__":
    fails = 0
    for name, fn in sorted([(k, v) for k, v in globals().items() if k.startswith("test_")]):
        try:
            fn()
            print(f"PASS {name}")
        except AssertionError as e:
            fails += 1
            print(f"FAIL {name}: {e}")
    sys.exit(1 if fails else 0)
