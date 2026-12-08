#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""AR-hook1.py の起動時 STABILIZE 切り替え（stabilize_on_startup）の単体テスト。

対象:
  - すでに DISARM + STABILIZE 確定 → set_copter_mode を送らず True
  - DISARM + LAND 確定 → set_copter_mode(STABILIZE) を 1 回だけ送り、
    STABILIZE 確定後に True
  - 起動時に armed（armed または armed_raw）→ set_copter_mode を送らず False
  - 未確定（disarmed_confirmed=False）の間は送らず、確定してから送る
  - 送信後の確認待ち中に armed になった場合 → 中止して False
  - link_lost=True → 中止して False
  - set_copter_mode が MavlinkSendError を送出 → 例外を飲み込み False
  - STABILIZE に切り替わらずタイムアウト → 1 回だけ送信して False
"""
import contextlib
import importlib.util
import io
import itertools
import os
import sys
import tempfile
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parents[1]
AR_HOOK = HERE / "AR-hook1.py"
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from mavlink_comm import (  # noqa: E402
    LAND_CUSTOM_MODE,
    STABILIZE_CUSTOM_MODE,
    MavlinkSendError,
    MavlinkState,
)
from test_failsafe_injection import _install_mock_modules  # noqa: E402

_MODULE_COUNTER = itertools.count()


class _FakeClock:
    """monotonic() と sleep() を同期して進める仮想時計。"""

    def __init__(self, start=100.0):
        self.now = float(start)

    def monotonic(self):
        return self.now

    def sleep(self, dt):
        self.now += float(dt)


class _ScriptedComm:
    """呼び出し順に MavlinkState を返すフェイク通信オブジェクト。"""

    def __init__(self, states, send_error=None, on_set_mode=None):
        self._states = list(states)
        self._index = 0
        self._send_error = send_error
        self._on_set_mode = on_set_mode
        self.mode_requests = []

    def snapshot(self):
        idx = min(self._index, len(self._states) - 1)
        self._index += 1
        return self._states[idx]

    def set_copter_mode(self, custom_mode):
        self.mode_requests.append(custom_mode)
        if self._send_error is not None:
            raise self._send_error
        if self._on_set_mode is not None:
            self._on_set_mode(custom_mode)


def _state(
    *,
    custom_mode=STABILIZE_CUSTOM_MODE,
    custom_mode_confirmed=STABILIZE_CUSTOM_MODE,
    armed=False,
    armed_raw=False,
    disarmed_confirmed=True,
    heartbeat_age_s=0.1,
    link_lost=False,
):
    return MavlinkState(
        custom_mode=custom_mode,
        custom_mode_confirmed=custom_mode_confirmed,
        armed=armed,
        armed_raw=armed_raw,
        disarmed_confirmed=disarmed_confirmed,
        heartbeat_age_s=heartbeat_age_s,
        link_lost=link_lost,
    )


def _load_module(clock):
    _install_mock_modules()
    original_home = Path.__dict__["home"]
    tmp_home = tempfile.mkdtemp(prefix="arhook_startup_stab_")
    Path.home = classmethod(lambda cls: Path(tmp_home))
    try:
        name = f"ar_hook1_startup_stab_{next(_MODULE_COUNTER)}"
        spec = importlib.util.spec_from_file_location(name, AR_HOOK)
        module = importlib.util.module_from_spec(spec)
        with contextlib.redirect_stdout(io.StringIO()):
            spec.loader.exec_module(module)
    finally:
        Path.home = original_home
    module.time = clock
    return module


def _run(module, comm):
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        result = module.stabilize_on_startup(comm)
    return result, buf.getvalue()


def test_already_stabilize_does_not_send_command():
    clock = _FakeClock()
    module = _load_module(clock)
    comm = _ScriptedComm([
        _state(
            custom_mode=STABILIZE_CUSTOM_MODE,
            custom_mode_confirmed=STABILIZE_CUSTOM_MODE,
            disarmed_confirmed=True,
        )
    ])

    ok, out = _run(module, comm)

    assert ok is True
    assert comm.mode_requests == []
    assert "起動時の STABILIZE モードを確認しました" in out


def test_land_switches_to_stabilize_once_and_confirms():
    clock = _FakeClock()
    module = _load_module(clock)
    land_confirmed = _state(
        custom_mode=LAND_CUSTOM_MODE,
        custom_mode_confirmed=LAND_CUSTOM_MODE,
        disarmed_confirmed=True,
    )
    stabilize_raw_only = _state(
        custom_mode=STABILIZE_CUSTOM_MODE,
        custom_mode_confirmed=LAND_CUSTOM_MODE,
        disarmed_confirmed=True,
    )
    stabilize_confirmed = _state(
        custom_mode=STABILIZE_CUSTOM_MODE,
        custom_mode_confirmed=STABILIZE_CUSTOM_MODE,
        disarmed_confirmed=True,
    )
    comm = _ScriptedComm([
        land_confirmed,
        land_confirmed,
        stabilize_raw_only,
        stabilize_confirmed,
    ])

    ok, out = _run(module, comm)

    assert ok is True
    assert comm.mode_requests == [STABILIZE_CUSTOM_MODE]
    assert "起動時の STABILIZE 指令を送信しました" in out
    assert "起動時の STABILIZE モードを確認しました" in out


@pytest.mark.parametrize(
    "armed,armed_raw",
    [(True, True), (False, True), (True, False)],
)
def test_armed_at_startup_aborts_without_sending(armed, armed_raw):
    clock = _FakeClock()
    module = _load_module(clock)
    comm = _ScriptedComm([
        _state(
            custom_mode=LAND_CUSTOM_MODE,
            custom_mode_confirmed=LAND_CUSTOM_MODE,
            armed=armed,
            armed_raw=armed_raw,
            disarmed_confirmed=False,
        )
    ])

    ok, out = _run(module, comm)

    assert ok is False
    assert comm.mode_requests == []
    assert "armed のため" in out


def test_waits_for_disarmed_confirmation_before_sending():
    clock = _FakeClock()
    module = _load_module(clock)
    unconfirmed = _state(
        custom_mode=LAND_CUSTOM_MODE,
        custom_mode_confirmed=None,
        disarmed_confirmed=False,
    )
    land_confirmed = _state(
        custom_mode=LAND_CUSTOM_MODE,
        custom_mode_confirmed=LAND_CUSTOM_MODE,
        disarmed_confirmed=True,
    )
    stabilize_confirmed = _state(
        custom_mode=STABILIZE_CUSTOM_MODE,
        custom_mode_confirmed=STABILIZE_CUSTOM_MODE,
        disarmed_confirmed=True,
    )
    comm = _ScriptedComm([
        unconfirmed,
        unconfirmed,
        land_confirmed,
        stabilize_confirmed,
    ])

    ok, _ = _run(module, comm)

    assert ok is True
    assert comm.mode_requests == [STABILIZE_CUSTOM_MODE]


def test_aborts_if_armed_while_waiting_for_confirmation():
    clock = _FakeClock()
    module = _load_module(clock)
    land_confirmed = _state(
        custom_mode=LAND_CUSTOM_MODE,
        custom_mode_confirmed=LAND_CUSTOM_MODE,
        disarmed_confirmed=True,
    )
    became_armed = _state(
        custom_mode=LAND_CUSTOM_MODE,
        custom_mode_confirmed=LAND_CUSTOM_MODE,
        armed=False,
        armed_raw=True,
        disarmed_confirmed=False,
    )
    comm = _ScriptedComm([land_confirmed, became_armed])

    ok, out = _run(module, comm)

    assert ok is False
    assert comm.mode_requests == [STABILIZE_CUSTOM_MODE]
    assert "armed のため" in out


def test_link_lost_aborts_without_sending():
    clock = _FakeClock()
    module = _load_module(clock)
    comm = _ScriptedComm([
        _state(
            custom_mode=LAND_CUSTOM_MODE,
            custom_mode_confirmed=LAND_CUSTOM_MODE,
            link_lost=True,
        )
    ])

    ok, out = _run(module, comm)

    assert ok is False
    assert comm.mode_requests == []
    assert "リンク切断" in out


def test_send_error_returns_false():
    clock = _FakeClock()
    module = _load_module(clock)
    comm = _ScriptedComm(
        [
            _state(
                custom_mode=LAND_CUSTOM_MODE,
                custom_mode_confirmed=LAND_CUSTOM_MODE,
                disarmed_confirmed=True,
            )
        ],
        send_error=MavlinkSendError("serial write failed"),
    )

    ok, out = _run(module, comm)

    assert ok is False
    assert comm.mode_requests == [STABILIZE_CUSTOM_MODE]
    assert "送信できませんでした" in out


def test_timeout_when_mode_stays_land_sends_only_once():
    clock = _FakeClock()
    module = _load_module(clock)
    comm = _ScriptedComm([
        _state(
            custom_mode=LAND_CUSTOM_MODE,
            custom_mode_confirmed=LAND_CUSTOM_MODE,
            disarmed_confirmed=True,
        )
    ])

    ok, out = _run(module, comm)

    assert ok is False
    assert comm.mode_requests == [STABILIZE_CUSTOM_MODE]
    assert "起動時に STABILIZE を確認できませんでした" in out
