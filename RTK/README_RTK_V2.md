# RTK 設定ツール（V2 安定版 / V3 ベータ版）

## バージョンの位置づけ

| ファイル | 位置づけ | 項目数 |
|---|---|---|
| `setup_RTK_V2.py` | **安定版**。前回実機で動作したバージョン。V1 → V2 の変更点はそのまま | 157 |
| `setup_RTK_V3.py` | **ベータ版**。V2 を基点に PID / Observer ゲインを変更したもの | 158 |

両方とも `RTK/` 直下に置き、`RTK/` で `uv run python3 <script>` を実行するだけで使えます。
同じ FC に対して**同時に走らせない**こと（片方ずつ実行する）。

### V3（ベータ）の V2 からの変更点

| 分類 | パラメータ | V2（安定） | V3（ベータ） |
|---|---|---|---|
| 水平位置 | `PSC_NE_POS_P` | 1.0 | **4.0** |
| 水平速度 | `PSC_NE_VEL_P` | 6.0 | **5.0** |
| レート | `ATC_RAT_RLL_P` / `ATC_RAT_PIT_P` | 0.04 / 0.05 | **0.05 / 0.05** |
| レート | `ATC_RAT_RLL_D` / `ATC_RAT_PIT_D` | 0.0012 | **0.003** |
| 外力推定 | `OBS_CORR_GAIN` | 0.0 | **0.3** |
| 外力推定 | `OBS_W_FREEZE` | 0 | **1** |
| 外力推定 | `OBS_EKF_W_INIT` | 3.7699 (0.60 Hz) | **3.3929 (0.54 Hz)** |
| 外力推定 | `OBS_PHASE_RLL` / `OBS_PHASE_PIT` | （なし） | **0.0（新規）** |

RTK 接続の核心（`GPS1_TYPE` 9 / `GPS2_TYPE` 0 / CAN1 / `GPS_INJECT_TO` 127 /
`SERIAL1_BAUD` 1000000 / 方位 YAW1+USE0/USE2=1/LEARN0 / 安全三種
`GPS_AUTO_CONFIG=0`・`GPS_SAVE_CFG=0`・`GPS1_GNSS_MODE=0`）は **V2 と V3 で同一**です。
V3 は「PID/Observer だけを変えたベータ」であり、RTK としての成立条件は変えていません。

V3 を実機に入れる前に、必ず `--check` で差分を確認してください。

## ファイル

| ファイル | 役割 |
|---|---|
| `setup_RTK_V2.py` | ekf-V2対応の全ArduPilot設定ツール（**安定版**） |
| `setup_RTK_V2.5.py` | Direct Phase 対応の調整済み RTK プロファイル（158項目） |
| `setup_RTK_V3.py` | 同上の **ベータ版**（PID / Observer ゲイン変更） |
| `test_rtk_v2_params.py` | ハードウェア不要のfocused test（V2/V3 両方を検証） |
| `mavlink_bridge.py` | rover側: Windows基地局TCP:2101 → MAVLink `GPS_RTCM_DATA` → Pixhawk |
| `verify_rtcm_tcp.py` | rover側: 基地局TCPのRTCM3タイプ検証 |
| `rtcm_monitor.py` | RTCM3フレーム抽出・CRC-24Qの正典（`verify_rtcm_tcp.py`が使用） |
| `rover_config.json` | rover側の接続・ログ設定 |
| `pyproject.toml` / `uv.lock` | uv 環境の正典（`RTK/` で `uv run python3 ...` を実行） |
| `run_rover_bridge.sh` | 互換用ラッパー（新規運用は `uv run`） |
| `test_rtk_rover.py` | rover側ツールのハードウェア不要テスト |
| `README_RTK_ROVER.md` | rover側の起動手順・契約・検証手順 |
| `archive/setup_RTK_V1.py` | V1（不変。DGNSSMODE=0時代の記録として残す） |
| `archive/setup_RTK_V2.py` | 復帰元の控え（`setup_RTK_V2.py` と同内容） |
| `archive/rtcm_injector.py` | 旧自律注入スクリプト（参照用に移動。正式注入は gcs/ops/3 のみ） |

rover側の詳細は `README_RTK_ROVER.md` を参照してください。Windows基地局の
観測・Fixed登録・RTCM配信（`observe_static_windows.py` /
`register_fixed_windows.py` / `broadcast_rtcm_windows.py`）はPi側には置かず、
Piから基地局を再設定しません。

## 調整済みプロファイル（`setup_RTK_V2.5.py`）

`setup_RTK_V2.5.py` は `main` の `47bd70f`、`9cfc710`、`c13a236` を含む
Direct Phase 対応プロファイル（158項目）です。Direct Phase の補正ゲイン・位相初期値・
周波数初期値と、パイロット上昇速度・垂直速度 D の調整が含まれます。Observer Direct Phase の
水平速度 P とロール・ピッチ PID の調整は
`observer-direct-phase/setup_EKF_Observer5_direct_phase.py` にあります。

## setup_RTK_V2.py（安定版）

`EKF/setup_EKF_Observer5.py` とキー集合一致の完全プロファイル157項目を扱う。
値差分は GPS/CAN/コンパス方位の9項目 + PSCゲイン2項目（`PSC_NE_POS_P`、
`PSC_D_VEL_D`）の計11項目のみで、それ以外は値・型が同一である。

接続は既定で USB（`/dev/ttyACM0`）があれば USB、無ければ UART（`/dev/ttyAMA0`）。
UART 接続時は `mavlink-bridge.service` が同じポートを常時開いているため、
実行中だけブリッジを停止し、終了時（正常終了・例外・Ctrl+C）に自動再起動する
（`--no-stop-bridge` で無効化、`--stop-bridge` は互換用）。この停止/復帰は接続制御のみで、
プロファイルのパラメータ値は変更しない。
交互実行時は Observer5 と本スクリプトを入れ替えるだけで切替えできる。基準は
`/home/taki/Downloads/Full-Params_ekf_V2.param`、RTK接続の正典は
`RTK/archive/setup_RTK_V1.py`（DroneCAN構成）である。

RTK側の値: `GPS1_TYPE` 9（DroneCAN GPS）/ `GPS2_TYPE` 0 / CAN1
（`CAN_P1_DRIVER` 1 / `CAN_D1_PROTOCOL` 1）/ `GPS_INJECT_TO` 127 /
`SERIAL1_BAUD` 1000000（両プロファイル共通）。方位設定はV1の外付コンパス2構成
（`EK3_SRC1_YAW` 1 + `COMPASS_USE` 0 / `COMPASS_USE2` 1 / `COMPASS_LEARN` 0）を採用する。
Observer側の値: `GPS1_TYPE` 14 / `GPS2_TYPE` 0 / CAN無効 / `GPS_INJECT_TO` 0 /
`SERIAL1_BAUD` 1000000。
意図的乖離: `GPS_SAVE_CFG`は基準ファイル値2に対し安全側の0を採用。

接続側のボーレートも `SERIAL1_BAUD` を単一の出典とする。`/dev/ttyAMA0` 経路は
設定辞書の値に追従し、接続ブロックに数値を直書きしない
（`test_rtk_v2_params.py::test_uart_baud_follows_serial1_baud` が検証する）。

TODO(2026-10-17実機確認): RTK方位（YAW1+USE0/USE2=1/LEARN0）と
SERIAL1_BAUD 1000000を実機 --check で確認すること（未実施）。

安全原則（RTK運用 / 屋外）:

- F9PへCFGを書かない。`GPS_AUTO_CONFIG=0` / `GPS_SAVE_CFG=0` /
  `GPS1_GNSS_MODE=0`。`CFG_*` は含まない。
- 正式なRTCM注入は gcs/ops/3 のみ。本スクリプトは注入しない。
- gcs/rtk_tools の実体を直呼びしない。
- 通信喪失・武装・再起動・工場初期化をしない。

## 使い方（V2 / V3 共通）

```bash
cd /home/taki/Mavlink_raspi/RTK

# --- 安定版 V2 ---
uv run python3 setup_RTK_V2.py --check          # 読み取り専用の照合
uv run python3 setup_RTK_V2.py                  # 差分だけ書き込み（既定）
uv run python3 setup_RTK_V2.py --write-all      # 全157項目を書き込み

# --- ベータ版 V3 ---
uv run python3 setup_RTK_V3.py --check          # まず必ずこれで差分を確認
uv run python3 setup_RTK_V3.py                  # 差分だけ書き込み（158項目）
uv run python3 setup_RTK_V3.py --only PSC_NE_POS_P,ATC_RAT_RLL_P   # PIDだけ試す

# 対象を絞る（--only / --skip はカンマ区切り。--check にも効く）
uv run python3 setup_RTK_V2.py --skip GPS1_CAN_NODEID

# テスト（ハードウェア不要。V2/V3 の両方を検証する）
uv run python3 test_rtk_v2_params.py
uv run python3 -m py_compile setup_RTK_V2.py setup_RTK_V3.py
```

V3 はベータのため、実機投入は `--only` で PID 系（`PSC_NE_*` / `ATC_RAT_*`）から
段階的に試すのを推奨します。切り戻すときは `setup_RTK_V2.py` を実行するだけで
V2 の値に戻ります（共通部は同一なので書換は差分のみ）。

`--write` は引数なしと同じ差分書き込み（互換用）。接続先は既定で
`/dev/ttyACM0`（無ければ `/dev/ttyAMA0`）を自動選択し、対話入力はしない。

| 指定 | 意味 |
|---|---|
| （なし） / `--device auto` | USB があれば USB、無ければ UART |
| `--uart` / `--device uart` | `/dev/ttyAMA0`（TELEM1）を明示 |
| `--usb` / `--device usb` | `/dev/ttyACM*` を明示（無ければエラー） |
| `--device /dev/ttyAMA0` | パスを直接指定 |
| `--baud-uart 1000000` | UART baud の一時上書き（既定はプロファイルの `SERIAL1_BAUD`） |
| `--heartbeat-timeout 15` | ハートビート待ちの上限 [s] |

ハートビートが来ない場合は 15 秒で打ち切り、受信バイト数から原因を表示する
（0 バイト＝電源/配線、データあり＝baud 違いの可能性）。

書き込み時の安全ガード:

- 書き込み前に HEARTBEAT の `base_mode` で armed を判定し、armed なら中止する
  （`--force` 指定時のみ続行）。
- 既定は差分のみ。一致済みの項目は書き換えない。
- `GPS1_CAN_NODEID` は実機が **124** で RTK Fix 運用中のため、既定の差分書き込みでは
  **保留**する（125へ書き換えると DroneCAN GPS を認識しなくなる恐れがある）。
  書く場合は `--only GPS1_CAN_NODEID` か `--write-all` を明示する。
- 最終確認は `PARAM_REQUEST_LIST` のキャッシュ照合。保留・FC不在は失敗に数えない。
