# AR-hook フェイルセーフ確認チェックリスト

- 対象: `AR-hook/`（統合タスク完了後の状態 + 本確認での最小修正）
- 目的: 異常時に「勝手に動かない・確実に止まる」ことを机上と注入試験で確認する
- 実施日: 2026-11-18
- 実行環境: Python 3.9.6 / pytest 8.4.2 / numpy 2.0.2（cv2・pytz はテスト内でモック）
- 変更はワーキングツリーのみ（コミット・プッシュ・ブランチ操作なし）
- 差分退避: `~/arhook_patches/verify-failsafe.patch`
- 2026-12-02 追記: **§3.3 アームとディスアームの手段別可否表 / §3.4 緊急停止（任意）/ §3.5 実機確認項目（NOT RUN）/ 付録 B**。
  追記は**文書のみ**（`AR-hook1.py` / `setup_AR-hook1.py` と既定値は変更していません）。退避は `~/arhook_patches/tx-disarm-safety.patch`。
  ブランチは `feature/arhook-fixes` のみを使用（`main` は `1c6aca1` のまま）。

> 統合メモ（feature/arhook-fixes）:
> 本チェックリストのベンチ再現ツールは、統合時に `bench_check.py` から
> **`bench_failsafe_check.py`** へリネームしました。同じディレクトリの `bench_check.py` は
> 地上ベンチ計測ツール（be103: `--simulate` で setpoint を送る）であり、本チェックリストの
> 「送信しない」前提とは別物です。コマンド例はすべてリネーム後の名前で記載しています。
> また本文中の `AR-hook1.py` の行番号は本確認時点（a986990 + 本修正）のもので、
> 統合後は接続設定切替（connection_config）の分だけ後ろへずれます。関数名・定数名で検索してください。

## 0. 結論（要約）

| 区分 | 結果 |
|---|---|
| **安全側の変更（離陸）** | 自動離陸（GUIDED+armed 3 秒）は**既定で無効**（`AR_HOOK_AUTO_TAKEOFF=0`）。離陸は**スペースキー**（確定 GUIDED かつ確定 armed が前提、1 回だけ）。離陸目標高度は既定 **1.50 m**（`AR_HOOK_TAKEOFF_ALT_M` で 0.30〜5.00）。詳細は §1.2 |
| 机上確認（コード根拠） | 5 項目すべて確認。GUIDED 以外の setpoint 送信経路は 3 経路とも遮断 |
| 注入試験（自動テスト） | 10/10 PASS（`test_failsafe_injection.py`） |
| 既存テストの回帰 | `test_attitude_freshness` 12/12、`test_target_limiter` 12/12、`test_mavlink_comm` 13/13、`test_local_frame` 8/8、`test_mav_send_lock` 成功 |
| ベンチ再現 | `bench_failsafe_check.py` を追加（送信しない受信モニタ / Motive UDP 停止注入 / 手順表示） |
| 送信機でのディスアーム（「いつでもアームを切れる」要件） | **現行設定で満たされている**。`RC9_OPTION=153`（ArmDisarm）の AUXSWITCH ディスアームはモード・飛行状態を問わず受け付けられる。反面 **GUIDED では送信機からアームできない**（`GUID_OPTIONS=64` で bit0 無効）。手段別の可否表は §3.3、実機確認項目（NOT RUN）は §3.5 |
| 未確認 | 実機 Pixhawk の GUID_TIMEOUT・RC オーバーライド、実画像でのマーカーロスト、実 Motive 停止、アームを伴う離陸・ディスアーム |
| 未確認（偽 armed 対策の実機確認） | **NOT RUN**。対策後の実機ベンチでの武装判定（偽 armed の有無・誤停止の有無・遷移ログの実出力）は未実施。記入欄は §1.3.2 |

### 本確認で行った最小修正（重要）

GUIDED 以外で setpoint を送らない要件に対し、**キーボード操作経路だけが GUIDED を見ていなかった**ため、
3 経路共通の判定関数 `can_send_guided_setpoint()` を追加し、カメラ・検出ロスト・キーボードを統一しました。
また、ATTITUDE stale の判定を `auto_target_blocked_by_stale_attitude()` に切り出し、試験可能にしました。

- `AR-hook1.py` L1063-1081: `can_send_guided_setpoint()`（GUIDED / 目標確定 / home 高度確定）
- `AR-hook1.py` L1222-1229: `auto_target_blocked_by_stale_attitude()`
- 呼び出し: 検出ロスト L1658-1666、カメラ L2319-2329、キーボード L2639-2648
- 挙動変更は「GUIDED 以外でキーボード setpoint を送らない」点のみ（ArduPilot は非 GUIDED で無視するが、要件に合わせて明示的に遮断）

---

## 1. 机上確認（コード根拠）

### 1.1 GUIDED 以外では setpoint を送らない

**期待**: GUIDED 以外（STABILIZE / LOITER / LAND など）では、どの経路からも setpoint を送らない。

| 送信経路 | 根拠（実装） | 内容 |
|---|---|---|
| 判定関数 | `AR-hook1.py` L1063-1081 | `guided_active` が False、目標未確定、home 高度 nan/None のいずれかで False |
| カメラ自動追従 | L2319-2329 | `can_send_guided_setpoint(guided_mode_active, target_ready, home_down_m)` が True のときだけ `send_local_target()` |
| 検出ロスト（保持/減衰） | L1658-1666 | 同じ判定。GUIDED 以外では目標計算のみで送信しない |
| キーボード操作 | L2639-2648 | 同じ判定。非 GUIDED では「⚠ Guidedモードではないため目標を送信しません」 |
| 状態の源 | L1393-1394, L1404-1405 | `HEARTBEAT` の `state.guided`（custom_mode==4）と armed の同時成立でのみ guided フラグを立て、非 GUIDED でリセット |

**判定: OK（机上 + 自動試験）**

- 自動試験: `test_guided_gating_blocks_all_setpoint_paths`
- 備考: 修正前はキーボード経路に GUIDED 判定が無かった（非 GUIDED でも `comm.setpoint` を呼んでいた）。
  本確認で 3 経路を統一した。カメラ・ロスト経路は修正前から GUIDED を見ていた。

### 1.2 離陸指令は「スペースキー」で 1 回だけ（自動離陸は既定で無効）

**期待（既定 = 安全側）**: GUIDED+armed を検出しても**自動では離陸しない**。
オペレータがスペースキーを押したときに限り、確定 GUIDED かつ確定 armed を条件に
`MAV_CMD_NAV_TAKEOFF`（`TAKEOFF_ALT`、既定 1.50 m）を **1 回だけ**送る。

| 根拠 | 内容 |
|---|---|
| `AR-hook1.py` `request_space_takeoff()` | `space_takeoff_sent` が True なら送らない（押し続け・キーリピートでも 1 回だけ） |
| 同上 | `guided_mode_active` が False → `⚠ スペース離陸: GUIDED モードではないため送信しません` を 1 行表示して送らない |
| 同上 | `vehicle_armed_confirmed` が False → `⚠ スペース離陸: 未 armed のため送信しません（先に arm してください）` を 1 行表示して送らない |
| `control_loop()` | キー `" "`（`SPACE_TAKEOFF_KEY`）で `request_space_takeoff(comm)` を呼ぶ。キーが無い待機（`get_key()` → None）でもスレッドを落とさない |
| `monitor_vehicle()` | `vehicle_armed_confirmed = state.armed`（通信部の 2 連続確定値）を毎 HEARTBEAT 更新 |
| 同上 | 到達判定は `(takeoff_sent or space_takeoff_sent) and alt_rel >= TAKEOFF_ALT * 0.9` |
| `send_takeoff_command()` | 離陸指令は `comm.takeoff()`（通信部 API）経由。追加のモード変更・arm/disarm・着陸指令は送らない |

**自動離陸（従来動作）は既定で無効**: `AUTO_TAKEOFF_ENABLED = False`（`AR_HOOK_AUTO_TAKEOFF=0`）。
`AR_HOOK_AUTO_TAKEOFF=1` を指定したときだけ、`GUIDED` かつ `armed` の同時成立を検出してから
3 秒を超えた最初の HEARTBEAT で 1 回だけ送る（SITL 検証・旧手順の再現用）。

| 根拠（自動離陸） | 内容 |
|---|---|
| `AR-hook1.py` `monitor_vehicle()` | `is_guided and new_armed and not guided` のときだけ `start_time` を記録し guided=True |
| 同上 | `AUTO_TAKEOFF_ENABLED and guided and not takeoff_sent and time.time() - start_time > 3` のときだけ離陸指令 |
| 同上 | 送信後 `takeoff_sent = True` で 1 回だけにラッチ |
| 同上 | 非 GUIDED になったら `guided/takeoff_sent/takeoff_reached/initial_target_set` をリセット |
| `_env_flag_param()` | `AR_HOOK_AUTO_TAKEOFF` は 0/1（true/false も可）。不正値は起動時にエラー終了 |
| `_env_float_param()` | `AR_HOOK_TAKEOFF_ALT_M` は 0.30〜5.00。範囲外・数値でない値は起動時にエラー終了 |
| `TAKEOFF_ALT` | 既定 `1.50` m（旧既定 `0.50` m から変更）。床＝EKF home 相対 |

**判定: OK（机上 + 自動試験）**

- 自動試験: `test_space_takeoff.py`
  - スペース 4 連打 → `NAV_TAKEOFF` は 1 回だけ（`test_space_key_sends_nav_takeoff_once_and_ignores_key_repeat`）
  - 未 GUIDED / 未 armed → 送らず、理由を 1 行だけ表示（`test_space_key_requires_confirmed_guided_and_armed`）
  - キー入力なし（None）の待機でスレッドが落ちない（`test_keyboard_thread_survives_idle_polls_then_accepts_space`）
  - 既定では GUIDED+armed でも自動離陸しない（`test_auto_takeoff_is_disabled_by_default`）
  - `AR_HOOK_AUTO_TAKEOFF=1` で 3 秒後に 1 回だけ送る（`test_auto_takeoff_can_be_enabled_by_env`）
- 自動試験（従来動作の回帰）: `test_takeoff_requires_guided_armed_and_3_seconds`
  （`AR_HOOK_AUTO_TAKEOFF=1` を前提に読み込む）
  - armed のみ 4 秒 → 離陸 0 回
  - GUIDED のみ 4 秒 → 離陸 0 回
  - GUIDED + armed → 3.0 秒超の最初の HEARTBEAT で 1 回だけ（3.0 < t ≤ 3.2）
- **armed / guided は確定値（既定 2 連続フレーム）を使う**（1.3.1）。単発の偽 armed では
  スペース離陸の前提条件を満たさない（`test_armed_hardening.py`）。
- 注意: 自動離陸の判定は HEARTBEAT の `seq` 変化時だけ行うため、最大 1 HEARTBEAT 周期だけ遅れる。
  `set_msg_rate()` は 24/33/30 のみ要求し、HEARTBEAT 周期は要求していない。

### 1.3 ディスアームで停止し CSV が保存される

**期待**: armed=True → False の遷移でプログラムが停止し、`comm.stop()` の後に CSV が保存される。

| 根拠 | 内容 |
|---|---|
| `AR-hook1.py` L1406-1408 | ディスアーム検出で `running = False` |
| L1380-1381 | 各ループは `while running` |
| L3017-3018 | `KeyboardInterrupt` も finally へ |
| L3019-3029 | `running=False` → 映像サーバ停止 → control スレッド join → `comm.stop()` |
| L3031 | `save_csv()` |
| L2820-2936 | `save_csv()` は `data_records` を CSV へ書き、行数と保存先を表示 |
| L2560-2562 | ローカル表示時のみ MP4 を release（SSH 配信/非表示では MP4 なし） |

**判定: OK（机上 + 自動試験）**

- 自動試験: `test_disarm_stops_and_csv_is_saved`
  - 疑似 HEARTBEAT で GUIDED + armed → ディスアーム → `running=False`・離陸 0 回・setpoint 0 回
  - `record_data()` を 1 行動かし `save_csv()` → ヘッダーと行の列数一致、
    `Attitude_Age_ms` / `Attitude_Stale` / `Target_Hold_Active` / `Target_Update_Source` 等を確認
- 注意: CSV はプロセス終了時の一括保存。電源断・`kill -9` では失われる（下記 5.6）。

### 1.3.1 武装判定の仕様（送信元フィルタ・連続数・遷移ログ）

**背景**: 実機ベンチで、破損フレーム（BAD prefix / CRC）と同時刻に armed が見えた事象
（f1）が 1 回発生した。`bench_check.py` は 12.02 秒で「armed 検出」として安全停止したが、
実際の HEARTBEAT 61 件はすべて disarmed（`base_mode=0x51`, `custom_mode=2`）だった。
破損フレームが comp=1 の HEARTBEAT として復号され、SAFETY_ARMED ビットが立った
**偽 armed** が原因と推定している。1 フレームで armed を確定すると、GUIDED と同時に
成立した場合に 3 秒後の自動離陸（要件 1.2）へ進むため、次の 3 点で判定を堅牢化した。

| 項目 | 仕様 | 実装 |
|---|---|---|
| 送信元 system | `srcSystem == 1`（自機）を必須 | `mavlink_comm.HeartbeatTracker` / `is_allowed_heartbeat_source()` |
| 送信元 component | 許容集合で判定。既定 `{1, 0}`（0 は一部ファームの慣例）。環境変数 `ARHOOK_HB_ALLOWED_COMPONENTS`（カンマ区切り）で変更 | 同上 |
| 許容外の HEARTBEAT | armed / custom_mode / モード名を**更新しない**。受信カウントとリンク監視（`rx_count` / `last_rx_at`）は従来どおり全メッセージで更新 | `MavlinkComm._handle_message` |
| armed / guided の確定 | 既定 **2 連続フレーム**で同じ値を観測したときに確定。`ARHOOK_HB_CONFIRM_FRAMES` で変更（1 以上） | `HeartbeatTracker._confirm()` |
| 生値（raw） | `armed_raw` / `guided_raw` / `custom_mode`（最新採用フレーム）を別途保持。確定値は `armed` / `guided` / `custom_mode_confirmed` | `MavlinkState` |
| 遷移ログ | 確定 armed / 確定モードが変化したとき 1 行で `sys / comp / base_mode(hex) / custom_mode / heartbeat_age_s` 等を出力。確定しない生値の変化（偽 armed スパイク等）も `HB生値:` で 1 行残す | `HeartbeatTracker.update()` の `log_line` |
| 接続時 | 自機の HEARTBEAT が来るまで待つ（`connect()`）。他システム・他コンポーネントの HEARTBEAT は target ID にも状態にも使わない | `MavlinkComm._wait_vehicle_heartbeat()` |

遷移ログの例（1 行）:

```text
HB遷移: armed False->True mode UNKNOWN(None)->GUIDED(4) sys=1 comp=1 base_mode=0x80 custom_mode=4 armed_raw=True guided_raw=True heartbeat_age_s=1.000 confirm=2
```

`heartbeat_age_s` は「直前の採用フレームからの経過秒」で、1.0 秒前後なら正常、
極端に小さい値は重複・バースト、大きい値は受信欠落の手がかりになる。

**適用範囲（方針の統一）**

| 利用側 | 実装 | 備考 |
|---|---|---|
| 本番 `AR-hook1.py` | `MavlinkComm.snapshot()` の `armed` / `guided`（確定値）だけを離陸判定に使用 | `monitor_vehicle()`。raw は使わない |
| ベンチ `bench_check.py` | `SafetyMonitor` が同じ `HeartbeatTracker` を使用 | 確定 armed で計測中止（exit 2）は維持。単発スパイクでは止まらない |

**自動試験**（`test_armed_hardening.py`, 17 件）:
送信元 comp 1 / comp 0 / comp 2（許容外）/ srcSystem 2（許容外）、単発 armed スパイク、
2 連続 armed、disarmed 方向の 2 連続、破損（BAD_DATA）と正常の混在、遷移ログの項目、
`bench_check.SafetyMonitor` の同一フィルタ、`AR-hook1.monitor_vehicle` の偽 armed 非離陸。

**実機結果（2026-11-25 19:37〜19:42 JST / 4 run）**: 実機 4 run で偽 armed 0 回（ただし電源投入直後条件は未達）。

- `bench_log_check.py`: `fake_armed=0/1` / `armed_true=0` / `SUMMARY: PASS 4 / FAIL 0 / ERROR 0`（judge exit=0）。
- `HB遷移:` は初回 1 行のみ（`UNKNOWN→STABILIZE`、armed `False→False`）。`armed False->True` 0 回、
  `armed_raw=True` 0 回。誤停止（`bench_check.py` の exit 2）も 0 回（4 run すべて exit=3 = setpoint SKIP のみ）。
- 4 run の内訳: RTS-CTS 有効 3 run + `--no-rtscts` 1 run（**参考・合否に含めない**）。
  計測中は armed にせず GUIDED にもしていない（setpoint 送信 0.00 Hz / 失敗 0）。
- **電源投入直後条件は未達**（Pixhawk の電源再投入をせず uptime 46 分で計測。計測前に `send_GPS3.py`
  PID 1084 を SIGINT 停止）。f1 の再現条件に達していないため、**「偽 armed が解消した」とは断定しません**。
- 詳細: [BENCH_RESULT.md](results/BENCH_RESULT.md) §7.6.1 / [REAL_MACHINE_VERIFY.md](REAL_MACHINE_VERIFY.md) §8.1

#### 1.3.2 実機結果（NOT RUN / 人間が記入）

**状態: NOT RUN。** 本作業環境に実機（Raspberry Pi / Pixhawk）が無いため、下表は未記入です。
判定対象の実測ログの実体（`~/arhook_verify_logs/run*.txt`）は本作業環境には無く、遷移ログの
実出力も未提供です。**「偽 armed 対策済み」と断定できるのは、下表が実測で埋まったときだけ**です。

> 2026-11-26 追記: 2026-11-25 の実機 4 run の概要は §1.3.1 に追記しました（偽 armed 0 回 /
> 起動直後条件は未達）。ただし遷移ログの実出力（行 4）を貼っていないため、下表は `NOT RUN` の
> まま残します。

| # | 確認項目 | 期待 | 実測 / 結果 |
|---|---|---|---|
| 1 | 偽 armed の有無（`HB生値:` の `armed_raw=True` が確定 armed に至らない行） | 1 件以下（2 件以上で不合格） | NOT RUN |
| 2 | 確定 armed への遷移（`HB遷移:` の `armed False->True` / `True->True`） | 0 件 | NOT RUN |
| 3 | 誤停止（`bench_check.py` が exit 2 で安全停止）の有無 | 0 回（偽 armed 対策後に単発スパイクで止まらない） | NOT RUN |
| 4 | 遷移ログの実出力（`HB遷移:` / `HB生値:` の行をそのまま貼る） | 下記コードブロックに実出力を貼る | NOT RUN |
| 5 | 上記 1〜3 を満たした実行回数 | 3 回以上（RTS-CTS 有効） | NOT RUN |
| 6 | 実測ログに対する `bench_log_check.py` の 1 行サマリ | `fake_armed=N/1`（N≤1）・`armed_true=0` | NOT RUN |

遷移ログの実出力（`tee` で保存したログから `HB遷移:` / `HB生値:` の行を**そのまま**貼る）:

```text
NOT RUN
```

判定コマンド（合否の正はこの出力）:

```bash
cd AR-hook
python3 tests/bench_log_check.py --verbose "$HOME"/arhook_verify_logs/run*.txt
echo "bench_log_check.py の終了コード: $?"
```

記入ルール:

- 実測していない欄は `NOT RUN` のまま残す（空欄にしない・推測で埋めない）。
- 「偽 armed」は `bench_log_check.py` の `fake_armed=N/1` をそのまま転記する（手計算しない）。
- 誤停止は `bench_check.py` の終了コード 2 と `⚠ 安全停止: ...` 行の有無で判断する。
- 不合格だった場合は**コードを直さず**、原因候補（配線・終端・多重起動・RTS-CTS・
  `ARHOOK_HB_ALLOWED_COMPONENTS` の許容 component・REF と離陸地点の差）と次の処置を
  [REAL_MACHINE_VERIFY.md](REAL_MACHINE_VERIFY.md) §6・§8.1 の備考に残す。

### 1.4 姿勢 stale で自動追従が止まり、目標保持、警告は毎秒 1 回

**期待**: MAVLink `ATTITUDE` を目標姿勢に使う経路で、最終受信から 100 ms を超えたら
自動目標の更新と setpoint 送信を止め、前回目標を保持する。警告は 1 秒に 1 回だけ。

| 根拠 | 内容 |
|---|---|
| `attitude_freshness.py` L20 | 既定しきい値 100 ms |
| `attitude_freshness.py` L30-56 | 環境変数 `ARHOOK_ATTITUDE_STALE_TIMEOUT_MS`（不正値は既定へ） |
| `AR-hook1.py` L266-271 | しきい値と警告間隔 1.0 s で `AttitudeFreshness` を生成 |
| `AR-hook1.py` L1423 | `ATTITUDE` の seq 更新時に `mark_received()`（`time.monotonic()`） |
| `AR-hook1.py` L2161-2173 | ATTITUDE フォールバックか（Motive 直接変換時は対象外）と stale 判定 |
| `AR-hook1.py` L2263-2272 | stale 時は `commit_target_command()` を呼ばず setpoint も送らない。`warning_due()` で 1 秒制限 |
| `attitude_freshness.py` L134-144 | `is_stale()`（未受信も True、境界は「超えたら」） |
| `attitude_freshness.py` L146-155 | `warning_due()`（初回 True、以降 1 秒間隔） |
| `AR-hook1.py` L1222-1229 | 判定の切り出し（試験可能な純関数） |
| CSV | L2711-2712（値）、L2812-2813（行）、L2923-2924（ヘッダー） |

**判定: OK（机上 + 自動試験）**

- 自動試験: `test_stale_attitude_holds_target_and_limits_warning`
  - 50 ms: stale でない / 110 ms: stale
  - 2.5 秒間 5 ms 周期で回して警告 3 回（1 秒に 1 回）
  - stale 中に `target` が変化しない
  - ATTITUDE 復帰後に目標更新が再開
- 備考: stale 分岐では `cargo_detected` の更新とロストタイマー開始も行わない。
  目標保持としては安全側だが、CSV の `Cargo_Detected` は最後の検出状態のままになる（5.8）。

### 1.5 検出ロスト時の保持/減衰と最大保持時間、復帰条件

**期待**: マーカー未検出になると 1.0 秒は直前目標を保持し、その後 0.15 m/s で現在位置（水平）へ減衰する。
高度指令は保持する。検出が戻れば即座に通常追従へ復帰し、ロスト経過時間はリセットされる。

| 根拠 | 内容 |
|---|---|
| `AR-hook1.py` L78-79 | `TARGET_LOST_HOLD_S = 1.00`、`TARGET_LOST_DECAY_MPS = 0.15` |
| `AR-hook1.py` L1613-1666 | 検出ロスト処理（経過時間の記録 → 保持/減衰 → 送信判定） |
| `AR-hook1.py` L1629 | 一度もカメラ追従していない場合はロスト処理を行わない（離陸直後の目標を動かさない） |
| `AR-hook1.py` L1636-1637 | 初回ロスト時刻を `time.monotonic()` で記録し経過時間を計算 |
| `AR-hook1.py` L1608 | `source="camera"` で追従できたときにロスト時刻をリセット（復帰） |
| `target_limiter.py` L233-254 | `lost_target_desired()`: 経過 ≤ 保持時間なら保持、超過なら減衰 |
| `target_limiter.py` L204-230 | 減衰は水平のみ現在位置へ、z は前回値保持 |
| CSV | L2768-2771（値）、L2931-2933（ヘッダー） |

**判定: OK（机上 + 自動試験）**

- 自動試験: `test_marker_lost_hold_decay_and_recovery_with_dummy_csv`
  - ダミー CSV 再生（0.025 s 周期）で 1.025 s まで完全保持
  - 1.1 s で減衰開始、1 フレームの移動量 ≤ 0.15/40 = 0.00375 m
  - 全ロストフレームで高度（z）不変
  - 2.0 s の検出復帰で `source=camera`・ロスト時刻 None・目標更新再開
  - 2.1 s の再ロストは新しい保持時間からやり直し（即減衰しない）
  - 送信回数 = ロストフレーム数（GUIDED かつ離陸後のみ）
- 既存試験: `test_target_limiter.py::test_lost_hold_then_decay`

### 1.6 yaw の設定値とバリデーション（9c2a5）

**期待**: yaw は `TARGET_YAW_DEG`（既定 0.0=北）に取付ヨーオフセットを加えた固定値で送信し、
環境変数の不正値・範囲外は起動時に拒否する。type_mask で yaw 有効 / yaw rate 無効を明示する。

| 根拠 | 内容 |
|---|---|
| `AR-hook1.py` L88-90 | `TARGET_YAW_DEG = 0.0`、環境変数名 `AR_HOOK_TARGET_YAW_DEG` |
| L99-116 | `_env_float_param()`: 数値でない・非有限・範囲外は `sys.exit` |
| L119-136 | `_env_mask_param()`: 16 進表記可、0〜0xFFFF の範囲チェック |
| L139-142 | 起動時に yaw 0〜360 deg、MASK を読み込み、設定ソースを保持 |
| L171 | `TARGET_YAW_SEND_DEG = TARGET_YAW_DEG + CAMERA_MOUNT_YAW_OFFSET_DEG` |
| L1019-1032 | `send_setpoint()`: yaw[deg] をロック取得前に `math.radians()` で変換し `comm.setpoint(yaw_rad=...)` |
| L1037-1060 | `send_local_target()` が常に `TARGET_YAW_SEND_DEG` を渡す |
| L83 | `MASK = 0x09F8`（bit0-2=0: 位置有効、bit10=0: yaw 有効、bit11=1: yaw rate 無効） |

**判定: OK（机上 + 自動試験）**

- 自動試験: `test_yaw_validation_and_send_path`
  - `TARGET_YAW_SEND_DEG == TARGET_YAW_DEG + 取付オフセット`
  - yaw=180 が通り、-1 / 360.1 / abc / nan / inf が拒否される
  - MASK が 0x0DF8 の 16 進指定で通り、70000 / -1 / abc が拒否される
  - `send_setpoint(yaw_deg=180)` が π rad、既定が `TARGET_YAW_SEND_DEG` を送る
- 既存試験: `test_mav_send_lock.py::test_wrappers_send_expected_frames`

### 1.7 送信直列化（95501）

**期待**: シリアル書き込みは通信部の 1 本の `_send_lock` で直列化され、AR-hook1.py から生の
`m.mav.*_send` を呼ばない。

| 根拠 | 内容 |
|---|---|
| `mavlink_comm.py` L177 | `self._send_lock = threading.Lock()`（1 本だけ） |
| `mavlink_comm.py` L468-489 | `_send()` が `with self._send_lock` 内で送信 |
| `mavlink_comm.py` L436-466 | `takeoff()` / `setpoint()` は `_send()` 経由 |
| `AR-hook1.py` L977-984 | 送信は通信部 API 経由、`io_lock` 保持中に送信しない方針 |
| `AR-hook1.py` L1014-1032 | 送信ラッパー（takeoff / setpoint） |
| `AR-hook1.py` L1037-1060 | ローカル目標 → 緯度経度・home 相対高度の変換を集約 |

**判定: OK（机上 + 自動試験）**

- 自動試験: `test_send_serialization_is_centralized_in_comm`（AST で生送信・二重ロックが無いこと）
- 既存試験: `test_mav_send_lock.py`（4 項目成功、実送信 40Hz+20Hz で混線なし）

### 1.8 オフセット誤差のクランプ・レート制限

**期待**: 計測オフセットが毎フレーム再注入されても、目標の水平偏差は 1.20 m、
1 フレームの移動量は 0.0125 m（0.50 m/s @40 Hz）、高度は上昇 0.30 / 下降 0.20 m を超えない。
NaN などの異常計測では前回目標を維持する。

| 根拠 | 内容 |
|---|---|
| `AR-hook1.py` L69-75 | 速度・偏差・高度上限の設定 |
| `AR-hook1.py` L1536-1611 | `commit_target_command()` が唯一の目標更新入口（クランプ → レート制限） |
| `target_limiter.py` L44-96 | 水平半径・高度非対称クランプ |
| `target_limiter.py` L99-125 | 1 フレームの移動量制限 |
| `target_limiter.py` L128-201 | クランプ → レート制限の順序、NaN 時は前回目標 |
| `AR-hook1.py` L1574-1608 | 作動状況を `target_limit_log` に記録（CSV へ） |
| CSV | L2925-2933 |

**判定: OK（机上 + 自動試験）**

- 自動試験: `test_offset_injection_is_bounded_by_clamp_and_rate_limit`
  - 60 秒・計測遅れ 2 フレーム・+0.05 m/frame の再注入で
    `max_step ≤ 0.0125`、`max_deviation ≤ 1.20`、`max_cargo_deviation ≤ 1.20`
  - 対照実験（制限なし）では 10 m 以上発散 → 検出力あり
  - 高度 +3.5 m 要求 → Down 上限 -0.8 m、-4.0 m 要求 → 上昇上限 -1.3 m で頭打ち
- 既存試験: `test_target_limiter.py` 12/12、`simulate_target_limits.py` 成功

### 1.9 机上確認サマリ（確認項目・期待・実測結果）

| # | 確認項目 | 期待挙動 | 机上結果 | 実測・根拠 |
|---|---|---|---|---|
| 1 | GUIDED 以外の setpoint | 送らない | OK | 3 経路のゲート + `test_guided_gating...`（setpoint 0 回） |
| 2 | 離陸指令（既定） | スペースキーで 1 回だけ。確定 GUIDED かつ確定 armed が前提 | OK | `test_space_takeoff.py`（4 連打で 1 回、非 GUIDED / 未 armed は 0 回、理由を 1 行表示） |
| 2b | 自動離陸（`AR_HOOK_AUTO_TAKEOFF=1`） | GUIDED + armed + 3 秒後のみ 1 回。既定は無効 | OK | `test_auto_takeoff_is_disabled_by_default` / `test_auto_takeoff_can_be_enabled_by_env` / `test_takeoff...` |
| 3 | ディスアーム | 停止 + CSV 保存 | OK | `test_disarm...`（running=False、CSV 2 行・列一致） |
| 4 | ATTITUDE stale | 追従停止・目標保持・警告 1 Hz | OK | `test_stale...`（警告 3 回 / 2.5 s、目標移動 0 m） |
| 5 | 検出ロスト | 1.0 s 保持 → 0.15 m/s 減衰・高度保持・復帰 | OK | ダミー CSV 再生試験（1.025 s 保持、1.1 s 減衰、2.0 s 復帰） |
| 6 | yaw | 固定値・範囲チェック・rad 変換 | OK | `test_yaw...`（180→π、不正値は SystemExit） |
| 7 | 送信直列化 | `_send_lock` 1 本・生送信なし | OK | `test_send_serialization...` + `test_mav_send_lock.py` |
| 8 | オフセット誤差 | クランプ・レート制限内 | OK | `test_offset...`（step ≤ 0.0125、偏差 ≤ 1.20、対照は発散） |
| 9 | GPS_INPUT 供給 | 既定は送らない。有効時のみ 15Hz。二重送信しない | OK（SITL / モック） | `test_gps_supplier.py`（無効時 0 件・15Hz 仮想時計）、`python3 tests/verify_sitl.py --only gps_input`、§1.11 |

---

### 1.10 離陸後の自動移動（`AR_HOOK_AUTO_START`）

**既定は無効**（`AR_HOOK_AUTO_START=0`）。無効時は `auto_start_update()` が常に
`False` を返し、`target` も setpoint も変更しません（従来どおり離陸後すぐカメラ追従）。

有効時（`AR_HOOK_AUTO_START=1`）の条件・中断条件・タイムアウト:

| 項目 | 内容 |
|---|---|
| 開始条件 | GUIDED + 確定 armed を検出（`TAKEOFF_WAIT`）、離陸高度到達（`AUTO_TO_START`） |
| 目標 | `EXPERIMENT_START_LAT/LON`（既定 `36.0757693, 136.2132945`）と、離陸地点から `EXPERIMENT_START_HEIGHT_ABOVE_TAKEOFF`（既定 **1.50 m**。離陸高度 `TAKEOFF_ALT` と整合するよう 1.10 から変更） |
| 更新経路 | `auto_start_update()` → `commit_target_command(source="auto_start")` → `send_local_target()`。クランプ（水平 1.20 m / 上 0.30 m / 下 0.20 m）とレート制限（0.50 m/s）を必ず通す |
| カメラ抑止 | `TAKEOFF_WAIT` 〜 `ARRIVED` はカメラ経路の `target` 更新と setpoint 送信を抑止（理由は CSV の `Auto_Start_Phase`） |
| 到着判定 | 水平距離 ≤ `AR_HOOK_AUTO_START_ARRIVE_XY_M`（0.15 m）**かつ** 高さ差 ≤ `AR_HOOK_AUTO_START_ARRIVE_Z_M`（0.10 m）を `AR_HOOK_AUTO_START_ARRIVE_FRAMES`（2）フレーム連続。到着ログは 1 回だけ |
| タイムアウト | `AR_HOOK_AUTO_START_TIMEOUT_S`（30 秒）。超過時は `TIMEOUT` へ移り、移動を中止して現在の目標を保持（警告 1 回）。**降下・着陸・モード変更は送らない** |
| 中断条件 | GUIDED 解除 / disarm / リンク切断 / `running=False`。検出した時点で `ABORTED` へ移り、以後は移動しない。既存の送信停止・終了処理（CSV 保存）を優先する |
| 再進入 | GUIDED を外して再び GUIDED+armed になると `TAKEOFF_WAIT` からやり直す（既存の再離陸と同じ） |

- 実装は `AR-hook1.py` の `auto_start_on_guided_armed()` /
  `auto_start_on_takeoff_reached()` / `auto_start_update()` / `auto_start_abort()` に集約。
- モード遷移要求（GUIDED への変更要求）・arm/disarm・着陸指令は一切送りません。
- 机上検証は `test_auto_start.py`（ハードウェア不要）と
  `python3 tests/verify_sitl.py --only auto_start`（ArduPilot SITL）で行います。

### 1.11 GPS_INPUT 供給（1 ポート運用 / `AR_HOOK_GPS_INPUT_ENABLE`）

**期待（既定 = 安全側）**: GPS_INPUT を送らない。明示的に
`AR_HOOK_GPS_INPUT_ENABLE=1` を指定したときだけ、Motive 剛体 ID=1 の位置から
15Hz で送る。ArUco 誘導・離陸・キーボードの判定は変えない。

| 根拠 | 内容 |
|---|---|
| `AR-hook1.py` `GPS_INPUT_ENABLED` | `_env_flag_param("AR_HOOK_GPS_INPUT_ENABLE", 0)`。不正値は起動時に `SystemExit` |
| `AR-hook1.py` `publish_gps_input_pose()` | 剛体 ID=1 のみ供給部へ渡す。供給部が無効なら `False` を返すだけで送信しない |
| `gps_supplier.GpsInputSupplier.start()` | 無効時は `False` を返し、スレッドも作らない。有効時は 15Hz 送信スレッド 1 本 |
| `MavlinkComm.gps_input()` | 他の送信と同じ `_send_lock` 内で 1 メッセージ。`io_lock` 保持中に呼ばない |
| `finalize_shutdown()` | 「GPS 供給部 stop → `comm.stop()` → `save_csv()`」。送信中にシリアルを閉じない |
| 送信失敗 | 供給部スレッド内で捕捉し、1 秒に 1 回だけ警告。ArUco 誘導スレッドは停止しない |
| Motive 未受信 | 位置が来るまで送らない（0 件）。途絶時は最後の 1 件を保持して送り続ける（§5.11） |

- **二重送信の禁止**: 有効時は `send_GPS3.py` を同時に動かさない。同じ Pixhawk への
  2 系統の GPS_INPUT は EKF を混乱させる。プロセス検知は行わない（運用で排他）。
  起動ログに `⚠ GPS_INPUT: send_GPS3.py を同時に動かさないでください...` を表示する。
- 自動試験: `test_gps_supplier.py`（生成フィールド・速度平滑化・15Hz 仮想時計・
  無効時に送信 API が呼ばれないこと・Motive→供給部の ID1 限定・終了順）。
- SITL: `python3 tests/verify_sitl.py --only gps_input`（15Hz・45 件・位置維持）。
- **実機未確認（NOT RUN）**: Pixhawk 実機での GPS_INPUT 採用（`GPS_TYPE` / EKF 設定）、
  Motive 実データでの位置一致、`send_GPS3.py` との排他運用。

### 1.12 GUIDED setpoint の定期再送（`AR_HOOK_SETPOINT_RESEND_HZ` / GUID_TIMEOUT 対策）

**期待**: GUIDED かつ離陸高度到達後（`initial_target_set=True`）は、キー入力も
カメラ検出も無い間も、`control_loop` が現在 target を **既定 5Hz（0.2 秒周期）**で
再送する。これにより ArduPilot の GUIDED 目標タイムアウト（`GUID_TIMEOUT`）が
成立しない。**既定値（5Hz）とカメラ経路の 40Hz は変更しない**。target は変更しない
（`commit_target_command()` は呼ばない）。

| 根拠 | 内容 |
|---|---|
| `AR-hook1.py` `SETPOINT_RESEND_HZ` | `_env_float_param("AR_HOOK_SETPOINT_RESEND_HZ", 5.0, 範囲 0〜20)`。0 で無効、範囲外・数値でない値は起動時に `SystemExit` |
| `AR-hook1.py` `SETPOINT_RESEND_INTERVAL_S` | `1/Hz`（既定 0.2 s）。0 のとき `inf`（再送しない） |
| `AR-hook1.py` `resend_target_if_due()` | 可否は `can_send_guided_setpoint()` を経由（GUIDED 以外・未離陸・home 未確定では送らない）。送るのはクランプ済み `target` を `send_local_target()` に渡すだけ |
| `send_local_target()` | 送信後に最終送信時刻 `_last_setpoint_sent_s` を `io_lock` 配下で更新（唯一の書き換え元） |
| `control_loop()` | ループ末尾（50 ms 周期）で `resend_target_if_due(comm)` を呼ぶ。キー入力やカメラが直近に送っていればスキップ（二重送信しない） |
| 対象外 | 40Hz のカメラ経路・クランプ既定値・GUIDED へのモード変更要求は変更しない |

- 周期と `GUID_TIMEOUT` の関係: 0.2 s 周期は現行 `GUID_TIMEOUT=3.0 s` の **1/15**、
  `setup_AR-hook1.py` が投入する 30.0 s の **1/150**。再送が 1〜2 回失敗しても
  3.0 s 以内に 14 回以上送れるため、キーから手を離しても目標は途切れない。
- 自動試験: `test_setpoint_resend.py`（既定 5Hz・0.2 s 周期・キー入力なしで送信・
  キー／カメラ直後は重複送信しない・GUIDED 以外／未離陸／home 未確定で送らない・
  0 で無効・範囲外で起動時エラー・`GUID_TIMEOUT` との周期計算）。
- SITL: `python3 tests/verify_sitl.py --only setpoint_resend`（キー・カメラを起動せず 4 秒間で
  20 件・実測 4.8Hz・最小間隔 0.201 s・target 不変・直後再送のスキップ）。
- **実機未確認（NOT RUN）**: 実機 Pixhawk の `GUID_TIMEOUT` 実値と、キー操作だけの
  運用でタイムアウトが成立しないことは未確認です。

### 1.13 カメラ無し検証モード（`--no-camera` / `AR_HOOK_NO_CAMERA`）

**期待**: カメラを接続していない環境でも、**カメラ初期化で止まらずに** MAVLink・
GUIDED 制御・キーボード・`GPS_INPUT`・CSV 記録だけを動かせる。**既定は無効（`0`）**で、
何も指定しなければ従来動作（対話 3 と `camera_tracker_loop`）が 1 ビットも変わらない。
フェイルセーフ側の判定（GUIDED 以外では送らない・スペースキー離陸は 1 回だけ・
ディスアームで停止・CSV 保存）は**このモードでも同じコードを通る**。

| 根拠 | 内容 |
|---|---|
| `AR-hook1.py:239-242` | `NO_CAMERA_ENV_VAR = "AR_HOOK_NO_CAMERA"` / `NO_CAMERA_ENABLED, NO_CAMERA_SOURCE = _env_flag_param(..., 0)`。既定 `False` |
| `AR-hook1.py:184-197` | `_env_flag_param()`: `1/true/yes/on` が真、`0/false/no/off` が偽、それ以外は `sys.exit` で起動時エラー |
| `AR-hook1.py:1250-1260` | `build_arg_parser()` の `--no-camera`（`action="store_true"`、既定 `False`）。`--sitl` 等と併用可 |
| `AR-hook1.py:4102-4116` | 有効時は `show_camera_window = False` / `stream_camera = False` に固定し、対話 3 を出さない。`ℹ カメラ追従: 無効（…）` を 1 行表示 |
| `AR-hook1.py:2546-2554` | `_run_no_camera_wait_loop()`（0.1 s 周期で `running=False` を待つ）。`camera_tracker_loop` の代わりにメインスレッドで実行 |
| `AR-hook1.py:4152-4156` | 分岐は `main()` 内の 1 箇所だけ。`monitor_vehicle` / `record_data` / `control_loop` / `GpsInputSupplier` / `finalize_shutdown` は従来どおり |

- 起動: `cd AR-hook && AR_HOOK_NO_CAMERA=1 python3 AR-hook1.py` / `python3 AR-hook1.py --no-camera`
- **動く**: MAVLink 受信・GUIDED/armed 判定、キーボード setpoint（`u/m/h/l/w/z/t`）と定期再送、
  スペースキー離陸、`GPS_INPUT`（`AR_HOOK_GPS_INPUT_ENABLE=1` のとき）、CSV 記録、Ctrl+C / ディスアームでの終了と CSV 保存
- **動かない**: ArUco 検出・カメラ追従（`camera_tracker_loop` を実行しない）、カメラ映像の対話（対話 3）、
  本体画面表示 / SSH 配信、`cv2` / Picamera2 の初期化（`cv2` を一切触らない）
- **CSV**: 173 列のまま（列の追加・削除・改名はしない）。カメラ由来の列は未検出の `nan` / `0` になる
- **用途**: カメラ無しで「離陸 → 手動キー → `GPS_INPUT` → 終了・CSV 保存」を確認する検証用。
  **本番の追従実験には使わない**（追従しないため ArUco 誘導の確認にはならない）
- 自動試験: `test_no_camera_mode.py`（29 件）。既定（`NO_CAMERA_ENABLED=False` / `NO_CAMERA_SOURCE="デフォルト"` /
  `--no-camera` の既定 `False`）、フラグ・環境変数の有効/無効、不正値の起動時 `SystemExit`、
  `main()` 経路（対話 3 を出さない・`_run_no_camera_wait_loop` を実行・`monitor_vehicle`/`record_data`/`control_loop`
  を起動・`finalize_shutdown` で CSV 保存）、`cv2`/ArUco 非初期化、CSV 173 列の不変、キーボード setpoint の継続を検証
- **未検証（NOT RUN）**: 実機 Pixhawk でのカメラ無し運用（`--no-camera` で離陸・キー操作・`GPS_INPUT`）は実施していません。
  文書 `手動誘導マニュアル.md` §3.6 / §11.5 に手順のみ記載しています。

## 2. 注入試験（ハード無しで自動化）

**実行**:

```bash
cd AR-hook
python3 tests/test_failsafe_injection.py      # 10 項目
python3 -m pytest -q tests/test_failsafe_injection.py  # 10 passed
python3 tests/bench_failsafe_check.py --offline        # 既存テストを含めて一括
```

**結果: 10/10 PASS**（最終実行: `✓ 注入試験成功: 10/10 件`）

| # | 注入ケース | 注入方法（モック） | 期待挙動 | 試験関数 | 結果 |
|---|---|---|---|---|---|
| 1 | Motive UDP 停止 | 姿勢履歴の最終サンプルから 200 ms 後のフレーム時刻を与える。受信タイムアウトも模擬 | 補間不能 → ATTITUDE フォールバック。ATTITUDE も古ければ追従停止・保持。受信ループは停止しない | `test_motive_udp_stop_falls_back_to_attitude` / `test_motive_udp_listener_survives_receiver_stop` | PASS |
| 2 | ATTITUDE 供給停止 | `AttitudeFreshness` の時計を進め、受信を止める（100 ms 超） | 自動追従停止・目標保持・setpoint 停止・警告 1 秒 1 回・復帰で再開 | `test_stale_attitude_holds_target_and_limits_warning` | PASS |
| 3 | マーカー未検出 | ダミー CSV（検出/未検出の時系列）を本番の `commit_target_command` / `update_target_on_detection_lost` に再生 | 1.0 s 保持 → 0.15 m/s 減衰（高度保持）→ 検出復帰で自動復帰 | `test_marker_lost_hold_decay_and_recovery_with_dummy_csv` | PASS |
| 4 | オフセット誤差 | 計測遅れ 2 フレーム + 東 +0.05 m/frame を毎フレーム再注入 | 水平偏差 ≤ 1.20 m、1 フレーム ≤ 0.0125 m、高度非対称上限内。制限なしは発散 | `test_offset_injection_is_bounded_by_clamp_and_rate_limit` | PASS |
| 5 | GUIDED 以外の送信 | `guided_mode_active` を False にして実関数を呼ぶ | setpoint 0 回（3 経路とも） | `test_guided_gating_blocks_all_setpoint_paths` | PASS |
| 6 | 離陸条件 | GUIDED/armed/時刻をスクリプト化した HEARTBEAT | GUIDED + armed + 3 秒後のみ 1 回 | `test_takeoff_requires_guided_armed_and_3_seconds` | PASS |
| 7 | ディスアーム | armed=True → False の HEARTBEAT | 停止 → `comm.stop()` → CSV 保存 | `test_disarm_stops_and_csv_is_saved` | PASS |
| 8 | yaw | 環境変数の正常値・不正値、送信値 | 範囲チェックと rad 変換 | `test_yaw_validation_and_send_path` | PASS |
| 9 | 送信直列化 | AST 解析 + 通信部のロック定義 | 生送信なし、`_send_lock` 1 本 | `test_send_serialization_is_centralized_in_comm` | PASS |
| 10 | （回帰）既存 4 テスト | 既存のまま実行 | 鮮度・目標制限・通信・座標変換が壊れていない | `test_attitude_freshness` 他 | PASS |

### 2.1 注入試験の判定値（実測）

| 項目 | 実測値 |
|---|---|
| ATTITUDE stale 警告回数（2.5 秒間、5 ms 周期） | 3 回（0.11 / 1.11 / 2.11 s） |
| stale 中の目標移動 | 0.0 m |
| ロスト保持の一致 | 1.025 s まで完全一致（差 < 1e-12 m） |
| 減衰 1 フレーム | ≤ 0.00375 m（0.15 m/s ÷ 40 Hz） |
| ロスト中の高度変化 | 0.0 m |
| オフセット注入の最大 1 フレーム移動 | ≤ 0.0125 m |
| オフセット注入の最大水平偏差 | ≤ 1.20 m |
| 制限なし対照実験の最終偏差 | > 10 m（発散） |
| 離陸指令時刻 | 3.0 s 超の最初の HEARTBEAT（3.0 < t ≤ 3.2） |
| 離陸回数 | 1 回（armed のみ / GUIDED のみは 0 回） |
| ディスアーム後の `running` | False |
| CSV ヘッダー列数 = データ列数 | 一致（試験で検査） |

### 2.2 試験の限界（モックである点）

- Motive UDP は実 Motive ではなく、有効な `RBPS` パケット 1 個をフェイクソケットから
  受信させ、その後タイムアウトさせる。「受信 → 履歴保存 → 補間 → 途絶で None」まで確認。
  補間途絶の判定は `_camera_pose_at_frame_time()` を直接呼んで確認している。
- ATTITUDE は `AttitudeFreshness` の時計を差し替えて停止を再現している。
  実際の MAVLink 受信停止（リンクは生きている）ではない。
- マーカー未検出はダミー CSV の再生であり、実画像の ArUco 検出は通していない。
- 離陸・ディスアームは `ScriptedComm` の HEARTBEAT によるモックで、Pixhawk の実挙動ではない。

---

## 3. 中断手順の机上確認（操作別）

**重要**: AR-hook は「停止（プロセス終了）」と「機体の停止（着陸・ディスアーム）」を分けて考えます。
`q` / Ctrl+C は AR-hook を止めるだけで、機体を着陸・ディスアームさせる指令は送りません。

| 操作 | 機体（Pixhawk）の挙動 | AR-hook の挙動 | 記録（CSV / 映像）への影響 | 根拠 | Pixhawk 側設定への依存 |
|---|---|---|---|---|---|
| **GUIDED 解除**（送信機のモードスイッチで STABILIZE / LOITER 等へ） | パイロットのモードに従う。Guided 目標は追従しない | HEARTBEAT の `custom_mode` 変化を検出し、`guided/takeoff_sent/takeoff_reached/initial_target_set` をリセット（L1404-1405）。setpoint は送らない（L1063-1081） | 記録は継続。CSV は目標値の更新が止まる。MP4 はローカル表示時のみ継続 | L1393-1405, L2319-2329, L2639-2648 | モード番号・スイッチ割当は機体設定依存 |
| **ディスアーム**（送信機または GCS） | モータ停止（空中なら落下） | armed=True→False を検出して `running=False`（L1406-1408）。カメラ/制御ループ終了 → `comm.stop()` → `save_csv()`（L3019-3031） | CSV は終了時点まで保存。MP4 はローカル表示時のみ release（L2560-2562）。行が無い場合は「⚠ 記録なし」 | L1406-1408, L3019-3031 | ディスアーム手段（RC スイッチ / GCS / 自動）は機体設定依存。手段別の可否は §3.3 |
| **q キー** | 変化なし（armed / GUIDED のまま）。setpoint が途絶える | `control_loop` が `running=False`（L2585）。AR-hook は終了し CSV 保存 | CSV 保存。映像は終了（MP4 はローカル表示時のみ確定） | L2585, L3019-3031 | **AR-hook は着陸・ディスアームをしない。** 空中で押すと GUIDED のまま指令が止まる。GUID_TIMEOUT の挙動は 5.1 |
| **Ctrl+C** | 変化なし（armed / GUIDED のまま） | `KeyboardInterrupt` → finally（L3017-3031）。端末設定は `control_loop` の finally で復元（L2650-2651） | q と同じ（CSV 保存） | L3017-3031, L2650-2651 | q と同じ。空中での使用は非推奨 |
| **RC オーバーライド**（プロポのスティック操作 / モード変更 / フェイルセーフ） | **Pixhawk が判断**する。モード変更なら GUIDED 解除と同じ。GUIDED 内のスティック介入可否は `GUID_OPTIONS` / RC 設定依存 | AR-hook は RC を読まない。HEARTBEAT のモード・armed 変化だけを見る。GUIDED のままなら setpoint を送り続ける | モードが変われば GUIDED 解除と同じ。armed が落ちればディスアームと同じく CSV 保存 | L1382-1408（観測のみ） | **Pixhawk 側設定依存**（RCx_OPTION、GUID_OPTIONS、FS_*、GUID_TIMEOUT）。AR-hook からは変更しない |
| （参考）MAVLink リンク切断 | 変化なし（Pixhawk 側のフェイルセーフ設定に従う） | `link_lost` を検出して終了（L1382-1384）→ `comm.stop()` → `save_csv()` | CSV 保存。映像終了 | L1382-1384, L3019-3031 | Pixhawk の FS_* 設定依存 |
| （参考）`kill -9` / 電源断 | 変化なし | finally が走らない | **CSV は保存されない**（5.6） | L3019-3031 が走らない | — |

### 3.1 中断手順の推奨（運用）

1. まず **着陸**（GUIDED の LAND またはパイロット操作）させる。
2. 着陸後に **ディスアーム**する（AR-hook は自動終了し CSV 保存）。
3. 最後に `q` または Ctrl+C で AR-hook を終了する（すでに終了していれば不要）。
4. 空中で `q` / Ctrl+C を使うのは、CSV を残す目的以外では避ける。
5. RC オーバーライドで GUIDED を抜けた場合は、AR-hook は自動で止まらない（記録は継続）。
   必要ならディスアーム後に AR-hook を終了する。

### 3.2 GUIDED 再進入時の注意（未確認・要検討）

非 GUIDED で `takeoff_sent` がリセットされるため、**`AR_HOOK_AUTO_TAKEOFF=1` のときは、
空中で GUIDED を抜けて再度 GUIDED + armed に戻すと、3 秒後に再び
`MAV_CMD_NAV_TAKEOFF(1.50 m)` が送られる**（L1404-1405, L1400-1402）。
既定（`AR_HOOK_AUTO_TAKEOFF=0`）では自動離陸自体を行わないため、この再送は起きません。
本確認では仕様として記録し、実機での影響（降下指令になるか）は未確認（5.2）。

### 3.3 アームとディスアームの手段別可否表（Pixhawk 側の挙動）

**背景**: 運用要件は「**送信機でいつでもアームを切れる（ディスアーム）ようにしておく**」こと。
ArduPilot のソースを確認した結果、**現行パラメータのままでこの要件は満たされています**
（送信機のアームスイッチ `RC9_OPTION=153` によるディスアームは、モード・飛行状態を問わず受け付けられる）。
一方、**GUIDED では送信機からアームすることはできません**（設計どおり。アームは GCS から行う）。

現行値の出典は [`setup_AR-hook1.py`](../setup_AR-hook1.py) の `PARAMS` です。

| パラメータ | 値 | 意味 | 出典 |
|---|---|---|---|
| `RC9_OPTION` | **153** | `ArmDisarm`（送信機のアーム／ディスアームスイッチ） | `setup_AR-hook1.py:255` |
| `ARMING_RUDDER` | **0** | ラダーアーミング**無効**（スティックでのアーム／ディスアームは不可） | `setup_AR-hook1.py:297` |
| `FS_THR_ENABLE` | **3** | スロットルフェイルセーフ = Enabled always Land | `setup_AR-hook1.py:238` |
| `GUID_OPTIONS` | **64** | bit6 のみ（`WPNavUsedForPosControl`）。**bit0（送信機からのアーム許可）は無効** | `setup_AR-hook1.py:149-155` |
| `ARMING_SKIPCHK` | **2097070** | 実効チェックは INS と RC Channels のみ | `setup_AR-hook1.py:296` |

**手段別の可否（現行設定・GUIDED 運用時）**

| 手段 | 可否 | 根拠（ファイル:行） | 制約・備考 |
|---|---|---|---|
| **GCS アーム**（MAVLink / DDS） | **可**（GUIDED でも常に許可） | `ArduCopter/mode_guided.cpp:118-128`（`ModeGuided::allows_arming`）/ `libraries/AP_Arming/AP_Arming.h:172-174`（`method_is_GCS()` は **MAVLINK と DDS のみ** True） | 本運用のアーム手段（[手動誘導マニュアル.md](手動誘導マニュアル.md) §4.4）。実効チェックは `ARMING_SKIPCHK=2097070` により INS と RC Channels のみ |
| **送信機アーム**（`RC9_OPTION=153`） | **不可**（GUIDED では） | `ArduCopter/mode_guided.cpp:118-128`（**AUXSWITCH / RUDDER は `GUID_OPTIONS` bit0 が必要**）/ `setup_AR-hook1.py:155`（`GUID_OPTIONS=64` = bit6 のみ） | 実測事象の再現（§3.5）。GUIDED 以外のモードでは各モードの `allows_arming` に従う。bit0 を立てる（65）のは「選択肢」で既定にしない（§3.3.2） |
| **GCS ディスアーム** | **可（地上のみ）／不可（飛行中）** | `ArduCopter/AP_Arming_Copter.cpp:789-810`（GCS の disarm は `!land_complete` で拒否） | 着陸後は可。**空中で GCS から切ることはできない** |
| **送信機ディスアーム**（`RC9_OPTION=153`、アームスイッチ OFF） | **可（いつでも）** | `libraries/RC_Channel/RC_Channel.cpp:1076-1082`（`AP::arming().disarm(Method::AUXSWITCH)`）/ `AP_Arming_Copter.cpp:789-810`（制限対象は **GCS と RUDDER のみ**で AUXSWITCH は対象外） | モード・飛行状態を問わない。**空中で切るとモータ停止＝落下**。AR-hook は `✓ ディスアーム検出` で終了し CSV を保存（`AR-hook1.py:2025-2028`） |
| **ラダーディスアーム** | **不可**（無効化されている） | `setup_AR-hook1.py:297`（`ARMING_RUDDER=0`） | `ARMING_RUDDER=2`（ArmDisarm）等にすれば可だが、本運用の既定にはしない（スティック誤操作でのアームを避ける） |
| **緊急停止**（`RCx_OPTION=31` Motor Emergency Stop） | **任意**（現行設定では未割当） | ArduPilot `libraries/RC_Channel` の `Option::MOTOR_ESTOP`（値 **31**。行番号はこの作業環境では未確認） | 空きチャンネルへの割当は**人間が GCS で行う**（本スクリプトの既定値は変更しない）。**飛行中に使うと落下**。プロペラ無しベンチでは有効（§3.4） |

- 本表の「可否」は **GUIDED でのアーム**と、**モードを問わないディスアーム**を分けて読んでください。
  同じ「送信機アーム」でも、GUIDED では不可・他モードでは可です。
- **AR-hook（`AR-hook1.py`）はアーム／ディスアームを送りません**（送信 API を持たない）。
  本表はすべて「人間の操作（GCS／送信機）」に対する Pixhawk の可否です（§1.2 の前提と同じ）。

#### 3.3.1 根拠の読み方（行番号と版）

- `ArduCopter/` と `libraries/` は **ArduPilot 本体のソース**です（本リポジトリには含まれません）。
  行番号は調査時点のもので、ファームの版が変わるとずれます。次のシンボルで grep してください。
  - `ModeGuided::allows_arming`（GUIDED のアーム可否）
  - `AP_Arming::method_is_GCS` / `method_is_scripting`（送信元の判定）
  - `AP_Arming_Copter::disarm`（ディスアームの拒否条件）
  - `Method::AUXSWITCH`（`RCx_OPTION=153` のアームスイッチ経路）
  - `Option::MOTOR_ESTOP`（`RCx_OPTION=31`）
- **本機のファーム版は未取得（NOT RUN）**です（[REAL_MACHINE_VERIFY.md](REAL_MACHINE_VERIFY.md) §8.2）。
  実機で確認するときは §3.5 の手順でパラメータ値と挙動を記録してください。
- したがって本節は「**机上（ソース）で確定した設計**」であり、実機での再現確認は §3.5 の NOT RUN 項目です。

#### 3.3.2 `GUID_OPTIONS` の bit0（値を 65 にする）場合 — 選択肢であり既定にしない

`GUID_OPTIONS` を **65**（bit0 = 送信機からのアーム許可 + bit6）にすると、
**GUIDED でも送信機からアームできる**ようになります。ただし本運用では**採用しません**（既定値は 64 のまま）。

| 観点 | 65 にした場合 | 現行（64） |
|---|---|---|
| 送信機アーム（GUIDED） | 可 | 不可（GCS からアームする） |
| 送信機ディスアーム | 可（変わらない） | 可 |
| リスク | GUIDED 中にアームスイッチへ触れると**意図せずアーム（モータ回転）**し得る。AR-hook は armed を検出するとスペース離陸の前提が揃うため、誤操作の余裕が減る | アームの経路が GCS の 1 系統に限定される（誤操作の余地が小さい） |

採用を検討する場合の条件（すべて満たすこと）:

1. プロペラを外したベンチで、送信機アーム／ディスアームの両方向を確認する。
2. アームスイッチに物理的なガード（カバー・ロック）を付ける。
3. [手動誘導マニュアル.md](手動誘導マニュアル.md) §2 の安全条件を再確認し、実施記録を残す。
4. 本チェックリスト §3.5 と同じ確認を、65 の条件でもう一度行う。

> **既定値の変更はしません。** `setup_AR-hook1.py` の `GUID_OPTIONS` は 64 のままです
> （`setup_AR-hook1.py:149-155`。`--no-guid-options` は 0 に戻すオプションで、65 にする手段は用意していません）。

### 3.4 任意の追加安全層: モータ緊急停止（`RCx_OPTION=31`）

「いつでも止める」手段を 1 系統増やしたい場合の**任意**の設定です。**本運用の必須要件ではありません。**

| 項目 | 内容 |
|---|---|
| パラメータ | `RCx_OPTION = 31`（Motor Emergency Stop）。`x` は**空きチャンネル**（人間が GCS で選ぶ） |
| 割当の実施者 | **人間（GCS の Full Parameter List / 送信機の設定）**。本書はチャンネル番号を推奨しません |
| スクリプトへの反映 | **しない**。`setup_AR-hook1.py` の既定値は変更しません（`RC7_OPTION=47` / `RC8_OPTION=48` / `RC9_OPTION=153` / `RC10_OPTION=56` / `RC11_OPTION=55` は現状のまま。`setup_AR-hook1.py:253-257`） |
| 効果 | モータ出力の即時停止（プロペラ無しベンチでは「回っているのが止まる」ことを確認できる） |
| 危険 | **飛行中に使うとモータが止まり落下する**。空中での用途は想定しない |
| 復帰 | スイッチを戻しただけでは回転は再開しない見込み（ラッチ）。**再アームが必要という理解だが、実機では NOT RUN**（§3.5 #8） |
| 既存割当との衝突 | `RC9_OPTION=153`（アームスイッチ）とは**別チャンネル**にする。同じチャンネルに 2 つの機能は設定できない |

- 割当後は GCS で `RCx_OPTION` の読み戻しを行い、値 31 とチャンネル番号を記録してください（§3.5 #8）。
- 割当てない場合、即時停止の手段は**送信機のアームスイッチ（`RC9_OPTION=153`）1 系統**です（§3.3）。

### 3.5 実機での確認項目（**NOT RUN**: 実施は人間のみ）

以下は**すべて未実施（NOT RUN）**です。本書では実測値を書きません。実施した人が結果を追記してください。
プロペラを外し、機体を固定して行います（[手動誘導マニュアル.md](手動誘導マニュアル.md) §2）。

| # | 確認項目 | 期待（机上の結論） | 状態 |
|---|---|---|---|
| 1 | `RC9_OPTION` の読み出し | **153** | **NOT RUN** |
| 2 | `ARMING_RUDDER` の読み出し | **0** | **NOT RUN** |
| 3 | `FS_THR_ENABLE` の読み出し | **3**（Enabled always Land） | **NOT RUN** |
| 4 | `GUID_OPTIONS` の読み出し | **64**（bit6 のみ。bit0 = 0） | **NOT RUN** |
| 5 | （参考）`ARMING_SKIPCHK` の読み出し | 2097070 | **NOT RUN** |
| 6 | **GCS で GUIDED → GCS でアーム → 送信機のアームスイッチを OFF** | `HB遷移: armed True->False ...` が出る → AR-hook が `✓ ディスアーム検出` を表示して終了し `✓ CSV保存完了` を出す（[手動誘導マニュアル.md](手動誘導マニュアル.md) §8・§9） | **NOT RUN** |
| 7 | 同条件で**送信機からアーム**を試す | **アームできない**（AR-hook 側は `armed False->False` のまま。GCS の Messages に拒否理由が出る想定）。**再現の記録であり不具合ではない** | **NOT RUN** |
| 8 | （任意）緊急停止スイッチを割当てた場合の動作 | プロペラ無しベンチでモータが即停止する。戻したときの復帰手順を記録する | **NOT RUN** |

パラメータの読み出しは書き込みを伴わない `--check` を使います（終了コード 0 = 一致 / 1 = 不一致 / 2 = 中止）。

```bash
cd AR-hook
# 全項目を読み取り専用で照合（書き込みなし）
python3 setup_AR-hook1.py --check
# 本表の 4 項目だけを読む（--only は --check と併用可。Write はしない）
python3 setup_AR-hook1.py --check --only RC9_OPTION,ARMING_RUDDER,FS_THR_ENABLE,GUID_OPTIONS
```

- #6 / #7 は**同じセッションで続けて行えます**（#6 のディスアームで AR-hook は終了するため、
  #7 は AR-hook を再起動してから、または GCS の Messages だけで確認してください）。
- #7 は「送信機からアームできない」ことの**記録**です。期待どおりの挙動であり、
  「不具合」として修正（`GUID_OPTIONS` を 65 にする等）しないでください（§3.3.2）。

### 3.6 B セッションの実機挙動（GUIDED タイムアウト / 偽 armed / リンク断）— 2026-12-02 発行 / **NOT RUN**

実験運用（GCS で GUIDED → arm → スペースキー離陸 → キーボード移動）のセッションで、
次の 3 事象が**実機で起きたか / 起きなかったか**を記録します。
**2026-12-02 時点は実行チェックリストの発行だけで、実機実施はしていないため、下表はすべて `NOT RUN` です。**
実施は人間のみが行います（手順・安全条件:
[実機検証B_GUIDED離陸チェックリスト.md](実機検証B_GUIDED離陸チェックリスト.md) §1〜§8）。

| # | 事象 | 机上の期待（実機で確かめること） | 実機で起きた / 起きなかった | 根拠（該当行） |
|---|---|---|---|---|
| 1 | **GUIDED タイムアウト**（`GUID_TIMEOUT` = 30.0 s。キー入力が無い時間が続く） | 既定 5Hz の setpoint 再送で 30 s に掛からない（目標保持が続く）。掛かった場合も **AR-hook 側に検出・表示するコードは無い**ため、ログには理由が出ない（GCS 側の表示と機体挙動で判断する） | **NOT RUN** | 再送: [`AR-hook1.py`](../AR-hook1.py):1483-1527, 3617-3621。検出コードが無い件: [手動誘導マニュアル.md](手動誘導マニュアル.md) 付録 A「実装の不備・要望」#4 |
| 2 | **偽 armed**（起動直後などに `armed_raw=True` が観測される） | 2 連続フレームで確定するまで `vehicle_armed_confirmed` は False。その間スペースキーを押しても送信せず `⚠ スペース離陸: 未 armed のため送信しません（先に arm してください）` を表示する（＝偽 armed で離陸指令が出ない） | **NOT RUN** | 確定仕様: 本ファイル §1.3.1。離陸の前提: [`AR-hook1.py`](../AR-hook1.py):1396-1401 |
| 3 | **リンク断**（ケーブル・コネクタ・RTS/CTS・USB 抜け） | `❌ MAVLinkリンク切断を検出 → プログラムを終了します` を表示して終了し、CSV を保存する（`✓ CSV保存完了`）。機体側は送信機で回収する（AR-hook は disarm を送らない） | **NOT RUN** | [`AR-hook1.py`](../AR-hook1.py):1980、[`mavlink_comm.py`](../mavlink_comm.py):957-970、[手動誘導マニュアル.md](手動誘導マニュアル.md) §8 |

記入ルール:

- 「起きた / 起きなかった」の欄は、**起きた**・**起きなかった**・`NOT RUN` のいずれかで記入する
  （推測で「起きなかった」と書かない。ログに該当行が無いことを確認したときだけ「起きなかった」）。
- 「根拠（該当行）」には、`grep` の実出力（時刻・行そのもの）を貼る。実測ログの実体は
  `~/arhook_verify_logs/runB_*.txt` に置き、**リポジトリにはコミットしない**。
- 事象 2 は `HB遷移:` / `HB生値:` の行で判断する（§1.3.2 と同じ）。AR-hook の起動ログに
  これらの行が無い場合は、`bench_check.py` を別途実行して取得する（AR-hook と同時起動はしない）。
- 事象 1・3 は AR-hook のログだけでは判断できない項目を含む（タイムアウトは検出コードが無い）。
  GCS の表示・CSV の `GPS_Drone_*` / `Target_*` も併記する。

---

## 4. ベンチチェック（`bench_failsafe_check.py`）

> 統合後のファイル名です（旧 `bench_check.py`）。地上ベンチ計測（送受信 Hz・送信ロック比較）は
> 同名の `bench_check.py`（`--simulate` など）が担当します。本節は「送信しない」確認専用です。

**前提: プロペラを外す / 機体を固定する / アームしない。**
`bench_failsafe_check.py` は MAVLink の送信 API（setpoint / takeoff / command_long）を呼びません。
`--serial` で armed=True を検出した場合は、計測を中止します（送信はしていません）。

### 4.1 実行コマンド

```bash
cd AR-hook

# 1) オフライン試験（既存テストを含む）
python3 tests/bench_failsafe_check.py --offline

# 2) ベンチ再現手順の表示
python3 tests/bench_failsafe_check.py --print-procedures

# 3) 受信のみ（送信しない）: GUIDED/armed と ATTITUDE レートを確認
python3 tests/bench_failsafe_check.py --serial /dev/ttyACM0 --baud 115200 --seconds 10 \
        --expect-attitude-hz 40

# 4) Motive UDP 停止の注入（ダミー送信を 10 秒で停止）
python3 tests/bench_failsafe_check.py --fake-motive --duration 10
```

`--fake-motive` は `127.0.0.1:15770` 宛てに送ります。AR-hook と同一ホストで実行してください。
別ホストから流す場合は SSH ポート転送などで UDP 15770 を届けてください。

### 4.2 `--offline` の実測結果

| 対象 | 結果 |
|---|---|
| `AR-hook1.py` 構文チェック | OK |
| `test_failsafe_injection.py` | 10/10 PASS |
| `test_attitude_freshness.py` | 12/12 PASS |
| `test_target_limiter.py` | 12/12 PASS |
| `test_mavlink_comm.py` | 13/13 PASS |
| `test_local_frame.py` | 8/8 OK |
| `test_mav_send_lock.py` | 成功（ロック 1 本・混線なし） |

### 4.3 ベンチで再現する項目と実測欄

| 項目 | 再現方法 | 期待挙動 | ベンチ実測結果（記入欄） |
|---|---|---|---|
| GUIDED 以外の送信遮断 | モードを STABILIZE / LOITER にし、AR-hook で u/m/h/l を押す | 「⚠ Guidedモードではないため目標を送信しません」／setpoint なし | 未実施 |
| 離陸条件 | GUIDED + armed にしない（ベンチではアームしない） | 離陸指令が出ない（3 秒待ちの対象外） | 未実施（アーム禁止のため） |
| Motive UDP 停止 | `--fake-motive --duration N` を停止 | ATTITUDE フォールバックへ。ATTITUDE も古ければ保持 | 未実施（ダミー送信の疎通は確認済み） |
| マーカー未検出 | マーカーを覆う / 視野外へ | 1 s 保持 → 減衰 → 復帰。CSV の Hold/Decay 列 | 未実施 |
| オフセット誤差 | オフライン試験 + 既知オフセットのダミー計測 | 偏差・移動量が上限内 | 未実施（オフラインは PASS） |
| ATTITUDE 停止 | 自動試験（実機はプロキシ/SITL が必要） | 追従停止・保持・警告 1 Hz | 未実施 |
| ディスアーム | アームが必要なためベンチ対象外 | 停止・CSV 保存 | 未実施（自動試験で代替） |

### 4.4 ダミー Motive 送信の確認結果

`--fake-motive --duration 1 --rate 50` をローカル UDP 受信機で受けて確認:

| 項目 | 実測 |
|---|---|
| 受信パケット数 | 38（1 秒・50 Hz 指定。OS スケジューリングで多少減る） |
| パケット長 | 41 bytes（`struct.calcsize("<4sBiii4fd")` と一致） |
| マジック / 剛体 ID | `RBPS` / 3（カメラ） |
| 終了コード | 0（`--duration` 経過で正常終了） |

### 4.5 ベンチで再現できない項目

- **離陸**と**ディスアーム**はアームが必要なため、ベンチ（アームしない）では再現できません。
  モック HEARTBEAT の自動試験と、実機確認で代替します。
- **ATTITUDE だけを止める**手段は、AR-hook が `SET_MESSAGE_INTERVAL(30, 25000)` を送るため、
  `SRx_EXTRA1=0` のようなパラメータ変更では確実ではありません。MAVLink プロキシまたは SITL が必要です。
- **実画像の ArUco 未検出**はカメラとマーカーが必要です（オフラインはダミー CSV で代替）。

---

## 5. 未確認事項・残存リスク

### 5.1 Pixhawk の GUID_TIMEOUT（q / Ctrl+C 後）

`q` / Ctrl+C で AR-hook を止めると setpoint が途絶えます。ArduPilot が GUIDED をいつ・どのモードへ抜けるかは
`GUID_TIMEOUT` など Pixhawk 側の設定に依存し、**実機では未確認**です。
本リポジトリの過去資料（`archive/2026-11-16-unused/setup_ELRS_5.py`）には `GUID_TIMEOUT=3.0` の設定例がありますが、
現在の機体設定値は確認していません。空中で q / Ctrl+C を使う前に、必ず GUID_TIMEOUT の値を確認してください。

**定期再送との関係（§1.12）**: AR-hook が動いている間は、GUIDED かつ離陸高度到達後なら
`AR_HOOK_SETPOINT_RESEND_HZ`（既定 5Hz = **0.2 秒周期**）で target を再送し続けます。
0.2 s は `GUID_TIMEOUT=3.0 s` の 1/15、30.0 s の 1/150 なので、キー入力が無くても
タイムアウトは成立しません。**タイムアウトが問題になるのは「AR-hook 自体を止めた後」**
（`q` / Ctrl+C / リンク切断 / 電源断）だけです。再送を `AR_HOOK_SETPOINT_RESEND_HZ=0` で
無効にした場合は、従来どおりキー入力とカメラ送信の間隔だけが頼りになります。

### 5.2 GUIDED 再進入時の再離陸指令（自動離陸を有効にした場合のみ）

**既定（`AR_HOOK_AUTO_TAKEOFF=0`）では再離陸指令は出ません**（自動離陸自体を行わないため）。
スペースキー離陸も 1 セッション 1 回（`space_takeoff_sent`）なので、GUIDED を再進入しても
スペースキーでは再送しません（必要ならプログラムを再起動する運用）。

`AR_HOOK_AUTO_TAKEOFF=1` のときだけ、非 GUIDED で `takeoff_sent` がリセットされるため、
空中で GUIDED を再進入すると 3 秒後に `MAV_CMD_NAV_TAKEOFF(TAKEOFF_ALT = 1.50 m)` が再送されます。
実機で高度が下がるかは未確認です（SITL でも未計測）。この挙動が危険なので既定は無効にしています。

### 5.3 離陸 3 秒判定の粒度（自動離陸を有効にした場合のみ）

判定は HEARTBEAT の `seq` 変化時だけ行うため、離陸指令は最大 1 HEARTBEAT 周期遅れます
（`set_msg_rate()` は HEARTBEAT 周期を要求していない）。実機の HEARTBEAT レートは未確認です。
スペースキー離陸はオペレータのキー入力（`control_loop` 50 ms 周期）が契機で、この待ちはありません。

### 5.4 ATTITUDE のみ停止させる実機試験

リンク切断（HEARTBEAT も停止）は AR-hook 全体の停止（L1382-1384）になり、ATTITUDE stale の経路とは別です。
ATTITUDE だけを落とす実機試験は未実施です。SITL または MAVLink プロキシで行ってください。

### 5.5 実画像・実 Motive での確認

マーカー未検出はダミー CSV、Motive 停止は履歴補間で確認しました。
実カメラ画像の ArUco 検出、実 Motive の UDP 停止は未実施です。
ベンチ手順（4.3）で確認し、結果を本表へ記入してください。

### 5.6 記録の保存タイミングと映像

- CSV は `save_csv()` がプロセス終了時に一括書き込みします（L2820-2936）。
  電源断・`kill -9`・強制再起動では **CSV は残りません**。
- MP4 はローカル表示（`show_camera_window=True`）のときだけ `VideoWriter` を作ります（L2538-2557）。
  SSH ブラウザ配信（`--stream`）や映像なしの場合、**MP4 は保存されません**。
- 映像の最終化は `camera_tracker_loop` の finally（L2560-2562）です。プロセスを強制終了すると MP4 も壊れます。

### 5.7 ディスアーム直後の 1 フレーム

`can_send_guided_setpoint()` は armed を見ません（GUIDED と目標確定・home 高度のみ）。
ディスアーム検出は HEARTBEAT の `seq` 変化時なので、検出までに最大 1 フレーム（25 ms）の setpoint が
送られる可能性があります。ディスアーム後の機体はモータ停止状態なので実害は小さい想定ですが、
厳密にゼロにするなら armed 状態を判定関数へ渡す変更が必要です（本確認では未変更）。

### 5.8 stale 中の CSV 状態

stale 分岐（L2263-2272）では `cargo_detected` の更新とロストタイマー開始を行いません。
そのため CSV の `Cargo_Detected` は最後の検出状態のまま、`Target_Hold_Active` も 0 のままになり得ます。
目標保持としては安全側ですが、CSV だけで stale を判別する場合は `Attitude_Stale` / `Attitude_Age_ms` を見てください。

### 5.9 RC オーバーライドの設定依存

AR-hook は RC 入力を読みません。GUIDED 中のスティック介入、モード変更、フェイルセーフは
Pixhawk の `RCx_OPTION` / `GUID_OPTIONS` / `FS_*` / `GUID_TIMEOUT` に依存します。
本確認では「AR-hook は HEARTBEAT のモード・armed 変化だけを見る」ことまで確認し、
Pixhawk 側の実挙動は未確認です。

### 5.10 カメラ読み取りがブロックした場合

`camera_tracker_loop` は `cap.read()` / Picamera2 の取得がブロックすると、`running=False` でも
終了が遅れる可能性があります。`q` / ディスアーム後の終了時間は実機で未計測です。

---

### 5.11 GPS_INPUT 供給の未確認事項

- 実 Pixhawk で GPS_INPUT が EKF に採用されるかは `GPS_TYPE`（例: 14 = MAVLink GPS）と
  EKF3 の設定に依存します。**実機では未確認（NOT RUN）**。
- Motive が途絶えた場合、供給部は最後の 1 件を送り続けます。これは「古い位置を GPS として
  送り続ける」ことを意味するため、飛行中は Motive UDP 15770 の受信を監視してください。
  GPS_INPUT の速度は 0 に戻りますが、位置は保持されます（EKF 側のイノベーションで棄却され得ます）。
- `send_GPS3.py` との二重送信は禁止です（EKF 混乱）。プロセス検知は行いません。
- 実 ArUco 誘導との同時運用（CPU 負荷・UDP 遅延・シリアル帯域）は未確認です。

## 6. 成果物と再実行方法

### 6.1 追加・変更ファイル

| ファイル | 種別 | 内容 |
|---|---|---|
| `AR-hook1.py` | 変更 | `can_send_guided_setpoint()` / `auto_target_blocked_by_stale_attitude()` を追加し、3 送信経路を統一 |
| `test_failsafe_injection.py` | 新規 | 注入試験 10 項目（本チェックリストの 2 章） |
| `bench_failsafe_check.py` | 新規 | オフライン試験一括 / 受信のみモニタ / Motive ダミー送信 / 手順表示 |
| `FAILSAFE_CHECKLIST.md` | 新規 | 本ファイル |
| `test_mavlink_comm.py` | 変更なし | 既存 13/13 |
| `attitude_freshness.py` / `target_limiter.py` | 変更なし | 既存の純関数をそのまま使用 |

その他の既存変更（`ARCHITECTURE.md`、`ファイル概要.md` など）には触れていません。

### 6.2 再実行

```bash
cd AR-hook

# 注入試験（10 項目）
python3 tests/test_failsafe_injection.py

# 既存テスト込み
python3 tests/bench_failsafe_check.py --offline

# 個別
python3 tests/test_attitude_freshness.py
python3 tests/test_target_limiter.py
python3 tests/test_mavlink_comm.py
python3 tests/test_local_frame.py
python3 tests/test_mav_send_lock.py
python3 tests/simulate_target_limits.py
```

### 6.3 差分の退避

```bash
cd /path/to/Mavlink_raspi
mkdir -p ~/arhook_patches
git add -N AR-hook/docs/FAILSAFE_CHECKLIST.md AR-hook/tests/test_failsafe_injection.py AR-hook/tests/bench_failsafe_check.py
git diff -- AR-hook > ~/arhook_patches/verify-failsafe.patch
```

（`git add -N` は新規ファイルを差分に含めるための intent-to-add です。コミットは行いません。）

**本追記（§3.3〜§3.5・付録 B、2026-12-02）の退避先は `~/arhook_patches/tx-disarm-safety.patch`** です
（対象コミットの差分は `feature/arhook-fixes` に記録済み。既存の `~/arhook_patches/*.patch` は変更していません）。

### 6.4 チェックリストの使い方

1. 机上確認（1 章）はコード変更時に再確認する（行番号は関数名・定数名でも検索可能）。
2. 注入試験（2 章）は変更のたびに `python3 tests/test_failsafe_injection.py` を実行する。
3. ベンチ作業後に 4.3 の「ベンチ実測結果」欄を埋める。
4. 5 章の未確認事項が解消したら、根拠（ログ・CSV・パラメータ値）を追記する。

---

## 付録 A. 主要な行番号（2026-11-18 時点）

| 項目 | 参照 |
|---|---|
| 目標・ロスト・yaw・MASK の設定 | `AR-hook1.py` L59, L69-79, L83, L88-90, L139-142, L171 |
| 環境変数バリデーション | L99-136 |
| ATTITUDE 鮮度の生成 | L266-271 |
| 送信ラッパー | L1014-1032 |
| 送信可否（GUIDED） | L1063-1081 |
| ローカル目標 → 送信変換 | L1037-1060 |
| stale 判定の切り出し | L1222-1229 |
| 状態監視（GUIDED / armed / 離陸 / 停止） | L1365-1410 |
| ATTITUDE 受信時刻 | L1423 |
| 目標更新の唯一の入口 | L1536-1611 |
| 検出ロスト処理 | L1613-1666 |
| カメラ追従の stale 分岐 | L2161-2173, L2263-2272 |
| カメラ送信ゲート | L2319-2329 |
| キーボード送信ゲート | L2639-2648 |
| 記録（CSV 値） | L2656-2817 |
| CSV 保存 | L2820-2936 |
| main / 終了処理 | L2938-3033 |
| 映像 MP4（ローカル表示時のみ） | L2538-2562 |
| 通信部の送信ロック | `mavlink_comm.py` L177, L468-489 |
| 鮮度判定・警告 | `attitude_freshness.py` L20, L30-56, L134-155 |
| ロスト保持/減衰 | `target_limiter.py` L204-254 |
| クランプ/レート制限 | `target_limiter.py` L44-201 |
| ディスアーム検出（`✓ ディスアーム検出`） | `AR-hook1.py:2025-2028`（§3.3 追記時点） |
| パラメータ既定値（アーム/ディスアーム関連） | `setup_AR-hook1.py:155`（`GUID_OPTIONS`）, `:238`（`FS_THR_ENABLE`）, `:255`（`RC9_OPTION`）, `:296`（`ARMING_SKIPCHK`）, `:297`（`ARMING_RUDDER`） |

---

## 付録 B. ArduPilot 側の根拠（アーム／ディスアームの可否）

§3.3 の表の出典です。**ArduPilot 本体のソース**であり、本リポジトリには含まれません。
行番号は調査時点のもので、ファームの版が変わるとずれます（§3.3.1 のシンボルで grep してください）。

| 項目 | 根拠（ファイル:行） | 内容 |
|---|---|---|
| GUIDED のアーム可否 | `ArduCopter/mode_guided.cpp:118-128`（`ModeGuided::allows_arming`） | **GCS（MAVLINK / DDS）と SCRIPTING は常に許可**。**送信機（AUXSWITCH / RUDDER）は `GUID_OPTIONS` の bit0 が必要** |
| GCS の判定 | `libraries/AP_Arming/AP_Arming.h:172-174`（`method_is_GCS`） | **MAVLINK と DDS のみ** True（AUXSWITCH / RUDDER / SCRIPTING は False） |
| ディスアームの拒否条件 | `ArduCopter/AP_Arming_Copter.cpp:789-810`（`AP_Arming_Copter::disarm`） | 制限がかかるのは **(a) GCS かつ飛行中（`!land_complete`）** と **(b) RUDDER かつ手動スロットルでないモード（= GUIDED）で飛行中** の 2 つだけ。**AUXSWITCH（アームスイッチ）のディスアームは制限されない** |
| アームスイッチの実体 | `libraries/RC_Channel/RC_Channel.cpp:1076-1082` | `RCx_OPTION=153`（ArmDisarm）は `AP::arming().arm()` / `disarm(Method::AUXSWITCH)` を呼ぶ |
| 緊急停止 | ArduPilot `libraries/RC_Channel` の `Option::MOTOR_ESTOP`（値 31） | モータ出力の即時停止。**行番号は未確認**（§3.4） |

> 「送信機でいつでもディスアームできる」は、**AUXSWITCH のディスアームが拒否条件の対象外**であることによります。
> 逆に **GCS からのディスアームは飛行中に拒否**されるため、空中での即時停止手段は送信機側に置く必要があります。
