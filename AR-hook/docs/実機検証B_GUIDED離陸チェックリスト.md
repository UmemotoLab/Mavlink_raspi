# B. GUIDED 離陸＋手動キー誘導 実機検証チェックリスト（スペース離陸 / 0.10 m キー操作 / setpoint 5Hz / 1 ポート運用）

対象: Raspberry Pi 5 + Pixhawk + 下向きカメラ + Motive（屋内）。
ブランチ: `feature/arhook-fixes`（`main` は触らない。`main` は `1c6aca1` のまま）。

**この文書は「人間が実機で行う検証 1 セッション」の実行手順と記入欄です。実施・記録は人間が行い、
エージェントは実機に接続しません。実測値の推測・捏造は禁止で、未実施の欄は `NOT RUN` のまま残します。**

## 0. この文書の状態（2026-12-02 発行 / 実機実施 = NOT RUN）

| 項目 | 状態 |
|---|---|
| チェックリストの発行 | 2026-12-02（本ファイル） |
| 発行時のリポジトリ | `feature/arhook-fixes` / HEAD=`ecb6ad4`（clean） |
| 実機実施（B-1〜B-5） | **NOT RUN**（実施は人間のみ。エージェントは実機に接続できない） |
| 判定に使うログ | `~/arhook_verify_logs/runB*.txt`（**リポジトリにはコミットしない**） |
| 合否の正 | B-1〜B-4 は**実ログの該当行と件数**（`grep -c`）、B-5 は Motive 実測 2 点の差。`bench_log_check.py` は §5.2 のとおり **B 項目の判定には使えない**（A 用） |

前提タスクの実装（すべて `feature/arhook-fixes` に取り込み済み）:

| タスク | 内容 | 本検証での関係 |
|---|---|---|
| 6190b（`0198b26`） | AR-hook 内蔵の GPS_INPUT（既定無効） | B-4 |
| 90703（`7c4b050`） | setpoint 定期再送 `AR_HOOK_SETPOINT_RESEND_HZ`（既定 5Hz） | B-3 |
| e3956（`282b5f2`） | スペースキー離陸 1.5 m・自動離陸の既定オフ | B-1 |
| a03a5（`c049ad5`） | `send_GPS3.py` の接続先オプション | B-4（今回は起動しない） |

## 1. 安全条件（1 つでも満たせない場合は開始しない）

| # | 条件 | チェック |
|---|---|---|
| S1 | **プロペラを外す**（モータは回るが推力は出ない状態） | ☐ |
| S2 | 機体を**固定**する（治具・台・クランプ。手で押さえるだけにしない） | ☐ |
| S3 | 周囲に人・物を置かない（**退避**）。機体から離れて操作できる位置に立つ | ☐ |
| S4 | **arm と GUIDED への変更は GCS 側で人間が明示的に行う**（AR-hook は arm / disarm / モード変更を送らない） | ☐ |
| S5 | **異常時に人間が GCS で disarm できる状態**を常に保つ（GCS の操作手順を先に確認し、disarm ボタンの位置を確認しておく） | ☐ |
| S6 | 送信機（`RC9_OPTION=153` のアームスイッチ）でもディスアームできることを確認済み（GCS のディスアームは飛行中拒否されるため。§3.3 の表を参照） | ☐ |
| S7 | `send_GPS3.py` を**起動しない**（`AR_HOOK_GPS_INPUT_ENABLE=1` の二重送信は EKF を混乱させる） | ☐ |
| S8 | `/dev/ttyAMA0` の占有が空であることを確認済み（§3.1） | ☐ |
| S9 | 中断した時刻と理由を記録する準備（紙・メモ。§6） | ☐ |

### 1.1 安全条件と検証項目の物理的な競合（必ず読む）

**S1（プロペラ無し）・S2（機体固定）では、機体は 1.35 m まで上がりません。**
したがって B-1 の「1.5 m の 0.9 倍（1.35 m）以上への到達」と、B-2 の `w` / `z`（上下）は
**プロペラ無しでは物理的に成立しません**（`w` / `z` は離陸高度到達後＝`initial_target_set`
が真になって初めて有効。`AR-hook1.py:3565-3567`）。

- プロペラ無し・固定のまま確認できること: **NAV_TAKEOFF が 1 回だけ送られること**（B-1 の前半）、
  水平キー 0.10 m/回と水平クランプ（`KEY:` 行の目標値。B-2 の前半）、B-3 の設定、B-4、B-5。
- 到達高度（B-1 の後半）と上下キー（B-2 の後半）まで確認するには、**プロペラ装着と固定解除が必要**です。
  **実施可否は人間が判断してください。本チェックリストはそれを推奨しません**（タスクの禁止事項:
  安全条件を満たさない実施の推奨）。
- どちらで実施したかを §7 の「実施条件」に必ず書いてください。プロペラ無しのみで実施した場合、
  B-1 後半・B-2 後半は `NOT RUN` のまま残します（`PARTIAL` 等の独自記号は使わない）。

## 2. 前提（コード既定値と根拠。変更しない）

| 項目 | 既定値 / 挙動 | 根拠（`AR-hook1.py` / `gps_supplier.py`） |
|---|---|---|
| 離陸目標高度 | `TAKEOFF_ALT = 1.50` m（床＝EKF home 相対、`AR_HOOK_TAKEOFF_ALT_M` で 0.30〜5.00 に変更可） | `:94-101` |
| 自動離陸 | **既定で無効**（`AR_HOOK_AUTO_TAKEOFF=0`） | `:103-104`, `:236-238` |
| スペースキー離陸 | 確定 GUIDED かつ確定 armed のとき **1 回だけ** `MAV_CMD_NAV_TAKEOFF`（`space_takeoff_sent` で再送しない） | `:1370-1409`, `:3548-3551` |
| 離陸到達判定 | `alt_rel >= TAKEOFF_ALT * 0.9`（= **1.35 m**）で `initial_target_set` → `✓ 離陸高度到達` | `:2078-2098` |
| キー 1 回の移動量 | `STEP = 0.10` m | `:94` |
| キー割当 | `u`=南(-N) / `m`=北(+N) / `h`=東(+E) / `l`=西(-W) / `w`=上 / `z`=下 / `t`=基準点復帰 / `q`=終了 | `:3531-3538`, `:3560-3586` |
| 水平クランプ | 現在位置から `TARGET_MAX_OFFSET_M = 1.20` m | `:118` |
| 上下クランプ | 上 `0.30` m / 下 `0.20` m（降下下限は離陸地点から 0.05 m） | `:119-120`, `:3566-3575` |
| レート制限 | `TARGET_MAX_SPEED_MPS = 0.50` m/s（**キー経路は `apply_rate_limit=False`**。§9 D2） | `:114-120`, `:3589-3593` |
| setpoint 再送 | `AR_HOOK_SETPOINT_RESEND_HZ` 既定 `5.0` Hz（0.2 s ごと、0〜20、0 で無効） | `:252-269`, `:1483-1527`, `:3617-3621` |
| GPS_INPUT 供給 | `AR_HOOK_GPS_INPUT_ENABLE` 既定 `0`（無効）。`1` で Motive の ID1 を受信してから 15 Hz 送信 | `gps_supplier.py:50`, `AR-hook1.py:270-277` |
| GUIDED タイムアウト | `GUID_TIMEOUT = 30.0` s / `GUID_OPTIONS = 64`（`setup_AR-hook1.py` の GUIDED 用設定。**この検証手順では読み取りのみ**） | `setup_AR-hook1.py:70-71`, `:144-148` |
| 開始位置 | `AR_HOOK_START_LAT` / `AR_HOOK_START_LON` / `AR_HOOK_START_HEIGHT_M`（既定 `36.0757693` / `136.2132945` / 1.50 m） | `:398-432` |

**既定値は変更しません。** `export` するのは `AR_HOOK_GPS_INPUT_ENABLE=1` だけです（B-4 のため）。
他を変えた場合は §7 の「実施条件」に理由つきで書いてください。

## 3. 起動順序とコマンド

### 3.1 事前確認（ターミナル 0。ここが 0 件でないと開始しない）

```bash
# 残骸プロセス（ブラケット記法を崩すと bash -c の自分自身にマッチする）
pgrep -af "[A]R-hook1\.py|[s]end_GPS3\.py" ; echo "pgrep exit=$?"
# ポート占有は 0 件（何も表示されない）であること
sudo fuser -v /dev/ttyAMA0 ; echo "fuser exit=$?"
sudo lsof /dev/ttyAMA0 ; echo "lsof exit=$?"
# bridge が動いていたら止める（動いていなければ何もしない）
sudo systemctl stop mavlink-bridge 2>/dev/null ; systemctl is-active mavlink-bridge
```

### 3.2 AR-hook 起動（ターミナル 1。C 案 = 1 ポート運用）

```bash
cd ~/Mavlink_raspi/AR-hook          # 実機の配置に合わせる
mkdir -p ~/arhook_verify_logs
export AR_HOOK_GPS_INPUT_ENABLE=1   # B-4 のため。他は既定のまま
set -o pipefail
python3 AR-hook1.py --device /dev/ttyAMA0 --baud 1000000 2>&1 \
  | tee ~/arhook_verify_logs/runB_$(date +%Y%m%d_%H%M%S).txt
echo "AR-hook exit=${PIPESTATUS[0]}"
```

- 対話プロンプトは 2 つ（カメラ向き `選択 (1 または 2)`＝既定 1、カメラ映像 `1/2/3`＝既定 2）。
  既定のまま進めてよい（10 秒 / 15 秒で既定に進む）。進めた内容を §7 に書く。
- **`send_GPS3.py` は起動しない**（`GPS_INPUT: 有効` の警告行のとおり）。
- 終了は `q` ではなく **GCS / 送信機で disarm**（`✓ ディスアーム検出` → `✓ CSV保存完了`）。`q` は
  AR-hook を終了するだけで機体は止めない（§6）。

### 3.3 起動ログで最初に確認する行（B-1 / B-3 / B-4 の前提。**そのまま貼る**）

```text
ℹ 離陸高度: 1.50m（床＝EKF home 相対、設定ソース: default / 環境変数 AR_HOOK_TAKEOFF_ALT_M）
ℹ 離陸の操作: スペースキー（既定。GUIDED+armed を確認して 1 回だけ送信） | 自動離陸（GUIDED+armed 3 秒後）: 無効（AR_HOOK_AUTO_TAKEOFF=0、既定）
ℹ setpoint 定期再送: 5.0Hz（0.20s ごと、設定ソース: default / 環境変数 AR_HOOK_SETPOINT_RESEND_HZ、0 で無効）
GPS_INPUT: 有効（15Hz, REF基準）
⚠ GPS_INPUT: send_GPS3.py を同時に動かさないでください（同じ Pixhawk への二重送信は EKF を混乱させます）
```

（上は既定値のときに**出るはずの文字列**です。`設定ソース` が `env` になっていたら、何を export したか §7 に書く。）

### 3.4 GCS 側（人間が行う。AR-hook は何も送らない）

1. GCS でモードを **GUIDED** にする（`HB遷移:` 行に `→GUIDED` が出る）。
2. GCS で **arm** する（`HB遷移: ... armed False->True ...` が出る）。
3. ターミナル 1 の AR-hook ログに `✓ Guidedモード検出 → 離陸準備` が出ていることを確認する。
4. **スペースキーを 1 回押す**（B-1）。押し続け・キーリピートでも再送しないことを見るため、
   数秒あけて追加で 2〜3 回押す（`ℹ スペース離陸: 送信済みです` が出る）。
5. 計測が終わったら **GCS で disarm**（S5）。送信機のアームスイッチでも可（S6）。

### 3.5 記録として残すもの

| 種別 | 場所 | 備考 |
|---|---|---|
| AR-hook 起動ログ | `~/arhook_verify_logs/runB_*.txt` | `tee` の出力。**リポジトリにコミットしない** |
| CSV | `~/LOGS_Pixhawk6c/<日時>_1.csv`（既定。実際のパスを記録） | B-1 の実測高度、B-5 の位置 |
| GCS の実測 | MAVLink Inspector の `SET_POSITION_TARGET_GLOBAL_INT` Hz など | B-3。画面キャプチャでもよい |
| Motive の実測 | 開始位置と機体位置（RB1）の X/Y/Z | B-5。同じ座標系の 2 点で差を取る |
| 中断の記録 | §6 の表 | 時刻・理由・そのときのログ行 |

## 4. B-1〜B-5 の実施手順・記録項目・合否基準

### B-1 スペースキー離陸（1 回だけ / 1.5 m）

**操作**: §3.4 の 1〜4。スペース 1 回 → 3〜5 秒待つ → 追加で 2〜3 回押す。

| 記録項目 | 取り方 | 合否基準 |
|---|---|---|
| NAV_TAKEOFF の送信回数 | `grep -c '✓ スペースキーで離陸指令' runB_*.txt`（送信 1 回につき 1 行。`AR-hook1.py:1405-1408`） | **1** |
| 再送が抑止された回数 | `grep -c 'ℹ スペース離陸: 送信済みです' runB_*.txt` | 追加で押した回数と一致（送信は増えない） |
| 該当行（そのまま貼る） | `grep -n 'スペースキーで離陸指令' runB_*.txt` | 「✓ スペースキーで離陸指令（1.5m）」 |
| 到達ログ | `grep -n '✓ 離陸高度到達' runB_*.txt` | **1 回**（プロペラ装着時のみ観測可能。§1.1） |
| 到達時の実測高度 | CSV の `GPS_Drone_Z_m` 等（ログ行の `1.50m` は**定数の表示**で実測ではない。§9 D5） | **1.35 m 以上**（`alt_rel >= TAKEOFF_ALT*0.9`） |
| 前提不足の警告 | `grep -n 'スペース離陸: ' runB_*.txt` | 送らなかった場合は理由行が出る（`⚠ スペース離陸: GUIDED モードではないため送信しません` / `⚠ スペース離陸: 未 armed のため送信しません（先に arm してください）`） |

**貼り付け先**: BENCH_RESULT.md §7.6.2 の B-1 行 / REAL_MACHINE_VERIFY.md §8.1.1 / 手動誘導マニュアル.md §12.5

### B-2 手動キー誘導（1 回 0.10 m / クランプ）

**操作**: 水平は離陸前でも送信される（`u/m/h/l` は `target_ready` を課さない。`AR-hook1.py:3605-3612`）。
`m` を 1 回 → `h` を 1 回 → `m` を 15 回以上連打（水平クランプ）→（到達後のみ）`w` を 5 回以上、
`z` を 5 回以上 → `t` で基準点復帰。

| 記録項目 | 取り方 | 合否基準 |
|---|---|---|
| 1 回あたりの移動量 | `grep -n 'KEY: ' runB_*.txt`（押すたびに `KEY: m North (+N) → N=... E=... D=...` が出る。`AR-hook1.py:3594-3597`） | 連続する行の差が **0.10 m** |
| 水平クランプ | 上記の `m` 連打の最後の行 | N が現在位置から **1.20 m** で頭打ち（`TARGET_MAX_OFFSET_M`） |
| 上下クランプ（到達後のみ） | `w` / `z` 連打の `KEY:` 行 | 上 **0.30 m** / 下 **0.20 m** で頭打ち |
| 降下下限（到達後のみ） | `z` 連打 | 離陸地点から 0.05 m 未満にならない（`AR-hook1.py:3566-3575`） |
| GUIDED 以外の警告 | `grep -n '⚠ Guidedモードではないため目標を送信しません' runB_*.txt` | GUIDED でない間に押した場合はこの行（送信しない） |

**注意（§9 D2）**: キー経路は `apply_rate_limit=False` なので **0.5 m/s のレート制限は掛からない**。
要件にある「レート 0.5 m/s で頭打ち」はキー操作では**観測対象外**とする（観測できた値を記録するだけ）。

**貼り付け先**: BENCH_RESULT.md §7.6.2 の B-2 行 / REAL_MACHINE_VERIFY.md §8.1.1 / 手動誘導マニュアル.md §12.5

### B-3 setpoint 再送 5Hz と GUID_TIMEOUT（30 s）

**操作**: 離陸到達後（`initial_target_set=True` が必要。`AR-hook1.py:1517`）、**キーもカメラも触らずに
60 秒待つ**。その間 GCS の MAVLink Inspector で `SET_POSITION_TARGET_GLOBAL_INT` の受信 Hz を読む。

| 記録項目 | 取り方 | 合否基準 |
|---|---|---|
| 設定の確認 | 起動ログ `ℹ setpoint 定期再送: 5.0Hz（0.20s ごと、...）` | 5.0Hz（既定） |
| 実測レート | GCS MAVLink Inspector の Hz（または tlog を pymavlink で数える） | キー入力なしで送信が継続していること（実測値をそのまま記録） |
| タイムアウトしないこと | 60 秒間で GUIDED から外れない・`⚠` 行が出ない・機体が目標を保持 | 30 秒を超えて継続 |
| 該当行 | `grep -n '⚠' runB_*.txt`（待機中に警告が増えないこと） | 増えない |

**注意（§9 D4）**: `resend_target_if_due()` は**送信ログを 1 行も出しません**（`AR-hook1.py:1483-1527`）。
したがって「送信行数で数える」は AR-hook のログだけでは**不可能**で、実測は GCS 側でしか取れません。
AR-hook ログから判定できるのは「設定が 5.0Hz であること」と「タイムアウト・中断が起きていないこと」までです。

**貼り付け先**: BENCH_RESULT.md §7.6.2 の B-3 行 / FAILSAFE_CHECKLIST.md §3.6 / REAL_MACHINE_VERIFY.md §8.1.1

### B-4 1 ポート運用（C 案）

**操作**: §3.2 のとおり `AR_HOOK_GPS_INPUT_ENABLE=1` で AR-hook を起動し、**`send_GPS3.py` を起動しない**。
Motive の ID1 が受信されてから（`[Motive UDP] Receiver thread started on port 15769` の後）、
別ターミナルで占有を記録する。

```bash
sudo fuser -v /dev/ttyAMA0
pgrep -af "[s]end_GPS3\.py" ; echo "send_GPS3 exit=$?"
pgrep -af "[A]R-hook1\.py"  ; echo "AR-hook exit=$?"
```

| 記録項目 | 取り方 | 合否基準 |
|---|---|---|
| 占有プロセス | `sudo fuser -v /dev/ttyAMA0` の出力（USER / PID / COMMAND） | **AR-hook1.py の 1 プロセスのみ** |
| send_GPS3 の不在 | `pgrep -af "[s]end_GPS3\.py"` | 0 件 |
| 起動ログ（GPS_INPUT 有効） | `grep -n 'GPS_INPUT: 有効' runB_*.txt` | `GPS_INPUT: 有効（15Hz, REF基準）` |
| 二重送信の警告 | `grep -n 'send_GPS3.py を同時に動かさないでください' runB_*.txt` | 出る（仕様どおり） |
| 終了時の送信件数 | `grep -n 'GPS_INPUT: 停止' runB_*.txt` | `GPS_INPUT: 停止（送信 N 件、エラー M 件）` の N・M をそのまま記録 |

**貼り付け先**: BENCH_RESULT.md §7.6.2 の B-4 行 / REAL_MACHINE_VERIFY.md §8.1.1 / 手動誘導マニュアル.md §12.5

### B-5 位置誤差（Motive 真値と開始位置）

**操作**: 離陸前に機体を開始位置へ置き、Motive で `Motive_Drone_X/Y/Z_m`（RB1）を記録する
（または開始位置にマーカーを置いて撮る）。AR-hook 側は起動ログの `✓ 離陸地点のREF座標: X=... Y=... Down=...`
と、`AR_HOOK_START_LAT` / `AR_HOOK_START_LON` / `AR_HOOK_START_HEIGHT_M` の指定値を記録する。

| 記録項目 | 取り方 | 合否基準 |
|---|---|---|
| 開始位置（Motive 実測） | `Motive_Drone_X/Y/Z_m` の開始時点 | 実測値をそのまま記録 |
| 開始位置（AR-hook 指定値） | 起動ログ / 環境変数（既定 `36.0757693` / `136.2132945` / 1.50 m） | 実測値をそのまま記録 |
| 水平誤差 | Motive 座標の 2 点差 → 距離 | **しきい値は文書に未定義（§9 D9）**。人間が事前に決めた値と比較 |
| 高度誤差 | `Motive_Drone_Z_m` の差（Down、+ が下降） | 同上 |
| REF と離陸地点 | `✓ 離陸地点のREF座標` の行 | そのまま貼る（REF との関係を記録） |

Motive と REF は原点が違うため、**同じ座標系で測った 2 点の差だけ**を記録する
（`GPS_Drone_*` と `Motive_Drone_*` を直接引き算しない。[実験手順書.md](実験手順書.md) §6.1.4）。

**貼り付け先**: REAL_MACHINE_VERIFY.md §8.1.1 の B-5 行 / BENCH_RESULT.md §7.6.2 の B-5 行

## 5. 判定方法（件数・レート・該当行の取り方）

### 5.1 AR-hook ログに対する判定コマンド（そのまま実行して出力を貼る）

```bash
cd ~/arhook_verify_logs
LOG=$(ls -1t runB_*.txt | head -1)
echo "== $LOG =="
# B-1
grep -n 'ℹ 離陸高度:\|ℹ 離陸の操作:' "$LOG"
grep -c '✓ スペースキーで離陸指令' "$LOG"
grep -c 'ℹ スペース離陸: 送信済みです' "$LOG"
grep -n 'スペースキーで離陸指令\|✓ 離陸高度到達\|スペース離陸: ' "$LOG"
# B-2
grep -n 'KEY: ' "$LOG" | head -40
grep -c '⚠ Guidedモードではないため目標を送信しません' "$LOG"
# B-3（設定のみ。実測レートは GCS 側）
grep -n 'ℹ setpoint 定期再送:' "$LOG"
# B-4
grep -n 'GPS_INPUT: ' "$LOG"
# 共通
grep -n 'HB遷移:' "$LOG"
grep -n '✓ ディスアーム検出\|✓ CSV保存完了' "$LOG"
```

### 5.2 `bench_log_check.py` は B の判定に使えない（A 専用）

`bench_log_check.py` は **`bench_check.py` の出力**（`exit=` / `bad_data=` / `att=` / `gpi=` / `hb=` /
`errors=` / `HB遷移:` / `HB生値:`）を入力にした判定器です。AR-hook の起動ログを渡すと判定不能になります
（2026-12-02 に AR-hook 風の 3 行で確認した実出力）:

```text
$ cd AR-hook && python3 tests/bench_log_check.py --verbose /tmp/fake_arhook_runB.txt ; echo exit=$?
結果: 判定不能（入力不備）
exit=2

[stderr]
[ERROR] /tmp/fake_arhook_runB.txt: 判定に必要な計測値（フェーズ・受信レート・異常件数）が見つかりません。bench_check.py の出力全体を保存してください
```

したがって **B-1〜B-4 は §5.1 の grep（件数・該当行）と GCS / CSV の実測値で判定**し、
`bench_log_check.py` の 1 行サマリは B の判定に**引用しない**（A の §7.6.1 / §8.1 の話）。
B のセッション中に `bench_check.py` を別途実行した場合だけ、そのログを `bench_log_check.py` に掛けて
参考として併記する（合否は B の判定基準で行う）。

## 6. 中断の記録（必ず残す）

中断したら、その時刻と理由を下表に書く（空欄にしない。実施しなかった場合は「中断なし（完走）」と書く）。

| # | 時刻 (JST) | 理由（GCS disarm / 送信機 disarm / リンク断 / 判断 / その他） | そのときのログ行（`grep` の実出力） |
|---|---|---|---|
| 1 | NOT RUN | NOT RUN | NOT RUN |

- `q` で AR-hook を終了しただけでは機体は止まらない（`AR-hook1.py:3543`）。中断は **GCS / 送信機の disarm**。
- 中断後も **CSV は保存される**（`✓ CSV保存完了`）。保存パスを控える。

## 7. 結果記入欄（2026-12-02 発行時点の初期値 = すべて NOT RUN）

### 7.1 実施条件

| 項目 | 記入 |
|---|---|
| 実施日時（JST） / 実施者 | NOT RUN |
| リポジトリ HEAD（`git rev-parse HEAD`） | NOT RUN |
| プロペラ / 固定（§1） | NOT RUN（プロペラ無し・固定 / プロペラ装着 のどちらか） |
| export した環境変数（既定から変えたものだけ） | NOT RUN |
| Raspberry Pi / OS / Python / pymavlink / OpenCV | NOT RUN |
| Pixhawk ファーム / `GUID_TIMEOUT` / `GUID_OPTIONS` の実値 | NOT RUN（`python3 setup_AR-hook1.py --check --only GUID_TIMEOUT,GUID_OPTIONS` は**読み取りのみ**） |
| AR-hook ログのパス | NOT RUN |
| CSV のパス | NOT RUN |

### 7.2 B-1〜B-5 の判定

| # | 確認項目 | 実測 / 結果 | 判定 |
|---|---|---|---|
| B-1 | スペースキー離陸（`✓ スペースキーで離陸指令` の行数 / `✓ 離陸高度到達` の行数 / 実測到達高度） | NOT RUN | NOT RUN |
| B-2 | 手動キー（1 回 0.10 m / 水平 1.20 m 頭打ち / 上 0.30 m・下 0.20 m 頭打ち） | NOT RUN | NOT RUN |
| B-3 | setpoint 再送 5Hz（起動ログの設定 / GCS 実測 Hz / 30 s を超えて継続） | NOT RUN | NOT RUN |
| B-4 | 1 ポート運用（`sudo fuser -v /dev/ttyAMA0` / `GPS_INPUT: 有効（15Hz, REF基準）`） | NOT RUN | NOT RUN |
| B-5 | 位置誤差（Motive 実測と `AR_HOOK_START_*` の差） | NOT RUN | NOT RUN |

### 7.3 貼る実出力（該当行をそのまま。**要約・言い換えをしない**）

```text
NOT RUN
```

## 8. 貼り付け先（1 か所にまとめない。下表の各文書へ転記する）

| 記入内容 | 文書 | 節 |
|---|---|---|
| B-1〜B-5 の要約（1 項目 1 行） | [BENCH_RESULT.md](results/BENCH_RESULT.md) | §7.6.2.1（§7.6.2 内の「B-1〜B-5」表） |
| B-1〜B-5 の詳細・生ログ・実施条件 | [REAL_MACHINE_VERIFY.md](REAL_MACHINE_VERIFY.md) | §8.1.1（§8.1 の下に新設） |
| 実機検証状況（RUN / NOT RUN の一覧） | [手動誘導マニュアル.md](手動誘導マニュアル.md) | §12.5 |
| GUIDED タイムアウト / 偽 armed / リンク断の実機挙動 | [FAILSAFE_CHECKLIST.md](FAILSAFE_CHECKLIST.md) | §3.6 |
| 実装と文書の乖離（本ファイル §9 の追記） | 本ファイル | §9 |

**ログの実体（`runB_*.txt` / CSV / Motive 記録）はリポジトリにコミットしない。** 文書には要約と
引用行だけを書きます（[REAL_MACHINE_VERIFY.md](REAL_MACHINE_VERIFY.md) §7 と同じ方針）。

## 9. 実装と文書の乖離（2026-12-02 時点。**コードは直さない**。判明した順に追記する）

| # | 乖離の内容 | 根拠（コード / 文書） | 扱い |
|---|---|---|---|
| D1 | 安全条件（プロペラ無し・機体固定）と、B-1 の「1.35 m 以上への到達」は**物理的に両立しない** | 本ファイル §1.1。`alt_rel >= TAKEOFF_ALT*0.9`（`AR-hook1.py:2078-2079`）は実際の上昇が前提 | プロペラ無しでは B-1 後半・B-2 後半を `NOT RUN` のまま残す。実施可否は人間が判断 |
| D2 | 要件の「レート 0.5 m/s で頭打ち」は**キー経路には掛からない**（キーは偏差クランプのみ） | `commit_target_command(..., apply_rate_limit=False)`（`AR-hook1.py:3589-3593`）。`TARGET_MAX_SPEED_MPS=0.50` は `:114` | キー操作の観測対象外として記録。コードは直さない |
| D3 | `w` / `z`（上下）は**離陸高度到達後（`initial_target_set=True`）のみ**有効 | `AR-hook1.py:3565-3567` | 上下クランプは「到達後」の条件付き観測項目にする |
| D4 | setpoint 再送は**送信ログを出さない**ため、「送信行数で数える」が AR-hook ログだけでは不可能 | `resend_target_if_due()` に print が無い（`AR-hook1.py:1483-1527`） | 実測は GCS 側（MAVLink Inspector / tlog）で行う（§4 B-3） |
| D5 | `✓ 離陸高度到達: home相対 1.50m` の `1.50` は**定数の表示**で、実測高度ではない | `AR-hook1.py:2094-2098`（`TAKEOFF_ALT` を整形して出力） | 実測到達高度は CSV `GPS_Drone_Z_m` 等で別途記録する |
| D6 | [BENCH_RESULT.md](results/BENCH_RESULT.md) §7.6.2 の見出しは「B. GUIDED 自動移動（`AR_HOOK_AUTO_START`）」で、B1〜B10 は**自動移動**の項目。本検証の B-1〜B-5 は**スペース離陸＋手動キー**で内容が異なる | `BENCH_RESULT.md` の §7.6.2（見出しと B1〜B10 の表） | §7.6.2 に **§7.6.2.1「B-1〜B-5」** の別表を追加し、既存 B1〜B10 は変更しない（節番号の重複を明記） |
| D7 | [REAL_MACHINE_VERIFY.md](REAL_MACHINE_VERIFY.md) §8.1 は「**A（ベンチ再計測）専用**」と明記されているが、本タスク要件は §8.1 に B の結果も追記すること | `REAL_MACHINE_VERIFY.md` §8.1 の末尾「**§8.1 は A（ベンチ再計測）専用**です」 | §8.1 の下に **§8.1.1** を新設して B を分離記入し、A 専用の記述は残す |
| D8 | [手動誘導マニュアル.md](手動誘導マニュアル.md) §12.2 が `AR_HOOK_SETPOINT_RESEND_HZ` を「**未実装**（タスク 90703 予定）」としているが、実装済み | `7c4b050`（`AR-hook1.py:252-269`） | 今回の追記で「実装済み・実機未確認（NOT RUN）」に修正する（文書のみ） |
| D9 | B-5 の位置誤差に**合否しきい値の定義が文書に無い**（測り方だけがある） | `実験手順書.md` §6.1.4、`BENCH_RESULT.md` §7.6.2 は測り方のみ | しきい値は人間が事前に決めて記入する欄にする（勝手に決めない） |

## 10. やってはいけないこと（本検証に限る）

- `send_GPS3.py` の同時起動（GPS_INPUT の二重送信）。
- 既定値の変更（`AR_HOOK_TAKEOFF_ALT_M` / `AR_HOOK_AUTO_TAKEOFF` / `AR_HOOK_SETPOINT_RESEND_HZ` など）。
  変えた場合は §7.1 に理由つきで記録する（勝手に変えない）。
- 自動離陸の有効化（`AR_HOOK_AUTO_TAKEOFF=1`）。本検証は**スペースキー 1 回**の確認なので使わない。
- プロペラ装着・固定解除を「検証のため」にエージェントが推奨すること（人間の判断）。
- CSV への新しい列の追加、`AR-hook1.py` 等コードの変更、`main` への操作、`push`。
- ログの実体（`runB_*.txt` / CSV）のコミット、実測値の推測による記入、`NOT RUN` の無断削除。

