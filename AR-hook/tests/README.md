# AR-hook のテストと検証ツール

リポジトリ直下から、PC 上で単体テストと同梱の模擬 MAVLink テストをまとめて実行できます。

```bash
python3 -m pytest -q AR-hook/tests
```

個別に実行する場合は `AR-hook/tests/test_local_frame.py` のようにファイルを指定します。

| スクリプト | 用途 |
|---|---|
| [verify_sitl.py](verify_sitl.py) | 同梱スタブを使う PC 上の検証 |
| [run_sitl_verify.sh](run_sitl_verify.sh) | ArduPilot SITL を起動する一括検証。[SITL 手順](../docs/SITL_SETUP.md) |
| [bench_check.py](bench_check.py) / [bench_log_check.py](bench_log_check.py) | ベンチ計測とログ判定。[実機検証手順](../docs/REAL_MACHINE_VERIFY.md) |
| [bench_failsafe_check.py](bench_failsafe_check.py) | オフライン試験の一括実行とベンチ再現手順の表示 |
| [make_dummy_csv.py](make_dummy_csv.py) / [simulate_target_limits.py](simulate_target_limits.py) | ダミー CSV の生成と目標制限のシミュレーション |

個別の検証ツールは `python3 AR-hook/tests/bench_failsafe_check.py --offline` のように起動できます。
