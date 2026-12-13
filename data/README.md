# 実験データ

2026-12-12の実機出力から集計CSVを抽出しました。session_01は12試行、session_02は16試行です。試行番号はセッションごとに独立しています。生の時系列ログや学習済みバイナリは未収録です。

- rms_after3s: 3秒以降の角度RMS（度）
- max_angle_after3s: 同区間の最大絶対角度（度）
- max_dt_us / max_proc_us: 最大周期 / 最大処理時間（µs）
- rl_updates: 累積Q更新回数
- model_updates: 固定NNの累積学習回数
- mean_reward: 平均報酬
- explores: ランダム探索回数
- epsilon: 試行終了時の探索率

READMEの比較はPD、AI、RL EVALのみを対象とし、3495更新の評価にはsession_02の最初の試行も含めます。`python tools/summarize.py` で再集計できます（追加ライブラリ不要）。

## 60秒倒立の追加確認

2026-12-13にV4.1（60秒版）で設定時間まで倒立を維持できたことを確認しました。終了ログが未提供のため、集計CSVには追加していません。角度RMS、フォールバックの有無などは未確認です。
