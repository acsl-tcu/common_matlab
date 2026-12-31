# 円軌道飛行のログ比較

MATLAB R2024bでユーザー指定の3つの保存ログを再解析。検証用の合成データは使用していません。実機での新たな実験検証も行っていません。

## ファイル

- `00_all_figures_and_RMSE.pdf`: RMSEと全6図をまとめた7ページのPDF
- `01_trajectory_3D.pdf`, `02_trajectory_xy.pdf`: 3手法と目標軌道の比較
- `03_input_thrust.pdf`〜`06_input_yaw.pdf`: 各ページにHL/KMEC/LKMECの3段。各段に入力と補償入力を重ねて表示
- `RMSE_comparison.csv`: 軸別、xy、3Dの位置RMSEとHLに対する3D改善率
- `*_flight_data.csv`: 図とRMSEに使用した全数値（時刻、位置、目標、誤差、入力、補償入力）
- `comparison_data.mat`: 同じ数値、元ファイルパス、評価表
- PNGはPDFの確認用プレビュー

## 評価方法

agent 1、phase=f、共通の有効タイムスタンプ 7.000〜46.975 s、各1600点。
離着陸、NaNフェーズ、時刻0の初期化項目を除外。各手法で位置・目標・入力・補償入力が有限の点を抽出し、その共通時刻を使用。補間、時間合わせ、位置の平行移動は行っていません。

位置誤差 e = estimator.result.state.p - reference.result.state.p [m]。
軸別RMSE=sqrt(mean(e_axis.^2))、xy RMSE=sqrt(mean(ex.^2+ey.^2))、3D RMSE=sqrt(mean(ex.^2+ey.^2+ez.^2))。軸別RMSEの和は用いません。

inputはagent.input（controller.result.inputとの一致を検査）、補償入力はcontroller.result.delta_u。スラスト[N]、roll/pitch/yawトルク[Nm]であり角度ではありません。inputは補償込みの保存値です。
HLにはdelta_uの保存項目がないため、補償なしの定義として0を表示・CSV保存しています。HLの補償入力は実測された列ではありません。
時系列の横軸は共通飛行開始時刻からの経過時間。CSVにはログ絶対時刻も保存。座標系とzの符号はログのまま。共通目標の一致=1（許容差1e-9 m）。

|手法|x RMSE [m]|y RMSE [m]|z RMSE [m]|xy RMSE [m]|3D RMSE [m]|対HL改善率|
|---|---:|---:|---:|---:|---:|---:|
|HL|0.054472|0.154034|0.000055|0.163382|0.163382|0.00%|
|KMEC|0.061213|0.158375|0.000331|0.169793|0.169793|-3.92%|
|LKMEC|0.055471|0.153915|0.000056|0.163606|0.163606|-0.14%|

各手法1試行のログ比較です。改善率は今回のログ間の記述的比較で、統計的有意差や補償器単独の因果効果を示すものではありません。

## 元データ

- HL: `C:\Users\yuriy\Desktop\００研究室\報告会\１１月中間報告会\data\done_HL_circle_001_ME6_0p2_ME7_0p2_Log(19-Nov-2026_15_50_27).mat`（飛行候補1600点、非有限データ除外0点、保存されたfExp=0）
- KMEC: `C:\Users\yuriy\Desktop\００研究室\報告会\１１月中間報告会\data\done_KMEC_circle_001_ME6_0p2_ME7_0p2_4reiki_last_KL_err_20261106_173753_gain_controllable_dlqr_QW_0p5_R_95_20261119_172222_850_Log(19-Nov-2026_17_24_43).mat`（飛行候補1600点、非有限データ除外0点、保存されたfExp=0）
- LKMEC: `C:\Users\yuriy\Desktop\００研究室\報告会\１１月中間報告会\data\done_LKMEC_circle_001_ME6_0p2_ME7_0p2_4reiki_last_LYKL_err_20261106_163610_gain_controllable_dlqr_QW_0.5_R_10_20261119_173557_829_Log(19-Nov-2026_17_36_49).mat`（飛行候補1600点、非有限データ除外0点、保存されたfExp=0）

保存メタデータfExpは3ファイルとも0です。実機実験データとしての検証済みという意味ではなく、提供されたログの数値を解析した結果です。

## 再生成

リポジトリ直下でMATLAB R2024bの `-batch` を使用:

```matlab
addpath('experiment');
generate_circle_comparison;
```

引数で入力フォルダと新規出力フォルダを指定できます。既存の出力フォルダは上書きしません。
