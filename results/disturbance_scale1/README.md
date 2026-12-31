# 外乱条件 scale = 1

卒論6.2.4の追加試行。既存のKMECが24.400 sで終了する試行とは別の記録。
nominal/HL_scale_1.mat，mec/KMEC_scale_1.mat，mec/LKMEC_scale_1.mat を使用。
3ログとも fExp=0。提供ログの解析であり，実機での検証は行っていない。

- figures/ に個別のベクトルPDF，scale1_figures.pdf に全6図を収録。
- data/ の手法別CSVは agent 1 の飛行フェーズの正時刻全点。time_s はログ時刻。位置は推定値，ref は目標，err は推定値から目標を引いた値。入力順は推力，ロール，ピッチ，ヨー。input は補償込み，delta_u は補償入力経路の出力。plantInput = input + disturbance を全点で照合。
- RMSE.csv の common は3条件共通の120点，recorded は各記録全体。xyz_m_1～3 は x,y,z 軸別。rmse3d_m は3軸の誤差二乗和を時刻で平均した後に平方根を取った値。欠けた記録の補間なし。
- analysis.mat に元のmetadata，抽出データ，集計表を収録。外乱波形名は experiment_disturbance_sweep，設定7～37 s，ランプ2 s。発散判定は制御入力のいずれかの成分の絶対値が20以上。
- 軌道図の丸印はKMECの最終点。入力図の横軸は7 sを原点とし，左列は縦軸を拡大，右列は開始後3秒の全振幅。KMEC終了後は空白。
- 再生成は common_matlab/experiment に同梱のスクリプトを置き，リポジトリ直下で MATLAB R2024b の -batch "addpath('experiment'); analyze_scale_one" を実行後，python experiment/plot_scale_one.py を実行。数値データは results/disturbance_scale1 直下に生成される。
