STEP5: モデル化の整理。STEP1～4の上に配置する。
上書き: PM_MODEL_RHS.m, PM_MODEL_STEP.m。その他は追加。削除なし。
TEST_MODEL_STEP5 を実行。結果ZIPのみ配置先に直接出力。
M01/M02/M03/M04の力学・遷移式は維持。
M05/M06はPD補正加速度に対応する理想誤差系のjerk/snapを使用。
M05/M06のRK4各段で周期内Taylor参照を評価する。
M04の初期機体速度誤差は生成Vfdの離散誤差微分と連続誤差系の差が候補。未修正・未確定。
M03時定数0.5秒、PD=[2 2]は比較用暫定値。HLC等価性は未証明。
試験はSTEP4と同じ条件。MATLAB実行未確認。CBF/MPC追加なし。
