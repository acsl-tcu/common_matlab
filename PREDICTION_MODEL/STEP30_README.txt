STEP30: M06 形式微分係数の解析化（既存ファイル変更なし）
qz, q'b が非零、単位球・接空間上で定義。
alpha=(az+g)/qz, P=I-bb', C=I-q e3'/qz, B=I-b q'/(q'b).
方向加速度の変分 delta bdd=P delta u に対して、低階の q,qdot,qdd,q''' は不変。
鉛直仮想加速度生成列を固定すると、delta f''=-f q' delta bdd/(q'b)。
delta q''''=-f B delta bdd/(mQ L)。
delta pL^(6)=alpha C delta q''''。
従って D=-alpha f/(mQ L) C B P。水平2行と b' を積層して解く。
真の時間微分ではなく既存HLCの形式生成列に対する導出。
alpha,f が非零なら、B は b の接平面から q の接平面への同型、C の水平2行も q の接平面から R2 への同型（qz 非零）。よって積層行列は正則。
TEST_MODEL_STEP30 は STEP29 の差分係数方式と解析係数方式を同一4000状態で比較する。結果ZIPのみ出力。MATLAB実行未確認。
