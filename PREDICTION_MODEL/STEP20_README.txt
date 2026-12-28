M04の理論整理。連続時間モデルとHLC瞬時復元を混同しないAPIを追加。
連続系: e'=Ac e, v^(j)=F1 Ac^j e。HLC生成列: v_j=F1 Ad^j e。
Ad=I+H Ac+O(H^2) であり、Ad^j は時間微分演算子ではない。
連続系の物理出力はPM04_OUTPUT、瞬時復元はPM04_HLC_OUTPUT。
後者は状態微分を返さない。元のHLCの特異点を除去したものではない。
TEST_MODEL_STEP20 は局所方向微分の中心差分検証。時間積分・未来予測なし。
既存ファイル変更なし。MATLAB実行未確認。
