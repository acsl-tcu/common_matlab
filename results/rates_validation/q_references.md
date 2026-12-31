# reference の state.q を参照する箇所

リポジトリ内の MATLAB ソースを対象に、直接参照、状態全体の取得、変数名を指定して読み出す処理を調査した。行番号は今回の変更時点のもの。状態全体を引き渡す箇所では、呼び出し先や設定によって q の使用有無が変わる。

## SimMEC_K で実行される経路

| ファイルと行 | 処理 |
|---|---|
| mode/MEC_Koopman/SimMEC_K.m 81, 97–100, 124–128 | 飛行時は time_varying と HLC・MECKC を選択。離着陸は別の reference。 |
| @SimExp/do_prop.m 13–18 | 選択したモジュールの出力を reference.result に設定する。 |
| controller/HLC.m 20–21, 31–38 | 目標値は ref.state.xd。姿勢はモデル側から取得し、目標 yaw は xd(4) を使う。 |
| controller/MECKC.m 44–55, 70 | model.state.q と model.state.w、および推定履歴を使う。参照 q は読まない。 |
| assets/logger/LOGGER.m 132, 142–143 と assets/state_copy.m 7–22 | reference の状態を全項目コピーするため、q と追加された w も記録される。 |
| mode/MEC_Koopman/SimMEC_K.m 146–162 と plot_sim_mec_k.m 1–12 | 表示は xd の位置、推定値、入力などを使用。参照 q は使わない。 |

## 他モードと汎用の状態取得

- controller/@TSCF_VEHICLE/TSCF_VEHICLE.m 24–30 は ref.state.q(3) を直接読む。車両用の制御器であり、今回の飛行では選択されない。
- controller/FUNCTIONAL_HLC_SERVO.m 29、HLC_ATMEC.m 83、HLC_MEC.m 36、MPC_FMINCON.m 64 は ref の状態全体を get() で取得する処理を持つ。DIRECT_CONTROLLER.m 18–34 は項目名でコピーする。状態一覧に q や w が含まれると取得対象になり得る。
- controller/@HLC_SUSPENDED_LOAD/HLC_SUSPENDED_LOAD.m 23–26、HLC_SPLIT_SUSPENDED_LOAD.m 37–40 は xd がない場合に限り状態全体を読む。
- controller/APID_CONTROLLER.m 27,34,38、PID_CONTROLLER.m 53–55、PID_BASED_CONTROLLER.m 32 は設定された関数に状態を渡す。個々のコールバックで q を使うかは設定に依存する。
- controller/@TRACKING_MPC/TRACKING_MPC.m 61–62 は ref.xd を使用。experiment/compare_no_mec_results.m 27 と verify_mec_disturbance_comparison.m 22 の目標 yaw も xd(4)。

## ログの再生・解析・描画

- assets/logger/C_Logger_Replay.m 19–20 は reference の状態全体を復元する。C_Logger_Query.m 147–148 は属性 r を reference.result に対応付ける。assets/calc_rmse.m 15 は指定項目が存在する場合に参照値を使用する。
- @SimExp/SimExp.m 88 と別版 SimExp_miya.m 89 には q の er 描画指定がある。plot/figure_plot_for_AROB2022.m 24,101 は q の r 系列を明示的に読む。
- plot/plot_from_severalData_2.m 206–224 は指定項目が q で属性に r があれば reference.result.state.q を読む。保存済みのログを対象とする。
- reference/TIME_VARYING_REFERENCE.m の obj.ref.q(t) は軌道生成側の関数であり、保存済み state.q の読み出しとは異なる。gen_ref_random では今回追加した分岐で姿勢を設定する。

他モードは静的調査のみ。外部スクリプト、実行時に指定される任意のコールバック、バイナリモデル内部の参照は網羅性を確認していない。
