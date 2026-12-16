function plot_sim_mec_k(app)
% 位置追従と制御入力
app.logger.plot({1, "p", "er"}, "ax",app.UIAxes, "xrange",[app.time.ts,app.time.te], "fig_num",1);
app.logger.plot({1, "input", ""}, "xrange",[app.time.ts,app.time.te], "fig_num",6);
app.logger.plot({1, "p1-p2-p3", "er"}, "color",0, "fig_num",9);

% MEC補償と外乱は飛行フェーズで記録される
if any(app.logger.Data.phase(1:app.logger.k) == 'f')
    app.logger.plot({1, "controller.result.delta_u", ""}, "phase","f", "xrange",[app.time.ts,app.time.te], "fig_num",7);
    app.logger.plot({1, "controller.result.disturbance", ""}, "phase","f", "xrange",[app.time.ts,app.time.te], "fig_num",8);
    app.logger.plot({1, "controller.result.plantInput", ""}, "phase","f", "xrange",[app.time.ts,app.time.te], "fig_num",10);
end
end
