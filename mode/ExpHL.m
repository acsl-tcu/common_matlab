ts = 0; % initial time
dt = 0.025; % sampling period
te = 10000; % termina time
time = TIME(ts,dt,te,1);%差後の1はagentの数
in_prog_func = @(app) in_prog(app);
post_func = @(app) post(app);
logger = LOGGER(1, size(ts:dt:te, 2), 1, [],[]);

motive = Connector_Natnet('192.168.101.59'); % connect to Motive
motive.getData([], []); % get data from Motive
rigid_ids = [1]; % rigid-body number on Motive
sstate = motive.result.rigid(rigid_ids);
initial_state.p = sstate.p;
initial_state.q = sstate.q;
initial_state.v = [0; 0; 0];
initial_state.w = [0; 0; 0];

agent = DRONE;
% agent.plant = DRONE_EXP_MODEL(agent,Model_Drone_Exp(dt, initial_state, "udp", )[1, 252]));
agent.plant = DRONE_EXP_MODEL(agent,Model_Drone_Exp(dt, initial_state, "serial", "COM3"));
agent.parameter = DRONE_PARAM("DIATONE");
agent.estimator = EKF(agent, Estimator_EKF(agent,dt,MODEL_CLASS(agent,Model_EulerAngle(dt, initial_state, 1)),["p", "q"]));
agent.sensor = MOTIVE(agent, motive, dt);
agent.input_transform = THRUST2THROTTLE_DRONE(agent,InputTransform_Thrust2Throttle_drone()); % 推力からスロットルに変換

% Leave exactly one reference_args line uncommented.
% for datasets 
% reference_args = {"gen_ref_circle",{"freq",10,"center",[0;0;1],"radius",1},4}; % circle
reference_args = {"gen_ref_saddle",{"freq",10,"center",[0;0;0.5],"radius",[1,0,0]},4}; % saddle
% reference_args = {"gen_ref_figure8",{"freq",10,"orig",[0;0;1.0],"size",[1 1 0],"phase",0}}; % figure8
% reference_args = {"gen_ref_circle",{"freq",5,"center",[0;0;0.5],"radius",0},4}; % hovering
% reference_args = {"gen_ref_heart",{"freq",20,"orig",[0;0;1],"size",[1,1,0], "phase",0}}; % circle

% reference_args = {"gen_ref_circle",{"freq",10,"center",[0;0;1],"radius",1},4}; % circle
% reference_args = {"gen_ref_circle",{"freq",8,"center",[0;0;1],"radius",1},4}; % circle
% reference_args = {"gen_ref_circle",{"freq",6,"center",[0;0;1],"radius",1},4}; % circle


% p2pの正方形、hold_time=0にすると四隅で固まらずに飛行可能
% reference_args = {"gen_ref_ptp",{"freq",72,"hold_time",1,"waypoints",[-1 -1 1; repmat([1 -1 1; 1 1 1; -1 1 1; -1 -1 1],3,1)]}}; % square 3 laps, Total: 84s
% reference_args = {"gen_ref_ptp",{"freq",72,"hold_time",1,"waypoints",[-1 -1 1; repmat([1 -1 1; 1 1 1; -1 1 1; -1 -1 1],3,1)]}}; % square 3 laps, Total: 84s

% reference_args = {"gen_ref_ptp",{"freq",57.6,"hold_time",1,"waypoints",[-1 -1 1; repmat([1 -1 1; 1 1 1; -1 1 1; -1 -1 1],3,1)]}}; % square 3 laps, Total: 69.6s
% reference_args = {"gen_ref_ptp",{"freq",43.2,"hold_time",1,"waypoints",[-1 -1 1; repmat([1 -1 1; 1 1 1; -1 1 1; -1 -1 1],3,1)]}}; % square 3 laps, Total: 55.2s
% reference_args = {"gen_ref_ptp",{"freq",57.6,"hold_time",1,"waypoints",[-1 -1 1; repmat([1 -1 1; 1 1 1; -1 1 1; -1 -1 1],3,1)]}}; % square 3 laps, Total: 69.6s





% Align the first point with the EKF position when flight starts.
% agent.reference.time_var.fAnchorXYToEstimator = true;
agent.reference.set_function_class("time_var", TIME_VARYING_REFERENCE(agent, reference_args));
agent.reference.set_function_class("takeoff", TAKEOFF_REFERENCE(agent, "zd", 0.5));
agent.reference.set_function_class("landing", LANDING_REFERENCE(agent, "dt", dt, "vd", 0.1));
agent.reference.set_function_class("go2ini", GO_TO_FLIGHT_INITIAL_STATE_REFERENCE(agent));

% agent.reference.time_var= TIME_VARYING_REFERENCE(agent,{"gen_ref_saddle",{"freq",10,"orig",[0;0;1],"size",[0,0,0]},"HL"});%{"Case_study_trajectory",{[0,0,0.6]},"HL"});
% agent.reference.time_var=TIME_VARYING_REFERENCE(agent,{"gen_ref_hl_demo_multi", {"hover",[0 0 0.6]}});
hlc_param = Controller_HL(dt);
hlc_param.explore.enable = 0;
hlc_param.explore.flight_only = 0;
hlc_param.apply_identification_excitation = true;

agent.controller.set_function_class("nominal", HLC(agent, hlc_param));
% 飛行中に誤差補償を使う場合は，下の登録と f.controller の2段構成を有効にする。
% agent.controller.set_function_class("mec", HLC_EDMD_ERROR(agent, Controller_HL(dt)));
% agent.controller.hlc = HLC_EDMD_MEC(agent,Controller_HL(dt));

%%%%%============================================================%%%%%
model_file = fullfile('C:\Users\acsl_students\Documents\GitHub_subfolder\common_matlab\controller\KoopmanBYKYO\HL', 'hl_edmd_mec_nopayload.mat');
assert(isfile(model_file), 'EDMDモデルが見つかりません');

hlc_param = Controller_HL_EDMD_MEC(dt, model_file, 'estimator', true);
agent.controller.set_function_class("hlcEDMD", HLC_EDMD_MEC(agent, hlc_param));
assert(agent.controller.hlcEDMD.residual.loaded, 'EDMDモデルを読み込めませんでした');
%%%%%============================================================%%%%%


agent.cha_allocation.reference = "time_var";
agent.cha_allocation.a.reference = ["takeoff", "go2ini"];
agent.cha_allocation.t.reference = ["takeoff", "go2ini"];
agent.cha_allocation.f.reference = "time_var";
agent.cha_allocation.l.reference = "landing";

agent.set_cha_allocation_for_all("controller", "nominal");
agent.cha_allocation.a.controller = "nominal";
agent.cha_allocation.t.controller = "nominal";
agent.cha_allocation.f.controller = "hlcEDMD";
% agent.cha_allocation.f.controller = "nominal";
agent.cha_allocation.l.controller = "nominal";

% agent.cha_allocation.f.controller = ["nominal", "mec"];
% agent.cha_allocation.f.controller = ["hlcEDMD"];
% agent.cha_allocation.f.controller = ["hlcEDMD", "nominal"];
% agent.cha_allocation.f.controller = ["kmpc","nominal"];
%agent.cha_allocation.f.controller = ["kmpc"];
function post(app)
app.logger.plot({1, "p", "er"},"ax",app.UIAxes,"phase","tfl");
% app.logger.plot({1, "inner_input", ""}, "fig_num", 1,"xrange",[app.time.ts,app.time.te]);
 app.logger.plot({1, "inner_input", ""},"fig_num",3,"phase","tfl");

 app.logger.plot({1, "q", "e"},"fig_num", 4,"phase","tfl");
% app.logger.plot({1, "input", ""},"fig_num", 1,"phase","tfl");
app.logger.plot({1, "v", "er"}, "fig_num", 2,"phase","tfl");
% app.logger.plot({1, "controller.result.input", ""},"fig_num",5,"phase",'f');
 % app.logger.plot({1, "inner_input", ""},"fig_num",3,"phase","tfl");
 app.logger.plot({1, "p1-p2-p3", "er"},"fig_num", 6,"phase",'tfl', "color",0);
 app.logger.plot({1, "controller.result.delta_u_edmd", ""},"fig_num", 10,"phase",'f', "color",0);
 % app.logger.plot({1, "controller.result.u_explore", "er"},"fig_num", 11,"phase",'f');
  app.logger.plot({{1, "controller.result.delta_u_edmd1", ""},{1, "controller.result.input1", ""},{1, "controller.result.u_nom1", ""}},"fig_num", 14,"phase",'f');

 app.logger.plot({{1, "controller.result.delta_u_edmd2", ""},{1, "controller.result.input2", ""},{1, "controller.result.u_nom2", ""}},"fig_num", 12,"phase",'f');
 app.logger.plot({{1, "controller.result.delta_u_edmd3", ""},{1, "controller.result.input3", ""},{1, "controller.result.u_nom3", ""}},"fig_num", 13,"phase",'f');
 % app.logger.plot({1,"sensor.result.bias_eul",""},"fig_num", 14,"phase",'tfl');

 % result.u_nom
 % app.logger.plot({{1, "controller.result.hlc", ""},{1, "controller.result.kmpc", ""}},"fig_num", 5,"phase","f");
 % plot_calc_time(app.logger, app.time)
end
function in_prog(app)
app.TextArea.Text = "estimator : " + app.agent(1).estimator.result.state.get();
end
