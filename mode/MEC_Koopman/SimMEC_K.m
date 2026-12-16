tmp = matlab.desktop.editor.getActive;
dir = fileparts(tmp.Filename);
if ~contains(path,dir)
    cd(erase(dir,'\mode'));
[~, tmp] = regexp(genpath('.'), '\.\\\.git.*?;', 'match', 'split');
cellfun(@(xx) addpath(xx), tmp, 'UniformOutput', false);
close all hidden; clear ; clc;
userpath('clear');
end
%%
ts = 0; % initial time
dt = 0.025; % sampling period
te = 65; % terminal time
time = TIME(ts,dt,te); % instance of time class
in_prog_func = @plot_sim_mec_k; % in progress plot
post_func = @plot_sim_mec_k; % function working at the "draw button" pushed.
% motive = Connector_Natnet_sim(1, dt); % imitation of Motive camera (motion capture system)
logger = LOGGER(1, size(ts:dt:te, 2), 0, [],[]); % instance of LOOGER class for data logging
logger.display_func = @(agent, time) build_display_vector(agent, time);
logger.display_on = true;
fprintf("表示物\nref:[px, py, pz]  est:[px, py, pz]  U:[T, tx, ty, tz]\n\n");


initial_state.p = arranged_position([0, 0], 1, 1, 0);
initial_state.q = [1; 0; 0; 0];
initial_state.v = [0; 0; 0];
initial_state.w = [0; 0; 0];

agent = DRONE;
agent.parameter = DRONE_PARAM("DIATONE"); %ノミナルモデル．DRONE_PARAMのパラメータを上書きしている．
% プラントモデル定義 ================================================================================================================================
plant_model = Model_EulerAngle(dt, initial_state, 1);
nominal_plant_parameters = plant_model.param.param;
% plant_model = MODEL_CLASS(agent,Model_EulerAngle(dt, initial_state, 1));
% デフォルト物理パラメータ(DRONE_PARAM準拠: 2025/07/07時点)
% 1:mass=0.75  |  2,3:Lx,y=0.16  |  4,5: lx,y=0.08  |  6,7,8: jx,y,z=0.06  |  9: gravity=9.81
% 10,11,12,13: km(各ロータ定数)=0.0301  |  14,15,16,17: k(推力定数)=8.0e-6  |  18: rotor_r=0.0392

% ↓パラメータの上書き モデル誤差をプラントに与える
% plant_model.param.param(1) = 0.7875; % ５％減->0.7125 ５％増->0.7875
% plant_model.param.param(1) = 0.8;
% plant_model.param.param(1) = 0.6; % ５％減->0.7125 ５％増->0.7875

% モデル誤差
% result確認するときこっち
% plant_model.param.param(6) = 0.21; % 0.18<jx,jy<0.22ぐらいが良き
% plant_model.param.param(7) = 0.21; % 

% dataset確認するときこっち
% plant_model.param.param(6) = 0.2; % 0.18<jx,jy<0.22ぐらいが良き
% plant_model.param.param(7) = 0.2; % 

agent.plant = MODEL_CLASS(agent,plant_model);
agent.plant.inputField = 'plantInput';
% agent.plant = MODEL_CLASS(agent,Model_EulerAngle(dt, initial_state, 1));
% agent.plant = MODEL_CLASS(agent,Model_Quat13(dt, initial_state, 1)); % Model_Quat13
%===================================================================================================================================================
agent.sensor.set_function_class("direct", DIRECT_SENSOR(agent, 0.0,struct("output_list",["p","q"])));
% agent.sensor = DIRECT_SENSOR(agent, 0.0); % modeファイル内で回すとき
% agent.estimator.set_function_class("ekf", EKF(agent, Estimator_EKF(agent,dt,MODEL_CLASS(agent,Model_EulerAngle(dt, initial_state, 1)))));

agent.estimator.set_function_class("ekf", EKF(agent, Estimator_EKF(agent,dt,MODEL_CLASS(agent,Model_EulerAngle(dt, initial_state, 1)),["p", "q"])));



trajectory_args = {"gen_ref_circle",{"freq",10,"center",[0;0;1],"radius",1.0},4};
% trajectory_args = {"gen_ref_for_hovering", {"position", [0;0;1]}};
% trajectory_args = {"gen_ref_star", {"freq",-10,"center",[0;0;1],"radius",1.0}};
% trajectory_args = {"gen_ref_p2p", {"p0",[0;0;1],"pf",[1;1;1],"T",10}};
% trajectory_args = {"gen_ref_spline", {"point",17,"order",3,"filename",4,"ManualSetting",0,"point_dt",5,}};
% trajectory_args = {"gen_ref_circle",{"freq",10,"center",[0;0;1],"radius",1.0},4}; % 最後は微分回数(ドローンだけの時は4，他は他に合わせる)
% trajectory_args = {"gen_ref_lemniscate",{"freq",10,"orig",[0;0;1],"radius",1.0,"phase",0.0,"x",1},4}; % 最後は微分回数(ドローンだけの時は4，他は他に合わせる)
% trajectory_args = {"gen_ref_square", {"T",10}};
% trajectory_args = {"gen_ref_saddle", {"freq",10,"center",[0;0;1],"radius",[1 1 0.5],"phase",0}}; % これ位相ずらす必要あるんかな…

agent.reference.set_function_class("time_varying", TIME_VARYING_REFERENCE(agent,trajectory_args));

% agent.reference.set_function_class("time_varying", TIME_VARYING_REFERENCE(agent,{"gen_ref_random", {"T",32,"start",[0;0;0.6],"seed",42}}));%seedを固定すると同じ軌道，外すとランダム軌道
% % % これ使うやつ↓
% seed = app.initial_setting.trajectory_seed;
% agent.reference.set_function_class("time_varying", TIME_VARYING_REFERENCE(agent,{"gen_ref_random", {"T",50,"start",[0;0;1],"seed",seed}}));%seedを固定すると同じ軌道，外すとランダム軌道

% agent.reference.set_function_class("time_varying", TIME_VARYING_REFERENCE(agent,{"gen_ref_spline",{"point",10,"order",9,"point_dt",5,"ManualSetting",0,"check",1}}));%seedを固定すると同じ軌道，外すとランダム軌道


agent.reference.set_function_class("takeoff", TAKEOFF_REFERENCE(agent,"zd",1));
agent.reference.set_function_class("landing", LANDING_REFERENCE(agent,"dt",dt,"vd",0));

% agent.reference.time_varying = TIME_VARYING_REFERENCE(agent,{"gen_ref_flower",{"freq",15,"orig",[0;0;1],"radius",1.0},"HL"});
% agent.reference.time_varying = TIME_VARYING_REFERENCE(agent,{"gen_ref_lemniscate_3D",{"freq",10,"orig",[0;0;1],"size",[1,0.5],"phase",[0,0]},"HL"});
% agent.reference.time_varying = TIME_VARYING_REFERENCE(agent,{"gen_ref_star",{"freq",15,"orig",[0;0;1],"radius",1.0},"HL"});
% agent.reference.time_varying = TIME_VARYING_REFERENCE(agent,{"gen_ref_triangle",{"freq",10,"orig",[0;0;1],"size",1.0},"HL"});
% agent.reference.time_varying = TIME_VARYING_REFERENCE(agent,{"gen_ref_heart",{"freq",10,"orig",[0;0;1],"size",1.0},"HL"});



agent.cha_allocation.a.reference="takeoff";
agent.cha_allocation.t.reference="takeoff";
agent.cha_allocation.f.reference = "time_varying";
agent.cha_allocation.l.reference="landing";

agent.controller.set_function_class("nominal", HLC(agent,Controller_HL(dt)));

agent.controller.set_function_class("mec", MECKC(agent,Controller_HL(dt)));
% Optional experiment settings are applied after each automatic reset.
if isfield(Setting, 'mecGainFile')
    gainData = load(Setting.mecGainFile, 'K_full');
    agent.controller.mec.K_full = gainData.K_full;
end
if isfield(Setting, 'disableMEC') && Setting.disableMEC
    agent.controller.mec.K_full(:) = 0;
end
% agent.controller.mec.disturbanceFcn = @excitation_sweep_cos;
if isfield(Setting, 'disturbanceScale')
    scale = Setting.disturbanceScale;
    agent.controller.mec.disturbanceFcn = @(t) scale * experiment_disturbance_sweep(t);
end
agent.controller.mec.disturbanceFcn = @(t) zeros(4,1); % 外乱オフ

% agent.controller.mec=MECKC(agent,Controller_HL(dt));
% agent.controller.nominal = FUNCTIONAL_HLC_SERVO(agent,Controller_FHL_Servo(dt));
% agent.controller.mec=MECKC(agent,Controller_FHL_Servo(dt));
% agent.cha_allocation.controller=["nominal","mec"];%cha_allocationにコントローラー登録
agent.cha_allocation.a.controller = "nominal";
agent.cha_allocation.t.controller = "nominal";
agent.cha_allocation.f.controller = ["nominal", "mec"];
% agent.cha_allocation.f.controller = "nominal";
agent.cha_allocation.l.controller = "nominal";
% 自動保存名に使用する、この試行の設定。
Setting.auto_save.trajectory = erase(agent.reference.time_varying.generator_name, "gen_ref_");
Setting.auto_save.model_indices = find(plant_model.param.param ~= nominal_plant_parameters);
Setting.auto_save.model_values = plant_model.param.param(Setting.auto_save.model_indices);
if isfield(Setting, 'mecGainFile')
    Setting.auto_save.gain_file = string(Setting.mecGainFile);
else
    Setting.auto_save.gain_file = string(MECKC.GAIN_FILE);
end
if ~any(agent.cha_allocation.f.controller == "mec") || ~any(agent.controller.mec.K_full(:))
    Setting.auto_save.method = "HL";
elseif contains(upper(Setting.auto_save.gain_file), "LYKL")
    Setting.auto_save.method = "LKMEC";
else
    Setting.auto_save.method = "KMEC";
end

function v = build_display_vector(agent, time)
% コンソール表示用の文字列を作る。
% 参照位置、推定位置、入力、推定質量を並べる。
idx = 1;
if ~isprop(agent(idx).reference.result.state, "xd")
    v = [];
    return
end
xd = agent(idx).reference.result.state.xd;
if isfield(agent(idx).estimator.result, "state")
    p = agent(idx).estimator.result.state.p;
else
    p = [NaN; NaN; NaN];
end
u = agent(idx).controller.result.input;
v = sprintf("%c %.3f : R [%7.3f,%7.3f,%7.3f] : P [%7.3f,%7.3f,%7.3f] : U [%7.3f,%7.3f,%7.3f,%7.3f]",agent(idx).cha, time.t, xd(1:3)', p', u');
end

function disturbance = excitation_sweep_cos(t)
% Deterministic thrust and body-torque disturbance, sampled at simulation time.
amplitude = [1; 0.1; 0.1; 0.1];
startHz = [0.1; 0.2; 0.3; 0.4];
endHz = [2.0; 1.8; 1.6; 1.4];
startTime = 7;
endTime = 47;
rampTime = 2;
if t < startTime || t >= endTime
    disturbance = zeros(4,1);
    return
end
elapsed = t - startTime;
sweepRate = (endHz - startHz) / (endTime - startTime);
phase = 2*pi*(startHz*elapsed + 0.5*sweepRate*elapsed^2);
rampFraction = min([elapsed/rampTime, (endTime-t)/rampTime, 1]);
envelope = 0.5*(1 - cos(pi*rampFraction));
disturbance = amplitude .* envelope .* cos(phase);
end
