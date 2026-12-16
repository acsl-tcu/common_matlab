ts = 0; % initial time
dt = 0.025; % sampling period
te = 100; % termina time
time = TIME(ts,dt,te);
%%-----CBF挿入場所切り替え-------
cbfMode = 0;    % 0: 実入力CBF
                % 1: 仮想入力CBFlogger.display_func = @(agent, time) build_display_vector(agent, tim
%%-----CBF診断表示設定-------
cbfDiagConsole = true;  % 実行中の表示
cbfDiagGraphs  = true;  % 終了後のグラフ
% 6/7: 従来の sampled-data A/D1、8/9: 新 RPI A/D1（飛行前固定）
realCBFId = 9; % 8=ROBUST_POSITIVE_INVARIANCE_A, 9=ROBUST_POSITIVE_INVARIANCE_D1
rpiPayloadMassInterval = [0.132,0.144]; % 事前に宣言する質量区間（推定値で中心を移動しない）
rpiStateSource = "ESTIMATE"; % SIM_TRUTH はシミュレーションの切り分け専用
realCBFGeometryMode = 1;
% 検知半径 [m]（CBF事前準備とセンサに共通の値）
raSensorRadiusM = 5.0;
% if cbfMode==0&&ismember(realCBFId,[8 9]),raSensorRadiusM=10.0;end
%%-----軌道修正方式の設定-------
% "NONE"                : 軌道修正なし（CBFは別設定）
% "STALL_GUIDE"         : 従来方式（停滞誘導・適応的進行調整）
% "DAMPED_RETURN"       : 速度誤差減衰・共通幾何判定・部分復帰
% "PROGRESS_RETURN"     : 回避中の進行速度補正・段階的復帰
% "HLC_LAYER_DECOUPLED" : HLC階層間干渉抑制（飛行前に実際のHLC設定から計算）
% 新3方式は実入力CBF ID3・dt=0.025 sのSim検証用。
% "LOCAL_EXP_C6"        : 新RPI専用、解析的C6局所修正・認証付き解除
trajCorrectionMethod = "LOCAL_EXP_C6";
trajMethodInfo = CBF_TRAJ_METHOD_INFO(trajCorrectionMethod);
trajCorrectionMethod = string(trajMethodInfo.name);
trajCorrectionEnabled = trajMethodInfo.enabled;
if cbfMode==0&&ismember(realCBFId,[8 9])
    assert(ismember(trajCorrectionMethod,["NONE","LOCAL_EXP_C6"]),'CBFTraj:RPICompatibility','For RPI select NONE or LOCAL_EXP_C6.');
else
    assert(trajCorrectionMethod~="LOCAL_EXP_C6",'CBFTraj:RPIRequired','LOCAL_EXP_C6 requires RPI CBF ID 8 or 9.');
end
assert(cbfMode == 0 || ~trajCorrectionEnabled, ...
    'CBFTraj:VirtualUnsupported', ...
    '仮想入力CBFでは軌道修正方式をNONEにしてください。');

%%------------
in_prog_func = @(app) in_prog(app);
% post_func = @(app) post(app, worldObstacles);
logger = LOGGER(1, size(ts:dt:te, 2), 0, [],[]); % target, number, fExp, items, agent_items, option
logger.display_func = @(agent, time) build_display_vector(agent, time);
% logger.display_func = @(agent,time) CBF_REAL_DIAG_VIEW( ...
%     'display',agent,time,build_display_vector(agent,time),cbfDiagConsole);
logger.display_on = true;
fprintf("表示物\nref:[px, py, pz]  est:[px, py, pz]  U:[T, tx, ty, tz]  mL\n\n");

% drone plant setting
agent = DRONE;
agent.parameter = DRONE_PARAM_SUSPENDED_LOAD("DIATONE");
agent.parameter.set("loadmass",0.14);%0.0968);%0.968
agent.parameter.set("cableL",2.0);%0.0968);%0.968
initial_state.q  = [0; 0; 0];
initial_state.w  = [0; 0; 0];
initial_state.vL = [0; 0; 0];
initial_state.p = [0; 0; 0];
initial_state.pT = [0; 0; -1];
initial_state.wL = [0; 0; 0];
initial_state.pL = initial_state.p + initial_state.pT*agent.parameter.cableL;
initial_state.v = [0; 0; 0];
% Note: set the model error after setting "plant"
agent.plant = MODEL_CLASS(agent,Model_Suspended_Load(dt, initial_state,1,agent));%dt,initial,id,agent,modelName
% agent.parameter.set("loadmass",0.01);%0.0968);%0.968
agent.parameter.set("loadmass",0.14);%0.0968);%0.968

% Sim only: getData works after setting "plant"
motive = Connector_Natnet_sim(dt, {{1,"p","q"},{1,"pL","pT"}}); % imitation of Motive camera (motion capture system)
motive.getData(agent);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%% drone setting  %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
agent.sensor.set_function_class("motive", MOTIVE(agent, motive,"output_func",@motive_output,"rigid_id",[1,2],"state_list",{["p","q"],"p"}));
function y = motive_output(obj,data)
% Motiveの生データから、機体姿勢と吊り荷位置・ケーブル方向を整理する。
% 出力は推定器の入力として [p; euler; pL; pT] の形に整形する。
p = data.rigid(obj.rigid_id(1)).p;
pT = data.rigid(obj.rigid_id(2)).p - p;
pT = pT/norm(pT);
y = [p;Quat2Eul(data.rigid(obj.rigid_id(1)).q);data.rigid(obj.rigid_id(2)).p;pT];
end

agent.estimator.set_function_class("ekf", EKF(agent, Estimator_EKF_SuspendedLoad(agent,dt,...
    MODEL_CLASS(agent,Model_Suspended_Load(dt, initial_state, 1,agent,"Load_mL_HL")),...%"Load_mL_HL"
    ["p", "q","pL","pT"])));%expの流用 質量推定有

agent.estimator.set_function_class("loadstate", SUSPENDED_LOAD_STATE_MANAGER(agent));
L = agent.parameter.cableL;
% agent.reference.set_function_class("timevarying", TIME_VARYING_REFERENCE(agent,{"gen_ref_saddle",{"freq",5,"center",[0;0;1.5],"radius",[1,1,0]},6})); %円系軌道
% agent.reference.set_function_class("timevarying", TIME_VARYING_REFERENCE(agent,{"gen_ref_p2p_back_and_forth",{"p0",[0;0;3.0], "p1",[2;2;3.0], "t_go",3.0, "t_hold",3.0, "t_back",3.0},6})); %P2P
% agent.reference.set_function_class("timevarying", TIME_VARYING_REFERENCE(agent,{"gen_ref_triangle",{"freq",9,"center",[0;0;1.5],"radius",[1,1,0]},6})); % triangle
% agent.reference.set_function_class("timevarying", TIME_VARYING_REFERENCE(agent, {"gen_ref_p2p_line", {"p0", [0;0;3.0], "p1", [0;15.0;3.0], "t_go", 15.0}, 6}));
% agent.reference.set_function_class("timevarying", TIME_VARYING_REFERENCE(agent, ...
%     {"gen_ref_p2p_line", { ...
%     "p0", [0; 0; 3.0], ...        % 開始位置
%     "direction", [0; 1; 0], ...   % 進行方向 (y方向)
%     "velocity", 0.5, ...          % 巡航速度 0.5 m/s
%     "t_acc", 3.0, ...             % 3秒かけて滑らかに加速
%     "t_start", 2.0 ...            % 開始2秒後から移動開始
%     }, 6}));
%%----------------------------------
%ウェイポイントリファレンス
flightRouteGenerator = "gen_wp_straight";
flightNominalSpeed = 0.5;
flightRouteParams = {"speed", flightNominalSpeed};

wpRef = WAYPOINT_REFERENCE(agent, ...
    {char(flightRouteGenerator),flightRouteParams,6});

agent.reference.set_function_class("waypoint", wpRef);
%%-----------------------------------------
agent.reference.set_function_class("sload", SUSPENDED_LOAD_REF_ADJUST(agent));
agent.reference.set_function_class("takeoff", TAKEOFF_REFERENCE(agent,"zd",3.0,"te",5));
agent.reference.set_function_class("landing", LANDING_REFERENCE(agent,"dt",dt,"zd",-L,"te",3)); % zd = -Lとするのがミソ：l移行時のrefは牽引物用なので

hlcParam = Controller_HL_Suspended_Load(dt, agent);

switch cbfMode
    case 0
        if ismember(realCBFId,[8 9])
            rpiOptions=struct('payloadMassInterval',rpiPayloadMassInterval,'sensorRadiusM',raSensorRadiusM, ...
                'stateSource',rpiStateSource,'auditTrueMembership',false);
            hlc=HLC_SUSPENDED_LOAD_CBF_REAL(agent,hlcParam,realCBFId,rpiOptions);
        elseif ismember(realCBFId,[6 7])
            jointSampledDataOptions=struct('geometryMode',realCBFGeometryMode,'sensorRadiusM',raSensorRadiusM);
            hlc = HLC_SUSPENDED_LOAD_CBF_REAL(agent,hlcParam,realCBFId,jointSampledDataOptions);
        else
            hlc = HLC_SUSPENDED_LOAD_CBF_REAL(agent, hlcParam, realCBFId);
        end

    case 1
        hlc = HLC_SUSPENDED_LOAD_CBF_VIRTUAL(agent, hlcParam);

    otherwise
        error('Invalid cbfMode');
end

agent.controller.set_function_class("hlc_suspended", hlc);

% CBF診断履歴を初期化
CBF_REAL_DIAG_VIEW('reset');

% 実際に使用しているHLCの結果を診断関数へ渡す
if cbfMode == 0 && trajCorrectionEnabled
    logger.display_func = @(agent,time) CBF_TRAJ_DIAG_VIEW( ...
        'display',agent,time, ...
        CBF_REAL_DIAG_VIEW('display',agent,time, ...
            build_display_vector(agent,time),cbfDiagConsole,hlc), ...
        cbfDiagConsole);
else
    logger.display_func = @(agent,time) CBF_REAL_DIAG_VIEW( ...
        'display',agent,time, ...
        build_display_vector(agent,time),cbfDiagConsole,hlc);
end

agent.set_cha_allocation_for_all("sensor","motive");
agent.set_cha_allocation_for_all("estimator",["ekf","loadstate"]);
%% ============================================================
% ここから障害物・地面の定義
% ============================================================

sceneName = 'scene_cylinders_high_side';
% sceneName = 'scene_gate_square';
% sceneName = 'scene_showcase_13';
% sceneName = 'scene_mixed_obstacles';

% シングル楕円体近似
approxMethod = 'single_ellipsoid';

% 地面
chosenGround = 'ground_z0';

% 障害物生成
worldObstacles = DRONE_OBSTACLES( ...
    sceneName, ...
    approxMethod, ...
    chosenGround);
if cbfMode==0&&ismember(realCBFId,[8 9])
    % Check scenario type only; no obstacle position is used for design.
    assert(isfield(worldObstacles,'dynamicIndices')&&isempty(worldObstacles.dynamicIndices), ...
        'CBFRPI:StaticSceneRequired','New RPI modes require a static scene.');
end
%% ============================================================
% 球形模擬センサ
% ============================================================

% 検知半径 [m]
% raSensorRadiusMはCBF事前準備との共通設定として上で指定。

% センサ設定
raSensorCfg = ra_sim_sensor_config(raSensorRadiusM);

% センサ登録
agent.sensor.set_function_class("cbf_spherical", ...
    CBF_SIM_SPHERICAL_SENSOR( ...
    agent, worldObstacles, raSensorCfg));

% Motiveと球形模擬センサを両方使用
agent.set_cha_allocation_for_all( ...
    "sensor", ["motive", "cbf_spherical"]);
%% 軌道修正器の初期化・登録（障害物・センサ生成後）
if cbfMode == 0 && trajCorrectionEnabled
    if trajMethodInfo.modern
        assert(ismember(realCBFId,[3 4 5 6 7]) && abs(dt-.025)<1e-10, ...
            'CBFTraj:Provider', ...
            '選択方式は実入力CBF ID3/4/5/6/7・25msに対応しています。');
    end

    % modeDir = fileparts(which('SimSuspendedLoadCBFTrajectoryIntegrated'));
    % assert(~isempty(modeDir),'CBFTraj:Path','Simのパスを確認してください。');
    % preflightRoot = fullfile(modeDir,'CBF_TRAJ_PREFLIGHT');
    % if ~isfolder(preflightRoot)
    %     mkdir(preflightRoot);
    % end
    % trajPreflightFolder = tempname(preflightRoot);
    % mkdir(trajPreflightFolder);
    trajPreflightFolder = ''; % 飛行前の診断CSVを保存しない

    trajCfg = struct( ...
        'dt',dt, ...
        'cbfId',realCBFId, ...
        'referenceMethod',1, ...
        'correctionMethod',trajCorrectionMethod, ...
        'waypointRef',wpRef, ...
        'hlc',hlc, ...
        'world',worldObstacles, ...
        'preflightFolder',trajPreflightFolder);

    agent.reference.set_function_class('cbf_traj', ...
        CBF_TRAJ_CREATE_REFERENCE(agent,trajCfg));
else
    wpRef.adaptiveProgress = false; % NONE: 元軌道の時間進行を維持
end

%% リファレンスのフェーズ別実行順序（全登録後に最終確定）
% set_function_class は既定の割り当てを全フェーズへ再設定する。
% したがって必ず cbf_traj の登録後に設定し、以降は再登録しない。
agent.cha_allocation.a.reference = ["takeoff","sload"];
agent.cha_allocation.t.reference = ["takeoff","sload"];

if cbfMode == 0 && trajCorrectionEnabled
    agent.cha_allocation.f.reference = ["waypoint","sload","cbf_traj"];
else
    agent.cha_allocation.f.reference = ["waypoint","sload"];
end

agent.cha_allocation.l.reference = ["landing","sload"];

% 飛行開始前の確認（各フェーズの参照クラスの実行順）
fprintf('[Reference allocation] method=%s\n',char(trajCorrectionMethod));
disp(agent.cha_allocation.a.reference);
disp(agent.cha_allocation.t.reference);
disp(agent.cha_allocation.f.reference);
disp(agent.cha_allocation.l.reference);

post_func = @(app) post(app, worldObstacles, cbfDiagGraphs, ...
    cbfMode == 0 && trajCorrectionEnabled,raSensorRadiusM);
%%

%%

function post(app, worldObstacles, cbfDiagGraphs, trajCorrectionEnabled,sensorRadius)
% % シミュレーション終了後の結果表示とアニメーション作成。
% app.logger.plot({{1, "p", "er"},{1, "estimator.result.state.pL", "e"}},"ax",app.UIAxes,"phase","tfl");
% % app.logger.plot({1, "state.mL", "e"},"phase","tfl");
% %app.logger.plot({1, "estimator.result.ekf_mL", ""},"phase","tfl", "fig_num",2);
% % app.logger.plot({1, "p", "er"},"phase","tf", "fig_num",1); % 位置: p_x,p_y,p_z
% % app.logger.plot({1, "q", "e"}, "phase","tfl", "fig_num",2 ); % 角度: θ_roll, θ_pitch, θ_yaw
% app.logger.plot({{1, "p", "er"},{1, "estimator.result.state.pL", "e"}},"phase","f","fig_num",2);
% app.logger.plot({{1, "v1:2", "er"},{1,"estimator.result.state.vL1:2",""}},"fig_num",3);% 速度: v_x, v_y, v_z
% app.logger.plot({1, "controller.result.controllertime_total", ""}, "phase", "f", "fig_num", 4);
% % app.logger.plot({1, "w", "e"}, "phase","tf", "fig_num",4); % 角速度: ω_roll, ω_ptich, ω_yaw
% % app.logger.plot({1, "input", ""}, "phase","f", "fig_num",5); % 制御入力: Thrust, roll, pitch, yaw
% % app.logger.plot({{1, "reference.result.state.xd1:3", ""},{1,"reference.result.state.xd5:7",""}},"phase","f","fig_num",4);
% % app.logger.plot({{1, "reference.result.state.xd9:11", ""},{1,"reference.result.state.xd13:15",""}},"phase","f","fig_num",5);
if trajCorrectionEnabled
    % 軌道修正時：構造体の連結を避けてグラフを描画
    CBF_TRAJ_DIAG_VIEW('baseplot',app.logger,app.UIAxes);
else
    % 軌道修正なし：従来の描画処理
    app.logger.plot({{1, "p", "er"},{1, "estimator.result.state.pL", "e"}},"ax",app.UIAxes,"phase","tfl");
    app.logger.plot({{1, "p", "er"},{1, "estimator.result.state.pL", "e"}},"phase","f","fig_num",2);
    app.logger.plot({{1, "v1:2", "er"},{1,"estimator.result.state.vL1:2",""}},"fig_num",3);
    app.logger.plot({1, "controller.result.controllertime_total", ""},"phase","f","fig_num",4);
end
if cbfDiagGraphs
    CBF_REAL_DIAG_VIEW('plot',app.logger,20);
end
if trajCorrectionEnabled && cbfDiagGraphs
    CBF_TRAJ_DIAG_VIEW('plot',app.logger,30);
end
show_suspended_load_animation(app, worldObstacles,sensorRadius); % アニメーション描画
end

function show_suspended_load_animation(app, worldObstacles,sensorRadius)
% 単機の吊り下げモデルをアニメーション表示する。
if app.logger.k <= 1
    return
end

DRAW_SUSPENDED_LOAD_OBSTACLES( ...
    app.logger, app.agent(1), worldObstacles, ...
    'target', 1, ...
    'cameraMode', 'combined', ...
    'showOriginal', true, ...
    'showApprox', true, ...
    'showGround', true, ...
    'showLabels', true, ...
    'showSensorSphere', false, ...
    'sensorRadius', sensorRadius, ...
    'skip', 2, ...
    'fps', 20, ...
    'pause', 0, ...
    'mp4','');
% mov = DRAW_SUSPENDED_LOAD(app.logger, ...
%     "target", 1, ...
%     "self", app.agent(1));
% mov.animation(app.logger,"target", 1,"self", app.agent(1));%表示だけ用

% mov.animation(app.logger,"target", 1,"self", app.agent(1),"mp4", true, "pause", 0);%mp4保存用

% mov.animation(app.logger, "target", 1,"self", app.agent(1), "gif", "Data/suspended_load.gif", ...
%     "fps", 20,"gif_delay", 0.05,"skip", 2, "pause", 0);%gif保存用
end

function in_prog(app)
% 実行中に推定状態をUIに表示する。
app.TextArea.Text = "estimator : " + app.agent.estimator.result.state.get();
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
    if isprop(agent(idx).estimator.result.state, "mL")
        mL = agent(idx).estimator.result.state.mL;
    else
        mL = NaN;
    end
else
    p = [NaN; NaN; NaN];
    mL = NaN;
end
u = agent(idx).controller.result.input;
v = sprintf("%c %.3f : R [%7.3f,%7.3f,%7.3f] : P [%7.3f,%7.3f,%7.3f] : U [%7.3f,%7.3f,%7.3f,%7.3f] : mL %7.3f",agent(idx).cha, time.t, xd(1:3)', p', u', mL);
end