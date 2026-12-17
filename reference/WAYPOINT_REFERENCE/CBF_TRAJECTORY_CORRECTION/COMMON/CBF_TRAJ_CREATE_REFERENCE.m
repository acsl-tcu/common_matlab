function obj=CBF_TRAJ_CREATE_REFERENCE(agent,cfg)
% Select once per flight, after plant, HLC, scene and sensor initialization.
assert(isstruct(cfg)&&isfield(cfg,'correctionMethod'), ...
    'CBFTraj:Configuration','Specify cfg.correctionMethod in Sim.');
info=CBF_TRAJ_METHOD_INFO(cfg.correctionMethod);
assert(info.enabled,'CBFTraj:Disabled','NONE must not register cbf_traj.');
cfg.correctionMethod=info.name;
CBF_TRAJ_VALIDATE_METHOD(cfg.hlc.cbfConfig,info.name,cfg.dt);
% Empty folder disables optional preflight CSV logging.
if ~isfield(cfg,'preflightFolder'),cfg.preflightFolder='';end
cfg.preflightFolder=char(cfg.preflightFolder);
if strcmp(info.name,'ADAPTIVE_RPI_LAYER_DECOUPLED')
    cfg.waypointRef.adaptiveProgress=true;
    obj=CBF_ARPI_MOTION_REFERENCE(agent,cfg);
elseif strcmp(info.name,'LOCAL_EXP_C6')
    obj=CBF_TRAJ_LOCAL_EXP_REFERENCE(agent,cfg);
elseif info.modern
    assert((cfg.hlc.cbfConfig.cbfId==3||isfield(cfg.hlc.cbfConfig,'trajectoryGeometryProvider'))&&abs(cfg.dt-.025)<1e-10, ...
        'CBFTraj:Provider','Selected motion method requires registered real-input CBF geometry and dt=0.025 s.');
    assert(isprop(cfg.waypointRef,'adaptiveProgress'),'CBFTraj:WaypointVersion','Missing waypoint clock setting.');
    cfg.waypointRef.adaptiveProgress=true; % wrapper holds next command at unity
    obj=CBF_TRAJ_MOTION_REFERENCE(agent,cfg);
else
    % Preserve the original legacy class, its options and waypoint governor.
    obj=CBF_TRAJ_REFERENCE(agent,cfg);
end
if ~isempty(cfg.preflightFolder)
    CBF_TRAJ_GUI_REPORT('preflight',agent,cfg.hlc,cfg.preflightFolder,info.name);
    fprintf('[CBF trajectory] method=%s; preflight=%s\n',info.name,cfg.preflightFolder);
else
    fprintf('[CBF trajectory] method=%s; preflight CSV output=OFF\n',info.name);
end
end
