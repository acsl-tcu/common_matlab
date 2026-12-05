function obj=CBF_TRAJ_CREATE_REFERENCE(agent,cfg)
% Select once per flight, after plant, HLC, scene and sensor initialization.
assert(isstruct(cfg)&&isfield(cfg,'correctionMethod'), ...
    'CBFTraj:Configuration','Specify cfg.correctionMethod in Sim.');
info=CBF_TRAJ_METHOD_INFO(cfg.correctionMethod);
assert(info.enabled,'CBFTraj:Disabled','NONE must not register cbf_traj.');
cfg.correctionMethod=info.name;
if info.modern
    assert(cfg.hlc.cbfConfig.cbfId==3&&abs(cfg.dt-.025)<1e-10, ...
        'CBFTraj:Provider','Selected motion method requires real-input CBF ID3 and dt=0.025 s.');
    assert(isprop(cfg.waypointRef,'adaptiveProgress'),'CBFTraj:WaypointVersion','Missing waypoint clock setting.');
    cfg.waypointRef.adaptiveProgress=true; % wrapper holds next command at unity
    obj=CBF_TRAJ_MOTION_REFERENCE(agent,cfg);
else
    % Preserve the original legacy class, its options and waypoint governor.
    obj=CBF_TRAJ_REFERENCE(agent,cfg);
end
CBF_TRAJ_GUI_REPORT('preflight',agent,cfg.hlc,cfg.preflightFolder,info.name);
fprintf('[CBF trajectory] method=%s; preflight=%s\n',info.name,cfg.preflightFolder);
end
