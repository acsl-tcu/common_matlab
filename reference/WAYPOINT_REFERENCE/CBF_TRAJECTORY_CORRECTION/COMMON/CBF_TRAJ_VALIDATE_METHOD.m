function CBF_TRAJ_VALIDATE_METHOD(cfg,method,dt)
info=CBF_TRAJ_METHOD_INFO(method);name=string(info.name);
if isfield(cfg,'allowedTrajectoryMethods')
    assert(any(name==cfg.allowedTrajectoryMethods),'CBFTraj:Provider','Method %s not registered for CBF %d.',info.name,cfg.cbfId);
elseif any(name==["LOCAL_EXP_C6","ADAPTIVE_RPI_LAYER_DECOUPLED"])
    error('CBFTraj:Provider','Selected trajectory method requires its registered RPI provider.');
end
if info.modern||name=="ADAPTIVE_RPI_LAYER_DECOUPLED"
    assert(abs(dt-.025)<1e-10,'CBFTraj:Period','Motion correction verified only at 25 ms.');
    assert(cfg.cbfId==3||isfield(cfg,'trajectoryGeometryProvider'),'CBFTraj:Provider','Missing geometry provider.');
end
end
