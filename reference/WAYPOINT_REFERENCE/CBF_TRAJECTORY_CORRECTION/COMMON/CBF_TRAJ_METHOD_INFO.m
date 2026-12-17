function info=CBF_TRAJ_METHOD_INFO(method)
% Public selection names. Select once before a simulation run.
if nargin==0
    info=["NONE","STALL_GUIDE","DAMPED_RETURN","PROGRESS_RETURN","HLC_LAYER_DECOUPLED","LOCAL_EXP_C6","ADAPTIVE_RPI_LAYER_DECOUPLED"];
    return
end
assert((ischar(method)&&isrow(method))||(isstring(method)&&isscalar(method)), ...
    'CBFTraj:Method','Specify one method name as text.');
name=upper(strtrim(string(method)));
assert(~ismissing(name),'CBFTraj:Method','Method name cannot be missing.');
assert(any(name==CBF_TRAJ_METHOD_INFO()), ...
    'CBFTraj:Method','Unknown trajectory correction method: %s',char(name));
info=struct('name',char(name),'enabled',name~="NONE", ...
    'modern',any(name==["DAMPED_RETURN","PROGRESS_RETURN","HLC_LAYER_DECOUPLED"]), ...
    'requiresHLCCalibration',any(name==["HLC_LAYER_DECOUPLED","ADAPTIVE_RPI_LAYER_DECOUPLED"]));
end
