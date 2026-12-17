function ok=CBF_ARPI_JOINT_PARAMETER_MATCH(c,cfg)
% Strict equality to the physical configuration, not a toleranced matching
% against a nearby vehicle. The input model here requires diagonal inertia
% in the chosen principal-axis coordinates. Model changes need new proofs.
keys={'m','J','g','L','H','E','DU','lo','hi','bodyLimit','cableLimit','parts','clearance','sensorRadius'};
params={'m','J','g','L','H','localErrorComponentBounds','DU','lo','hi','thetaBodyLimit','thetaCableLimit','parts','clearance','sensorRadius'};
ok=true;
for i=1:numel(keys)
 if ~isfield(c,keys{i})||~isfield(cfg,params{i}),ok=false;return,end
 a=c.(keys{i});b=cfg.(params{i});
 if strcmp(keys{i},'parts'),same=isequal(size(a),size(b))&&isequal(a,b);else,same=isequal(a(:),b(:));end
 if ~same||~all(isfinite(a(:))),ok=false;return,end
end
ok=ok&&numel(c.J)==3&&all(c.J(:)>0)&&c.Amax<=cfg.Amax&&c.AZ<=cfg.AZ&&c.Jmax<=cfg.Jmax;
end
