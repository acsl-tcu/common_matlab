function cfg=CBF_ARPI_GUI_CONTRACT(raw,dt,hlc,sensorRadius,design)
% Build offline generation cfg from ACTUAL flight parameters.
% design must explicitly specify uncertainty and performance/geometry limits.
% Do not infer deterministic error bounds from EKF covariance or test truth.
raw=double(raw(:));assert(numel(raw)==9&&all(isfinite(raw))&&all(raw([1:5,7])>0)&&all(raw(8:9)==0),'CBF:RpiModel','Contract rejected: CBF:RpiModel');
assert(isscalar(dt)&&isfinite(dt)&&dt>0&&isscalar(sensorRadius)&&isfinite(sensorRadius)&&sensorRadius>0,'CBF:RpiPeriod','Contract rejected: CBF:RpiPeriod');
assert(all(isfield(hlc,{'F1','F2','F3','F4'}))&&isequal(hlc.F2(:),hlc.F3(:)),'CBF:RpiD1Gains','Current generated D1 coefficients require F2=F3');
req={'localErrorComponentBounds','DU','lo','hi','thetaBodyLimit','thetaCableLimit','parts','clearance','Amax','AZ','Jmax','positionEnvelope','lqrQ','lqrR'};
assert(all(isfield(design,req)),'CBF:RpiDesign','Explicit design settings are required');
cfg=design;
cfg.m=raw(1);cfg.J=raw(2:4)';cfg.g=raw(5);cfg.L=raw(7);cfg.H=dt;cfg.sensorRadius=sensorRadius;
cfg.useTemplateGain=false;
if isfield(cfg,'massInterval'),cfg=rmfield(cfg,'massInterval');end
% raw(6) intentionally unused: current mass estimate is not a truth prior.
assert(numel(cfg.localErrorComponentBounds)==16&&numel(cfg.DU)==4&&numel(cfg.lo)==4&&numel(cfg.hi)==4&&isequal(size(cfg.parts),[3,3])&&all(cfg.parts(:,1)>=0)&&all(cfg.parts(:,1)<=cfg.L)&&all(cfg.parts(:,2:3)>=0,'all'),'CBF:RpiDesign','Contract rejected: CBF:RpiDesign');
assert(all(isfinite([cfg.localErrorComponentBounds(:);cfg.DU(:);cfg.lo(:);cfg.hi(:);cfg.parts(:)]))&&all(cfg.localErrorComponentBounds(:)>=0)&&all(cfg.DU(:)>=0)&&all(cfg.lo(:)<cfg.hi(:)),'CBF:RpiDesign','Contract rejected: CBF:RpiDesign');
assert(cfg.thetaBodyLimit>0&&cfg.thetaCableLimit>0&&cfg.thetaBodyLimit+cfg.thetaCableLimit<pi/2&&cfg.Amax>0&&cfg.AZ>0&&cfg.Jmax>0&&cfg.clearance>=0,'CBF:RpiDesign','Contract rejected: CBF:RpiDesign');
end
