function cfg=CBF_REAL_JOINT_SAMPLED_DATA_INIT(cfg)
% IDs 6=A, 7=D1: one common sampled-data certificate; no mode switching.
assert(ismember(cfg.cbfId,[6 7])&&abs(cfg.dt-.025)<1e-12,'CBFJointSD:Period','IDs 6 and 7 require a 25 ms sample period.');
cfg.name='JOINT_SAMPLED_DATA_A';if cfg.cbfId==7,cfg.name='JOINT_SAMPLED_DATA_D1';end
cfg.schemeFile='CBF_REAL_SCHEME_JOINT_SAMPLED_DATA.m';
cfg.requiredGenerated={'CBF_REAL_JOINT_SD_FILTER.m','CBF_REAL_JOINT_SD_HLC_RESIDUAL.m'};
cfg.requiredSource={'CBF_REAL_JOINT_SAMPLED_DATA_LIFECYCLE.m'};
cfg.sourceTemplateGenerated=true;cfg.inputProfileKind='ZOH';cfg.failurePolicy='stop';
cfg.lifecycleFcn=@CBF_REAL_JOINT_SAMPLED_DATA_LIFECYCLE;
cfg.trajectoryGeometryProvider='COMMON_JOINT_ZOH';
% Use the existing geometry configuration interface. Full cable ellipsoid
% is the analytic REV063 enclosure; existing IDs retain their trimmed shape.
geometryMode=1; % 1: separating plane (H01), 2: Perram-Wertheim (H06)
if isfield(cfg.schemeOptions,'geometryMode'),geometryMode=cfg.schemeOptions.geometryMode;end
assert(ismember(geometryMode,[1 2]),'CBFJointSD:GeometryMode','Geometry mode must be 1 or 2.');
geometryOptions=struct('fullCableEllipsoid',true);
if isfield(cfg.schemeOptions,'geometryOptions'),geometryOptions=cfg.schemeOptions.geometryOptions;geometryOptions.fullCableEllipsoid=true;end
sensorRadiusM=5;if isfield(cfg.schemeOptions,'sensorRadiusM'),sensorRadiusM=cfg.schemeOptions.sensorRadiusM;end
bodyTiltLimitDeg=40;cableTiltLimitDeg=60;
if isfield(cfg.schemeOptions,'bodyTiltLimitDeg'),bodyTiltLimitDeg=cfg.schemeOptions.bodyTiltLimitDeg;end
if isfield(cfg.schemeOptions,'cableTiltLimitDeg'),cableTiltLimitDeg=cfg.schemeOptions.cableTiltLimitDeg;end
inputSelectionMethod=1;if cfg.cbfId==7,inputSelectionMethod=4;end
cfg.jointZoh=struct('samplePeriod',cfg.dt,'inputSelectionMethod',inputSelectionMethod,'geometryMode',geometryMode, ...
 'bodyTiltLimitDeg',bodyTiltLimitDeg,'cableTiltLimitDeg',cableTiltLimitDeg,'sensorRadiusM',sensorRadiusM,'geometryOptions',geometryOptions, ...
 'inputLowerBound',[],'inputUpperBound',[],'hlcGains',[],'referenceJet',[]);
% Experimental successor sensitivity preference, not an EKF error bound.
% Position [m], normal velocity [m/s], acceleration [m/s^2]. Zero disables.
cfg.jointZoh.terminalReserveError=[1e-3;1e-3;1e-3];
if isfield(cfg.schemeOptions,'terminalReserveError'),cfg.jointZoh.terminalReserveError=cfg.schemeOptions.terminalReserveError(:);end
validateattributes(cfg.jointZoh.terminalReserveError,{'numeric'},{'real','finite','nonnegative','numel',3});
cfg.jointSampledDataContext=[];cfg.jointSampledDataPreviousInput=[];
end
