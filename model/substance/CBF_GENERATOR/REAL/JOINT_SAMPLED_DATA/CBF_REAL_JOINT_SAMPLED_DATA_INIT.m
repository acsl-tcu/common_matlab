function cfg=CBF_REAL_JOINT_SAMPLED_DATA_INIT(cfg)
% IDs 6=A, 7=D1: one common sampled-data certificate; no mode switching.
assert(ismember(cfg.cbfId,[6 7])&&abs(cfg.dt-.025)<1e-12,'CBFJointSD:Period','IDs 6 and 7 require a 25 ms sample period.');
cfg.name='JOINT_SAMPLED_DATA_A';if cfg.cbfId==7,cfg.name='JOINT_SAMPLED_DATA_D1';end
cfg.schemeFile='CBF_REAL_SCHEME_JOINT_SAMPLED_DATA.m';
cfg.requiredGenerated={'CBF_REAL_JOINT_SD_FILTER.m','CBF_REAL_JOINT_SD_HLC_RESIDUAL.m','CBF_REAL_JOINT_SD_HLC_COEFFICIENTS.m'};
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
% Explicit per-tick rigid translation [m], velocity [m/s] jump bounds.
% Zero by default: no uncalibrated assumption about EKF or plant.
% Positive values activate terminal-only research mode (not all-state robustness).
cfg.jointZoh.terminalJumpBounds=[0;0];
if isfield(cfg.schemeOptions,'terminalJumpBounds'),cfg.jointZoh.terminalJumpBounds=cfg.schemeOptions.terminalJumpBounds(:);end
validateattributes(cfg.jointZoh.terminalJumpBounds,{'numeric'},{'vector','numel',2,'real','finite','nonnegative'});
if isfield(cfg.schemeOptions,'terminalReserveError'),cfg.jointZoh.terminalReserveError=cfg.schemeOptions.terminalReserveError(:);end
validateattributes(cfg.jointZoh.terminalReserveError,{'numeric'},{'real','finite','nonnegative','numel',3});
% Work limits for optional cost improvement after a strictly feasible input.
% The final gate, admission and feasibility restoration are never bypassed.
cfg.jointZoh.feasibleRefinementLimit=2;
cfg.jointZoh.feasibleRefinementBudgetSeconds=.32*cfg.dt; % 8 ms optional-work target, not WCET
if isfield(cfg.schemeOptions,'feasibleRefinementLimit'),cfg.jointZoh.feasibleRefinementLimit=cfg.schemeOptions.feasibleRefinementLimit;end
if isfield(cfg.schemeOptions,'feasibleRefinementBudgetSeconds'),cfg.jointZoh.feasibleRefinementBudgetSeconds=cfg.schemeOptions.feasibleRefinementBudgetSeconds;end
% Best-effort preflight warmup of generated objective and active-set solver.
% No observed obstacles, future reference or applied input is used.
% Compare the same fixed-input reserve selection with/without the optional clock limit.
cfg.jointZoh.reserveSelectionOutsideBudget=false;
% The separate fixed-input proof-thrust search was only a preference. It
% never recovered a valid error reserve in the recent flights. Keep the
% joint u,Tstar optimization and final rank/gate; omit the extra search.
cfg.jointZoh.fixedInputProofRefinement=false;
% Cheap N=0 admission is allowed only when the common witness AND the exact
% nominal physical input pass the existing full gate. No safety slack.
cfg.jointZoh.directTerminalAdmissionEnabled=true;
% Exercise actual admission/input paths before flight on synthetic states.
cfg.jointZoh.fullRuntimeWarmup=true;
% CBF-only runtime options. The existing plant and EKF are read only.
for field={'fixedInputProofRefinement','directTerminalAdmissionEnabled','fullRuntimeWarmup'}
 key=field{1};if isfield(cfg.schemeOptions,key),cfg.jointZoh.(key)=cfg.schemeOptions.(key);end
 validateattributes(cfg.jointZoh.(key),{'logical'},{'scalar'});
end
if isfield(cfg.schemeOptions,'reserveSelectionOutsideBudget'),cfg.jointZoh.reserveSelectionOutsideBudget=cfg.schemeOptions.reserveSelectionOutsideBudget;end
validateattributes(cfg.jointZoh.reserveSelectionOutsideBudget,{'logical'},{'scalar'});
cfg.jointZoh.runtimeWarmupPasses=8;
if isfield(cfg.schemeOptions,'runtimeWarmupPasses'),cfg.jointZoh.runtimeWarmupPasses=cfg.schemeOptions.runtimeWarmupPasses;end
% CBF-only research flags: 0 = estimator/declared nominal, 1 = Sim truth.
% Do not switch either flag in flight. A nominal model is NOT a mass-robust model.
cfg.jointZoh.useTrueState=0;
cfg.jointZoh.useTruePayloadMass=0;
% Empty: use the EKF initial mass once at setup. Optional positive declared
% nominal value is useful when an estimator starts at zero. Never read truth
% in the nominal-mass branch, and never recenter a committed certificate.
cfg.jointZoh.nominalPayloadMass=[];
for name={'useTrueState','useTruePayloadMass','nominalPayloadMass'}
 key=name{1};if isfield(cfg.schemeOptions,key),cfg.jointZoh.(key)=cfg.schemeOptions.(key);end
end
for name={'useTrueState','useTruePayloadMass'}
 value=cfg.jointZoh.(name{1});assert((isnumeric(value)||islogical(value))&&isscalar(value)&&isreal(value)&&ismember(value,[0 1]),'CBFJointSD:TruthFlag','Truth flags must be 0 or 1.');
 cfg.jointZoh.(name{1})=double(value);
end
if ~isempty(cfg.jointZoh.nominalPayloadMass)
 validateattributes(cfg.jointZoh.nominalPayloadMass,{'numeric'},{'scalar','real','finite','positive'});
 assert(cfg.jointZoh.useTruePayloadMass==0,'CBFJointSD:MassSource','A declared nominal mass cannot be used with the true-mass flag.');
end
cfg.requiredSource{end+1}='CBF_REAL_JOINT_SD_MODEL_SOURCE.m';
cfg.jointSampledDataContext=[];cfg.jointSampledDataPreviousInput=[];
end
