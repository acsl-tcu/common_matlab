function cfg=CBF_REAL_JOINT_ZOH_INVARIANCE_INIT(cfg)
% Opt-in simulation research method. IDs 4=A, 5=D1; shared geometry/proof.
assert(ismember(cfg.cbfId,[4 5])&&abs(cfg.dt-.025)<1e-12,'CBFJointZOH:Period');
cfg.name='JOINT_ZOH_INVARIANCE_A';if cfg.cbfId==5,cfg.name='JOINT_ZOH_INVARIANCE_D1';end
cfg.schemeFile='CBF_REAL_SCHEME_JOINT_ZOH_INVARIANCE.m';
cfg.requiredGenerated={'CBF_REAL_JOINT_ZOH_FILTER.m','CBF_REAL_JOINT_ZOH_HLC_RESIDUAL_POLYNOMIAL.m'};
cfg.requiredSource={'CBF_REAL_JOINT_ZOH_INVARIANCE_LIFECYCLE.m'};
cfg.sourceTemplateGenerated=true;cfg.inputProfileKind='ZOH';cfg.failurePolicy='stop';
cfg.lifecycleFcn=@CBF_REAL_JOINT_ZOH_INVARIANCE_LIFECYCLE;
cfg.trajectoryGeometryProvider='COMMON_JOINT_ZOH';
% A/D1共通の幾何学的手法（飛行前に選択する）。
geometryMode = 1; % 1: 最短距離・支持関数による分離平面（H01）、2: Perram-Wertheim楕円体接触（H06）
cfg.jointZoh=struct('samplePeriod',cfg.dt,'inputSelectionMethod',cfg.cbfId-3,'geometryMode',geometryMode,'bodyTiltLimitDeg',40,'cableTiltLimitDeg',60, ...
 'clearanceM',.05,'geometryOptions',struct(),'inputBoxSearchSteps',8,'poseSearchEvaluations',100,'normalExchangeSteps',12, ...
 'supportPointIterations',12,'hlcResidualOptimizationSteps',8,'hlcResidualBacktrackingSteps',6,'hlcResidualRegularization',1e-6,'hlcResidualScale',[], ...
 'stateProjectionTolerance',1e-6,'inputLowerBound',[],'inputUpperBound',[],'hlcGains',[],'referenceJet',[]);
cfg.jointZohCertificateCache=[];
end
