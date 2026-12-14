function [selectedInput,info]=CBF_REAL_SCHEME_JOINT_SAMPLED_DATA(agent,cfg,stateVector,nominalInput,rawParameters,dt,varargin)
% Adapter only: existing HLC, observed world and current sensor timestamp.
startTime=tic;selectedInput=[];info=struct('cbfId',cfg.cbfId,'success',false,'status','UNKNOWN_SENSOR_SNAPSHOT','elapsedMs',NaN);
sensorResult=agent.sensor.result;
if ~isstruct(sensorResult)||~all(isfield(sensorResult,{'cbfObservedWorld','cbfSensorReport','cbfSensorTime'})),info.elapsedMs=1000*toc(startTime);return;end
if ~isstruct(sensorResult.cbfObservedWorld)||~isstruct(sensorResult.cbfSensorReport),info.elapsedMs=1000*toc(startTime);return;end
if ~isempty(varargin)&&isobject(varargin{1})&&isprop(varargin{1},'t')
 if ~isscalar(sensorResult.cbfSensorTime)||~isfinite(sensorResult.cbfSensorTime)||abs(sensorResult.cbfSensorTime-double(varargin{1}.t))>1e-8,info.status='UNKNOWN_SENSOR_SAMPLE_MISMATCH';info.elapsedMs=1000*toc(startTime);return;end
end
assert(abs(dt-cfg.jointZoh.samplePeriod)<1e-12,'CBFJointSD:Dt','The online period differs from the configured period.');
% Explicitly select the state and the flight-constant certificate model.
% Live EKF mass changes remain HLC inputs, not silent certificate changes.
[certificateState,physicalParameters,sourceInfo]=CBF_REAL_JOINT_SD_MODEL_SOURCE('step',agent,stateVector,rawParameters,cfg);
settings=cfg.jointZoh;
if settings.useTrueState==1,settings.objectiveStateVector=stateVector;end
[selectedInput,candidateContext,info]=CBF_REAL_JOINT_SD_FILTER('step',certificateState,nominalInput,physicalParameters,sensorResult.cbfObservedWorld,sensorResult.cbfSensorReport,settings,cfg.jointSampledDataContext,cfg.jointSampledDataPreviousInput);
info.modelSource=sourceInfo;info.certificateState19=certificateState(:);
info.conditionalNominalModelCertified=info.success;
info.massRobustForwardInvarianceCertified=false;
info.proofScope=[info.proofScope,'; ',sourceInfo.massSource,'; ',sourceInfo.stateSource,'; no unknown-mass or estimation-error guarantee'];
info.cbfId=cfg.cbfId;if info.success,info.candidateCertificate=candidateContext;end
info.prepareMs=cfg.jointSampledDataPrepareMs;info.elapsedMs=1000*toc(startTime)+info.prepareMs;info.cbfOnlyMs=info.elapsedMs;info.deadlineExceeded=info.elapsedMs>1000*dt;
% Report failures without creating files or running any additional optimization.
if ~info.success
    if ~isfield(info,'failureStage'),info.failureStage='FILTER_RETURN';end
    fprintf(2,'[CBF JOINT SD FAILURE] t=%.9g, id=%d, status=%s, stage=%s\n', ...
        sensorResult.cbfSensorTime,info.cbfId,info.status,info.failureStage);
    if isfield(info,'currentCertificateMargins'),fprintf(2,'Current certificate rows: %s\n',mat2str(info.currentCertificateMargins(:).',6));end
    if isfield(info,'recertificationStatus'),fprintf(2,'Recertification: %s\n',info.recertificationStatus);end
    fprintf(2,'[CBF FAILURE STATE19] %s\n',mat2str(certificateState(:).',17));
    fprintf(2,'[CBF FAILURE HLC STATE19] %s\n',mat2str(stateVector(:).',17));
    fprintf(2,'[CBF FAILURE PARAM9] %s\n',mat2str(physicalParameters(:).',17));
    fprintf(2,'[CBF FAILURE PREVIOUS INPUT] %s\n',mat2str(cfg.jointSampledDataPreviousInput(:).',17));
    if isfield(info,'errorIdentifier'),fprintf(2,'%s: ',info.errorIdentifier);end
    if isfield(info,'errorDetail')&&~isempty(info.errorDetail),fprintf(2,'%s\n',info.errorDetail);end
end
end

