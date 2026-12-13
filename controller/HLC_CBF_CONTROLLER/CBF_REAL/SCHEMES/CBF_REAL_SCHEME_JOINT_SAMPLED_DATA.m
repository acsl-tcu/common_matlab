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
% The HLC uses the live estimated mass in rawParameters. The simulation plant
% instead integrates a fixed parameter vector stored by MODEL_CLASS at setup.
% Certify that physical model, not the estimator's changing controller model.
physicalParameters=readFixedPlantParameters(agent);
[selectedInput,candidateContext,info]=CBF_REAL_JOINT_SD_FILTER('step',stateVector,nominalInput,physicalParameters,sensorResult.cbfObservedWorld,sensorResult.cbfSensorReport,cfg.jointZoh,cfg.jointSampledDataContext,cfg.jointSampledDataPreviousInput);
info.cbfId=cfg.cbfId;if info.success,info.candidateCertificate=candidateContext;end
info.prepareMs=cfg.jointSampledDataPrepareMs;info.elapsedMs=1000*toc(startTime)+info.prepareMs;info.cbfOnlyMs=info.elapsedMs;info.deadlineExceeded=info.elapsedMs>1000*dt;
% Report failures without creating files or running any additional optimization.
if ~info.success
    if ~isfield(info,'failureStage'),info.failureStage='FILTER_RETURN';end
    fprintf(2,'[CBF JOINT SD FAILURE] t=%.9g, id=%d, status=%s, stage=%s\n', ...
        sensorResult.cbfSensorTime,info.cbfId,info.status,info.failureStage);
    if isfield(info,'currentCertificateMargins'),fprintf(2,'Current certificate rows: %s\n',mat2str(info.currentCertificateMargins(:).',6));end
    if isfield(info,'recertificationStatus'),fprintf(2,'Recertification: %s\n',info.recertificationStatus);end
    if isfield(info,'errorIdentifier'),fprintf(2,'%s: ',info.errorIdentifier);end
    if isfield(info,'errorDetail')&&~isempty(info.errorDetail),fprintf(2,'%s\n',info.errorDetail);end
end
end

function physicalParameters=readFixedPlantParameters(agent)
% Parameter order is the generated with_load_model_euler_for_HL input order.
% Never substitute an estimated load mass for the fixed plant parameter.
% An actual plant model/parameter change is rejected, not silently admitted.
plant=agent.plant;
assert(isa(plant,'MODEL_CLASS')&&isa(plant.method,'function_handle')&& ...
    strcmp(func2str(plant.method),'with_load_model_euler_for_HL'), ...
    'CBFJointSD:PlantParameterSource','Unsupported plant model for the fixed-parameter joint certificate.');
plantParameters=plant.param;
validateattributes(plantParameters,{'numeric'},{'vector','numel',21,'real','finite'});
plantParameters=double(plantParameters(:));
% mass, Jx, Jy, Jz, gravity, loadmass, cableL; ideal x/y disturbance terms.
physicalParameters=[plantParameters([1 6 7 8 9 20 21]);0;0];
end
