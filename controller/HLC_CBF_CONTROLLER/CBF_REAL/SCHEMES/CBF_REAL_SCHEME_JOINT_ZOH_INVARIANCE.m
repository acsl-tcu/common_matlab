function [selectedInput,info]=CBF_REAL_SCHEME_JOINT_ZOH_INVARIANCE(agent,cfg,stateVector,nominalInput,rawParameters,dt,varargin)
% Adapter only: state, gains and reference from real HLC; sensor snapshot
% from existing sensor stage. No sensor invocation or independent map.
selectedInput=[];info=struct('cbfId',cfg.cbfId,'success',false,'status','UNKNOWN_SENSOR_SNAPSHOT');
sensorResult=agent.sensor.result;
if ~isstruct(sensorResult)||~all(isfield(sensorResult,{'cbfObservedWorld','cbfSensorReport','cbfSensorTime'})),return;end
if ~isstruct(sensorResult.cbfObservedWorld)||~isstruct(sensorResult.cbfSensorReport),return;end
if ~isempty(varargin)&&isobject(varargin{1})&&isprop(varargin{1},'t')
 if ~isscalar(sensorResult.cbfSensorTime)||~isfinite(sensorResult.cbfSensorTime)||abs(sensorResult.cbfSensorTime-double(varargin{1}.t))>1e-8,info.status='UNKNOWN_SENSOR_SAMPLE_MISMATCH';return;end
end
parameterVector=double(rawParameters(:));assert(numel(parameterVector)==9&&all(isfinite(parameterVector))&&all(parameterVector(8:9)==0),'CBFJointZOH:IdealModel');
assert(abs(dt-cfg.jointZoh.samplePeriod)<1e-12,'CBFJointZOH:Dt');
physicalParameters=struct('m',parameterVector(1),'J',parameterVector(2:4),'gravity',parameterVector(5),'mL',parameterVector(6),'cableL',parameterVector(7));
[selectedInput,candidateCertificate,info]=CBF_REAL_JOINT_ZOH_FILTER('step',stateVector,nominalInput,physicalParameters,sensorResult.cbfObservedWorld,sensorResult.cbfSensorReport,cfg.jointZoh,cfg.jointZohCertificateCache);
info.cbfId=cfg.cbfId;
if info.success,info.candidateCertificate=candidateCertificate;end
end
