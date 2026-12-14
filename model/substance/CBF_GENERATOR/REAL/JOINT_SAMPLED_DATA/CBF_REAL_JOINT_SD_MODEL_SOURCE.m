function varargout=CBF_REAL_JOINT_SD_MODEL_SOURCE(action,varargin)
% Source selection only. No change to plant, EKF, HLC or committed context.
% Nominal mass is fixed at setup. A changing EKF mass is NOT a valid change
% of the existing invariant set. Simulation truth is opt-in only.
switch char(action)
 case 'init',[varargout{1:2}]=initModel(varargin{:});
 case 'step',[varargout{1:3}]=stepModel(varargin{:});
 case 'selftest',varargout={selftest()};
 otherwise,error('CBFJointSD:ModelSource','Unknown model source action.');
end
end

function [p,source]=initModel(agent,raw,settings)
p=validateParameters(raw);
if settings.useTruePayloadMass==1
 truth=plantParameters(agent);
 assert(isequal(p([1:5,7:9]),truth([1:5,7:9])),'CBFJointSD:KnownParameters','Known model parameters do not match the simulation plant.');
 p(6)=truth(6);source='SIM_FIXED_TRUE_MASS';
elseif ~isempty(settings.nominalPayloadMass)
 p(6)=settings.nominalPayloadMass;source='DECLARED_FIXED_NOMINAL_MASS';
else
 % Use the actual EKF initialization, not the simulator plant mass.
 e=agent.estimator.ekf.result.state;
 assert((isobject(e)&&isprop(e,'mL'))||(isstruct(e)&&isfield(e,'mL')),'CBFJointSD:MassEstimate','EKF must expose initial mL or a declared nominal mass must be provided.');
 p(6)=double(e.mL);source='EKF_INITIAL_FIXED_NOMINAL_MASS';
end
validateattributes(p(6),{'numeric'},{'scalar','real','finite','positive'},mfilename,'initial nominal payload mass');
end

function [x,p,meta]=stepModel(agent,estimate,raw,cfg)
s=cfg.jointZoh;p=cfg.jointSampledDataContext.physicalParameters(:);raw=validateParameters(raw);
% A live estimated payload mass may change, but known physical quantities
% cannot change inside a fixed-parameter certificate.
assert(isequal(raw([1:5,7:9]),p([1:5,7:9])),'CBFJointSD:KnownParametersChanged','Restart after changing known model parameters.');
if s.useTruePayloadMass==1
 truth=plantParameters(agent);assert(isequal(truth,p),'CBFJointSD:TruePlantChanged','Restart after changing plant parameters.');
end
if s.useTrueState==1
 % This is the only state-truth branch. Keep the HLC nominal state unchanged.
 plant=agent.plant;assert(isa(plant,'MODEL_CLASS')&&strcmp(func2str(plant.method),'with_load_model_euler_for_HL'),'CBFJointSD:TruthState','True-state comparison requires the supported simulation plant.');
 z=plant.state;x=[z.getq('compact');z.w(:);z.pL(:);z.vL(:);z.pT(:);z.wL(:)];stateSource='SIM_TRUE_STATE';
else
 x=estimate(:);stateSource='ESTIMATED_STATE';
end
validateattributes(x,{'numeric'},{'vector','numel',19,'real','finite'});
meta=struct('stateSource',stateSource,'massSource',s.massSource,'useTrueState',s.useTrueState, ...
 'useTruePayloadMass',s.useTruePayloadMass,'certificatePayloadMass',p(6), ...
 'liveEstimatedPayloadMass',raw(6),'massEstimateMinusNominal',raw(6)-p(6),'massRobustCertified',false);
end

function p=validateParameters(raw)
validateattributes(raw,{'numeric'},{'vector','numel',9,'real','finite'});p=double(raw(:));
assert(all(p([1:5,7])>0)&&all(p(8:9)==0),'CBFJointSD:KnownParameters','Known parameters invalid or disturbance model unsupported.');
end

function p=plantParameters(agent)
plant=agent.plant;
assert(isa(plant,'MODEL_CLASS')&&isa(plant.method,'function_handle')&&strcmp(func2str(plant.method),'with_load_model_euler_for_HL'),'CBFJointSD:PlantParameterSource','Unsupported simulation plant.');
q=plant.param;validateattributes(q,{'numeric'},{'vector','numel',21,'real','finite'});q=double(q(:));p=[q([1 6 7 8 9 20 21]);0;0];
end

function out=selftest()
% No plant is supplied: the default branch must not access truth. Change
% the live estimate and verify exact reuse of the initial nominal model.
s=struct('useTrueState',0,'useTruePayloadMass',0,'nominalPayloadMass',.17);
raw=[.8;.02;.03;.04;9.81;.14;1.7;0;0];
[p,source]=initModel(struct(),raw,s);s.massSource=source;
% Default source: initial EKF mass differs from raw and no plant exists.
e=s;e.nominalPayloadMass=[];mock=struct('estimator',struct('ekf',struct('result',struct('state',struct('mL',.21)))));
[pe,se]=initModel(mock,raw,e);assert(pe(6)==.21&&strcmp(se,'EKF_INITIAL_FIXED_NOMINAL_MASS'));
cfg=struct('jointZoh',s,'jointSampledDataContext',struct('physicalParameters',p));
x=(1:19)';raw(6)=.24;[xx,pp,meta]=stepModel(struct(),x,raw,cfg);
assert(isequal(xx,x)&&isequal(pp,p)&&pp(6)==.17&&meta.liveEstimatedPayloadMass==.24);
raw(7)=2;rejected=false;try,stepModel(struct(),x,raw,cfg);catch ME,rejected=strcmp(ME.identifier,'CBFJointSD:KnownParametersChanged');end
assert(rejected,'CBFJointSD:Selftest','Changed known parameter was not rejected.');
out=struct('nominalSourceNoTruthAccess',true,'liveMassDoesNotChangeCertificate',true,'knownParameterChangeRejected',true);
disp(out);
end
