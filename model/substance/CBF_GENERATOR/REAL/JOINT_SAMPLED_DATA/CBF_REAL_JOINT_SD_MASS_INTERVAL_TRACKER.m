function out=CBF_REAL_JOINT_SD_MASS_INTERVAL_TRACKER(action,varargin)
% Causal set-membership bookkeeping. Call with the physical admissible
% range, not simulator truth or a covariance-derived deterministic bound.
% All windows must lie inside an epoch of constant payload mass; a change
% requires reset and a separately certified mechanical transition.
% Offline utility; never silently replaces a committed CBF model.
switch char(action)
 case 'init',out=initialize(varargin{:});
 case 'update',out=update(varargin{:});
 case 'reset',out=reset(varargin{:});
 case 'selftest',out=selftest();
 otherwise,error('CBFJointSD:MassTrackerAction','Unknown action.');
end
end
function s=initialize(bounds,epoch,startTime,constantMassConfirmed)
validateattributes(bounds,{'numeric'},{'vector','numel',2,'positive','real','finite'});bounds=double(bounds(:));assert(bounds(1)<=bounds(2));
validateattributes(epoch,{'numeric'},{'scalar','integer','nonnegative','finite'});
validateattributes(startTime,{'numeric'},{'scalar','finite','real'});
assert(islogical(constantMassConfirmed)&&isscalar(constantMassConfirmed));
s=struct('admissibleRange',bounds,'interval',bounds,'epoch',epoch,'startTime',startTime, ...
 'lastWindowEnd',startTime,'constantMassConfirmed',constantMassConfirmed,'consistent',true, ...
 'nUpdates',0,'status','INITIAL_OUTER_RANGE','massRobustCBFCertified',false);
end
function s=update(s,p,window)
% p is the current parameter vector [mQ;J;g;nominal mL;L;0;0]. Its
% nominal mL entry is NOT used in identification. Window fields:
% epoch, t (absolute sample times, span 2H),
% pQ,pL (3x3 observed positions at start, middle, end), rQ,rL,
% thrust (one per actual hold), axis (3xN), axisAngle, forceError.
% Bounds must be valid over all holds and actual observation timestamps.
validateattributes(p,{'numeric'},{'vector','numel',9,'finite','real'});p=p(:);
assert(all(p([1:5,7])>0));
assert(s.constantMassConfirmed,'CBFJointSD:MassChangeUnknown','Cannot shrink an all-time safety range without a justified constant-mass epoch.');
assert(s.consistent,'CBFJointSD:MassTrackerFault','Earlier inconsistency must be resolved; no automatic acceptance.');
t=double(window.t(:));assert(numel(t)>=3&&all(diff(t)>0)&&window.epoch==s.epoch&&t(1)>=s.startTime&&t(end)>s.lastWindowEnd,'CBFJointSD:MassTrackerTime','Stale or cross-epoch window.');
H=(t(end)-t(1))/2;mid=find(abs(t-(t(1)+H))<=1e-9*max(1,H));assert(isscalar(mid),'CBFJointSD:MassTrackerWindow','Need actual midpoint observation.');
I=CBF_REAL_JOINT_SD_EKF_ERROR_BOUNDS('mass_weighted_impulse',t-t(1),window.thrust,window.axis,window.axisAngle,window.forceError);
m=CBF_REAL_JOINT_SD_EKF_ERROR_BOUNDS('mass_position_interval',s.interval,p(1),p(5),H,window.pQ,window.pL,I.impulse,window.rQ,window.rL,I.radius);
s.lastWindowEnd=t(end);s.nUpdates=s.nUpdates+1;
if m.consistent
 s.interval=m.interval;s.status='CONDITIONAL_OUTER_INTERVAL';
else
 % Do not silently widen and label the failed observation consistent.
 % Caller must investigate bounds, input timing, model or mass change.
 s.consistent=false;s.status='INCONSISTENT_WINDOW_NO_CERTIFICATE';
end
end
function s=reset(s,epoch,startTime,constantMassConfirmed)
assert(epoch>s.epoch&&startTime>=s.lastWindowEnd,'CBFJointSD:MassTrackerEpoch','New epoch must follow the old one.');
s=initialize(s.admissibleRange,epoch,startTime,constantMassConfirmed);
end
function out=selftest()
p=[.8;.02;.03;.04;9.81;9;1.7;0;0]; % intentionally wrong nominal mass
bounds=[.05;.8];s=initialize(bounds,1,0,true);m=.27;H=.2;
w=struct('epoch',1,'t',[0 H 2*H],'pQ',repmat([0;0;1+p(7)],1,3),'pL',repmat([0;0;1],1,3),'rQ',zeros(3,1),'rL',zeros(3,1), ...
 'thrust',repmat((p(1)+m)*p(5),1,2),'axis',repmat([0;0;1],1,2),'axisAngle',[0 0],'forceError',zeros(3,2));
% Use nonzero observation uncertainty to avoid artificial floating-point
% equality of the exact point interval; this is a synthetic unit test.
w.rQ=1e-9*ones(3,1);w.rL=w.rQ;
s=update(s,p,w);assert(s.consistent&&s.interval(1)<=m&&s.interval(2)>=m&&diff(s.interval)<1e-5);
s=reset(s,2,2*H,true);assert(isequal(s.interval,bounds));
w.epoch=2;w.t=w.t+2*H;m2=.62;w.thrust(:)=(p(1)+m2)*p(5);s=update(s,p,w);assert(s.consistent&&s.interval(1)<=m2&&s.interval(2)>=m2);
s=reset(s,3,4*H,false);rejected=false;try,update(s,p,w);catch ME,rejected=strcmp(ME.identifier,'CBFJointSD:MassChangeUnknown');end;assert(rejected);
out=struct('unknownMassNominalIndependent',true,'newEpochReset',true,'unknownChangeCannotShrink',true,'robustCBFCertified',false);disp(out);
end
