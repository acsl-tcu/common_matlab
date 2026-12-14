function varargout=CBF_REAL_JOINT_SD_SIM_NUMERICS(action,varargin)
% Offline numerical replay ONLY. No live agent, plant, EKF, solver property,
% estimator setting or controller state is accessed or changed. No file saved.
switch char(action)
 case 'replay',varargout={replay(varargin{:})};
 case 'selftest',varargout={selftest()};
 otherwise,error('CBFJointSD:SimNumericsAction','Unknown action.');
end
end
function report=replay(logFile,window)
% Replay the original model for identical saved truth-state starts and inputs.
% This compares numerical methods, NOT estimator robustness or real WCET.
if nargin<2,window=[22 28];end
folder=fileparts(mfilename('fullpath'));oldPath=path;restorePath=onCleanup(@()path(oldPath)); %#ok<NASGU>
addpath(fullfile(folder,'..','..','..'),'-begin');
D=load(logFile,'log');D=D.log.Data;time=D.t(:);R=D.agent(1).controller.result;
if iscell(R),get=@(k)R{k};else,get=@(k)R(k);end
rows=zeros(0,12);skipped=0;
for k=1:min(numel(time),numel(R))-1
 if time(k)<window(1)-1e-9||time(k)>=window(2)-1e-9,continue;end
 r=get(k);r1=get(k+1);
 if ~isstruct(r)||~isstruct(r1)||~isfield(r,'cbf')||~isfield(r1,'cbf'),skipped=skipped+1;continue;end
 c=r.cbf;c1=r1.cbf;
 if ~isstruct(c)||~isstruct(c1)||~isfield(r,'input'),skipped=skipped+1;continue;end
 if ~isfield(c,'certificateState19')||~isfield(c1,'certificateState19')||~isfield(c,'modelSource')||~isfield(c1,'modelSource')|| ...
  c.modelSource.useTrueState~=1||c1.modelSource.useTrueState~=1||c.modelSource.useTruePayloadMass~=1||~isfield(c,'candidateCertificate')||~isstruct(c.candidateCertificate)
  skipped=skipped+1;continue;
 end
 p=c.candidateCertificate.physicalParameters(:);H=c.candidateCertificate.C.H;
 if abs(time(k+1)-time(k)-H)>1e-9,skipped=skipped+1;continue;end
 x=state24(c.certificateState19,p);x1=state24(c1.certificateState19,p);u=r.input(:);
 params=zeros(1,21);params([1,6,7,8,9,20,21])=p(1:7);rhs=@(~,z)with_load_model_euler_for_HL(z,u,params);
 tick=tic;[~,a]=ode15s(rhs,[0 H],x);ms0=1000*toc(tick);
 tick=tic;[~,b]=ode15s(rhs,[0 H],x,odeset('RelTol',1e-9,'AbsTol',1e-11,'MaxStep',H/4));ms1=1000*toc(tick);
 tick=tic;[~,d]=ode45(rhs,[0 H],x,odeset('RelTol',1e-9,'AbsTol',1e-11,'MaxStep',H/4));ms2=1000*toc(tick);
 [~,ref]=ode45(rhs,[0 H],x,odeset('RelTol',1e-12,'AbsTol',1e-13,'MaxStep',H/16));
 z=ref(end,:)';a=a(end,:)';b=b(end,:)';d=d(end,:)';
 rows(end+1,:)=[time(k),norm(a(13:15)-x1(13:15)),norm(z(13:15)-x1(13:15)),norm(a(13:15)-z(13:15)),norm(b(13:15)-z(13:15)),norm(d(13:15)-z(13:15)), ...
 norm(a(16:18)-z(16:18)),norm(b(16:18)-z(16:18)),norm(d(16:18)-z(16:18)),ms0,ms1,ms2]; %#ok<AGROW>
end
names={'time','defaultVsLoggedPosition','referenceVsLoggedPosition','defaultPositionError','tight15sPositionError','tight45PositionError','defaultVelocityError','tight15sVelocityError','tight45VelocityError','defaultMs','tight15sMs','tight45Ms'};
report=struct('samples',size(rows,1),'skipped',skipped,'table',array2table(rows,'VariableNames',names),'rigorousNumericalBoundCertified',false);
assert(~isempty(rows),'CBFJointSD:NumericsReplay','No comparable truth-state / true-mass samples.');
fprintf('[CBF SIM REPLAY] samples=%d skipped=%d (empirical, not rigorous bound)\n',size(rows,1),skipped);
summary=array2table([median(rows(:,2:end),1);max(rows(:,2:end),[],1)],'VariableNames',names(2:end),'RowNames',{'median','max'});disp(summary);report.summary=summary;
end
function x=state24(z,p)
z=z(:);a=z(1:4)/norm(z(1:4));v=a(2:4);A=(a(1)^2-v'*v)*eye(3)+2*v*v'+2*a(1)*[0,-v(3),v(2);v(3),0,-v(1);-v(2),v(1),0];
e=[atan2(A(3,2),A(3,3));atan2(-A(3,1),hypot(A(3,2),A(3,3)));atan2(A(2,1),A(1,1))];q=z(14:16)/norm(z(14:16));qd=cross(z(17:19),q);wL=cross(q,qd);
x=[z(8:10)-p(7)*q;e;z(11:13)-p(7)*qd;z(5:7);z(8:13);q;wL];
end
function out=selftest()
% Translation with exact quadratic solution: distinguish solver settings.
H=.025;opt=odeset('RelTol',1e-9,'AbsTol',1e-11,'MaxStep',H/4);
[z0,z1]=deal([0;1],[H+.5*3*H^2;1+3*H]);rhs=@(~,z)[z(2);3];
[~,a]=ode15s(rhs,[0 H],z0,opt);[~,b]=ode45(rhs,[0 H],z0,opt);
assert(norm(a(end,:)'-z1)<1e-7&&norm(b(end,:)'-z1)<1e-7,'CBFJointSD:NumericSmoke');
out=struct('sameRHS',true,'tightSolverSmokePassed',true,'rigorousNumericalBoundCertified',false);disp(out);
end
