function out=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL(action,varargin)
% Local output-feedback terminal invariant family for the original taut load.
% Research/offline action only. No EKF writes, truth reads, future obstacles,
% plant stepping, or production control application. See THEORY.md.
% e=[pL norm; vL norm; SO(3) angle; q angle; qdot norm; sqrt(J)*omega norm].
% Part-coordinate certificates are supported only by the causal trial API.
% Reject dormant one-coordinate experimental routines rather than silently
% reinterpret their stored projections.
if ~isempty(varargin)&&isstruct(varargin{1})&&isfield(varargin{1},'partCoordinates')&&varargin{1}.partCoordinates
 assert(ismember(char(action),{'step','admit','select_return','select_recentred','append_return_guide','retain_observed','batch_audit','direct_gate','arithmetic_audit'}), ...
 'CBFJointSD:PartModeAction','Action not validated for part-coordinate information.');
end
switch char(action)
 case 'design',out=design(varargin{:});
 case 'shadow_bank',out=shadowBank(varargin{:});
 case 'direct_bank',out=directBank(varargin{:});
 case 'part_bank',out=partBank(varargin{:});
 case 'retain_observed',out=retainObserved(varargin{:});
 case 'select_recentred',out=selectRecentred(varargin{:});
 case 'direct_seed',out=directSeed(varargin{:});
 case 'direct_gate',out=directGate(varargin{:});
 case 'directional_gate',out=directionalGate(varargin{:});
 case 'directional_improve',out=directionalImprove(varargin{:});
 case 'directional_seed',out=directionalSeed(varargin{:});
 case 'directional_selftest',out=directionalSelftest();
 case 'backup_plan',out=backupPlan(varargin{:});
 case 'backup_input',out=backupInput(varargin{:});
 case 'backup_truth',out=backupTruth(varargin{:});
 case 'extended_bank',out=extendedBank(varargin{:});
 case 'extended_seed',out=extendedSeed(varargin{:});
 case 'extended_admit',out=extendedAdmit(varargin{:});
 case 'shadow_seed',out=shadowSeed(varargin{:});
 case 'step',out=step(varargin{:});
 case 'selftest',out=selftest();
 case 'replay',out=replay(varargin{:});
 case 'replay_reselected',out=replayReselected(varargin{:});
 case 'reselection_selftest',out=reselectionSelftest();
 case 'replay_braking_section',out=replayBrakingSection(varargin{:});
 case 'admit',out=admitObserved(varargin{:});
 case 'admission_selftest',out=admissionSelftest();
 case 'replay_chain',out=replayChain(varargin{:});
 case 'projection_selftest',out=projectionSelftest();
 case 'select_ranked',out=selectRanked(varargin{:});
 case 'ranked_regression',out=rankedRegression(varargin{:});
 case 'family_expand',out=expandFamily(varargin{:});
 case 'guard_family',out=guardFamily(varargin{:});
 case 'select_refined',out=selectRefined(varargin{:});
 case 'matched_family',out=matchedFamily(varargin{:});
 case 'transition_bank',out=transitionBank(varargin{:});
 case 'select_transition',out=selectTransition(varargin{:});
 case 'select_return',out=selectReturn(varargin{:});
 case 'append_return_guide',out=appendReturnGuide(varargin{:});
 case 'matched_map_selftest',out=matchedMapSelftest();
 case 'thrust_audit',out=thrustAudit(varargin{:});
 case 'batch_fixture',out=batchFixture();
 case 'batch_audit',out=batchAudit(varargin{:});
 case 'arithmetic_audit',out=arithmeticAudit(varargin{:});
 otherwise,error('CBFJointSD:RobustAngularAction','Unknown action.');
end
end

function D=design(context,m,T,Qref,e,r,profile)
if nargin<7,profile=0;end
C=context.C;p=C.p;J=p.J(:);H=C.H;
validateattributes([p.m;p.ml;p.L;p.g;J;H],{'numeric'},{'column','positive','finite','real'});
assert(p.Tmin>=0&&p.Tmax>p.Tmin&&all(p.tauMax(:)>0)&&all(isfinite([p.Tmin;p.Tmax;p.tauMax(:)])));
assert(numel(C.parts)==3&&p.bodyDeg>0&&p.bodyDeg<90&&p.cableDeg>0&&p.cableDeg<90);
validateattributes(m,{'numeric'},{'vector','numel',2,'positive','finite','real'});m=double(m(:));assert(m(1)<=m(2));
validateattributes(T,{'numeric'},{'scalar','positive','finite','real','>=',p.Tmin,'<=',p.Tmax});
validateattributes(e,{'numeric'},{'vector','numel',6,'nonnegative','finite','real'});e=double(e(:));assert(e(3)<=pi&&e(4)<=pi);
if nargin<6,r=[];end
if ~isempty(r),validateattributes(r,{'numeric'},{'scalar','positive','finite','real'});end
assert(~isfield(C,'terminalJumpBounds')||all(C.terminalJumpBounds==0),'CBFJointSD:AngularJumpUnsupported','Nonzero terminal jump bounds are not supported by this angular certificate.');
Qref=unit(Qref,4);Rref=rot(Qref);bref=Rref(:,3);beta=acos(clamp(bref(3)));
D=struct('p',p,'H',H,'massInterval',m,'proofThrust',T,'referenceQuaternion',Qref,'Rref',Rref,'bref',bref,'beta',beta,'errorBounds',e,'radius',r,'referenceOffset',p.m*p.L/(p.m+p.ml));
D.parts=C.parts;D.mu=p.m*p.L;D.eta=1./(p.m+m);D.Ta=T/D.mu;D.J=J;D.gyro=(max(J)-min(J))/(2*min(J));
D.eg=[e(3);e(6)/sqrt(min(J));2*sin(e(4)/2);e(5)];
D.group={1:3,4:6,7:8,9:10};D.errorPosition=e(1)+D.referenceOffset*2*sin(e(4)/2);D.errorVelocity=e(2)+D.referenceOffset*e(5);
[D.planes,D.schedules]=readPlanes(C);
% Exact linear ZOH matrices around q=-bref, R=Rref, omega=0. The chart
% is [2*relative quaternion vector; body omega; q_h; qdot_h].
A=zeros(10);A(1:3,4:6)=eye(3);A(7:8,9:10)=eye(2);A(9:10,1:3)=-D.Ta*[0,1,0;-1,0,0];A(9:10,7:8)=-D.Ta*eye(2);
B=zeros(10,3);B(4:6,:)=eye(3);Z=expm(H*[A,B;zeros(3,13)]);D.F=Z(1:10,1:10);D.G=Z(1:10,11:13);
Z=expm(H*[abs(A),eye(10);zeros(10,20)]);D.M=Z(1:10,11:20); % integral of exp(|A|s)
% Riccati iteration is only a proposal generator, not a proof assumption.
% No Control System Toolbox required. Check the actual contraction below.
Q=diag([ones(1,3),.1*ones(1,3),4*ones(1,2),ones(1,2)]);R=.001*eye(3);
if profile==1,Q=diag([ones(1,3),.1*ones(1,3),ones(1,2),.3*ones(1,2)]);end
P=Q;
for j=1:10000
 K=-(R+D.G'*P*D.G)\(D.G'*P*D.F);
 Pn=Q+D.F'*P*(D.F+D.G*K);Pn=(Pn+Pn')/2;
 if norm(Pn-P,'fro')<=1e-12*max(1,norm(Pn,'fro')),P=Pn;break;end;P=Pn;
end
D.K=-(R+D.G'*P*D.G)\(D.G'*P*D.F);P=10*P/trace(P);D.U=chol(P);D.P=P;D.Ui=D.U\eye(10);
D.rho=norm(D.U*(D.F+D.G*D.K)*D.Ui,2);D.initialGroups=zeros(4,1);D.errP=0;D.errFeedback=0;D.errEndpoint=0;D.errFreeEndpoint=0;
D.errorTorque=zeros(3,1);
for j=1:4
 ix=D.group{j};eg=D.eg(j);
 D.errP=D.errP+norm(D.U(:,ix),2)*eg;
 D.errFeedback=D.errFeedback+norm(D.K(:,ix),2)*eg;
 D.errEndpoint=D.errEndpoint+norm(D.U*D.G*D.K(:,ix),2)*eg;
 D.errFreeEndpoint=D.errFreeEndpoint+norm(D.U*D.F(:,ix),2)*eg;
 D.errorTorque=D.errorTorque+vecnorm(diag(J)*D.K(:,ix),2,2)*eg;
end
% A proposed radius from the linear contraction and the measurement-error
% budget alone. Verify the nonlinear inequality below; never assume it.
if isempty(r)
 assert(D.rho<1&&D.errEndpoint>0,'CBFJointSD:AngularRadiusRequired','Supply a positive design radius for a zero-error or noncontractive proposal.');
 r=2*D.errEndpoint/(1-D.rho);
end
D.radius=r;
for j=1:4,D.initialGroups(j)=r*norm(D.Ui(D.group{j},:),2);end
D.torqueEnvelope=vecnorm(diag(J)*D.K*D.Ui,2,2)*r+D.errorTorque;D.accEnvelope=norm(D.K*D.Ui,2)*r+D.errFeedback;
W=holdBounds(D,D.initialGroups,D.accEnvelope,T);
D.witnessHold=W;D.angularEndpointUpper=Inf;D.angularMargin=-Inf;D.cap=[];D.acceleration=[];
D.valid=false;D.reason='ANGULAR_ENVELOPE_NOT_CERTIFIED';
if ~W.valid,return;end
D.angularEndpointUpper=D.rho*r+D.errEndpoint+W.remainder;D.angularMargin=r-D.angularEndpointUpper;
D.cap=supportBounds(D,W.cableAngle);D.acceleration=accelerationBounds(D,W,T);
D.valid=D.rho<1&&D.angularMargin>0&&all(D.torqueEnvelope<=p.tauMax(:))&&W.physical&&all(D.acceleration(D.schedules(:,1))>=0)&&chartErrorOK(D);
if D.valid,D.reason='CONDITIONAL_LOCAL_OUTPUT_FEEDBACK_TERMINAL';else,D.reason='DESIGN_INEQUALITY_NOT_SATISFIED';end
D.roundoffCertified=false;D.onlineApplied=false;
end

function W=holdBounds(D,initial,acc,T)
% Bootstrap on true group norms. Strict containment of the integrated
% derivative bounds proves the chart remains valid throughout [0,H].
Ta=T/D.mu;H=D.H;h=initial;closed=false;W=struct('valid',false,'physical',false);
for it=1:48
 t=h(1);w=h(2);c=h(3);d=h(4);
 if t>=2||c>=1||any(~isfinite(h)),return;end
 rhs=initial+H*[w;acc+D.gyro*w^2;d;Ta*(t+c)+d^2*c/(1-c^2)];
 if all(rhs<h),closed=true;break;end
 h=1.02*max(h,rhs)+1e-14;
end
if ~closed,return;end
t=h(1);w=h(2);c=h(3);d=h(4);s=sqrt(1-t^2/4);theta=2*asin(t/2);gamma=asin(c);
qd2=d^2/(1-c^2);qChord=2*sin(gamma/2);
% Exact nonlinear remainder w.r.t. the fixed proof-thrust linearization.
% |q'b+1|=||q+b||^2/2; ||b-bref||<=||theta_chart||.
n=[(1-s+.5*t)*w;D.gyro*w^2;0;qd2*c+Ta*((1-s)*t+.5*t^2+.5*c*(qChord+t)^2)+abs(Ta-D.Ta)*(t+c)];
nb=[repmat(n(1),3,1);repmat(n(2),3,1);zeros(2,1);repmat(n(4),2,1)];
rem=norm(abs(D.U)*D.M*nb);
W=struct('valid',true,'groups',h,'bodyAngle',theta,'cableAngle',gamma,'qAcceleration',hypot(qd2,Ta*sin(min(pi/2,theta+gamma))), ...
 'remainder',rem,'physical',D.beta+theta<=deg2rad(D.p.bodyDeg)&&D.beta+gamma<=deg2rad(D.p.cableDeg)&&theta+gamma<pi/2&&T>0);
end

function ok=chartErrorOK(D)
% Both relative quaternion representatives must be in the same local
% hemisphere; this makes the SO(3) distance imply a vector-chart bound.
t=2*asin(min(1,D.initialGroups(1)/2));c=asin(min(1,D.initialGroups(3)));
ok=D.initialGroups(1)<2&&D.initialGroups(3)<1&&2*t+D.errorBounds(3)<pi&&c+D.errorBounds(4)<pi/2;
end

function [S,pairs]=readPlanes(C)
% Ground and every part of each admitted static obstacle. Fixed single or
% near/tail planes are supported. No prefix or new-admission claim.
S=repmat(struct('n',[0;0;1],'offset',0,'s',0,'base',0,'d',0,'factor',1,'coordinateOffset',0),0,1);pairs=zeros(0,2);
for k=1:3,S(end+1)=makePlane(C,k,[]);pairs(end+1,:)=[numel(S),numel(S)];end %#ok<AGROW>
G=C.angularCertificate;
if isfield(G,'active')&&G.active&&isfield(G,'hasPrefix')&&G.hasPrefix
 P=G.obstacleCertificate;assert(G.prefixIndex>P.N,'CBFJointSD:AngularPrefixUnsupported','An active prefix is not supported by this angular certificate.');
 for i=1:numel(P.sep)
  W=P.sep{i};if isfield(W,'partwiseCertificate'),leaf=W.partwiseCertificate;assert(iscell(leaf)&&numel(leaf)==3);else,leaf={W,W,W};end
  for k=1:3
   V=leaf{k};S(end+1)=makePlane(C,k,V);tail=numel(S);near=tail;
   if isfield(V,'nearPlaneOptions'),S(end+1)=makePlane(C,k,V.nearPlaneOptions);near=numel(S);end
   pairs(end+1,:)=[tail,near]; %#ok<AGROW>
  end
 end
end
end
function S=makePlane(C,k,W)
p=C.p;g=C.parts(k);offset=p.m*p.L/(p.m+p.ml);
if isfield(C,'partCoordinates')&&C.partCoordinates,offset=g.s;end
S=struct('n',[0;0;1],'offset',0,'s',g.s-offset,'base',g.base(1,1),'d',g.d,'factor',1,'coordinateOffset',offset);
assert(S.base>0&&S.d>=0&&norm(g.base-S.base*eye(3),'fro')<1e-12,'CBFJointSD:AngularShapeUnsupported','Part shape is outside the supported angular certificate assumptions.');
if isempty(W),return;end
assert(~isfield(W,'partwiseCertificate'),'CBFJointSD:AngularNestedPartsUnsupported','Nested partwise certificates are not supported.');
S.n=W.n(:);assert(numel(S.n)==3&&abs(norm(S.n)-1)<1e-10);S.n=S.n/norm(S.n);
assert(norm(W.O.Q-W.O.Q','fro')<1e-9&&min(eig(W.O.Q))>0);o=S.n'*W.O.Q*S.n;S.offset=S.n'*W.O.p(:);
if W.geo==1,S.offset=S.offset+sqrt(o)+p.clear;
else
 assert(W.geo==2);a=W.ss(k);assert(a>0&&a<1);S.base=((1-a)*o+a*S.base)/(a*(1-a));S.d=S.d/(1-a);S.factor=1+p.clear/(g.amin+W.O.amin);
end
end
function cap=supportBounds(D,gamma)
cap=zeros(numel(D.planes),1);
for j=1:numel(cap)
 S=D.planes(j);az=acos(clamp(-S.n'*D.bref));z=[cos(min(pi,az+gamma)),cos(max(0,az-gamma))];
 % Linear plus sqrt(base+d*z^2) is convex, so both endpoints suffice.
 cap(j)=S.offset+max(S.s*z+S.factor*sqrt(S.base+S.d*z.^2))+1e-6;
 if isfield(D,'clearanceGuard'),cap(j)=cap(j)+D.clearanceGuard;end
end
end
function a=accelerationBounds(D,W,T)
a=zeros(numel(D.planes),1);
for j=1:numel(a)
 n=D.planes(j).n;z=cos(min(pi,acos(clamp(n'*D.bref))+W.bodyAngle));
 a(j)=min(T*D.eta*z-abs(D.mu*D.eta-planeOffset(D,j))*W.qAcceleration)-D.p.g*n(3);
end
end

function out=step(D,x,prior,u)
% D is immutable for a committed chain; prior must be the returned nextInfo
% from the last ACTUALLY applied input. Measurements must have the supplied
% valid error bounds at every tick. No covariance-as-deterministic-bound.
if nargin<3,prior=[];end
assert(D.valid,'CBFJointSD:AngularDesignNotCertified','Angular design is not certified.');
validateattributes(x,{'numeric'},{'vector','numel',19,'finite','real'});x=double(x(:));
Q=unit(x(1:4),4);q=unit(x(14:16),3);qd=cross(x(17:19),q);Qrel=quatprod([D.referenceQuaternion(1);-D.referenceQuaternion(2:4)],Q);if Qrel(1)<0,Qrel=-Qrel;end
qh=D.Rref'*q;dh=D.Rref'*qd;xh=[2*Qrel(2:4);x(5:7);qh(1:2);dh(1:2)];
assert(qh(3)<0,'CBFJointSD:AngularMeasurementChart','Cable direction is outside the supported angular chart.');
witness=[D.proofThrust;D.J.*(D.K*xh)];
if nargin<4||isempty(u),u=witness;end
validateattributes(u,{'numeric'},{'vector','numel',4,'finite','real'});u=double(u(:));
[lp,lv]=measuredRows(D,x,q,qd);
if isempty(prior),angularMember=norm(D.U*xh)+D.errP<=D.radius;
else
 assert(isstruct(prior)&&isfield(prior,'signature')&&isequaln(prior.signature,D),'CBFJointSD:AngularInformationChanged','Prior information signature does not match the angular design.');
 validateattributes(prior.lowerPosition,{'numeric'},{'column','numel',numel(lp),'finite','real'});validateattributes(prior.lowerVelocity,{'numeric'},{'column','numel',numel(lv),'finite','real'});
 lp=max(lp,prior.lowerPosition);lv=max(lv,prior.lowerVelocity);angularMember=true; % by prior certified propagation, not by new estimate
end
member=scheduleReserve(D.schedules,lp-D.cap,lv,D.acceleration);membership=angularMember&&all(member>=0);
inputOK=u(1)>0&&u(1)>=D.p.Tmin&&u(1)<=D.p.Tmax&&all(abs(u(2:4))<=D.p.tauMax(:));
% Exact witness has the uniform certificate. Generic candidates must pass
% a separate analytic whole-hold & same-family successor gate, not merely
% an optimizer status or nominal membership test.
W=[];angleEnd=Inf;hold=-Inf(size(D.schedules,1),1);next=hold;info=[];accepted=false;
if membership&&inputOK
 if isequal(u,witness),W=D.witnessHold;angleEnd=D.angularEndpointUpper;ah=D.acceleration;cap=D.cap;
 else
  initial=D.initialGroups;
  for j=1:4,initial(j)=min(initial(j),norm(xh(D.group{j}))+D.eg(j));end
  [W,angleEnd]=candidateAngular(D,initial,xh,u);
  if W.valid
   ah=accelerationBounds(D,W,u(1));cap=supportBounds(D,W.cableAngle);
  end
 end
 if W.valid&&W.physical&&angleEnd<=D.radius
  hold=scheduleHold(D.schedules,lp-cap,lv,ah,D.H);lpn=lp+D.H*lv+.5*D.H^2*ah;lvn=lv+D.H*ah;
  next=scheduleReserve(D.schedules,lpn-D.cap,lvn,D.acceleration);accepted=all(hold>=0)&&all(next>=0);
  if accepted,info=struct('signature',D,'lowerPosition',lpn,'lowerVelocity',lvn);end
 end
end
out=struct('membership',membership,'membershipRows',member,'witness',witness,'candidateInput',u,'candidateInputBox',inputOK,'candidateAngleEndpointUpper',angleEnd,'holdRows',hold,'successorRows',next,'nextInfo',info, ...
 'conditionalLocalOutputFeedbackRecursiveFeasibility',membership,'conditionalCandidateSafe',accepted,'onlineApplied',false,'roundoffCertified',false,'globalRobustCBFCertified',false);
end
function B=scheduleReserve(pairs,h,v,a)
% For each pair: near plane until the tail polynomial is safe forever.
% All quantities are lower bounds and use the same fixed certificate.
B=-Inf(size(pairs,1),1);
for k=1:size(pairs,1)
 t=pairs(k,1);n=pairs(k,2);b=brake(h(t),v(t),a(t));
 if t==n||b>=0,B(k)=b;continue;end
 te=permanentEntry(h(t),v(t),a(t));
 if isfinite(te),B(k)=quadraticMin(h(n),v(n),a(n),te);end
end
end
function B=scheduleHold(pairs,h,v,a,H)
% Sufficient union hold bound: full near, full tail, or certified switch
% to a tail polynomial which is nonnegative after its permanent entry.
B=zeros(size(pairs,1),1);
for k=1:size(pairs,1)
 t=pairs(k,1);n=pairs(k,2);bt=quadraticMin(h(t),v(t),a(t),H);
 if t==n,B(k)=bt;continue;end
 bn=quadraticMin(h(n),v(n),a(n),H);B(k)=max(bt,bn);
 te=permanentEntry(h(t),v(t),a(t));
 if isfinite(te)&&te<=H
  B(k)=max(B(k),min(0,quadraticMin(h(n),v(n),a(n),te)));
 end
end
end
function t=permanentEntry(h,v,a)
% Smallest time after which h+v*t+a*t^2/2 is nonnegative forever.
if brake(h,v,a)>=0,t=0;return;end
t=Inf;
if a>0
 d=v^2-2*a*h;if d<0,return;end
 if v>=0,t=-2*h/(v+sqrt(d));else,t=(-v+sqrt(d))/a;end
 t=max(0,t);
elseif a==0&&v>0,t=max(0,-h/v);
end
end
function B=brake(h,v,a)
B=h;ii=a>0;B(ii)=h(ii)-min(0,v(ii)).^2./(2*a(ii));B(a<0|(a==0&v<0))=-Inf;
end
function h=quadraticMin(h0,v,a,H)
h=min(h0,h0+H*v+.5*H^2*a);ii=a>0;t=min(H,max(0,-v(ii)./a(ii)));h(ii)=min(h(ii),h0(ii)+v(ii).*t+.5*a(ii).*t.^2);
end
function x=unit(x,n)
validateattributes(x,{'numeric'},{'vector','numel',n,'finite','real'});x=double(x(:));assert(norm(x)>sqrt(eps));x=x/norm(x);
end
function v=clamp(v),v=max(-1,min(1,v));end
function R=rot(q)
v=q(2:4);R=(q(1)^2-v'*v)*eye(3)+2*v*v'+2*q(1)*[0,-v(3),v(2);v(3),0,-v(1);-v(2),v(1),0];
end
function c=quatprod(a,b)
c=[a(1)*b(1)-a(2:4)'*b(2:4);a(1)*b(2:4)+b(1)*a(2:4)+cross(a(2:4),b(2:4))];
end
function report=replay(file,m,window,T,Q,e,r)
% Independent initial-set checks, NOT a recursive closed-loop trial.
% All tuning choices supplied before replay. No scan or fitted error bound.
if nargin<7,r=[];end
S=load(file,'log');A=S.log.Data;times=A.t(:);R=A.agent(1).controller.result;
rows=zeros(0,9);skipped=0;prefix=0;errors=struct('time',{},'identifier',{},'message',{});previousKey=[];D=[];
for k=1:min(numel(times),numel(R))
 t=times(k);if t<window(1)-1e-9||t>=window(2)-1e-9||t<=0,continue;end
 if iscell(R),rr=R{k};else,rr=R(k);end
 if ~isstruct(rr)||~isfield(rr,'cbf')||~isstruct(rr.cbf)||~all(isfield(rr.cbf,{'success','candidateCertificate','certificateState19'}))||~rr.cbf.success||~isstruct(rr.cbf.candidateCertificate),skipped=skipped+1;continue;end
 try
  C=rr.cbf.candidateCertificate;G=C.C.angularCertificate;
  if G.active&&isfield(G,'hasPrefix')&&G.hasPrefix&&G.prefixIndex<=G.obstacleCertificate.N,prefix=prefix+1;continue;end
  [planes,pairs]=readPlanes(C.C);key=struct('p',C.C.p,'H',C.C.H,'planes',planes,'pairs',pairs);
  if isempty(previousKey)||~isequaln(previousKey,key),D=design(C,m,T,Q,e,r);previousKey=key;end
  if ~D.valid,rows(end+1,:)=[t,0,0,0,0,D.radius,D.angularMargin,min([Inf;D.acceleration]),NaN];continue;end %#ok<AGROW>
  start=tic;W=step(D,rr.cbf.certificateState19,[]);V=step(D,rr.cbf.certificateState19,[],rr.input);ms=1000*toc(start);
  rows(end+1,:)=[t,1,W.membership,W.conditionalCandidateSafe,V.conditionalCandidateSafe,D.radius,D.angularMargin,min(D.acceleration(D.schedules(:,1))),ms]; %#ok<AGROW>
 catch ME,errors(end+1)=struct('time',t,'identifier',ME.identifier,'message',ME.message); %#ok<AGROW>
 end
end
names={'time','designValid','initialMember','witnessSafe','loggedCandidateSafe','radius','angularMargin','minimumTailAcceleration','offlineAuditMs'};
report=struct('rows',array2table(rows,'VariableNames',names),'errors',struct2table(errors),'skipped',skipped,'prefixExcluded',prefix,'trialErrorBounds',e(:),'massInterval',m(:),'onlineApplied',false,'globalRobustCBFCertified',false);
fprintf('[CBF LOCAL ROBUST TERMINAL AUDIT] rows=%d design=%d member=%d witness=%d loggedCandidate=%d prefixExcluded=%d skipped=%d errors=%d\n',size(rows,1),nnz(rows(:,2)),nnz(rows(:,3)),nnz(rows(:,4)),nnz(rows(:,5)),prefix,skipped,numel(errors));
if ~isempty(errors),disp(report.errors);end
end

function out=selftest()
% Analytic artificial terminal, not a real flight scene. The trial error
% radii are nonzero, not calibrated EKF noise limits.
p=struct('m',.762,'ml',.14,'J',[.02237568;.02985236;.0480374],'g',9.81,'L',2,'Tmin',0,'Tmax',20,'tauMax',ones(3,1),'bodyDeg',40,'cableDeg',60,'rQ',.3,'rL',.5,'rC',.015,'clear',.05);
a=p.L/2+p.rC;b=sqrt(a*p.rC);parts=[struct('s',p.L,'base',p.rQ^2*eye(3),'d',0,'amin',p.rQ),struct('s',p.L/2,'base',b^2*eye(3),'d',a^2-b^2,'amin',b),struct('s',0,'base',p.rL^2*eye(3),'d',0,'amin',p.rL)];
Q=[cosd(10);0;sind(10);0];R=rot(Q);q=-R(:,3);m=[.1;.2];e=[1e-3;1e-3;1e-5;1e-5;1e-5;1e-5];T=12;r=.005;
for geo=1:2
 O=struct('p',zeros(3,1),'Q',.3^2*eye(3),'amin',.3);W=struct('O',O,'n',[1;0;0],'ss',[.5;.5;.5],'geo',geo);G=struct('active',true,'hasPrefix',true,'prefixIndex',1,'obstacleCertificate',struct('N',0,'sep',{{W}}));
 C=struct('C',struct('p',p,'H',.025,'parts',parts,'angularCertificate',G,'terminalJumpBounds',[0;0]));D=design(C,m,T,Q,e,r);assert(D.valid,'CBFJointSD:AngularSelftestDesign','Angular selftest design is not certified.');
 Dauto=design(C,m,T,Q,e,[]);assert(Dauto.valid&&Dauto.radius>0);
 Dout=design(C,[.18;.22],T,Q,e,[]);assert(Dout.valid&&Dout.massInterval(1)>p.ml);
 x=[Q;zeros(3,1);3;0;4;zeros(3,1);q;zeros(3,1)];prior=[];
 % Exact angular equilibrium with nonzero measurement bound. Propagate a
 % valid actual mass trajectory and perturb measured translation legally.
 mass=.18;acc=T/(p.m+mass)*R(:,3)-[0;0;p.g];
 for k=1:40
  X=x;X(8)=X(8)+.5*e(1)*(-1)^k;X(11)=X(11)+.5*e(2)*(-1)^k;
  A=step(D,X,prior);assert(A.membership&&A.conditionalCandidateSafe);prior=A.nextInfo;
  x(8:10)=x(8:10)+C.C.H*x(11:13)+.5*C.C.H^2*acc;x(11:13)=x(11:13)+C.C.H*acc;
  z=x(8:10)-D.referenceOffset*q;v=x(11:13);N=reshape([D.planes.n],3,[]);assert(all(N'*z>=prior.lowerPosition-1e-11)&&all(N'*v>=prior.lowerVelocity-1e-11));
 end
 X=x;X(5)=10;bad=step(D,X,[]);assert(~bad.membership&&isempty(bad.nextInfo));
 B=step(D,x,prior,[0;0;0;0]);assert(~B.conditionalCandidateSafe&&isempty(B.nextInfo));
 % Nontrivial near/tail switch: tail becomes safe at t=2; near remains
 % safe until then. Shift by one hold and use the same pair reserve.
 assert(scheduleReserve([1,2],[-2;3],[1;-1],[0;0])>=0);
 assert(scheduleHold([1,2],[-2;3],[1;-1],[0;0],2.5)>=0);
 assert(scheduleReserve([1,2],[-1;2],[1;-1],[0;0])>=0);
 assert(scheduleReserve([1,2],[-2;1],[1;-1],[0;0])<0);
 V=W;V.n=[-1;0;0];W.nearPlaneOptions=V;C.C.angularCertificate.obstacleCertificate.sep={W};
 E=design(C,m,T,Q,e,r);assert(E.valid&&size(E.schedules,1)==6&&numel(E.planes)==9);
 B=step(E,x,[]);assert(B.conditionalCandidateSafe);
 fprintf('[CBF LOCAL ROBUST ANGULAR] geometry=%d rho=%.9g margin=%.9g minA=%.9g 40-cycle / fixed-pair PASS\n',geo,D.rho,D.angularMargin,min(D.acceleration));
end
out=struct('localNonzeroErrorFamily',true,'unknownMass',m,'trialErrorBounds',e,'rho',D.rho,'angularMargin',D.angularMargin,'minimumAcceleration',min(D.acceleration),'globalRobustCBFCertified',false,'onlineApplied',false);disp(out);
end


function [Dnew,A,attempts]=reselectFailedPlanes(D,context,x,useSection)
if nargin<4,useSection=false;end
% Offline initial-certificate construction only. One geometrically defined
% direction per failed obstacle/part row. No commitment of prior, no truth,
% no future scene. The witness gate must accept ALL rows before adoption.
Dnew=D;A=step(D,x,[]);attempts=0;
if A.membership,return;end
C=context.C;G=C.angularCertificate;bad=A.membershipRows<0;
if any(bad(1:3))||~any(bad)||~G.active||~G.hasPrefix||G.prefixIndex<=G.obstacleCertificate.N,return;end
q=unit(x(14:16),3);pL=x(8:10);P=G.obstacleCertificate;
for i=1:numel(P.sep)
 V=P.sep{i};if isfield(V,'partwiseCertificate'),leaf=V.partwiseCertificate;else,leaf={V,V,V};end
 for k=1:3
  j=3+3*(i-1)+k;
  if ~bad(j),continue;end
  W=leaf{k};g=C.parts(k);center=pL-g.s*q;
  n=closestPlaneNormal(center-W.O.p(:),W.O.Q);
  if isempty(n),Dnew=D;return;end
  W.n=n;attempts=attempts+1;
  if W.geo==2
   % Any fixed positive blend gives the original enclosing support.
   % This is only a proposal using the current measured support.
   so=sqrt(n'*W.O.Q*n);sp=sqrt(g.base(1,1)+g.d*(n'*q)^2);
   W.ss(k)=so/(so+sp);
  end
  if useSection,W=brakingSectionPlane(D,C,k,W,x);end
  idx=Dnew.schedules(j,1);Dnew.planes(idx)=makePlane(C,k,W);
  Dnew.schedules(j,:)=[idx,idx]; % new SINGLE plane; no unproved pair
 end
end
Dnew.cap=supportBounds(Dnew,Dnew.witnessHold.cableAngle);
Dnew.acceleration=accelerationBounds(Dnew,Dnew.witnessHold,Dnew.proofThrust);
Dnew.valid=D.valid&&all(Dnew.acceleration(Dnew.schedules(:,1))>=0);
if ~Dnew.valid,Dnew=D;return;end
B=step(Dnew,x,[]);
if B.membership&&B.conditionalCandidateSafe,A=B;else,Dnew=D;end
end

function n=closestPlaneNormal(d,Q)
% Euclidean nearest-point normal of an exterior point to an ellipsoid.
% Fixed-count bisection proposes n; safety does not rely on root accuracy.
Q=(Q+Q')/2;[V,S]=eig(Q);lam=diag(S);n=[];
if any(lam<=0)||any(~isfinite(lam)),return;end
y=V'*d;
if sum(y.^2./lam)<=1,return;end
lo=0;hi=max(1,norm(d)*sqrt(max(lam)));
% This upper bound is sufficient: sum(lam*y^2)/(lam+hi)^2<=1.
for k=1:48
 mid=lo+(hi-lo)/2;
 if sum(lam.*y.^2./(lam+mid).^2)>1,lo=mid;else,hi=mid;end
end
v=V*(y./(lam+hi));
if norm(v)>sqrt(eps),n=v/norm(v);end
end

function report=replayReselected(file,m,window,T,Q,e,r,useSection)
% Same independent snapshots as replay; not a recursive closed-loop test.
% Do not use these proposals as an online fallback without admission proof.
if nargin<7,r=[];end
if nargin<8,useSection=false;end
S=load(file,'log');L=S.log.Data;times=L.t(:);R=L.agent(1).controller.result;
rows=zeros(0,8);skipped=0;prefix=0;errors=struct('time',{},'identifier',{},'message',{});key0=[];D=[];
for k=1:min(numel(times),numel(R))
 t=times(k);if t<window(1)-1e-9||t>=window(2)-1e-9||t<=0,continue;end
 if iscell(R),rr=R{k};else,rr=R(k);end
 if ~isstruct(rr)||~isfield(rr,'cbf')||~isstruct(rr.cbf)||~all(isfield(rr.cbf,{'success','candidateCertificate','certificateState19'}))||~rr.cbf.success||~isstruct(rr.cbf.candidateCertificate),skipped=skipped+1;continue;end
 try
  C=rr.cbf.candidateCertificate;G=C.C.angularCertificate;
  if G.active&&isfield(G,'hasPrefix')&&G.hasPrefix&&G.prefixIndex<=G.obstacleCertificate.N,prefix=prefix+1;continue;end
  [planes,pairs]=readPlanes(C.C);key=struct('p',C.C.p,'H',C.C.H,'planes',planes,'pairs',pairs);
  if isempty(key0)||~isequaln(key0,key),D=design(C,m,T,Q,e,r);key0=key;end
  if ~D.valid,rows(end+1,:)=[t,0,0,0,0,0,0,0];continue;end %#ok<AGROW>
  x=rr.cbf.certificateState19;old=step(D,x,[]);start=tic;
  [Dnew,A,attempts]=reselectFailedPlanes(D,C,x,useSection);V=step(Dnew,x,[],rr.input);ms=1000*toc(start);
  rows(end+1,:)=[t,1,old.membership,A.membership,A.conditionalCandidateSafe,V.conditionalCandidateSafe,attempts,ms]; %#ok<AGROW>
 catch ME,errors(end+1)=struct('time',t,'identifier',ME.identifier,'message',ME.message); %#ok<AGROW>
 end
end
names={'time','designValid','oldMember','newMember','witnessSafe','loggedCandidateSafe','directionsProposed','offlineAuditMs'};
report=struct('rows',array2table(rows,'VariableNames',names),'errors',struct2table(errors),'skipped',skipped,'prefixExcluded',prefix,'onlineApplied',false,'globalRobustCBFCertified',false);
if useSection,label='CBF ROBUST BRAKING SECTION';else,label='CBF ROBUST PLANE RESELECTION';end
fprintf('[%s] rows=%d oldMember=%d newMember=%d recovered=%d witness=%d loggedCandidate=%d prefixExcluded=%d skipped=%d errors=%d\n',label,size(rows,1),nnz(rows(:,3)),nnz(rows(:,4)),nnz(rows(:,4)&~rows(:,3)),nnz(rows(:,5)),nnz(rows(:,6)),prefix,skipped,numel(errors));
if ~isempty(errors),disp(report.errors);end
end

function out=reselectionSelftest()
p=struct('m',.762,'ml',.14,'J',[.02237568;.02985236;.0480374],'g',9.81,'L',2,'Tmin',0,'Tmax',20,'tauMax',ones(3,1),'bodyDeg',40,'cableDeg',60,'rQ',.3,'rL',.5,'rC',.015,'clear',.05);
a=p.L/2+p.rC;b=sqrt(a*p.rC);parts=[struct('s',p.L,'base',p.rQ^2*eye(3),'d',0,'amin',p.rQ),struct('s',p.L/2,'base',b^2*eye(3),'d',a^2-b^2,'amin',b),struct('s',0,'base',p.rL^2*eye(3),'d',0,'amin',p.rL)];
q=[0;0;-1];Q=[1;0;0;0];x=[Q;zeros(3,1);-3;0;1;zeros(3,1);q;zeros(3,1)];e=[1e-3;1e-3;1e-5;1e-5;1e-5;1e-5];
for geo=1:2
 O=struct('p',zeros(3,1),'Q',.3^2*eye(3),'amin',.3);W=struct('O',O,'n',[.6;0;.8],'ss',[.5;.5;.5],'geo',geo);G=struct('active',true,'hasPrefix',true,'prefixIndex',1,'obstacleCertificate',struct('N',0,'sep',{{W}}));
 C=struct('C',struct('p',p,'H',.025,'parts',parts,'angularCertificate',G,'terminalJumpBounds',[0;0]));D=design(C,[.1;.2],12,Q,e,[]);
 assert(D.valid);A=step(D,x,[]);assert(~A.membership);
 [E,B,attempts]=reselectFailedPlanes(D,C,x);assert(attempts>0&&E.valid&&B.membership&&B.conditionalCandidateSafe);
 assert(isequal(E.K,D.K)&&isequal(E.U,D.U)&&E.radius==D.radius);
 assert(isempty(closestPlaneNormal(zeros(3,1),O.Q)));
 fprintf('[CBF ROBUST PLANE RESELECTION SELFTEST] geometry=%d PASS\n',geo);
end
out=struct('passed',true,'onlineApplied',false,'globalRobustCBFCertified',false);disp(out);
end


function report=replayBrakingSection(file,m,window,T,Q,e,r)
if nargin<7,r=[];end
report=replayReselected(file,m,window,T,Q,e,r,true);
end

function W=brakingSectionPlane(D,C,k,W,x)
% One concave homogeneous reserve maximization on a fixed line segment.
% H06 blend is FIXED during the solve. Finite solver is only a proposal;
% full unit-normal witness gate decides admissibility. Offline only.
n0=W.n(:);b=D.bref;g=C.parts(k);q=unit(x(14:16),3);qd=cross(x(17:19),q);
offset=D.referenceOffset;if isPart(D),offset=g.s;end
S=struct('z',x(8:10)-offset*q,'zd',x(11:13)-offset*qd,'coordinateOffset',offset, ...
 'o',W.O.p(:),'Q',W.O.Q,'s',g.s-offset,'base',g.base(1,1),'d',g.d,'factor',1,'geo',W.geo,'blend',1);
if W.geo==2,S.blend=W.ss(k);S.base=S.base/(1-S.blend);S.d=S.d/(1-S.blend);S.factor=1+C.p.clear/(g.amin+W.O.amin);end
[v0,a0]=sectionValue(D,S,n0);
if v0>=0,return;end % preserve already-certified nearest-plane proposal
if norm(n0+b)<1e-10,return;end % segment may contain zero
[v1,a1]=sectionValue(D,S,b);if a1<=0,return;end
lo=0;hi=1;
if a0<=0
 for j=1:24
  mid=(lo+hi)/2;[~,aa]=sectionValue(D,S,(1-mid)*n0+mid*b);
  if aa>0,hi=mid;else,lo=mid;end
 end
 lo=hi;hi=1;
end
phi=(sqrt(5)-1)/2;l=lo;r=hi;c=r-phi*(r-l);d=l+phi*(r-l);
fc=sectionValue(D,S,(1-c)*n0+c*b);fd=sectionValue(D,S,(1-d)*n0+d*b);
for j=1:24
 if fc<fd,l=c;c=d;fc=fd;d=l+phi*(r-l);fd=sectionValue(D,S,(1-d)*n0+d*b);
 else,r=d;d=c;fd=fc;c=r-phi*(r-l);fc=sectionValue(D,S,(1-c)*n0+c*b);end
end
[~,ii]=max([v0,v1,fc,fd]);alphas=[0,1,c,d];a=alphas(ii);n=(1-a)*n0+a*b;W.n=n/norm(n);
end
function [v,a]=sectionValue(D,S,n)
r=norm(n);v=-Inf;a=-Inf;if r<=sqrt(eps),return;end
n=n/r;o=n'*S.Q*n;offset=n'*S.o;base=S.base;
if S.geo==1,offset=offset+sqrt(o)+D.p.clear;else,base=base+o/S.blend;end
az=acos(clamp(-n'*D.bref));gamma=D.witnessHold.cableAngle;
y=[cos(min(pi,az+gamma)),cos(max(0,az-gamma))];
cap=offset+max(S.s*y+S.factor*sqrt(base+S.d*y.^2))+1e-6;
proj=cos(min(pi,acos(clamp(n'*D.bref))+D.witnessHold.bodyAngle));
acc=min(D.proofThrust*D.eta*proj-abs(D.mu*D.eta-S.coordinateOffset)*D.witnessHold.qAcceleration)-D.p.g*n(3);
[ep,ev]=rowErrors(D,S.coordinateOffset);
h=n'*S.z-ep-cap;w=n'*S.zd-ev;
a=r*acc;v=r*brake(h,w,acc);
end

function result=admitObserved(D,x,prior,O,geo)
% Transaction: append EVERY part of every supplied new observed ellipsoid.
% Existing planes and committed information are retained; no future map.
% Caller must supply all new observations, static valid shape bounds, and
% prior from last ACTUALLY applied certified input. Offline proof primitive.
% A rejected transaction does NOT certify flight with the new obstacle.
result=struct('accepted',false,'design',D,'prior',prior,'witnessResult',[], ...
 'reason','OLD_FAMILY_NOT_CERTIFIED','onlineApplied',false,'globalRobustCBFCertified',false);
old=step(D,x,prior);if ~old.membership||~old.conditionalCandidateSafe,return;end
assert(ismember(geo,[1,2]));assert(isstruct(O)&&all(isfield(O,{'p','Q','amin'}))&&~isempty(O));
C=planeContext(D);E=D;q=unit(x(14:16),3);pL=x(8:10);
for i=1:numel(O)
 assert(numel(O(i).p)==3&&all(isfinite(O(i).p(:)))&&isequal(size(O(i).Q),[3,3])&&all(isfinite(O(i).Q(:))));
 assert(norm(O(i).Q-O(i).Q','fro')<1e-9&&min(eig(O(i).Q))>0&&isfinite(O(i).amin)&&O(i).amin>0&&O(i).amin<=sqrt(min(eig(O(i).Q)))+1e-12);
 for k=1:3
  g=D.parts(k);n=closestPlaneNormal(pL-g.s*q-O(i).p(:),O(i).Q);
  if isempty(n),result.reason='NO_EXTERIOR_PLANE';return;end
  so=sqrt(n'*O(i).Q*n);sp=sqrt(g.base(1,1)+g.d*(n'*q)^2);
  W=struct('O',O(i),'n',n,'ss',repmat(so/(so+sp),3,1),'geo',geo);
  W=brakingSectionPlane(D,C,k,W,x);E.planes(end+1)=makePlane(C,k,W);j=numel(E.planes);E.schedules(end+1,:)=[j,j];
 end
end
E.cap=supportBounds(E,E.witnessHold.cableAngle);E.acceleration=accelerationBounds(E,E.witnessHold,E.proofThrust);
E.valid=D.valid&&all(E.acceleration(E.schedules(:,1))>=0);
if ~E.valid,result.reason='NEW_ACCELERATION_NOT_CERTIFIED';return;end
P=prior;
if ~isempty(prior)
 % Same angular family, same old planes, append lower bounds independently
 % valid from the current measurement. No old information is discarded.
 N=reshape([E.planes(numel(D.planes)+1:end).n],3,[]);
 Nold=reshape([D.planes.n],3,[]);
 [lp,lv,okp,okv]=projectRows(D,E,prior,x);
 if ~okp||~okv,result.reason='PRIOR_MEASUREMENT_INCONSISTENT';return;end
 P.signature=E;P.lowerPosition=[prior.lowerPosition;lp];P.lowerVelocity=[prior.lowerVelocity;lv];
end
A=step(E,x,P);
if ~A.membership||~A.conditionalCandidateSafe,result.reason='NEW_COMMON_WITNESS_NOT_CERTIFIED';return;end
result.accepted=true;result.design=E;result.prior=P;result.witnessResult=A;result.reason='CONDITIONAL_ADMISSION_TRANSACTION';
end

function out=admissionSelftest()
p=struct('m',.762,'ml',.14,'J',[.02237568;.02985236;.0480374],'g',9.81,'L',2,'Tmin',0,'Tmax',20,'tauMax',ones(3,1),'bodyDeg',40,'cableDeg',60,'rQ',.3,'rL',.5,'rC',.015,'clear',.05);
a=p.L/2+p.rC;b=sqrt(a*p.rC);parts=[struct('s',p.L,'base',p.rQ^2*eye(3),'d',0,'amin',p.rQ),struct('s',p.L/2,'base',b^2*eye(3),'d',a^2-b^2,'amin',b),struct('s',0,'base',p.rL^2*eye(3),'d',0,'amin',p.rL)];
Q=[1;0;0;0];q=[0;0;-1];x=[Q;zeros(3,1);-3;0;1;zeros(3,1);q;zeros(3,1)];e=[1e-3;1e-3;1e-5;1e-5;1e-5;1e-5];
G=struct('active',false,'hasPrefix',false);C=struct('C',struct('p',p,'H',.025,'parts',parts,'angularCertificate',G,'terminalJumpBounds',[0;0]));D=design(C,[.1;.2],12,Q,e,[]);A=step(D,x,[]);assert(A.conditionalCandidateSafe);
% Exact hover-direction witness propagation for a fixed unknown mass in interval.
x(10)=x(10)+.5*D.H^2*(12/(p.m+.15)-p.g);x(13)=D.H*(12/(p.m+.15)-p.g);
O=struct('p',[-3;0;-3],'Q',.3^2*eye(3),'amin',.3);
for geo=1:2
 E=admitObserved(D,x,A.nextInfo,O,geo);assert(E.accepted&&E.witnessResult.conditionalCandidateSafe);
 assert(isequaln(E.design.planes(1:numel(D.planes)),D.planes)&&isequaln(E.prior.lowerPosition(1:numel(D.planes)),A.nextInfo.lowerPosition));
 bad=O;bad.p=x(8:10);B=admitObserved(D,x,A.nextInfo,bad,geo);assert(~B.accepted&&isequaln(B.design,D)&&isequaln(B.prior,A.nextInfo));
 fprintf('[CBF ROBUST ADMISSION] geometry=%d append/retain/reject PASS (conditional, offline)\n',geo);
end
out=struct('passed',true,'onlineApplied',false,'globalRobustCBFCertified',false);disp(out);
end


function report=replayChain(file,m,window,T,Q,e,r)
% A single continuous proof chain using the recorded, actually applied
% input. No re-initialization after rejection, no hypothetical witness
% substituted for the recorded input, no truth and no lookahead.
% Admission uses current observed geometry only. Old rows are retained.
if nargin<7,r=[];end
validateattributes(window,{'numeric'},{'vector','numel',2,'finite','real'});
assert(window(2)>window(1));
S=load(file,'log');L=S.log.Data;times=L.t(:);R=L.agent(1).controller.result;
N=min(numel(times),numel(R));k0=find(abs(times(1:N)-window(1))<1e-7,1,'first');
assert(~isempty(k0)&&k0>1,'Exact initial time and previous sample required.');
prev=chainEntry(R,k0-1);first=chainEntry(R,k0);
assert(prev.cbf.success&&first.cbf.success&&abs(times(k0)-times(k0-1)-prev.cbf.candidateCertificate.C.H)<1e-7);
C0=prev.cbf.candidateCertificate;D=design(C0,m,T,Q,e,r);
assert(D.valid,'Initial angular/translation design is invalid.');
[D,A,~]=reselectFailedPlanes(D,C0,first.cbf.certificateState19(:),true);
prior=[];[keys,objects]=chainScene(C0);
rows=struct([]);details={};stop='WINDOW_COMPLETE';accepted=0;admissions=0;
for k=k0:N
 ti=times(k);if ti>=window(2)-1e-9,break;end
 if abs(ti-(window(1)+(k-k0)*D.H))>1e-7,stop='NONREGULAR_SAMPLE';break;end
 rr=chainEntry(R,k);
 if ~isstruct(rr)||~isfield(rr,'cbf')||~isstruct(rr.cbf)||~rr.cbf.success,stop='MISSING_SUCCESSFUL_LOG_SAMPLE';break;end
 try
  b=rr.cbf;C=b.candidateCertificate;x=b.certificateState19(:);u=rr.input(:);
  assert(isequaln(C.physicalParameters,C0.physicalParameters)&&C.geometry==C0.geometry&&C.C.H==D.H,'Model or geometry mode changed.');
  assert(isequaln(C.C.p,C0.C.p)&&isequaln(C.C.parts,C0.C.parts),'Model or shape changed.');
  assert(isfield(b,'inputApplied')&&b.inputApplied&&isequaln(u,b.input(:)),'Actual applied input not confirmed.');
  [nowKeys,nowObjects]=chainScene(C);
  [known,idx]=ismember(nowKeys,keys);
  for j=find(known(:)).',assert(isequaln(nowObjects(j),objects(idx(j))),'Observed static object changed.');end
  newly=~known;admitted=0;admissionReason='NO_NEW_OBSERVATION';
  if any(newly)
   z=admitObserved(D,x,prior,nowObjects(newly),C.geometry);
   admissionReason=z.reason;
   if ~z.accepted,stop=['ADMISSION_REJECTED:' z.reason];details{end+1}=z;break;end %#ok<AGROW>
   D=z.design;prior=z.prior;keys=[keys(:);nowKeys(newly)];
   if isempty(objects),objects=nowObjects(newly);else,objects=[objects(:);nowObjects(newly)];end
   admitted=nnz(newly);admissions=admissions+admitted;
  end
  % A certified witness exists for the retained family; only the actual
  % recorded candidate can advance this diagnostic chain.
  W=step(D,x,prior);V=step(D,x,prior,u);
  row=struct('time',ti,'membership',V.membership,'witnessSafe',W.conditionalCandidateSafe, ...
   'recordedInputSafe',V.conditionalCandidateSafe,'minMember',min(V.membershipRows), ...
   'minHold',min(V.holdRows),'minSuccessor',min(V.successorRows),'angularSlack',D.radius-V.candidateAngleEndpointUpper, ...
   'admittedObjects',admitted,'retainedObjects',numel(keys),'admissionReason',admissionReason);
  rows=[rows;row];details{end+1}=V; %#ok<AGROW>
  if ~W.conditionalCandidateSafe,stop='COMMON_WITNESS_REJECTED';break;end
  if ~V.conditionalCandidateSafe,stop='RECORDED_INPUT_REJECTED';break;end
  prior=V.nextInfo;accepted=accepted+1;
 catch ME
  stop=['ERROR:' ME.identifier ':' ME.message];break;
 end
end
% A truncated log cannot be called a complete window.
expected=round((window(2)-window(1))/D.H);
if strcmp(stop,'WINDOW_COMPLETE')&&accepted~=expected,stop='WINDOW_NOT_FULLY_COVERED';end
report=struct('rows',struct2table(rows),'details',{details},'initialMember',A.membership, ...
 'acceptedHolds',accepted,'expectedHolds',expected,'admittedObjects',admissions,'stopReason',stop, ...
 'completed',strcmp(stop,'WINDOW_COMPLETE'),'onlineApplied',false,'globalRobustCBFCertified',false, ...
 'scope','Conditional replay of one actual-input chain; independent validity of error/parameter/sensing/delay bounds not established.');
fprintf('[CBF ROBUST CHAIN] accepted=%d/%d admissions=%d stop=%s\n',accepted,expected,admissions,stop);
if ~isempty(rows),disp(report.rows(max(1,height(report.rows)-4):end,:));end
end

function rr=chainEntry(R,k)
if iscell(R),rr=R{k};else,rr=R(k);end
end

function [keys,O]=chainScene(C)
% The logged current context is used only to read admitted observed
% geometry, never to replace the proof state of an already started chain.
keys=C.observedKeys(:);G=C.C.angularCertificate;
if G.active&&G.hasPrefix,O=G.obstacleCertificate.O(:);else,O=struct([]);end
assert(numel(keys)==numel(O),'Observed keys and ellipsoids differ.');
assert(numel(unique(keys))==numel(keys),'Duplicate observed key.');
end


function [lower,ok]=projectInformationBall(Nold,prior,center,radius,Nnew)
% Exact lower projection on each ball/single-halfspace intersection in
% real arithmetic. Maximum across valid individual bounds is valid for
% the intersection of ALL constraints, with no solver and no new state.
center=center(:);prior=prior(:);
assert(size(Nold,1)==3&&size(Nnew,1)==3&&numel(prior)==size(Nold,2));
assert(isscalar(radius)&&isfinite(radius)&&radius>=0);
assert(all(abs(vecnorm(Nold,2,1)-1)<1e-10)&&all(abs(vecnorm(Nnew,2,1)-1)<1e-10));
lower=Nnew'*center-radius;d=prior-Nold'*center;
ok=all(isfinite(d))&&all(d<=radius);
if ~ok||radius==0,return;end
for j=1:numel(d)
 if d(j)<=-radius,continue;end
 a=max(-1,min(1,Nnew'*Nold(:,j)));
 active=d(j)>-radius*a;
 b=sqrt(max(0,1-a.^2));
 ell=Nnew'*center+a*d(j)-b*sqrt(max(0,radius^2-d(j)^2));
 lower(active)=max(lower(active),ell(active));
end
end

function out=projectionSelftest()
oldRng=rng;clean=onCleanup(@()rng(oldRng));rng(1412,'twister'); %#ok<NASGU>
[ell,ok]=projectInformationBall([1;0;0],.8,zeros(3,1),1,[0;1;0]);
assert(ok&&abs(ell+.6)<1e-12);
[~,ok]=projectInformationBall([1;0;0],1.01,zeros(3,1),1,[0;1;0]);assert(~ok);
[ell,ok]=projectInformationBall([1;0;0],.8,zeros(3,1),1,[1;0;0]);assert(ok&&abs(ell-.8)<1e-12);
improved=0;minSlack=Inf;cases=1000;
for k=1:cases
 N=randn(3,5);N=N./vecnorm(N,2,1);M=randn(3,4);M=M./vecnorm(M,2,1);
 c=randn(3,1);r=.001+rand;
 d=randn(3,1);z=c+d/norm(d)*r*rand;
 l=N'*z-r*rand(5,1);
 [v,ok]=projectInformationBall(N,l,c,r,M);assert(ok);
 baseline=M'*c-r;
 assert(all(v>=baseline-1e-12)&&all(v<=M'*z+1e-12));
 minSlack=min(minSlack,min(M'*z-v));improved=improved+nnz(v>baseline+1e-10);
end
out=struct('passed',true,'cases',cases,'directions',4*cases,'improved',improved,'minTrueProjectionSlack',minSlack, ...
 'onlineApplied',false,'roundoffCertified',false,'globalRobustCBFCertified',false);disp(out);
end

function P=prepareRankedStep(D,x,prior)
% Same scalar state normalization, information fusion and member rows once.
assert(D.valid,'CBFJointSD:AngularDesignNotCertified','Angular design is not certified.');
validateattributes(x,{'numeric'},{'vector','numel',19,'finite','real'});x=double(x(:));
Q=unit(x(1:4),4);q=unit(x(14:16),3);qd=cross(x(17:19),q);Qrel=quatprod([D.referenceQuaternion(1);-D.referenceQuaternion(2:4)],Q);if Qrel(1)<0,Qrel=-Qrel;end
qh=D.Rref'*q;dh=D.Rref'*qd;xh=[2*Qrel(2:4);x(5:7);qh(1:2);dh(1:2)];
assert(qh(3)<0,'CBFJointSD:AngularMeasurementChart','Cable direction is outside the supported angular chart.');
witness=[D.proofThrust;D.J.*(D.K*xh)];
[lp,lv]=measuredRows(D,x,q,qd);
if isempty(prior),angularMember=norm(D.U*xh)+D.errP<=D.radius;
else
 assert(isstruct(prior)&&isfield(prior,'signature')&&isequaln(prior.signature,D),'CBFJointSD:AngularInformationChanged','Prior information signature does not match the angular design.');
 validateattributes(prior.lowerPosition,{'numeric'},{'column','numel',numel(lp),'finite','real'});validateattributes(prior.lowerVelocity,{'numeric'},{'column','numel',numel(lv),'finite','real'});
 lp=max(lp,prior.lowerPosition);lv=max(lv,prior.lowerVelocity);angularMember=true; % by prior certified propagation, not by new estimate
end
member=scheduleReserve(D.schedules,lp-D.cap,lv,D.acceleration);membership=angularMember&&all(member>=0);
initial=D.initialGroups;
for j=1:4,initial(j)=min(initial(j),norm(xh(D.group{j}))+D.eg(j));end
P=struct('xh',xh,'witness',witness,'lp',lp,'lv',lv,'member',member,'membership',membership,'initial',initial);
end

function out=evaluateRankedStep(D,P,u)
% Internal only: P originates from prepareRankedStep in this call.
xh=P.xh;witness=P.witness;lp=P.lp;lv=P.lv;member=P.member;membership=P.membership;
validateattributes(u,{'numeric'},{'vector','numel',4,'finite','real'});u=double(u(:));
inputOK=u(1)>0&&u(1)>=D.p.Tmin&&u(1)<=D.p.Tmax&&all(abs(u(2:4))<=D.p.tauMax(:));
% Exact witness has the uniform certificate. Generic candidates must pass
% a separate analytic whole-hold & same-family successor gate, not merely
% an optimizer status or nominal membership test.
W=[];angleEnd=Inf;hold=-Inf(size(D.schedules,1),1);next=hold;info=[];accepted=false;
if membership&&inputOK
 if isequal(u,witness),W=D.witnessHold;angleEnd=D.angularEndpointUpper;ah=D.acceleration;cap=D.cap;
 else
  initial=P.initial;
  [W,angleEnd]=candidateAngular(D,initial,xh,u);
  if W.valid
   ah=accelerationBounds(D,W,u(1));cap=supportBounds(D,W.cableAngle);
  end
 end
 if W.valid&&W.physical&&angleEnd<=D.radius
  if isfield(D,'offlineScheduleMex')&&D.offlineScheduleMex
   [hold,next,lpn,lvn]=CBF_REAL_JOINT_SD_SCHEDULE_KERNEL_MEX(D.schedules,lp,lv,ah,cap,D.H,D.cap,D.acceleration);
  else
   hold=scheduleHold(D.schedules,lp-cap,lv,ah,D.H);lpn=lp+D.H*lv+.5*D.H^2*ah;lvn=lv+D.H*ah;
   next=scheduleReserve(D.schedules,lpn-D.cap,lvn,D.acceleration);
  end
  accepted=all(hold>=0)&&all(next>=0);
  if accepted,info=struct('signature',D,'lowerPosition',lpn,'lowerVelocity',lvn);end
 end
end
out=struct('membership',membership,'membershipRows',member,'witness',witness,'candidateInput',u,'candidateInputBox',inputOK,'candidateAngleEndpointUpper',angleEnd,'holdRows',hold,'successorRows',next,'nextInfo',info, ...
 'conditionalLocalOutputFeedbackRecursiveFeasibility',membership,'conditionalCandidateSafe',accepted,'onlineApplied',false,'roundoffCertified',false,'globalRobustCBFCertified',false);
end

function S=selectRanked(D,x,prior,raw,up,ranker)
% Identical finite candidate set and stable ranking to PREDEPLOY_NEXT.
% Lazy shared evaluation: do not evaluate worse candidates after first safe.
raw=raw(:);up=up(:);
P=prepareRankedStep(D,x,prior);
W=evaluateRankedStep(D,P,P.witness);
S=struct('safe',false,'result',W,'cost',Inf,'evaluations',1);
if ~W.conditionalCandidateSafe,return;end
V=evaluateRankedStep(D,P,raw);S.evaluations=2;
if V.conditionalCandidateSafe,S.safe=true;S.result=V;S.cost=0;return;end
lo=[D.p.Tmin;-D.p.tauMax(:)];hi=[D.p.Tmax;D.p.tauMax(:)];clipped=min(hi,max(lo,raw));
U=[W.witness,up,clipped+(W.witness-clipped)*(1:15)/16,clipped];
costs=ranker(U,clipped,lo,hi);
assert(isrow(costs)&&numel(costs)==size(U,2)&&all(isfinite(costs)),'Nonfinite objective');
[~,order]=sort(costs,'ascend');S.safe=true;S.cost=costs(1);S.result=W;
for j=order(:).'
 if j==1,break;end
 q=evaluateRankedStep(D,P,U(:,j));S.evaluations=S.evaluations+1;
 if q.conditionalCandidateSafe,S.result=q;S.cost=costs(j);break;end
end
end


function F=expandFamily(D,x,prior,factors)
% Offline proposal bank. Same chart, physical parameters, mass and error
% bounds, and all old planes. A different proof thrust changes the metric:
% require ellipsoid inclusion and the entire joint witness gate. Select ONCE
% at branch initialization, not by online switching or future route.
assert(D.valid&&isstruct(prior)&&isequaln(prior.signature,D));
W=step(D,x,prior);assert(W.conditionalCandidateSafe,'Old family not certified');
validateattributes(factors,{'numeric'},{'vector','finite','real','>=',1});
C=struct('C',struct('p',D.p,'H',D.H,'parts',D.parts, ...
 'angularCertificate',struct('active',false),'terminalJumpBounds',[0;0]));
F=struct('design',D,'prior',prior,'factor',1,'trials',[],'onlineApplied',false,'globalRobustCBFCertified',false);
rows=struct([]);
for T=unique(D.proofThrust+(D.p.Tmax-D.proofThrust)*[0 .25 .5 .75 1])
 if T==D.proofThrust,B=D;else,B=design(C,D.massInterval,T,D.referenceQuaternion,D.errorBounds,D.radius);end
 B.planes=D.planes;B.schedules=D.schedules;
 for factor=sort(unique(factors(:).'))
  E=resizeDesign(B,D.radius*factor);
  inclusion=norm(E.U/D.U,2)*D.radius;included=inclusion<=E.radius;
  accepted=false;minMember=NaN;minHold=NaN;minNext=NaN;
  if included&&E.valid
   P=prior;P.signature=E; % same position/velocity projections and coordinates
   A=step(E,x,P);minMember=min(A.membershipRows);minHold=min(A.holdRows);minNext=min(A.successorRows);
   accepted=A.conditionalCandidateSafe;
   if accepted&&E.radius>F.design.radius,F.design=E;F.prior=P;F.factor=factor;end
  end
  rows=[rows;struct('proofThrust',T,'factor',factor,'radius',E.radius,'rho',E.rho,'angularMargin',E.angularMargin, ...
   'designValid',E.valid,'oldAngularIncluded',included,'inclusionUpper',inclusion,'member',minMember, ...
   'hold',minHold,'successor',minNext,'accepted',accepted)]; %#ok<AGROW>
 end
end
F.trials=struct2table(rows);
end

function E=resizeDesign(E,r)
% Same algebra as design, with metric/gain fixed for this proof thrust.
% All radius-dependent bounds must be recomputed; never reuse old slack.
E.radius=r;
for j=1:4,E.initialGroups(j)=r*norm(E.Ui(E.group{j},:),2);end
E.torqueEnvelope=vecnorm(diag(E.J)*E.K*E.Ui,2,2)*r+E.errorTorque;
E.accEnvelope=norm(E.K*E.Ui,2)*r+E.errFeedback;
W=holdBounds(E,E.initialGroups,E.accEnvelope,E.proofThrust);
if isfield(E,'feedbackEnvelope')
 V=feedbackHold(E);
 if V.valid&&(~W.valid||all(V.groups<=W.groups)),W=V;end
end
if W.valid&&isfield(E,'groupIntegral'),W.remainder=min(W.remainder,groupRemainder(E,W));end
E.witnessHold=W;E.angularEndpointUpper=Inf;E.angularMargin=-Inf;E.cap=[];E.acceleration=[];
E.valid=false;E.reason='ANGULAR_ENVELOPE_NOT_CERTIFIED';
if ~W.valid,return;end
E.angularEndpointUpper=E.rho*r+E.errEndpoint+W.remainder;E.angularMargin=r-E.angularEndpointUpper;
E.cap=supportBounds(E,W.cableAngle);E.acceleration=accelerationBounds(E,W,E.proofThrust);
E.valid=E.rho<1&&E.angularMargin>0&&all(E.torqueEnvelope<=E.p.tauMax(:))&&W.physical&&all(E.acceleration(E.schedules(:,1))>=0)&&chartErrorOK(E);
if E.valid,E.reason='CONDITIONAL_LOCAL_OUTPUT_FEEDBACK_TERMINAL';else,E.reason='DESIGN_INEQUALITY_NOT_SATISFIED';end
E.roundoffCertified=false;E.onlineApplied=false;
end

function report=rankedRegression(D,x,prior,raw,up)
P=prepareRankedStep(D,x,prior);
lo=[D.p.Tmin;-D.p.tauMax(:)];hi=[D.p.Tmax;D.p.tauMax(:)];
clipped=min(hi,max(lo,raw(:)));w=P.witness;
U=[w,raw(:),up(:),clipped+(w-clipped)*(0:16)/16,lo,hi,zeros(4,1)];
same=false(1,size(U,2));safe=same;
for k=1:size(U,2)
 a=step(D,x,prior,U(:,k));b=evaluateRankedStep(D,P,U(:,k));
 same(k)=isequaln(a,b);safe(k)=a.conditionalCandidateSafe;
end
report=struct('candidates',size(U,2),'same',nnz(same),'safe',nnz(safe),'passed',all(same));
assert(report.passed,'CBFJointSD:RankedGateParity','Scalar/shared gate mismatch');
end

function F=guardFamily(D,x,prior,delta,angularGuard)
% Exact-arithmetic geometric tightening, NOT a roundoff error bound.
% Do not edit prior lower bounds. Re-certify the stricter family once.
validateattributes(delta,{'numeric'},{'scalar','real','finite','nonnegative'});
validateattributes(angularGuard,{'numeric'},{'scalar','real','finite','nonnegative'});
assert(D.valid&&isstruct(prior)&&isequaln(prior.signature,D));
E=D;E.clearanceGuard=delta;E.candidateAngularGuard=angularGuard;
E.cap=supportBounds(E,E.witnessHold.cableAngle);
P=prior;P.signature=E;
W=step(E,x,P);
F=struct('accepted',W.conditionalCandidateSafe&&E.angularMargin>=angularGuard, ...
 'design',E,'prior',P,'witness',W,'roundoffCertified',false);
end

function S=selectRefined(D,x,prior,raw,up,ranker,backend)
if nargin<7,backend=0;end
% Single deterministic finite search, with a certified incumbent at all times.
% Original family plus at most 8 strict-cost-improving proposals.
% No inference that feasible sets are convex, no untested interpolation applied.
% A guarded design retains its uniform witness margin; every applied candidate
% must pass the same tightened hold/successor gates.
raw=raw(:);up=up(:);
P=prepareRankedStep(D,x,prior);W=evaluateRankedStep(D,P,P.witness);
S=struct('safe',false,'result',W,'cost',Inf,'evaluations',1, ...
 'baseCost',Inf,'baseInput',W.candidateInput,'extraEvaluations',0);
if ~eligibleRefined(D,W),return;end
V=evaluateRankedStep(D,P,raw);S.evaluations=2;
if eligibleRefined(D,V)
 S.safe=true;S.result=V;S.cost=0;S.baseCost=0;S.baseInput=raw;return;
end
lo=[D.p.Tmin;-D.p.tauMax(:)];hi=[D.p.Tmax;D.p.tauMax(:)];clipped=min(hi,max(lo,raw));
U=[W.witness,up,clipped+(W.witness-clipped)*(1:15)/16,clipped];
costs=ranker(U,clipped,lo,hi);
assert(isrow(costs)&&numel(costs)==size(U,2)&&all(isfinite(costs)),'Nonfinite objective');
[~,order]=sort(costs,'ascend');S.safe=true;S.cost=costs(1);S.result=W;
prefix=order(1:find(order==1,1)-1);
[q,j,n]=choosePrefix(D,P,U,prefix,backend);
S.evaluations=S.evaluations+n;
if j>0,S.result=q;S.cost=costs(j);end
S.baseCost=S.cost;S.baseInput=S.result.candidateInput;
% 3 finer points toward clipped raw, 4 independent half-coordinate changes,
% and a point toward the previous input. No line-search monotonicity premise.
b=S.baseInput;V=[b+(clipped-b)*[.125 .25 .5],repmat(b,1,4),.5*(b+up)];
for j=1:4,V(j,3+j)=.5*(b(j)+clipped(j));end
V=min(hi,max(lo,V));cv=ranker(V,clipped,lo,hi);
assert(isrow(cv)&&numel(cv)==8&&all(isfinite(cv)),'Nonfinite refinement objective');
[~,order]=sort(cv,'ascend');
prefix=order(cv(order)<S.cost);
[q,j,n]=choosePrefix(D,P,V,prefix,backend);
S.evaluations=S.evaluations+n;S.extraEvaluations=S.extraEvaluations+n;
if j>0,S.result=q;S.cost=cv(j);end
end

function ok=eligibleRefined(D,V)
ok=V.conditionalCandidateSafe;
if isfield(D,'candidateAngularGuard')
 ok=ok&&D.radius-V.candidateAngleEndpointUpper>=D.candidateAngularGuard;
end
end


function [W,angleEnd]=candidateAngular(D,initial,xh,u)
% For T<=Tstar, |A(T)|<=|A(Tstar)| entrywise. The existing nonnegative
% integral M majorizes the matched linearization's integral remainder.
% No frozen-thrust assumption beyond this actual ZOH hold.
a=u(2:4)./D.J;
W=holdBounds(D,initial,norm(a),u(1));angleEnd=Inf;
if ~W.valid,return;end
angleEnd=norm(D.U*(D.F*xh+D.G*a))+D.errFreeEndpoint+W.remainder;
if ~isfield(D,'candidateMatchedThrust')||~D.candidateMatchedThrust||u(1)>D.proofThrust,return;end
% Already accepted angular candidates need no extra computation.
guard=0;if isfield(D,'candidateAngularGuard'),guard=D.candidateAngularGuard;end
if D.radius-angleEnd>=guard,return;end
[F,G]=matchedMap(u(1)/D.mu,D.H);
e=0;
for j=1:4,e=e+norm(D.U*F(:,D.group{j}),2)*D.eg(j);end
rem=matchedRemainder(D,W,u(1));
bound=norm(D.U*(F*xh+G*a))+e+rem;
% Keep the original bound if it is already tighter. The physical
% bootstrap is identical; neither additional integration nor bisection.
if bound<angleEnd,W.remainder=rem;angleEnd=bound;end
end

function rem=matchedRemainder(D,W,T)
% Same nonlinear remainder, with only the thrust-linearization mismatch
% removed. The certified bootstrap groups already computed are reused.
h=W.groups;t=h(1);w=h(2);c=h(3);d=h(4);
s=sqrt(1-t^2/4);qChord=2*sin(asin(c)/2);qd2=d^2/(1-c^2);
Ta=T/D.mu;
n=[(1-s+.5*t)*w;D.gyro*w^2;0;qd2*c+Ta*((1-s)*t+.5*t^2+.5*c*(qChord+t)^2)];
nb=[repmat(n(1),3,1);repmat(n(2),3,1);zeros(2,1);repmat(n(4),2,1)];
rem=norm(abs(D.U)*D.M*nb);
end

function [F,G]=matchedMap(k,H)
% Exact linear ZOH from y=c+C*t, y''=-k*y+C*a, t''=a.
C=[0 1 0;-1 0 0];w=sqrt(k);s=sin(w*H)/w;c=cos(w*H);
d=2*sin(w*H/2)^2/k;cm=-k*d;
F=eye(10);G=zeros(10,3);F(1:3,4:6)=H*eye(3);
G(1:3,:)=.5*H^2*eye(3);G(4:6,:)=H*eye(3);
F(7:8,:)=0;F(9:10,:)=0;
F(7:8,1:3)=cm*C;F(7:8,4:6)=(s-H)*C;
F(7:8,7:8)=c*eye(2);F(7:8,9:10)=s*eye(2);
F(9:10,1:3)=-k*s*C;F(9:10,4:6)=cm*C;
F(9:10,7:8)=-k*s*eye(2);F(9:10,9:10)=c*eye(2);
G(7:8,:)=(d-.5*H^2)*C;G(9:10,:)=(s-H)*C;
end

function R=matchedMapSelftest()
% Deterministic independent expm reference. Not an interval proof.
kval=logspace(-3,3,101);err=0;minMajor=Inf;
for k=kval
 [F,G]=matchedMap(k,.025);
 A=zeros(10);A(1:3,4:6)=eye(3);A(7:8,9:10)=eye(2);
 A(9:10,1:3)=-k*[0 1 0;-1 0 0];A(9:10,7:8)=-k*eye(2);
 B=zeros(10,3);B(4:6,:)=eye(3);Z=expm(.025*[A,B;zeros(3,13)]);
 err=max(err,max(abs([F,G]-Z(1:10,:)),[],'all'));
 M=expm(.025*[abs(A),eye(10);zeros(10,20)]);
 A(9:10,:)=2*A(9:10,:);
 N=expm(.025*[abs(A),eye(10);zeros(10,20)]);
 minMajor=min(minMajor,min(N(1:10,11:20)-M(1:10,11:20),[],'all'));
end
R=struct('cases',numel(kval),'maxMapError',err,'minIntegralMajorantGap',minMajor,'passed',err<1e-12&&minMajor>=-1e-14);
assert(R.passed,'CBFJointSD:MatchedMapParity','Matched ZOH map parity test failed.');
end

function R=matchedFamily(D,x,prior)
assert(isequaln(prior.signature,D));
E=D;E.candidateMatchedThrust=true;P=prior;P.signature=E;
W=step(E,x,P);
R=struct('design',E,'prior',P,'accepted',eligibleRefined(E,W));
end

function bank=transitionBank(D)
% Parameter-only angular bank; no flight state or scene. Same chart and
% reference point. Copy every CURRENT plane at the transaction, not here.
C=struct('C',struct('p',D.p,'H',D.H,'parts',D.parts, ...
 'angularCertificate',struct('active',false),'terminalJumpBounds',[0;0]));
bank={};
hover=(D.p.m+D.massInterval(2))*D.p.g;
for T=unique([max(D.p.Tmin,1.03*hover),max(D.p.Tmin,1.15*hover),max(D.p.Tmin,1.30*hover),D.proofThrust])
 if T>D.proofThrust||T>D.p.Tmax,continue;end
 B=design(C,D.massInterval,T,D.referenceQuaternion,D.errorBounds,D.radius);
 best=[];
 for fac=[.5 1 2 4]
  E=resizeDesign(B,fac*D.radius);
  if E.valid
   E.candidateMatchedThrust=true;
   if isfield(D,'clearanceGuard'),E.clearanceGuard=D.clearanceGuard;end
   if isfield(D,'candidateAngularGuard'),E.candidateAngularGuard=D.candidateAngularGuard;end
   if isempty(best)||E.radius>best.radius,best=E;end
  end
 end
 if ~isempty(best),bank{end+1}=best;end %#ok<AGROW>
end
end

function [E,P,ok,why]=transitionCurrent(D,x,prior,B)
% Re-certify angular state from a bounded measurement OR old inclusion;
% never mark new angular membership true merely by replacing signature.
E=B;P=prior;ok=false;why='DESIGN_INVALID';
if isPart(E)~=isPart(D),why='COORDINATE_MISMATCH';return;end
if ~isequal(E.referenceQuaternion,D.referenceQuaternion)
 E=changeChart(E,D.referenceQuaternion);
end
if isfield(D,'offlineScheduleMex'),E.offlineScheduleMex=D.offlineScheduleMex;end
E.planes=D.planes;E.schedules=D.schedules;
E=resizeDesign(E,E.radius);
if ~E.valid,return;end
assert(isequal(E.referenceQuaternion,D.referenceQuaternion)&& ...
 isequal(E.errorBounds,D.errorBounds)&&isequal(E.massInterval,D.massInterval)&& ...
 isequal(E.p,D.p)&&E.referenceOffset==D.referenceOffset&&E.H==D.H);
if isfield(D,'candidateAngularGuard')&&E.angularMargin<D.candidateAngularGuard
 why='ANGULAR_WITNESS_GUARD';return;
end
Q=unit(x(1:4),4);q=unit(x(14:16),3);
rel=quatprod([E.referenceQuaternion(1);-E.referenceQuaternion(2:4)],Q);
if rel(1)<0,rel=-rel;end
qh=E.Rref'*q;dh=E.Rref'*cross(x(17:19),q);
xh=[2*rel(2:4);x(5:7);qh(1:2);dh(1:2)];
incl=norm(E.U/D.U,2)*D.radius<=E.radius;
meas=qh(3)<0&&norm(E.U*xh)+E.errP<=E.radius;
if ~(incl||meas),why='ANGULAR_TRANSFER_REJECTED';return;end
P.signature=E; % same projection coordinates, same old bounds and all planes
W=step(E,x,P);
ok=eligibleRefined(E,W);why='JOINT_WITNESS_REJECTED';
if ok,why='CERTIFIED_CURRENT_TRANSFER';end
end


function S=selectTransition(D,x,prior,raw,up,ranker,bank,tryBank,O,geo,tryPlanes)
% At most one alternate family selector and one plane selector per scheduled
% transaction. Incumbent is retained if either proposal fails.
S=selectRefined(D,x,prior,raw,up,ranker);
S.design=D;S.prior=prior;S.switched=false;S.transferReason='NOT_REQUESTED';
S.transferAttempts=0;S.transferEvaluations=0;S.planeSwitched=false;
S.planeReason='NOT_REQUESTED';
if ~tryBank||~S.safe||isequal(S.result.candidateInput,raw(:)),return;end
for j=1:numel(bank)
 B=bank{j};
 if B.proofThrust>=D.proofThrust,continue;end
 S.transferAttempts=S.transferAttempts+1;
 [E,P,ok,why]=transitionCurrent(D,x,prior,B);S.transferReason=why;
 if ~ok,continue;end
 alt=selectRefined(E,x,P,raw,up,ranker);
 S.transferEvaluations=alt.evaluations;
 if alt.safe&&alt.cost<S.cost
  S=adoptTransfer(S,alt,E,P);S.transferReason='CERTIFIED_COST_IMPROVEMENT';
 else
  S.transferReason='NO_STRICT_COST_IMPROVEMENT';
 end
 break;
end
if ~tryPlanes||isempty(O)||isequal(S.result.candidateInput,raw(:)),return;end
[E,P,ok,why]=replaneCurrent(S.design,x,S.prior,O,geo);S.planeReason=why;
if ~ok,return;end
alt=selectRefined(E,x,P,raw,up,ranker);
S.transferEvaluations=S.transferEvaluations+alt.evaluations;
if alt.safe&&alt.cost<S.cost
 S=adoptTransfer(S,alt,E,P);S.planeSwitched=true;
 S.planeReason='CERTIFIED_PLANE_COST_IMPROVEMENT';
else
 S.planeReason='NO_STRICT_COST_IMPROVEMENT';
end
end

function S=adoptTransfer(S,alt,E,P)
% Preserve original-family incumbent cost for the final objective audit.
S.result=alt.result;S.cost=alt.cost;S.evaluations=S.evaluations+alt.evaluations;
S.extraEvaluations=S.extraEvaluations+alt.extraEvaluations;
S.design=E;S.prior=P;S.switched=true;
end

function [E,P,ok,why]=replaneCurrent(D,x,prior,O,geo,compact)
if nargin<6,compact=false;end
% Complete replacement proposal for all currently known obstacles.
% Ground rows unchanged. All old projections retained until commit, even
% if a schedule stops using them. No obstacle is deleted or declared passed.
E=D;P=prior;ok=false;why='REPLANE_NOT_CERTIFIED';
assert(size(D.schedules,1)==3+3*numel(O)&&numel(geo)==numel(O));
C=planeContext(D);q=unit(x(14:16),3);
for j=1:numel(O)
 for k=1:3
  g=D.parts(k);n=closestPlaneNormal(x(8:10)-g.s*q-O(j).p(:),O(j).Q);
  if isempty(n),why='NO_EXTERIOR_PLANE';return;end
  so=sqrt(n'*O(j).Q*n);sp=sqrt(g.base(1,1)+g.d*(n'*q)^2);
  W=struct('O',O(j),'n',n,'ss',repmat(so/(so+sp),3,1),'geo',geo(j));
  W=brakingSectionPlane(D,C,k,W,x);
  E.planes(end+1)=makePlane(C,k,W);
  idx=numel(E.planes);E.schedules(3+3*(j-1)+k,:)=[idx,idx];
 end
end
E.cap=supportBounds(E,E.witnessHold.cableAngle);
E.acceleration=accelerationBounds(E,E.witnessHold,E.proofThrust);
E.valid=D.valid&&all(E.acceleration(E.schedules(:,1))>=0);
if ~E.valid,why='NEW_ACCELERATION_NOT_CERTIFIED';return;end
Nold=reshape([D.planes.n],3,[]);
Nnew=reshape([E.planes(numel(D.planes)+1:end).n],3,[]);
[lp,lv,okp,okv]=projectRows(D,E,prior,x);
if ~okp||~okv,why='INFORMATION_INCONSISTENT';return;end
P.signature=E;P.lowerPosition=[prior.lowerPosition;lp];P.lowerVelocity=[prior.lowerVelocity;lv];
if compact
 % Project using ALL old information before discarding inactive rows. The
 % weaker retained information is re-certified, not assumed equivalent.
 keep=unique(E.schedules(:));map=zeros(numel(E.planes),1);map(keep)=1:numel(keep);
 E.planes=E.planes(keep);E.schedules=reshape(map(E.schedules),size(E.schedules));
 E.cap=E.cap(keep);E.acceleration=E.acceleration(keep);
 P.lowerPosition=P.lowerPosition(keep);P.lowerVelocity=P.lowerVelocity(keep);P.signature=E;
end
W=step(E,x,P);ok=eligibleRefined(E,W);
if ok,why='CERTIFIED_REPLANE_TRANSACTION';end
end

function R=thrustAudit(D,x,prior,raw,up)
% Actual estimate/committed prior, never true state. Compare same candidate
% inputs with old and matched gates; identify rejected rows.
P=prepareRankedStep(D,x,prior);E=D;E.candidateMatchedThrust=true;
lo=[D.p.Tmin;-D.p.tauMax(:)];hi=[D.p.Tmax;D.p.tauMax(:)];
a=min(hi,max(lo,raw(:)));T=unique([linspace(max(lo(1),1e-6),hi(1),25),a(1),D.proofThrust,up(1)]);
rows=struct([]);
for torque=[a(2:4),zeros(3,1),P.witness(2:4),up(2:4)]
 for t=T
  u=[t;torque];v=evaluateRankedStep(D,P,u);w=evaluateRankedStep(E,P,u);
  [hm,hirow]=min(w.holdRows);[nm,nirow]=min(w.successorRows);
  rows=[rows;struct('T',t,'tauX',torque(1),'tauY',torque(2),'tauZ',torque(3), ...
   'oldSafe',eligibleRefined(D,v),'matchedSafe',eligibleRefined(E,w), ...
   'oldAngularSlack',D.radius-v.candidateAngleEndpointUpper,'matchedAngularSlack',E.radius-w.candidateAngleEndpointUpper, ...
   'member',min(w.membershipRows),'hold',hm,'holdRow',hirow,'next',nm,'nextRow',nirow,'inputBox',w.candidateInputBox)]; %#ok<AGROW>
 end
end
R=struct2table(rows);
end

function S=selectReturn(D,x,prior,raw,up,ranker,bank,O,geo,guideInput,backend)
if nargin<11,backend=0;end
% OFFLINE event-based transaction. Original reference is the common ranking
% target for all proposals. No future route, truth, wall-clock or periodic gate.
S=selectRefined(D,x,prior,raw,up,ranker,backend);
S.design=D;S.prior=prior;S.switched=false;S.planeSwitched=false;
S.transferReason='NOMINAL_CERTIFIED';S.planeReason='NOT_NEEDED';
S.transferAttempts=0;S.transferEvaluations=0;S.guideAccepted=false;
S.guideReason='NOT_PROPOSED';S.totalCandidateEvaluations=S.evaluations;
if ~S.safe,return;end
if isequal(S.result.candidateInput,raw(:)),return;end
% One alternate-family solve at most. Test current membership and witness
% first. Use current rows, not precomputed obstacle geometry.
for j=1:numel(bank)
 B=bank{j};if B.proofThrust>=D.proofThrust,continue;end
 S.transferAttempts=S.transferAttempts+1;
 [E,P,ok,why]=transitionCurrent(D,x,prior,B);S.transferReason=why;
 if ~ok,continue;end
 alt=selectRefined(E,x,P,raw,up,ranker,backend);
 S.transferEvaluations=S.transferEvaluations+alt.evaluations;
 S.totalCandidateEvaluations=S.totalCandidateEvaluations+alt.evaluations;
 if alt.safe&&alt.cost<S.cost
  S=adoptTransfer(S,alt,E,P);S.transferReason='CERTIFIED_COST_IMPROVEMENT';
 else
  S.transferReason='NO_STRICT_COST_IMPROVEMENT';
 end
 break;
end
if ~isempty(O)&&~isequal(S.result.candidateInput,raw(:))
 [E,P,ok,why]=replaneCurrent(S.design,x,S.prior,O,geo,true);S.planeReason=why;
 if ok
  alt=selectRefined(E,x,P,raw,up,ranker,backend);
  S.transferEvaluations=S.transferEvaluations+alt.evaluations;
 S.totalCandidateEvaluations=S.totalCandidateEvaluations+alt.evaluations;
  if alt.safe&&alt.cost<S.cost
   S=adoptTransfer(S,alt,E,P);S.planeSwitched=true;S.planeReason='CERTIFIED_PLANE_COST_IMPROVEMENT';
  else
   S.planeReason='NO_STRICT_COST_IMPROVEMENT';
  end
 end
end
S=appendReturnGuide(S,x,raw,ranker,guideInput,backend);
end

function S=appendReturnGuide(S,x,raw,ranker,guideInput,backend)
if nargin<6,backend=0;end
% Same-cycle certified incumbent only; caller keeps it if guide is rejected.
% The ranker must be the same base-reference objective used by selectReturn.
% Do not expose this action to the online controller without a lifecycle gate.
if ~S.safe||isequal(S.result.candidateInput,raw(:))||isempty(guideInput),return;end
% A repaired reference is only a proposal: never replace the base objective.
% No claim of closed-loop performance monotonicity from one-step cost.
E=S.design;P=prepareRankedStep(E,x,S.prior);
lo=[E.p.Tmin;-E.p.tauMax(:)];hi=[E.p.Tmax;E.p.tauMax(:)];
clipped=min(hi,max(lo,raw(:)));g=guideInput(:);
if numel(g)~=4||any(~isfinite(g))
 S.guideReason='GUIDE_INPUT_INVALID';return;
end
% A clipped proposal and three intermediate candidates are only search
% points. No convexity or safety of the segment is assumed.
g=min(hi,max(lo,g));b=S.result.candidateInput;
U=[g,b+(g-b)*[.25 .5 .75]];cost=ranker(U,clipped,lo,hi);
assert(isrow(cost)&&numel(cost)==4&&all(isfinite(cost)),'Nonfinite guide objective');
[~,order]=sort(cost,'ascend');S.guideReason='NO_STRICT_BASE_COST_IMPROVEMENT';
prefix=order(cost(order)<S.cost);
[v,k,n]=choosePrefix(E,P,U,prefix,backend);
S.evaluations=S.evaluations+n;S.totalCandidateEvaluations=S.totalCandidateEvaluations+n;
if n>0,S.guideReason='GUIDE_INPUT_NOT_CERTIFIED';end
if k>0,S.result=v;S.cost=cost(k);S.guideAccepted=true;S.guideReason='CERTIFIED_BASE_COST_IMPROVEMENT';end
end

function [q,j,n]=choosePrefix(D,P,U,order,backend)
q=[];j=0;n=0;
if isempty(order),return;end
% One packed call for the ordered prefix, with first-safe early exit.
% Bound dimensions for the compiled trial; larger scenes use old scalar path.
if backend>0&&numel(order)>=3&&numel(D.planes)<=96&&size(D.schedules,1)<=48&&numel(order)<=32
 [B,Z]=packBatch(D,P);
 if backend==2
  ok=CBF_REAL_JOINT_SD_BATCH_KERNEL_MEX(B,Z,U(:,order),true);
 else
  ok=CBF_REAL_JOINT_SD_BATCH_KERNEL(B,Z,U(:,order),true);
 end
 k=find(ok,1);n=numel(order);
 if ~isempty(k)
  j=order(k);n=k;q=evaluateRankedStep(D,P,U(:,j));
  assert(eligibleRefined(D,q),'CBFBatch:FalsePositive','Batch proposal failed the authoritative scalar gate.');
 end
 return;
end
for k=order(:).'
 v=evaluateRankedStep(D,P,U(:,k));n=n+1;
 if eligibleRefined(D,v),q=v;j=k;return;end
end
end

function [B,Z]=packBatch(D,P)
B=struct('p',struct('Tmin',D.p.Tmin,'Tmax',D.p.Tmax,'tauMax',D.p.tauMax(:),'bodyDeg',D.p.bodyDeg,'cableDeg',D.p.cableDeg,'g',D.p.g), ...
 'H',D.H,'proofThrust',D.proofThrust,'mu',D.mu,'Ta',D.Ta,'gyro',D.gyro,'U',D.U,'M',D.M,'F',D.F,'G',D.G,'J',D.J,'eg',D.eg,'beta',D.beta,'bref',D.bref,'eta',D.eta(:),'referenceOffset',D.referenceOffset,'radius',D.radius,'errFreeEndpoint',D.errFreeEndpoint, ...
 'angularEndpointUpper',D.angularEndpointUpper,'witnessHold',D.witnessHold,'planes',zeros(9,numel(D.planes)),'schedules',D.schedules,'cap',D.cap,'acceleration',D.acceleration,'candidateAngularGuard',0,'clearanceGuard',0,'candidateMatchedThrust',false);
if isfield(D,'candidateAngularGuard'),B.candidateAngularGuard=D.candidateAngularGuard;end
if isfield(D,'clearanceGuard'),B.clearanceGuard=D.clearanceGuard;end
if isfield(D,'candidateMatchedThrust'),B.candidateMatchedThrust=D.candidateMatchedThrust;end
for j=1:numel(D.planes)
 a=D.planes(j);B.planes(:,j)=[a.n;a.offset;a.s;a.base;a.d;a.factor;planeOffset(D,j)];
end
Z=struct('xh',P.xh,'witness',P.witness,'lp',P.lp,'lv',P.lv,'membership',P.membership,'initial',P.initial);
end

function R=batchAudit(D,x,prior,U,backend)
P=prepareRankedStep(D,x,prior);[B,Z]=packBatch(D,P);U=[P.witness,U];
if backend==2
 [ok,a,h,n]=CBF_REAL_JOINT_SD_BATCH_KERNEL_MEX(B,Z,U,false);
else
 [ok,a,h,n]=CBF_REAL_JOINT_SD_BATCH_KERNEL(B,Z,U,false);
end
same=true;exact=true;err=0;
for j=1:size(U,2)
 q=evaluateRankedStep(D,P,U(:,j));same=same&&(ok(j)==eligibleRefined(D,q));
 v=[q.candidateAngleEndpointUpper;q.holdRows;q.successorRows];w=[a(j);h(:,j);n(:,j)];
 exact=exact&&isequaln(v,w);same=same&&isequal(isfinite(v),isfinite(w))&&isequal(v(~isfinite(v)),w(~isfinite(w)))&&isequal(v>=0,w>=0);
 ix=isfinite(v)&isfinite(w);if any(ix),err=max(err,max(abs(v(ix)-w(ix))./max(1,abs(v(ix)))));end
end
R=struct('same',same,'exact',exact,'maxRelativeError',err,'candidates',size(U,2),'safe',nnz(ok));
end

function R=batchFixture()
% Synthetic generic fixture independent of flight trajectory and obstacles.
p=struct('Tmin',0,'Tmax',20,'tauMax',[1;1;1],'bodyDeg',40,'cableDeg',60,'g',9.81);
W=struct('valid',true,'groups',zeros(4,1),'bodyAngle',0,'cableAngle',0,'qAcceleration',0,'remainder',0,'physical',true);
B=struct('p',p,'H',.025,'proofThrust',12,'mu',1.6,'Ta',7.5,'gyro',1,'U',eye(10),'M',.025*eye(10),'F',eye(10),'G',zeros(10,3),'J',[.02;.03;.05],'eg',1e-5*ones(4,1),'beta',0,'bref',[0;0;1],'eta',[1;1.1],'referenceOffset',1.7,'radius',.01,'errFreeEndpoint',1e-4,'angularEndpointUpper',.001,'witnessHold',W,'planes',repmat([0;0;1;0;0;.01;0;1;1.7],1,3),'schedules',[1 1;2 2;3 3],'cap',.101*ones(3,1),'acceleration',2*ones(3,1),'candidateAngularGuard',1e-7,'clearanceGuard',1e-4,'candidateMatchedThrust',true);
Z=struct('xh',zeros(10,1),'witness',[12;0;0;0],'lp',ones(3,1),'lv',zeros(3,1),'membership',true,'initial',1e-5*ones(4,1));
R={B,Z,[12 8 10;zeros(3,3)]};
end

function R=arithmeticAudit(D,x,prior,u)
% Partial numerical certificate: supplied binary64 angular and geometry
% bounds are treated as exact constants. Not an end-to-end interval proof.
P=prepareRankedStep(D,x,prior);u=u(:);
if isequal(u,P.witness),ah=D.acceleration;cap=D.cap;
else
 [W,~]=candidateAngular(D,P.initial,P.xh,u);
 assert(W.valid&&W.physical,'CBFInterval:InvalidHold','Cannot audit an invalid hold.');
 ah=accelerationBounds(D,W,u(1));cap=supportBounds(D,W.cableAngle);
end
R=CBF_REAL_JOINT_SD_TRANSLATION_INTERVAL(P.lp,P.lv,ah,cap,D.H,D.cap,D.acceleration,D.schedules);
end


function R=shadowBank(context,m,e)
% Parameter-only upright chart. Discard nominal scene, thrust and reference.
% Finite family search is an initialization proposal, not a coverage theorem.
C=context.C;C.angularCertificate=struct('active',false);
base=struct('C',C);p=C.p;hover=(p.m+max(m))*p.g;
Ts=unique(min(p.Tmax,max(p.Tmin,hover*[1.03 1.15 1.30 1.6 2])));
bank={};rows=zeros(0,4);
for T=Ts(:).'
 if T<=0,continue;end
 E=design(base,m,T,[1;0;0;0],e,.001);
 if ~(E.rho<1),continue;end
 r0=max(1e-6,2*E.errEndpoint/(1-E.rho));best=[];
 for r=unique([r0*[.5 1 2 4 8 16 32],.001 .002 .004 .008 .016 .032])
  B=E;B.clearanceGuard=1e-4;B.candidateAngularGuard=1e-7;B.candidateMatchedThrust=true;
  B=resizeDesign(B,r);
  ok=B.valid&&B.angularMargin>=B.candidateAngularGuard;
  rows(end+1,:)=[T,r,B.angularMargin,ok]; %#ok<AGROW>
  if ok&&(isempty(best)||B.radius>best.radius),best=B;end
 end
 if ~isempty(best),bank{end+1}=best;end %#ok<AGROW>
end
R=struct('bank',{bank},'trials',array2table(rows,'VariableNames',{'thrust','radius','angularMargin','accepted'}), ...
 'scope','Fixed upright chart, parameter-only, conditional local family. No route or real scene.');
end

function R=shadowSeed(bank,x,O,geo)
% Fresh membership from THIS measurement only. Never fake a propagated prior.
R=struct('accepted',false,'design',[],'prior',[],'attempts',0,'groundMembers',0,'reason','NO_LOCAL_FAMILY_MEMBERSHIP');
for j=1:numel(bank)
 D=bank{j};R.attempts=R.attempts+1;
 P=prepareRankedStep(D,x,[]);W=evaluateRankedStep(D,P,P.witness);
 if ~eligibleRefined(D,W),continue;end
 R.groundMembers=R.groundMembers+1;
 % P.lp/lv are current bounds, NOT the predicted next state.
 prior=struct('signature',D,'lowerPosition',P.lp,'lowerVelocity',P.lv);
 if ~isempty(O)
  A=admitObserved(D,x,prior,O,geo);
  if ~A.accepted,R.reason=A.reason;continue;end
  D=A.design;prior=A.prior;
 end
 W=step(D,x,prior);
 if ~eligibleRefined(D,W),R.reason='JOINT_WITNESS_REJECTED';continue;end
 R.accepted=true;R.design=D;R.prior=prior;R.reason='FRESH_MEASUREMENT_MEMBERSHIP';return;
end
end


function R=extendedBank(context,m,e)
% Preserve every old family, then append alternative metrics and tighter
% uniform witness bounds. No flight state or obstacle is used in design.
R=shadowBank(context,m,e);C=context.C;C.angularCertificate=struct('active',false);
base=struct('C',C);p=C.p;hover=(p.m+max(m))*p.g;
Ts=unique(min(p.Tmax,max(p.Tmin,hover*[1.03 1.15 1.30 1.6 2])));
rows=zeros(0,5);extra={};
for profile=0:1
 for T=Ts(:).'
  if T<=0,continue;end
  E=design(base,m,T,[1;0;0;0],e,.001,profile);
  if ~(E.rho<1),continue;end
  E.groupIntegral=groupIntegralBound(E);E.metricProfile=profile;
  E.clearanceGuard=1e-4;E.candidateAngularGuard=1e-7;E.candidateMatchedThrust=true;
  r0=max(1e-6,2*E.errEndpoint/(1-E.rho));best=[];
  for r=unique([r0*[.5 1 2 4 8 16 32],logspace(log10(.0005),log10(.08),130)])
   B=resizeDesign(E,r);ok=B.valid&&B.angularMargin>=B.candidateAngularGuard;
   rows(end+1,:)=[T,profile,r,B.angularMargin,ok]; %#ok<AGROW>
   if ok&&(isempty(best)||B.radius>best.radius),best=B;end
  end
  if ~isempty(best),extra{end+1}=best;end %#ok<AGROW>
 end
end
R.bank=[R.bank,extra];R.extendedTrials=array2table(rows,'VariableNames',{'thrust','profile','radius','angularMargin','accepted'});
end

function g=groupIntegralBound(D)
% For a group E_j, integral ||U exp(A s) E_j|| ds <= sum of
% integrated Taylor term norms plus an explicit geometric tail.
% Exact-real-arithmetic bound; no floating-point certification claimed.
A=zeros(10);A(1:3,4:6)=eye(3);A(7:8,9:10)=eye(2);
A(9:10,1:3)=-D.Ta*[0 1 0;-1 0 0];A(9:10,7:8)=-D.Ta*eye(2);
H=D.H;N=12;alpha=norm(A,2);ratio=H*alpha/(N+3);
g=inf(4,1);if ratio>=1,return;end
Z=D.U;w=H;g=zeros(4,1);
for k=0:N
 for j=1:4,g(j)=g(j)+w*norm(Z(:,D.group{j}),2);end
 Z=Z*A;w=w*H/(k+2);
end
g=g+norm(D.U,2)*w*alpha^(N+1)/(1-ratio);
end

function rem=groupRemainder(D,W)
% Same continuous group derivative bounds as holdBounds, but do not
% replace a 2-norm bound by an independent box in each component.
h=W.groups;t=h(1);w=h(2);c=h(3);d=h(4);s=sqrt(1-t^2/4);
qd2=d^2/(1-c^2);qChord=2*sin(asin(c)/2);Ta=D.Ta;
n=[(1-s+.5*t)*w;D.gyro*w^2;0;qd2*c+Ta*((1-s)*t+.5*t^2+.5*c*(qChord+t)^2)];
if all(isfinite(D.groupIntegral)),rem=D.groupIntegral(:)'*n;else,rem=Inf;end
end

function R=extendedSeed(bank,x,O,geo,allowPairs)
% Existing family search first. Alternative near/tail planes are only
% proposed when all ordinary seeds fail. No fabricated angular prior.
R=shadowSeed(bank,x,O,geo);R.pairAccepted=false;R.angularMembers=NaN;R.bestGround=NaN;R.pairAttempts=0;
if R.accepted,return;end
R.angularMembers=0;R.bestGround=-Inf;
for j=1:numel(bank)
 D=bank{j};P=prepareRankedStep(D,x,[]);
 if norm(D.U*P.xh)+D.errP>D.radius,continue;end
 R.angularMembers=R.angularMembers+1;R.bestGround=max(R.bestGround,min(P.member));
end
if R.accepted||~allowPairs||isempty(O),return;end
for j=1:numel(bank)
 D=bank{j};P=prepareRankedStep(D,x,[]);W=evaluateRankedStep(D,P,P.witness);
 if ~eligibleRefined(D,W),continue;end
 prior=struct('signature',D,'lowerPosition',P.lp,'lowerVelocity',P.lv);
 R.pairAttempts=R.pairAttempts+1;
 A=extendedAdmit(D,x,prior,O,geo,true);
 if A.accepted
  R.accepted=true;R.design=A.design;R.prior=A.prior;R.reason=A.reason;R.pairAccepted=A.pairAccepted;return;
 end
end
end

function R=extendedAdmit(D,x,prior,O,geo,skipOrdinary)
if nargin<6,skipOrdinary=false;end
% Keep current witness and ALL existing obstacle rows. If ordinary admission
% fails, use a near plane until the tail plane is safe forever under the
% SAME fixed common witness. Each pair independently proves a union of
% exterior halfspaces. No future trajectory or future observation is used.
if ~skipOrdinary
 R=admitObserved(D,x,prior,O,geo);R.pairAccepted=false;
 if R.accepted,return;end
else
 R=struct('accepted',false,'design',D,'prior',prior,'witnessResult',[], ...
 'reason','PAIR_ADMISSION_REJECTED','onlineApplied',false,'globalRobustCBFCertified',false,'pairAccepted',false);
end
W=step(D,x,prior);if ~eligibleRefined(D,W),return;end
assert(ismember(geo,[1,2])&&isstruct(O)&&~isempty(O)&&all(isfield(O,{'p','Q','amin'})));
for i=1:numel(O)
 assert(numel(O(i).p)==3&&all(isfinite(O(i).p(:)))&&isequal(size(O(i).Q),[3,3])&&all(isfinite(O(i).Q(:))));
 assert(norm(O(i).Q-O(i).Q','fro')<1e-9&&min(eig(O(i).Q))>0&&isfinite(O(i).amin)&&O(i).amin>0&&O(i).amin<=sqrt(min(eig(O(i).Q)))+1e-12);
end
P=prepareRankedStep(D,x,prior);E=D;C=planeContext(D);
q=unit(x(14:16),3);qd=cross(x(17:19),q);p0=x(8:10)-D.referenceOffset*q;v0=x(11:13)-D.referenceOffset*qd;
Nold=reshape([D.planes.n],3,[]);
for i=1:numel(O)
 assert(numel(O(i).p)==3&&all(isfinite(O(i).p(:)))&&isequal(size(O(i).Q),[3,3])&&all(isfinite(O(i).Q(:))), ...
  'CBFDirect:Obstacle','Invalid observed ellipsoid.');
 assert(norm(O(i).Q-O(i).Q','fro')<1e-9&&min(eig(O(i).Q))>0&&isfinite(O(i).amin)&&O(i).amin>0&&O(i).amin<=sqrt(min(eig(O(i).Q)))+1e-12, ...
  'CBFDirect:Obstacle','Invalid observed ellipsoid support.');
 for k=1:3
  g=D.parts(k);n=closestPlaneNormal(x(8:10)-g.s*q-O(i).p(:),O(i).Q);
  if isempty(n),R.reason='PAIR_NO_EXTERIOR_PLANE';return;end
  % Both near and tail proposals are spatial directions derived solely
  % from the present geometry and witness direction. Fixed finite grid.
  nh=n;nh(3)=0;dirs=[n,D.bref];
  if norm(nh)>1e-10,dirs(:,end+1)=nh/norm(nh);end
  for a=[.125 .25 .5 .75 .875]
   v=(1-a)*n+a*D.bref;if norm(v)>1e-10,dirs(:,end+1)=v/norm(v);end %#ok<AGROW>
  end
  % Add the old braking-section proposal, without relying on its search
  % objective for acceptance.
  L=planeProposal(C,D,k,O(i),geo,n,q);L=brakingSectionPlane(D,C,k,L,x);dirs(:,end+1)=L.n;
  F=D;F.planes=D.planes([]);
  for j=1:size(dirs,2)
   L=planeProposal(C,D,k,O(i),geo,dirs(:,j),q);F.planes(end+1)=makePlane(C,k,L); %#ok<AGROW>
  end
  NN=reshape([F.planes.n],3,[]);
  [lp,okp]=projectInformationBall(Nold,P.lp,p0,D.errorPosition,NN);
  [lv,okv]=projectInformationBall(Nold,P.lv,v0,D.errorVelocity,NN);
  if ~okp||~okv,R.reason='PAIR_INFORMATION_INCONSISTENT';return;end
  cap=supportBounds(F,D.witnessHold.cableAngle);a=accelerationBounds(F,D.witnessHold,D.proofThrust);
  best=-Inf;bt=0;bn=0;h=lp-cap;
  for it=1:numel(a)
   if a(it)<0,continue;end
   for in=1:numel(a)
    z=scheduleReserve([it,in],h,lv,a);
    if z>best,best=z;bt=it;bn=in;end
   end
  end
  if best<0||bt==0,R.reason='PAIR_NO_COMMON_RESERVE';return;end
  E.planes(end+1)=F.planes(bt);it=numel(E.planes);in=it;
  if bn~=bt,E.planes(end+1)=F.planes(bn);in=numel(E.planes);end
  E.schedules(end+1,:)=[it,in];
 end
end
E.cap=supportBounds(E,E.witnessHold.cableAngle);E.acceleration=accelerationBounds(E,E.witnessHold,E.proofThrust);
E.valid=D.valid&&all(E.acceleration(E.schedules(:,1))>=0);if ~E.valid,return;end
NN=reshape([E.planes(numel(D.planes)+1:end).n],3,[]);
[lp,okp]=projectInformationBall(Nold,P.lp,p0,D.errorPosition,NN);
[lv,okv]=projectInformationBall(Nold,P.lv,v0,D.errorVelocity,NN);
if ~okp||~okv,return;end
Q=struct('signature',E,'lowerPosition',[P.lp;lp],'lowerVelocity',[P.lv;lv]);
W=step(E,x,Q);if ~eligibleRefined(E,W),R.reason='PAIR_FINAL_WITNESS_REJECTED';return;end
R.accepted=true;R.design=E;R.prior=Q;R.witnessResult=W;R.reason='CERTIFIED_NEAR_TAIL_ADMISSION';R.pairAccepted=true;
end

function W=planeProposal(C,D,k,O,geo,n,q)
% Same support geometry as ordinary admission. Positive blend is fixed
% for each proposal before any schedule comparison.
n=n/norm(n);g=C.parts(k);so=sqrt(n'*O.Q*n);sp=sqrt(g.base(1,1)+g.d*(n'*q)^2);
W=struct('O',O,'n',n,'ss',repmat(so/(so+sp),3,1),'geo',geo);
end


function R=backupPlan(bank,x,O,geo,raw,up,ranker)
% Experimental finite-horizon robust feedback tube. No future scene/reference.
% Never creates a local prior before the terminal set is actually reached.
% Fixed finite proposal budget, not a real-time implementation.
R=struct('accepted',false,'plan',[],'attempts',0,'reason','NO_BACKUP_CERTIFICATE', ...
 'trials',table(),'bestCost',Inf,'onlineApplied',false,'globalRobustCBFCertified',false);
if isempty(bank),return;end
assert(ismember(geo,[1 2]));x=x(:);raw=raw(:);up=up(:);
% Use at most three existing parameter-only terminal designs: largest
% radius overall, largest radius among low thrust, largest among high thrust.
rr=cellfun(@(D)D.radius,bank);tt=cellfun(@(D)D.proofThrust,bank);
[~,i]=max(rr);low=find(tt<=median(tt));high=find(tt>=median(tt));
[~,j]=max(rr(low));[~,k]=max(rr(high));ids=unique([i low(j) high(k)],'stable');
rows=struct([]);
for id=ids
 D=bank{id};P=prepareRankedStep(D,x,[]);z0=P.xh;
 [pool,groups,dir]=backupPlanes(D,x,O,geo);
 if isempty(pool),continue;end
 h=min(D.proofThrust,max([D.p.Tmin,1e-9,(D.p.m+mean(D.massInterval))*D.p.g]));
 Ts=unique([h,D.proofThrust]);
 if raw(1)>0&&raw(1)>=D.p.Tmin&&raw(1)<=D.proofThrust,Ts=unique([Ts,raw(1)]);end
 maps=cell(1,numel(Ts));
 for m=1:numel(Ts),maps{m}=backupMap(D,Ts(m));end
 % All profiles have a varying torque feedback. A low-thrust prefix and
 % an optional lateral tilt target are proposals, not physical assumptions.
 for profile=1:6
  N=80;targets=zeros(10,N);schedule=repmat(numel(Ts),1,N);
  if profile==2||profile==4||profile==6,[~,ih]=min(abs(Ts-h));schedule(1:16)=ih;end
  if profile==2&&any(Ts==raw(1)),schedule(1)=find(Ts==raw(1),1);end
  if profile>=3
   sgn=1;if profile>=5,sgn=-1;end
   a=sgn*deg2rad(3)*dir;theta=[-a(2);a(1);0];
   targets(1:3,1:20)=repmat(theta,1,20);
   targets(7:8,1:20)=repmat(-a,1,20);
  end
  clk=tic;B=backupRollout(D,z0,x,pool,groups,maps,schedule,targets,raw,profile==2);
  R.attempts=R.attempts+1;cost=Inf;
  if B.accepted
   lo=[D.p.Tmin;-D.p.tauMax(:)];hi=[D.p.Tmax;D.p.tauMax(:)];
   cost=ranker(B.firstInput,min(hi,max(lo,raw)),lo,hi);
   if isfinite(cost)&&cost<R.bestCost,R.accepted=true;R.plan=B;R.bestCost=cost;R.reason='FINITE_FEEDBACK_TUBE_CERTIFIED';end
  end
  row=struct('bank',id,'proofThrust',D.proofThrust,'profile',profile,'accepted',B.accepted, ...
   'stages',B.stages,'reason',B.reason,'minHold',B.minHold,'terminalAngularSlack',B.terminalAngularSlack, ...
   'terminalReserve',B.terminalReserve,'cost',cost,'ms',1000*toc(clk));
  rows=[rows;row]; %#ok<AGROW>
 end
end
if ~isempty(rows),R.trials=struct2table(rows);end
end

function M=backupMap(D,T)
[F,G]=matchedMap(T/D.mu,D.H);J=D;J.Ta=T/D.mu;
J.groupIntegral=groupIntegralBound(J);
M=struct('F',F,'G',G,'T',T,'rho',norm(D.U*(F+G*D.K)*D.Ui,2),'err',0,'groupIntegral',J.groupIntegral);
for k=1:4,M.err=M.err+norm(D.U*G*D.K(:,D.group{k}),2)*D.eg(k);end
end

function [pool,groups,dir]=backupPlanes(D,x,O,geo)
% Pool fixed from current observations. Each group is one physical part vs
% ground or one observed obstacle. Every stage must certify one FULL hold
% for every group. Switching is allowed only at ZOH boundaries.
pool=D.planes(1:3);groups={1;2;3};C=planeContext(D);
q=unit(x(14:16),3);dir=x(11:12);if norm(dir)<1e-9,dir=[1;0];end
if ~isempty(O)
 distances=arrayfun(@(o)norm(x(8:10)-o.p(:)),O);[~,j]=min(distances);
 dir=x(8:9)-O(j).p(1:2);if norm(dir)<1e-9,dir=[1;0];end
end
dir=dir/norm(dir);
for i=1:numel(O)
 for k=1:3
  g=D.parts(k);r=x(8:10)-g.s*q-O(i).p(:);n=closestPlaneNormal(r,O(i).Q);
  dirs=[n,eye(3),-eye(3)];if norm(r)>1e-10,dirs(:,end+1)=r/norm(r);end %#ok<AGROW>
  if ~isempty(n),for a=[.25 .5 .75],v=(1-a)*n+a*D.bref;if norm(v)>1e-10,dirs(:,end+1)=v/norm(v);end;end;end %#ok<AGROW>
  ix=zeros(1,size(dirs,2));
  for j=1:size(dirs,2)
   W=planeProposal(C,D,k,O(i),geo,dirs(:,j),q);pool(end+1)=makePlane(C,k,W);ix(j)=numel(pool); %#ok<AGROW>
  end
  groups{end+1,1}=ix; %#ok<AGROW>
 end
end
end

function B=backupRollout(D,z,x,pool,groups,maps,schedule,targets,raw,tryRaw)
N=numel(schedule);np=numel(pool);ng=numel(groups);H=D.H;
B=struct('accepted',false,'reason','NOT_CERTIFIED','stages',0,'minHold',Inf,'terminalAngularSlack',-Inf,'terminalReserve',-Inf, ...
 'design',D,'terminalDesign',[],'terminalPrior',[],'firstInput',[],'centers',nan(10,N+1),'radii',nan(1,N+1), ...
 'T',nan(1,N),'a',nan(3,N),'pool',pool,'groups',{groups},'selected',nan(ng,N),'lowerP',nan(np,N+1),'lowerV',nan(np,N+1),'hold',nan(ng,N));
NN=reshape([pool.n],3,[]);q=unit(x(14:16),3);qd=cross(x(17:19),q);
lp=NN'*(x(8:10)-D.referenceOffset*q)-D.errorPosition;lv=NN'*(x(11:13)-D.referenceOffset*qd)-D.errorVelocity;
r=D.errP;B.centers(:,1)=z;B.radii(1)=r;B.lowerP(:,1)=lp;B.lowerV(:,1)=lv;
ngain=zeros(4,1);for k=1:4,ngain(k)=norm(D.Ui(D.group{k},:),2);end
ka=norm(D.K*D.Ui,2);kt=vecnorm(diag(D.J)*D.K*D.Ui,2,2);
for j=1:N
 M=maps{schedule(j)};T=M.T;initial=zeros(4,1);
 for k=1:4,initial(k)=norm(z(D.group{k}))+ngain(k)*r;end
 % u_j = [T_j; J*(a_j + K*(measured chart - center_j))].
 % Reserve the actual feedback torque headroom over the entire true tube.
 aa=D.K*(z-targets(:,j));reserve=kt*r+D.errorTorque;
 lim=D.p.tauMax(:)-reserve;
 if any(lim<0),B.reason='FEEDBACK_INPUT_BOX';return;end
 aa=min(lim./D.J,max(-lim./D.J,aa));
 if tryRaw&&j==1&&raw(1)==T&&all(abs(raw(2:4))<=lim),aa=raw(2:4)./D.J;end
 W=holdBounds(D,initial,norm(aa)+ka*r+D.errFeedback,T);
 if ~W.valid||~W.physical,B.reason='ANGULAR_HOLD';return;end
 if 2*asin(W.groups(1)/2)+D.errorBounds(3)>=pi||W.cableAngle+D.errorBounds(4)>=pi/2
  B.reason='MEASUREMENT_CHART';return;
 end
 % Tight directional geometry from nominal attitude/cable center, not
 % from a symmetric cone about the upright reference for every stage.
 [cap,acc]=backupDirectional(D,W,z,r,ngain,pool,T);
 if any(~isfinite([cap;acc])),B.reason='DIRECTIONAL_BOUND';return;end
 g=quadraticMin(lp-cap,lv,acc,H);chosen=zeros(ng,1);margin=zeros(ng,1);
 for k=1:ng,[margin(k),i]=max(g(groups{k}));chosen(k)=groups{k}(i);end
 B.minHold=min(B.minHold,min(margin));
 if any(margin<0),B.reason='PHYSICAL_HOLD';return;end
 % Matched F,G and nonlinear disturbance integral in the same U norm.
 E=D;E.Ta=T/D.mu;E.groupIntegral=M.groupIntegral;
 rem=min(matchedRemainder(D,W,T),groupRemainder(E,W));
 r=M.rho*r+M.err+rem;z=M.F*z+M.G*aa;
 lp=lp+H*lv+.5*H^2*acc;lv=lv+H*acc;
 B.stages=j;B.T(j)=T;B.a(:,j)=aa;B.selected(:,j)=chosen;B.hold(:,j)=margin;
 B.centers(:,j+1)=z;B.radii(j+1)=r;B.lowerP(:,j+1)=lp;B.lowerV(:,j+1)=lv;
 if j==1,B.firstInput=[T;D.J.*aa];end
 % At any endpoint, test the *existing* terminal family. Select one
 % reserve plane per part from the same propagated lower bounds.
 B.terminalAngularSlack=D.radius-norm(D.U*z)-r;
 if B.terminalAngularSlack<D.candidateAngularGuard,continue;end
 E=D;E.planes=pool;capEnd=supportBounds(E,D.witnessHold.cableAngle);aEnd=accelerationBounds(E,D.witnessHold,D.proofThrust);
 res=brake(lp-capEnd,lv,aEnd);keep=zeros(ng,1);margins=zeros(ng,1);
 for k=1:ng,[margins(k),i]=max(res(groups{k}));keep(k)=groups{k}(i);end
 B.terminalReserve=min(margins);
 if any(margins<0),continue;end
 E.planes=pool(keep);E.schedules=repmat((1:ng)',1,2);E.cap=capEnd(keep);E.acceleration=aEnd(keep);
 if ~all(E.acceleration>=0),continue;end
 % This is terminal metadata ONLY. The caller may commit it only after
 % all stages were actually applied. It is not a current-period prior.
 B.terminalDesign=E;B.terminalPrior=struct('signature',E,'lowerPosition',lp(keep),'lowerVelocity',lv(keep));
 B.accepted=true;B.reason='TERMINAL_REACHED_IN_TUBE';return;
end
B.reason='HORIZON_WITHOUT_TERMINAL';
end

function [cap,acc]=backupDirectional(D,W,z,r,ngain,pool,T)
% Chart inverse Lipschitz: quaternion vector t has SO(3) angle derivative
% <= 1/sqrt(1-||t||^2/4); cable hemisphere graph <= 1/sqrt(1-||c||^2).
% Integrate true angular/cable speeds for the rest of this hold.
t=z(1:3);c=z(7:8);cap=nan(numel(pool),1);acc=cap;
if norm(t)>=2||norm(c)>=1,return;end
Q=[sqrt(1-t'*t/4);t/2];R=D.Rref*rot(Q);b=R(:,3);q=D.Rref*[c;-sqrt(1-c'*c)];
% W groups enclose both center and true initial chart along their segment.
beta=r*ngain(1)/sqrt(1-W.groups(1)^2/4)+D.H*W.groups(2);
gamma=(r*ngain(3)+D.H*W.groups(4))/sqrt(1-W.groups(3)^2);
for j=1:numel(pool)
 S=pool(j);az=acos(clamp(S.n'*q));zz=[cos(min(pi,az+gamma)),cos(max(0,az-gamma))];
 cap(j)=S.offset+max(S.s*zz+S.factor*sqrt(S.base+S.d*zz.^2))+1e-6+D.clearanceGuard;
 zb=cos(min(pi,acos(clamp(S.n'*b))+beta));
 acc(j)=min(T*D.eta*zb-abs(D.mu*D.eta-D.referenceOffset)*W.qAcceleration)-D.p.g*S.n(3);
end
end

function R=backupInput(B,j,x)
% Caller is responsible for consecutively applying prior stages and for
% re-admission of new observations. Consistency checks do not replace that.
R=struct('accepted',false,'input',nan(4,1),'reason','BACKUP_NOT_VALID');
if ~B.accepted||j<1||j>B.stages||j~=floor(j),return;end
D=B.design;P=prepareRankedStep(D,x,[]);z=B.centers(:,j);r=B.radii(j);
if norm(D.U*(P.xh-z))>r+D.errP+1e-12,R.reason='BACKUP_MEASUREMENT_INCONSISTENT';return;end
q=unit(x(14:16),3);qd=cross(x(17:19),q);NN=reshape([B.pool.n],3,[]);
if any(NN'*(x(8:10)-D.referenceOffset*q)+D.errorPosition<B.lowerP(:,j)-1e-12)|| ...
 any(NN'*(x(11:13)-D.referenceOffset*qd)+D.errorVelocity<B.lowerV(:,j)-1e-12)
 R.reason='BACKUP_TRANSLATION_INCONSISTENT';return;
end
u=[B.T(j);D.J.*(B.a(:,j)+D.K*(P.xh-z))];
if u(1)<=0||u(1)<D.p.Tmin||u(1)>D.p.Tmax||any(abs(u(2:4))>D.p.tauMax(:)),R.reason='BACKUP_INPUT_BOX';return;end
R.accepted=true;R.input=u;R.reason='CERTIFIED_SUFFIX_COMMAND';
end

function s=backupTruth(B,j,x)
% Independent simulation-only audit of membership of propagated tube.
D=B.design;P=prepareRankedStep(D,x,[]);NN=reshape([B.pool.n],3,[]);q=unit(x(14:16),3);qd=cross(x(17:19),q);
s=[B.radii(j)-norm(D.U*(P.xh-B.centers(:,j))); ...
 NN'*(x(8:10)-D.referenceOffset*q)-B.lowerP(:,j); ...
 NN'*(x(11:13)-D.referenceOffset*qd)-B.lowerV(:,j)];
end

function R=directBank(context,m,e)
% Same 15 slots as extendedBank; replace a metric only with a certified
% larger radius, never tune using logged state or obstacle locations.
R=extendedBank(context,m,e);rows=zeros(0,6);
for j=1:numel(R.bank)
 D=R.bank{j};if ~isfield(D,'groupIntegral'),continue;end
 E=D;E.feedbackEnvelope=feedbackEnvelope(E);
 best=D;
 for radius=unique([D.radius,logspace(log10(D.radius),log10(max(D.radius,.08)),48)])
  B=resizeDesign(E,radius);ok=B.valid&&B.angularMargin>=B.candidateAngularGuard;
  rows(end+1,:)=[j,D.proofThrust,radius,B.angularMargin,ok,B.witnessHold.valid]; %#ok<AGROW>
  if ok&&(B.radius>best.radius||B.radius==best.radius&&B.angularMargin>best.angularMargin),best=B;end
 end
 R.bank{j}=best;
end
R.directTrials=array2table(rows,'VariableNames',{'slot','thrust','radius','margin','accepted','holdValid'});
end

function E=feedbackEnvelope(D)
% Uniform group gains for the exact linear sample-and-hold feedback map.
% A^k series of (A+BK) and BK, integrated term by term. Real arithmetic.
A=zeros(10);A(1:3,4:6)=eye(3);A(7:8,9:10)=eye(2);
A(9:10,1:3)=-D.Ta*[0 1 0;-1 0 0];A(9:10,7:8)=-D.Ta*eye(2);
B=zeros(10,3);B(4:6,:)=eye(3);Z=(A+B*D.K)*D.Ui;Y=B*D.K;V=eye(10);
alpha=norm(A,2);ratio=D.H*alpha/15;
E=struct('L',inf(4,1),'M',inf(4),'N',inf(4));
if ratio>=1,return;end
L=zeros(4,1);M=zeros(4);N=zeros(4);c=D.H;
for i=1:4,L(i)=norm(D.Ui(D.group{i},:),2);end
z0=norm(Z,2);y0=norm(Y,2);
for k=0:12
 for i=1:4
  g=D.group{i};L(i)=L(i)+c*norm(Z(g,:),2);
  for j=1:4
   h=D.group{j};M(i,j)=M(i,j)+c*norm(Y(g,h),2);N(i,j)=N(i,j)+c*norm(V(g,h),2);
  end
 end
 Z=A*Z;Y=A*Y;V=A*V;c=c*D.H/(k+2);
end
tail=c*alpha^13/(1-ratio);
E=struct('L',L+tail*z0,'M',M+tail*y0,'N',N+tail);
end

function W=feedbackHold(D)
% Bootstrap using intersection of two independently valid upper bounds.
% The envelope is used ONLY for the uniform output-feedback witness.
W=struct('valid',false,'physical',false);E=D.feedbackEnvelope;
if any(~isfinite([E.L;E.M(:);E.N(:)])),return;end
h=D.initialGroups;closed=false;
for k=1:48
 t=h(1);w=h(2);c=h(3);d=h(4);
 if t>=2||c>=1||any(~isfinite(h)),return;end
 s=sqrt(1-t^2/4);qd2=d^2/(1-c^2);qc=2*sin(asin(c)/2);
 n=[(1-s+.5*t)*w;D.gyro*w^2;0;qd2*c+D.Ta*((1-s)*t+.5*t^2+.5*c*(qc+t)^2)];
 rhs1=D.initialGroups+D.H*[w;D.accEnvelope+D.gyro*w^2;d;D.Ta*(t+c)+qd2*c];
 rhs2=E.L*D.radius+E.M*D.eg+E.N*n;
 rhs=min(rhs1,rhs2);
 if all(rhs<h),closed=true;break;end
 h=1.02*max(h,rhs)+1e-14;
end
if ~closed,return;end
theta=2*asin(t/2);gamma=asin(c);
nb=repelem(n,[3;3;2;2]);rem=norm(abs(D.U)*D.M*nb);
W=struct('valid',true,'groups',h,'bodyAngle',theta,'cableAngle',gamma, ...
 'qAcceleration',hypot(qd2,D.Ta*sin(min(pi/2,theta+gamma))), ...
 'remainder',rem,'physical',D.beta+theta<=deg2rad(D.p.bodyDeg)&&D.beta+gamma<=deg2rad(D.p.cableDeg)&&theta+gamma<pi/2&&D.proofThrust>0);
end

function R=directSeed(bank,x,O,geo,raw,up,ranker,allowEntry)
% Single-cycle certification from the current measured information.
% No saved future sequence. At most two fresh predecessor families,
% six proposals per family. Ordinary membership is attempted first.
R=struct('accepted',false,'design',[],'prior',[],'entry',false,'result',[], ...
 'reason','NO_LOCAL_FAMILY_MEMBERSHIP','families',0,'evaluations',0,'planeAttempts',0, ...
 'rowAudit',zeros(0,8));
scores=inf(numel(bank),1);
for j=1:numel(bank)
 D=bank{j};P=prepareRankedStep(D,x,[]);
 scores(j)=(norm(D.U*P.xh)+D.errP)/D.radius;
 if scores(j)>1||~P.membership,continue;end
 R.families=R.families+1;
 [E,ok]=freshPlanes(D,x,O,geo);
 R.planeAttempts=R.planeAttempts+1;
 if ~ok,R.reason='FRESH_PLANE_ACCELERATION';continue;end
 P=prepareRankedStep(E,x,[]);W=evaluateRankedStep(E,P,P.witness);
 if ~eligibleRefined(E,W)
  R.reason='NEW_COMMON_WITNESS_NOT_CERTIFIED';
  [v,i]=min(P.member);R.rowAudit(end+1,:)=[j,i,scores(j),v,NaN,NaN,NaN,0]; %#ok<AGROW>
  continue;
 end
 R.accepted=true;R.design=E;R.prior=struct('signature',E,'lowerPosition',P.lp,'lowerVelocity',P.lv);
 R.reason='FRESH_DIRECT_MEMBERSHIP';return;
end
if ~allowEntry,return;end
[~,order]=sort(scores,'ascend');
for j=reshape(order(1:min(2,numel(order))),1,[])
 D=bank{j};[E,ok]=freshPlanes(D,x,O,geo);R.planeAttempts=R.planeAttempts+1;
 if ~ok,continue;end
 P=prepareRankedStep(E,x,[]);
 lo=[E.p.Tmin;-E.p.tauMax(:)];hi=[E.p.Tmax;E.p.tauMax(:)];
 clip=@(u)min(hi,max(lo,u(:)));
 w=P.witness;
 % Minimize the linear angular endpoint at proof thrust (proposal only).
 a=-(E.U*E.G)\(E.U*E.F*P.xh);
 opt=clip([E.proofThrust;E.J.*a]);
 U=[clip(raw),clip(up),clip(w),opt,clip(.5*(w+opt)),clip([hi(1);opt(2:4)])];
 costs=ranker(U,clip(raw),lo,hi);[~,idx]=sort(costs,'ascend');
 for k=reshape(idx,1,[])
  V=directGate(E,x,U(:,k));R.evaluations=R.evaluations+1;
  [vh,ih]=min(V.holdRows);[vn,in]=min(V.successorRows);
  if ~isfinite(vh),ih=0;end;if ~isfinite(vn),in=0;end
  R.rowAudit(end+1,:)=[j,ih,scores(j),min(P.member),vh,vn,E.radius-V.candidateAngleEndpointUpper,in]; %#ok<AGROW>
  if ~V.conditionalCandidateSafe,continue;end
  R.accepted=true;R.entry=true;R.design=E;R.result=V;R.prior=struct('signature',E,'lowerPosition',P.lp,'lowerVelocity',P.lv);
  R.reason='CERTIFIED_ONE_HOLD_PREDECESSOR';return;
 end
end
R.reason='NO_CERTIFIED_DIRECT_ENTRY';
end

function V=directGate(D,x,u)
% Pre(K): physical safety during THIS hold and successor membership.
% Deliberately no current angular membership or current reserve assumption.
% Current bounds from measurement only, not an invented propagated prior.
P=prepareRankedStep(D,x,[]);u=u(:);
hold=-inf(size(D.schedules,1),1);next=hold;angleEnd=Inf;info=[];accepted=false;
inputOK=all(isfinite(u))&&u(1)>0&&u(1)>=D.p.Tmin&&u(1)<=D.p.Tmax&&all(abs(u(2:4))<=D.p.tauMax(:));
initial=zeros(4,1);for j=1:4,initial(j)=norm(P.xh(D.group{j}))+D.eg(j);end
% Chart error bound applies only if the true and measured states are on
% the same quaternion hemisphere and negative cable chart.
chart=initial(1)<2&&initial(3)<1&&2*asin(min(1,norm(P.xh(1:3))/2))+D.errorBounds(3)<pi ...
 &&asin(min(1,norm(P.xh(7:8))))+D.errorBounds(4)<pi/2;
if inputOK&&chart
 [W,angleEnd]=candidateAngular(D,initial,P.xh,u);
 if W.valid&&W.physical&&D.radius-angleEnd>=D.candidateAngularGuard
  cap=supportBounds(D,W.cableAngle);ah=accelerationBounds(D,W,u(1));
  hold=scheduleHold(D.schedules,P.lp-cap,P.lv,ah,D.H);
  lpn=P.lp+D.H*P.lv+.5*D.H^2*ah;lvn=P.lv+D.H*ah;
  next=scheduleReserve(D.schedules,lpn-D.cap,lvn,D.acceleration);
  accepted=all(hold>=0)&&all(next>=0);
  if accepted,info=struct('signature',D,'lowerPosition',lpn,'lowerVelocity',lvn);end
 end
end
V=struct('conditionalCandidateSafe',accepted,'candidateInput',u,'candidateAngleEndpointUpper',angleEnd, ...
 'holdRows',hold,'successorRows',next,'nextInfo',info,'currentMembership',P.membership,'onlineApplied',false,'roundoffCertified',false);
end

function [E,ok]=freshPlanes(D,x,O,geo)
% Fresh measurement only; no prior is replaced by fictitious information.
E=D;ok=false;C=planeContext(D);q=unit(x(14:16),3);
for i=1:numel(O)
 for k=1:3
  g=D.parts(k);n=closestPlaneNormal(x(8:10)-g.s*q-O(i).p(:),O(i).Q);
  if isempty(n),return;end
  so=sqrt(n'*O(i).Q*n);sp=sqrt(g.base(1,1)+g.d*(n'*q)^2);
  W=struct('O',O(i),'n',n,'ss',repmat(so/(so+sp),3,1),'geo',geo);
  W=directSection(D,C,k,W,x);E.planes(end+1)=makePlane(C,k,W);j=numel(E.planes);E.schedules(end+1,:)=[j,j];
 end
end
E.cap=supportBounds(E,E.witnessHold.cableAngle);E.acceleration=accelerationBounds(E,E.witnessHold,E.proofThrust);
E.valid=D.valid&&all(E.acceleration(E.schedules(:,1))>=0);ok=E.valid;
end

function W=directSection(D,C,k,W,x)
% Fixed-size vectorized plane proposal along the existing section.
% No equivalence claim to golden search; the independent full gate decides.
n0=W.n(:);b=D.bref;g=C.parts(k);q=unit(x(14:16),3);qd=cross(x(17:19),q);
offset=D.referenceOffset;if isPart(D),offset=g.s;end
S=struct('z',x(8:10)-offset*q,'zd',x(11:13)-offset*qd,'coordinateOffset',offset, ...
 'o',W.O.p(:),'Q',W.O.Q,'s',g.s-offset,'base',g.base(1,1),'d',g.d,'factor',1,'geo',W.geo,'blend',1);
if W.geo==2,S.blend=W.ss(k);S.base=S.base/(1-S.blend);S.d=S.d/(1-S.blend);S.factor=1+C.p.clear/(g.amin+W.O.amin);end
v=directSectionValues(D,S,n0);
if v>=0||norm(n0+b)<1e-10,return;end
grid=linspace(0,1,33);best=0;
for it=1:3
 values=directSectionValues(D,S,n0*(1-grid)+b*grid);[~,j]=max(values);best=grid(j);
 if it<3,grid=linspace(grid(max(1,j-1)),grid(min(numel(grid),j+1)),9);end
end
n=(1-best)*n0+best*b;if norm(n)>sqrt(eps),W.n=n/norm(n);end
end

function v=directSectionValues(D,S,N)
r=sqrt(sum(N.^2,1));n=N./max(r,sqrt(eps));o=sum(n.*(S.Q*n),1);offset=S.o'*n;base=S.base+zeros(size(r));
if S.geo==1,offset=offset+sqrt(max(0,o))+D.p.clear;else,base=base+o/S.blend;end
az=acos(clamp(-D.bref'*n));g=D.witnessHold.cableAngle;
y1=cos(min(pi,az+g));y2=cos(max(0,az-g));
cap=offset+max(S.s*y1+S.factor*sqrt(base+S.d*y1.^2),S.s*y2+S.factor*sqrt(base+S.d*y2.^2))+1e-6;
% Match legacy proposal when it is already feasible; final gate includes guard.
proj=cos(min(pi,acos(clamp(D.bref'*n))+D.witnessHold.bodyAngle));
acc=min(D.proofThrust*D.eta(:)*proj-abs(D.mu*D.eta(:)-S.coordinateOffset)*D.witnessHold.qAcceleration,[],1)-D.p.g*n(3,:);
[ep,ev]=rowErrors(D,S.coordinateOffset);
v=r.*brake(S.z'*n-ep-cap,S.zd'*n-ev,acc);v(r<=sqrt(eps))=-Inf;
end

function V=directionalGate(D,x,prior,u,allowEntry)
% One actual ZOH hold; no future input sequence. Old witness stays valid.
P=prepareRankedStep(D,x,prior);u=u(:);
V=evaluateRankedStep(D,P,u);
if eligibleRefined(D,V),return;end
if ~P.membership&&~allowEntry,return;end
if allowEntry&&~isempty(prior),error('CBFDirection:EntryPrior','Fresh entry must not invent a prior.');end
if ~V.candidateInputBox,return;end
initial=P.initial;
if ~P.membership
 for j=1:4,initial(j)=norm(P.xh(D.group{j}))+D.eg(j);end
end
q=unit(x(14:16),3);qh=D.Rref'*q;
if qh(3)>=0||initial(1)>=2||initial(3)>=1|| ...
  2*asin(min(1,norm(P.xh(1:3))/2))+D.errorBounds(3)>=pi|| ...
  asin(min(1,norm(P.xh(7:8))))+D.errorBounds(4)>=pi/2,return;end
[W,ang]=candidateAngular(D,initial,P.xh,u);
if ~W.valid||~W.physical||~isfinite(ang)||D.radius-ang<D.candidateAngularGuard,return;end
[cap,z]=directionalEnvelope(D,x,W);
ah=directionalAcceleration(D,W,u(1),z);
hold=scheduleHold(D.schedules,P.lp-cap,P.lv,ah,D.H);
lpn=P.lp+D.H*P.lv+.5*D.H^2*ah;lvn=P.lv+D.H*ah;
next=scheduleReserve(D.schedules,lpn-D.cap,lvn,D.acceleration);
V.candidateAngleEndpointUpper=ang;V.holdRows=hold;V.successorRows=next;
V.conditionalCandidateSafe=all(hold>=0)&&all(next>=0);V.nextInfo=[];
if V.conditionalCandidateSafe,V.nextInfo=struct('signature',D,'lowerPosition',lpn,'lowerVelocity',lvn);end
end

function [cap,z]=directionalEnvelope(D,x,W)
% Absolute measured directions, plus the integrated angular speed bounds
% from the same certified bootstrap. Both cones contain the true directions.
N=reshape([D.planes.n],3,[]);b=rot(unit(x(1:4),4));b=b(:,3);
q=unit(x(14:16),3);
eb=min(pi,D.errorBounds(3)+D.H*W.groups(2));
eq=min(pi,D.errorBounds(4)+D.H*W.groups(4)/sqrt(1-W.groups(3)^2));
z=max(cos(min(pi,acos(clamp(N'*D.bref))+W.bodyAngle)), ...
      cos(min(pi,acos(clamp(N'*b))+eb)));
cap=supportBounds(D,W.cableAngle);
az=acos(clamp(N'*q));l=cos(min(pi,az+eq));r=cos(max(0,az-eq));
for k=1:numel(cap)
 S=D.planes(k);v=[l(k),r(k)];
 c=S.offset+max(S.s*v+S.factor*sqrt(S.base+S.d*v.^2))+1e-6;
 if isfield(D,'clearanceGuard'),c=c+D.clearanceGuard;end
 cap(k)=min(cap(k),c);
end
end

function a=directionalAcceleration(D,W,T,z)
N=reshape([D.planes.n],3,[]);
a=min(T*D.eta(:)*z(:).'-abs(D.mu*D.eta(:)-D.referenceOffset)*W.qAcceleration,[],1).'-D.p.g*N(3,:).';
end

function [lo,hi,ok]=thrustInterval(D,x,P,tau,Tcap,allowEntry)
% Sufficient analytic interval for fixed torque, using one common hold
% envelope for every T in (0,Tcap]. No monotonic angular-feasibility claim.
lo=max(D.p.Tmin,eps);hi=min(D.p.Tmax,Tcap);ok=false;
if hi<lo||any(abs(tau)>D.p.tauMax(:)),return;end
initial=P.initial;
if ~P.membership
 if ~allowEntry,return;end
 for j=1:4,initial(j)=norm(P.xh(D.group{j}))+D.eg(j);end
end
W=holdBounds(D,initial,norm(tau./D.J),hi);
if ~W.valid||~W.physical,return;end
[cap,z]=directionalEnvelope(D,x,W);H=D.H;
% For schedules with two planes, requiring the tail alone is sufficient.
% Incumbent union certificate is not changed or discarded.
ix=unique(D.schedules(:,1));N=reshape([D.planes.n],3,[]);
for k=reshape(ix,1,[])
 h=P.lp(k)-cap(k);v=P.lv(k);aW=D.acceleration(k);
 [aH,yes]=holdRequired(h,v,H);if ~yes||aW<0,return;end
 aN=nextRequired(P.lp(k)-D.cap(k),v,aW,H);
 need=max(aH,aN);
 for j=1:numel(D.eta)
  slope=D.eta(j)*z(k);
  rhs=need+D.p.g*N(3,k)+abs(D.mu*D.eta(j)-D.referenceOffset)*W.qAcceleration;
  if slope>0,lo=max(lo,rhs/slope);
  elseif slope<0,hi=min(hi,rhs/slope);
  elseif rhs>0,return;
  end
 end
 if lo>hi,return;end
end
ok=isfinite(lo)&&isfinite(hi)&&lo<=hi;
end

function [a,ok]=holdRequired(h,v,H)
% Supremum of -2(h+v*t)/t^2 for 0<t<=H.
ok=h>=0&&~(h==0&&v<0);a=Inf;if ~ok,return;end
a=-2*(h+H*v)/H^2;
if v<0&&h>0
 t=-2*h/v;
 if t<H,a=max(a,v^2/(2*h));end
end
end

function a=nextRequired(h,v,b,H)
% Successor h1=h+H*v+H^2*a/2, v1=v+H*a;
% h1>=0 and (v1>=0 or v1^2<=2*b*h1), b>=0.
c=h+.5*H*v;
if c<0,y=-2*c/H;
elseif b==0||c==0,y=0;
else,y=-4*b*c/(sqrt((b*H)^2+8*b*c)+b*H);
end
a=(y-v)/H;
end

function R=directionalImprove(S,x,raw,ranker)
% Keep incumbent and base objective; no search of a future control sequence.
R=struct('selection',S,'used',false,'evaluations',0,'intervals',zeros(0,4),'reason','INCUMBENT');
if ~S.safe||isequal(S.result.candidateInput,raw(:)),return;end
D=S.design;P=prepareRankedStep(D,x,S.prior);
V=directionalGate(D,x,S.prior,raw,false);R.evaluations=1;
if eligibleRefined(D,V)
 R.selection.result=V;R.selection.cost=0;R.used=true;R.reason='RAW_DIRECTIONALLY_CERTIFIED';return;
end
[U,I]=directionalProposals(D,x,P,raw,S.result.candidateInput,false);
R.intervals=I;
lo=[D.p.Tmin;-D.p.tauMax(:)];hi=[D.p.Tmax;D.p.tauMax(:)];
cost=ranker(U,min(hi,max(lo,raw(:))),lo,hi);[~,order]=sort(cost);
for j=reshape(order(cost(order)<S.cost),1,[])
 V=directionalGate(D,x,S.prior,U(:,j),false);R.evaluations=R.evaluations+1;
 if eligibleRefined(D,V)
  R.selection.result=V;R.selection.cost=cost(j);R.used=true;R.reason='STRICT_BASE_COST_IMPROVEMENT';break;
 end
end
end

function [U,I]=directionalProposals(D,x,P,raw,inc,allowEntry)
lo=[D.p.Tmin;-D.p.tauMax(:)];hi=[D.p.Tmax;D.p.tauMax(:)];
r=min(hi,max(lo,raw(:)));b=min(hi,max(lo,inc(:)));
U=[r,b];I=zeros(0,4);
% At most two torque choices. Project nominal thrust onto each analytic
% interval and include one interior point for numerical slack / D1 ranking.
torques=unique([r(2:4),b(2:4)].','rows','stable').';
for j=1:size(torques,2)
 tau=torques(:,j);
 [l,h,ok]=thrustInterval(D,x,P,tau,max([r(1),b(1),D.proofThrust]),allowEntry);
 I(end+1,:)=[j,l,h,ok]; %#ok<AGROW>
 if ok
  T=min(h,max(l,r(1)));Tmid=.5*(l+h);
  U=[U,[T;tau],[Tmid;tau]]; %#ok<AGROW>
 end
end
U=unique(U.','rows','stable').';
end

function R=directionalSeed(bank,x,O,geo,raw,up,ranker)
% Called only after ordinary membership failed. Two best finite current
% translation reserve scores, no backup horizon or future obstacle data.
R=struct('accepted',false,'design',[],'prior',[],'entry',false,'result',[], ...
 'reason','NO_DIRECTIONAL_ENTRY','families',0,'evaluations',0,'planeAttempts',0,'rowAudit',zeros(0,8));
scores=-inf(numel(bank),1);Elist=cell(size(bank));
for j=1:numel(bank)
 D=bank{j};P=prepareRankedStep(D,x,[]);
 if norm(D.U*P.xh)+D.errP>D.radius,continue;end
 [E,ok]=freshPlanes(D,x,O,geo);R.planeAttempts=R.planeAttempts+1;
 if ~ok,continue;end
 P=prepareRankedStep(E,x,[]);scores(j)=min(P.member);Elist{j}=E;
 W=evaluateRankedStep(E,P,P.witness);
 if eligibleRefined(E,W)
  R.accepted=true;R.design=E;R.prior=struct('signature',E,'lowerPosition',P.lp,'lowerVelocity',P.lv);
  R.reason='FRESH_DIRECT_MEMBERSHIP';return;
 end
end
[~,order]=sort(scores,'descend');order=order(isfinite(scores(order)));
for j=reshape(order(1:min(2,numel(order))),1,[])
 E=Elist{j};P=prepareRankedStep(E,x,[]);R.families=R.families+1;
 [U,~]=directionalProposals(E,x,P,raw,up,true);
 U=unique([U,P.witness].','rows','stable').';
 lo=[E.p.Tmin;-E.p.tauMax(:)];hi=[E.p.Tmax;E.p.tauMax(:)];
 cost=ranker(U,min(hi,max(lo,raw(:))),lo,hi);[~,ix]=sort(cost);
 for k=reshape(ix,1,[])
  V=directionalGate(E,x,[],U(:,k),true);R.evaluations=R.evaluations+1;
  [vh,ih]=min(V.holdRows);[vn,in]=min(V.successorRows);
  R.rowAudit(end+1,:)=[j,ih,(norm(E.U*P.xh)+E.errP)/E.radius,min(P.member),vh,vn,E.radius-V.candidateAngleEndpointUpper,in]; %#ok<AGROW>
  if ~eligibleRefined(E,V),continue;end
  R.accepted=true;R.entry=true;R.design=E;R.result=V;
  R.prior=struct('signature',E,'lowerPosition',P.lp,'lowerVelocity',P.lv);
  R.reason='DIRECTIONAL_ONE_HOLD_ENTRY';return;
 end
end
end

function R=directionalSelftest()
old=rng;cleanup=onCleanup(@()rng(old)); %#ok<NASGU>
rng(913);H=.025;n=3000;err=0;maxViolation=0;
for k=1:n
 h=10^(-4+4*rand);v=4*rand-2;b=5*rand;
 [a,ok]=holdRequired(h,v,H);assert(ok);
 a2=nextRequired(h,v,b,H);
 vh=quadraticMin(h,v,a,H);
 vn=brake(h+H*v+.5*H^2*a2,v+H*a2,b);
 maxViolation=max([maxViolation,-vh,-vn]);
 assert(vh>=-1e-10&&vn>=-1e-10,'CBFDirection:Formula','Boundary formula failed.');
 % Both thresholds are minimal in real arithmetic.
 d=max(1e-5,1e-6*max(abs([a,a2])));
 assert(quadraticMin(h,v,a-d,H)<0&&brake(h+H*v+.5*H^2*(a2-d),v+H*(a2-d),b)<0, ...
  'CBFDirection:Minimality','Threshold minimality failed.');
 err=max(err,max(abs([vh,vn])));
end
R=struct('cases',n,'maxViolation',maxViolation,'maxBoundaryResidual',err,'passed',true,'roundoffCertified',false);
end


function yes=isPart(D)
yes=isfield(D,'partCoordinates')&&D.partCoordinates;
end

function C=planeContext(D)
C=struct('p',D.p,'parts',D.parts,'partCoordinates',isPart(D));
end

function a=planeOffset(D,j)
if isPart(D),a=D.planes(j).coordinateOffset;else,a=D.referenceOffset;end
end

function [ep,ev]=rowErrors(D,a)
if ~isPart(D)
 ep=D.errorPosition;ev=D.errorVelocity;
else
 ep=D.errorBounds(1)+abs(a)*2*sin(D.errorBounds(4)/2);
 ev=D.errorBounds(2)+abs(a)*D.errorBounds(5);
end
end

function [lp,lv]=measuredRows(D,x,q,qd)
N=reshape([D.planes.n],3,[]);
if ~isPart(D)
 lp=N'*(x(8:10)-D.referenceOffset*q)-D.errorPosition;
 lv=N'*(x(11:13)-D.referenceOffset*qd)-D.errorVelocity;
else
 a=[D.planes.coordinateOffset]';
 [ep,ev]=rowErrors(D,a);
 lp=N'*x(8:10)-a.*(N'*q)-ep;
 lv=N'*x(11:13)-a.*(N'*qd)-ev;
end
end

function [lp,lv,okp,okv]=projectRows(D,E,prior,x)
% Each old lower bound describes ONE physical point. Never use a bound
% about a different point as a halfspace constraint on the new point.
no=numel(D.planes);nn=numel(E.planes)-no;
Nold=reshape([D.planes.n],3,[]);Nnew=reshape([E.planes(no+1:end).n],3,[]);
q=unit(x(14:16),3);qd=cross(x(17:19),q);
if ~isPart(D)
 [lp,okp]=projectInformationBall(Nold,prior.lowerPosition,x(8:10)-D.referenceOffset*q,D.errorPosition,Nnew);
 [lv,okv]=projectInformationBall(Nold,prior.lowerVelocity,x(11:13)-D.referenceOffset*qd,D.errorVelocity,Nnew);
 return;
end
ao=[D.planes.coordinateOffset];an=[E.planes(no+1:end).coordinateOffset];
lp=zeros(nn,1);lv=lp;okp=true;okv=true;
for a=unique(an)
 old=ao==a;new=an==a;[ep,ev]=rowErrors(D,a);
 [pp,pOK]=projectInformationBall(Nold(:,old),prior.lowerPosition(old),x(8:10)-a*q,ep,Nnew(:,new));lp(new)=pp;
 [vv,vOK]=projectInformationBall(Nold(:,old),prior.lowerVelocity(old),x(11:13)-a*qd,ev,Nnew(:,new));lv(new)=vv;
 okp=okp&&pOK;okv=okv&&vOK;
end
end

function R=partBank(bank)
% Change coordinates only at fresh initialization, not by relabeling a
% prior. Per-part geometric centers are defined by original C.parts.
R=cell(size(bank)); 
for j=1:numel(bank)
 D=bank{j};assert(numel(D.planes)==3&&size(D.schedules,1)==3,'CBFPart:Bank','Ground-only parameter bank required.');
 D.partCoordinates=true;C=planeContext(D);
 for k=1:3,D.planes(k)=makePlane(C,k,[]);end
 D=resizeDesign(D,D.radius);
 if D.valid,R{j}=D;end
end
R=R(~cellfun(@isempty,R));
end

function R=retainObserved(D,x,prior,keep)
% keep indexes the OLD observed scene, in desired NEW order.
% No geometry is changed; the caller must match exact static parts.
assert(isstruct(prior)&&isequaln(prior.signature,D),'CBFPart:Prior','Committed prior required.');
n=(size(D.schedules,1)-3)/3;keep=reshape(keep,1,[]);
assert(n==floor(n)&&all(keep>=1&keep<=n&keep==floor(keep))&&numel(unique(keep))==numel(keep),'CBFPart:Rows','Invalid retained scene map.');
rows=1:3;if ~isempty(keep),rows=[rows,reshape((3+3*(keep-1))+(1:3)',1,[])];end
E=D;E.schedules=D.schedules(rows,:);ix=unique(E.schedules(:));
map=zeros(numel(D.planes),1);map(ix)=1:numel(ix);
E.schedules=reshape(map(E.schedules),size(E.schedules));E.planes=D.planes(ix);E.cap=D.cap(ix);E.acceleration=D.acceleration(ix);
P=prior;P.signature=E;P.lowerPosition=prior.lowerPosition(ix);P.lowerVelocity=prior.lowerVelocity(ix);
V=step(E,x,P);ok=eligibleRefined(E,V);
R=struct('accepted',ok,'design',E,'prior',P,'reason','RETAINED_EXACT_CONSTRAINT_SUBSET');
if ~ok,R.reason='RETAINED_WITNESS_REJECTED';end
end

function E=changeChart(D,Qref)
% World rotation of reference equilibrium, not of actual body, inertia,
% state, inputs, or geometry. Local A/B and metric are rotationally
% equivariant for the taut model. Recompute all physical witness bounds.
E=D;E.referenceQuaternion=unit(Qref,4);E.Rref=rot(E.referenceQuaternion);E.bref=E.Rref(:,3);
E.beta=acos(clamp(E.bref(3)));E=resizeDesign(E,E.radius);
end

function S=selectRecentred(D,x,prior,raw,up,ranker,bank,O,geo,backend)
% Try the unchanged nominal input in the committed chart first.
% If rejected, test ONE alternative chart centered between measured
% body and opposite cable direction. No future reference or prediction.
P=prepareRankedStep(D,x,prior);V=evaluateRankedStep(D,P,raw);
attempted=false;accepted=false;
if eligibleRefined(D,V)
 W=evaluateRankedStep(D,P,P.witness);
 if eligibleRefined(D,W)
  S=struct('safe',true,'result',V,'cost',0,'evaluations',2,'baseCost',0,'baseInput',raw(:),'extraEvaluations',0, ...
   'design',D,'prior',prior,'switched',false,'planeSwitched',false,'transferReason','NOMINAL_CERTIFIED','planeReason','NOT_NEEDED', ...
   'transferAttempts',0,'transferEvaluations',0,'guideAccepted',false,'guideReason','NOT_PROPOSED','totalCandidateEvaluations',2, ...
   'chartAttempted',false,'chartAccepted',false);
  return;
 end
end
if ~eligibleRefined(D,V)
 Q=unit(x(1:4),4);b=rot(Q);b=b(:,3);q=unit(x(14:16),3);
 mid=b-q;
 if norm(mid)>1e-8
  mid=mid/norm(mid);w=[1+b'*mid;cross(b,mid)];
  if norm(w)>1e-8
   ref=quatprod(unit(w,4),Q);attempted=true;
   E=changeChart(D,ref);
   if E.valid&&E.angularMargin>=E.candidateAngularGuard
    % New angular membership is established independently from the
    % present measurement; no old angular membership flag is inherited.
    qh=E.Rref'*q;
    if qh(3)<0
     M=prepareRankedStep(E,x,[]);
     if norm(E.U*M.xh)+E.errP<=E.radius
      R=prior;R.signature=E; % same physical projection coordinates
      W=step(E,x,R);A=step(E,x,R,raw);
      if eligibleRefined(E,W)&&eligibleRefined(E,A)
       S=selectReturn(E,x,R,raw,up,ranker,bank,O,geo,[],backend);
       accepted=S.safe&&isequal(S.result.candidateInput,raw(:));
       if accepted
        S.chartAttempted=true;S.chartAccepted=true;return;
       end
      end
     end
    end
   end
  end
 end
end
S=selectReturn(D,x,prior,raw,up,ranker,bank,O,geo,[],backend);
S.chartAttempted=attempted;S.chartAccepted=accepted;
end
