function out=CBF_REAL_JOINT_SD_INFORMATION_TUBE(action,varargin)
% Conditional information-set propagation for the original taut model.
% Offline only; never reads truth, changes EKF or applies a control input.
% Radii are externally justified, not learned from the same flight log.
switch char(action)
 case 'propagate',out=propagate(varargin{:});
 case 'two_hold',out=twoHold(varargin{:});
 case 'replay',out=replay(varargin{:});
 case 'selftest',out=selftest();
 otherwise,error('CBFJointSD:InformationTubeAction','Unknown action.');
end
end

function out=propagate(x,u,context,m,e)
% e=[z position norm; z velocity norm; full SO(3) angle; q angle;
%    qdot norm; sqrt(J)*omega norm]. z=pL-k0*q, fixed across all masses.
% Entire exact-model reachable endpoint is contained in returned ball product.
p=context.C.p;H=context.C.H;[x,u,m,e]=validate(x,u,p,m,e);
validateattributes(H,{'numeric'},{'scalar','positive','finite','real'});
% This tube encloses the exact flow only. Do not accidentally use it to
% propagate a certificate with additional endpoint jumps (not enclosed).
if isfield(context.C,'terminalJumpBounds')
 assert(all(context.C.terminalJumpBounds==0),'CBFJointSD:TubeJumpUnsupported','Endpoint jumps are not included in this information tube.');
end
J=p.J(:);mu=p.m*p.L;k0=mu/(p.m+p.ml);eta=1./(p.m+m);eta0=mean(eta);
q=x(14:16);qd=cross(x(17:19),q);w=x(5:7);y=sqrt(J).*w;Q=x(1:4);R=rotation(Q);b=R(:,3);
z=x(8:10)-k0*q;v=x(11:13)-k0*qd;
a=u(2:4)./sqrt(J);an=norm(a);Y=norm(y)+e(6)+H*an;
c=(max(J)-min(J))/(2*sqrt(prod(J)));
% ydot=a+g(y), y'g(y)=0. |g|<=c |y|^2. Product-difference Lipschitz bound.
coeff=abs(J([2 3 1])-J([3 1 2]))/sqrt(prod(J));
Ydiff=e(6)+H*(an+c*Y^2);gdiff=norm(coeff)*(Y+norm(y))*Ydiff;
gy=-cross(w,J.*w)./sqrt(J);yn=y+H*(a+gy);ey=e(6)+H*gdiff;
% Right-invariant SO(3) distance to R0 exp(H hat(w0)).
rotErr=min(pi,e(3)+(H*e(6)+.5*H^2*(an+c*Y^2))/sqrt(min(J)));
rotArc=min(pi,e(3)+H*Y/sqrt(min(J)));bdiff=2*sin(rotArc/2);
th=H*norm(w);if th==0,dQ=[1;0;0;0];else,dQ=[cos(th/2);sin(th/2)*w/norm(w)];end
Qn=quatProduct(Q,dQ);Qn=Qn/norm(Qn);
% The radial and tangential cable acceleration components are orthogonal.
% Tangential force is Ta*||q cross b||, not Ta at exact hover.
% Let S=max_{[0,H]}||qdot|| and d0=initial chord error. Then
% S <= S0+H*Ta*(||qhat cross bhat||+d0+bdiff+H*S).
% Use this sharper comparison only if the denominator is positive;
% the original global speed bound is always valid (and retained).
Ta=u(1)/mu;S0=norm(qd)+e(5);qChord0=2*sin(min(pi,e(4))/2);
tangent0=norm(cross(q,b))+qChord0+bdiff;
S=S0+H*Ta;den=1-H^2*Ta;
if den>0,S=min(S,(S0+H*Ta*tangent0)/den);end
qTangent=min(1,tangent0+H*S);A=hypot(S^2,Ta*qTangent);
qdd0=-(qd'*qd)*q-Ta*(b-q*(q'*b));
qdiff=min(2,2*sin(min(pi,e(4))/2)+H*S);
qddiff=e(5)+H*A;
Dqdd=min(A+norm(qdd0),S^2*qdiff+(S+norm(qd))*qddiff+Ta*(bdiff+2*qdiff));
qRaw=q+H*qd+.5*H^2*qdd0;assert(norm(qRaw)>sqrt(eps),'CBFJointSD:TubeDirection');
qn=qRaw/norm(qRaw);qdRaw=qd+H*qdd0;qdn=qdRaw-qn*(qn'*qdRaw);
qChord=min(2,2*sin(min(pi,e(4))/2)+H*e(5)+.5*H^2*Dqdd+norm(qn-qRaw));
qAngle=2*asin(min(1,qChord/2));eqd=e(5)+H*Dqdd+norm(qdn-qdRaw);
% Same reference coordinate for every possible mass. Midpoint inverse total
% mass is only a prediction center; no assumption of known actual mass.
az=u(1)*eta0*b-p.g*[0;0;1]+(mu*eta0-k0)*qdd0;
deta=max(abs(eta-eta0));dk=max(abs(mu*eta-k0));
Daz=u(1)*(max(eta)*bdiff+deta)+dk*Dqdd+mu*deta*norm(qdd0);
zn=z+H*v+.5*H^2*az;vn=v+H*az;
en=[e(1)+H*e(2)+.5*H^2*Daz;e(2)+H*Daz;rotErr;qAngle;eqd;ey];
xn=[Qn;yn./sqrt(J);zn+k0*qn;vn+k0*qdn;qn;cross(qn,qdn)];
assert(all(isfinite([xn;en])),'CBFJointSD:TubeNonfinite');
out=struct('centerState19',xn,'referenceErrorRadii',en,'massInterval',m,'referenceOffset',k0,'inverseMassCenter',eta0, ...
 'cableSpeedUpper',S,'cableTangentUpper',qTangent,'cableAccelerationDifferenceUpper',Dqdd,'referenceAccelerationDifferenceUpper',Daz,'momentumRateDifferenceUpper',gdiff, ...
 'conditionalExactModelEndpointContainment',true,'roundoffCertified',false,'robustForwardInvarianceCertified',false);
end

function out=twoHold(x,u,context,m,e,T)
% e is in native measured-state units, relative to the actual reconstructed
% center: pL, vL, full SO(3), q angle, qdot, sqrt(J)*omega (all norm bounds).
% Use one fixed proof T, fixed planes and reference offset for BOTH holds.
p=context.C.p;[x,u,m,e]=validate(x,u,p,m,e);k0=p.m*p.L/(p.m+p.ml);
er=e;er(1)=e(1)+k0*2*sin(min(pi,e(4))/2);er(2)=e(2)+k0*e(5);
if nargin<6,T=[];end
A=CBF_REAL_JOINT_SD_FILTER('common_mass_terminal',x,u,context,m,er,T);
first=A.membershipSufficient&&A.commonInputSufficient;
% Construct a causal fixed next input, using no future measurement or truth.
% It is an existence/feasibility witness, NOT a replacement for the HLC.
P=propagate(x,u,context,m,er);xn=P.centerState19;
backup=[A.proofThrust;-p.J(:).*xn(5:7)/context.C.H];
box=all(backup(2:4)>=-p.tauMax(:))&&all(backup(2:4)<=p.tauMax(:))&&backup(1)>=p.Tmin&&backup(1)<=p.Tmax;
B=[];second=false;
% No extrapolation through a prefix; existing gate rejects unsupported scope.
if first&&box&&rotationUp(xn(1:4))
 B=CBF_REAL_JOINT_SD_FILTER('common_mass_terminal',xn,backup,context,m,P.referenceErrorRadii,A.proofThrust);
 second=B.membershipSufficient&&B.commonInputSufficient;
end
out=struct('firstGate',A,'tube',P,'nextCommonInput',backup,'nextInputBox',box,'secondGate',B, ...
 'conditionalFirstHold',first,'conditionalTwoHold',first&&second,'duration',context.C.H*(double(first)+double(first&&second)), ...
 'futureMeasurementsUsed',false,'roundoffCertified',false,'outputFeedbackRecursiveFeasibilityCertified',false,'robustForwardInvarianceCertified',false);
end

function report=replay(file,m,window,e)
% Same stored state/input/selected proof and planes. No proof-thrust scan.
% Explicit e is required; zero means exact state, NOT measured noise bound.
if nargin<4,error('CBFJointSD:InformationTubeBounds','Supply six justified or clearly labelled trial radii.');end
validateattributes(window,{'numeric'},{'vector','numel',2,'real'});assert(window(1)<=window(2));
S=load(file,'log');D=S.log.Data;t=D.t(:);R=D.agent(1).controller.result;
rows=zeros(0,10);skipped=0;prefix=0;errors=struct('time',{},'identifier',{},'message',{});
for k=1:min(numel(t),numel(R))
 if t(k)<window(1)-1e-9||t(k)>=window(2)-1e-9||t(k)<=0,continue;end
 if iscell(R),r=R{k};else,r=R(k);end
 if ~isstruct(r)||~isfield(r,'cbf')||~isstruct(r.cbf)||~all(isfield(r.cbf,{'success','candidateCertificate','certificateState19'}))||~r.cbf.success||~isstruct(r.cbf.candidateCertificate),skipped=skipped+1;continue;end
 try
  C=r.cbf.candidateCertificate;G=C.C.angularCertificate;
  if G.active&&isfield(G,'hasPrefix')&&G.hasPrefix&&G.prefixIndex<=G.obstacleCertificate.N,prefix=prefix+1;continue;end
  tick=tic;A=twoHold(r.cbf.certificateState19,r.input,C,m,e);ms=1000*toc(tick);
  b=NaN;if ~isempty(A.secondGate),b=min(A.secondGate.successorRows);end
  rows(end+1,:)=[t(k),A.conditionalFirstHold,A.conditionalTwoHold,A.firstGate.proofThrust,min(A.firstGate.membershipRows),min(A.firstGate.successorRows),b,A.tube.referenceErrorRadii(1),A.tube.referenceErrorRadii(2),ms]; %#ok<AGROW>
 catch ME,errors(end+1)=struct('time',t(k),'identifier',ME.identifier,'message',ME.message); %#ok<AGROW>
 end
end
names={'time','firstHold','twoHold','proofT','minMember','minFirstSuccessor','minSecondSuccessor','nextPositionRadius','nextVelocityRadius','auditMs'};
report=struct('rows',array2table(rows,'VariableNames',names),'errors',struct2table(errors),'skipped',skipped,'prefixExcluded',prefix,'massInterval',m(:),'nativeErrorRadii',e(:), ...
 'outputFeedbackRecursiveFeasibilityCertified',false,'robustForwardInvarianceCertified',false);
fprintf('[CBF INFORMATION TUBE] rows=%d firstHold=%d twoHold=%d prefixExcluded=%d skipped=%d errors=%d\n',size(rows,1),nnz(rows(:,2)),nnz(rows(:,3)),prefix,skipped,numel(errors));
if ~isempty(rows),fprintf('medianAuditMs=%.6g (offline, no online cost)\n',median(rows(:,10)));end
if ~isempty(errors),disp(report.errors);end
end

function [x,u,m,e]=validate(x,u,p,m,e)
validateattributes(x,{'numeric'},{'vector','numel',19,'finite','real'});x=double(x(:));
validateattributes(u,{'numeric'},{'vector','numel',4,'finite','real'});u=double(u(:));
validateattributes(m,{'numeric'},{'vector','numel',2,'finite','real','positive'});m=double(m(:));assert(m(1)<=m(2));
validateattributes(e,{'numeric'},{'vector','numel',6,'finite','real','nonnegative'});e=double(e(:));
assert(all(p.J(:)>0)&&p.m>0&&p.L>0&&p.ml>0&&p.g>0);assert(u(1)>=p.Tmin&&u(1)<=p.Tmax&&all(abs(u(2:4))<=p.tauMax(:)),'CBFJointSD:TubeInput');
assert(norm(x(1:4))>sqrt(eps)&&norm(x(14:16))>sqrt(eps));x(1:4)=x(1:4)/norm(x(1:4));x(14:16)=x(14:16)/norm(x(14:16));
x(17:19)=x(17:19)-x(14:16)*(x(14:16)'*x(17:19));
end
function R=rotation(a)
v=a(2:4);R=(a(1)^2-v'*v)*eye(3)+2*v*v'+2*a(1)*[0,-v(3),v(2);v(3),0,-v(1);-v(2),v(1),0];
end
function yes=rotationUp(a)
R=rotation(a);yes=R(3,3)>0;
end
function c=quatProduct(a,b)
c=[a(1)*b(1)-a(2:4)'*b(2:4);a(1)*b(2:4)+b(1)*a(2:4)+cross(a(2:4),b(2:4))];
end
function out=selftest()
% Exact analytic hover: zero-width mass and exact state give a point tube.
p=struct('m',.762,'ml',.14,'J',[.02237568;.02985236;.0480374],'g',9.81,'L',2,'Tmin',0,'Tmax',20,'tauMax',ones(3,1));
C=struct('C',struct('p',p,'H',.025));x=[1;0;0;0;zeros(3,1);0;0;3;zeros(3,1);0;0;-1;zeros(3,1)];u=[(p.m+p.ml)*p.g;0;0;0];
A=propagate(x,u,C,[p.ml;p.ml],zeros(6,1));assert(norm(A.centerState19-x)<1e-12&&max(A.referenceErrorRadii)<1e-12);
% Unknown mass entirely outside nominal: exact translation at hover.
m=[.2;.3];B=propagate(x,u,C,m,zeros(6,1));k0=B.referenceOffset;
for mass=m(:).'
 dz=.5*C.C.H^2*(u(1)/(p.m+mass)-p.g);dv=C.C.H*(u(1)/(p.m+mass)-p.g);
 assert(abs(x(10)+dz-B.centerState19(10))<=B.referenceErrorRadii(1)+1e-14);
 assert(abs(dv-B.centerState19(13))<=B.referenceErrorRadii(2)+1e-14);
end
% Positive angular uncertainty must not disappear even at nominal hover.
E=propagate(x,u,C,[p.ml;p.ml],[0;0;0;1e-3;0;0]);
assert(E.referenceErrorRadii(4)>=1e-3&&E.cableSpeedUpper>0&&E.cableAccelerationDifferenceUpper>0);
% A tilted cable has a nonzero tangential acceleration and nonzero tube.
xv=x;theta=.1;xv(14:16)=[sin(theta);0;-cos(theta)];
V=propagate(xv,u,C,[p.ml;p.ml],zeros(6,1));
assert(V.cableSpeedUpper>0&&V.cableAccelerationDifferenceUpper>0);
% Reject use with nonzero translation-jump settings (different theorem).
CJ=C;CJ.C.terminalJumpBounds=[1e-4;0];rejected=false;
try,propagate(x,u,CJ,[p.ml;p.ml],zeros(6,1));catch ME,rejected=strcmp(ME.identifier,'CBFJointSD:TubeJumpUnsupported');end
assert(rejected,'CBFJointSD:TubeJumpTest');
out=struct('pointHover',true,'unknownMassOutsideNominal',true,'nonzeroAngularUncertaintyRetained',true, ...
 'nonHoverTubePositive',true,'unsupportedJumpRejected',true,'referenceOffset',k0,'outputFeedbackRecursiveFeasibilityCertified',false);disp(out);
end
