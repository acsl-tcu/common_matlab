function S=CBF_REAL_JOINT_SD_PHYSICAL_HOCBF_SLACK(D,x,O,raw,up,ranker,partMode,checkOnly)
% Physical sampled-data filter with common state-only hard conditions.
% Same analytic hard gate as STATE_SET. A continuous normalized steering
% deficit cost replaces the all-or-nothing high-order preference.
% All proposals (including the regularized linearized steering step) are
% evaluated by the unchanged nonlinear robust whole-hold gate.
% No claim of a viability domain / recursive feasibility. Constant mass
% in D.massInterval, bounded measurement error, exact ZOH, taut model.
if nargin<8,checkOnly=false;end
alpha=2; beta=2; H=D.H; p=D.p; e=D.errorBounds(:); J=D.J(:);
x=x(:); raw=raw(:); up=up(:);
lo=[p.Tmin;-p.tauMax(:)]; hi=[p.Tmax;p.tauMax(:)];
assert(numel(x)==19&&all(isfinite(x))&&all(isfinite(raw))&&all(isfinite(up)),'CBFPhysical:State','Invalid input.');
Q=x(1:4)/norm(x(1:4)); q=x(14:16)/norm(x(14:16)); w=x(5:7);
qd=cross(x(17:19),q); R=rotation(Q); b=R(:,3);
eb=2*sin(e(3)/2); eq=2*sin(e(4)/2); ew=e(6)/sqrt(min(J));
P=makeRows(D,x,q,O,partMode);
S=struct('safe',false,'result',[],'cost',Inf,'evaluations',0,'rawResult',[], ...
 'design',D,'prior',[],'guideAccepted',false,'commonFeasibleCandidates',0, ...
 'steeringPenalty',Inf,'combinedCost',Inf);
V=gate(raw);S.rawResult=V;S.evaluations=1;S.result=V;
if V.conditionalCandidateSafe
 S.commonFeasibleCandidates=1;S.safe=true;S.cost=0;
 S.steeringPenalty=steerPenalty(V);S.combinedCost=S.steeringPenalty;
 if S.steeringPenalty==0||checkOnly,return;end
end
if checkOnly,return;end
clipped=min(hi,max(lo,raw));hover=min(hi(1),max(lo(1),(p.m+mean(D.massInterval))*p.g));
damp=min(hi(2:4),max(lo(2:4),-2*J.*w));
U=[clipped,min(hi,max(lo,up)),[hover;clipped(2:4)],[clipped(1);damp]];
% Same two direction-informed proposals as the old candidate budget,
% now one regularized least-squares step and one unregularized
% successive projection step. G is a local approximate sensitivity;
% neither proposal is assumed safe or to solve the exact nonlinear QP.
if V.candidateInputBox&&~isempty(O)&&numel(V.guidePlanes)==3+3*numel(O)
 du=zeros(3,1);G=zeros(0,3);rhs=zeros(0,1);ts=(hi(2:4)-lo(2:4))/2;
 for k=6:(5+3*numel(O))
  if V.guideSuccessorRows(k)>=0||~isfinite(V.guideSuccessorRows(k)),continue;end
  Fp=V.guidePlanes(k-2);si=Fp.s+Fp.coordinateOffset;
  if abs(si)<1e-12
   gain=clipped(1)^2*mean(D.eta)/(p.m*p.L);r=6;
  else
   aa=clip(Fp.n'*q);
   gain=clipped(1)/(p.m*p.L)*(si+Fp.d*aa/sqrt(Fp.base+Fp.d*aa^2));r=4;
  end
  grad=gain*cross([0;0;1],R'*Fp.n)./J;
  if grad'*grad>1e-12
   du=du+max(0,-V.guideSuccessorRows(k)-grad'*du)/(grad'*grad)*grad;
   den=alpha^r*p.L;
   G(end+1,:)=(grad.*ts).'/den;rhs(end+1,1)=-V.guideSuccessorRows(k)/den; %#ok<AGROW>
  end
 end
 if ~isempty(G)
  dz=(eye(3)+G'*G)\(G'*rhs);
  U=[U,[clipped(1);clipped(2:4)+ts.*dz],[clipped(1);clipped(2:4)+du]];
 end
end
U=min(hi,max(lo,U));U=unique(U.','rows','stable').';
cost=ranker(U,clipped,lo,hi);[~,order]=sort(cost,'ascend');
for k=order(:).'
 % The steering penalty is nonnegative; no omitted candidate can
 % improve a finite incumbent once its original cost exceeds it.
 if S.safe&&isfinite(S.combinedCost)&&cost(k)>S.combinedCost,break;end
 if isequal(U(:,k),raw),continue;end
 V=gate(U(:,k));S.evaluations=S.evaluations+1;
 consider(V,cost(k));
end
% Ground candidate enrichment retained only when no hard-safe candidate
% was found. Do not add a solver/search on each cycle.
if ~S.safe && all(isfinite(S.result.successorRows(3:5))) && any(S.result.successorRows(3:5)<1e-9)
 Tv=min(hi(1),max(clipped(1),(p.m+max(D.massInterval))*p.g/max(.1,(q'*b)*q(3))));
 extra=[Tv Tv;min(hi(2:4),max(lo(2:4),up(2:4))),clipped(2:4)];
 extra=unique(extra.','rows','stable').';
 keep=~ismember(extra.',[U,raw].','rows');extra=extra(:,keep);
 if ~isempty(extra)
  cost=ranker(extra,clipped,lo,hi);[~,order]=sort(cost,'ascend');
  for k=order(:).'
   V=gate(extra(:,k));S.evaluations=S.evaluations+1;
   consider(V,cost(k));
  end
 end
end

 function pen=steerPenalty(V)
  % Dimensionless squared deficit: divide psi_r by alpha^r (metres)
  % then by physical cable length. No hard high-order membership.
  pen=0;
  for k=6:numel(V.guideSuccessorRows)
   a=V.guideSuccessorRows(k);
   if ~isfinite(a),pen=Inf;return;end
   if a>=0,continue;end
   Fp=V.guidePlanes(k-2);r=4;
   if abs(Fp.s+Fp.coordinateOffset)<1e-12,r=6;end
   pen=pen+(a/(alpha^r*p.L))^2;
  end
 end

 function consider(V,c)
  if ~isfinite(c),c=Inf;end
  if V.conditionalCandidateSafe
   S.commonFeasibleCandidates=S.commonFeasibleCandidates+1;
   pen=steerPenalty(V);j=c+pen;
   if ~S.safe || j<S.combinedCost || (j==S.combinedCost && c<S.cost)
    S.safe=true;S.result=V;S.cost=c;S.steeringPenalty=pen;S.combinedCost=j;
   end
  elseif ~S.safe && V.minBarrier>S.result.minBarrier
   S.result=V;
  end
 end

 function V=gate(u)
  nrow=2+3+3*numel(O);
  V=struct('candidateInput',u,'conditionalCandidateSafe',false,'candidateInputBox',false, ...
   'holdRows',-inf(nrow,1),'endpointRows',-inf(nrow,1),'successorRows',-inf(nrow,1),'initialRows',-inf(nrow,1), ...
   'angularPhysicalSlack',-Inf,'minBarrier',-Inf,'planes',P.planes([]),'nextInfo',[], ...
   'commonPsi1Rows',-inf(nrow,1),'outwardRows',false(nrow,1),'higherJetsEvaluated',false, ...
   'initialPointRefinements',0,'secondOrderRows',false(nrow,1), ...
   'guidePreferred',false,'guideSuccessorRows',-inf(nrow,1), ...
   'guideInitialRows',-inf(nrow,1),'guidePlanes',P.planes([]), ...
   'guideScore',-Inf,'commonOnlyRows',false(nrow,1));
  if any(~isfinite(u))||u(1)<=0||any(u<lo|u>hi),return;end
  V.candidateInputBox=true;T=u(1);tau=u(2:4);Ta=T/(p.m*p.L);
  % Energy estimate: d||sqrt(J)omega||/dt <= ||tau./sqrt(J)||.
  W=(norm(sqrt(J).*w)+e(6)+H*norm(tau./sqrt(J)))/sqrt(min(J));
  gyro=(max(J)-min(J))/(2*min(J));
  dw=ew+H*(norm(tau./J)+gyro*W^2);
  Bangle=min(pi,e(3)+H*W); Bchord=2*sin(Bangle/2);
  % ||qdot||' <= Ta. Refine by a self-consistent bound on q vs -b.
  % Each iteration maps a known upper bound to another known upper bound.
  v0=norm(qd)+e(5); Z=v0+H*Ta;
  delta0=acos(clip(-q'*b));
  for it=1:3
   angle=min(pi/2,delta0+e(3)+e(4)+H*(W+Z));
   Z=min(Z,v0+H*Ta*sin(angle));
  end
  Qangle=min(pi,e(4)+H*Z); Qchord=2*sin(Qangle/2);
  delta=min(pi,delta0+Bangle+Qangle);
  if delta>=pi/2,return;end % taut, positive tension domain
  Qa=hypot(Z^2,Ta*sin(delta)); % perpendicular normal/tangent terms
  % Body h, hdot, hdd lower bounds in inertial frame.
  ez=[0;0;1]; wd=(tau-cross(w,J.*w))./J;
  bv=cross(w,ez); ba=cross(wd,ez)+cross(w,bv);
  hq=b(3)-cosd(p.bodyDeg)-eb;
  vq=ez'*R*bv-ew-eb*norm(bv);
  aq=ez'*R*ba-Bchord*norm(ba)-(gyro+1)*(W+norm(w))*dw;
  % Cable h=-q_z-cos(gamma). Use signed interval of qdd_z.
  [ql,qu]=qddInterval(ez,q,b,qd,Z,Qchord,Bchord,Ta,Qa,H,e(5));
  hc=-q(3)-cosd(p.cableDeg)-eq;vc=-qd(3)-e(5);ac=-qu;
  [hq0,bq0,iq0,eq0]=rows(hq,vq,aq,alpha,beta,H);
  [hc0,bc0,ic0,ec0]=rows(hc,vc,ac,alpha,beta,H);
  V.holdRows(1:2)=[hq0;hc0];V.successorRows(1:2)=[bq0;bc0];V.initialRows(1:2)=[iq0;ic0];
  V.endpointRows(1:2)=[eq0;ec0];V.angularPhysicalSlack=min(hq0,hc0);
  V.commonPsi1Rows(1:2)=exp(-beta*H)*[vq+alpha*hq;vc+alpha*hc];
  V.guideSuccessorRows(1:2)=V.successorRows(1:2);
  V.guideInitialRows(1:2)=V.initialRows(1:2);
  guideMerit=-inf(nrow,1);
  guideMerit(1:2)=min([V.holdRows(1:2),V.successorRows(1:2),V.initialRows(1:2),V.commonPsi1Rows(1:2)],[],2);
  % One shared jet enclosure per input over the whole current hold.
  % Taylor coefficients here are derivatives at ANY point of the hold,
  % not a prediction or a truncated forward Taylor solution.
  higherJetsReady=false;initialJetsReady=false;
  % Geometry rows: evaluate the same candidate normals for both coordinates.
  chosen=zeros(nrow-2,1);guideChosen=chosen;
  for g=1:numel(P.groups)
   ix=P.groups{g}; best=-Inf; bi=ix(1); bestb=-Inf; besti=-Inf; bestout=false; bestlow=false;
   hardBest=-Inf;hardIdx=ix(1);hardVal=-inf(1,5);hardOut=false;hardLow=false;hardOnly=false;
   preferredVal=-inf(1,5);
   for j=ix
    F=P.planes(j);n=F.n;c=F.coordinateOffset;s=F.s;
    a0=clip(n'*q);aL=max(-1,a0-eq);aU=min(1,a0+eq);
    z0=n'*(x(8:10)-c*q);
    vhat=n'*qd;vL=vhat-e(5);vU=vhat+e(5);
    cap=max(s*[aL,aU]+sqrt(F.base+F.d*[aL,aU].^2));
    h0=z0-e(1)-abs(c)*eq-F.offset-cap;
    d0=s+F.d*[aL,aU]./sqrt(F.base+F.d*[aL,aU].^2);
    vv=n'*(x(11:13)-c*qd)-e(2)-abs(c)*e(5)-prodmax(d0,[vL,vU]);
    aL=max(-1,a0-Qchord);aU=min(1,a0+Qchord);
    ds=s+F.d*[aL,aU]./sqrt(F.base+F.d*[aL,aU].^2);
    % sigma'' >=0, and its maximum occurs at the smallest |a|.
    amin=max([0,aL,-aU]);
    d2=F.d*F.base/(F.base+F.d*amin^2)^(3/2);
    [qlo,qhi]=qddInterval(n,q,b,qd,Z,Qchord,Bchord,Ta,Qa,H,e(5));
    bl=max(-1,n'*b-Bchord);
    % Decouple center acceleration and support acceleration: valid
    % sufficient bound; coordinate choice changes interval dependency.
    az=Inf;
    for eta=D.eta(:).'
     coef=p.m*p.L*eta-c;
     az=min(az,T*eta*bl+min(coef*[qlo,qhi])-p.g*n(3));
    end
    aw=az-prodmax(ds,[qlo,qhi])-d2*min(Z,abs(vhat)+e(5)+H*Qa)^2;
    outward=false;lowOrder=false;
    % Common state-only set (h,psi1) is independent of the ZOH input.
    % When the true separation is nondecreasing throughout the hold, the
    % two state-only inequalities follow directly, without a high-order
    % jet. Otherwise evaluate the previous steering preference.
    vmin=min(vv,vv+H*aw);
    [h2,b2,i2,e2]=rows(h0,vv,aw,alpha,beta,H);
    if g<=3
     hh=h2;bb=b2;ii=i2;ee=e2;
     psi=exp(-beta*H)*(vv+alpha*h0);
    elseif h0>=1e-9 && vmin>=1e-9
     hh=qmin(h0,vv,.5*aw,H);ee=h0+H*vv+.5*H^2*aw;
     ii=min(h0,vv+alpha*h0);
     r=4;if abs(F.s+F.coordinateOffset)<1e-12,r=6;end
     bb=alpha^(r-1)*vmin; % positive certificate score, not psi_r
     psi=vmin+alpha*hh;outward=true;
    elseif vv>=1e-9 && min([h2,b2,i2])>=1e-9
     % Initial nonapproach is sufficient to retain the original early
     % approach policy. The actual safety proof is the full-hold psi2
     % condition, not the sign of vv alone. v may become negative later.
     hh=h2;bb=b2;ii=i2;ee=e2;
     psi=exp(-beta*H)*(vv+alpha*h0);lowOrder=true;
    else
     if ~higherJetsReady
      [qJet,bJet,pddJet]=higherJets(D,R,q,qd,w,tau,T,Z,Qchord,Bchord,dw,Qa);
      higherJetsReady=true;V.higherJetsEvaluated=true;
     end
     [hh,bb,ii,ee]=higherRows(D,F,h0,vv,aw,T,qJet,bJet,pddJet,alpha,H,partMode);
     psi=exp(-alpha*H)*(vv+alpha*h0);
     % The initial auxiliary inequalities are required only at s=0.
     % Whole-hold bounds remain mandatory for hh and bb. Refine only
     % when initial membership is the sole failing condition.
     if ii<1e-9 && hh>=1e-9 && bb>=1e-9
      if ~initialJetsReady
       D0=D;D0.H=0;
       [q0,b0,p0]=higherJets(D0,R,q,qd,w,tau,T,v0,eq,eb,ew,Qa);
       initialJetsReady=true;
      end
      [~,~,ii0]=higherRows(D0,F,h0,vv,aw,T,q0,b0,p0,alpha,0,partMode);
      ii=max(ii,ii0);V.initialPointRefinements=V.initialPointRefinements+1;
     end
    end
    merit=min([hh,bb,ii,psi]);if ~all(isfinite([hh,bb,ii,ee,psi])),merit=-Inf;end
    % State-only hard certificate, independent of all higher derivatives
    % and the sign of separation velocity. A valid guide certificate may
    % additionally improve a bound on the SAME h and psi1.
    if g<=3
     cv=[hh,bb,ii,ee,psi];
    else
     psimin=qmin(vv+alpha*h0,aw+alpha*vv,.5*alpha*aw,H);
     ch=h2;ce=e2;
     if isfinite(merit)&&merit>=1e-9
      ch=max(ch,hh);ce=max(ce,ee);psimin=max(psimin,psi);
     end
     cv=[ch,psimin,i2,ce,psimin];
    end
    hm=min(cv);if ~all(isfinite(cv)),hm=-Inf;end
    if hm>hardBest
     hardBest=hm;hardIdx=j;hardVal=cv;hardOut=outward;hardLow=lowOrder;hardOnly=merit<1e-9;
    end
    if merit>best || ((outward||lowOrder)&&merit>=1e-9)
     best=merit;bi=j;bestb=bb;besti=ii;bestout=outward;bestlow=lowOrder;
     preferredVal=cv;
    end
    if (outward||lowOrder)&&merit>=1e-9&&hm>=1e-9
     break; % existing successful low-cost preference
    end
   end
   row=g+2;guideMerit(row)=best;guideChosen(g)=bi;
   V.guideSuccessorRows(row)=bestb;V.guideInitialRows(row)=besti;
   if best>=1e-9 && min(preferredVal)>=1e-9
    cv=preferredVal;chosen(g)=bi;V.outwardRows(row)=bestout;V.secondOrderRows(row)=bestlow;
   else
    cv=hardVal;chosen(g)=hardIdx;V.outwardRows(row)=hardOut;V.secondOrderRows(row)=hardLow;
    V.commonOnlyRows(row)=hardOnly;
   end
   V.holdRows(row)=cv(1);V.successorRows(row)=cv(2);V.initialRows(row)=cv(3);
   V.endpointRows(row)=cv(4);V.commonPsi1Rows(row)=cv(5);
  end
  V.planes=P.planes(chosen);V.guidePlanes=P.planes(guideChosen);
  V.guideScore=min(guideMerit);V.guidePreferred=all(isfinite(guideMerit))&&V.guideScore>=1e-9;
  V.minBarrier=min([V.holdRows;V.successorRows;V.initialRows;V.commonPsi1Rows;V.endpointRows]);
  V.conditionalCandidateSafe=all(isfinite([V.holdRows;V.successorRows;V.initialRows;V.commonPsi1Rows;V.endpointRows]))&&V.minBarrier>=1e-9;
 end
end

function P=makeRows(D,x,q,O,partMode)
% Ground plus each currently observed obstacle x three complete shapes.
% A finite normal set proposes sufficient certificates, not exact distance.
planes=repmat(struct('n',[0;0;1],'offset',0,'s',0,'base',0,'d',0,'factor',1,'coordinateOffset',0),0,1);
groups=cell(3+3*numel(O),1);krow=0;
for i=0:numel(O)
 for k=1:3
  g=D.parts(k);assert(g.d>=0&&g.base(1,1)>0&&norm(g.base-g.base(1,1)*eye(3),'fro')<1e-12,'CBFPhysical:Shape','Unsupported shape.');
  c=D.referenceOffset;if partMode,c=g.s;end
  if i==0,N=[0;0;1];off=0;
  else
   d=x(8:10)-g.s*q-O(i).p(:);A=O(i).Q;B=g.base(1,1)*eye(3)+g.d*(q*q');
   assert(norm(A-A','fro')<1e-9&&all(eig(A)>0),'CBFPhysical:Obstacle','Invalid ellipsoid.');
   if norm(d)<1e-12,d=[0;0;1];end
   w=A\d;N=[d/norm(d),w/norm(w)];
   % One bounded support-direction improvement only if initial proposals
   % do not even certify instantaneous separation.
   v=d'*N-sqrt(sum(N.*(A*N),1))-sqrt(sum(N.*(B*N),1))-D.p.clear;
   if max(v)<0
    y=d;
    for j=1:12
     if norm(y)<1e-12,break;end
     n=y/norm(y);a=A*n;b=B*n;sp=d-a/sqrt(n'*a)-b/sqrt(n'*b);
     N(:,end+1)=n; %#ok<AGROW>
     if n'*sp>D.p.clear,break;end
     dv=sp-y;if dv'*dv<eps,break;end
     y=y+min(1,max(0,-y'*dv/(dv'*dv)))*dv;
    end
   end
   off=O(i).p(:)'*N+sqrt(sum(N.*(A*N),1))+D.p.clear;
  end
  krow=krow+1;groups{krow}=numel(planes)+(1:size(N,2));
  for j=1:size(N,2)
   planes(end+1)=struct('n',N(:,j),'offset',off(j),'s',g.s-c,'base',g.base(1,1),'d',g.d,'factor',1,'coordinateOffset',c); %#ok<AGROW>
  end
 end
end
P=struct('planes',planes,'groups',{groups});
end

function [l,u]=qddInterval(n,q,b,qd,Z,eq,eb,Ta,Qa,H,ev)
a=[max(-1,n'*q-eq),min(1,n'*q+eq)];
z=[max(-1,n'*b-eb),min(1,n'*b+eb)];
c=[max(-1,q'*b-eq-eb),min(1,q'*b+eq+eb)];
vmin=max(0,norm(qd)-ev-H*Qa);
r=product([vmin^2,Z^2],a);d=product(c,a);
l=max(-Qa,-r(2)-Ta*(z(2)-d(1)));
u=min(Qa,-r(1)-Ta*(z(1)-d(2)));
% Empty interval is a numerical/model diagnostic, never silently accepted.
assert(l<=u+1e-12,'CBFPhysical:Interval','Inconsistent acceleration interval.');
end
function p=product(a,b)
v=a(:)*b(:)';p=[min(v(:)),max(v(:))];
end
function v=prodmax(a,b)
z=product(a,b);v=z(2);
end
function [h,b,i,endh]=rows(h0,v,a,alpha,beta,H)
% h(s)>=h0+v*s+a*s^2/2, hdot(s)>=v+a*s.
% Require initial h and psi1, and HOCBF inequality for ALL s in hold.
h=qmin(h0,v,.5*a,H);endh=h0+H*v+.5*a*H^2;
i=min(h0,v+alpha*h0);
b=qmin(a+(alpha+beta)*v+alpha*beta*h0, ...
 (alpha+beta)*a+alpha*beta*v,.5*alpha*beta*a,H);
end
function z=qmin(a,b,c,H)
z=min(a,a+b*H+c*H^2);
if c>0,t=min(H,max(0,-b/(2*c)));z=min(z,a+b*t+c*t^2);end
end
function y=clip(x),y=min(1,max(-1,x));end
function R=rotation(Q)
v=Q(2:4);K=[0 -v(3) v(2);v(3) 0 -v(1);-v(2) v(1) 0];R=(Q(1)^2-v'*v)*eye(3)+2*(v*v')+2*Q(1)*K;
end


function [Q,B,P]=higherJets(D,R,q,v,w,tau,T,Z,qch,bch,dw,Qa)
% Interval Taylor jets at an arbitrary instant in the certified hold.
% Each coefficient encloses f^(k)/k!, by repeated Leibniz product rules.
% Original equations: q''=-||q'||^2 q-T/mu*(b-(q'*b)q).
% pL''=eta*(T*(q'*b)-mu*||q'||^2)*q-g*e3.
J=D.J(:);mu=D.mu;Ta=T/mu;H=D.H;e=D.errorBounds;
Q=zeros(3,7,2);V=Q;W=Q;A=Q;C=Q;B=Q;
Q=jset(Q,0,max(-1,min(1,ibox(q,qch))));
V=jset(V,0,ibox(v,e(5)+H*Qa));W=jset(W,0,ibox(w,dw));
A=jset(A,0,max(-1,min(1,ibox(R(:,1),bch))));
C=jset(C,0,max(-1,min(1,ibox(R(:,2),bch))));
B=jset(B,0,max(-1,min(1,ibox(R(:,3),bch))));
QB=zeros(1,7,2);VV=QB;
for k=0:4
 cb=sum(jprod(Q,B,k),1);cv=sum(jprod(V,V,k),1);
 if k==0,cb=max(-1,min(1,cb));cv=max(0,min(Z^2,cv));end
 QB=jset(QB,k,cb);VV=jset(VV,k,cv);
 JJ=W.*reshape(J,3,1,1);
 tt=zeros(3,1);if k==0,tt=tau;end
 W=jset(W,k+1,iscale(ibox(tt,0)+ineg(jcross(W,JJ,k)),1./(J*(k+1))));
 A=jset(A,k+1,iscale(jprod(C,W(3,:,:),k)+ineg(jprod(B,W(2,:,:),k)),1/(k+1)));
 C=jset(C,k+1,iscale(jprod(B,W(1,:,:),k)+ineg(jprod(A,W(3,:,:),k)),1/(k+1)));
 B=jset(B,k+1,iscale(jprod(A,W(2,:,:),k)+ineg(jprod(C,W(1,:,:),k)),1/(k+1)));
 Q=jset(Q,k+1,iscale(jget(V,k),1/(k+1)));
 acc=ineg(jprod(Q,VV,k))+iscale(jprod(Q,QB,k)+ineg(jget(B,k)),Ta);
 V=jset(V,k+1,iscale(acc,1/(k+1)));
end
Q=jset(Q,6,iscale(jget(V,5),1/6));
P=zeros(3,5,2);
% Use interval subtraction, not endpoint-wise subtraction.
a=T.*QB+(-mu).*VV(:,:,[2 1]);
eta=[min(D.eta),max(D.eta)];
for k=0:4
 z=imul(jprod(Q,a,k),eta);
 if k==0,z(3,:)=z(3,:)-D.p.g;end
 P=jset(P,k,z);
end
end

function [h,b,i,endh]=higherRows(D,F,h0,v0,alow,T,Q,B,P,lambda,H,partMode)
% Body/cable-center clearance has torque authority at order 4 near hover,
% load clearance at order 6. T is constant ONLY during the current hold.
si=F.s+F.coordinateOffset;r=4;if abs(si)<1e-12,r=6;end
n=F.n;c=F.coordinateOffset;
a=zeros(1,7,2);
for k=0:r,a=jset(a,k,sum(iscale(jget(Q,k),n),1));end
s=zeros(1,7,2);
if F.d>0
 aa=jget(a,0);amin=max([0,aa(1),-aa(2)]);amax=max(abs(aa));
 s=jset(s,0,sqrt(F.base+F.d*[amin^2,amax^2]));
 for k=1:r
  z=F.d*jprod(a,a,k);
  if k>=2,z=z+ineg(jprod(s(:,2:k,:),s(:,2:k,:),k-2));end
  v=jget(s,0);s=jset(s,k,imul(z,[1/(2*v(2)),1/(2*v(1))]));
 end
else,s=jset(s,0,ibox(sqrt(F.base),0));end
d=zeros(1,r+1);d(1:2)=[h0,v0];
for k=2:r
 qk=iscale(jget(Q,k),factorial(k));
 if partMode
  z=iscale(jget(P,k-2),factorial(k-2))+iscale(qk,-c);
 else
  % Affine in mass inverse: take hull of both endpoints, preserving eta
  % dependence between thrust and cable acceleration for each endpoint.
  bt=iscale(jget(B,k-2),T*factorial(k-2));z=[inf(3,1),-inf(3,1)];
  for eta=D.eta(:).'
   u=iscale(bt,eta)+iscale(qk,D.mu*eta-c);
   z=[min(z(:,1),u(:,1)),max(z(:,2),u(:,2))];
  end
  if k==2,z(3,:)=z(3,:)-D.p.g;end
 end
 hd=sum(iscale(z,n),1)+iscale(jget(a,k),-F.s*factorial(k))+iscale(jget(s,k),-factorial(k));
 d(k+1)=hd(1);
end
d(3)=max(d(3),alow);
h=qmin(h0,v0,.5*d(3),H);endh=h0+H*v0+.5*d(3)*H^2;
% Precomputed binomial table, no general combinatorial calls in the hot path.
bin=[1 0 0 0 0 0 0;1 1 0 0 0 0 0;1 2 1 0 0 0 0;1 3 3 1 0 0 0; ...
 1 4 6 4 1 0 0;1 5 10 10 5 1 0;1 6 15 20 15 6 1];
i=Inf;
for j=0:r-1
 v=sum(bin(j+1,1:j+1).*lambda.^(j:-1:0).*d(1:j+1));
 i=min(i,v);
end
v=sum(bin(r+1,3:r+1).*lambda.^(r-2:-1:0).*d(3:r+1));
% Use the h and hdot lower polynomials for the two lowest derivatives.
b=qmin(v+lambda^r*h0+r*lambda^(r-1)*v0, ...
 lambda^r*v0+r*lambda^(r-1)*d(3),.5*lambda^r*d(3),H);
end

function a=ibox(v,r),a=[v-r,v+r];end
function a=ineg(b),a=-b(:,[2 1]);end
function a=iscale(b,c),a=imul(b,[c,c]);end
function a=imul(b,c)
v=[b(:,1).*c(:,1),b(:,1).*c(:,2),b(:,2).*c(:,1),b(:,2).*c(:,2)];
a=[min(v,[],2),max(v,[],2)];
end
function a=jget(b,k),a=reshape(b(:,k+1,:),size(b,1),2);end
function a=jset(a,k,b),a(:,k+1,:)=reshape(b,size(a,1),1,2);end
function v=jprod(a,b,k)
al=a(:,1:k+1,1);au=a(:,1:k+1,2);bl=b(:,k+1:-1:1,1);bu=b(:,k+1:-1:1,2);
x=cat(3,al.*bl,al.*bu,au.*bl,au.*bu);
v=[sum(min(x,[],3),2),sum(max(x,[],3),2)];
end
function v=jcross(a,b,k)
v=jprod(a([2 3 1],:,:),b([3 1 2],:,:),k)+ineg(jprod(a([3 1 2],:,:),b([2 3 1],:,:),k));
end
