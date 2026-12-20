function [u,kind,ok,diag,timing]=CBF_ARPI_FLIGHT_INPUT(B,j,z,a,raw,previous,mode,P)
% Same safety certificate. A: reduced convex projection with full gate.
% D1: existing polynomial objective search (nonconvex, no global claim).
% Every non-backup input passes the original gate.
% P may be the already generated 4x25 coefficient matrix or a lazy callback.
timing=struct('coefficientMs',0,'mexGateMs',0,'matlabGateMs',0,'rayCapMs',0,'objectiveMs',0,'mexCalls',0,'matlabCalls',0,'rayCalls',0,'objectiveCalls',0,'prepareMs',0,'screenMs',0,'screenAll',false,'endpointNativeUsed',false,'endpointExactRows',NaN,'endpointSkippedRows',NaN,'endpointNativeMs',0,'screenMarginLowerBound',NaN,'coefficientDetail',[],'nativeSelectionMs',0,'nativeSelectionUsed',false,'nativeSelectionFallback',false);
c=B.C{j};g=B.gate{j};trim=[(c.m+B.currentMass)*norm(a+[0;0;c.g]);0;0;0];
backup=trim+c.K*z;u=nan(4,1);ok=false;kind=0;diag=nan(6,1);checks=0;useMex=isfield(B,'inputBackend')&&strcmp(B.inputBackend,'mex');
if any(~isfinite([z;a;backup]))||~ismember(mode,[1,2]),return;end
if any(abs(backup-trim)+c.DU>c.ct+1e-12)||any(backup-c.DU<c.lo)||any(backup+c.DU>c.hi),return;end
u=backup;kind=2;ok=true;
if any(~isfinite(raw)),return;end
raw=raw(:);previous=previous(:);
% Cache state-only terms, also used for all subsequent candidate checks.
tp=tic;az=c.A*z;h0=abs(z)+c.E+g.qerr+c.tail*sum(g.derr)+g.rem;
% Only direct raw command: a conservative bound can certify ALL rows.
% If any block is inconclusive, retain the original exact path (including
% original independent MATLAB gate and boundary arithmetic for changed input).
runtimeNative=useMex&&isfield(B,'runtimeKernel')&&B.runtimeKernel&&isfield(B,'nativeInputBank');
if runtimeNative&&all(isfinite(raw))
 ts=tic;dv=raw-trim;
 if all(abs(dv)+c.DU<=c.ct)&&all(raw-c.DU>=c.lo)&&all(raw+c.DU<=c.hi)
  % Hold and input checks retain the original MATLAB arithmetic. Only the
  % endpoint rows move to the packed, conservative native direct gate.
  f=az+c.B*dv;hh=h0+c.tail*sum(abs(f));
  for ell=1:9,hh=hh+abs(c.Q(:,:,ell)*f);end
  hm=min(c.h-hh);
  if isfinite(hm)&&hm>=1e-10
   pack=B.nativeInputBank{j};tm=tic;
   [pass,ed]=CBF_ARPI_RUNTIME_KERNEL_MEX(5,pack.args{1:3},pack.groups,pack.gs,z,dv);
   timing.endpointNativeMs=1000*toc(tm);
   if pass==1&&all(isfinite(ed))&&ed(1)>=1e-7&&sum(ed(2:3))==numel(g.b)
    u=raw;kind=1;diag=[hm;ed(1);1;1;0;0];
    timing.endpointNativeUsed=true;timing.endpointSkippedRows=ed(2);timing.endpointExactRows=ed(3);
    timing.screenAll=ed(3)==0;timing.screenMarginLowerBound=ed(1);
    timing.screenMs=1000*toc(ts);timing.prepareMs=1000*toc(tp);return;
   end
  end
 end
 timing.screenMs=1000*toc(ts);
end
if ~runtimeNative
if useMex&&isfield(g,'screenL')&&all(isfinite(raw))
 ts=tic;dv=raw-trim;
 if all(abs(dv)+c.DU<=c.ct)&&all(raw-c.DU>=c.lo)&&all(raw+c.DU<=c.hi)
  ubnd=g.screenL*abs(z)+g.screenU*abs(dv)+g.screenB;
  ubnd=ubnd+1e-12*(1+abs(ubnd));
  if all(isfinite(ubnd))&&max(ubnd)<=1-1e-7-1e-9
   f=az+c.B*dv;hh=h0+c.tail*sum(abs(f));
   for ell=1:9,hh=hh+abs(c.Q(:,:,ell)*f);end
   hm=min(c.h-hh);
   if isfinite(hm)&&hm>=1e-10
    u=raw;kind=1;diag=[hm;1-max(ubnd);1;1;0;0];timing.screenAll=true;timing.screenMarginLowerBound=diag(2);timing.screenMs=1000*toc(ts);timing.prepareMs=1000*toc(tp);return;
   end
  end
 end
 timing.screenMs=1000*toc(ts);
end
end
lz=g.L*z;timing.prepareMs=1000*toc(tp);
[pass,d]=admit(raw);if pass
 if useMex,[verified,d]=admitMatlab(raw-trim);assert(verified,'CBF:RpiMexMismatch','Native direct selection failed MATLAB gate');end
 u=raw;kind=1;diag=[d;checks;1;0;0];return;
end
lb=max(c.lo+c.DU,trim-c.ct+c.DU);ub=min(c.hi-c.DU,trim+c.ct-c.DU);
box=min(ub,max(lb,raw));scale=(c.hi-c.lo)/2;
if any(~isfinite(scale))||any(scale<=0),return;end
if mode==2
 if isa(P,'function_handle'),tc=tic;P=P();timing.coefficientMs=1000*toc(tc);end
 if isstruct(P)&&all(isfield(P,{'matrix','timing'})),timing.coefficientDetail=P.timing;P=P.matrix;end
 if ~isequal(size(P),[4,25])||any(~isfinite(P(:))),return;end
 base=P*basis(raw);J=basisJac(box);
 rs=max([sqrt(sum((P*J.*scale').^2,2)),abs(base),1e-8*ones(4,1)],[],2);
 if any(~isfinite([base;rs])),return;end
end
best=objective(backup);initial=best;
if ~isfinite(best),return;end
% Native A/D1 proposal. The original direct-input fast path above remains
% lazy: D1 coefficients are never generated for an already admissible raw.
% A native kind=2 is NOT a new certificate for backup; retain the feedback
% theorem and original fallback below. Never apply an unverified proposal.
if useMex&&isfield(B,'nativeInputBank')&&numel(previous)==4&&all(isfinite(previous))
 pack=B.nativeInputBank{j};Pnative=zeros(4,25);if mode==2,Pnative=P;end
 tm=tic;
 [candidate,nativeKind,~]=CBF_ARPI_INPUT_SELECTION_MEX(pack.args{:},z,trim,raw,backup,pack.groups,pack.gs,previous,Pnative.',mode);
 timing.nativeSelectionMs=1000*toc(tm);
 if nativeKind==1||nativeKind==3
  [verified,margin]=CBF_ARPI_CHECK_INPUT_CANDIDATE(c,g,z,trim,candidate);
  co=objective(candidate);
  if verified&&isfinite(co)&&co<=best+1e-12*max(1,abs(best))&& ...
      (nativeKind~=1||isequal(candidate,raw))
   u=candidate;kind=nativeKind;diag=[margin(1:2);checks;NaN;initial;co];
   timing.nativeSelectionUsed=true;return;
  end
 end
 % A failed numerical proposal cannot disable the original certified path.
 timing.nativeSelectionFallback=true;
end
[anchor,~]=admit(backup);
% In A, solve the four-variable convex minimum-change problem first.
% The backup anchor is already certified. Reduced cuts are necessary
% conditions of the full gate; a converged feasible projection is optimal
% to numerical tolerance for the cut problem. Strict numerical guards
% below are not a new physical constraint. If the bounded numerical
% solve cannot certify a candidate, retain the original safe search.
if mode==1&&anchor
 [candidate,converged]=projectA();
 if converged
  [accepted,vd]=admit(candidate);
  if accepted&&objective(candidate)<=best+1e-12*max(1,abs(best))
   if useMex
    [accepted,vd]=admitMatlab(candidate-trim);
    if ~accepted,converged=false;end
   end
   if converged
    u=candidate;kind=3;diag=[vd;checks;NaN;initial;objective(candidate)];return;
   end
  end
 end
end
% Backup is certified by feedback theorem even when the enlarged estimate
% box test fails. Only use convex bisection when anchor passes that test.
% Try clipped previous input as a second possible direction, if available.
T=box;
if numel(previous)==4&&all(isfinite(previous))
 pp=min(ub,max(lb,previous));
 if norm((pp-box)./scale)>1e-10,T(:,end+1)=pp;end
end
for k=1:size(T,2)
 target=T(:,k);direction=target-backup;
 if norm(direction./scale)<1e-12,continue;end
 [yes,dd]=admit(target);alpha=0;
 if yes
  alpha=1;
 elseif anchor
  % All inequalities in admit are convex in the held command.
  % Fixed iteration count; retain only explicitly admitted lower endpoint.
  % Endpoint inequalities are affine on this ray. Compute the grid
  % upper index once, then binary search only the small hold envelope.
  % Verify both adjacent grid points using the complete original gate.
  [alpha,rayOK]=rayGrid(direction);
  if ~rayOK
   % Numerical boundary discrepancy: retain the original R3 decision.
   L=0;R=1;
   for q=1:9
    mid=(L+R)/2;[yes,dm]=admit(backup+mid*direction);
    if yes,L=mid;dd=dm;else,R=mid;end
   end
   alpha=L;
  end
 else
  % No assumption of ray monotonicity if the robust box anchor fails.
  % Check fixed candidates explicitly; do not claim the whole ray is safe.
  for f=[.75,.5,.25,.125]
   [yes,dm]=admit(backup+f*direction);
   if yes,consider(backup+f*direction,dm,f);end
  end
 end
 if alpha<=0,continue;end
 if anchor
  if mode==1
   dr=direction./scale;alphaA=min(alpha,max(0,sum(dr.*((raw-backup)./scale))/sum(dr.^2)));
   trials=alphaA;
  else
   % Bounded polynomial objective sampling on an admitted segment.
   % Include the endpoint, no unconstrained nonlinear solver.
   trials=alpha*(1:8)/8;
  end
 else
  trials=alpha;
 end
 % Score first, recheck the winner for numerical safety.
 V=backup+direction*trials;cost=objective(V);
 [~,order]=sort(cost);
 for ii=order
  if cost(ii)>=best-1e-12*max(1,abs(best)),break;end
  [yes,dm]=admit(V(:,ii));
  if yes,consider(V(:,ii),dm,trials(ii));break;end
 end
end
% Bounded coordinate refinement around the best certified command.
% This permits coupled D1 residual improvements off the nominal ray.
% Same 24 candidates and gate for A/D1; only the objective differs.
center=u;V=repmat(center,1,24);ii=0;
for ax=1:4
 for edge=[lb(ax),ub(ax)]
  for frac=[.25,.5,1]
   ii=ii+1;V(ax,ii)=center(ax)+frac*(edge-center(ax));
  end
 end
end
cost=objective(V);[~,order]=sort(cost);
for ii=order(1:4)
 if cost(ii)>=best-1e-12*max(1,abs(best)),break;end
 [yes,dm]=admit(V(:,ii));if yes,consider(V(:,ii),dm,NaN);break;end
end
% Always independently recheck selected non-backup command with MATLAB gate.
if useMex&&kind~=2
 [verified,vd]=admitMatlab(u-trim);
 assert(verified,'CBF:RpiMexMismatch','Native selection failed independent MATLAB gate');
 diag(1:2)=vd;
end
diag(3)=checks;diag(5)=initial;diag(6)=best;
 function [cmd,good]=projectA()
  % Coordinates y=(u-trim)./scale. Objective is ||y-y0||^2.
  % Hold envelope is convex piecewise affine. Its subgradient at a
  % violating y is a valid supporting inequality for every feasible y.
  y0=(raw-trim)./scale;anchorY=(backup-trim)./scale;
  low=(lb-trim)./scale;high=(ub-trim)./scale;
  C=[eye(4);-eye(4)];rhs=[high;-low];
  BB=c.B.*scale.';QB=zeros(16,4,9);qa=zeros(16,9);
  for k=1:9,QB(:,:,k)=c.Q(:,:,k)*BB;qa(:,k)=c.Q(:,:,k)*az;end
  y=min(high,max(low,y0));cmd=backup;good=false;
  for k=1:16
   f=az+BB*y;qf=zeros(16,9);
   for ell=1:9,qf(:,ell)=qa(:,ell)+QB(:,:,ell)*y;end
   hs=c.h-h0-c.tail*sum(abs(f))-sum(abs(qf),2);
   ev=lz+g.U*(scale.*y);es=1-abs(ev)-g.b;
   if min(hs)>=1e-10&&min(es)>=1e-7
    cmd=trim+scale.*y;good=true;return;
   end
   for i=find(hs<1e-10).'
    co=c.tail*(sign(f).'*BB);cs0=c.tail*(sign(f).'*az);
    for ell=1:9
     sg=sign(qf(i,ell));co=co+sg*QB(i,:,ell);cs0=cs0+sg*qa(i,ell);
    end
    C(end+1,:)=co;rhs(end+1,1)=c.h(i)-h0(i)-cs0-2e-10; %#ok<AGROW>
   end
   [~,ii]=mink(es,min(8,numel(es)));
   for i=ii(:).'
    if es(i)<1e-7
     sg=sign(ev(i));C(end+1,:)=sg*(g.U(i,:).*scale.'); %#ok<AGROW>
     rhs(end+1,1)=1-g.b(i)-sg*lz(i)-1.001e-7; %#ok<AGROW>
    end
   end
   [y,success]=smallProjection(y0,C,rhs,anchorY);
   if ~success,return;end
  end
 end
 function [alpha,good]=rayGrid(direction)
  alpha=0;good=false;v0=backup-trim;
  tc=tic;
  if useMex
   cap=CBF_ARPI_GATE_MEX(lz,g.U,g.b,v0,direction);
  else
   cap=CBF_ARPI_RAY_CAP(lz,g.U,g.b,v0,direction);
  end
  timing.rayCapMs=timing.rayCapMs+1000*toc(tc);timing.rayCalls=timing.rayCalls+1;
  if ~isscalar(cap)||~isfinite(cap)||cap<0,return;end
  % R3 binary search returns the largest feasible multiple of 1/512,
  % strictly below 1 when the target has already failed admission.
  M=512;R=min(M-1,max(0,floor(M*min(1,cap))));
  L=0;
  % The hold envelope is convex; anchor passed the full original gate.
  % Search its prefix without evaluating the large endpoint matrix.
  f0=az+c.B*v0;fd=c.B*direction;
  Q0=zeros(16,9);Qd=Q0;
  for ell=1:9,Q0(:,ell)=c.Q(:,:,ell)*f0;Qd(:,ell)=c.Q(:,:,ell)*fd;end
  while L<R
   mid=floor((L+R+1)/2);a1=mid/M;
   h=h0+c.tail*sum(abs(f0+a1*fd))+sum(abs(Q0+a1*Qd),2);
   if all(isfinite(h))&&min(c.h-h)>=1e-10,L=mid;else,R=mid-1;end
  end
  alpha=L/M;
  [loOK,~]=admit(backup+alpha*direction);
  [hiOK,~]=admit(backup+((L+1)/M)*direction);
  good=loOK&&~hiOK;
 end
 function consider(candidate,dg,alpha)
  co=objective(candidate);
  if isfinite(co)&&co<best-1e-12*max(1,abs(best))
   best=co;u=candidate;kind=3;diag=[dg;checks;alpha;initial;best];
  end
 end
 function cost=objective(V)
  tc=tic;cost=sum(((V-raw)./scale).^2,1);
  if mode==2
   cost=sum(((P*basis(V)-base)./rs).^2,1)+1e-6*cost;
  end
  timing.objectiveMs=timing.objectiveMs+1000*toc(tc);timing.objectiveCalls=timing.objectiveCalls+1;
 end
 function [yes,dg]=admit(cmd)
  checks=checks+1;yes=false;dg=[-Inf;-Inf];v=cmd-trim;
  if any(~isfinite(cmd))||any(abs(v)+c.DU>c.ct)||any(cmd-c.DU<c.lo)||any(cmd+c.DU>c.hi),return;end
  if useMex
   tc=tic;dg=CBF_ARPI_GATE_MEX(v,az,c.B,h0,c.tail,c.Q,c.h,lz,g.U,g.b);
   timing.mexGateMs=timing.mexGateMs+1000*toc(tc);timing.mexCalls=timing.mexCalls+1;
   % Near decision boundaries use original arithmetic and tolerances.
   if abs(dg(1)-1e-10)<=1e-9||abs(dg(2)-1e-7)<=1e-9
    [yes,dg]=admitMatlab(v);return;
   end
   yes=dg(1)>=1e-10&&dg(2)>=1e-7;return;
  end
  [yes,dg]=admitMatlab(v);
 end
 function [yes,dg]=admitMatlab(v)
  tc=tic;yes=false;dg=[-Inf;-Inf];
  f=az+c.B*v;h=h0+c.tail*sum(abs(f));
  for l=1:9,h=h+abs(c.Q(:,:,l)*f);end
  dg(1)=min(c.h-h);
  if dg(1)<1e-10
   timing.matlabGateMs=timing.matlabGateMs+1000*toc(tc);timing.matlabCalls=timing.matlabCalls+1;return;
  end
  dg(2)=1-max(abs(lz+g.U*v)+g.b);yes=dg(2)>=1e-7;
  timing.matlabGateMs=timing.matlabGateMs+1000*toc(tc);timing.matlabCalls=timing.matlabCalls+1;
 end
end
function V=basis(z)
t=z(1,:);a=z(2,:);b=z(3,:);c=z(4,:);o=ones(size(t));Q=[o;a;b;c;a.^2;b.^2;c.^2;a.*b;a.*c;b.*c];V=[Q;t.*Q;t.^2.*Q(1:4,:);t.^3];
end
function J=basisJac(z)
t=z(1);a=z(2);b=z(3);c=z(4);o=1;n=0;Q=[o;a;b;c;a.^2;b.^2;c.^2;a.*b;a.*c;b.*c];dQ=[n,n,n;o,n,n;n,o,n;n,n,o;2*a,n,n;n,2*b,n;n,n,2*c;b,a,n;c,n,a;n,c,b];J=[[zeros(10,1);Q;2*t*Q(1:4);3*t^2],[dQ;t*dQ;t^2*dQ(1:4,:);zeros(1,3)]];
end

function [y,ok]=smallProjection(y0,C,b,anchor)
% Feasible primal active set for identity-Hessian strictly convex QP.
% No additional toolbox. All rows normalized to avoid scale-dependent
% blocking tests. Bounded iterations; caller rechecks the original gate.
lens=sqrt(sum(C.^2,2));ok=false;y=anchor;
if any(lens<1e-14 & b<0),return;end
keep=lens>=1e-14;C=C(keep,:)./lens(keep);b=b(keep)./lens(keep);
W=zeros(0,1);
if any(C*y-b>1e-9),return;end
for k=1:80
 grad=y-y0;
 if isempty(W)
  d=-grad;lam=[];
 else
  A=C(W,:);M=A*A.';
  if rcond(M)<1e-12,return;end
  lam=-(M\(A*grad));d=-grad-A.'*lam;
 end
 if norm(d)<=1e-10*max(1,norm(grad))
  if ~isempty(W)&&min(lam)<-1e-9
   [~,i]=min(lam);W(i)=[];continue;
  end
  if any(C*y-b>1e-8),return;end
  if ~isempty(W)&&norm(grad+C(W,:).'*lam)>1e-8*max(1,norm(grad)),return;end
  ok=true;return;
 end
 cd=C*d;sl=b-C*y;cd(W)=0;
 ii=find(cd>1e-12*max(1,norm(d)));
 alpha=1;j=0;
 if ~isempty(ii)
  [r,i]=min(max(0,sl(ii))./cd(ii));
  if r<1-1e-12,alpha=r;j=ii(i);end
 end
 y=y+alpha*d;
 if j>0
  if numel(W)>=4,return;end
  W(end+1,1)=j;
 end
end
end
