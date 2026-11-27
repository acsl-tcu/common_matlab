function out=CBF_ID3_SD_BOUND_REV96(a,lo,hi,H,nslab,varargin)
% REV96: interval Taylor enclosure for fixed CENTER cable-only geometry.
% All inputs in the local box are held constants. No estimator-error tube.
% Normalized initial quaternion and cable direction; exact real polynomial
% model on unit manifold, equivalent to original continuous taut-link RHS.
% Conditional on binary64 nearest rounding and no under/overflow pathology.
% Returns one-sided bounds of d/dt of each final HOCBF stage; fail closed.
assert(isequal(size(lo),[3 1])&&isequal(size(hi),[3 1])&&all(lo<=hi));
assert(H>0&&ismember(nslab,[0 1 2 4 8 16]));
assert(strcmp(char(a.o.mode),'CENTER')&&a.o.cableObstacleEnabled&&~a.o.droneSphereEnabled&&~a.o.loadSphereEnabled&&~a.o.tensionEnabled&&a.o.extras,'REV96:Scope');
X=iv(a.y(:));X(1:4,:)=idiv(X(1:4,:),isqrt(inorm2(X(1:4,:))));X(14:16,:)=idiv(X(14:16,:),isqrt(inorm2(X(14:16,:))));
U=[lo,hi];tau=[U(2:3,:);iv(a.tz)];nu=U(1,:);P=a.P;
if nslab==0
    ini=stagejet(statejet(X,nu,tau,P,5),a);assert(isequal(ini.names,a.z.names));
    out=struct('initial',{ini.val},'lambda',ini.lambda,'slopeLower',ini.slope(:,1),'slopeUpper',ini.slope(:,2));
    if ~isempty(varargin),out=finish(out,H,varargin{1});end
    return;
end
% Picard box: inclusion X+[0,H]F(Z,U) strictly inside Z establishes tube.
Z=inflate(hull(X,ia(X,im([0,H],rhs({X},nu,tau,P,0)))));
inc=false;
for k=1:24
    V=hull(X,ia(X,im([0,H],rhs({Z},nu,tau,P,0))));
    if all(V(:,1)>Z(:,1)&V(:,2)<Z(:,2)),inc=true;break;end
    Z=inflate(V);
end
assert(inc,'REV96:Picard','No validated Picard inclusion on the trial box.');picardIterations=k;
% Use initial-state Taylor coefficients through degree 3 and interval
% degree-4 remainder evaluated on the Picard tube; intersect with Z.
C=statejet(X,nu,tau,P,3);R=statejet(Z,nu,tau,P,4);nr=numel(a.z.names);
L=inf(nr,1);Umax=-inf(nr,1);initial=stagejet(statejet(X,nu,tau,P,5),a);
assert(isequal(initial.names,a.z.names),'REV96:Names');
for j=1:nslab
    t0=im(iv(H),iv((j-1)/nslab));t1=im(iv(H),iv(j/nslab));tt=[max(0,t0(1)),min(H,t1(2))];
    Y=R{5};for k=4:-1:1,Y=ia(C{k},im(tt,Y));end
    Y=[max(Y(:,1),Z(:,1)),min(Y(:,2),Z(:,2))];assert(all(Y(:,1)<=Y(:,2)),'REV96:Tube');
    st=stagejet(statejet(Y,nu,tau,P,5),a);
    L=min(L,st.slope(:,1));Umax=max(Umax,st.slope(:,2));
end
out=struct('slopeLower',L,'slopeUpper',Umax,'initial',{initial.val},'lambda',initial.lambda,'picardIterations',picardIterations,'slabs',nslab);
out=finish(out,H,L);
end
function out=finish(out,H,L)
% Lower envelope psi_r(s) >= psi_r(0)-M*s, M=max(0,-L).
% A: margin M*H. B: max(0,(M*J-psi_(r-1)(0))/I), with exact
% positive weighted integrals I=integral exp(lambda*s), J=integral s*exp(lambda*s).
% Proof check uses interval point initial stages, NOT QP residual tolerance.
nr=numel(out.initial);out.marginA=zeros(nr,1);out.marginB=zeros(nr,1);out.gateA=false(nr,1);out.gateB=false(nr,1);out.lowerOK=false(nr,1);out.gateALower=zeros(nr,1);out.gateBLower=zeros(nr,1);
for j=1:nr
    v=out.initial{j};M=iv(max(0,-L(j)));[I,J]=weighted(H,out.lambda(j));
    ma=im(M,iv(H));mb=idiv(isub(im(M,J),v(end-1,:)),I);
    out.marginA(j)=max(0,ma(2));out.marginB(j)=max(0,mb(2));
    pa=isub(v(end,:),ma);pb=isub(ia(v(end-1,:),im(v(end,:),I)),im(M,J));
    out.lowerOK(j)=all(v(1:end-1,1)>=0);out.gateALower(j)=pa(1);out.gateBLower(j)=pb(1);
    out.gateA(j)=out.lowerOK(j)&&pa(1)>=0;out.gateB(j)=out.lowerOK(j)&&v(end,1)>=0&&pb(1)>=0;
end
end
function [I,J]=weighted(H,k)
% Positive-series enclosure; tail <= twice first omitted term when k*H<=1.
x=im(iv(k),iv(H));assert(x(1)>=0&&x(2)<=1,'REV96:WeightedRange');a=iv(1);I=iv(0);J=iv(0);
for n=0:16
    I=ia(I,idiv(a,iv(n+1)));J=ia(J,idiv(a,iv(n+2)));a=idiv(im(a,x),iv(n+1));
end
rI=im(iv(2),idiv(a,iv(18)));rJ=im(iv(2),idiv(a,iv(19)));
I=im(iv(H),ia(I,[0,rI(2)]));J=im(isq(iv(H)),ia(J,[0,rJ(2)]));
end
function C=statejet(X,nu,tau,P,N)
C=cell(1,N+1);C{1}=X;
for k=0:N-1,C{k+2}=idiv(rhs(C(1:k+1),nu,tau,P,k),iv(k+1));end
end
function f=rhs(C,nu,tau,P,k)
% Coefficient recurrence of archived CBF_REAL_D2T_JET polynomial RHS.
q=jrows(C,1:4);q0=jrows(C,1);qv=jrows(C,2:4);w=jrows(C,5:7);vL=jrows(C,11:13);p=jrows(C,14:16);wl=jrows(C,17:19);T=jrows(C,20);
qd=jcat(jneg(jdot(qv,w)),jadd(jmul(q0,w),jcross(qv,w)));qd=jscale(qd,iv(.5));
J=iv(P.J(:));jw=jscale(w,J);wd=jscale(jneg(jcross(w,jw)),idiv(iv(1),J));
if k==0,wd{1}=ia(wd{1},idiv(tau,J));end
qa=jrows(q,1);qb=jrows(q,2);qc=jrows(q,3);qe=jrows(q,4);
b3=jcat(jscale(jadd(jmul(qb,qe),jmul(qa,qc)),iv(2)),jscale(jsub(jmul(qc,qe),jmul(qa,qb)),iv(2)),jadd(jsub(jsub(jmul(qa,qa),jmul(qb,qb)),jmul(qc,qc)),jmul(qe,qe)));
pd=jcross(wl,p);mL=im(iv(P.m),iv(P.cableL));M=ia(iv(P.m),iv(P.mL));
sigma=jscale(jsub(jmul(T,jdot(p,b3)),jscale(jnorm2(pd),mL)),idiv(iv(1),M));
vld=jmul(sigma,p);if k==0,vld{1}=ia(vld{1},iv([P.dstx;P.dsty;-P.gravity]));end
wld=jscale(jmul(T,jcross(p,b3)),idiv(iv(-1),mL));
if k==0,nuk=nu;else,nuk=iv(0);end
f=[qd{k+1};wd{k+1};vL{k+1};vld{k+1};pd{k+1};wld{k+1};C{k+1}(21,:);nuk];
end
function st=stagejet(C,a)
p=jrows(C,14:16);c=jsub(jrows(C,8:10),jscale(p,im(iv(a.G.cableCenterFromLoad),iv(a.P.cableL))));
bsq=isq(iv(a.G.cableAxisShort));delta=isub(isq(iv(a.G.cableAxisLong)),bsq);
val={};nm={};sl=zeros(0,2);lam=[];
for j=1:numel(a.parts)
    part=a.parts(j);d=c;d{1}=isub(d{1},iv(double(part.center(:))));
    d2=jnorm2(d);dist=jsqrt(d2);pd=jdot(p,d);
    sc=jsqrt(jadd(jscale(d2,bsq),jscale(jnorm2(pd),delta)));
    if strcmp(char(part.kind),'sphere')
        if isfield(part,'params'),r=part.params.radius;else,r=part.radius;end
        so=jscale(dist,iv(r));
    else
        assert(strcmp(char(part.kind),'ellipsoid'),'REV96:Obstacle');
        if isfield(part,'params'),ax=part.params.axes;else,ax=part.axes;end
        if isfield(part,'R'),R=part.R;else,R=eye(3);end
        dr=cell(size(d));for l=1:numel(d),dr{l}=im(iv(ax(:)),imatvec(R.',d{l}));end
        so=jsqrt(jnorm2(dr));
    end
    h=jsub(dist,jmul(jadd(sc,so),jinv(dist)));
    label=sprintf('obstacle%d',j);if isfield(part,'obstacleName'),label=char(part.obstacleName);elseif isfield(part,'name'),label=char(part.name);end
    push(h,a.o.obsLambda,sprintf('CABLE_%d_%s',j,label));
end
if a.o.bodyEnabled
    q0=jrows(C,1);q1=jrows(C,2);q2=jrows(C,3);q3=jrows(C,4);
    h=jadd(jsub(jsub(jnorm2(q0),jnorm2(q1)),jnorm2(q2)),jnorm2(q3));h{1}=isub(h{1},icosdeg(a.o.bodyDeg));push(h,a.o.bodyLambda,'BODY_TILT');
end
if a.o.cableEnabled,h=jneg(jrows(p,3));h{1}=isub(h{1},icosdeg(a.o.cableDeg));push(h,a.o.cableLambda,'CABLE_TILT');end
if a.o.groundEnabled
    pz=jrows(p,3);h=jsub(jrows(c,3),jsqrt(jadd(jconst(bsq,numel(C)),jscale(jnorm2(pz),delta))));h{1}=isub(h{1},iv(a.o.groundZ));push(h,a.o.groundLambda,'GROUND_CABLE');
end
st=struct('names',{nm},'val',{val},'slope',sl,'lambda',lam);
    function push(h,l,name)
        l=l(:);v=h{1};for k=1:numel(l),h=jadd(jder(h),jscale(h(1:end-1),iv(l(k))));v=[v;h{1}];end %#ok<AGROW>
        val{end+1}=v;nm{end+1}=name;sl(end+1,:)=h{2};lam(end+1,1)=l(end);
    end
end
function r=icosdeg(d)
assert(isscalar(d)&&d>=0&&d<=90);p=[3.141592653589793,3.141592653589793+eps(3.141592653589793)];x=idiv(im(iv(d),p),iv(180));x2=isq(x);r=iv(1);term=r;
for k=1:14,term=idiv(im(ineg(term),x2),iv((2*k-1)*(2*k)));r=ia(r,term);end
term=idiv(im(ineg(term),x2),iv(29*30));b=max(abs(term));r=ia(r,[-b,b]);
end
function c=jconst(v,n),c=repmat({iv(zeros(size(v,1),1))},1,n);c{1}=v;end
function c=jrows(a,k),c=cellfun(@(x)x(k,:),a,'UniformOutput',false);end
function c=jcat(varargin),c=cell(size(varargin{1}));for k=1:numel(c),v=cellfun(@(x)x{k},varargin,'UniformOutput',false);c{k}=vertcat(v{:});end,end
function c=jadd(a,b),c=cellfun(@ia,a,b,'UniformOutput',false);end
function c=jneg(a),c=cellfun(@ineg,a,'UniformOutput',false);end
function c=jsub(a,b),c=jadd(a,jneg(b));end
function c=jscale(a,b),c=cellfun(@(x)im(x,b),a,'UniformOutput',false);end
function c=jder(a),c=a(2:end);for k=1:numel(c),c{k}=im(c{k},iv(k));end,end
function c=jmul(a,b)
c=cell(size(a));for k=1:numel(a),v=im(a{1},b{k});for j=2:k,v=ia(v,im(a{j},b{k-j+1}));end;c{k}=v;end
end
function c=jdot(a,b),c=cellfun(@isum,jmul(a,b),'UniformOutput',false);end
function c=jnorm2(a),c=jdot(a,a);c{1}=inorm2(a{1});end
function c=jcross(a,b)
c=cell(size(a));for k=1:numel(a),v=icross(a{1},b{k});for j=2:k,v=ia(v,icross(a{j},b{k-j+1}));end;c{k}=v;end
end
function c=jsqrt(a)
c=cell(size(a));c{1}=isqrt(a{1});assert(c{1}(1)>0,'REV96:Support','Tube contains support singularity.');
for k=2:numel(a),v=a{k};for j=2:k-1,v=isub(v,im(c{j},c{k-j+1}));end;c{k}=idiv(v,im(iv(2),c{1}));end
end
function c=jinv(a)
c=cell(size(a));c{1}=idiv(iv(1),a{1});for k=2:numel(a),v=iv(0);for j=2:k,v=ia(v,im(a{j},c{k-j+1}));end;c{k}=idiv(ineg(v),a{1});end
end
function c=imatvec(A,b),c=iv(zeros(size(A,1),1));for k=1:size(A,1),c(k,:)=isum(im(iv(A(k,:).'),b));end,end
function c=icross(a,b),c=isub(im(a([2 3 1],:),b([3 1 2],:)),im(a([3 1 2],:),b([2 3 1],:)));end
function c=isum(a),c=iv(0);for k=1:size(a,1),c=ia(c,a(k,:));end,end
function c=inorm2(a),c=isum(isq(a));c(:,1)=max(0,c(:,1));end
function c=iv(x),x=double(x(:));c=[x,x];end
function c=out(l,h)
assert(all(isfinite(l(:)))&&all(isfinite(h(:)))&&all(l(:)<=h(:)),'REV96:Interval');c=[l-eps(abs(l)),h+eps(abs(h))];assert(all(isfinite(c(:))),'REV96:Overflow');
end
function c=ia(a,b),c=out(a(:,1)+b(:,1),a(:,2)+b(:,2));end
function c=ineg(a),c=-a(:,[2 1]);end
function c=isub(a,b),c=ia(a,ineg(b));end
function c=im(a,b)
v=[a(:,1).*b(:,1),a(:,1).*b(:,2),a(:,2).*b(:,1),a(:,2).*b(:,2)];c=out(min(v,[],2),max(v,[],2));
end
function c=idiv(a,b),assert(all(b(:,1)>0|b(:,2)<0),'REV96:Divide','Interval denominator includes zero.');c=im(a,out(1./b(:,2),1./b(:,1)));end
function c=isq(a),aa=a.*a;l=min(aa,[],2);l(a(:,1)<=0&a(:,2)>=0)=0;c=out(l,max(aa,[],2));c(:,1)=max(0,c(:,1));end
function c=isqrt(a),assert(all(a(:,1)>=0),'REV96:Sqrt','Negative interval radicand.');c=out(sqrt(a(:,1)),sqrt(a(:,2)));c(:,1)=max(0,c(:,1));end
function c=hull(a,b),c=[min(a(:,1),b(:,1)),max(a(:,2),b(:,2))];end
function c=inflate(a),r=.1*(a(:,2)-a(:,1))+1e-12*(1+max(abs(a),[],2));c=out(a(:,1)-r,a(:,2)+r);end
