function out=CBF_ID3_SD_BOUND_REV97(a,lo,hi,H,nslab)
% Native interval-jet evaluation; same A/B proof gates as REV96.
% Explicit scope: cable-only CENTER, all three existing extra rows enabled.
assert(strcmp(char(a.o.mode),'CENTER')&&a.o.cableObstacleEnabled&&~a.o.droneSphereEnabled&&~a.o.loadSphereEnabled&&~a.o.tensionEnabled&&a.o.extras&&a.o.bodyEnabled&&a.o.cableEnabled&&a.o.groundEnabled,'REV97:Scope');
P=a.P;G=a.G;o=a.o;
assert(numel(o.obsLambda)==4&&numel(o.bodyLambda)==2&&numel(o.cableLambda)==4&&numel(o.groundLambda)==4);
par=[P.m;P.mL;P.J(:);P.gravity;P.cableL;P.dstx;P.dsty;a.tz;G.cableAxisShort;G.cableAxisLong;G.cableCenterFromLoad;o.bodyDeg;o.cableDeg;o.groundZ];
lam=[o.obsLambda(:);o.bodyLambda(:);0;0;o.cableLambda(:);o.groundLambda(:)];
ob=zeros(16,numel(a.parts));names=cell(1,numel(a.parts)+3);
for j=1:numel(a.parts)
 p=a.parts(j);if strcmp(char(p.kind),'sphere'),kind=0;if isfield(p,'params'),ax=repmat(p.params.radius,3,1);else,ax=repmat(p.radius,3,1);end
 else,assert(strcmp(char(p.kind),'ellipsoid'),'REV97:Obstacle');kind=1;if isfield(p,'params'),ax=p.params.axes(:);else,ax=p.axes(:);end;end
 if isfield(p,'R'),R=p.R;else,R=eye(3);end
 ob(:,j)=[kind;p.center(:);ax(:);R(:)];
 label=sprintf('obstacle%d',j);if isfield(p,'obstacleName'),label=char(p.obstacleName);elseif isfield(p,'name'),label=char(p.name);end
 names{j}=sprintf('CABLE_%d_%s',j,label);
end
names(end-2:end)={'BODY_TILT','CABLE_TILT','GROUND_CABLE'};
assert(isequal(names(:),a.z.names(:)),'REV97:Names');
[sl,ini,it]=CBF_ID3_SD_NATIVE_REV97(double(a.y(:)),double(lo(:)),double(hi(:)),double(par),double(ob),double(lam),double(H),double(nslab));
orders=[4*ones(numel(a.parts),1);2;4;4];initial=cell(size(a.z.names));for j=1:numel(initial),initial{j}=ini(1:orders(j)+1,:,j);end
out=struct('slopeLower',sl(:,1),'slopeUpper',sl(:,2),'initial',{initial},'lambda',[repmat(o.obsLambda(end),numel(a.parts),1);o.bodyLambda(end);o.cableLambda(end);o.groundLambda(end)],'picardIterations',it,'slabs',nslab);
if nslab>0,out=finish(out,H,out.slopeLower);end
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
