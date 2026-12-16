function R=CBF_REAL_JOINT_SD_TRANSLATION_INTERVAL(lp,lv,a,cap,H,tailCap,tailA,pairs)
% Bounds ONLY the polynomial arithmetic, conditional on input bounds being
% exact. IEEE-754 binary64 round-to-nearest, finite intermediates, no FTZ.
% Does not attest trig, matrix norms, state/model or geometry bounds.
% Pair union: sufficient full-hold near/tail and forever-safe tail only.
n=numel(lp);np=zeros(n,1);nv=np;hp=np;sp=np;
for j=1:n
 p=point(lp(j));v=point(lv(j));aj=point(a(j));h=point(H);
 z=mul(mul(point(.5),mul(h,h)),aj);
 pn=add(add(p,mul(h,v)),z);vn=add(v,mul(h,aj));
 np(j)=pn(1);nv(j)=vn(1);
 hp(j)=minHold(sub(p,point(cap(j))),v,aj,h);
 sp(j)=forever(sub(pn,point(tailCap(j))),vn,point(tailA(j)));
end
hold=max(hp(pairs(:,1)),hp(pairs(:,2)));successor=sp(pairs(:,1));
R=struct('lowerPosition',np,'lowerVelocity',nv,'holdLower',hold,'successorLower',successor, ...
 'singlePlaneRows',nnz(pairs(:,1)==pairs(:,2)), 'pairedRows',nnz(pairs(:,1)~=pairs(:,2)), ...
 'conditionalArithmeticPass',all(hold>=0)&&all(successor>=0), ...
 'roundoffCertified',false,'globalRobustCBFCertified',false);
end
function z=point(x),assert(isfinite(x),'CBFInterval:Nonfinite','Nonfinite input to interval operation.');z=[x x];end
function z=out(lo,hi)
assert(isfinite(lo)&&isfinite(hi),'CBFInterval:Overflow','Nonfinite interval intermediate.');
% eps(x) is at least the adjacent spacing toward either neighbor (also
% at powers of two and subnormal values). One extra outward ulp suffices.
z=[lo-eps(lo),hi+eps(hi)];
assert(all(isfinite(z)),'CBFInterval:Overflow','Nonfinite interval enclosure.');
end
function z=add(x,y),z=out(x(1)+y(1),x(2)+y(2));end
function z=sub(x,y),z=out(x(1)-y(2),x(2)-y(1));end
function z=mul(x,y),v=[x(1)*y(1),x(1)*y(2),x(2)*y(1),x(2)*y(2)];z=out(min(v),max(v));end
function z=divide(x,y)
assert(y(1)>0,'CBFInterval:Divide','Positive denominator required.');
v=[x(1)/y(1),x(1)/y(2),x(2)/y(1),x(2)/y(2)];z=out(min(v),max(v));
end
function z=poly(h,v,a,t),z=add(add(h,mul(v,t)),mul(mul(point(.5),a),mul(t,t)));end
function b=minHold(h,v,a,H)
endp=poly(h,v,a,H);b=min(h(1),endp(1));
if a(1)>0
 t=divide([-v(2),-v(1)],a);t=min(H(2),max(0,t));
 mid=poly(h,v,a,t);b=min(b,mid(1));
end
end
function b=forever(h,v,a)
if a(1)>0
 z=min(0,v);loss=divide(mul(z,z),mul(point(2),a));r=sub(h,loss);b=r(1);
elseif a(1)==0&&a(2)==0&&v(1)>=0,b=h(1);
else,b=-Inf;
end
end
