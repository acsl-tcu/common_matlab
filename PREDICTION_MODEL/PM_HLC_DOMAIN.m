function D=PM_HLC_DOMAIN(q,w,b,az,p)
% 張った索モデルとHLC鉛直逆力学の適用条件。飽和・補正はしない。
q=q(:);w=w(:);b=b(:);m=p(1);ml=p(20);L=p(21);g=p(9);
D.qz=q(3);D.qb=q'*b;D.den=D.qz*D.qb;D.azg=az+g;
D.f=NaN;D.T=NaN;D.regular=(D.den~=0)&&all(isfinite([q;w;b;az]));
if D.regular
 D.f=((m+ml)*D.azg+m*L*D.qz*(w'*w))/D.den;
 D.T=-ml*D.azg/D.qz;
end
D.taut=D.regular&&D.T>0;D.thrustNonnegative=D.regular&&D.f>=0;
end
