function [dx,y,raw]=PM06_HLC_REDUCED(x,r,p,K)
% 14自由度の候補。推力軸回りの姿勢・角速度を代表値で復元。
% x=[pQ;vQ;q;dq;b;db]。単位球・接空間上で定義。
x=x(:);assert(numel(x)==18);b=x(13:15);v=x(16:18);
% 最も平行でない座標軸を選び、代表姿勢を構成する。
[~,i]=min(abs(b));a=zeros(3,1);a(i)=1;
a=a-b*(b'*a);a=a/norm(a);R=[a,cross(b,a),b];
% 空間角速度の接線成分。軸方向成分は代表値0。
w=R'*cross(b,v);
[d,y,raw]=PM_ATTITUDE_HLC([x(1:12);R(:);w],r,p,K);
dx=[d(1:12);v;y.ddb];
end
