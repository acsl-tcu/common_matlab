function [dx,y,raw]=PM_ATTITUDE_HLC(x,r,p,K)
% 16独立状態の厳密な剛体・索モデル。格納は24成分。
% x=[pQ;vQ;q;dq;R(:);omega] のうち R は9成分、合計24成分。
x=x(:);assert(numel(x)==24);R=reshape(x(13:21),3,3);w=x(22:24);q=x(7:9);v=x(10:12);L=p(21);
% 元のHLCのEuler座標への変換。Euler特異点は隠さない。
e=[atan2(R(3,2),R(3,3));atan2(-R(3,1),hypot(R(3,2),R(3,3)));atan2(R(2,1),R(1,1))];
z=[x(1:3);e;x(4:6);w;x(1:3)+L*q;x(4:6)+L*v;q;cross(q,v)];
[~,raw]=PM_HLC_INPUT(z,r,p,K);
J=p(6:8);J=J(:);dw=(raw(2:4)-cross(w,J.*w))./J;
S=[0,-w(3),w(2);w(3),0,-w(1);-w(2),w(1),0];dR=R*S;
[d,y]=PM_DYNAMICS(2,x(1:12),raw(1)*R(:,3),p);dx=[d;dR(:);dw];
y.db=dR(:,3);y.ddb=R*(cross(dw,[0;0;1])+cross(w,cross(w,[0;0;1])));
end
