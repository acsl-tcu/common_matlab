function F=PM05_FORCE(r,p,x,k)
% 理想PD誤差系の加速度・jerk・snapを一貫して生成する近似モデル。
% 実HLCとの等価性は仮定しない。
R=reshape(r,4,7); ep=R(1:3,1)-x(1:3)-p(21)*x(7:9);
ev=R(1:3,2)-x(4:6)-p(21)*x(10:12);
ea=-k(1)*ep-k(2)*ev; ej=-k(1)*ev-k(2)*ea;
R(1:3,3)=R(1:3,3)-ea;
R(1:3,4)=R(1:3,4)-ej;
R(1:3,5)=R(1:3,5)+k(1)*ea+k(2)*ej;
F=PM_TARGET_FORCE(R(:),p);
end
