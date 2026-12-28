function [db,ddb]=PM_DIRECTION_SECOND(b,w,bd,k)
% 球面上の二階方向応答。w は世界座標での方向速度。
% k=[比例係数,減衰係数]。姿勢・yaw の完全等価モデルではない。
P=eye(3)-b*b'; db=w;
ddb=P*(k(1)*bd-k(2)*w)-(w'*w)*b;
end
