function [db,ddb]=PM_DIRECTION_ACCEL(b,w,a)
% 推力方向の接線加速度入力型。a は世界座標の仮想入力。
% b'*b=1, b'*w=0 の初期条件を必要とする。
b=b(:);w=w(:);a=a(:);
db=w;ddb=(eye(3)-b*b')*a-(w'*w)*b;
end
