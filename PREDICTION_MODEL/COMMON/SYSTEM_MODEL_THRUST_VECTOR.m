function F=SYSTEM_MODEL_THRUST_VECTOR(z,f)
% 実姿勢から慣性座標系推力を計算。
e=z(4:6); r=e(1); b=e(2); y=e(3);
F=f*[cos(y)*sin(b)*cos(r)+sin(y)*sin(r);sin(y)*sin(b)*cos(r)-cos(y)*sin(r);cos(b)*cos(r)];
end
