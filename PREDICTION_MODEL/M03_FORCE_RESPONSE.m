function dx=M03_FORCE_RESPONSE(x,Fd,p,T)
% 低次元力学＋推力ベクトル一次遅れ。Tは試験から同定する。
assert(isscalar(T)&&isfinite(T)&&T>0);
F=x(13:15); dx=[PM_DYNAMICS(2,x(1:12),F,p);(Fd(:)-F)/T];
end
