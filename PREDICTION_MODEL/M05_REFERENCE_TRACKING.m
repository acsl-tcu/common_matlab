function d=M05_REFERENCE_TRACKING(x,r,p,k)
% 参照誤差補正付き仮想推力。HLCの厳密な逆写像ではない。
F=PM_TARGET_FORCE(r,p,x,k); F=F*min(1,20/max(norm(F),eps)); d=PM_DYNAMICS(2,x,F,p);
end
