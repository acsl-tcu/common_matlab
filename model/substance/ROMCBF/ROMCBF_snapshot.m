function [theta,xhat,hx,P,gains,ref,epsX] = ROMCBF_snapshot(agent,hlc,cert,policy)
% 実クラスから読む箇所はここだけ。証明未済の設定は拒否する。
% policyに物理安全範囲・実誤差上界を明示する（表示用球半径は流用しない）。
theta=double(cert(:));assert(numel(theta)==81,'証明データ不一致');
P=[agent.parameter.get(["mass","jx","jy","jz","gravity","loadmass","cableL"]),0,0]';
P=P(:);
dt=hlc.param.dt;
actual=[P(1:5);P(7);dt;policy.fmax;policy.taumax(:)];
assert(all(abs(actual-theta(1:11))<=1e-12),'実機値と証明データが不一致。再認証が必要');
mhi=policy.utilization*policy.fmax/P(5)-P(1);
assert(all(abs([policy.mmin;mhi;policy.massRate;policy.radii(:)]-theta(12:17))<=1e-12), ...
    '質量・形状の認証値不一致');
epsX=policy.epsX(:);
assert(numel(epsX)==6 && all(isfinite(epsX)) && all(epsX>=0) && all(epsX<=theta(18:23)), ...
    '保証済み状態誤差の情報が不足');
s=agent.estimator.result.state;
q=s.getq('compact');q=q(:);
assert(numel(q)==4 && abs(norm(q)-1)<1e-8,'姿勢クォータニオン不整合');
a=q(1);v=q(2:4);
V=[0 -v(3) v(2);v(3) 0 -v(1);-v(2) v(1) 0];
R=(a*a-v'*v)*eye(3)+2*(v*v')+2*a*V;
pT=s.pT(:);wL=s.wL(:);
assert(abs(norm(pT)-1)<1e-8 && abs(pT'*wL)<1e-8,'索状態が認証モデルと不整合');
xhat=[s.pL(:);s.vL(:);pT;cross(wL,pT);reshape(R.',9,1);s.w(:)];
hx=[q;s.w(:);s.pL(:);s.vL(:);pT;wL];
gains=[hlc.param.F1(:);hlc.param.F2(:);hlc.param.F3(:);hlc.param.F4(:)];
assert(numel(gains)==16,'HLCのゲイン構造が不一致');
ref=agent.reference.result.state.xd(:);
assert(numel(ref)<=28,'目標値の形式が不一致');
ref=[ref;zeros(28-numel(ref),1)];
end
