function [r,I]=SAFETY_HLC_BRIDGE(mode,z,r0,p,K,c,o,rawHLC,pH)
% 実HLC用の入口。STEP14の2階制約を使用する。
% M04の高階状態は既存HLC形式微分から復元（真の時間微分とは区別）。
x4=[];
if mode==4
    raw=rawHLC(z,r0,p,K);
    [dz,~]=SYSTEM_MODEL(0,z,raw,p,K);
    [B,dB]=SYSTEM_MODEL_BODY_DIRECTION(z,dz);
    q=z(19:21);
    x=[z(1:3);z(7:9);q;cross(z(22:24),q);B;dB];
    [~,~,J]=MODEL_HLC_REDUCED_NONLINEAR(x,r0,p,K);
    x4=[J.HorizontalJets(:);z(15);z(18)];
end
% 暫定ゲイン1、単位重み。実入力上下限は追加しない。
gamma = 2;
[r,I]=SAFETY_CONTROL_STEP(mode,z,r0,p,K,c,o,gamma,[],rawHLC,x4,pH);
end
