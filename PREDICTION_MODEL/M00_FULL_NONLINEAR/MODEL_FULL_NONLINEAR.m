function [dx,y] = MODEL_FULL_NONLINEAR(x,u,p)
% 既存生成力学をそのまま使用する。24成分の状態順序は既存モデルと同じ。
dx=with_load_model_euler_for_HL(x(:),u(:),p(:).');
y=struct('pQ',x(1:3),'vQ',x(7:9),'aQ',dx(7:9),'pL',x(13:15),'vL',x(16:18),'aL',dx(16:18),'q',x(19:21),'dq',dx(19:21));
y.F=SYSTEM_MODEL_THRUST_VECTOR(x,u(1));
y.Tension=p(20)*(y.q' * ([0;0;-p(9)]-y.aL));
end
