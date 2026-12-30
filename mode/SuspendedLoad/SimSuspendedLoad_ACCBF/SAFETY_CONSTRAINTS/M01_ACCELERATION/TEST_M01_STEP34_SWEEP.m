function TEST_M01_STEP34_SWEEP()
% 固定状態での入力感度・ゲイン・接近速度比較。設定変更・保存なし。
c=SYSTEM_GEOMETRY_CONFIG(); cfg=CONFIG_M01();
p0=DRONE_PARAM_SUSPENDED_LOAD("DIATONE"); p0.set("loadmass",.14); p=p0.get(); L=p(21);
opts=optimoptions('quadprog','Display','off');
[s,R,part]=SYSTEM_GEOMETRY_LAYOUT(L,c); o=struct('Center',[.2,0,1],'Radius',1);
% 吊荷側の球に対して一定の表面間隙を設定する。
D=zeros(0,10); fprintf('angle azimuth gap speed gamma loadNorm obsCorrection jointCorrection jointFlag obsFlag\n');
for angle=[0 10 20 30]
 for az=[0 90 180 270]
  q=[sind(angle)*cosd(az);sind(angle)*sind(az);-cosd(angle)];
  for gap=[.05 .2 .5 1]
   for speed=[.2 .5 1]
    for gamma=[.5 1 2 3 5]
     center=o.Center'+[0;-(R(end)+o.Radius+gap);0];
     x=[center-s(end)*q;0;speed;0;q;zeros(3,1)];u0=zeros(3,1);
     [A,b,h]=SAFETY_M01_CONSTRAINT(x,p,c,o,gamma);
     if any(h<=0),continue;end
     cfg.BodyAngle.Enable=true;cfg.CableAngle.Enable=true;
     v=SAFETY_ANGLE_ROWS(1,x,u0,zeros(28,1),p,[],cfg); B=zeros(numel(v),3);
     for j=1:3,e=zeros(3,1);e(j)=1;B(:,j)=SAFETY_ANGLE_ROWS(1,x,e,zeros(28,1),p,[],cfg)-v;end
     [obsCorrection,obsFlag]=solve(A,b);
     [jointCorrection,jointFlag]=solve([A;B],[b;-v]);
     row=find(part==3,1);D(end+1,:)=[angle az gap speed gamma norm(A(row,:)) obsCorrection jointCorrection jointFlag obsFlag]; %#ok<AGROW>
    end
   end
  end
 end
end
fprintf('Valid non-overlap states: %d\n',size(D,1));
for gamma=[.5 1 2 3 5]
 for speed=[.2 .5 1]
  I=D(:,5)==gamma & D(:,4)==speed; J=I & D(:,9)>0; K=I & D(:,10)>0;
  fprintf('gamma=%g speed=%g joint=%d/%d obs=%d/%d maxJointCorrection=%g\n',gamma,speed,nnz(J),nnz(I),nnz(K),nnz(I),max([NaN;D(J,8)],[],'omitnan'));
 end
end
figure('Name','STEP34 sensitivity');tiledlayout(1,2);nexttile;scatter(D(:,3),D(:,6),12,D(:,1),'filled');grid on;xlabel('Gap (m)');ylabel('Load row norm');colorbar;
nexttile;I=D(:,9)>0;scatter(D(I,3),D(I,8),12,D(I,5),'filled');grid on;xlabel('Gap (m)');ylabel('Joint correction (m/s^2)');colorbar;
 function [correction,flag]=solve(Ain,bin)
  scale=max(vecnorm(Ain,2,2),1e-12);
  [solution,~,flag]=quadprog(eye(3),zeros(3,1),-Ain./scale,-bin./scale,[],[],[],[],[],opts);
  correction=NaN;
  if flag>0 && ~isempty(solution) && all(Ain*solution>=bin-1e-7)
   correction=norm(solution);
  elseif flag>0,flag=0;end
 end
end
