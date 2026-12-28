function TEST_SAFETY_CONTROL_STEP(N)
% 全7方式の共通入口と実HLC再評価。保存なし。
if nargin<1,N=20;end
par=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");par.set("loadmass",.14);par.set("cableL",2);p=par.get();K=Controller_HL_Suspended_Load(.025,struct('parameter',par,'plant',[]));c=SYSTEM_GEOMETRY_CONFIG();
old=rng;guard=onCleanup(@()rng(old));rng(54);
accepted=zeros(7,1);rejected=accepted;active=accepted;failed=accepted;T=zeros(N,7);
for k=1:N
 pos=[randn(2,1);5];q=[0;0;-1];z=[pos;zeros(9,1);pos+p(21)*q;zeros(3,1);q;zeros(3,1)];
 r=zeros(4,7);r(1:3,1)=z(13:15);r=r(:);X=zeros(2,6);X(:,1)=z(13:14);x4=[X(:);z(15);0];
 V=randn(4,3);V=V./sqrt(sum(V.^2,2));o=struct('Center',pos'+100*V,'Radius',ones(4,1));bad=struct('Center',pos','Radius',1);
 % 接近状態：鉛直上方の球へ移動中。人工入力下限なし。
 za=z;za(9)=1;za(18)=1;ra=r;ra(7)=1;xa=x4;xa(14)=1;
 % 実際の全保護球から上端を求め、初期隙間を明示する。
 [~,ya]=SYSTEM_MODEL(0,za,SAFETY_TEST_RAW_HLC(za,ra,p,K),p,K);
 spheres=SYSTEM_GEOMETRY_SPHERES(ya.pQ,ya.pL,c);
 R=.2; gap=.25;
 [top,jtop]=max(spheres.Center(:,3)+spheres.Radius(:));
 near=struct('Center',[spheres.Center(jtop,1:2),top+R+gap],'Radius',R);
 [hh,dh,ddh]=SAFETY_GEOMETRY(ya,c,near);
 assert(all(hh>0),'接近試験の初期重複');
 assert(any(dh<0),'接近速度が存在しない');
 if k==1
  fprintf('Approach min h=%g, min dh=%g, min residual=%g\n',min(hh),min(dh),min(SAFETY_CBF_SECOND_ORDER(hh,dh,ddh,1)));
  disp(spheres);disp(near);
 end
 for mode=0:6
  j=mode+1;[rt,I]=SAFETY_CONTROL_STEP(mode,z,r,p,K,c,o,1,[],@SAFETY_TEST_RAW_HLC,x4);T(k,j)=1000*I.Time;
  assert(I.Accepted,I.Status);assert(norm(rt-r)<1e-7);accepted(j)=accepted(j)+1;
  [rt,I]=SAFETY_CONTROL_STEP(mode,z,r,p,K,c,bad,1,[],@SAFETY_TEST_RAW_HLC,x4);assert(isempty(rt)&&strcmp(I.Status,'overlap'));rejected(j)=rejected(j)+1;
  [rt,I]=SAFETY_CONTROL_STEP(mode,za,ra,p,K,c,near,1,[],@SAFETY_TEST_RAW_HLC,xa);
  if I.Accepted,active(j)=active(j)+1;assert(I.MinResidual>=-1e-8);else,failed(j)=failed(j)+1;assert(isempty(rt));if k==1, fprintf('M%02d approach: %s\n',mode,I.Status);if isfield(I,'Message'),disp(I.Message);end,end,end
 end
end
disp(table((0:6)',accepted,rejected,active,failed,median(T,1)',max(T,[],1)','VariableNames',{'Mode','NominalAccepted','OverlapRejected','ApproachAccepted','ApproachFailed','MedianMs','MaxMs'}));
end
