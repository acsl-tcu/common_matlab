function TEST_HLC_STEP48_CONNECTION
% 非零入力の瞬時整合性。既存HLCから生成した指令と横方向力指令を比較。保存なし。
H=.025;P=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");P.set("loadmass",.14);P.set("cableL",2);p=P.get();p=p(:).';L=p(21);K=Controller_HL_Suspended_Load(H,struct('parameter',P,'plant',struct()));
for v=[.5 1 1.5]
 for dir=eye(3)
  z=[[0;0;1+L];zeros(3,1);v*dir;zeros(3,1);[0;0;1];v*dir;0;0;-1;zeros(3,1)];if norm(dir(1:2))>0,z(6)=atan2(dir(2),dir(1));end
  r=zeros(28,1);r(1:3)=z(13:15);r(4)=z(6);r(5:7)=v*dir;
  raw0=TEST_SYSTEM_MODEL_RAW_HLC(z,r,p,K);[dz,y0]=SYSTEM_MODEL(0,z,raw0,p);[b,db,ddb]=SYSTEM_MODEL_BODY_DIRECTION(z,dz);q=z(19:21);
  for d=eye(3)
   % 既存の速度・周期から参照位置差を生成。任意の追従ゲインは設定しない。
   rr=r;rr(1:3)=rr(1:3)+H*v*d;rr(11)=rr(11)+v*d(3);rr(25:26)=rr(25:26)+v*d(1:2);
   raw1=TEST_SYSTEM_MODEL_RAW_HLC(z,rr,p,K);[dz1,y1]=SYSTEM_MODEL(0,z,raw1,p);[~,~,dd1]=SYSTEM_MODEL_BODY_DIRECTION(z,dz1);
   % 横方向仮想力も独立に与え、瞬時実現不能性を隠さない。
   F=y1.F+p(1)*v*d;xx=[z(1:3);z(7:9);q;cross(z(22:24),q)];[~,yf]=SYSTEM_MODEL(2,xx,F,p);
   r5=r;r5(11)=r5(11)+yf.aL(3)-y0.aL(3);
   inputs={raw1,yf.aQ,F,[raw1(1);dd1],[v*d(1:2);v*d(3)],struct('ref',r5,'Fperp',F),rr};
   for mode=0:6
    try
     tic;[raw,I]=SAFETY_CONNECT_STEP48(mode,z,r,p,K,inputs{mode+1},H);ms=toc*1000;
     applied=min([20;1;1;1],max([0;-1;-1;-1],raw));[~,ya]=SYSTEM_MODEL(0,z,applied,p);
     shift=nan;if isfield(I,'formalStateShift'),shift=I.formalStateShift;end
     fprintf('M%02d v=%.1f dir=%s correction=%s accErr=%.9g ddbErr=%.9g forceErr=%.9g appliedAccErr=%.9g sat=%.9g ms=%.5g formalShift=%.9g raw=%s\n',mode,v,mat2str(dir'),mat2str(d'),I.accError,I.directionError,I.forceError,norm(ya.aQ-I.targetAQ),norm(raw-applied),ms,shift,mat2str(raw',6));
    catch ME,fprintf('M%02d ERROR %s\n',mode,getReport(ME,'extended','hyperlinks','off'));end
   end
  end
 end
end
end
