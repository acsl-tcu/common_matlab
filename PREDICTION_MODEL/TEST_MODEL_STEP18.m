function TEST_MODEL_STEP18(parameter,K,c)
% 実HLCの運動履歴から同一状態で瞬時微分を比較。候補モデルの未来予測なし。
if nargin<1,o=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");o.set("loadmass",0.14);o.set("cableL",2);parameter=o.get;end
p0=parameter(:).';if nargin<2,a=struct('parameter',struct('get',@()p0),'plant',[]);K=Controller_HL_Suspended_Load(.025,a);end
if nargin<3,c=struct('Tb',.5,'PD',[2 2]);end
reg=zeros(0,11); rows=zeros(0,14); comparison=zeros(0,9);fit=zeros(0,7);audit=zeros(0,10);errors={};direction=zeros(0,6);
for j=1:5
 p=p0;G=K;C=c;H=K.dt;
 switch j,case 2,p(20)=1.5*p(20);case 3,p(21)=.75*p(21);case 4,p(1)=1.2*p(1);p(9)=.98*p(9);case 5,G.F1=1.1*G.F1;G.F2=.9*G.F2;G.F3=1.1*G.F3;C.Tb=.8*C.Tb;end
 G.P=p; A={[.35;0;0],[0;.35;0],[0;0;.25],[.25;-.2;.15],[-.3;.2;0]};
 for k=1:5
  z=[0;0;4;zeros(9,1);0;0;4-p(21);zeros(3,1);0;0;-1;zeros(3,1)];base=z(13:15);
  for i=1:round(4/H)
   r=ref((i-1)*H,base,A{k});
   try
    [u,raw]=PM_HLC_INPUT(z,r,p,G);[dz,y0]=PM_FULL(z,raw,p);[b,db,ddb]=PM_BODY_DIRECTION(z,dz); F0=raw(1)*b;
    zn=PM_MODEL_STEP(0,z,u,p,G,C,H);
    % 比較は飽和前入力。履歴生成だけ既存比較用の飽和入力。
    x0=PM_MODEL_INIT(2,z,r,p,G);[~,a0]=PM_DYNAMICS(2,x0,F0,p);qdd0=(y0.aL-y0.aQ)/p(21);
    audit(end+1,:)=[j,k,i,norm(b-PM_FORCE(z,1)),norm(a0.aQ-y0.aQ),norm(a0.aL-y0.aL),norm(raw-u),norm(db),norm(ddb),a0.Tension];
   catch ME,errors{end+1}=sprintf('baseline %d,%d,%d: %s',j,k,i,ME.message);break;end
   for m=3:6
    try
     x=PM_MODEL_INIT(m,z,r,p,G);v=r;
     if m==3,fd=PM_TARGET_FORCE(r,p);v=[raw(1);fd/norm(fd)];end
     [d,y]=PM_MODEL_RHS_GEOMETRIC(m,x,v,p,G,C);qdd=(y.aL-y.aQ)/p(21);be=NaN;
     if m==5||m==6
      [dn,yn]=PM_MODEL_RHS_FF(m,x,v,p,G,C);
      olddb=NaN;newdb=NaN;if m==6,olddb=norm(d(13:15)-db);newdb=norm(dn(13:15)-db);end
      comparison(end+1,:)=[j,k,i,m,norm(y.F-F0),norm(yn.F-F0),norm(y.aQ-y0.aQ),norm(yn.aQ-y0.aQ),yn.Tension];
      direction(end+1,:)=[j,k,i,m,olddb,newdb];
     end
     if m==3||m==6
      be=norm(d(13:15)-db);h=C.Tb*d(13:15);fit(end+1,:)=[j,k,i,m,h'*h,h'*db,db'*db];
     end
     if m==3||m==6
      h=C.Tb*d(13:15); B=[h,-db]; target=ddb+(db'*db)*b;
      reg(end+1,:)=[j,k,i,m,reshape(B'*B,1,4), (B'*target)',target'*target];
     end
     rows(end+1,:)=[j,k,i,m,norm(y.pQ-y0.pQ),norm(y.vQ-y0.vQ),norm(y.q-y0.q),norm(y.dq-y0.dq),norm(y.aQ-y0.aQ),norm(y.aL-y0.aL),norm(qdd-qdd0),norm(y.F-F0),be,y.Tension];
    catch ME,errors{end+1}=sprintf('model %d,%d,%d,%d: %s',j,k,i,m,ME.message);end
   end
   z=zn;
  end
 end
end
% 前半3運動で同定、後半2運動で検証。負の係数は採用しない。
result=[];for j=1:5,for m=[3 6]
 a=fit(fit(:,1)==j & fit(:,4)==m & fit(:,2)<=3,:);b=fit(fit(:,1)==j & fit(:,4)==m & fit(:,2)>3,:);
 if isempty(a)||isempty(b)||sum(a(:,5))==0,continue;end
 alpha=sum(a(:,6))/sum(a(:,5));Tb=NaN;rmse=NaN;if alpha>0,Tb=1/alpha;rmse=sqrt(max(0,mean(b(:,7)-2*alpha*b(:,6)+alpha^2*b(:,5))));end
 result(end+1,:)=[j,m,alpha,Tb,rmse,size(a,1),size(b,1)];
end,end
% 二階方向モデルの係数を非負制約付き最小二乗で同定。
second=[];
for j=1:5,for m=[3 6]
 a=reg(reg(:,1)==j & reg(:,4)==m & reg(:,2)<=3,:); b=reg(reg(:,1)==j & reg(:,4)==m & reg(:,2)>3,:);
 if isempty(a)||isempty(b),continue;end
 G=reshape(sum(a(:,5:8),1),2,2); h=sum(a(:,9:10),1)';
 cand=[zeros(2,1),[max(0,h(1)/max(G(1,1),eps));0],[0;max(0,h(2)/max(G(2,2),eps))]];
 if rcond(G)>eps,k=G\h;if all(k>=0),cand(:,end+1)=k;end,end
 cost=sum(cand.*(G*cand),1)-2*h'*cand;[~,idx]=min(cost);k=cand(:,idx);
 V=reshape(sum(b(:,5:8),1),2,2);v=sum(b(:,9:10),1)';
 rmse=sqrt(max(0,(sum(b(:,11))-2*k'*v+k'*V*k)/size(b,1)));
 second(end+1,:)=[j,m,k',rmse,sqrt(mean(b(:,11))),size(a,1),size(b,1)];
end,end
folder=fileparts(mfilename('fullpath'));target=fullfile(folder,['MODEL_RESULT_STEP18_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')) '.zip']);s=java.util.zip.ZipOutputStream(java.io.FileOutputStream(target));guard=onCleanup(@()s.close());
put(s,'instantaneous.csv','case,motion,step,model,pQ_error,vQ_error,q_error,dq_error,aQ_error,aL_error,qdd_error,F_error,db_error,tension',rows);
put(s,'feedforward.csv','case,motion,step,model,old_F_error,new_F_error,old_aQ_error,new_aQ_error,new_tension',comparison);
put(s,'feedforward_direction.csv','case,motion,step,model,old_db_error,new_db_error',direction);
put(s,'baseline.csv','case,motion,step,b_error,aQ_error,aL_error,saturation_difference,db_norm,ddb_norm,tension',audit);
put(s,'second_fit.csv','case,model,kp,kd,holdout_tangent_acc_rmse,zero_acc_rmse,train_count,test_count',second);
put(s,'direction_fit.csv','case,model,alpha,Tb,holdout_rmse,train_count,test_count',result);
s.putNextEntry(java.util.zip.ZipEntry('summary.txt'));b=typecast(unicode2native(sprintf('rows=%d baseline=%d errors=%d\n%s',size(rows,1),size(audit,1),numel(errors),strjoin(errors,newline)),'UTF-8'),'int8');s.write(b,0,numel(b));s.closeEntry();clear guard;disp(target);
end
function r=ref(t,b,A)
w=2*pi/4;r=zeros(28,1);r(1:3)=b+A*(1-cos(w*t));for n=1:6,r(4*n+(1:3))=-A*w^n*cos(w*t+n*pi/2);end
end
function put(s,n,h,a)
s.putNextEntry(java.util.zip.ZipEntry(n));v=h;if ~isempty(a),v=[h newline sprintf([repmat('%.16g,',1,size(a,2)-1),'%.16g\n'],a')];end;b=typecast(unicode2native(v,'UTF-8'),'int8');s.write(b,0,numel(b));s.closeEntry();
end
