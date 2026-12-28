function TEST_MODEL_STEP3(parameter,K)
% STEP1/2の関数を使用。結果は配置フォルダのZIPのみ。
if nargin<1,o=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");o.set("loadmass",0.14);o.set("cableL",2);parameter=o.get;end
p=parameter(:).'; if nargin<2,agent=struct('parameter',struct('get',@()p),'plant',[]);K=Controller_HL_Suspended_Load(.025,agent);end
H=K.dt; t=0:H:4; A={[.35;0;0],[0;.35;0],[0;0;.25],[.25;-.2;.15],[-.3;.2;0]};
folder=fileparts(mfilename('fullpath')); target=fullfile(folder,['MODEL_RESULT_STEP3_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')) '.zip']);
s=java.util.zip.ZipOutputStream(java.io.FileOutputStream(target)); guard=onCleanup(@()s.close());
lines={sprintf('parameter=%s dt=%g',mat2str(p,16),H),'M04 ideal chain; M05 PD flatness approximation; M06 split+PD. Training 1-3; validation 4-5.'};
D=cell(1,5); Tgrid=logspace(log10(.01),log10(.5),30); score=zeros(size(Tgrid)); count=0;
for j=1:5
 try
 z=[0;0;4;zeros(9,1);0;0;4-p(21);zeros(3,1);0;0;-1;zeros(3,1)]; base=z(13:15); Z=zeros(24,numel(t)); J=zeros(3,6,numel(t)); F=zeros(3,numel(t)); U=zeros(4,numel(t)); R=zeros(28,numel(t)); E=zeros(3,numel(t));
 for i=1:numel(t)
  r=ref(t(i),base,A{j}); [u,raw,vf,vs,f]=PM_HLC_INPUT(z,r,p,K); [dz,y]=PM_FULL(z,u,p); jet=PM_JETS(z,r,p,K,vf); Z(:,i)=z; J(:,:,i)=jet; F(:,i)=f; U(:,i)=u; R(:,i)=r;
  % 6階微分の独立差分検査。vfの生成された微分列を局所Taylor展開。
  h=1e-5; jp=PM_JETS(z+h*dz,ref(t(i)+h,base,A{j}),p,K,shift(vf,h)); jm=PM_JETS(z-h*dz,ref(t(i)-h,base,A{j}),p,K,shift(vf,-h));
  E(:,i)=[norm(jet(:,3)-y.aL);norm((jp(1:2,6)-jm(1:2,6))/(2*h)-r(25:26)-vs(1:2)');norm(raw-u)];
  if i<numel(t),for n=1:5,z=PM_RK4(@(a)PM_FULL(a,u,p),z,H/5);end,end
 end
 D{j}=struct('Z',Z,'J',J,'F',F,'U',U,'R',R,'base',base); put(s,sprintf('baseline%d.csv',j),[t',Z',F',U',E']);
 lines{end+1}=sprintf('case%d acceleration_jet_error=%g sixth_derivative_error=%g saturation=%g',j,max(E(1,:)),max(E(2,:)),max(E(3,:)));
 if j<=3
  for k=1:numel(Tgrid)
   for i=1:numel(t)-1
    b=F(:,i)/norm(F(:,i)); bn=F(:,i+1)/norm(F(:,i+1)); fd=PM_TARGET_FORCE(R(:,i),p); bd=fd/norm(fd); pred=PM_RK4(@(v)(eye(3)-v*v')*bd/Tgrid(k),b,H/5); for n=2:5,pred=PM_RK4(@(v)(eye(3)-v*v')*bd/Tgrid(k),pred,H/5);end
    score(k)=score(k)+norm(pred/norm(pred)-bn)^2;
   end
  end
  count=count+1;
 end
 catch ME,lines{end+1}=sprintf('baseline%d ERROR %s',j,getReport(ME,'basic','hyperlinks','off'));end
end
if count==0,puttext(s,'summary.txt',strjoin(lines,newline));clear guard;return;end
[~,ix]=min(score); T=Tgrid(ix); lines{end+1}=sprintf('split_direction_T=%g',T); put(s,'direction_fit.csv',[Tgrid',score']);
% PDゲインは暫定比較値。M05/M06の採否は独立検証後。
kPD=[2,2]; horizons=[1,2,4,10,20,40];
for j=1:5
 if isempty(D{j}),continue;end
 a=D{j}; rows=[]; timing=[];
 for i=1:4:numel(t)-max(horizons)
  z=a.Z(:,i); [~,y]=PM_FULL(z,a.U(:,i),p); x=[z(1:3);z(7:9);z(19:21);y.dq]; jet=a.J(:,:,i); xy=jet(1:2,:); h4=[xy(:);jet(3,1:2)']; b=a.F(:,i)/norm(a.F(:,i));
  for mode=1:4
   try
    if mode==1||mode==4,v=[x;b];elseif mode==2,v=h4;else,v=x;end
    for n=1:max(horizons)
     rr=ref(t(i+n-1),a.base,A{j}); tic0=tic;
     for sub=1:5
      if mode==1||mode==4,kg=kPD*(mode==4);v=PM_RK4(@(w)M03_SPLIT(w,rr,p,K,T,kg),v,H/5);v(13:15)=v(13:15)/norm(v(13:15));
      elseif mode==2,v=PM_RK4(@(w)M04_HIERARCHICAL(w,rr,K),v,H/5);
      else,v=PM_RK4(@(w)M05_REFERENCE_TRACKING(w,rr,p,kPD),v,H/5);end
     end
     timing(end+1,:)=[mode,toc(tic0)];
     if any(n==horizons)
      if mode==2,X=reshape(v(1:12),2,6);pl=[X(:,1);v(13)]; rnext=reshape(ref(t(i+n),a.base,A{j}),4,7);az=rnext(3,3)+K.F1*(rnext(3,1:2)'-v(13:14));q=[0;0;-p(9)]-[X(:,3);az];pq=pl-p(21)*q/norm(q);
      else,pq=v(1:3);pl=pq+p(21)*v(7:9);end
      rows(end+1,:)=[i,mode,n*H,norm(pq-a.Z(1:3,i+n)),norm(pl-a.Z(13:15,i+n))];
     end
    end
   catch ME,lines{end+1}=sprintf('case%d start%d mode%d ERROR %s',j,i,mode,ME.message);end
  end
 end
 put(s,sprintf('rolling%d.csv',j),rows);put(s,sprintf('timing%d.csv',j),timing);
end
lines{end+1}='baseline columns: t,z1..24,F1..3,u1..4,acceleration_jet_error,sixth_derivative_error,saturation';lines{end+1}='rolling columns: start_index,mode,horizon_s,drone_error_m,load_error_m; modes 1 split,2 hierarchical,3 reference,4 split+reference';lines{end+1}='timing columns: mode,seconds per 25ms integration; includes first call; PD gains [2 2] provisional';puttext(s,'summary.txt',strjoin(lines,newline));clear guard;disp(target);
end
function r=ref(t,b,A)
w=2*pi/4;r=zeros(28,1);r(1:3)=b+A*(1-cos(w*t));for n=1:6,r(4*n+(1:3))=-A*w^n*cos(w*t+n*pi/2);end
end
function v=shift(a,h)
v=zeros(size(a));for i=1:numel(a),for j=i:numel(a),v(i)=v(i)+a(j)*h^(j-i)/factorial(j-i);end,end
end
function put(s,n,a)
if isempty(a),puttext(s,n,'');return;end
fmt=[repmat('%.16g,',1,size(a,2)-1),'%.16g\n'];puttext(s,n,sprintf(fmt,a.'));
end
function puttext(s,n,a)
s.putNextEntry(java.util.zip.ZipEntry(n));b=typecast(unicode2native(a,'UTF-8'),'int8');s.write(b,0,numel(b));s.closeEntry();
end
