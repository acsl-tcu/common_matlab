function TEST_MODEL_STEP6(parameter,K,c)
% パラメータ変更とMATLAB/MEX一致試験。結果はZIPへ直接出力。
if nargin<1,o=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");o.set("loadmass",0.14);o.set("cableL",2);parameter=o.get;end
p0=parameter(:).';if nargin<2,agent=struct('parameter',struct('get',@()p0),'plant',[]);K=Controller_HL_Suspended_Load(.025,agent);end
if nargin<3,c=struct('Tb',.5,'PD',[2 2]);end
f=fileparts(mfilename('fullpath'));target=fullfile(f,['MODEL_RESULT_STEP6_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')) '.zip']);
s=java.util.zip.ZipOutputStream(java.io.FileOutputStream(target));guard=onCleanup(@()s.close());
lines={sprintf('MEX available=%d',exist('PM_PREDICT_MEX','file')==3),'MEX equivalence test, not full HLC prediction accuracy test.'};rows=[];
for j=1:5
 p=p0; C=c; G=struct('F1',K.F1,'F2',K.F2,'F3',K.F3);h=K.dt;
 switch j,case 2,p(20)=1.5*p(20);case 3,p(21)=.75*p(21);case 4,p(1)=1.2*p(1);p(9)=.98*p(9);case 5,G.F1=1.1*G.F1;G.F2=.9*G.F2;G.F3=1.1*G.F3;C.Tb=.8*C.Tb;C.PD=1.2*C.PD;h=.8*h;end
 E=PM04_TRANSITION(G,h);lines{end+1}=sprintf('case=%d p=%s F1=%s F2=%s F3=%s h=%g Tb=%g PD=%s',j,mat2str(p,16),mat2str(G.F1),mat2str(G.F2),mat2str(G.F3),h,C.Tb,mat2str(C.PD));
 for i=1:100
  t=i*.07;q=[.15*sin(t);.12*cos(t);-1];q=q/norm(q);w=[.1*cos(t);-.08*sin(t);0];w=w-q*(q'*w);x=[.2*sin(t);.3*cos(t);4;.2;.1;0;q;w];b=[.08*sin(t);.1*cos(t);1];b=b/norm(b);r=zeros(28,1);r(1:3)=x(1:3)+p(21)*q+[.1;-.05;.02];r(5:7)=[.1;.2;0];r(9:11)=[.2*sin(t);.1*cos(t);.1];
  for m=1:6
   try
    z=x;switch m,case 1,u=[.2;-.1;.1];case 2,u=[.2;-.1;(p(1)+p(20))*p(9)];case 3,z=[x;b];u=[(p(1)+p(20))*p(9);0;0;1];case 4,z=zeros(14,1);z(1:2)=r(1:2);z(3:4)=r(5:6);z(13:14)=r([3 7]);u=r;case 5,u=r;case 6,z=[x;b];u=r;end
    [a,ya]=PM_MODEL_STEP(m,z,u,p,G,C,h,E);[v,yv]=PM_MODEL_STEP_FAST(m,z,u,p,G,C,h,E);
    tt=tic;[~,~]=PM_MODEL_STEP(m,z,u,p,G,C,h,E);tm=toc(tt);tt=tic;[~,~]=PM_MODEL_STEP_FAST(m,z,u,p,G,C,h,E);tf=toc(tt);
    rows(end+1,:)=[j,i,m,max(abs(a-v)),norm(ya.pQ-yv.pQ),norm(ya.pL-yv.pL),tm,tf, double(exist('PM_PREDICT_MEX','file')==3 && m~=4)];
   catch ME,lines{end+1}=sprintf('ERROR case%d sample%d model%d %s',j,i,m,ME.message);end
  end
 end
end
for m=1:6,a=rows(rows(:,3)==m,:);if ~isempty(a),lines{end+1}=sprintf('M%02d count=%d max_errors=%s median_matlab=%g median_fast=%g mex_count=%d',m,size(a,1),mat2str(max(a(:,4:6),[],1)),median(a(:,7)),median(a(:,8)),sum(a(:,9)));end,end
put(s,'summary.txt',strjoin(lines,newline));put(s,'comparison.csv',['case,sample,model,state_max_error,pQ_error,pL_error,matlab_s,fast_s,mex_used' newline sprintf([repmat('%.16g,',1,8),'%.16g\n'],rows')]);clear guard;disp(target);
end
function put(s,n,a)
s.putNextEntry(java.util.zip.ZipEntry(n));b=typecast(unicode2native(a,'UTF-8'),'int8');s.write(b,0,numel(b));s.closeEntry();
end
