function TEST_MODEL_STEP21(parameter,K)
% 連続モデルの出力微分と状態方程式の整合性を検証。未来予測なし。
if nargin<1,o=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");o.set("loadmass",0.14);o.set("cableL",2);parameter=o.get;end
p=parameter(:).';if nargin<2,a=struct('parameter',struct('get',@()p),'plant',[]);K=Controller_HL_Suspended_Load(.025,a);end
rng(20); rows=zeros(0,12); errors={};
for j=1:5
 P=p;G=K;switch j,case 2,P(20)=1.5*P(20);case 3,P(21)=.75*P(21);case 4,P(1)=1.2*P(1);P(9)=.98*P(9);case 5,G.F1=1.1*G.F1;G.F2=.9*G.F2;G.F3=1.1*G.F3;end
 for i=1:100
  try
   R=.1*randn(4,7);R(3,1)=2;r=R(:);X=R(1:2,1:6)+.05*randn(2,6);x=[X(:);R(3,1:2)'+.05*randn(2,1)];
   [d,y]=PM04_MODEL(x,r,P,G,'continuous');
   [ep,ev,n,scale]=PM04_ANALYTIC_CHECK(x,r,P,G);
   dr=[R(:,2:7),zeros(4,1)]; E=zeros(1,6);
   for k=1:3
    h=10^(-4-k); yp=PM04_OUTPUT(x+h*d,r+h*dr(:),P,G);ym=PM04_OUTPUT(x-h*d,r-h*dr(:),P,G);
    E(2*k-1:2*k)=[norm((yp.pQ-ym.pQ)/(2*h)-y.vQ),norm((yp.vQ-ym.vQ)/(2*h)-y.aQ)];
   end
   rows(end+1,:)=[j,i,n,scale,ep,ev,E];
  catch ME,errors{end+1}=sprintf('%d,%d: %s',j,i,ME.message);end
 end
end
folder=fileparts(mfilename('fullpath'));target=fullfile(folder,['MODEL_RESULT_STEP21_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')) '.zip']);s=java.util.zip.ZipOutputStream(java.io.FileOutputStream(target));guard=onCleanup(@()s.close());
put(s,'consistency.csv',['case,sample,n,acceleration_scale,analytic_p_error,analytic_v_error,fd5_p,fd5_v,fd6_p,fd6_v,fd7_p,fd7_v' newline sprintf([repmat('%.16g,',1,11),'%.16g\n'],rows')]);put(s,'summary.txt',sprintf('rows=%d errors=%d\n%s',size(rows,1),numel(errors),strjoin(errors,newline)));clear guard;disp(target);
end
function put(s,n,v)
s.putNextEntry(java.util.zip.ZipEntry(n));b=typecast(unicode2native(v,'UTF-8'),'int8');s.write(b,0,numel(b));s.closeEntry();
end
