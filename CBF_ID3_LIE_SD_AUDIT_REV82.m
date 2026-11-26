function report=CBF_ID3_LIE_SD_AUDIT_REV82()
% Read-only synthetic audit of the INSTALLED ID3 evaluator, not a flight.
% Run addpath(genpath(projectRoot)) first. No controller/plant edits.
% Output fixed ZIP next to this file, including failures where possible.
root=fileparts(mfilename('fullpath')); if isempty(root),root=pwd;end
out=fullfile(root,'CBF_ID3_LIE_SD_REV82_RESULTS.zip');
tmp=tempname;mkdir(tmp);clean=onCleanup(@()rmdir(tmp,'s')); %#ok<NASGU>
report=struct('status','NOT_RUN','error','','H',.025);
try
 assert(~isempty(which('CBF_REAL_D2T_ALL_EVAL')),'REV82:Path','Add active project paths first.');
 assert(~isempty(which('CBF_REAL_D2T_JET')),'REV82:Path','Active jet missing.');
 report.evaluator=which('CBF_REAL_D2T_ALL_EVAL');report.jet=which('CBF_REAL_D2T_JET');
 copyfile(report.evaluator,fullfile(tmp,'USED_ALL_EVAL.m'));copyfile(report.jet,fullfile(tmp,'USED_JET.m'));
 P=struct('m',.762,'J',[.02237568;.02985236;.0480374],'gravity',9.81,'mL',.14009523265823515,'cableL',2,'dstx',0,'dsty',0);
 G=geom(P);o=opts();H=report.H; M=P.m+P.mL;
 part=struct('kind','ellipsoid','center',[2;.3;1.7],'params',struct('axes',[.4;.6;.7]),'R',eye(3));
 % All nine rows (including currently disabled LOAD_SPHERE and TENSION_MIN).
 rng(82);Alog=cell(0,1);Vlog=zeros(0,12);maxA=0;maxLower=0;maxAffine=0;maxJet=0;
 for k=1:60
  PP=P;PP.m=P.m*(.7+.6*rand);PP.mL=P.mL*(.5+rand);PP.cableL=1+2*rand;PP.J=P.J.*(.7+.6*rand(3,1));GG=geom(PP);
  q=[1;.2*randn(3,1)];q=q/norm(q);p=[.5*randn(2,1);-1];p=p/norm(p);wl=cross(p,.2*randn(3,1));
  x=[q;.2*randn(3,1);.2*randn(2,1);2;.2*randn(3,1);p;wl];T=4+10*rand;if mod(k,10)==0,T=0;end
  y=[x;T;.2*randn];ww=[30*randn;.2*randn(2,1)];tz=.05;
  a=CBF_REAL_D2T_ALL_EVAL(y,zeros(3,1),tz,PP,GG,part,o);b=CBF_REAL_D2T_ALL_EVAL(y,ww,tz,PP,GG,part,o,a.plan);
  A=analytic(y,PP,GG,part);assert(isequal(size(A),size(a.A)),'REV82:Rows');
  deg=cellfun(@numel,a.stages)-1;assert(isequal(deg(:),[4;4;4;2;4;4;4;4;2]),'REV82:Degree');
  maxA=max(maxA,max(abs(A(:)-a.A(:))./(1+abs(A(:)))));maxLower=max(maxLower,max(abs(b.lower-a.lower)./(1+abs(a.lower))));maxAffine=max(maxAffine,max(abs(b.last-a.b-A*ww)./(1+abs(b.last))));
  for j=1:numel(deg)
   r=deg(j);ja=a.hTaylor{j}(:).*factorial((0:4)');jb=b.hTaylor{j}(:).*factorial((0:4)');
   ej=max(abs(jb(1:r)-ja(1:r))./(1+abs(ja(1:r))));et=abs(jb(r+1)-ja(r+1)-A(j,:)*ww)/(1+abs(jb(r+1)));maxJet=max([maxJet,ej,et]);
   Alog{end+1,1}=a.names{j};Vlog(end+1,:)=[k,r,T,A(j,:),a.A(j,:),ej,et,norm(A(j,:))]; %#ok<AGROW>
  end
 end
 report.maxA=maxA;report.maxLower=maxLower;report.maxAffine=maxAffine;report.maxJet=maxJet;
 tab=array2table(Vlog,'VariableNames',{'caseId','degree','T','A_nu','A_tx','A_ty','code_nu','code_tx','code_ty','lowerJetError','topJetError','rowNorm'});tab.name=string(Alog);writetable(tab,fullfile(tmp,'LIE_ROWS.csv'));
 % Exact vertical invariant motion: R=I, p=-e3, both angular velocities zero.
 % Initial stages strictly positive, chosen analytically; all four gains unchanged.
 o.tensionEnabled=false;empty=part([]);C=[1 0 0 0 0;2 1 0 0 0;8 6 1 0 0;64 56 14 1 0;1024 960 280 30 1];
 target=[.05;.05;1e-4;1e-4;1e-3];d=C\target;T0=M*(P.gravity+d(3));q0=M*d(4);nu0=M*d(5);
 vv=zeros(0,9);err=0;minTop=zeros(2,1);minLower=minTop;minAllTop=minTop;topPoly=zeros(2,5);
 for c=1:2
  dc=d;if c==2,dc(5)=0;end;nu=M*dc(5);assert(CBF_REAL_D2T_INPUT_KERNEL(T0,q0,H,[0;20],nu),'REV82:Actuator');
  pol=zeros(1,5);for k=0:4,for j=0:4-k,pol(k+1)=pol(k+1)+C(5,j+1)*dc(j+k+1)/factorial(k);end,end
  topPoly(c,:)=pol;rr=roots(fliplr((1:4).*pol(2:5)));tt=[0;H;real(rr(abs(imag(rr))<1e-10 & real(rr)>0 & real(rr)<H))];minTop(c)=min(polyval(fliplr(pol),tt));
  minLower(c)=Inf;minAllTop(c)=Inf;
  for t=linspace(0,H,101)
   dj=zeros(5,1);for j=0:4,for k=j:4,dj(j+1)=dj(j+1)+dc(k+1)*t^(k-j)/factorial(k-j);end,end
   x=[1;0;0;0;zeros(3,1);0;0;G.loadSafetyRadius+dj(1);0;0;dj(2);0;0;-1;zeros(3,1)];
   T=T0+q0*t+.5*nu*t^2;qT=q0+nu*t;z=CBF_REAL_D2T_ALL_EVAL([x;T;qT],[nu;0;0],0,P,G,empty,o);j=find(strcmp(z.names,'GROUND_LOAD'));expected=C*dj;actual=z.stages{j};err=max(err,max(abs(actual-expected)./(1+abs(expected))));
   minLower(c)=min(minLower(c),min(actual(1:4)));minAllTop(c)=min(minAllTop(c),min(z.last));vv(end+1,:)=[c,t,T,nu,actual(:).']; %#ok<AGROW>
  end
 end
 writetable(array2table(vv,'VariableNames',{'caseId','time','T','nu','h','psi1','psi2','psi3','psi4'}),fullfile(tmp,'SD_VERTICAL.csv'));
 report.verticalError=err;report.verticalMinTopExact=minTop;report.verticalMinLowerSampled=minLower;report.verticalAllTopSampled=minAllTop;report.verticalTopPolynomialAscending=topPoly;
 % Exact non-viable boundary of LOAD_SPHERE: generic fourth-order coefficient zero.
 a=20*pi/180;T=M*P.gravity/cos(a);q=[cos(a/2);0;sin(a/2);0];x=[q;zeros(3,1);0;0;3;zeros(3,1);0;0;-1;zeros(3,1)];
 sph=struct('kind','sphere','center',[G.loadSafetyRadius+.5;0;3],'params',struct('radius',.5));
 z=CBF_REAL_D2T_ALL_EVAL([x;T;0],zeros(3,1),0,P,G,sph,o);j=find(startsWith(z.names,'LOAD_SPHERE'));expected=-P.gravity*T*sin(a)/(P.m*P.cableL);
 report.loadBoundaryA=z.A(j,:);report.loadBoundaryStages=z.stages{j};report.loadBoundaryExpectedPsi4=expected;
 assert(max([maxA,maxLower,maxAffine,maxJet,err])<1e-8,'REV82:Mismatch','Analytic/evaluator mismatch.');
 assert(minTop(1)<0&&minLower(1)<0&&minTop(2)>0&&minAllTop(2)>0&&all(topPoly(2,:)>=-1e-10),'REV82:VerticalCase');
 assert(norm(z.A(j,:))<1e-9&&max(abs(z.stages{j}(1:4)))<1e-9&&abs(z.last(j)-expected)<1e-8&&expected<0,'REV82:LoadBoundary');
 report.status='PASS_SYNTHETIC_ONLY';
catch ME
 report.status='FAILED_OR_INCOMPLETE';report.error=getReport(ME,'extended','hyperlinks','off');
end
save(fullfile(tmp,'AUDIT.mat'),'report');fid=fopen(fullfile(tmp,'REPORT.txt'),'w');fprintf(fid,'%s\n',report.status);fprintf(fid,'%s\n',evalc('disp(report)'));fclose(fid);
files=dir(tmp);files=files(~[files.isdir]);zpath=[tempname(root),'.zip'];zip(zpath,{files.name},tmp);movefile(zpath,out,'f');disp(report);fprintf('Result: %s\n',out);
end
function G=geom(P)
 G=CBF_COMMON_GEOMETRY(P,struct());G.cableAxisShort=.2;G.cableAxisLong=max(P.cableL/2+.02,.2);G.cableCenterFromLoad=.5;
end
function o=opts()
 o=struct('mode','CENTER','droneSphereEnabled',true,'loadSphereEnabled',true,'extras',true,'bodyEnabled',true,'cableEnabled',true,'groundEnabled',true,'tensionEnabled',true,'obsLambda',[2;4;8;16],'bodyLambda',[2;2],'cableLambda',[1;2;8;16],'groundLambda',[2;4;8;16],'tensionLambda',[2;2],'bodyDeg',40,'cableDeg',60,'groundZ',0,'tensionMin',0);
end
function A=analytic(y,P,G,part)
 q=y(1:4);a=q(1);b=q(2);c=q(3);d=q(4);R=[a*a+b*b-c*c-d*d,2*(b*c-a*d),2*(b*d+a*c);2*(b*c+a*d),a*a-b*b+c*c-d*d,2*(c*d-a*b);2*(b*d-a*c),2*(c*d+a*b),a*a-b*b-c*c+d*d];
 p=y(14:16);T=y(20);L=P.cableL;M=P.m+P.mL;e=[0;0;1];N=eye(3)-p*p.';B=[R(:,3),-T*R(:,2)/P.J(1),T*R(:,1)/P.J(2)];
 QO=part.R*diag(part.params.axes.^2)*part.R.';A=zeros(9,3);
 frac=[G.cableCenterFromLoad,1,0];short=[G.cableAxisShort,G.droneSafetyRadius,G.loadSafetyRadius];long=[G.cableAxisLong,G.droneSafetyRadius,G.loadSafetyRadius];
 for j=1:3
  de=long(j)^2-short(j)^2;Q=short(j)^2*eye(3)+de*(p*p.');D=y(8:10)-frac(j)*L*p-part.center;dn=norm(D);n=D/dn;sc=sqrt(n.'*Q*n);so=sqrt(n.'*QO*n);
  gD=n+(eye(3)-n*n.')*(D-Q*n/sc-QO*n/so)/dn;gp=-de*(p.'*n)*n/sc;
  v=p*(p.'*gD)/M-N*(gp-frac(j)*L*gD)/(P.m*L);A(j,:)=v.'*B;
 end
 A(4,:)=[0,-R(3,2)/P.J(1),R(3,1)/P.J(2)];A(5,:)=e.'*N*B/(P.m*L);
 A(6,:)=(p(3)*p/M).'*B;A(7,:)=(p(3)*p/M+N*e/P.m).'*B;
 de=G.cableAxisLong^2-G.cableAxisShort^2;sz=sqrt(G.cableAxisShort^2+de*p(3)^2);beta=G.cableCenterFromLoad*L+de*p(3)/sz;
 A(8,:)=(p(3)*p/M+beta*N*e/(P.m*L)).'*B;A(9,:)=-P.mL*p.'*B/M;
end
