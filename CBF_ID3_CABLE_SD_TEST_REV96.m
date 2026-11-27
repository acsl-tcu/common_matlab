function report=CBF_ID3_CABLE_SD_TEST_REV96(inputZip)
% Independent saved-state A/B comparison. No GUI, no main-project writes.
root=fileparts(mfilename('fullpath'));
if nargin<1||isempty(inputZip),inputZip=fullfile(root,'CBF_ID3_CABLE_CAUSE_REV94_RESULTS.zip');end
out=fullfile(root,'CBF_ID3_CABLE_SD_REV96_RESULTS.zip');tmp=tempname;mkdir(tmp);cleanup=onCleanup(@()rmdir(tmp,'s')); %#ok<NASGU>
res=fullfile(tmp,'results');src=fullfile(tmp,'archive');work=fullfile(tmp,'work');mkdir(res);mkdir(src);mkdir(work);
report=struct('status','NOT_RUN','error','','scope','Offline one-hold nominal-model A/B comparison; not recursive or robust closed-loop safety');
try
 assert(isfile(inputZip),'REV96:Input','Place REV94 results ZIP beside this m-file.');unzip(inputZip,src);
 assert(isfile(fullfile(src,'SNAPSHOTS.mat'))&&isfile(fullfile(src,'CROSSINGS.csv')),'REV96:Archive');
 % Execute only hash-checked archived original functions, in isolated temp directory.
 names={'CBF_REAL_D2T_ALL_EVAL','CBF_REAL_D2T_JET','CBF_REAL_D2T_INPUT_KERNEL','Eul2Quat','Quat2Eul','with_load_model_euler_for_HL'};
 hashes={'1947a55f118526fafe6c3d60a09a79d415d458a2430f80937b74c9f855707270','ac687a6168edd51070f36b7067eebeb09e6d7868c87f2272666444b836a780c6','d2c4721a1eb6e89966602b41057725fd50d10be2865b33a1654b71d699844c0a','e453eb4cb2d38ac7757e655092df02f67f78da74f044422d461d9ebf5e2a5488','a1a1506e5778906ee601d8e517c587f01acbcb8fb9f97529a906350dcd755e62','d1a7b7e3fec8f165b8544afa816a0562f3bcfe6c9e5f392a68a93bd950d69de4'};
 for i=1:numel(names)
    f=fullfile(src,['USED_',names{i},'.m']);assert(strcmp(hash96(f),hashes{i}),'REV96:Source','Archived source hash mismatch: %s',names{i});copyfile(f,fullfile(work,[names{i},'.m']));
 end
 oldpath=path;oldpwd=pwd;restore=onCleanup(@()restore96(oldpath,oldpwd)); %#ok<NASGU>
 addpath(root,'-begin');addpath(work,'-begin');cd(work);rehash;
 for i=1:numel(names),assert(strcmpi(which(names{i}),fullfile(work,[names{i},'.m'])),'REV96:Path','Unexpected function resolution: %s',names{i});end
 assert(exist('quadprog','file')==2||exist('quadprog','file')==6,'REV96:Toolbox','Optimization Toolbox quadprog required.');
 D=load(fullfile(src,'SNAPSHOTS.mat'),'sn','cfg','pp','H');H=D.H;cfg=D.cfg;S=cfg.paperControlScale(:);assert(abs(H-.025)<1e-12&&cfg.cbfId==3&&all(S>0));
 valid=find(~cellfun(@isempty,D.sn));obs=valid(cellfun(@(a)~isempty(a.parts),D.sn(valid)));assert(~isempty(obs));
 cr=readtable(fullfile(src,'CROSSINGS.csv'));ci=unique(cr.index(:));
 % All crossings plus preceding safe candidates, periodic flight coverage.
 ids=intersect(valid,unique([obs(1:40:end);obs(end);ci;ci-1]));ids=ids(:);report.indices=ids.';report.count=numel(ids);
 qopts=optimoptions('quadprog','Display','off','ConstraintTolerance',1e-10,'OptimalityTolerance',1e-10);
 rows=cell(0,18);details=cell(0,13);dense=cell(0,8);errs=cell(0,5);srows=cell(0,7);certCount=zeros(1,2);pointCount=zeros(1,2);numCount=zeros(1,2);eligible=0;verify=cell(0,11);
 radii=[.01,.05,.20];nslab=4;ngrid=33;
 fprintf('[REV96] %d saved states, A/B, no new flight.\n',numel(ids));
 for ii=1:numel(ids)
  k=ids(ii);a=D.sn{k};fprintf('[REV96] %d/%d index=%d t=%.3f\n',ii,numel(ids),k,a.t);
  try
   z=CBF_REAL_D2T_ALL_EVAL(a.y,a.w,a.tz,a.P,a.G,a.parts,a.o,a.plan);
   er=max([0;abs(z.A(:)-a.z.A(:))./(1+abs(a.z.A(:)));abs(z.last(:)-a.z.last(:))./(1+abs(a.z.last(:)));abs(z.lower(:)-a.z.lower(:))./(1+abs(a.z.lower(:)))]);
   assert(er<1e-10&&isequal(z.names,a.z.names),'REV96:Replay');assert(a.P.dstx==0&&a.P.dsty==0,'REV96:Disturbance','This nominal original-RHS test requires zero modeled disturbance.');
   K=CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),H,cfg.paperThrustBounds);assert(K.ok,'REV96:Kernel');
   tb=cfg.paperTorqueBounds;lo=[K.nu(1);tb(1:2,1)];hi=[K.nu(2);tb(1:2,2)];assert(all(a.w>=lo-1e-8&a.w<=hi+1e-8)&&a.tz>=tb(3,1)&&a.tz<=tb(3,2));
   v0=a.w./S;vl=lo./S;vu=hi./S;A=z.A.*S.';b=z.b;
   tbase=tic;[F0,~]=roll96(a,a.w,D.pp,H,ngrid);baseMs=1000*toc(tbase);[top0,low0]=mins96(F0);
   initSafe=all(z.lower>=0);eligible=eligible+initSafe;srows(end+1,:)={k,a.t,initSafe,min(z.lower),er,top0,low0}; %#ok<AGROW>
   rows(end+1,:)=makeRow(k,a,'CT_LOGGED',0,initSafe,true,false,top0,low0,a.w,0,0,0,baseMs,min(z.last)); %#ok<AGROW>
   % Lower-stage invalid states are explicitly ineligible for invariance.
   if ~initSafe,continue;end
   % Point interval evaluation cross-check for independent derived jets.
   point=CBF_ID3_SD_BOUND_REV96(a,a.w,a.w,H,0);
   for j=1:numel(z.names)
     p=point.initial{j};v=z.stages{j};tol=1e-9*(1+abs(v));assert(all(v>=p(:,1)-tol&v<=p(:,2)+tol),'REV96:IntervalJet','Initial interval jets disagree with current evaluator.');
   end
   for rr=radii
    l=max(vl,v0-rr);u=min(vu,v0+rr);if any(l>u),continue;end
    % Interval endpoints are actual represented box endpoints. Pass physical
    % bounds directly; solve normalized; certify containment after conversion.
    plo=max(lo,S.*l);phi=min(hi,S.*u);l=plo./S;u=phi./S;
    tBound=tic;
    try
     B=CBF_ID3_SD_BOUND_REV96(a,plo,phi,H,nslab);boundMs=1000*toc(tBound);
    catch ME
     errs(end+1,:)={k,a.t,rr,'BOUND',string(ME.identifier)+": "+string(ME.message)}; %#ok<AGROW>
     continue;
    end
    for j=1:numel(z.names)
      details(end+1,:)={k,a.t,rr,string(z.names{j}),B.slopeLower(j),B.slopeUpper(j),B.marginA(j),B.marginB(j),B.initial{j}(end-1,1),B.lowerOK(j),boundMs,B.picardIterations,B.slabs}; %#ok<AGROW>
    end
    for m=1:2
     if m==1,tag='A_INTERVAL';margin=B.marginA;else,tag='B_INTERVAL';margin=B.marginB;end
     tQP=tic;[v,flag]=qp96(A,b-margin,v0,l,u,qopts);qpMs=1000*toc(tQP);
     if isempty(v)
       rows(end+1,:)=makeRow(k,a,tag,rr,true,false,false,NaN,NaN,nan(3,1),NaN,boundMs,qpMs,0,NaN);continue; %#ok<AGROW>
     end
     w=min(max(S.*v,plo),phi);inside=all(w>=plo&w<=phi);kernelOK=CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),H,cfg.paperThrustBounds,w(1));
     tcheck=tic;C=CBF_ID3_SD_BOUND_REV96(a,w,w,H,0,B.slopeLower);certMs=1000*toc(tcheck);
     if m==1,cert=inside&&kernelOK&&all(C.gateA);else,cert=inside&&kernelOK&&all(C.gateB);end
     [F,td]=roll96(a,w,D.pp,H,ngrid);[top,low]=mins96(F);certCount(m)=certCount(m)+cert;
     if cert&&((m==1&&top < -1e-7)||low < -1e-7),error('REV96:CertificateContradiction','Dense numerical replay contradicts interval gate.');end
     rows(end+1,:)=makeRow(k,a,tag,rr,true,flag>0,cert,top,low,w,norm((w-a.w)./S),boundMs,qpMs,certMs,min(A*(w./S)+b-margin)); %#ok<AGROW>
     verify(end+1,:)={k,a.t,tag,rr,inside,kernelOK,all(C.lowerOK),min(C.gateALower),min(C.gateBLower),cert,NaN}; %#ok<AGROW>
     if cert||k==ci(1),dense=appendDense(dense,k,a,tag,rr,td,F);end
    end
   end
   % Candidate-specific verified refinement. A slope bound at one input is
   % NOT valid for another input. Recompute the entire interval enclosure
   % at EACH returned candidate, and certify only its own gate.
   for m=1:2
    if m==1,tag='A_POINT';else,tag='B_POINT';end
    try
     v=v0;w=a.w;cert=false;mb=zeros(size(b));qms=0;bms=0;flag=1;C=[];itDone=0;
     for it=1:5
      itDone=it;tt=tic;C=CBF_ID3_SD_BOUND_REV96(a,w,w,H,16);bms=bms+1000*toc(tt);
      ker=CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),H,cfg.paperThrustBounds,w(1));inside=all(w>=lo&w<=hi);
      if m==1,gate=all(C.gateA);newMargin=C.marginA;else,gate=all(C.gateB);newMargin=C.marginB;end
      cert=inside&&ker&&gate;if cert||it==5,break;end
      mb=max(mb,newMargin);tt=tic;[vn,flag]=qp96(A,b-mb,v0,vl,vu,qopts);qms=qms+1000*toc(tt);
      if isempty(vn),break;end
      wn=min(max(S.*vn,lo),hi);if isequal(wn,w),break;end;w=wn;v=w./S;
     end
     [F,td]=roll96(a,w,D.pp,H,ngrid);[top,low]=mins96(F);pointCount(m)=pointCount(m)+cert;
     if cert&&((m==1&&top < -1e-7)||low < -1e-7),error('REV96:CertificateContradiction','Point gate contradicted by numerical replay.');end
     rows(end+1,:)=makeRow(k,a,tag,NaN,true,flag>0,cert,top,low,w,norm((w-a.w)./S),bms,qms,0,min(A*(w./S)+b)); %#ok<AGROW>
     verify(end+1,:)={k,a.t,tag,NaN,inside,ker,all(C.lowerOK),min(C.gateALower),min(C.gateBLower),cert,itDone}; %#ok<AGROW>
     for j=1:numel(z.names),details(end+1,:)={k,a.t,NaN,string(z.names{j})+"/"+string(tag),C.slopeLower(j),C.slopeUpper(j),C.marginA(j),C.marginB(j),C.initial{j}(end-1,1),C.lowerOK(j),bms,C.picardIterations,C.slabs};end %#ok<AGROW>
     if cert||k==ci(1),dense=appendDense(dense,k,a,tag,NaN,td,F);end
    catch ME
     errs(end+1,:)={k,a.t,NaN,tag,string(ME.identifier)+": "+string(ME.message)}; %#ok<AGROW>
     if strcmp(ME.identifier,'REV96:CertificateContradiction'),rethrow(ME);end
    end
   end
   % Independent numerical collocation QP comparator (not a certificate).
   % Local trust radius .20 is a search restriction, not a physical limit.
   rr=radii(end);l=max(vl,v0-rr);u=min(vu,v0+rr);
   for m=1:2
    if m==1,tag='A_NUMERIC';else,tag='B_NUMERIC';end
    tn=tic;
    try
     [v,flag]=numericQP(a,D.pp,H,S,v0,l,u,A,b,m,qopts);
     elapsed=1000*toc(tn);
     if isempty(v),rows(end+1,:)=makeRow(k,a,tag,rr,true,false,false,NaN,NaN,nan(3,1),NaN,0,elapsed,0,NaN);continue;end %#ok<AGROW>
     w=min(max(S.*v,lo),hi);[F,td]=roll96(a,w,D.pp,H,ngrid);[top,low]=mins96(F);ker=CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),H,cfg.paperThrustBounds,w(1));
     pass=ker&&low>=-1e-8&&min(A*(w./S)+b)>=-1e-8&&(m==2||top>=-1e-8);numCount(m)=numCount(m)+pass;
     rows(end+1,:)=makeRow(k,a,tag,rr,true,flag>0,false,top,low,w,norm((w-a.w)./S),0,elapsed,0,min(A*(w./S)+b)); %#ok<AGROW>
     verify(end+1,:)={k,a.t,tag,rr,all(w>=lo&w<=hi),ker,low>=-1e-8,NaN,NaN,pass,NaN}; %#ok<AGROW>
     dense=appendDense(dense,k,a,tag,rr,td,F);
    catch ME
     errs(end+1,:)={k,a.t,rr,tag,string(ME.identifier)+": "+string(ME.message)}; %#ok<AGROW>
    end
   end
  catch ME
   errs(end+1,:)={k,a.t,NaN,'STATE',string(ME.identifier)+": "+string(ME.message)}; %#ok<AGROW>
   if strcmp(ME.identifier,'REV96:CertificateContradiction'),rethrow(ME);end
  end
 end
 report.eligible=eligible;report.uniformBoxCertificateCandidates=certCount;report.pointCertificateCandidates=pointCount;report.numericDensePass=numCount;report.errors=size(errs,1);report.replayed=size(srows,1);
 report.status='COMPLETED_NOMINAL_AB_COMPARISON';if size(srows,1)~=numel(ids)||any(strcmp(errs(:,4),'STATE')),report.status='PARTIAL_NOMINAL_AB_COMPARISON';end
 report.note='Interval gate counts are candidate counts, not unique state coverage; local box rejection or numerical solver failure is not proof of infeasibility.';
catch ME
 report.status='FAILED_OR_INCOMPLETE';report.error=getReport(ME,'extended','hyperlinks','off');
end
% Persist partial data even on errors; output fixed sibling ZIP.
if exist('rows','var'),writetable(cell2table(rows,'VariableNames',{'index','time','method','radius','initialSafe','qpOK','intervalGate','minTop','minLower','nu','tauX','tauY','normalizedDelta','boundMs','qpMs','checkOrBaselineMs','affineResidual','reserved'}),fullfile(res,'COMPARE.csv'));end
if exist('details','var'),writetable(cell2table(details,'VariableNames',{'index','time','radius','row','slopeLower','slopeUpper','marginA','marginB','initialPrevLower','initialLowerOK','boundMs','picardIterations','slabs'}),fullfile(res,'BOUNDS.csv'));end
if exist('verify','var'),writetable(cell2table(verify,'VariableNames',{'index','time','method','radius','insideInputBox','kernelOK','lowerOK','gateALower','gateBLower','methodPass','iterations'}),fullfile(res,'VERIFY.csv'));end
if exist('dense','var'),writetable(cell2table(dense,'VariableNames',{'index','time','method','radius','s','row','stage','value'}),fullfile(res,'DENSE.csv'));end
if exist('errs','var'),writetable(cell2table(errs,'VariableNames',{'index','time','radius','phase','error'}),fullfile(res,'ERRORS.csv'));end
if exist('srows','var'),writetable(cell2table(srows,'VariableNames',{'index','time','initialSafe','initialLowerMin','replayError','baselineMinTop','baselineMinLower'}),fullfile(res,'SCAN.csv'));end
save(fullfile(res,'REPORT.mat'),'report');fid=fopen(fullfile(res,'REPORT.txt'),'w');fprintf(fid,'%s\n%s\n',report.status,evalc('disp(report)'));fclose(fid);
files=dir(res);files=files(~[files.isdir]);zp=[tempname(root),'.zip'];zip(zp,{files.name},res);movefile(zp,out,'f');disp(report);fprintf('Result ZIP: %s\n',out);
if exist('restore','var'),clear restore;end
end
function row=makeRow(k,a,tag,rr,eligible,qp,cert,top,low,w,delta,bms,qms,cms,resid)
row={k,a.t,tag,rr,eligible,qp,cert,top,low,w(1),w(2),w(3),delta,bms,qms,cms,resid,0};
end
function [v,flag]=qp96(A,b,v0,l,u,opts)
% A*v+b>=0; tiny numerical solver buffer only, not a safety margin.
scale=max([abs(b),max(abs(A),[],2),1e-9*ones(size(b))],[],2);AA=A./scale;bb=b./scale;
if all(v0>=l&v0<=u)&&all(AA*v0+bb>=1e-10),v=v0;flag=1;return;end
[v,~,flag]=quadprog(eye(3),-v0,-AA,bb-1e-10,[],[],l,u,[],opts);
if isempty(v)||flag<=0||any(~isfinite(v)),v=[];return;end
v=min(max(v,l),u);if any(AA*v+bb < -1e-9),v=[];flag=-10;end
end
function [v,flag]=numericQP(a,pp,H,S,v0,l,u,A,b,m,opts)
% Finite-difference collocation linearization, up to 3 relinearizations.
% All trials use same original RHS, same state and constant held input.
v=min(max(v0,l),u);flag=1;
for it=1:3
 [F,~]=roll96(a,S.*v,pp,H,5);g=colloc96(F,m);if all(g>=1e-8)&&all(A*v+b>=-1e-10),return;end
 J=zeros(numel(g),3);
 for j=1:3
  v1=v;v2=v;v1(j)=min(u(j),v(j)+1e-4);v2(j)=max(l(j),v(j)-1e-4);
  if v1(j)==v2(j),continue;end
  F1=roll96(a,S.*v1,pp,H,5);F2=roll96(a,S.*v2,pp,H,5);J(:,j)=(colloc96(F1,m)-colloc96(F2,m))/(v1(j)-v2(j));
 end
 [vnew,flag]=qp96([A;J],[b;g-J*v],v0,l,u,opts);
 if isempty(vnew),v=[];return;end
 v=vnew;
end
end
function g=colloc96(F,m)
g=[];for j=1:numel(F),if m==1,v=F{j}(:,end);else,v=F{j}(2:end,end-1);end;g=[g;v(:)];end %#ok<AGROW>
end
function [F,t]=roll96(a,w,pp,H,n)
% Exact original 24-state generated RHS with quadratic thrust profile.
pp(20)=a.P.mL;pp(1)=a.P.m;pp(6:8)=a.P.J(:).';pp(9)=a.P.gravity;pp(21)=a.P.cableL;
y=a.y;p=y(14:16);pd=cross(y(17:19),p);x=[y(8:10)-a.P.cableL*p;Quat2Eul(y(1:4));y(11:13)-a.P.cableL*pd;y(5:7);y(8:19)];
t=linspace(0,H,n).';rhs=@(s,x)with_load_model_euler_for_HL(x,[y(20)+y(21)*s+.5*w(1)*s^2;w(2:3);a.tz],pp);
[~,xx]=ode45(rhs,t,x,odeset('RelTol',1e-11,'AbsTol',1e-12));F=cell(size(a.z.names));
for j=1:numel(F),F{j}=zeros(n,numel(a.z.stages{j}));end
for i=1:n
 s=t(i);x=xx(i,:).';q=Eul2Quat(x(4:6));q=q/norm(q);p=x(19:21);p=p/norm(p);
 yy=[q;x(10:18);p;x(22:24);y(20)+y(21)*s+.5*w(1)*s^2;y(21)+w(1)*s];
 z=CBF_REAL_D2T_ALL_EVAL(yy,w,a.tz,a.P,a.G,a.parts,a.o,a.plan);assert(isequal(z.names,a.z.names));
 for j=1:numel(F),F{j}(i,:)=z.stages{j}(:).';end
end
end
function [t,l]=mins96(F),t=Inf;l=Inf;for j=1:numel(F),t=min(t,min(F{j}(:,end)));x=F{j}(:,1:end-1);l=min(l,min(x(:)));end,end
function d=appendDense(d,k,a,tag,rr,t,F)
for j=1:numel(F),for i=1:numel(t),for s=1:size(F{j},2),d(end+1,:)={k,a.t,tag,rr,t(i),string(a.z.names{j}),s-1,F{j}(i,s)};end,end,end %#ok<AGROW>
end
function h=hash96(f)
fid=fopen(f,'rb');assert(fid>=0,'REV96:SourceRead');cl=onCleanup(@()fclose(fid)); %#ok<NASGU>
b=fread(fid,Inf,'*uint8');b(b==13)=[];md=java.security.MessageDigest.getInstance('SHA-256');md.update(typecast(b(:),'int8'));h=lower(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[]));
end
function restore96(p,d),cd(d);path(p);rehash;end
