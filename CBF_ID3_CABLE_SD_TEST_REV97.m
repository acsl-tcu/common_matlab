function report=CBF_ID3_CABLE_SD_TEST_REV97(inputZip)
% Offline timing experiment; no project writes or GUI. Original REV96 mathematics.
root=fileparts(mfilename('fullpath'));
if nargin<1||isempty(inputZip),inputZip=fullfile(root,'CBF_ID3_CABLE_CAUSE_REV94_RESULTS.zip');end
out=fullfile(root,'CBF_ID3_CABLE_SD_REV97_RESULTS.zip');tmp=tempname;mkdir(tmp);
cleanup=onCleanup(@()rmdir(tmp,'s')); %#ok<NASGU>
res=fullfile(tmp,'results');src=fullfile(tmp,'archive');work=fullfile(tmp,'work');mkdir(res);mkdir(src);mkdir(work);
report=struct('status','NOT_RUN','error','','scope','Offline native interval point-bound comparison; nominal one-hold only; logged applied input as objective reference');
rows=cell(0,21);timing=cell(0,8);errors=cell(0,3);scan=cell(0,5);
try
 assert(isfile(inputZip),'REV97:Input','Place REV94 results ZIP beside this m-file.');unzip(inputZip,src);
 names={'CBF_REAL_D2T_ALL_EVAL','CBF_REAL_D2T_JET','CBF_REAL_D2T_INPUT_KERNEL','Eul2Quat','Quat2Eul','with_load_model_euler_for_HL'};
 hashes={'1947a55f118526fafe6c3d60a09a79d415d458a2430f80937b74c9f855707270','ac687a6168edd51070f36b7067eebeb09e6d7868c87f2272666444b836a780c6','d2c4721a1eb6e89966602b41057725fd50d10be2865b33a1654b71d699844c0a','e453eb4cb2d38ac7757e655092df02f67f78da74f044422d461d9ebf5e2a5488','a1a1506e5778906ee601d8e517c587f01acbcb8fb9f97529a906350dcd755e62','d1a7b7e3fec8f165b8544afa816a0562f3bcfe6c9e5f392a68a93bd950d69de4'};
 for i=1:numel(names)
    f=fullfile(src,['USED_',names{i},'.m']);assert(strcmp(hash96(f),hashes{i}),'REV97:Source','Archived source hash mismatch: %s',names{i});copyfile(f,fullfile(work,[names{i},'.m']));
 end
 oldpath=path;oldpwd=pwd;restore=onCleanup(@()restore96(oldpath,oldpwd)); %#ok<NASGU>
 addpath(root,'-begin');addpath(work,'-begin');cd(work);rehash;
 for i=1:numel(names),assert(strcmpi(which(names{i}),fullfile(work,[names{i},'.m'])),'REV97:Path');end
 assert(exist('quadprog','file')==2||exist('quadprog','file')==6,'REV97:Toolbox','Optimization Toolbox quadprog required.');
 cc=mex.getCompilerConfigurations('C++','Selected');assert(~isempty(cc),'REV97:Compiler','No selected C++ MEX compiler. Run mex -setup C++ and retry.');
 compiler=string(cc(1).Name)+" "+string(cc(1).Manufacturer);report.compiler=char(compiler);
 if contains(compiler,'Microsoft','IgnoreCase',true),flag='COMPFLAGS=$COMPFLAGS /std:c++17 /fp:strict';
 elseif any(contains(compiler,["GNU","GCC","MinGW","Clang","g++"],'IgnoreCase',true)),flag='CXXFLAGS=$CXXFLAGS -std=c++17 -fno-fast-math -ffp-contract=off';
 else,error('REV97:Compiler','Unsupported compiler for strict interval arithmetic: %s',char(compiler));end
 t=tic;mex('-R2018a','-outdir',work,flag,fullfile(root,'CBF_ID3_SD_NATIVE_REV97.cpp'));report.compileMs=1000*toc(t);rehash;
 assert(strcmpi(which('CBF_ID3_SD_NATIVE_REV97'),fullfile(work,['CBF_ID3_SD_NATIVE_REV97.',mexext])),'REV97:NativePath');
 D=load(fullfile(src,'SNAPSHOTS.mat'),'sn','cfg','pp','H');H=D.H;cfg=D.cfg;assert(abs(H-.025)<1e-12&&cfg.cbfId==3&&all(cfg.paperControlScale(:)>0));
 valid=find(~cellfun(@isempty,D.sn));obs=valid(cellfun(@(a)~isempty(a.parts),D.sn(valid)));assert(~isempty(obs));cr=readtable(fullfile(src,'CROSSINGS.csv'));ci=unique(cr.index(:));ids=intersect(valid,unique([obs(1:40:end);obs(end);ci;ci-1]));ids=ids(:);
 qopts=optimoptions('quadprog','Display','off','ConstraintTolerance',1e-10,'OptimalityTolerance',1e-10);report.count=numel(ids);eligible=0;repeat=3;report.repeats=repeat;report.deadlineMs=25;report.targetMs=10;
 tags={'A_NATIVE16','B_NATIVE16','A_ADAPT4_16','B_ADAPT4_16'};
 % JIT/solver warm-up on an actual state, outside measured repeated trials.
 firstSafe=ids(find(cellfun(@(a)all(a.z.lower>=0),D.sn(ids)),1));assert(~isempty(firstSafe),'REV97:NoEligible');
 for im=1:4,trial97(D.sn{firstSafe},cfg,H,1+mod(im-1,2),im>2,qopts);end
 for ii=1:numel(ids)
  k=ids(ii);a=D.sn{k};fprintf('[REV97] %d/%d, t=%.3f\n',ii,numel(ids),a.t);
  try
   z=CBF_REAL_D2T_ALL_EVAL(a.y,a.w,a.tz,a.P,a.G,a.parts,a.o,a.plan);
   er=max([0;abs(z.A(:)-a.z.A(:))./(1+abs(a.z.A(:)));abs(z.last(:)-a.z.last(:))./(1+abs(a.z.last(:)));abs(z.lower(:)-a.z.lower(:))./(1+abs(a.z.lower(:)))]);
   assert(er<1e-10&&isequal(z.names,a.z.names),'REV97:Replay');initSafe=all(z.lower>=0);scan(end+1,:)={k,a.t,initSafe,min(z.lower),er}; %#ok<AGROW>
   if ~initSafe,continue;end;eligible=eligible+1;
   for im=1:4
    tag=tags{im};m=1+mod(im-1,2);adaptive=im>2;
    try
     T=zeros(repeat,1);last=[];stable=true;
     for rep=1:repeat
      tt=tic;Q=trial97(a,cfg,H,m,adaptive,qopts);T(rep)=1000*toc(tt);
      if rep>1,stable=stable&&Q.cert==last.cert&&norm((Q.w-last.w)./cfg.paperControlScale(:),inf)<1e-10;end;last=Q;
      timing(end+1,:)={k,a.t,tag,rep,T(rep),Q.boundMs,Q.qpMs,Q.calls}; %#ok<AGROW>
     end
     Q=last;assert(stable,'REV97:Repeat','Repeated candidate mismatch');
     % Re-evaluate original MATLAB interval proof at final physical input and same slab count. Not timed.
     Ref=CBF_ID3_SD_BOUND_REV96(a,Q.w,Q.w,H,Q.slabs);if m==1,refPass=all(Ref.gateA);else,refPass=all(Ref.gateB);end
     e=max(abs([Q.C.slopeLower-Ref.slopeLower;Q.C.slopeUpper-Ref.slopeUpper])./(1+abs([Ref.slopeLower;Ref.slopeUpper])));
     assert(e<1e-8,'REV97:NativeMismatch','Native vs MATLAB slope differs');
     zz=CBF_REAL_D2T_ALL_EVAL(a.y,Q.w,a.tz,a.P,a.G,a.parts,a.o,a.plan);je=0;
     for j=1:numel(zz.stages),v=zz.stages{j}(:);ini=Q.C.initial{j};je=max(je,max(abs(mean(ini,2)-v)./(1+abs(v))));end
     assert(je<1e-9,'REV97:NativeJet','Initial jet mismatch');
     [F,~]=roll96(a,Q.w,D.pp,H,33);[top,low]=mins96(F);
     if Q.cert&&((m==1&&top < -1e-7)||low < -1e-7),error('REV97:Contradiction','Dense replay contradicts native gate');end
     rows(end+1,:)={k,a.t,tag,Q.cert,refPass,e,je,Q.slabs,Q.calls,Q.iterations,median(T),max(T),sum(T>25),Q.boundMs,Q.qpMs,top,low,Q.w(1),Q.w(2),Q.w(3),norm((Q.w-a.w)./cfg.paperControlScale(:))}; %#ok<AGROW>
    catch ME,errors(end+1,:)={k,tag,string(ME.identifier)+": "+string(ME.message)};end %#ok<AGROW>
   end
  catch ME,errors(end+1,:)={k,'STATE',string(ME.identifier)+": "+string(ME.message)};end %#ok<AGROW>
 end
 report.eligible=eligible;report.replayed=size(scan,1);report.errors=size(errors,1);report.completed=size(rows,1);report.nativePass=zeros(1,4);report.matlabPass=zeros(1,4);report.gateDisagreement=zeros(1,4);for im=1:4,ix=strcmp(rows(:,3),tags{im});if any(ix),aPass=cell2mat(rows(ix,4));bPass=cell2mat(rows(ix,5));report.nativePass(im)=sum(aPass);report.matlabPass(im)=sum(bPass);report.gateDisagreement(im)=sum(aPass~=bPass);end;end;report.status='COMPLETED_NATIVE_TIMING_ONLY';if report.errors>0||report.completed~=4*eligible||report.replayed~=numel(ids),report.status='PARTIAL_NATIVE_TIMING';end
catch ME,report.status='FAILED_OR_INCOMPLETE';report.error=getReport(ME,'extended','hyperlinks','off');end
writetable(cell2table(rows,'VariableNames',{'index','time','method','nativeGate','matlabGate','slopeScaledError','initialJetScaledError','finalSlabs','boundCalls','iterations','medianMs','maxMs','over25','lastBoundMs','lastQpMs','minTop','minLower','nu','tauX','tauY','normalizedDelta'}),fullfile(res,'COMPARE.csv'));
writetable(cell2table(timing,'VariableNames',{'index','time','method','repeat','totalMs','boundMs','qpMs','boundCalls'}),fullfile(res,'TIMING.csv'));
writetable(cell2table(errors,'VariableNames',{'index','method','error'}),fullfile(res,'ERRORS.csv'));
writetable(cell2table(scan,'VariableNames',{'index','time','initialSafe','initialLowerMin','replayError'}),fullfile(res,'SCAN.csv'));
save(fullfile(res,'REPORT.mat'),'report');fid=fopen(fullfile(res,'REPORT.txt'),'w');fprintf(fid,'%s\n%s\n',report.status,evalc('disp(report)'));fclose(fid);
files=dir(res);files=files(~[files.isdir]);zp=[tempname(root),'.zip'];zip(zp,{files.name},res);movefile(zp,out,'f');disp(report);fprintf('Result ZIP: %s\n',out);
clear CBF_ID3_SD_NATIVE_REV97;
if exist('restore','var'),clear restore;end
end
function Q=trial97(a,cfg,H,m,adaptive,opts)
% Causal per-state computation: only current snapshot, no future log samples.
% Reference is saved applied input (not HLC nominal), as in REV96.
z=CBF_REAL_D2T_ALL_EVAL(a.y,a.w,a.tz,a.P,a.G,a.parts,a.o,a.plan);assert(all(z.lower>=0),'REV97:Initial');
S=cfg.paperControlScale(:);K=CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),H,cfg.paperThrustBounds);assert(K.ok,'REV97:Kernel');tb=cfg.paperTorqueBounds;lo=[K.nu(1);tb(1:2,1)];hi=[K.nu(2);tb(1:2,2)];assert(a.tz>=tb(3,1)&&a.tz<=tb(3,2));
v0=a.w./S;vl=lo./S;vu=hi./S;A=z.A.*S.';b=z.b;w=a.w;mb=zeros(size(b));cert=false;bms=0;qms=0;calls=0;
for it=1:5
 if adaptive,slabs=4;else,slabs=16;end
 tt=tic;C=CBF_ID3_SD_BOUND_REV97(a,w,w,H,slabs);bms=bms+1000*toc(tt);calls=calls+1;
 if m==1,gate=all(C.gateA);else,gate=all(C.gateB);end
 if adaptive&&~gate
   slabs=16;tt=tic;C=CBF_ID3_SD_BOUND_REV97(a,w,w,H,slabs);bms=bms+1000*toc(tt);calls=calls+1;
   if m==1,gate=all(C.gateA);else,gate=all(C.gateB);end
 end
 cert=gate&&all(w>=lo&w<=hi)&&CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),H,cfg.paperThrustBounds,w(1));
 if cert||it==5,break;end
 if m==1,newMargin=C.marginA;else,newMargin=C.marginB;end;mb=max(mb,newMargin);
 tt=tic;[vn,~]=qp96(A,b-mb,v0,vl,vu,opts);qms=qms+1000*toc(tt);if isempty(vn),break;end
 wn=min(max(S.*vn,lo),hi);if isequal(wn,w),break;end;w=wn;
end
Q=struct('w',w,'C',C,'cert',cert,'boundMs',bms,'qpMs',qms,'calls',calls,'iterations',it,'slabs',slabs);
end
function [v,flag]=qp96(A,b,v0,l,u,opts)
% A*v+b>=0; tiny numerical solver buffer only, not a safety margin.
scale=max([abs(b),max(abs(A),[],2),1e-9*ones(size(b))],[],2);AA=A./scale;bb=b./scale;
if all(v0>=l&v0<=u)&&all(AA*v0+bb>=1e-10),v=v0;flag=1;return;end
[v,~,flag]=quadprog(eye(3),-v0,-AA,bb-1e-10,[],[],l,u,[],opts);
if isempty(v)||flag<=0||any(~isfinite(v)),v=[];return;end
v=min(max(v,l),u);if any(AA*v+bb < -1e-9),v=[];flag=-10;end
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
function h=hash96(f)
fid=fopen(f,'rb');assert(fid>=0,'REV96:SourceRead');cl=onCleanup(@()fclose(fid)); %#ok<NASGU>
b=fread(fid,Inf,'*uint8');b(b==13)=[];md=java.security.MessageDigest.getInstance('SHA-256');md.update(typecast(b(:),'int8'));h=lower(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[]));
end
function restore96(p,d),cd(d);path(p);rehash;end
