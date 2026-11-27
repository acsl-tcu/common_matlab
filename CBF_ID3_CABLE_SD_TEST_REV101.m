function report=CBF_ID3_CABLE_SD_TEST_REV101(inputZip)
% REV101 SINGLE: exact test algorithms, all code and graph in this file.
% No GUI/MEX/generate. No project subfolders. One temporary OS directory, auto-removed.
% REV104: MATLAB built-in zip/unzip only; no Java stream I/O.
% Requires REV94 results ZIP, Optimization Toolbox, MATLAB JVM for SHA-256 only.
root=fileparts(mfilename('fullpath'));
if nargin<1||isempty(inputZip),inputZip=fullfile(root,'CBF_ID3_CABLE_CAUSE_REV94_RESULTS.zip');end
out=fullfile(root,'CBF_ID3_CABLE_SD_REV101_RESULTS.zip');
report=struct('status','NOT_RUN','error','','scope','Offline nominal one-hold affine coefficient A1/B1/A2/B2; no time subdivision; logged applied input reference');
rows=cell(0,20);bounds=cell(0,11);scan=cell(0,7);errs=cell(0,5);timing=cell(0,12);dense=cell(0,7);tubeChecks=cell(0,7);
% Use the same MATLAB zip/unzip interface as the successful REV97 test.
scratch=tempname(tempdir);[ok,msg]=mkdir(scratch);assert(ok,'REV101:TempDir','%s',msg);
scratchCleanup=onCleanup(@()removeScratch101(scratch)); %#ok<NASGU>
% Exercise the real destination and built-in ZIP interface before expensive work.
zipIoSmoke101(root,scratch);
fprintf('[REV101] ZIP I/O preflight passed.\n');
try
 assert(isfile(inputZip),'REV101:Input','Place REV94 results ZIP beside this m-file.');
 % Extract only into a unique OS temporary directory; no cd or addpath.
 unzip(inputZip,scratch);
 names={'CBF_REAL_D2T_ALL_EVAL','CBF_REAL_D2T_JET','CBF_REAL_D2T_INPUT_KERNEL','Eul2Quat','Quat2Eul','with_load_model_euler_for_HL'};
 hashes={'1947a55f118526fafe6c3d60a09a79d415d458a2430f80937b74c9f855707270','ac687a6168edd51070f36b7067eebeb09e6d7868c87f2272666444b836a780c6','d2c4721a1eb6e89966602b41057725fd50d10be2865b33a1654b71d699844c0a','e453eb4cb2d38ac7757e655092df02f67f78da74f044422d461d9ebf5e2a5488','a1a1506e5778906ee601d8e517c587f01acbcb8fb9f97529a906350dcd755e62','d1a7b7e3fec8f165b8544afa816a0562f3bcfe6c9e5f392a68a93bd950d69de4'};
 for i=1:numel(names)
    b=readBytes101(fullfile(scratch,['USED_',names{i},'.m']));b(b==13)=[];
    assert(strcmp(hashBytes101(b),hashes{i}),'REV101:Source','Archived source hash mismatch: %s',names{i});
 end
 assert(exist('quadprog','file')==2||exist('quadprog','file')==6,'REV101:Toolbox','Optimization Toolbox quadprog required.');
 % Graph is immutable and hash checked before online-path timings.
 loadGraph101();
 tmpMat=fullfile(scratch,'SNAPSHOTS.mat');tmpCsv=fullfile(scratch,'CROSSINGS.csv');
 assert(isfile(tmpMat)&&isfile(tmpCsv),'REV101:Archive','Missing snapshots or crossings');
 D=load(tmpMat,'sn','cfg','pp','H');cr=readtable(tmpCsv);
 H=D.H;cfg=D.cfg;S=cfg.paperControlScale(:);assert(abs(H-.025)<1e-12&&cfg.cbfId==3&&all(S>0));
 valid=find(~cellfun(@isempty,D.sn));obs=valid(cellfun(@(a)~isempty(a.parts),D.sn(valid)));assert(~isempty(obs));ci=unique(cr.index(:));
 % Same 87 states as REV96/97, plus periodic no-obstacle states (extras).
 ids0=intersect(valid,unique([obs(1:40:end);obs(end);ci;ci-1]));noobs=setdiff(valid,obs);ids=unique([ids0(:);noobs(1:100:end);noobs(end)]);report.originalSampleCount=numel(ids0);report.count=numel(ids);
 qopts=optimoptions('quadprog','Display','off','ConstraintTolerance',1e-10,'OptimalityTolerance',1e-10);
 radii=[Inf,.01,.05,.20];tags={'A1','B1','A2','B2'};eligible=0;report.targetMs=3;report.deadlineMs=25;report.timingRepeatsFullAndSmallBox=3;
 fprintf('[REV101] %d states, %d old comparison states, no MEX.\n',numel(ids),numel(ids0));
 for ii=1:numel(ids)
  k=ids(ii);a=D.sn{k};fprintf('[REV101] %d/%d k=%d t=%.3f\n',ii,numel(ids),k,a.t);
  try
   t=tic;z=CBF_REAL_D2T_ALL_EVAL(a.y,a.w,a.tz,a.P,a.G,a.parts,a.o,a.plan);er=max([0;abs(z.A(:)-a.z.A(:))./(1+abs(a.z.A(:)));abs(z.last(:)-a.z.last(:))./(1+abs(a.z.last(:)));abs(z.lower(:)-a.z.lower(:))./(1+abs(a.z.lower(:)))]);assert(er<1e-10&&isequal(z.names,a.z.names),'REV101:Replay');
   K=CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),H,cfg.paperThrustBounds);assert(K.ok,'REV101:Kernel');tb=cfg.paperTorqueBounds;lo=[K.nu(1);tb(1:2,1)];hi=[K.nu(2);tb(1:2,2)];assert(all(a.w>=lo-1e-8&a.w<=hi+1e-8)&&a.tz>=tb(3,1)&&a.tz<=tb(3,2),'REV101:LoggedInput');prepMs=1000*toc(t);
   initSafe=all(z.lower>=0);eligible=eligible+initSafe;scan(end+1,:)={k,a.t,numel(a.parts),initSafe,min(z.lower),er,prepMs}; %#ok<AGROW>
   if ~initSafe,continue;end
   for rr=radii
    if isinf(rr),plo=lo;phi=hi;else,plo=max(lo,a.w-S*rr);phi=min(hi,a.w+S*rr);end
    % Finite radii are diagnostic search restrictions, not actuator caps.
    for fam=1:2
     tagfam=sprintf('FAMILY%d',fam);tt=tic;
     try
      B=CBF_ID3_SD_BOUND_REV101(a,S,H,plo,phi,fam);boundMs=1000*toc(tt);je=checkInitial(B,z,S);assert(je<1e-9,'REV101:GeneratedJet','Generated initial coefficients disagree with archived original evaluator');
      for j=1:numel(B.names)
       C=reshape(B.C(j,:,:),4,2);bounds(end+1,:)={k,a.t,rr,fam,string(B.names{j}),C(1,1),C(1,2),max(C(2:end,2)-C(2:end,1)),B.K(j),max(B.tube(:,2)-B.tube(:,1)),boundMs}; %#ok<AGROW>
      end
     catch ME
      failedBoundMs=1000*toc(tt);errs(end+1,:)={k,a.t,rr,tagfam,string(ME.identifier)+": "+string(ME.message)}; %#ok<AGROW>
      for m=1:2
       tag=tags{2*(fam-1)+m};timing(end+1,:)={k,a.t,rr,tag,1,prepMs,failedBoundMs,NaN,NaN,NaN,prepMs+failedBoundMs,'BOUND_FAIL'};rows(end+1,:)={k,a.t,rr,tag,false,false,false,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,'BOUND_FAIL'}; %#ok<AGROW>
      end
      continue;
     end
     for m=1:2
      tag=tags{2*(fam-1)+m};if m==1,E=B.Aend;else,E=B.Bend;end
      try
       tt=tic;[AA,bb]=linearRows(B.F0,E,B.domain,fam);assemblyMs=1000*toc(tt);
       tt=tic;[d,flag,nqp]=solve101(AA,bb,B.domain,qopts,B.lowerOK);qpMs=1000*toc(tt);
       cert=false;kernel=false;gate=NaN;w=nan(3,1);top=NaN;low=NaN;delta=NaN;checkMs=0;status='QP_OR_MEMBERSHIP_FAIL';
       if ~isempty(d)
        tt=tic;w=min(max(B.w0+B.S.*d,plo),phi);[cert,gate]=cheapCheck(B,E,w);kernel=CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),H,cfg.paperThrustBounds,w(1))&&all(w>=lo&w<=hi);cert=cert&&kernel;checkMs=1000*toc(tt);delta=norm((w-a.w)./S);status='LINEAR_GATE_FAIL';if cert,status='ONE_HOLD_GATE';end
        % Independent original nonlinear plant integration; outside online timing.
        [F,td,Y]=roll96(a,w,D.pp,H,33);[top,low]=mins96(F);
        [tubeExcess,envelopeResidual]=checkTube101(B,w,td,Y,F);
        tubeChecks(end+1,:)={k,a.t,rr,tag,tubeExcess,envelopeResidual,cert}; %#ok<AGROW>
        if tubeExcess>1e-8||envelopeResidual < -1e-7
         errs(end+1,:)={k,a.t,rr,tag,'Numerical state tube or top-envelope check contradicted'};cert=false;status='NUMERICAL_CONTRADICTION'; %#ok<AGROW>
        end
        for j=1:numel(F),dmin=min(F{j},[],1);for l=1:numel(dmin),dense(end+1,:)={k,a.t,rr,tag,string(B.names{j}),l-1,dmin(l)};end,end %#ok<AGROW>
        if cert&&(low < -1e-7||(m==1&&top < -1e-7)),status='NUMERICAL_CONTRADICTION';cert=false;errs(end+1,:)={k,a.t,rr,tag,'Dense original-model rollout contradicted interval gate'};end %#ok<AGROW>
       end
       totalMs=prepMs+boundMs+assemblyMs+qpMs+checkMs;
       rows(end+1,:)={k,a.t,rr,tag,true,flag>0,cert,nqp,gate,kernel,top,low,w(1),w(2),w(3),delta,je,totalMs,size(AA,1),status}; %#ok<AGROW>
       timing(end+1,:)={k,a.t,rr,tag,1,prepMs,boundMs,assemblyMs,qpMs,checkMs,totalMs,status}; %#ok<AGROW>
       % Two independent warm repeats for full physical box and smallest
       % diagnostic box. Include evaluator, kernel, one bound and one QP.
       if isinf(rr)||rr==.01
        for rep=2:3
         try
          T=timingTrial101(a,cfg,S,H,rr,fam,m,qopts);
          timing(end+1,:)={k,a.t,rr,tag,rep,T.prepMs,T.boundMs,T.assemblyMs,T.qpMs,T.checkMs,T.totalMs,T.status}; %#ok<AGROW>
          if T.cert~=cert||T.qpOK~=(flag>0)||(~all(isnan(w))&&~all(isnan(T.w))&&norm((T.w-w)./S,inf)>1e-8)
           errs(end+1,:)={k,a.t,rr,tag,'Repeated one-shot candidate differs'}; %#ok<AGROW>
          end
         catch ME
          errs(end+1,:)={k,a.t,rr,tag,"TIMING_REPEAT: "+string(ME.identifier)+": "+string(ME.message)}; %#ok<AGROW>
         end
        end
       end
      catch ME
       errs(end+1,:)={k,a.t,rr,tag,string(ME.identifier)+": "+string(ME.message)}; %#ok<AGROW>
       rows(end+1,:)={k,a.t,rr,tag,true,false,false,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,je,NaN,NaN,'SOLVE_OR_ROLLOUT_ERROR'}; %#ok<AGROW>
      end
     end
    end
   end
  catch ME
   errs(end+1,:)={k,a.t,NaN,'STATE',string(ME.identifier)+": "+string(ME.message)}; %#ok<AGROW>
  end
 end
 report.eligible=eligible;report.replayed=size(scan,1);report.attemptedRows=size(rows,1);report.errors=size(errs,1);report.status='COMPLETED_ONE_TUBE_AB_COMPARISON';
 if report.replayed~=numel(ids)||report.attemptedRows~=16*eligible||report.errors>0,report.status='PARTIAL_ONE_TUBE_AB_COMPARISON';end
 report.note='Local boxes are only search restrictions; a rejected bound/QP does not prove physical infeasibility. Repeat 1 timing sums shared preparation+family bound+method assembly/QP/check. Repeats 2/3 for full and .01 boxes measure independent entire path. Dense integration and audit excluded.';
catch ME,report.status='FAILED_OR_INCOMPLETE';report.error=getReport(ME,'extended','hyperlinks','off');end
% MATLAB zip/unzip closes its own file handles before returning.
try
 writeResultZip101(root,out,scratch,rows,bounds,timing,scan,dense,tubeChecks,errs,report);
catch ME
 % Exceptional recovery only: retain computed results rather than rerun.
 recovery=fullfile(root,'CBF_ID3_CABLE_SD_REV101_RECOVERY.mat');
 report.resultWriteError=getReport(ME,'extended','hyperlinks','off');
 save(recovery,'rows','bounds','timing','scan','dense','tubeChecks','errs','report');
 fprintf(2,'[REV101] ZIP write failed; computed results saved: %s\n',recovery);
 rethrow(ME);
end
disp(report);fprintf('Result ZIP: %s\n',out);
end
function writeResultZip101(root,out,scratch,rows,bounds,timing,scan,dense,tubeChecks,errs,report)
% Explicit names prevent any input archive files from entering the result.
writetable(cell2table(rows,'VariableNames',{'index','time','radius','method','boundOK','qpOK','intervalGate','qpCalls','linearGateMin','kernelOK','minTop','minLower','nu','tauX','tauY','normalizedDelta','initialJetError','totalMs','linearRows','status'}),fullfile(scratch,'COMPARE.csv'));
writetable(cell2table(bounds,'VariableNames',{'index','time','radius','family','row','slopeConstantLower','slopeConstantUpper','maxSlopeCoeffWidth','K','maxTubeWidth','boundMs'}),fullfile(scratch,'BOUNDS.csv'));
writetable(cell2table(timing,'VariableNames',{'index','time','radius','method','repeat','prepMs','boundMs','assemblyMs','qpMs','checkMs','totalMs','status'}),fullfile(scratch,'TIMING.csv'));
writetable(cell2table(scan,'VariableNames',{'index','time','parts','initialSafe','initialLowerMin','replayError','prepMs'}),fullfile(scratch,'SCAN.csv'));
writetable(cell2table(dense,'VariableNames',{'index','time','radius','method','row','stage','min33'}),fullfile(scratch,'DENSE_MIN.csv'));
writetable(cell2table(tubeChecks,'VariableNames',{'index','time','radius','method','scaledTubeExcess','scaledEnvelopeResidual','gateBeforeDenseCheck'}),fullfile(scratch,'TUBE_CHECK.csv'));
writetable(cell2table(errs,'VariableNames',{'index','time','radius','phase','error'}),fullfile(scratch,'ERRORS.csv'));
save(fullfile(scratch,'REPORT.mat'),'report');
writeBytes101(fullfile(scratch,'REPORT.txt'),unicode2native(sprintf('%s\n%s\n',report.status,evalc('disp(report)')),'UTF-8'));
names={'COMPARE.csv','BOUNDS.csv','TIMING.csv','SCAN.csv','DENSE_MIN.csv','TUBE_CHECK.csv','ERRORS.csv','REPORT.mat','REPORT.txt'};
zp=[tempname(root),'.zip'];zipCleanup=onCleanup(@()deleteFiles101({zp})); %#ok<NASGU>
zip(zp,names,scratch);
% Verify the actual saved bytes by unpacking into the same temporary directory.
% The in-memory result tables remain available for recovery on any failure.
hashes=cell(size(names));
for i=1:numel(names),f=fullfile(scratch,names{i});hashes{i}=hashBytes101(readBytes101(f));delete(f);end
unzip(zp,scratch);
for i=1:numel(names),assert(strcmp(hashBytes101(readBytes101(fullfile(scratch,names{i}))),hashes{i}),'REV101:ZipVerify','Round-trip mismatch: %s',names{i});end
[ok,msg]=movefile(zp,out,'f');assert(ok,'REV101:ZipMove','%s',msg);
end
function T=timingTrial101(a,cfg,S,H,rr,fam,m,opts)
allT=tic;t=tic;
z=CBF_REAL_D2T_ALL_EVAL(a.y,a.w,a.tz,a.P,a.G,a.parts,a.o,a.plan);assert(all(z.lower>=0));
K=CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),H,cfg.paperThrustBounds);assert(K.ok);tb=cfg.paperTorqueBounds;lo=[K.nu(1);tb(1:2,1)];hi=[K.nu(2);tb(1:2,2)];
if isinf(rr),plo=lo;phi=hi;else,plo=max(lo,a.w-S*rr);phi=min(hi,a.w+S*rr);end
prepMs=1000*toc(t);t=tic;B=CBF_ID3_SD_BOUND_REV101(a,S,H,plo,phi,fam);boundMs=1000*toc(t);
if m==1,E=B.Aend;else,E=B.Bend;end
t=tic;[AA,bb]=linearRows(B.F0,E,B.domain,fam);assemblyMs=1000*toc(t);t=tic;[d,flag]=solve101(AA,bb,B.domain,opts,B.lowerOK);qpMs=1000*toc(t);
cert=false;w=nan(3,1);checkMs=0;status='QP_OR_MEMBERSHIP_FAIL';
if ~isempty(d)
 t=tic;w=min(max(B.w0+B.S.*d,plo),phi);cert=cheapCheck(B,E,w);kernel=CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),H,cfg.paperThrustBounds,w(1))&&all(w>=lo&w<=hi);cert=cert&&kernel;checkMs=1000*toc(t);status='LINEAR_GATE_FAIL';if cert,status='ONE_HOLD_GATE';end
end
T=struct('prepMs',prepMs,'boundMs',boundMs,'assemblyMs',assemblyMs,'qpMs',qpMs,'checkMs',checkMs,'totalMs',1000*toc(allT),'cert',cert,'qpOK',flag>0,'w',w,'status',status);
end
function e=checkInitial(B,z,S)
e=0;for j=1:numel(B.names)
 v=z.stages{j}(:);r=B.r(j);I=reshape(B.initial(j,:,:),8,2);q=I([1:r,5],:);A=I(6:8,:);want=z.A(j,:).'.*S;
 e=max([e;abs(mean(q,2)-v)./(1+abs(v));abs(mean(A,2)-want)./(1+abs(want))]);
end
end
function [AA,bb]=linearRows(F,E,D,family)
% Narrow initial coefficient intervals are reduced to one affine row per
% barrier by bounding coefficient-roundoff over the entire input domain.
% A2/B2 have only narrow point coefficient intervals, so exactly two rows
% per barrier. A1/B1 keep all 8 endpoint coefficient corners for sharpness.
[AA,bb]=uniformAffine(F,D);
if family==2
 [A,b]=uniformAffine(E,D);AA=[AA;A];bb=[bb;b];return;
end
V=E;for k=0:7
 j=1+bitget(k,1:3);A=zeros(size(V,1),3);for l=1:3,A(:,l)=V(:,l+1,j(l));end
 AA=[AA;A];bb=[bb;V(:,1,1)]; %#ok<AGROW>
end
end
function [A,b]=uniformAffine(C,D)
l=C(:,2:4,1);u=C(:,2:4,2);A=(l+u)/2;loss=zeros(size(A,1),1);
for j=1:3
 e=max(abs(A(:,j)-l(:,j)),abs(A(:,j)-u(:,j)));e=e+eps(abs(e));r=max(abs(D(j,:)));q=e*r;q=q+eps(abs(q));loss=loss+q;loss=loss+eps(abs(loss));
end
b=C(:,1,1)-loss;b=b-eps(abs(b));
end
function [d,flag,nqp]=solve101(A,b,D,opts,lowerOK)
nqp=0;d=[];flag=-20;if ~lowerOK,return;end
s=max([abs(b),max(abs(A),[],2),1e-9*ones(size(b))],[],2);AA=A./s;bb=b./s;
if all(D(:,1)<=0&D(:,2)>=0)&&all(bb>=1e-10),d=zeros(3,1);flag=1;return;end
nqp=1;[d,~,flag]=quadprog(eye(3),zeros(3,1),-AA,bb-1e-10,[],[],D(:,1),D(:,2),[],opts);
if isempty(d)||flag<=0||any(~isfinite(d)),d=[];end
end
function [ok,g]=cheapCheck(B,E,w)
% No state propagation or derivative re-evaluation. Check exact physical
% candidate conversion and fixed affine certificate with outward intervals.
D=deltaInterval101(B,w);
% The physical input box is the defining domain. D encloses conversion;
% when w equals a box endpoint, hull roundoff may exceed one ulp; reject.
inside=all(w>=B.lo&w<=B.hi)&all(D(:,1)>=B.domain(:,1)&D(:,2)<=B.domain(:,2));
g=min([linearInterval(B.F0,D);linearInterval(E,D)]);ok=inside&&B.lowerOK&&g>=0;
end
function D=deltaInterval101(B,w)
D=zeros(3,2);for j=1:3
 x=w(j)-B.w0(j);l=x-eps(abs(x));u=x+eps(abs(x));l=l/B.S(j);u=u/B.S(j);D(j,:)=[l-eps(abs(l)),u+eps(abs(u))];
end
end
function [e,r]=checkTube101(B,w,t,Y,F)
% Independent dense original-model sanity check (not a proof by sampling).
L=B.tube(:,1).';U=B.tube(:,2).';e=max([0;reshape((L-Y)./(1+abs(Y)),[],1);reshape((Y-U)./(1+abs(Y)),[],1)]);
D=deltaInterval101(B,w);p0=linearInterval(B.F0,D);p1=linearInterval(B.C,D);r=Inf;
for j=1:numel(F)
 env=p0(j)+t*p1(j)-.5*B.K(j)*t.^2;v=F{j}(:,end);r=min(r,min((v-env)./(1+abs(v)+abs(env))));
end
end
function l=linearInterval(C,D)
l=C(:,1,1);for j=1:3
 a=C(:,j+1,1);b=C(:,j+1,2);m=min([a*D(j,1),a*D(j,2),b*D(j,1),b*D(j,2)],[],2);m=m-eps(abs(m));l=l+m;l=l-eps(abs(l));
end
end
function [F,t,Y]=roll96(a,w,pp,H,n)
% Exact original 24-state generated RHS with quadratic thrust profile.
pp(20)=a.P.mL;pp(1)=a.P.m;pp(6:8)=a.P.J(:).';pp(9)=a.P.gravity;pp(21)=a.P.cableL;
y=a.y;p=y(14:16);pd=cross(y(17:19),p);x=[y(8:10)-a.P.cableL*p;Quat2Eul(y(1:4));y(11:13)-a.P.cableL*pd;y(5:7);y(8:19)];
t=linspace(0,H,n).';rhs=@(s,x)with_load_model_euler_for_HL(x,[y(20)+y(21)*s+.5*w(1)*s^2;w(2:3);a.tz],pp);
[~,xx]=ode45(rhs,t,x,odeset('RelTol',1e-11,'AbsTol',1e-12));F=cell(size(a.z.names));Y=zeros(n,21);
for j=1:numel(F),F{j}=zeros(n,numel(a.z.stages{j}));end
for i=1:n
 s=t(i);x=xx(i,:).';q=Eul2Quat(x(4:6));q=q/norm(q);if q(:).'*y(1:4)<0,q=-q;end;p=x(19:21);p=p/norm(p);
 yy=[q;x(10:18);p;x(22:24);y(20)+y(21)*s+.5*w(1)*s^2;y(21)+w(1)*s];
 Y(i,:)=yy(:).';z=CBF_REAL_D2T_ALL_EVAL(yy,w,a.tz,a.P,a.G,a.parts,a.o,a.plan);assert(isequal(z.names,a.z.names));
 for j=1:numel(F),F{j}(i,:)=z.stages{j}(:).';end
end
end
function [t,l]=mins96(F),t=Inf;l=Inf;for j=1:numel(F),t=min(t,min(F{j}(:,end)));x=F{j}(:,1:end-1);l=min(l,min(x(:)));end,end

function B=CBF_ID3_SD_BOUND_REV101(a,S,H,lo,hi,family)
% REV101: one input-uniform analytic tube, no time partition or candidate flow.
% family=1: exact affine slope coefficients on tube; family=2: exact affine
% initial slope + quadratic curvature bound on tube. Nominal fixed model.
% All arithmetic bounds conditional on binary64 nearest rounding, no flush.
% Graph is generated offline from original compact taut-link polynomial RHS.
persistent graph
assert(eps(0)>0&&realmin*eps>0,'REV101:Binary64','Subnormal arithmetic required.');
if isempty(graph)
 graph=loadGraph101();
end
assert(strcmp(char(a.o.mode),'CENTER')&&a.o.cableObstacleEnabled&&~a.o.droneSphereEnabled&&~a.o.loadSphereEnabled&&~a.o.tensionEnabled&&a.o.extras,'REV101:Scope');
assert(numel(a.parts)<=1,'REV101:Parts','This test covers the saved zero/one-part scene only.');
assert(all(S(:)>0)&&all(lo(:)<=hi(:))&&H>0&&ismember(family,[1 2]));
P=a.P;G=a.G;w=a.w(:);S=S(:);lo=lo(:);hi=hi(:);
X=iv(a.y(:));X(1:4,:)=idiv(X(1:4,:),inorm(X(1:4,:)));X(14:16,:)=idiv(X(14:16,:),inorm(X(14:16,:)));
assert(P.m>0&&P.mL>=0&&P.cableL>0&&all(P.J(:)>0)&&G.cableAxisLong>=G.cableAxisShort&&G.cableAxisShort>0);
if isempty(a.parts),suffix='extra';ob=zeros(15,1);obsNames={};else
 suffix='obs';part=a.parts(1);assert(isfield(part,'center'));
 if strcmp(char(part.kind),'sphere')
   if isfield(part,'params'),ax=repmat(part.params.radius,3,1);else,ax=repmat(part.radius,3,1);end;R=eye(3);
 else
   assert(strcmp(char(part.kind),'ellipsoid'),'REV101:Obstacle');if isfield(part,'params'),ax=part.params.axes(:);else,ax=part.axes(:);end
   if isfield(part,'R'),R=part.R;else,R=eye(3);end
 end
 assert(all(ax>0)&&isequal(size(R),[3 3]));ob=[part.center(:);ax;reshape(R.',9,1)];
 label='obstacle1';if isfield(part,'obstacleName'),label=char(part.obstacleName);elseif isfield(part,'name'),label=char(part.name);end;obsNames={['CABLE_1_',label]};
end
% Graph's cosine leaves enclosed by the REV96 alternating Taylor formula.
par=iv([P.m;P.mL;P.cableL;P.gravity;P.J(:);a.tz;P.dstx;P.dsty;G.cableAxisShort;G.cableAxisLong;G.cableCenterFromLoad;0;0;a.o.groundZ]);par(14,:)=icosdeg(a.o.bodyDeg);par(15,:)=icosdeg(a.o.cableDeg);
lam=[a.o.obsLambda(:);a.o.bodyLambda(:);a.o.cableLambda(:);a.o.groundLambda(:)];assert(numel(lam)==14&&all(lam>0));
V=[X;iv(w);iv(S);par;iv(ob);iv(lam)];assert(size(V,1)==72);
keep=[true(1,numel(obsNames)),a.o.bodyEnabled,a.o.cableEnabled,a.o.groundEnabled];names=[obsNames,{'BODY_TILT','CABLE_TILT','GROUND_CABLE'}];r=[4*ones(1,numel(obsNames)),2,4,4];last=[a.o.obsLambda(end)*ones(1,numel(obsNames)),a.o.bodyLambda(end),a.o.cableLambda(end),a.o.groundLambda(end)];
names=names(keep);r=r(keep);last=last(keep);assert(isequal(names(:),a.z.names(:)),'REV101:Names');
Dlo=idiv(isub(iv(lo),iv(w)),iv(S));Dhi=idiv(isub(iv(hi),iv(w)),iv(S));D=[Dlo(:,1),Dhi(:,2)];
% initial top affine coefficients and lower membership on normalized state.
if family==1
 I=evalgraph(graph.(['init_',suffix]),V);I=I(keep,:,:);
else
 I=evalgraph(graph.(['point2_',suffix]),V);I=I(keep,:,:);C0=I(:,9:12,:);I=I(:,1:8,:);
end
F0=I(:,5:8,:);n=numel(r);lowerOK=true;prev=zeros(n,2);
for j=1:n
 v=reshape(I(j,1:r(j),:),r(j),2);lowerOK=lowerOK&&all(v(:,1)>=0);prev(j,:)=v(end,:);
end
% Analytic tube independent of candidate: energy, unit-quaternion and
% unit-cable norm, acceleration and exact thrust Bernstein hull.
Z=physicalTube(X,w,S,D,H,P,a.tz);
% Fixed-count *enclosure intersection*, not integration. Since Z is already
% a valid tube, X+[0,H]F(Z,U) is another valid tube. No iterative acceptance
% criterion, no candidate input prediction. Second-order Taylor intersection
% also valid for all held inputs in the same box.
for it=1:2
 V(1:21,:)=Z;F=aff(evalgraph(graph.rhs,V),D);Y=ia(X,im([0,H],F));Z=intersectBox(Z,Y);
end
V(1:21,:)=X;Fstart=aff(evalgraph(graph.rhs,V),D);V(1:21,:)=Z;Acc=aff(evalgraph(graph.state2,V),D);
Y=ia(ia(X,im([0,H],Fstart)),im(im(iv(.5),isq([0,H])),Acc));Z=intersectBox(Z,Y);V(1:21,:)=Z;
if family==1
 C=evalgraph(graph.(['slope_',suffix]),V);C=C(keep,:,:);K=zeros(n,1);
else
 Q=evalgraph(graph.(['curv_',suffix]),V);Q=Q(keep,:,:);m=[isq(D(1,:));im(D(1,:),D(2,:));im(D(1,:),D(3,:));isq(D(2,:));im(D(2,:),D(3,:));isq(D(3,:))];
 R=aff(Q(:,1:4,:),D);for j=1:6,R=ia(R,im(col(Q,j+4),m(j,:)));end;K=max(0,-R(:,1));
 C=C0;
end
E1=zeros(size(F0));E2=E1;
for j=1:n
 A=reshape(F0(j,:,:),4,2);L=reshape(C(j,:,:),4,2);[I0,I1,I2]=weighted(H,last(j));
 ea=ia(A,im(iv(H),L));eb=ia(im(I0,A),im(I1,L));eb(1,:)=ia(eb(1,:),prev(j,:));
 if family==2
  ea(1,:)=isub(ea(1,:),im(im(iv(.5),isq(iv(H))),iv(K(j))));eb(1,:)=isub(eb(1,:),im(im(iv(.5),I2),iv(K(j))));
 end
 E1(j,:,:)=reshape(ea,1,4,2);E2(j,:,:)=reshape(eb,1,4,2);
end
B=struct('F0',F0,'Aend',E1,'Bend',E2,'C',C,'K',K,'lowerOK',lowerOK,'initial',I,'domain',D,'tube',Z,'names',{names},'r',r,'w0',w,'S',S,'lo',lo,'hi',hi,'family',family);
end
function Z=physicalTube(X,w,S,D,H,P,tz)
U=ia(iv(w),im(iv(S),D));T0=X(20,:);q0=X(21,:);hh=iv(H);T1=ia(T0,im(im(iv(.5),hh),q0));T2=ia(ia(T0,im(hh,q0)),im(im(iv(.5),isq(hh)),U(1,:)));Tb=hull(hull(T0,T1),T2);Tmax=iv(max(abs(Tb)));ml=im(iv(P.m),iv(P.cableL));M=ia(iv(P.m),iv(P.mL));J=iv(P.J(:));
% sqrt(omega'J omega) <= initial norm + H ||J^-1/2 tau||.
E0=isqrt(isum(im(J,isq(X(5:7,:)))));tau=[U(2:3,:);iv(tz)];W=ia(E0,im(hh,inorm(idiv(tau,isqrt(J)))));wc=idiv(W,isqrt(J));omegaMax=idiv(W,isqrt(iv(min(P.J(:)))));Wl=ia(inorm(X(17:19,:)),im(hh,idiv(Tmax,ml)));
a=ia(inorm(iv([P.dstx;P.dsty;-P.gravity])),idiv(ia(Tmax,im(ml,isq(Wl))),M));
qrad=im(im(iv(.5),hh),omegaMax);prad=im(hh,Wl);wlrad=im(hh,idiv(Tmax,ml));vrad=im(hh,a);posrad=ia(im(hh,iv(max(abs(X(11:13,:)),[],2))),im(im(iv(.5),isq(hh)),a));
r=[repmat(qrad(2),4,1);zeros(3,1);posrad(:,2);repmat(vrad(2),3,1);repmat(prad(2),3,1);repmat(wlrad(2),3,1);0;0];Z=ia(X,[-r,r]);Z(5:7,:)=[-wc(:,2),wc(:,2)];Z(20,:)=Tb;Z(21,:)=ia(q0,im([0,H],U(1,:)));
Z([1:4,14:16],1)=max(-1,Z([1:4,14:16],1));Z([1:4,14:16],2)=min(1,Z([1:4,14:16],2));assert(all(Z(:,1)<=Z(:,2)));
end
function Z=intersectBox(Z,Y),Z=[max(Z(:,1),Y(:,1)),min(Z(:,2),Y(:,2))];assert(all(Z(:,1)<=Z(:,2)),'REV101:Tube','Empty tube intersection');end
function C=evalgraph(g,X)
% Generated sparse DAG, vectorized by topological layer/op. No runtime
% symbolic differentiation, per-input sampling or repeated flow evaluation.
V=zeros(double(g.n),2);V(g.inp(:,1),:)=X(g.inp(:,2),:);V(g.con(:,1),:)=iv(g.con(:,2));
for k=1:numel(g.groups)
 a=g.groups{k};u=V(a(:,3),:);op=a(1,1);nonneg=false;
 switch op
 case 1,v=V(a(:,4),:);l=u(:,1)+v(:,1);h=u(:,2)+v(:,2);
 case 2,V(a(:,2),:)=-u(:,[2 1]);continue;
 case {3,4}
  v=V(a(:,4),:);
  if op==4
   assert(all(v(:,1)>0|v(:,2)<0),'REV101:Divide','Graph denominator includes zero.');l=1./v(:,2);h=1./v(:,1);v=[l-eps(abs(l)),h+eps(abs(h))];
  end
  p=[u(:,1).*v(:,1),u(:,1).*v(:,2),u(:,2).*v(:,1),u(:,2).*v(:,2)];assert(all(isfinite(p(:))),'REV101:GraphOverflow');l=min(p,[],2);h=max(p,[],2);
 case 5,p=u.*u;l=min(p,[],2);l(u(:,1)<=0&u(:,2)>=0)=0;h=max(p,[],2);nonneg=true;
 case 6,assert(all(u(:,1)>=0),'REV101:Sqrt','Graph negative radicand.');l=sqrt(u(:,1));h=sqrt(u(:,2));nonneg=true;
 otherwise,error('REV101:GraphOp');
 end
 l=l-eps(abs(l));h=h+eps(abs(h));if nonneg,l=max(0,l);end;V(a(:,2),:)=[l,h];
end
assert(all(isfinite(V(:)))&&all(V(:,1)<=V(:,2)),'REV101:GraphInterval');
C=permute(reshape(V(g.out,:),[double(g.shape(:).'),2]),[2 1 3]);
end
function v=col(C,j),v=reshape(C(:,j,:),size(C,1),2);end
function v=aff(C,D),v=col(C,1);for j=1:3,v=ia(v,im(col(C,j+1),D(j,:)));end,end
function [I,J,K]=weighted(H,k)
% Positive exponential series with outward-rounded tail; k*H<=1.
x=im(iv(k),iv(H));assert(x(1)>=0&&x(2)<=1,'REV101:WeightedRange');a=iv(1);I=iv(0);J=I;K=I;
for n=0:16,I=ia(I,idiv(a,iv(n+1)));J=ia(J,idiv(a,iv(n+2)));K=ia(K,idiv(a,iv(n+3)));a=idiv(im(a,x),iv(n+1));end
r=im(iv(2),a);I=im(iv(H),ia(I,[0,r(2)]));J=im(isq(iv(H)),ia(J,[0,r(2)]));K=im(im(isq(iv(H)),iv(H)),ia(K,[0,r(2)]));
end
function r=icosdeg(d)
assert(isscalar(d)&&d>=0&&d<=90);p=[3.141592653589793,3.141592653589793+eps(3.141592653589793)];x=idiv(im(iv(d),p),iv(180));x2=isq(x);r=iv(1);term=r;
for k=1:14,term=idiv(im(ineg(term),x2),iv((2*k-1)*(2*k)));r=ia(r,term);end
term=idiv(im(ineg(term),x2),iv(29*30));b=max(abs(term));r=ia(r,[-b,b]);
end
function c=iv(x),x=double(x(:));c=[x,x];end
function c=out(l,h)
assert(all(isfinite(l(:)))&&all(isfinite(h(:)))&&all(l(:)<=h(:)),'REV101:Interval');c=[l-eps(abs(l)),h+eps(abs(h))];assert(all(isfinite(c(:))),'REV101:Overflow');
end
function c=ia(a,b),c=out(a(:,1)+b(:,1),a(:,2)+b(:,2));end
function c=ineg(a),c=-a(:,[2 1]);end
function c=isub(a,b),c=ia(a,ineg(b));end
function c=im(a,b),v=[a(:,1).*b(:,1),a(:,1).*b(:,2),a(:,2).*b(:,1),a(:,2).*b(:,2)];c=out(min(v,[],2),max(v,[],2));end
function c=idiv(a,b),assert(all(b(:,1)>0|b(:,2)<0),'REV101:Divide','Interval denominator includes zero.');c=im(a,out(1./b(:,2),1./b(:,1)));end
function c=isq(a),aa=a.*a;l=min(aa,[],2);l(a(:,1)<=0&a(:,2)>=0)=0;c=out(l,max(aa,[],2));c(:,1)=max(0,c(:,1));end
function c=isqrt(a),assert(all(a(:,1)>=0),'REV101:Sqrt','Negative interval radicand.');c=out(sqrt(a(:,1)),sqrt(a(:,2)));c(:,1)=max(0,c(:,1));end
function c=hull(a,b),c=[min(a(:,1),b(:,1)),max(a(:,2),b(:,2))];end
function c=isum(a),c=iv(0);for k=1:size(a,1),c=ia(c,a(k,:));end;c(:,1)=max(0,c(:,1));end
function c=inorm(a),c=isqrt(isum(isq(a)));end

% Archived REV94 source: CBF_REAL_D2T_ALL_EVAL (local scope).
function out=CBF_REAL_D2T_ALL_EVAL(y,w,tauZ,P,G,parts,opt,plan)
% REV60: parameterized CT HOCBF evaluator; REV58 mathematical core.
% plan is selected once at the control tick. PW eta and FIXED normal are
% held parameters on the interval. SHAPE and PW normals vary with state.
% All stages are CT HOCBF jets of that particular parameterized function.
% A*w+b is the last stage (direct input sensitivities); no SD certificate.
% Required opts: mode, spheres, extras, groundEnabled, tensionEnabled,
% obsLambda, bodyLambda, cableLambda, groundLambda, tensionLambda,
% bodyDeg, cableDeg, groundZ, tensionMin. G sphere radii supplied by caller.
if nargin<8,plan=[];end
y=double(y(:));w=double(w(:));
validateattributes(y,{'double'},{'numel',21,'finite','real'});
validateattributes(w,{'double'},{'numel',3,'finite','real'});
validateattributes(opt.obsLambda,{'numeric'},{'numel',4,'positive','finite'});
mode=char(opt.mode);assert(ismember(mode,{'CENTER','SHAPE','PW','FIXED_SHAPE','SELECTIVE'}),'REV55:Mode');
J=CBF_REAL_D2T_JET(y(1:19),y(20),y(21),w(1),[w(2:3);tauZ],P);X=J.extendedTaylor;
p=X(14:16,:);q=y(1:4);a=q(1);b=q(2);c=q(3);d=q(4);
R=[a*a+b*b-c*c-d*d,2*(b*c-a*d),2*(b*d+a*c);2*(b*c+a*d),a*a-b*b+c*c-d*d,2*(c*d-a*b);2*(b*d-a*c),2*(c*d+a*b),a*a-b*b-c*c+d*d];
e=R(:,3);Db=[zeros(3,1),-R(:,2)/P.J(1),R(:,1)/P.J(2)];
Dp=zeros(3,3);DL=Dp;for j=1:3
    Dp(:,j)=cross(-(double(j==1)*cross(p(:,1),e)+y(20)*cross(p(:,1),Db(:,j)))/(P.m*P.cableL),p(:,1));
    DL(:,j)=p(:,1)*(double(j==1)*dot(p(:,1),e)+y(20)*dot(p(:,1),Db(:,j)))/(P.m+P.mL);
end
linked=isfield(opt,'cableObstacleEnabled') && isfield(opt,'offset');
if ~isfield(opt,'cableObstacleEnabled'),opt.cableObstacleEnabled=true;end
if ~isfield(opt,'offset'),opt.offset=0;end
sh=shapes85(P,G,opt);
shGround=sh;
if ~linked
    og=opt;og.cableObstacleEnabled=true;og.droneSphereEnabled=true;og.loadSphereEnabled=true;og.offset=0;
    shGround=shapes85(P,G,og);shGround=shGround([3 2 1]); % original legacy ground order
end
fractions=[sh.fraction];short=[sh.short];long=[sh.long];types={sh.type};
nr=numel(parts)*numel(types);fresh=isempty(plan);
if fresh,plan=struct('mode',mode,'eta',nan(nr,1),'normal',nan(3,nr));else,assert(strcmp(plan.mode,mode)&&numel(plan.eta)==nr&&isequal(size(plan.normal),[3,nr]),'REV55:Plan');end
st={};names={};A=zeros(0,3);normals=zeros(3,nr);hT={};k=0;
for m=1:numel(types)
    C=X(8:10,:)-fractions(m)*P.cableL*p;DC=DL-fractions(m)*P.cableL*Dp;
    delta=long(m)^2-short(m)^2;Q=zeros(3,3,5);Q(:,:,1)=short(m)^2*eye(3);
    for i=0:4,for j=0:i,Q(:,:,i+1)=Q(:,:,i+1)+delta*p(:,j+1)*p(:,i-j+1).';end,end
    for j=1:numel(parts)
        k=k+1;[oc,Qo,label]=obstacle_shape(parts(j),j);D=C;D(:,1)=D(:,1)-oc;D0=D(:,1);
        if D0.'*D0<1e-12,error('REV55:Coincident','Centres too close for legacy normal domain');end
        if fresh
            switch mode
            case 'CENTER',plan.eta(k)=0;
            case {'SHAPE','FIXED_SHAPE','SELECTIVE'},plan.eta(k)=.5;
            case 'PW'
                % Scalar search only; positivity of actual gap is tested separately.
                f=@(eta)-eta*(1-eta)*(D0.'*(((1-eta)*Q(:,:,1)+eta*Qo)\D0));
                plan.eta(k)=fminbnd(f,0,1,optimset('Display','off','TolX',1e-8));
            end
        end
        eta=plan.eta(k);
        if fresh&&strcmp(mode,'FIXED_SHAPE')
            v0=((1-eta)*Q(:,:,1)+eta*Qo)\D0;plan.normal(:,k)=v0/norm(v0);
        end
        [h,aa,n,ss]=plane_row58(D,Q,Qo,p,delta,DC,Dp,mode,eta,plan.normal(:,k),opt.obsLambda);
        if fresh&&strcmp(mode,'SELECTIVE')&&any(ss(1:end-1)<0)
            f=@(et)-et*(1-et)*(D0.'*(((1-et)*Q(:,:,1)+et*Qo)\D0));
            ep=fminbnd(f,0,1,optimset('Display','off','TolX',1e-8));
            [hp,ap,np,sp]=plane_row58(D,Q,Qo,p,delta,DC,Dp,mode,ep,plan.normal(:,k),opt.obsLambda);
            if all(sp(1:end-1)>=0),eta=ep;h=hp;aa=ap;n=np;ss=sp;end
        end
        if fresh,plan.eta(k)=eta;plan.normal(:,k)=n;end
        A(end+1,:)=aa;st{end+1}=ss;hT{end+1}=h;names{end+1}=sprintf('%s_%d_%s',types{m},j,label);normals(:,k)=n;
    end
end
if opt.extras
    qb=zeros(1,5);sg=[1,-1,-1,1];for j=1:4,qb=qb+sg(j)*mul_series49(X(j,:),X(j,:));end
    qb(1)=qb(1)-cosd(opt.bodyDeg);hc=-p(3,:);hc(1)=hc(1)-cosd(opt.cableDeg);
    if opt.bodyEnabled
        st=[st,{stages(qb,opt.bodyLambda)}];hT=[hT,{qb}];names=[names,{'BODY_TILT'}];A=[A;Db(3,:)];
    end
    if opt.cableEnabled
        st=[st,{stages(hc,opt.cableLambda)}];hT=[hT,{hc}];names=[names,{'CABLE_TILT'}];A=[A;-Dp(3,:)];
    end
    if opt.groundEnabled
        % Same shape descriptors for obstacle, ground, and rendering.
        for j=1:numel(shGround)
            f=shGround(j).fraction; de=shGround(j).long^2-shGround(j).short^2;
            zg=X(10,:)-f*P.cableL*p(3,:);zg(1)=zg(1)-opt.groundZ;
            zz=de*mul_series49(p(3,:),p(3,:));zz(1)=zz(1)+shGround(j).short^2;
            sup=jetsqrt(zz);hground=zg-sup;
            aa=DL(3,:)-(f*P.cableL+de*p(3,1)/sup(1))*Dp(3,:);
            st=[st,{stages(hground,opt.groundLambda)}];hT=[hT,{hground}];
            names=[names,{shGround(j).ground}];A=[A;aa];
        end
    end
    if opt.tensionEnabled
        [hh,BB]=extra_point51(X,P,struct('groundEnabled',false,'tensionEnabled',true,'tensionMin',opt.tensionMin),DL,Dp,Db);
        st=[st,{stages(hh{1},opt.tensionLambda)}];hT=[hT,hh];names=[names,{'TENSION_MIN'}];A=[A;BB];
    end
end
last=zeros(numel(st),1);low=[];hs=last;for i=1:numel(st),last(i)=st{i}(end);hs(i)=st{i}(1);low=[low;st{i}(1:end-1)];end
[tension,~]=extra_point51(X,P,struct('groundEnabled',false,'tensionEnabled',true,'tensionMin',0),DL,Dp,Db);
out=struct('tensionN',tension{1}(1),'A',A,'b',last-A*w,'last',last,'lower',low,'h',hs,'stages',{st},'hTaylor',{hT},'names',{names},'plan',plan,'normal',normals,'certifiedSampledData',false);
assert(all(isfinite([A(:);out.b;low(:);normals(:)])),'REV55:Nonfinite');
% Compact replay geometry: exact evaluated center and Q, never reconstruct from current settings.
geo=struct('type',{},'center',{},'Q',{},'groundActive',{},'groundZ',{});
for j=1:numel(sh)
    c0=X(8:10,1)-sh(j).fraction*P.cableL*p(:,1);
    Q0=sh(j).short^2*eye(3)+(sh(j).long^2-sh(j).short^2)*(p(:,1)*p(:,1).');
    geo(end+1)=struct('type',sh(j).type,'center',c0,'Q',Q0, ...
        'groundActive',logical(opt.extras&&opt.groundEnabled&&any(strcmp(names,sh(j).ground))), ...
        'groundZ',opt.groundZ); %#ok<AGROW>
end
out.geometry=geo;
end
function [h,aa,n,ss]=plane_row58(D,Q,Qo,p,delta,DC,Dp,mode,eta,fixedNormal,lambda)
D0=D(:,1);
        M=Q.*(1-eta);M(:,:,1)=M(:,:,1)+eta*Qo;
        if strcmp(mode,'CENTER'),M=zeros(3,3,5);M(:,:,1)=eye(3);end
        if strcmp(mode,'FIXED_SHAPE')
            N=zeros(3,5);N(:,1)=fixedNormal;
        else
            if strcmp(mode,'CENTER'),V=D;else
                V=zeros(3,5);
                for i=0:4
                    t=D(:,i+1);for l=1:i,t=t-M(:,:,l+1)*V(:,i-l+1);end
                    V(:,i+1)=M(:,:,1)\t;
                end
            end
            vn=norm(V(:,1));assert(vn>0&&isfinite(vn),'REV55:Normal');
            N=jetvector(V,jetinverse(jetsqrt(jetdot(V,V))));
        end
        n=N(:,1);QoS=zeros(3,3,5);QoS(:,:,1)=Qo;
        sc=jetsqrt(jetquad(N,Q));so=jetsqrt(jetquad(N,QoS));
        h=jetdot(N,D)-sc-so;
        % Differential of the exact support gap, including moving normal.
        pn=p(:,1).'*n;gD=n;gp=-delta*pn*n/sc(1);
        if ~strcmp(mode,'FIXED_SHAPE')
            gN=D0-Q(:,:,1)*n/sc(1)-Qo*n/so(1);
            av=M(:,:,1).'\((eye(3)-n*n.')*gN/vn);
            gD=gD+av;
            if ~strcmp(mode,'CENTER'),gp=gp-(1-eta)*delta*((p(:,1).'*V(:,1))*av+(av.'*p(:,1))*V(:,1));end
        end
        aa=gD.'*DC+gp.'*Dp;ss=stages(h,lambda);
end

function s=stages(h,l)
l=l(:);assert(ismember(numel(l),[2,4])&&all(isfinite(l))&&all(l>0),'REV55:Gains');d=h(:).*factorial((0:4)');s=zeros(numel(l)+1,1);s(1)=d(1);pol=1;for i=1:numel(l),pol=conv(pol,[l(i),1]);s(i+1)=pol*d(1:i+1);end
end
function [c,Q,label]=obstacle_shape(part,j)
if ~isfield(part,'center'),error('CBFD2T:ObstacleCentre','centre missing');end
c=double(part.center(:));
validateattributes(c,{'double'},{'vector','numel',3,'finite','real'});
kind='ellipsoid';if isfield(part,'kind'),kind=char(part.kind);end
switch kind
    case 'sphere'
        if isfield(part,'params'),a=part.params.radius;else,a=part.radius;end
        a=repmat(a,3,1);R=eye(3);
    case 'ellipsoid'
        if isfield(part,'params'),a=part.params.axes;else,a=part.axes;end
        if isfield(part,'R'),R=double(part.R);else,R=eye(3);end
    otherwise
        error('CBFD2T:ObstacleType','Unknown obstacle kind %s',kind);
end
a=double(a(:));
validateattributes(a,{'double'},{'vector','numel',3,'positive','finite'});
if ~isequal(size(R),[3,3]) || any(~isfinite(R(:))) || ...
        norm(R.'*R-eye(3),'fro')>1e-5 || det(R)<0
    error('CBFD2T:ObstacleRotation','Invalid obstacle rotation');
end
Q=R*diag(a.^2)*R.';
label=sprintf('obstacle%d',j);
if isfield(part,'obstacleName'),label=char(part.obstacleName);
elseif isfield(part,'name'),label=char(part.name);end
end
function s=jetdot(A,B)
s=zeros(1,5);
for k=0:4
    for j=0:k,s(k+1)=s(k+1)+A(:,j+1).'*B(:,k-j+1);end
end
end
function V=jetvector(A,b)
V=zeros(3,5);
for k=0:4
    for j=0:k,V(:,k+1)=V(:,k+1)+A(:,j+1)*b(k-j+1);end
end
end
function s=jetquad(n,Q)
V=zeros(3,5);
for k=0:4
    for j=0:k,V(:,k+1)=V(:,k+1)+Q(:,:,j+1)*n(:,k-j+1);end
end
s=jetdot(n,V);
end
function r=jetsqrt(s)
if s(1)<=0 || ~isfinite(s(1)),error('CBFD2T:Support','Invalid square root');end
r=zeros(1,5);r(1)=sqrt(s(1));
for k=1:4
    crossTerms=0;
    for j=1:k-1,crossTerms=crossTerms+r(j+1)*r(k-j+1);end
    r(k+1)=(s(k+1)-crossTerms)/(2*r(1));
end
end
function b=jetinverse(a)
if abs(a(1))<1e-12,error('CBFD2T:Inverse','Inverse singular');end
b=zeros(1,5);b(1)=1/a(1);
for k=1:4
    acc=0;
    for j=1:k,acc=acc+a(j+1)*b(k-j+1);end
    b(k+1)=-acc/a(1);
end
end
function c=mul_series49(a,b)
c=zeros(size(a));for k=1:size(a,2),c(:,k)=sum(a(:,1:k).*b(:,k:-1:1),2);end
end
function [h,B]=extra_point51(X,P,o,DL,Dp,Db)
% Ordinary Taylor coefficients. Ground positions z_L and z_Q=z_L-L*p_z.
% Tension N=-mL*radial. Relative degree 4/4/2 in the extended system.
h={};B=zeros(0,3);if ~o.groundEnabled&&~o.tensionEnabled,return;end;N=size(X,2);p=X(14:16,:);T=X(20,:);
if o.groundEnabled
    a=X(10,:);a(1)=a(1)-o.groundZ;c=a-P.cableL*p(3,:);h=[h,{a,c}];
    if nargin>=6,B=[DL(3,:);DL(3,:)-P.cableL*Dp(3,:)];end
end
if o.tensionEnabled
    q=X(1:4,:);a=q(1,:);b=q(2,:);c=q(3,:);d=q(4,:);
    e=[2*(mul_series49(b,d)+mul_series49(a,c));2*(mul_series49(c,d)-mul_series49(a,b));mul_series49(a,a)-mul_series49(b,b)-mul_series49(c,c)+mul_series49(d,d)];
    wl=X(17:19,:);v=zeros(3,N);for i=1:3,j=mod(i,3)+1;k=mod(i+1,3)+1;v(i,:)=mul_series49(wl(j,:),p(k,:))-mul_series49(wl(k,:),p(j,:));end
    pe=zeros(1,N);vv=pe;for i=1:3,pe=pe+mul_series49(p(i,:),e(i,:));vv=vv+mul_series49(v(i,:),v(i,:));end
    f=-P.mL/(P.m+P.mL)*(mul_series49(T,pe)-P.m*P.cableL*vv);f(1)=f(1)-o.tensionMin;h=[h,{f}];
    if nargin>=6,B=[B;-P.mL/(P.m+P.mL)*[dot(p(:,1),e(:,1)),T(1)*p(:,1).'*Db(:,2:3)]];end
end
end



function sh=shapes85(P,G,o)
 % Order matches obstacle rows. Shape OFF => its ground row OFF.
 sh=struct('type',{},'fraction',{},'short',{},'long',{},'ground',{});
 if o.cableObstacleEnabled,sh(end+1)=mk85('CABLE',G.cableCenterFromLoad,G.cableAxisShort,G.cableAxisLong,'GROUND_CABLE');end
 if o.droneSphereEnabled,sh(end+1)=mk85('DRONE_SPHERE',1,G.droneSafetyRadius,G.droneSafetyRadius,'GROUND_BODY');end
 if o.loadSphereEnabled
  validateattributes(o.offset,{'numeric'},{'scalar','real','finite','>=',0,'<',P.cableL});r=G.loadSafetyRadius+o.offset;name='LOAD_SPHERE';if o.offset>0,name='LOAD_PROTECT_SPHERE';end
  sh(end+1)=mk85(name,o.offset/P.cableL,r,r,'GROUND_LOAD');
 end
end
function s=mk85(t,f,b,a,g),s=struct('type',t,'fraction',f,'short',b,'long',a,'ground',g);end

% Archived REV94 source: CBF_REAL_D2T_JET (local scope).
function jet = CBF_REAL_D2T_JET(x,T,dT,ddT,tau,P)
% Twenty-one-state thrust-dynamic-extension time Taylor jet through order 4.
% State y=[x(19);T;dT], controls v=[ddT;tauX;tauY], tauZ fixed.
% Assumes ddT and all torques CONSTANT through the local continuous interval:
% T(s)=T+dT*s+0.5*ddT*s^2. This is NOT the original thrust ZOH plant.
% 19-state physical equations match CBF_COMMON_MODEL (same quaternion order).
validateattributes(x,{'double'},{'vector','numel',19,'finite','real'});
validateattributes(T,{'double'},{'scalar','finite','real'});
validateattributes(dT,{'double'},{'scalar','finite','real'});
validateattributes(ddT,{'double'},{'scalar','finite','real'});
validateattributes(tau,{'double'},{'vector','numel',3,'finite','real'});
validateattributes(P.m,{'numeric'},{'scalar','positive','finite'});
validateattributes(P.mL,{'numeric'},{'scalar','nonnegative','finite'});
validateattributes(P.cableL,{'numeric'},{'scalar','positive','finite'});
validateattributes(P.gravity,{'numeric'},{'scalar','finite'});
validateattributes(P.J,{'numeric'},{'vector','numel',3,'positive','finite'});
x=x(:);tau=tau(:);
if max(abs([norm(x(1:4))-1;norm(x(14:16))-1]))>1e-5
    error('CBFD2T:UnitState','q and cable direction must be unit.');
end
N=4;X=zeros(19,N+1);X(:,1)=x;
Tc=[T,dT,0.5*ddT,0,0]; % ordinary Taylor coefficients, not derivatives
for k=0:N-1
    X(:,k+2)=rhs_taylor(X(:,1:k+1),Tc,tau,P,k)/(k+1);
end
Y=zeros(21,5);Y(1:19,:)=X;Y(20,:)=Tc;Y(21,1:2)=[dT,ddT];
jet=struct('stateTaylor',X,'extendedTaylor',Y, ...
    'thrustTaylor',Tc,'order',N,'extendedStateDimension',21, ...
    'control',[ddT;tau(1:2)],'fixedYawTorque',tau(3), ...
    'thrustIsZOH',false);
end

function f=rhs_taylor(X,Tc,tau,P,k)
q=X(1:4,:);w=X(5:7,:);vL=X(11:13,:);
pT=X(14:16,:);wL=X(17:19,:);
m=P.m;M=P.m+P.mL;L=P.cableL;J=P.J(:);
f=zeros(19,1);
f(1)=-0.5*(conv_at(q(2,:),w(1,:),k)+conv_at(q(3,:),w(2,:),k)+conv_at(q(4,:),w(3,:),k));
f(2)= 0.5*(conv_at(q(1,:),w(1,:),k)+conv_at(q(3,:),w(3,:),k)-conv_at(q(4,:),w(2,:),k));
f(3)= 0.5*(conv_at(q(1,:),w(2,:),k)+conv_at(q(4,:),w(1,:),k)-conv_at(q(2,:),w(3,:),k));
f(4)= 0.5*(conv_at(q(1,:),w(3,:),k)+conv_at(q(2,:),w(2,:),k)-conv_at(q(3,:),w(1,:),k));
Jw=J.*w;
f(5:7)=-cross_at(w,Jw,k)./J;
if k==0,f(5:7)=f(5:7)+tau./J;end
f(8:10)=vL(:,k+1);
b3=zeros(3,k+1);vT=zeros(3,k+1);
for j=0:k
    b3(:,j+1)=body_axis(q,j);
    vT(:,j+1)=cross_at(wL,pT,j);
end
s=zeros(1,k+1);
for j=0:k
    for l=0:j,s(j+1)=s(j+1)+Tc(l+1)*dot_at(pT,b3,j-l);end
    s(j+1)=s(j+1)-m*L*dot_at(vT,vT,j);
end
for j=0:k
    f(11:13)=f(11:13)+s(j+1)*pT(:,k-j+1)/M;
end
if k==0
    f(13)=f(13)-P.gravity;
    if isfield(P,'dstx'),f(11)=f(11)+P.dstx;end
    if isfield(P,'dsty'),f(12)=f(12)+P.dsty;end
end
f(14:16)=vT(:,k+1);
for j=0:k
    f(17:19)=f(17:19)-Tc(j+1)*cross_at(pT,b3,k-j)/(m*L);
end
end

function b=body_axis(q,k)
b=[2*(conv_at(q(2,:),q(4,:),k)+conv_at(q(1,:),q(3,:),k)); ...
   2*(conv_at(q(3,:),q(4,:),k)-conv_at(q(1,:),q(2,:),k)); ...
   conv_at(q(1,:),q(1,:),k)-conv_at(q(2,:),q(2,:),k)- ...
   conv_at(q(3,:),q(3,:),k)+conv_at(q(4,:),q(4,:),k)];
end
function v=conv_at(a,b,k)
v=0;for j=0:k,v=v+a(j+1)*b(k-j+1);end
end
function v=dot_at(a,b,k)
v=0;for j=0:k,v=v+a(:,j+1).'*b(:,k-j+1);end
end
function v=cross_at(a,b,k)
v=zeros(3,1);for j=0:k,v=v+cross(a(:,j+1),b(:,k-j+1));end
end

% Archived REV94 source: CBF_REAL_D2T_INPUT_KERNEL (local scope).
function K=CBF_REAL_D2T_INPUT_KERNEL(T,q,H,B,varargin)
% REV60: ideal constant-ddT quadratic hold, one-cycle stopping set.
% Bernstein control points b0=T, b1=T+H*q/2, b2=T+H*q+H^2*nu/2.
% b3=b2+H*(q+H*nu)/2. All in [Tmin,Tmax] => hold and stop set.
% Within K_T the two endpoint linear constraints are necessary and sufficient.
% Bounds are conservatively rounded in floating point. No motor bandwidth claim.
validateattributes([T;q;H],{'numeric'},{'real','finite','numel',3});
validateattributes(B,{'numeric'},{'real','finite','numel',2,'nonnegative'});
assert(H>0&&B(2)>B(1),'CBF60:InputBounds','Invalid H or thrust limits');
B=double(B(:));T=double(T);q=double(q);H=double(H);
if ~isempty(varargin)
    validateattributes(varargin{1},{'numeric'},{'scalar','real','finite'});
    K=chain(T,q,H,B,double(varargin{1}));return;
end
K=struct('ok',false,'status','INITIAL_STOP_SET_UNCERTIFIED','hold',[Inf;-Inf], ...
 'nu',[Inf;-Inf],'qRange',[-2*(T-B(1))/H;2*(B(2)-T)/H], ...
 'startMargin',[T+H*q/2-B(1);B(2)-T-H*q/2], 'stop',-q/H);
if T<B(1)||T>B(2),return;end
b1=kernel101_ia(kernel101_iv(T),kernel101_im(kernel101_iv(.5),kernel101_im(kernel101_iv(H),kernel101_iv(q))));
if b1(1)<B(1)||b1(2)>B(2),return;end
% For initial K_T, b0,b1 inside; hold iff b2 inside (quadratic Bezier).
lo=2*(B(1)-T-H*q)/H^2;hi=2*(B(2)-T-H*q)/H^2;
K.hold=[lo;hi];
lo=max(lo,(B(1)-T)/H^2-1.5*q/H);
hi=min(hi,(B(2)-T)/H^2-1.5*q/H);
stop=K.stop;
if ~all(isfinite([lo;hi;stop]))||lo>hi||~chain(T,q,H,B,stop)
 K.status='STOP_WITNESS_NOT_CERTIFIED';return;end
% Round both ends toward a certified witness. Convexity proves interval.
for side=1:2
 if side==1,a=lo;else,a=hi;end
 if ~chain(T,q,H,B,a)
  bad=a;good=stop;
  for k=1:32
   v=a+sign(stop-a)*eps(max(abs(a),realmin));
   if v==a||abs(v-stop)>abs(a-stop),break;end
   a=v;if chain(T,q,H,B,a),good=a;break;end;bad=a;
  end
  if good==stop
   for k=1:64
    mid=bad+(good-bad)/2;if mid==bad||mid==good,break;end
    if chain(T,q,H,B,mid),good=mid;else,bad=mid;end
   end
  end
  a=good;
 end
 if side==1,lo=a;else,hi=a;end
end
K.nu=[lo;hi];K.ok=lo<=hi;K.status='OK';
end
function ok=chain(T,q,H,B,v)
% Certify the actual binary64 terminal state admits a stopping input, too.
if ~cert(T,q,H,B,v),ok=false;return;end
te=T+H*q+.5*H^2*v;qe=q+H*v;
ok=cert(te,qe,H,B,-qe/H);
end
function ok=cert(T,q,H,B,v)
t=kernel101_iv(T);q0=kernel101_iv(q);h=kernel101_iv(H);nu=kernel101_iv(v);half=kernel101_iv(.5);
b1=kernel101_ia(t,kernel101_im(half,kernel101_im(h,q0)));b2=kernel101_ia(kernel101_ia(t,kernel101_im(h,q0)),kernel101_im(half,kernel101_im(kernel101_im(h,h),nu)));
qe=kernel101_ia(q0,kernel101_im(h,nu));b3=kernel101_ia(b2,kernel101_im(half,kernel101_im(h,qe)));z=[t;b1;b2;b3];
ok=all(z(:,1)>=B(1)&z(:,2)<=B(2));
end
function r=kernel101_iv(x),x=double(x(:));r=[x,x];end

function r=kernel101_out(l,h)
if any(~isfinite([l(:);h(:)]))||any(l(:)>h(:)),error('SD52:Interval','Invalid interval arithmetic');end
% One outward ulp at the computed value (at least realmin*eps relative
% to normal scale; avoids relying on exact directed hardware rounding).
r=[l-eps(max(abs(l),realmin)),h+eps(max(abs(h),realmin))];
if any(~isfinite(r(:))),error('SD52:Interval','Overflow');end
end

function r=kernel101_ia(a,b)
l=a(:,1)+b(:,1);h=a(:,2)+b(:,2);r=kernel101_out(l,h);
% All ia callers supply the same row counts. Exact zero is identity.
z=all(a==0,2);r(z,:)=b(z,:);z=all(b==0,2);r(z,:)=a(z,:);
end

function r=kernel101_isub(a,b),r=kernel101_ia(a,-flip(b,2));end

function r=kernel101_im(a,b)
c=[a(:,1).*b(:,1),a(:,1).*b(:,2),a(:,2).*b(:,1),a(:,2).*b(:,2)];r=kernel101_out(min(c,[],2),max(c,[],2));z=all(a==0,2)|all(b==0,2);r(z,:)=0;
end


% Archived REV94 source: Eul2Quat (local scope).
function q = Eul2Quat(in1)
% convert euler angle (roll-pitch-yaw angle) to quaternion
% 【Input】 eul : euler angle
% 【Output】q : quaternion

%    This function was generated by the Symbolic Math Toolbox version 9.3.
%    2023/06/21 11:09:07
% % algorithm
% % syms eul [3 1] real
% % phi = eul(1)/2;
% % th  = eul(2)/2;
% % psi = eul(3)/2;
% % q0 = cos(phi)*cos(th)*cos(psi) + sin(phi)*sin(th)*sin(psi);
% % q1 = sin(phi)*cos(th)*cos(psi) - cos(phi)*sin(th)*sin(psi);
% % q2 = cos(phi)*sin(th)*cos(psi) + sin(phi)*cos(th)*sin(psi);
% % q3 = cos(phi)*cos(th)*sin(psi) - sin(phi)*sin(th)*cos(psi);
% % % Normalize quaternion
% % tmp = sqrt(q0.^2 + q1.^2 + q2.^2 + q3.^2);
% % q0 = q0/tmp;
% % q1 = q1/tmp;
% % q2 = q2/tmp;
% % q3 = q3/tmp;
% % q = [q0; q1; q2; q3];
% % matlabFunction(q,"vars",{eul},"file","tmp.m")


eul1 = in1(1,:);
eul2 = in1(2,:);
eul3 = in1(3,:);
t2 = eul1./2.0;
t3 = eul2./2.0;
t4 = eul3./2.0;
t5 = cos(t2);
t6 = cos(t3);
t7 = cos(t4);
t8 = sin(t2);
t9 = sin(t3);
t10 = sin(t4);
t11 = t8.*t9.*t10;
t12 = t5.*t6.*t7;
t13 = t5.*t6.*t10;
t14 = t5.*t7.*t9;
t15 = t6.*t7.*t8;
t16 = t5.*t9.*t10;
t17 = t6.*t8.*t10;
t18 = t7.*t8.*t9;
t19 = -t16;
t20 = -t18;
t21 = t11+t12;
t22 = t14+t17;
t23 = t13+t20;
t24 = t15+t19;
t25 = t21.^2;
t26 = t22.^2;
t27 = t23.^2;
t28 = t24.^2;
t29 = t25+t26+t27+t28;
t30 = 1.0./sqrt(t29);
q = [t21.*t30;t24.*t30;t22.*t30;t23.*t30];
end

% Archived REV94 source: Quat2Eul (local scope).
function eul = Quat2Eul(in1)
    % convert quaternion to euler angle
    % 【Input】q : quaternion
    % 【Output】eul : euler angle

%    This function was generated by the Symbolic Math Toolbox version 9.3.
%    2023/06/21 11:23:20
% algorithm
% % syms q [4 1] real
% % nq=norm(q);
% % q0 = q(1)/nq;
% % q1 = q(2)/nq;
% % q2 = q(3)/nq;
% % q3 = q(4)/nq;
% % phi = atan2((2*(q0.*q1 + q2.*q3)),(q0.^2 - q1.^2 - q2.^2 + q3.^2));
% % th  = asin(2*(q0.*q2 - q1.*q3));
% % psi = atan2((2*(q0.*q3 + q1.*q2)),(q0.^2 + q1.^2 - q2.^2 - q3.^2));
% % eul = [phi; th; psi];
% % matlabFunction(eul,"vars",{q},"file","tmp.m")

q1 = in1(1,:);
q2 = in1(2,:);
q3 = in1(3,:);
q4 = in1(4,:);
t2 = abs(q1);
t3 = abs(q2);
t4 = abs(q3);
t5 = abs(q4);
t6 = q1.^2;
t7 = q2.^2;
t8 = q3.^2;
t9 = q4.^2;
t10 = t2.^2;
t11 = t3.^2;
t12 = t4.^2;
t13 = t5.^2;
t14 = t10+t11+t12+t13;
t15 = 1.0./t14;
t16 = t6.*t15;
t17 = t7.*t15;
t18 = t8.*t15;
t19 = t9.*t15;
t20 = -t18;
eul = [atan2(q1.*q2.*t15.*2.0+q3.*q4.*t15.*2.0,t16-t17+t19+t20);asin(q1.*q3.*t15.*2.0-q2.*q4.*t15.*2.0);atan2(q1.*q4.*t15.*2.0+q2.*q3.*t15.*2.0,t16+t17-t19+t20)];
end

% Archived REV94 source: with_load_model_euler_for_HL (local scope).
function dx = with_load_model_euler_for_HL(in1,in2,in3)
%with_load_model_euler_for_HL
%    DX = with_load_model_euler_for_HL(IN1,IN2,IN3)
% Input order:
% in1 (state) = ["", "", "", "roll", "pitch", "yaw", "dp1", "dp2", "dp3", "o1", "o2", "o3", "", "", "", "dpl1", "dpl2", "dpl3", "pT1", "pT2", "pT3", "ol1", "ol2", "ol3"];
% in2 (input) = ["u1", "u2", "u3", "u4"];
% in3 (parameter) = ["mass", "", "", "", "", "jx", "jy", "jz", "gravity", "", "", "", "", "", "", "", "", "", "", "loadmass", "cableL"];
%    This function was generated by the Symbolic Math Toolbox version 24.2.
%    2025/03/15 01:36:11

cableL = in3(:,21);
dp1 = in1(7,:);
dp2 = in1(8,:);
dp3 = in1(9,:);
dpl1 = in1(16,:);
dpl2 = in1(17,:);
dpl3 = in1(18,:);
gravity = in3(:,9);
jx = in3(:,6);
jy = in3(:,7);
jz = in3(:,8);
m = in3(:,1);
mL = in3(:,20);
o1 = in1(10,:);
o2 = in1(11,:);
o3 = in1(12,:);
ol1 = in1(22,:);
ol2 = in1(23,:);
ol3 = in1(24,:);
pT1 = in1(19,:);
pT2 = in1(20,:);
pT3 = in1(21,:);
pitch = in1(5,:);
roll = in1(4,:);
u1 = in2(1,:);
u2 = in2(2,:);
u3 = in2(3,:);
u4 = in2(4,:);
yaw = in1(6,:);
t2 = cos(pitch);
t3 = cos(roll);
t4 = sin(pitch);
t5 = sin(roll);
t6 = m+mL;
t7 = ol1.*pT2;
t8 = ol2.*pT1;
t9 = ol1.*pT3;
t10 = ol3.*pT1;
t11 = ol2.*pT3;
t12 = ol3.*pT2;
t13 = 1.0./cableL;
t14 = -gravity;
t15 = 1.0./jx;
t16 = 1.0./jy;
t17 = 1.0./jz;
t18 = 1.0./m;
t23 = pitch./2.0;
t24 = roll./2.0;
t25 = yaw./2.0;
t19 = 1.0./t2;
t20 = -t8;
t21 = -t10;
t22 = -t12;
t26 = cos(t23);
t27 = cos(t24);
t28 = cos(t25);
t29 = sin(t23);
t30 = sin(t24);
t31 = sin(t25);
t32 = 1.0./t6;
t33 = t7+t20;
t34 = t9+t21;
t35 = t11+t22;
t39 = t26.*t27.*t28;
t40 = t26.*t27.*t31;
t41 = t26.*t28.*t30;
t42 = t27.*t28.*t29;
t43 = t26.*t30.*t31;
t44 = t27.*t29.*t31;
t45 = t28.*t29.*t30;
t46 = t29.*t30.*t31;
t36 = t33.^2;
t37 = t34.^2;
t38 = t35.^2;
t47 = -t44;
t48 = -t45;
t52 = t39+t46;
t53 = t42+t43;
t49 = t36+t37+t38;
t54 = t40+t48;
t55 = t41+t47;
t56 = t52.^2;
t57 = t53.^2;
t62 = t52.*t53.*2.0;
t50 = cableL.*m.*t49;
t58 = t54.^2;
t59 = t55.^2;
t60 = -t57;
t63 = t52.*t55.*2.0;
t64 = t53.*t54.*2.0;
t66 = t54.*t55.*2.0;
t61 = -t59;
t65 = -t64;
t67 = t62+t66;
t68 = t63+t65;
t69 = pT1.*t67.*u1;
t70 = pT2.*t67.*u1;
t71 = pT3.*t67.*u1;
t77 = t56+t58+t60+t61;
t72 = pT1.*t68.*u1;
t73 = pT2.*t68.*u1;
t74 = pT3.*t68.*u1;
t78 = pT1.*t77.*u1;
t79 = pT2.*t77.*u1;
t80 = pT3.*t77.*u1;
t81 = t70+t72;
t82 = t74+t79;
t85 = -pT1.*t32.*(t50-t69+t73-t80);
t86 = -pT2.*t32.*(t50-t69+t73-t80);
t87 = -pT3.*t32.*(t50-t69+t73-t80);
mt1 = [dp1;dp2;dp3;t19.*(o1.*t2+o3.*t3.*t4+o2.*t4.*t5);o2.*t3-o3.*t5;t19.*(o3.*t3+o2.*t5);t85-cableL.*(ol2.*t33+ol3.*t34-pT2.*t13.*t18.*t81-pT3.*t13.*t18.*(t71-t78));t86-cableL.*(-ol1.*t33+ol3.*t35+pT1.*t13.*t18.*t81+pT3.*t13.*t18.*t82);t14+t87+cableL.*(ol1.*t34+ol2.*t35+pT2.*t13.*t18.*t82-pT1.*t13.*t18.*(t71-t78));t15.*u2+t15.*(jy.*o2.*o3-jz.*o2.*o3);t16.*u3-t16.*(jx.*o1.*o3-jz.*o1.*o3);t17.*u4+t17.*(jx.*o1.*o2-jy.*o1.*o2);dpl1;dpl2;dpl3;t85;t86;t14+t87;t35;-t9+t10;t33;-t13.*t18.*t82];
mt2 = [-t13.*t18.*(t71-t78);t13.*t18.*t81];
dx = [mt1;mt2];
end


function b=readBytes101(f)
fid=fopen(f,'rb');assert(fid>=0,'REV101:Read','Cannot read: %s',f);cl=onCleanup(@()fclose(fid)); %#ok<NASGU>
b=fread(fid,inf,'*uint8');
end
function zipIoSmoke101(root,scratch)
% Standard MATLAB ZIP functions; also check the actual destination volume.
f=fullfile(scratch,'probe.bin');zp=[tempname(root),'.zip'];
cl=onCleanup(@()deleteFiles101({zp})); %#ok<NASGU>
b=uint8(mod((0:1048576)',256));writeBytes101(f,b);
zip(zp,{'probe.bin'},scratch);delete(f);
unzip(zp,scratch);r=readBytes101(f);
assert(isequal(r,b),'REV101:ZipPreflight','ZIP round trip changed bytes');
delete(f);delete(zp);assert(~isfile(f)&&~isfile(zp),'REV101:ZipPreflight','Temporary files still locked');
end
function removeScratch101(scratch)
if isfolder(scratch),[ok,msg]=rmdir(scratch,'s');if ~ok,warning('REV101:Cleanup','%s: %s',scratch,msg);end,end
end
function deleteFiles101(files)
for i=1:numel(files),if isfile(files{i}),delete(files{i});end,end
end
function writeBytes101(f,b)
fid=fopen(f,'wb');assert(fid>=0,'REV101:Write');cl=onCleanup(@()fclose(fid)); %#ok<NASGU>
assert(fwrite(fid,b,'uint8')==numel(b),'REV101:Write');
end
function h=hashBytes101(b)
md=java.security.MessageDigest.getInstance('SHA-256');md.update(typecast(uint8(b(:)),'int8'));h=lower(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[]));
end
function G=loadGraph101()
persistent cachedGraph
if isempty(cachedGraph)
 b=matlab.net.base64decode(graphBase64101());
 assert(strcmp(hashBytes101(b),'2d82251c10e0fa3053ae698f92d8f0c4269575e6e6e30e852093ee4d53c72159'),'REV101:GraphHash');
 f=[tempname,'.mat'];cl=onCleanup(@()deleteFiles101({f})); %#ok<NASGU>
 writeBytes101(f,b);d=load(f,'G');cachedGraph=d.G;
end
G=cachedGraph;
end
function s=graphBase64101()
s=[ ...
'TUFUTEFCIDUuMCBNQVQtZmlsZSBQbGF0Zm9ybTogcG9zaXgsIENyZWF0ZWQgb246IFRodSBOb3YgMjYgMTg6MzA6NTkgMjAyNgAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAABSU0PAAAAG/gBAHic5J0H3NXj///Pvc7duG8SSUYqlE0ImUkke0ZZRSKiqMiIjBAhIiOjjErIrkjD3soOIXvL3uP/fHW93851f5xzyn3uW76///14PO9zzud8zvW51ntce4kUfz+Wp9K81IHiVPgrs89Ff1GU6rjgemmq0q6dAb2O6dX/4D6H9Fvwo759eh3TfwP72K93n76H+VeHDjju+L9uW/Cbwwb2P6575jfhY/iNfbXgN37bcUf0S/31169/9/6HbZCK/5aAZjekFiEdfr00VW6f14RjUha1vgui22fB58OP6zOgb79UnwH9Fzz1iO59D4uft2kq87wlFvK8Cru+Rnnm932LM7+vSPx+B0tDUXS9HRdKeC21z/ptud1fF+pBfQur0p6xJDSApaAhLA3LQCNYFhrDctAElocVYEVYCZrCyspXaA4tYBVYFVaDltAKVle6LB/XgrVhHbiHyN4Lk2AyTIH74H6YCg/ANJgOM2AmPAgPwQQSdwvcCrfB8/ACzIU34S14G0rIgFIog3R5yC/l2/9SPq0L68H60BpUszeEjaANbAybpEJ9awubweawBWwJW8HWqh+wDbSHbaEDbAfbQ0erU0rrHalMvUtH9atOKiM7Xu+UX4NT/vfV1vamXXjpHF67dQ+v8+x1ztnhte954XW/K9ulqvwlw5k3w17teh273sBev5qheO9wbSbesVzo81upqvK2hAWeS750X2kinAb2+YRUpkwXyGmecEqzhNMuuu5cBUQ/dRE3Di/K1B3VKdUlrzP7GXruV0W5n7tilufOLAr1/t/E667XWa+rXke9bnqdjOviPtAZ' ...
'usL+IA1/NpwDQ+ECuBguhcN52L7pIJtLWVnF713O01Ge61os96UW5zJ7bZqqqiPidDWz8F0HiKVTGb1Q18ItT7yPZT8dhV1qYcbxid9LJ3ROh3Ifncpd7uWpv5e76mdxHjCLqYdJ1KPwOOxN4AfD+HTQV7GejvVSvr/qxrMsDwdDNzgUesIdxOdO6J7+uz53XdpwEeLZLU88Pdw4nuunqtrvfeFchZMOdVZ1VHVRdVd19eB09fWNrg1MhXI6weLbLo/cL5UtnBqS+06wI+wCu8IesCc8By+ngo59F9ryvC2hE+wBR/DjwXBFSaY+e/32Oh7LZln06s+Oba90g3TE9on30p9XRa9XJa5JRzjKx9l5yqNelnwcncovRzGqI7LPssmyw+1Swd4eAPJXe8BdJUE3Si9KJ0ofShdKD0rfdUuFuq56vqh/1U1X0SIi/0M+h/wM+RbyJ+RDHAiHwHlwd0nQ+9L50vfS9dLz0vHS5ZJjyYtkd2H5NNTyKemXJNPltjZO1+DUwut0F9ieH3WEXaEz7AsHwrx0kO3zjYsSSN5li5P13WVhbrr68V5Y/doJdoO94AX4EPqSoHNhdEmQU8moy6fkMpbDhf3Vdj3aGXaHvUGNpgvhErgMjiV+Q2FMSdA50jfSNapfcZ2L/fQ4PyRbsW8Q54vSNTxPulwHxenqlvq7v+YM5MYT4WQ4FU6D04ty1yn335IsiFcevb5stnjVoj93EBwBp8KZMAzugnvhfpgGD8GjUE481oCNYDc4CHoRyOlwJexHog6BE01eYt9M+iKXDyVdIz0jfeMyF+ufthaO9I30T5eI86Pftk68j+9z2Yltg/ws3d89XX3/IPZb1FfQB45NxD/+q66eWJicHZ4KftUjRPQxeAIO5SGnwzvpIHuKXyxzKqs7rNx6Wtxj/9DLcp7lz+554l2cJd7NUhn5OYUvzojqTSwPu+fp/2iRLdzif799k4tecHIq9IFJ34yAkfA5fAc/Qz0i' ...
'vyq0hh1hT+gCk2AqPAgPwWPwOLwAr8IceBPehffga/gGfoZy8qAONIL30hmfSTInHety5D6W4ur1UXUz2R6K2z1xnU5H35VGYfnn+D7VI+kTR893XT8sIr4nvn56Qr+6zj09unZydD2XTnZ7PDpVs+2ns+ByGAXXwXFkwnlwfUnQnbGti/Vivr/qthf0+m1RyDcPZ3Aeu9IoSzi7Fy26Hf8nHKm8gSFwBVydCmXxCzzJDU/B6/AB/AA/wh9QQSZXwvLQj3w7H26AfdLBRql8JGfe96Y+NcnXQyZDL5i85JKTuI9P+lKye2yWclWYLouvmvzlCjOuA3u7HSnJXQ4bZimH9UsWvx6rSY6Ck+A0eBpmwSvwGrwN78HH8Al8Bl/B1/At/Ap/KhwyaAloDmvDZrAVtIfJMAUegIfhRXgJ3oK34RdYlrLZjIzeHLaEdrAtdIQf4Sf4BVpRAKvDmrAv7Add4SQK8MtEP1Ouvp5Yf8Z9SHE/ReyXJHWv+6nD7P4R9vthUdhxuzj2LdSHrr7zmSWhL1196Oo7V5+6+tLVhy6/SX3lqvOO26mR9vzYdsXvR2T5Pg4nvi77rlfZ+hGJz8NTGR8g9lH+6ftDzZ+prt6UHj8lFWy2/qrbTsjVd/UrN9blIY3hSeL7FDxTUjWf4vTk+qtu+nT/Geb3eTh989iFZbKE064W7EJvGASfwhfwDXwPv6XCDaUwHWbAG/Ah/AkrkI9Pk09bEMmfYQ0i2KUs2BjpGOkR1yFJ/SE9Mcn0w1uRXlC5bGZ6oJXJvXSW6oV0knw36aPvEuFNNZ0jv+y9KDyV8eamU1Y3HVLd9kTc5rwSroExqap2NO5b1nNm5infJlmeo/bnv2EHNFp6O/TjebPJp+fhOb6YDS/C1kSsPWwPO8Hu0Bl+hz9Mea4D68L6cCAcBN3gTBL8Yjr4GT4uN8SIfYdcejO+J9d7tU/ke/SLwvZxm1iGc/1+UXTzGTamWV09lMtXHQwfS475' ...
'sCQ0gCvSwSZ/kPC3zvDBvyx/NdEufpWb3oB5ifxJPue/4r+eDl/CM3x4Fj6TfiKfniXOs+B5eAm2IkLbQAfYAX6FP2EtIrce7A8Hw5Xp0L8i3TfD9Jx0nHxf6bZYJqTnYrn42eRhDZOFLiYHar+rjKVL5U/Lr/byfiYRZtL/+cXka02Tra4mV1cUOH5xVjr4TWemq293aloHHQ03K4/gWXgJ5sCb8A405JmbwhawDexQFOrVftALti4O8y3ugDuLg65ZNpV7nLFxqqrfF8dF3/VOZWzhoOi9dLx0/ZWJ971TVe1A/F6/c33kr7XVDz3Awv0BftfvCeATKObLV4ozuj626W7Dn/dJOHn+FsQ7T31ZLlu8a0n+Y46HZ1Khj/xVeB3mwfvwI/wBm6uewLawE+wFXeFzKCPtS8MLVIDtSEAREW8N3eHmdKifueqmfCS1mXPVT7WhfzTdJL20jemf9SK9o3LL1QbzsozbVnH/lJevbId0Xger2OubDR5fA/2CdypPi0PdUj1aMGPM6kMqT32ozBKuyqg6OuJWmA/HENgs+SowHzoTn5nwoOLHw36DtXnQAWVBB8g/aJyq2r+vMdzTDfWtxvOd3K7oNbYt0i8uv7Ixv5oN2b8APzKW3QkwiTdXpYMulB47K2Hzq1uObuOn8OWQdLCJcdiFtGNWLQ354eGMzhNOrv68fLJdXBRsTkMS1xRe5lmdCGRUOiPXSfmV31Jk8i6/Su0T+QKy/1e53csTz9Is8WyXqur3i1vgfsL+uTgE5mUoWdEll5M3ikM+LZj3mKcffeUsz/2qFuztP+FEpQmmwk9KJvFZHTaEy+Fa+LIopKs5tIDVoRv0hqPhGDgdzoFzYShcCWPgZliNRD8PxSR4AzgEysuDXvd+neRYlffT+PUG9tnbEU7bVKZ94b+L2xv6/d0JHSCdLx1xpyEbMj/Cr38e66JU0Efzs1yLP0tfOaoTUxL2RnMka7qdcRs8r3oIH8BjXDw7' ...
'HXSq9LHspWyldOiQWm5nnMO/c+G8sqq6OvmcZnnsypJZnvNVqjAfYjI8AC/CXPhI4fJFHVgT2kAHWIk8Wg9eIwJDeXCd8sw4rHwQ+R/zUkFvxbLiOqy52Snlg3SYy1ZcPupnicdx5bMsb3IlOTnX5KO6+japx2ImwlM85134ED6Fr6FlaahHjyVk937TybGui1ntf1TvXQ83wTiYDg9DXeK0CqwPB8MhcBjcABOgFWlcA1rDfnAwdJe/BIPVhocKAm8Kd5Lg+2AYib0QLoZXyKB65VX1k+u7eOwwOe7eJpXRbQ2je133xbpR7+XzbJXwlaQHVR+l751bjJ8isn0v/a/vmpqNjj/7+5/NTrr9jnW97nO91y1PfV4UP+pw/l0oX81skNuc+K+69r8swQPcdJl8eLi27O/pSv5Vd15JIXotHzfCWBgPmtT9CNTni9VgA9gZ9ob9YV3ycFM4Ei6GSyT7RPZ8InkBXASXwEvpzBz6G1KZuSmx7MQ6tpnp0/1MRuQn3Ge6NZYN6eJsMhmP28ftulYmh3F9ULjnJcJ9sQb9we95xp5U0s7QteTvelT6cNeSDP+V/pe74TGoLAp2dy3YDi6B21UXiPeG0AW6Qn8YIHvEjzeTr00CXoU50Kg8o6ficTmfA9Q6ldFNsT/WOrpftkb6SGWu9SKySRPtsyNb7Ndlk8uK/v76tdkuZbCuqQ+3jumZwXnKuyxLvqvdlc23mgIbc2NPPpwES5UEX0L+wsGm+yusfZT8K2ReQavSkE+FhKP73ykNvoyHMy9POPWzhHNH6p/pnHvgcYXNhyWhBawDm0Bb8qoXDILhZWGO26Op4IPFdXMD00ddrH0h/eN1WPorHpPe2Oqvl89FZTUn7ydww5lwFgwxmYl1arZ5hV/leW5FlufOTP1zed6FAPaBA2AL0nwrPAPPQjE3dIAXeNC78Hq66jzaZRO4LKuNpDRoXVdsF5I24XtDtkF166VaGDdRnrTk5pP5sA7x' ...
'Wl12Nx1smGxXf9NNkpGihbRn2uWJVz65ebcs2D4Ppzbn594HD6bC2oFWcCrpa0T6WsPrBDyCAH8qC7KlNkyFyVVvK2/3NyVTKpMploeSP89H6a11rF7Ijr9bg3JyEjcMKgp9wSXpqvVT5RbLiPeTVCc/F1U+juOHj8I7RaGdsTnp3wdug2nwHLxXlhlDKLXf6fPAVEY2vF9RuuuECOmxLSJdpu89P2tSDp6Adbn5Hj68JN8aOpUE/SqdGst9hxw2SH/VtYfZ6uqTsJ5kEL6DXUqCX6k29HGW3/IZPO4ad9YcuU7mD83ME4+6WeIxPJW/PesM5UfnwRTyYg68BgfxzEPgPW54vywjZ3F+JuXM62m/CPfnpE/fs3Iencev8/GnOB19a8Gvi1mK8JeBZeEIuBfuLwrzEp6HV2Au/KR4k+5lYEvYG66A0TAeJsIDUEriWsAq6SAL3ib1NszC5lopDyRLcVu3sf1efs1PptOk87xcWpkOifXJIPscX2sQybTjerPEBgRLChgXcfm7l3+PRnrD/wrtp9+WGzoWZ9Idh5vKU69yjbcsqp2JWZp/jaAxHKkygEfgZZgH38NvUI94Lgc/l2WvY16/5prsx/VLctcw+o3GcjVnUPMFNVfwbdMh8Xyt98uqbx8WRU+I85VenvUkvAMfwCcwH36En+RPlgRd53UglpFYx+xSUlVfJPvHHG8Prl+cO13NsqRLlak29cai0IQIHQ0j4Rq4GSbCqsRtLTgAToCz4HwYAZfDKLgOxsF0KCOwxrAhbAlHQh84A86BXUj8nnAQHAanwcWloS0pvRGvW1HbWWtKNH/d50EeZNfUd9XAXmPd4/366tNSu1I2QzZCdkN2wm2Iv7r9cJsXfzc0ep/8rFfp1fPsVWT7fbwORvh8Jp+f459rot9sgORbfkI62G7p+BZZxh+r85y4z2xnyTA3fVAW8s1tb/I5zfLoudro/1+Of8tDH7gCroNbisJ8h2nwBLwG78Pv' ...
'UJ90NIHt0kFP5pKBpN6M9Z983cb2W41r+3ia+pLV7yL7LD9VtvmdhL7tkK59PXi80s2z5qnM4GP4Cr6DPSjsfaBLSabuXB7Jczb9mU8HJvvFZucp/+Wzpavo39N3F/Os66EN8T60OOwNcwP8CvW4oT6sCCtBc2gJm8JVcJ3sAZE/GsbBqiSyFXSBg6AHHAF90kGHSZcldZd0k48JeP++dJb3n8l+yT7p1d/LPgv/7H1wDVOZ+7Lh9s5fdW2+2ULXS5pfeYO9um/V2YjjUBvrfY7i5v6EfTIMgxHwAYF8WBb8lqQNcd2T76+QfrnjLM0ezrw84dREf9oK/BsBN8LTMIA0ngYXwOWwGg8/TOPZ6aDjvO5Kp6nvSv3V6r9Sn7V8ea21Ud2TLlT/7w2m+5J5vKrV1T4F9O/k0ju9ufFC+JYC3p1n7S2ZKQllnU0nSafIx8qmR2pjnXoR/1pBW9gWJvKAd+FD+CxdddxO9WI76+OQjCte35kedV06weR/rumA6raD88mJo3bmR0XhwxKwJPFpAGvBjXBLSbCBsZ1zndYy0mGL8ldb62g/la6XDSUe68FNcDv05EHvp4OdVvukyHSw+mY1HtPDysnTn0y35OS9AtqFXn+P5YthRSGvVZe9fi5sH7FVs4Tb7j/g3ydZkQheWRRs7nNF4WI5NIH28Aq8Lj0Mn8JPUEbCdoTd4AA4FAbAQDgHzoMSElwKDdX3BhvCRtAetodDoQccB8fDYDLyh3TI33iekGTP5wfp2gDTh+43n2a60fsevO9Cn+V3L1gLX5T5nd+/sM/qI5cOWsH014Wmk6XH/LPeu9/uv09+jsMdYGHrs69V8Fdfr+CvvmbBXweaPqqJ9sHa3LQDbJ8Ouk96b7Us7YNC+j1+Jcw6pZn0x+H+l8bNr+LfGNUTErR0SVgbujPMgblQpD5s2Bn2gDPhMigjYstDG9gRDoOToCMJm5/OtDuk21Qo8iE3jeQpKUcDTHZKTGY2NFk5' ...
'1GRE/WjShy6rru+9LH3Nh4fr63u8XV1qcriRyV8PkzvVgS9rcNz8Am44kDh0V11PB/3pun2w2U636b5uoTrz0GtbL97EM26FL2Bl8vooOBtW4cs28DZ8BcsSuX3gKLgGRkOaSDaFjWFX6Amnwskk8mv4I53xKZJzIX0OkOyg/HDZwqR/7zYy+errThXmMLNbn5ped/z6E/Y7f43Dmmk8WJLZF1K4Tf6hBvpbV+KLjiXB/rRP6Id2ecItyhKu++tNSkP8PZzqtDtrS88kacq/sXAbrKh6BX3UjwQ7kYbXVJbwjsqfiK4Mu8JesC9cCbdAORFvAZvAnnA4nAHnkPDb06HvV+2JW0zHxXW5baSP3jZdt2yk6/YxfXdNHn2nOi2dp/J0mVFfiuYOa66w5gd3jPTpvJKgT/Uc7wPsbDp1XB7Z0RzXiQXYv1hHHcBN3aBHSVWdn2xvpPLUn5pcD3EpgdwJLcmrg+A0+B225stj4Gw4lYcNhzuJ0M/pzFh+PJfQ5+S4/vVXlY/2bZVuvsB0muPXkv2SE8yOFSrno/jihnSws5dHPsbi6Be8jH93wWpEbE04BI6FM2EYvEW634VVePDe0AVuV71Mh3a57JTk1Mupj5WVZPY1k6GGJqcuo9KpXr7qQ9ec0u7Wz6Q5pOpDdzlf2eR7P5PtG2qg/XIY4Z6bDjrlnHRVu/tfmK+2clEYJ9kXjoOjuTgEroFBROAi6XSoIx8INoXOcIR0AhxAAo6GB+DldBiHjNvrsazH7yeXZNYJ+FqB++w7/f4Ws6NNTT872frwZUNz6WH1mylM6WL9vib893F8eRI3XlISbIjriPhPz2mQp3yXyPKceTnkZlG4mn/jYW0iuBHsDz3geBgCpxK/kfAedOXBx6ttnw4yKf9b8uj14BCrC5JL75uWbEomj7Zyll5RPmhMSvMZu1r/reYyamzK80fy3MV+Nydd2HrbtqVBN/g8+P+i36q20qHQEy4lH66GG+Fa1RUi' ...
'NBkeh0uJ0BVwDdwA42EiTIKH4SU4kMQdA0PhE9mcxHz2eO669IzINh89nkcdXz/MZO2sdMbuSh9kw/umVzGdXMd0gfRA/L6l6YezTfZc/0lPjCugfzNXH9zdsp+8OZHnXAw3w9XpYGeGJfTZuYk2dvxXU/PY7+PfY/AqXJSumjfZnr+gXztPPV4hy3Pv+Bf9ZNGdfz1UB+AeWId83RgOhIEwHC6Da+AmGEReXwa3wRpEfjaMJOJXwXUwA56BN+EEEn4eXANvpKuuBbnNfAXXZ67LNOat8W6NE3mfdhfTbUnZiuXJZUltFOm+WFbvNt2pcSgfY1e9imU4rmOrmxzHaxayPUt18fUa8CM+44bPizN63sf6/it+RHvisj38yIdSHtgfzoa7YCrMhKV4eCPYBraDY2EALEfkT4VP4Tu1Zcozus3tlus9129aH+LfJV9lJ+42feb55PnmPkPSHopkX6D3/SlzZS8PjPRwoX75YfybUBJs9LWR71BI+/spS8df4eSpF7n2064JfbEJaeoAO8ARMNGcqko4Q/IJ06AJD+0EJ8LlMApGw+yyoGO8TknPaMwqWbemWp3axupSLPfSMdJRPv/L89vD8Pac1h01svqouhjrKemomh6PO5sbz4Fz4Qu1g6RD0n/XsdKbp6arzuf1NYDefvhf3kd0J+LyNJTyYVnYALaAo+BM+AFKVDbQDQ6HfnASDIFhcDXMgQYkbhlYCdpBB9gF+kJ/GASnkVHfw29QF/mthNXKc893cn0b2zK/1sC+lwzps+/VG9+b672Pa3iZXmNlrDIfbuF/Fr1ma+v4e4Xbz8I+38KfXbpo+zCdEOlbxUFrBleqoXWDJ/JvJQI4Px38g+XMxsd/C9Zv5NFPuc75+Df9HrEd8e8Eu8ApMEsyRyYsBxvJFsGfUCFdBE3hdBgBV8DNMB3mwXIkojnsAHvAQDgdroZ3oH55RudJPo7NISMuGymTj34mE2eYTEy1dobkoonJRCeT' ...
'B9e10rGSA9fTmkumctN8/eTcQX9epT3P+wUutb6BaSaHLoMufy57o8zXq1fAerFsunQucX0T3oLmBDgyXVW/qg5K7uO5UatG+rNbnvq3dLZ6XsN+02bE5xb4BZpxYRQsw0PXgj4wCq6HFXn4znAKlBHhetAVDoe+8Hs6s47C5zl9YXZX41ZfmI7ya45sz5rR99KFC9ZgmN3+wvC2n+59wn57Q0mqyrlV8Vwl/933BfQXx/rkeG66EMakM/bhsiz6pF2e5+Tzm1pbPng4/wt6aSsyZkfYFW6HF+A3qEPeLA8tYGNoJ10PF0EDIr4StFAfAFwOE2AiNCMhu8NgGANpMqCX2kqqW+Whrm5neukW04O/RLqwWaQPXS7/tPq8lNXp061OX2G6cAfTgdJ/pVafZcOkB7eM9K7WSWg/Rc0J9LkRmguocUD10Xv9kA5exnTwWqaDx5oOjmVotMmR5gaqTjUqwJ93XfQD/34sC3peujxevzIzT7i55h8tiv6YSqRe5Mer8aN9YAi04UEfwOewXHnQCck9WbQWRLpQOkRrgmXXZKOam12STWpuOkbzqOrXQHtnLM+9Ph103MhIdhfHOMQ2RGg3uAtmwB+yC8RrnOoVD7sN3oCPeNifcCSRGwsfpTNyJ5mbajInWZMNamAypTavZEh1QnVM+lJlsrXJq/bW0xx9jTFpPFt5s5LJospT8y1VlyR/yrMPC+w33dRk/r/cb/o+/z6BnyFNBPaHQ+B4OBcmwWNQV34ErAptYTPYW3mlcoKz4F54CF6Epai7zcozOtDnLSXnK3m/gt83OdKbU6L3kp+4D1V9DDqD0X1yvy/52sL0rPvm0rfum0vvum8u/RvLs+vfmrCjL/JvHW4qTwd7IRuQzmJH/81xi4eIx4dE/jM4kIB7wCzJANQn8M3hKJgOT8NcfU4HufU643XlMZPbulY3eiXqguzLzOLMXDqfO6ffaZ5zPatPRyZ+d2S65ubnvMrzN+HNx9xQ' ...
'Jx3KpLnpGpWL5t+tZrbD1+8ubj9V/QzzedOYBx0J18K98ChU8MAtoDfcAw/CC9BY+g6+gh+hAXV4xfKQPulZ+Y/uc7rsjSvJEMuY9Jf0sHzTN9OZfj3p8CdKqv7O9Xfsm65qOkK6YUFGmi7/yPT6UuWF7a9+t9mSlMnH+nnKq0GWcFI14D9+RDo/h6/hYB7QE3rDc1DJQ7aEo2EaPAWz5APAtkT0m3RGJuZHcniklXEsh17G062c21gZuwxrTpavKTsqTx152n6vOvJ1Ae2EWLYmUwY/wEeloUwka9Ijvk7m3dLaXw//Kj/+hB/VVb2S7oaWsDacAitQ11YtDz6Z1mq1tLaHdIL8Mq0rifuIZkW6oo7VXX9/VCRXNWEf9uDfw7BiOsi8dHPjGmxnzS8LafFwFoec7EmaPiYzvoBvoLt8NDgG3pa88KB58Cn8AvWJ4OowDH5JB9/R7c5XCVmTjzLNZEt1QPWwrpX/KSZnyuNYVr1vU2uYVHeeMhv3ieWV2vqtrC/t5xqSk8eJw5fqc0iH8p5sZZ7cX3NmnucU0m6py78V4BXVbT2LH28Fx8CfPHCV8sz8EcmC1jXG7RfNpZJs/GDyLh33UULPfWOyVmi7ZQV+uJvJ8baJdku7POHmk4MvLb4eTm3ud1JJfq0MX8K30IvA+sJb0lOq8wS4VzrTb/Cx2YDuJhP3WhlJLjSu5mXn8iPZUV+Vl6Vsym7pmu3n+0Z9Sbz5gZtWJsAL0qEOS14lqyuYfLqOd9/J+/mq489W11faizisxptN4HoCGwe3wWR4BF6GNYjMurARbApF5VXnTeWau/GL8ZO96hz4PU2WRSxH8Xvvm2tmduOXAtqTkonPTD96/Z2ZJ5xcemJR6u4a5OHm8B0cSyA38uOb4Xb4A9ZMh3b7xla/VbfjPFedke728lD9V92P59v8YOVRaP/Pd/z7vizIlWQq7v+pjXVzI4nQtTBW/WywDRc35CEXwn3pv+97qc+qNz7X' ...
'R/XU+cZw2dqrADsT+xNLyKdUeyEd9JD0zQVZ/Inq7OP1T+3+VUToepgAJcRlO1iXgG8iwAlwB/wOw4nIdemq81nUP9TO6mFcd1Tmym+1O7KVxzqJOqv6oTlB1xagH7PVhbu5cQY8AVsR4CPpqvMkJCvSjS5HImX1pFD7uCZh7pAOsrpmwj7OzBNuIXqhocpO7TsCGMsPb4E7oT0P6wQXp0MZy+7NSOgE6dw1rdxUPxX/mYl6oDxUmoana67d/zaZ9Z58P1ivtGp9VD3Mts9vdZ6brBtbEsAzUIGNWbo81HGfS3CdtScesTpfUmA7eHuTKy//wXnCyVW/s5X3joT5EDffyk3bqEzKg12YaeW/oaVve6sTqg9Kd2UNjzfuJr0J+8L+8v1Lqpar18tds1CT8r4+N1YQ0NKSc7gnHdqR6xkqX8nBeibnJSYXE2pA3nflh5ekg6xdnJD36syTySXjG3Dzw3AXN1bKz4G70iHtM6wuqG2mviHlgcbwVEekB5Q3iuedBfg5unZoSah7Xn7VSV8u+92bf2fBKdJF0Ji62rQ8U6/8VWWpMZrkPBDJwBIFyusu6SBPXn6D84TzT+R1Q278nBv2ILBp0KQ8lJvKUv0cKkelV2UsX1Lx0PqB5QrYhz2fr3Q1/27kRy/B/gTcG6bAjHQoY3G3vcpXUnlr/YGPe6sedrZ7vR7WhH80kJuGqyzTmfpQmcU/qqlyOYXwL4W58gEIsHl5RqfJh+htZeXxUn5pfkGzGhgf/YILS6ZDvVB64/7t6qQvWzlPJpCH4XH4WDqxPNNXfGs6M1azh5W/6ub+luZC9eJ4wt6oNNQ11f+4/Kpjx5NldyvhfsaN/Qjoi3SwQV6OSut487W1Z8rnrvfytHtzzf9cWLtjUfief8WKC5wFSxL40rA1bAt9oB98CQ2I4FqwMTwET8Pq5Zm66u0Y/5x89T5U7zv1ftN0NCbn9+aa3+t10/F61Lz839l35hfiUE4gJ8BQ2QIC' ...
'6QgnwFfQkIevA/3T2fN2a8vTOD8ltz6W6mOoS1v+K+/VF6v+afVL9yvQTn5eGuqm96+PzhNOdfT30vKXYQVu3glOhqd4wLfpIBcNTT4c92+fsM/xWNBDJj+LY97Bbzy/LoEuByfC+XAdrEzgu8Fp8DX8CsvIf4MB8FM6U0eWjurJVYm6ovJXWXh96W155HtBaPxOe4Rof5BrE/mpeiY5kE+5rtW1HwuoFyq3L0pD3+3nBdSLfPn5Ow+px4+Wh5PhAhgD80szdT+Z14qTl4PWq2s+seYSjy4N/bK1UX9X4aa94ExYn4A3g0Eql3TVfu1frex9f/C4Xrgf7/WhEL/vG6tn+qvt/uc/SEt91TUYDJfADfAVtOahI9IhU12vNU6UpcprvSi/4jJ33/l6K/P1rW3yZwH+WVxud3NxJjxfVrVPNi7P2tqXaUl+tCKMhPEwhR8+Cq9AcXnI16UtT5WfcVyVn57nym/5vnH/c1EB7QZdu9TK7a91CHnCWZjf9DVf7pjO1Af/q+n2ZDNuvhXu58bHYY50Xzrk88hE/q5nea98j9fz7Vig3I1Oh7zz9A3OE84/8evbcONUbngCXoMb0yG9cZnfav5pnP7R6ZrrZ7qHmx5RPSSg+9OZ/kfZ4Z3SmfzXe++HqKn0P8mND3DDk/A63Ju2uEQyoXg9kcinewr0ezYuDXnv/XXVCUd5t6S1U24sQG/F+fE0NzwrH6I8kzd6htaHKY+WLmC+QFzmjfjxdHg0HfJCNkvtZgV6r1FT7Z9nuOktvmxCQDOtLJ81P0lxUJpV9orTjAL9luXLQ71dprzm4v8sN32rukdAK5eH+qn0KC16ntInu6y2a9MC9LPi/2w6tHdnFqivlk+H/NZfweNjXGiaDnmgcKvMb8sT7qLUw5e5YRYBtLB5NbelQ11Unnt+Vzf+Xn5v8mWr8qDn9Bw9s2WB5bRBOrRbm9aQ3H/DDZsQwBrlIb4KX3GWjVX7evUC4qvPbdMh/E0L' ...
'1Jvfloa4enuxkHL5jQubp0OYip/q2WYFyv8W6RBuqoBw9LldOsRtiwLlcOd0CEt/hcRnd9PTOxeYP5PSwV7tXmD+TE2HsO4vMD4PpoO+nlpgfB5Lh7AeLTA+T5r+eazA+DyXDmE9W2A4s9MhrFnphbdXmqUysuXXB6fCvrvaQ0d9ptKpClPjiuqvU1/MPulwPpX/9g17r3M4dZ5dN3gnHfa00vyTBW2YdFiPq/VrOidY58lprrv63daw9bmaK7mK6a1NF5L+4kS84/aXfq/N7vz3xVl+XzXdpQva+vq8JhwTLvc6Rs5A6tA+Cz4fflyfAX37pfoM6K9P/Y7o3vcw+/nf4rvEQp5XYdfnV2Z+n29/2x2ypLddccZOmPpakAbdr/F2teXrW1iV9gz1c8VzRXz9s9ZC+7lMWhPSJBX27NN+JFoDtxI0TYXzZptB81RYc75KKuy9u1oqc3bl6rCG5eNasDasA1cTuWvgWrgORsMYuB5ugBvhJhgL42A83AwT4DkSMQtmw/OwGglqCe1hW+gA28GVcBWMgqsrM/Xkfymf1oX1UsHea73KBrAhbJQKa1c2hk1Sob5pPv1msDlsAVvCVrB1KuiPbaA9bAsdYDvYHjpanUrO2zCz81e9q5uqWu/0eXjK/77a2t60Cy+dw2u37uF1nr32vTC8vn9FeN3h6vA6cHy7VJW/ZHjzZtirXa9j1xvY6zL2+tUMpWPOshl5T+oFnZETy18h+vWEVKaMa2q+yFVwbSqc9/NCUaYuqY6pbnkdqnIeYlHu5+Zat1oT4z3/BK/LXoe97nqd9brqdTSum/tAZ+gK+6fCfOWz4RwYChfAxXAprKU1pBVV96KL37vcp6M817VYD5RanMvstWmqqs6I09XMwned4HtJuJ6om8r0H8fvY12QjsIutTDj+MTvpSO2qKh+f3VxHm6AW/jhbXC71v4SaCd4piLor1hvx3oq319141mWh4NToc10KPSEKwjkStip4u/6' ...
'3XVrw0WIZ7c88VyUdti+cC7sWBHqrOqo6qLqrupqp4rC2k+aK6xyOsHzNY/cL47z8Top7bAL7Ap7wJ7wHLwMb8G78Al8BvPhT8W3KJxNq/24dN6Izqc4FdamTHeH/uWZ+u/y4DIRy7LS6HK1gyEdsn30vcc1tunxffF76eGrold/n/ycfJUOcqo7zpJPTmNUB+UPyAeQ3W+XCvb9AOgOPRSv8qB7pXelc6VvpWulZ6VPu6WCLEmOFvWvtseP4j0O5cvIf5HPciAcAufBqPJgV2RTZE9kS2RHZENkK6QnJI/SDQvLp6GWT9Wdl/xPZUXnEH0Dv+hZReHMZZ3jqXPDTi7KnImsMxS2rwy6Ja7/isv5xkUJpH/kG0jGPolek/LlMinfubbr6U6wG+wFL8CHul4UzjvclAQdAIPLg/6Q7nC9IX0hHVGZ0AeL+vdvzTPfORX6s/YGNQYvhEvgMoVfFM5nbEu8D4TTy4OulJ6UjlR9juu414m4PRLnn2Q69nmy5WN1x9GS/qijfRK1V9WkonAem85VeyBPnU2e2x37q9U5h6K2bJbOBDsCToUzYVgqnJl+L9wP0+ChVDhDfSPi0bko7Nl2SlE4E2AdzSuDAbAVidkZTqr4+/kC0le5fETpOj9/wGU41n9+BoH0nfRfl4jzo9+2TryP73OZi22T/Ejdv1NF4eO5P6TCPDLptPp+U6r6flXs76nPpU8qnKsV50v8V9v26PBU8Et/SoW9/W8l/ybCHbALDzsbOlYG2Vd85dvUSci86sYVVk96Wpo832K/2+vQ9pWFj79MLgrnlHl9jeVwXknucDfPEq7Gdv/tduPipBecDGekgi4dASNT4azJ5kXh3HedS74HHFQUzi0/rSjsRaZzv/6AOsXhXAbtQa89ZtVXp7XE2ndNa4K17/Z+xWHvWe13qf23ji4OZzj0Kw776Gl/tnPgXLioOKxP0poj7cek8110FrjWReg8Gp1Bpz1xdVaX5jHr7D7t' ...
'naVz5zQfUmuWte5Ycx80pqV1np0qq55nINvleqgslWkPu9xJBuM2qZOtnevtu7jdHMt2OvquNHqWf47v82f6c4dFzxiW+M6/TyLZk853lEa30/F98T3x9dj2PWD2MGkT489uNx+Irk2Krueyq8nPalv4vdem/v77bGG7Xzcz9c/XYy2KT3cWXA6j4LpUOBdR+8pvRoEcBGeUB5sa+0buC8V2c1H+Cll3rbNQhkXhVKfd/E/9wX/CkXAcDIEr4OpUsE06b/1g4t6tOIwJnFwc9jb3/am1jkx7YWtfKZ2xoPMINic/D1a+w+YVwbeR3ZIO8z7qBX3PRUHv7Gs6p18eHdPZdEncJy57KP0om5ysBwrb9dnRpsNyhd3F9FNcZzYrwB9xHaJzQ3QWmNfJVVKhr21BuGW5w90zW7hli98W/V/hKDgJToOnYRa8Aq/B2/BeKpwFrX56nbWq8410FkgzWB3WLgr7h2wOu0KXorB3ss411ZmbZcXhnPtlYfnisI/8BsVhT2jtLah9BbUXm9bPd4FecCT0Lw5nWGgv3luLw/luOp9I68c7lYRzmXRmks6X0Tkx2vdDe3dob0Ptv6oz5DTXXvvAaS9Wnd2k9UOa76M9Ul8rDXNaNdf4bCraOTAUhsFFMAI+QBl/CB/DOjis68L6MACOh4FwMhW2W2XVPu1ctje2u3Hfddw/GrcXYps+0t6PjMIdbtdGWBjevhxm4Y2w8IdFzx5uvx8RhTHcwh1p12P8+rDoXid5T9yHF7cLrrfxw/E2njjWxg9vtPFEjSOqLaXxQukxJw47fubIxPsRWb6Pw4mvy1ZPM/ut18lmvydH10ba5xGJz8NTGf/9qlTmt9PMJ5hm9n5yws+YFvkD8Xd+b+xX6N64LfNP3+9i7Z6aWBd3SiqciaXz3+V3e1sr/qtuv0ausYSLi8N567fBnaTnLrinvGoZxunN9Vdd/0T3n2PtRw/nv3x+Xm8YBI2LwvnWOiOmBawhnw5a' ...
'F4XzjleCtsVhn+m9YZ/isK+19hzVHgt3Fod9rbXP9N3k67kk7iMUxHrouBPqBZ9IdqJRZAeSNqDM9PwGkW7f2XR6/4Qulx5X+Z5tenYd06uyR6p3sjdNzNY0TzynjtmSja3ttofZj2OsbebP8baY6pD0u3T5uqa7qzsOlqs/TlwJ18AYuKgonFH6IDxcVNWPdJlyn6hFKuMPtbDXuF9gZp761yRLPNWf92/4DpptcztMVBpLwjq/SWTcFJgK5xPBC+ESuByuhuvhM8rhc/gSNqQsNoKNZUvhFDgVziWhrSqDH+7zOoYYsU+dy+ZU8btzvFf+yifvF4Xt4/yxjsn1+0Wxa+fYnJjq6slcbb3BcCpvLi8Oe6Nov5N7KoIfd3KiPXKOPyzLX030B84gnQ/DE4n8ST5ncJ563CjLc3avJT16eiqcZ63z1XRW2unFYR+Qe4nzZLgPHoDziNgFMBwuhU+or19Aa+pnGzgRBsG9FaG/Wjp4H9Ovx1rbULo0lgnp1VgupGM/Mz27oelayYH6J1XG0ulqb6rd6eV9TyLMpN/6scnX+iZbA02u7qmofnnHem4GXz4CQysyeu7kiozOOtfH1UtyP6d1lufo7PrF3R6qCY6Gm+EpeBZegjnwJrwDH8On8Dl8Cd/Cr/AHlJMhFbB1UTh7qxccAwNgEAwpCufY/gS/SM9TH0qhUXE407Z5cTg/sDVsAS/DK7BWSdinXXt06Zxz7Q+j8wR1LlzPkrB3u/Yb0H6wN5ZkzjHINT8ntlm5xusbp6q2beI8apzKtFH0nfv53o7xV33f2xie5TfDUpk2jr8OMtw3kj2WXb4y8T621/46JvFd78R98XuFLduu97LzHm62a25Xroyu+33Zrvn9tT0OPCAV5iGvQgBrwrqwZHE4q0lnul4BT5ZkbH3sW9Y3f9J9SNn/Rf1TulRP881/TqZLEa4Ne/BPOB6esTJ5FV5PhX0J3odVuWEtOAJ6F4V+yoFFwe7pLBTF' ...
'vwJWh02Lw7m3Oj/v5uJwXoPOptU5iafB/ej1i8mI+ejxTSjk0+DZiqBbcukV+f6t8uiNn0xfrGw6Qn2YF5jta2N64TDTBbKDsn2yd20iO6f6kqufyOtQ3P+THIOpa31AbaL6Jd/Fx0s0PqJxEdlg2V35iBubT/hMDfRD3qm8Kwl1XvVavl8/q4/zinKHm+v8x3/TrtwKX8DX8DP8rngQh3pF4fz4m+FnWIZMaKY8LQ7nrfUsDuc16iwr7bPWoSSc1ag98bVO6x7oQT5/ChuQzyfVC7o/1xwv2XjX3/Fcr3hewcDU38eZTjc05hrPM9c12ULZxI8T7+Wn6Xv5G+536DX23WTf4u/06vpTPt0n5rOdWK9m+kUmpMLZk5Mqgp2XvRya8LGrW0/dp+5LnM+rCD5oHHYh/Rpd6oT88HCqc/5EbetXzQ36Dn5LhQt1ZQNhPThazyfjGhaHM6RbFYdzBXUOyHj5xcXhrCz5nTrHXue+63zJaaT5MhI1uSK3/Lje/tn0dCxDm0Z6WvKzQUKGXFerzZPLn1vXbILGoGVffQy6ndlateHUB6M+btkC9XFrzFjjxGqLqP0xqaLm5rXfkgpn/PwE19bP1GnpRtVN14vPlYR6s0A/5rHXa2V5rsbBFrcv/k84ESbBVFiNhGwI+0A3eK0o2AedqT2pOOzVPaU4nB+jva+LCUB7XeqMOJ3ZthI0LQl7Xw4rCfseaU+qP01Zao9s7SdyMVxSFvZk017+Oi9TZ11oXa7W6HYlc0ejC76CTdFfg+GayuCH+HhDcm6Tjx/49Qb2Od6H1s988P4T/12yPyU576ltdK1N4ns9b1RCt8tnkS2401jVbJXj18+IbJWuDzGblbwWf/68OENs54YkPvv7+H7VaenY2L+6srL6+4gszM++DZ6HN+ADWKI4nPWu/WbOrwi2XT6l/En5ku4nyjafl6f/xv9qoh9nGnkwHWbWq+oLJJ/zX+nHmQwPwIswFz6CDfiiDexb' ...
'FM6vPhaWKg7n2OosikeLw57A2m9P+zqeDreS1hmk89rKzDxD+fjy7+elgu2JdYHboRXN7kyO7E5Ds0fyp5SfsjmuU+LyV798PH9RbQWvE34u1ZYJOyY9MN3kvzb6ryemwr5s75SEc0j8bIX964T6e19Cl91mtjW2FTFdzW7ckcdurJ4lnoP/B+zG9XATjIPp8DBsXBTq+oFwFVxTFMaCPpCugmnF4bwkP/fhe/ixOOzlr3NFdX6f9gvSGWQ6q0Vn5ek85VPLwrnm2lNV+3ZrX4XDqAvHwkPUh0fgcViTerEBjK78+77jS6WqzilL6vU2qYwNaBjd6zYitiENot/Gc9A8TL1eYf2nsR5ZcL5ucZAJ2VrnFkM218n2vWyvvrvHfL34s7+XPyPOKq56n7/69+4TxnZV96xWWbt24Hv9Rj6gfM7icMaszp/T/vnaH1++b8p8Xvdv5V+4P7Gwv+r6h8lx2P7ky9PkySx4qd7f8yrbcxvkkXNfsxc/d96/0J7IxY0wFsaDFrM+Aj9CCV82hE1hTzhYdRFOLwpn2a5bHM7DfKQ4nNErZdAKVi8JezF0g75wHHn1IPn0MDwKT8DqlZk1xjekMnPZ1eZRe0dtnViHxHbNx28nmQ2T/ljWfE3ZM7dxx5oti/WCbGI2fRXXxXjebNxn5XV0mumtuK6qv8rnuem5MxPPbVVZc+0V7ZmvvcS1T7L2QEjaKdkb7TviVLc+Li57cjc8BpsRh11gPzgOXoKv4QnS8iTMh6+gnmwF7AmHwBDVw9JwNozOfj4OrisLe2jozMvraOOtRXmsDRvCljC5MmMP4vlLvoahdSpjA+L2QetU1XVO/tts6x7kO0jvqw7K/2pp+wDI15ho1x35an5d9/pv4tfYb/vKuLs4g19Tm/Zu0+dCtvHayurvd5ZNl0+BQ4vC2aMau9K5o/JJ5Xd+b3Zd9jzbXyHzZw+oE/K1kHB0/5S6wff1cHRTrnAqs4QzO1U93XsPPA5t' ...
'+bCFyhS6Qo+icJ6xzu1YWjoFzoDH6oU1QI+mgm8fy4j08yMmF2p/u36W3nWZki6P5yceavLk5eZ97o/W0ryQu7j5UXgMHofnedaL8HpJkPHYFsXynFyrFfvW/7V1WycR9hkwtCicabpHSdinvT9cVxL2d54JRURqW1iHCBWlw5k/Oq9E+6lq/5kx1Mf71Canwm1VWXUdpdJ0fuKz43qscQLXY6NsvkdL258ktumy47Htjm36d0bS1vt12XnJkWz7WrU8v1/h7sUPhxWFsr8UlioJ58ceqH6i+sGXkd8S+zL1zDZIb8gOLMpfIXrlsPrB9/FwanMd2H3wIGzJh71hmZJw9rjOObiNzH6SB1xSP+gc9RW0NX1TbHVRbS21paRjVI5TLJ+ll/ay/JVeVx6rbsqPU/qqm658eiLmQn54CVwO98IUmAqzic9L8CqMqV+1LsQyGMuf6kWLVGa8PpdO8X7e6ozLLi6/ybmNCO1PPE6As+F5+Az248teJeG86ZNKwtkOo0vC2jntRb5baThnVWek9oPTSsN59aNKw36+OkNcZzLMLA17q2vv4eJ0OIdQ+3NrT+Se9TNzJUotPvqsfk8fM5O+qpuqqrd8foTyekQq0/bS74dHYcXzt2Pd1sNs5n72/q4I2VHpYf8sW6pX2VO3r/rN62aL7jK7lPz8vL13exXbZx9jc3moyfltT8D+ReFMr8dLwh7yO5QGv0G+QmxTts3hY+lvwbhFnnjVxLkBT8IBvLkdziPyOxPgPjCkNOwNP1nxLg37P6qdqb5J1VfVU/nru0X17q6ornkeaH6l1kwp/VrzoPUNWtfge/36funVOV9xUfVRkulFYV7qQ/A0PAO3UBZPwzPwCrxWEvaj6wL3U/kPr19Vr7nujsu4n8loUodnW7veL/X3vkdv/8mH6Gn1Uu2BXPmyRZZ8UZ1a3Prs32YrMmAb2BZugN+gnDq3HKwCG8HWsFNxOJO4MxwOveE4uBCuLg7nqOks' ...
'9U+LwxlcbaEjnA8jYBSMgdthdzK+c2k4p1rnXOusap2nMRjOLg17yl8Kl5WGveXvLA3niul8KZ1zqnN6daZB67JwNucm0L4snGf9blnYxzedDue5az/i66kP8+Ad09feX6n3hazZkS6Odb1+H/e/NrZn+DobDyNep5O8Xho9Z3jiPvk6Iu5v9X7Yvc0P0jPVRpTvI7aM5G3vyJ+Yav5F7GPE76dk+V5hyb7G1z4rzuB+mIfl/soU8188XF3Td/fa9dnRZ79f97qdcZ0QP+uv70qCP6R2/5j6NTPPQ2f56EwInVXoPoPsffxX6DyP17jhzeJM2cTh/pfXnbTjX3voADfBbqShKxwFx8P5cAmMhon6rjScC6vzP66E0TAF7ofHSsOe6G+UhrM8dV5uJxhR/+96aadI9xxnvl6se/YxXTLEdMdVpjfuMd3xiOkO2UzXF7JNW0fP0fxarUnUekStRdQ6RNn1eG2S1h1q7b7WGGrtvtYX3mu2/mGz93PM5vtzDq9ffX/kn9jmZ4vCOQM6V2leSTgnXedJ62zeH+DHkrB39IHp4Lt4PY91dGzLVf/l08Q2NznW5+g773/VGb+50tkhSzrblS5+O/hfY3syaDzMgbelZ4vC/pI/QrH8cGgK68FmcD88WBzOEdZZvzpLvHlJOBd2I2hfEs6Z6wED4Gw4Dy6ES+AquBNKKYtlS8PZgFvArnAonFoazoTRvus656yUglsK9oDjy8K5vJPg4bJw3sM7ZeGMG+01r/PBh8BN8CZ8rzYURnND2BP2hSupHNfCBLgTnoY3YUmtkagbbJxsabxvzzKp3PPUtdeO9ozwtaAH2bXYfsf5rfHGBvYa22+fp6JxyImpjH32MPxV81I0Dql4er+2Pq9YVNVOq70gkumQLy2fWf60/Gb3rf3V/Wl/9bZHfM/T5pfLP5+eeO/3+H3+Ofbnk769fLln7FVke558fff5X4ne+z3SH8lnenifRnY8Tpte4/2R1orW' ...
'uvo6o+Tn6o43JdufmhupM6F0hmmLitC2k88qX3Jelj60mph/8y4PnkodP6J+KFdvMyWf067kn6+r+bf8gtpkO/51hAnwOrwDX8A38Cukyb/G0AI2hK2Kw7nqB0EfOAlGwBi4HdaRHSwJ5xXrHMcj4ETYmwzsDkeWBhum8/2Gl4Zzy26CqTC9NJzpovNCdP6jzpvX2Uk/wi5k+n5l4VxenX37Ceisp1Uqgs/0T3V60reK/Z1cel36uqvp7F6mt2PfS77KXearzDR9Psd0+mfmg0mnJ/W1+gg7WBo039znRWp+i8YptSbJ1yNpLZKvQ1KbcX9rL56Q8A21NknrknxNktYjaS3SHtY21P5IvreDbM/V1h5M+o+vmQ/5hfmRnSwNPmfmAxtjaFFR/X0I/4kfJu4sCudcvg3vwUcwH74tCWdE6kyKdtABeqUzeue8yB67LyddFPtz8uHy+WPuiyXHxZXvudLdKku6tU5kcftB+XiRyL4vu0I8f1bauDiyJJzVqPMFdU6dzmDTWWLNSsM5UTr/uHlZODtuJBxNhpwPw9Lh7CSd26MzFnT+6HtwPPJ7stb2kkn3wbewF/r5XfTzB7A1GdkBdoU9oQscWRFsumx77HvIt5AP4XOyfH6VfAsfS4/9BoURz7dtbWH6GLv8ffnyevX3Qu0n4dd8LN9f/f5seDvBX3VN7YcvS6rep3CT9+qa3+t2+w5bE+yv3k7XnociGffamn81lh80k9wRh22hGxyu9b6UZa/6oS27Qha/1O3ywv4KGte3fPBw8p07sWqWcLSWYHHb6CQ78O9l+BD+hHrEcQVoCZtAe+guO0Fd2aIknPOuM9d1DvcgvSeRfWBAaTgvdSxMKw1nSr1dGs4u0plDOg/yxHQ4p2VLyqsjdIej4D3KbTcy8JCK4EO4vsjnM+TzDWK/QD6B90vK/rxi9mcX0ynSIRr719wljf9r/pL6H7VPl3SE/BnN8dEc0Vx9rgcl+lJ9TEvjWb73' ...
'kfpNtefRDeafPJnwS+SPaIz90Sx1XzpsV9NZ1ZW7hdnBcUWhP+sb4rxqOpzHtDVsC93TQS7dVko+Y3vZwOycj1fmsmvNinLHO9c5woXYHQWoM683hfal4azey9J27iG8nw7n6rxAZHaopA0Ee8D+lVXn5Ur+2ybeu65fxdbVy74onbIx35oP4X6E6GX+Q3xdZ7Pod9p3sENFZv/BeXnKN1f/08L0aswt/HgQb0bCjbBEaTjfc83ScJbnLMkO9e788uDLx3652+vVzNeWf+2295/8LdDDeepDrnPXa0Lnaf76lZLdknA27LrQrTSc/30xvADvwA/yxzVWpX4R0ncR7E5Ed6wM7ZXzTS+mzHdxXXie6UDvg/F2huYWaW7krlbfvAykVz3/Ndatce4LrRzeNv3p9dbLRfqyUwH7SMWyfytfPgeHpUPdkC5YNZJpl1+tfcv1nPWzPEcPX9y+Z6F0IkFvwLvQg7L6U3lQGs7L3kb1piycC38ujE+HM8h0brrOYJ5OOT2kNVbwAsyDL2BpMmxNGAmjYDzcDg/CI/AivAIl+DSrwNfwjR24VAptYTPYAXbWXiRwBgyHS/WZwjlCe/NUhjKM16FJp7nu0rUFujqV6ftxnafvtzQb7X03Hc1e++cG0b0+91RhLGXh+XUPx3+/sM+aCyY7ov3mdjC7JOSHyD75Z72XXxFf6272Ste878nD98/J58bP39K+i+Pj+wj5q+8l5K++n5C/yo/Zw2xJbc43q1T/AmynNjqBdISbYTZ8AKtWBH+upflxLc0OjjX/TL7Ze/9gvlkh42jvkS9fRXldJdw8fnSLbOH+h/zoufx7ryjMZV8bdoBxsAv1r2FpOCN7JxgIJ8ItpeF85xfhY3iehH8NM8mTR+AT+AGuIPHXwCx4R+1ZKkodZHtz2B3OhCtgNTKse2Wmv00+/Armu7uNk85awdrU3c3Wyc6pz2y62bsnrR/MdZbrKtdRD5pe+tr0UFvTP6eb3tFY' ...
'tuyi68q4bsrHULtBfobX0+OtzTA+UWddf/qeVR4P35/MxxukD0tND+5s+k+6T3W+Ww2ua5jFDXsTyH5wdUWwle4znF6RsY/C91WqTrtwcdu5JB8RwS/hTOJ2r+SNiytCi9JwPvofsDGR3waGwzQYpHqsPjAoo8wehznwB2xH4sfAZPgEPoeOlOF3UEG5bQF7w1lwtfbDIuMOpRxPgbOj/VuTa6ljXzwev/F1cmqvyxbpN0Osb+Mie437W3Rf21TGz0u++v6ner7OTHzOfCb5kj0i/Lreez3x7+Rf+fd6f4eFf0f0rORzx5dnznP0Mx0nRH7oEUZNrpvYkZu25+b3FXduvCYd/KBtzC+WzyO/ONtfIf0rRXVCuj2c/wv9Kzvx72OYD3cRv/ugDDlqBgdBHxgMO5KYj+Bn2JLE7ABHwOlkQF3y5EF4FJ6EX6CcTLhK88XhBvgAfoTvkacGyM+WmpMHQ2A0DCMDX6wIbS719WhcZlxCtmMbtmlko1zON7A+HI2VuJ143GzWH5HNGmN265M8dkvyLduluua6RmM+2rNBezRoX4a4n8nr4w9RfHqYzpGucfv5hNlPxcfHqq93G1ont77RGv8XKmqmPbUXP94X9k9X9QGS/SHV8XsWt11wXiFi38IDxOk7aMTF3eE32IqInwynwES4HeqTgDbQDnZTucEd0FdtWrgR5sJ38BNsQPl1hqfIjLmwhPaGhdFk1MtwAjrv0mh9XLx2Ol4fl5yTmpyP5/dJ/2cb63fbn3wdavXXz8+VnzDL7KUjH9Cvn2g+oPt/+j6uG/4b3Zt8nq7lGl+XT/Kc+YCn1NC+0m/y5cvywSqCf/u8+T7xX3X34/o3de+r/PsOppKomfATlJMBTeTHwC9EcAsi1hF2hs7yZUjQGNlmeA0+UgLJ58dUF6E+iRsNN8GvMI6EP1wR+tA1zi397jIhPd/IdL10u9f/LU0GVO9Pt7p/X1T/HzS9Kj1/VaTfVfflE7jsaS6R' ...
'9ivQHgUaU9P+BJpL9GP0rB3sWRo3kx3XuJnK9j3r+3SbUm625EazI3rWjBrSh7PUTieACyqCjpCtkz3y+eDuN48uyf2cTbI8R2vBFrcerE12JrGPUbZfQB0udIfj4EzpWTLjd6hLRtSDJrBCWTirozccI90KJ8MpcCFcBKPkz8FEuB2mwgNwFBl/JtwAU9PhXPpvoTV1Yx84UfWEgnhDbUCo1J7gsAf8AMtgQ7eCA+BsuBHaU4j7qi8KPoc10E/rQevKMB877l+P1xH6eGu8J4br6oGpqvtgxPja5+Tvc50jF9vpXO+1V5Lvl+R7JokFtt3iNKsiM/YhH28n8/Wc2M9L2kX5e7pHMiF/zz/7935/ruv7W1z3Sld9n21OVnKv7Fy+osZ797fw5DPquXr+agW0q5NtjE/UR0Ac2kPP8uAjy891u5/8q+4+NYvb/18Yb/HvU3iIuD4FX8MvUEFdWQGKSUgJLAkNoBnsBPtCV40Zqo0AZ8ClcBlcD/fAvfAgPAQDybiL4HaNQ8DH8CcsRV5vD0fC0+rPJDO7kbnrUNYbVwYbqv4t2U/XRT+ZPmqSQw9tYXpoZ9ND2XTQouof9Y35HBzZYNnefSNdIl9FdUlzarX/gvZe0BwT7b2gubW+n5v269GebiuZvd/d7L32YdD+PfFeb9qXQXv5xHu+aexQ808090RzTt63Pv64Dss/uMni5/s41PS5oi+QppdhjnwYntcSjqlT1TaMMd9Fvko836hhecD3fWqWx96ulyVeX/2H2h/VYRSJuRbGwDlcuAguh2NJ6Bi4A5YnoX3gangO5sBb8DF8CT/JvpJpD8BJ5OU3ZNae6NGj4DQYDk+hQ5+DF+E1eAveh8/hZ6hXn/YtbAx7wLayH9ALLoT1qTe7QRcYD3cl9ouK2y9lqcxc59ieynfw16XsVd/7fCf5Y47vBaU9hOL9oOL9hHJdPyCyg0Mjn669jYfLN9azsyG/0JEv7qjdJR/mGXt91l49' ...
'vvF8pfrmhwv5IVuZ/xG/X8b8khsT72XnPEz5pnp2exuHV7x9n6nReeS3PIucyD7mG7f5nptXIc3b8OPDYCjcQsBTKkJ7RW2T2O9SG+OCRPsr+VdT+0rNJ19+g0rq5aUVVfMxWxz+r9rlq/l3HVwPP8DDxPkZ+BaWoHxawrkwHK6ASSRyWRLXGFaG/WUzYAzMhc/hNziBjHoCtqNce8EFcBAZdS75/Ax5PBtehu+hmDJYGrqr3Qf3QRvq5KaVVfevm29tXPcf3HfQ2hGtG9FcS+k29yWWNx/C9Vy8n6nrNp//o3mv8gtOS+i1WJftZ3pLfbfSXfIdYl37vfk3mv/p615U/2MdrDX87uOsaP6N9ta71nTwx6Z7NdauuTux7GhvjdMS+6Fli5/kS/vvbVJD8yY+5abPYM3yjB8nfyq2t/8/2tk5xH+u+r9I2AFwCAxSmx8ugRnwEnwCm5LgbeFg2ETtKngbPpevQgatAcfBTHgBiinnxtBCe9BoDTn0g4HwJ5RQ5h1hJ7gIRsAk6sDTcBqZvxllvwXsDl2hJ/SFGfBkZca2lqYWvq7Y14RqDoX7Yu5LeztL46LxPAndp/B1b2x3/XfJV/l2It4fR3Z124rMHAm9as8ur4PyDWM/8WX7HF/ze9WGSLYT42fH8bnV3k+M2goiOS/C50H4HGK1JzY2vbCt2dfdjPFGbdjZX/l3LjcOhfHwBDwJ55WHNpa3m66P2kknZWl7xn+FjG+dUTfkl4fzvzzv4Vni8jq8BX/AXuq/UD82XAH3waPwOsyHliSgFZwPw+AWeFo+ntqFav+rP0L+jtosMA8GkF/lyO9ucDk8C8/DK5CmXm1TGeyy65tvTee4vpGuuTuhb9xGDzD7rDazt5U119V1T6xz+plu6Wg6JbaDstPSKfINfK246p32TtB+CYNLw/4I8g+0L4LvidDM/IRc9TOOh4+B9Df9tpPptdhfkK+wVQHzjXK1N2Oe4EdPwlPwOTqkEw/Z' ...
'BfaAgzUeWfF3vyn2feTnnFbx9/2N4nExtU3/Op+qNHc6tskmZ6WL3/b9F3iH+jedNyXkRyNoDZsrL8mkpWFPlQUMhJtgCjyqdha8CauT6WfDWHgLfoD1qIt7yQ+UrwOfwe+wFIWxOnSAW+FumAGPwfMwBz6GIipePWgOa8L2sD+Mgz+gmDpcH7aHHWEvuBAugVGaa0QF6AmDYXOdQwvHwklwFlwHN8CL6hOqzL0O2dcba/2m7Pbhqb+v/RHZ1hTH/l7sv8d9qn5PA7tfdl+fvd2ua23smuKosEYlwsv1XvcqHPcF3P77nBS93mfyNaoyyF9Li8+n0au/1/dqpySv+2u23+bqV47j6de3s7zpZfnj6dnSrnW3a/q92j+Lcl6j2uzKh+7WFtrd6GncZ+32GUZt+BVLkg+HcuPNakcRQB+Yiv4dXhHahgdbu8/9WfmfFy1C+31mHn9gjSzxHP4f8gfy8QbxfBve05g3+fMQlJGYxrAhbAld4BgYCtfCA/AEvAnfwK0keBa8DR+Rp9/Bz5Amc56Ft+F9zX+B46lLd0MavbEk7Ar7wki4Dl6AxpTJMZoPQx0ZU5nxId6xMeJs+jPp49yRsOmXRTrUdeTHpidnmD58zvRhP+sz/MN8nO3Nz7kw8nXk4/Q0fSf95v6W1qGrDmp/vOQ+ENqvSXvlaX+mUVn8MNVZ9Wu+FcXxe4ujj+/NszG+AaafXTe7XnadLF9M/RNaR7ml7WtfW+uT3iCtc+FNWJa4Lg9Nla88f1RFVd8k9kskl4MrsveDiy6RvzEvj/z9Xzg/ZzbxvZY3P8PKJGYVErEGrKk2IAyBK+AL+AP+tIZuQ2gJreAYmA4nkHe/wbYaL4Kp8BF8CdtRZ3aVvad+7AlXwQ2Uw3hop7nx0BX6wLUaI6benAxD4BL4rDKzB2O8PjfelzG21/H1eM9Z2WzZbvmqF5p9Vnv8c7PHn5sN9u8d+bIHR/f5Wlz1bzcsz9hbzfu5ujK0hdQG' ...
'0v2Ot3eeTVz39o/uj9tA/r33bXs8/P2Z9jqkPDMfdEJ51XW68XPki8tnOtx8pZPMN6rpfSAP4YatiMchMAIGEci0iuBfxj7jidY+yPVXSLu6p5XXX+GU/P+5/8ZLxUGHvQ/Xk6ZH4VcoJ8FNoDm0ga3hYOgPF8GN8DTMg+9hPTJlfZgPpWRkGSwHa8M66hemPHeDQ6EfXA4/QRkZXE9jkfCexmPgF401Iv+d4Vp4VWMv1Ne9KJgBcBM8CAdTN6dUBh31htnha81X+DnyF1bO4zPE7XzXa1+YHpM+i/XYG2ZHZFPclnxkOk1+RTfzKz4yvyJtfsRI8x+0V6H02JGmw+TH7mu+xIuRv6O9FHX2uvY68HVj2uNAc+g1T1L9oxp/VN/omITPo71stQ+3xh21F7f2tdU+ib4nt+RuJ5O9PiZ/31ka0qaX5Rd9Y35RrI9fMZ2svRCOsTRIbrX2dXJl4ed4Pov+P6l+8MPka8X7fTYr+nfXAU/k39I8cBm4nngsTdr3V/rhYeL0LdQlItfBTqR9TxgB91dWtS3Js9N8/0bt4eBjn7Jvsgvqj5WvK79Vr/JJlzQ/VD6o/BZH/ks76xc92epQdfPf9fLZxG96RbDToyK9W9196WtLZ71KZD+Am8iju+B3WIUInAA9efjh0ITInkM66hLBn2EieXkk+XYlzIK9ScSJMBYegl0qM7pQenCi6cHmpvdcv6lOyJ+U7pK+0liC9JPq7sMmGz2tXsj2qm68bPpV53BrHzbNd25hulS2UO1C7T19tulD6cDrbe+Kk2wcwnWfwlUZ7VxZffuna0eb3vV5Hd3y2L8Ns4Sjdb2L2zetSZ4h75+Hd+BLWJKELwctYT3YBsapHsFD8BL8CXUop5V1VgBsqzoGp8JF8Dz8CD9BQ+rIcrAirApbQzvoCt2gB/SGc+Bc2QoYD7fCPfAZ/AR1qQtNoQ3sDqeqTUpdGAd3alynMtjaQ8szfUy7Wf9JP+s/ke1d2Dpc' ...
'+bDxWNOC/TQt3OssTLfjfn10jutjEtdzzQvRvmjepyv7rv4o7xfysG619xPt8x3Rd/66m73vZ5/1zHrmV4hno34j+RnZ+pDke2TrT5I/EvctxXYhfi+5lX/yoPUtTams/v5U+fqVsvEYFXocAT0H70E9zeuCprABbAiH8MCbiOPNFcHni/05+W6lCf9N/pl8sJsW0ieV7W9BuvPYjxWzpbsW7Ucu7iUfJhCR55V3lO2L0JgIrgud4Ga1raCc+tMKdoJzYBrMgZ+hGWW/DRwBQ+EO+A6KyLuGMAT2IQOOrwy26yLrt3L9s6TpnFjfSM+sbPpFumVipFuWM13SzXTH+ISuONV8TumIu6N64fsL+L4CWmvpewr4HgId7XkP2POkx1Y0vdXD9NStWZ4n23pcLY8rPUValiDgJaEFbAybQG8CPoo4jK0f5CBb3ZdPIF9A9T/ebz5GdlG+p5+f8b+87upD4nISETySiB0Fr1Luf8KORP5YmASfws7yOWAQXAi/QHvK9Tz4FH6EOuTJSrCR9l+Ce+Ep+B0aaT4PHELZ94KxcAdMhycqM3uDDDTOsT6KIeYXx/0mse3RfU4u2yF/RlxpPp6Pd2xrcx8eqsjMeZDvGPuKd0ThH514nvuPIu5DaWi2W3Y6fu99K/56ovmW4iGzBeOMmlh3NZabViaACRXBH5bfOzaho/9X9O+HRGIWefsSvKb2NZFrA7vDQLgF7oIpsDRlvyHsC2fDr/LByP9toS+cD1PgW9AGSGWwFBSR+NuhR2XQ864HX03owmMjfT8pofMH5dH1Liffmayonegy8V5kV+YkbIue5/sja7277428lz1Psii/sb35ieeZX+jPk32pY3KoeaGH1rL+nUBd+17tLo3jQzc4FA6HI9TfWzfUzaesfmbT1bKbvs9ltv2//MyPJaw+5kpHk2zpKPp3dOttPPhXuICH3g+vSL/Chxpzgh/gR+hLRMeSlt6Uzzi4He7RnsDwPnwKg0jY' ...
'GZTbNHgcXoC5lX/fvyDbWichHSq9Jz9a79W/2dvwPgffJ8d1oY/7yu85KcJtRfJVYcnncRs7NtJ1/tn9m7HGdKMm9xv4iH+TSMNc4jKUZ95fP9g5+XDyxYaYbcr2V0i/8XH1Q9o9nP/l+VgfE5efiGARERsBM+F1eAM+1Rg//AK/wmzqzcvwOrQgcW1hbzgBboN71EaEFcj7zeFguAtKyatl4WjNDVd7Q+UEF5NZA6kT51WG/pwPE3KkfeZ15ov2mte5L9pvXme/uJ88J+Er981jH9Qmlx2QDZD8STeNM7kbZLZAcqc6pb5s7VPi+5Pkkudcdkrx8Dkt2lO2sc051bwVyX/K2gG9rR5pfOsDmweg9elnFyAn2fT0/cjDF9BDOll9qxVBbiaY7pbcyB66HpbOjcc3U3nq90pZ4jH7X9K7SeoQkeWhDpE4CW6Dk4n4eTACLpWPBHfDPfA0PAOfwedQoj4AymcG/AZrU186QH8YBg/AIPkM8AZ8WpnRxfE+Ar5XmuvmeG1p8tx2XZM+Vt9KrjWjHSIdrXHD783uyu44sru65rY3fu+2ObbR8pem5/GZepgNmmY2qCb81FMkD9S1dSqCL3eP+WLxXyF6+VFLk4fzv+DvVhCJpupvIQJLwGC4HO6GR+A0EnA5XAGTYQrMgtkwH76CcurIK/CG+vhI3L3wAGxNXtwJM6ERed26IjOmJ33vcjLCZEW6X+tMtN5T+xlozaf2M9C6E1/7qX0NtP5ztvnLLUz3u97vZfIjna954C6TOk9Ee3lo/w7ty609PB42+XTZzCeXbnfamp3RvAHZGJfXpaxe/Rvn8HxNZe/IA3aAnWBn2A12V7yJy4k8ZBpcUhF0by57Ktsou3if2cLknNakD+x9Ea6X/xfP8/yEOKxKxDbWmCaROhquglPUPod31e8o244OehPegy/gF6hP+leAVWED2Bx2gc7wEHwEn8M38IPaQmTKuuiu82E4fFJZdf+A2Jf2fgfv' ...
'B8+3nvEH+24r+15r3ORrX2r+zSX2Kl9bZbqd6W/pbvlbX5g9lt/lyDb7db2X/elgdid+v7Z97m+26QG7Pj3ywaebD65Xhe0+1vM1pMdP5sZjCPvxiuD7HW0+RfxXXb9hcfjAqxORzaCcSDSEptAPzoIrYTRMhsekn0lQHernXPUtkZBpcCjl8Tpl8DZ8AKuQH5upDQRXqA7AxxrDIxM2ogyuqAxjlW0ive+y4Pr/qsgGaA1+ynS863fp9lhGVjCZkDxIBz1kPrbGPda1+u9yp/ncOttJ+35orw+dlaD5W9rfQ2c8PWryWGo2ZW+zJ/Ln43XJ8VrkE60P8COrF9qr49JanNe3DPFqBMtBE1gRVoKniePA+rn1851mC+O5fDHxfINuefyHpbPJSQ37vUP5dzFcCX+UhHUNs3nQPPgKjiNyv8gWq3+IOD8IX0M5kR0BY+BN+Kiiqo8a73mS3M/KzyZKzlHQGl7ZIfkQ0uGObKHIdi22hY5solA4z1XU3nkQlfxoFIFeDS/CS1Cf8n2QON1fEfwu96tmm08lP0q+0iWLML61wE/No9+aZ4l3g/9Iu/8CyuYyuAaKiWQHWIYItpD/B2fDjXAfvATvw3dwHYkdDa/CHPXlaWyVxJ4Or5Jvb6AT5sGHsCZlvQ0cAGdJD8GzcBkZNbWi6hpozd3Q3LKk7nW96/O355s/PNj84MnmA7sunp1HP0k+pBskI5IN9etnky+tc9H5MTrzTvNade6d1rnEcpetXmksdZDFIZctUBwGWn+f1sjfX1H9852rq1MOJ3594AQYDMPgMpgFpxCv32AZIvEd/CGZR4dPrAxjMfF4jF61JtH1xRVu60oy+xo1TNhJt5V6dT3tPsubpqtkH5+uqLn9gtbgpsf5soJ4tKwItl52XDb84yx9gwvWfeQpDz/bPX5u31r2W5bigetAIx62KpwIY+EpaEA6TiQvL4VXYC517h34CNYlfdtBNzizfkhMKxgJW5PPkyqD' ...
'/Dc138fl32VfbcsTrI7MyuNvnGI+t/qaR0R1Rjp4DdMtmjPu68a8PLT2eriFnUt3eJ1U2Ul3aA32XeZXzM5TP+plKafRqUVv471FPX4XPoRmxLU5rAqrwerQg4cMqVNVl0o3Xme68dWEfsy1jiDeW8fnYVVnnnUuef+VvFuaQOpoXiFcDzdXBn0sJKezre0pvezy+J3pgKkVmf1MakIet+Omc9QepszPrR9sj+yN7MdZOeRxZp7n5hq/WhS56sQPV+MH56kfhIBGwbtUnE7E40+4sTK0CxqZzHl9nWuyJV9L+ak0SS6VLpdFyaBkT/l/QwHz53PVz834wVbQHvaEzrBGedV663pDOiJbn4LvMzEzj75bnONqG/GwrWE1IteGuG4MXSQrMAgOI4L9oJH6UaANbAxdYAL5fic8Bi/C9urjh5dgDjSjTB6trHpWfDY59zG0XDrAkS7QNfnWkinp2efNZ/ZykL5Onnu6VhSO5rX5XDdfHxmPq+m91mvoOa3Mf65jerwmx9XG8eXr5OE5PG9tArq8Itgb2Re3IyNz+MjVnaddiH1sSyAdYILylwcfzoNOVn86fKy+bOJ8C7wK6xOho+EVeLYyU8eutHqmOuU2z3WBxqs0X1jzQrwOqe74HiTKL6191noS1yOyv7K7E6z+KR+1T5f2IH6ywHm7XdNBd/11Hnee/F4mSzjtakF+VyfgXeF3OIPIXA+vwzewvvoQ4FR4gki9DhUaX4Gu0JFIHwb7kC/3wUybP59rLXas7/x9fG0Nk0Nfc6Uxbul55Zl0fXy/XvOdQywZlMwpTOkQ2YQba2E9VCfC3xGOhmPgYsWnIrve+zOLnfS/Be3pPPVhuSzxGlzL/qtYlwdtBtvBXlCiegHnwDh4G36EXUjfrnAsHAeXwRFEvA9pvgDWI0G9oT98AQdRFlMrQ/1zefR6KF2QrIvqM1om0W8kmXc9obkNh5msvhLVSa1zdD2jfRCUweum/77fQbZyPNz6' ...
'SzVHQWV6hOkg7W3b1daLLOjPz1NuLvtxuaVqQI6X4oFHwv0wkLh+xcN2RyZvgFtgGyLSGQ6HufAhzNc14vxaZdW1ltJLjsY0hd7/tQ9vOuhftQ8lm/I5pbP9N/H+fK6/JXv+/fpm81QuHU1/16TdaydbDJdID1BWb9SvqrvchmT7+y+2GzfkIZvD9rC32rxErjH0gaFwM8yAd+Bn6CBZg5FwO3k/WXMWSEg/9fPDgeT3LHinMsiz2849TZ69LrlM3x/Jtfur6qP1PojOJgs9rD5NtTrVOqEr0umwBktriP28NK0l1nkx2vM/Ljevt10jPdHF1kS8WUA7Jul/96UeXAy3wdv1M/rJ603P+pnxuv8L84crlQZYFVbT+AP8Dn/ASuR3U+kK+eHo0cawvPoIoAUcBAfDIXAoHAljYRxMgFvgLniDTPkAvoXfoYTy2lVjZ9Bba7Mqg23YJWEfss2Fy3bfol6TnlqvItOXNdv8+G3s1dekJH31bGFdX55ZWxKvL/F1JfHaEl9T4utK1jN9N9eQvVMctN7P7V5NjOe1llzxvF51gk0eaDY3/qvueHNt+xULY0cisg+sSMSPhQthIjwIH8IfMIz0NiIRy8LasA50hDLqcxpWg5bQSeNqME/1Xf3L0BMOh4lwOxxIxgyEvSibAZVB/8ofyad31YZfVPlyvexy5rLl8rS/+dK7msy47l8+Hc5M0VwozYHSeVsaa//Fyl77MWnfRO3JpL0TtT+D9l7Svonae0n7Jmp/Bo2faL6ly7fLtMvxAWYvtBb22ALbOW3SoW72s/rXLU/9WyVbPf8P6U/xJvn8qfQVEW4F7WC6xgysI6sZtIffoUhjB+pDUhsUjoIL4GK4G47FtpwGE+ER+ER9dlCmvnM4E76B36Bc89TgaHhXcxwrM7be2zkjy/++HlB6NPYJcr1X//9R9TN9JT5u6PMgfL6xjwu4Pr3a5kW4HvUw74jex89ZlH2eZJf7ml2Oedte5ce8' ...
'YXxrxH5Ndeur9GjddPCxUqn/O+eQdSFix5OIx6QvyN/5ajNJJ8GGsBHsALvCw/AyLEX9bQitNU8GdpSvB2XU25bQCnaBY6APXAaTYDL0o4zugM+gUu07mCg/jrKZXxn0+bGmv12ekrqrnekvl62kHm9vuvz3SI9vF+nyCyJ9fqzJ2CcmW11Nto42OZJt0Ti85i75uuGkLelg9sTXDOsMFJ1LpXNQdDaV9rTb02S+hcl9J/OTjjKZv8vkXnPPtW5AawW094Dsjdb9aC/az2rQv61UfxY8TLzerxvqtvSx2z9fq6H5Er4+498cx/yVfG5PwB8qfxU/8mYPuBLO4uFp8qIBrAyHQR8YXBlsfXyGoz47vl5stvXdxvvk3lFe9d54HdhA07XfmK7dqzJj/wvRJyulg9+SsvxrlkefrJwlnK9quX25MN4nb74uDxFsBs1hE9gUdoM94VF4FT6DJvIroC1sBvvAgVBJme4D10B/zSGAa+Au+AKakBkHw21wJHk+tDKjq1RPkr5VB/OvXF+pDklfLZVDZ+1iOkq6wOUh1lFqx6rOHWZ1zM8s/jOPrtR53TqrW2suk+MXe9gYRlyn+9XPtDk1rqF5jo1MP2r9ttZaDimgPRDLfnN+fBDcWRHqoHSBdLDL/F/rAvLIe2WW58zOIseLwoH8+BIedBc8Qr68AGuSJ2tJHypv4H6YCk158OmVVc8v1xwFzQvPNb/eZV22rmek94TbK7dVbqekX/oX0G9XqGyN5IGT4APi/w0U87DNYQvYCx6H1+AL2JJ0bAUHwWMad63MtIPcZsUy2i4hl5LJJiaPyn/lr5eHy3hRQra1j6v2cNV5vS7P6uvXHP2zKgvfJ+gQPb8i1NXbKqrWy255yuPfmLf3FA//VP1h1JMuMAaaIK/Lqz8RWsNOsDN8CT9BA8kanAonkj9nqowqM3OU4/2DNAfZ5yf7HGVxWf0M1/w/9s4D7urxjf/n2dVzjoY0RErZhCKUBlpW' ...
'yd5KoYyEkohSqDQ0KIpkj0SpUFY2SUb2zJa9sjL+70/3fTn38+2cU855Gr////+8Xu/nnPM933PP676u657f0qQ9s/0jx/t2HerTdO0oOu94gtetpl/LY9yhKxf7EvZTcdfGpdtnWkD+b8U6jwz1uXGKeKauRbt3EhEuInHfajyB8v4JCkjY4XAELIT34TvoSp2dCM+oT01eN4fdYQ84BA6F76A+mbwanpM8aK1Gwo3lPu3HLMzvlX2xNp+qvautppM7s5uSN41T9ffypjox+Q11y8Fer9j8nc5rPC7QKToPQGfS6EwAnUujcwEO8vItudYcsupZ+6fGJ7Jf17E67e98As0n3UuR41+ghDRsAk2gI1yRSK6BTbfOX+1FOubESDsO3w/LQY9ZG5ikvlXc6fN7A9nPdl63vOX7IhJQTFn+CoVEPBAGwUfws+SAclgOccp1a9gGWkFrOFpjArCAxI+krCYkXF/yb99W5JuF7URtJKyzdDKlsQC1C9Wj1bW1O+1NGODbnOaywr0j6dqcyl97RMblOF51jW+3/z6XNEM4JSnC6b0Kue7JTWcgo73gchgBYzUWnXD7WsI1mkL7TjTPJh1l5Ww6SOX3XLz81nW9QgDPEu7WBLBr3OlE6TnTZ9G/Fe0mg3xXSxFvvXKU7ylE/LrGa4jsNxhHWsfD98jKX7CB1mzADrAPtIHjZQcl4/I3YHbCtQ/5YWofahNWL2G7SKeDbd2Q6k96QGVY6NuVzl7R+WHhc7XStS8r8xnl4FcN4aZLgnYerksclCHcdPOsqeT4Nb78FJbBdeq3JcruT7DzciXvhtrWgnju+rYS4T4Udzrtmoi+rZdBHtfEuqW3CGQp/A4bkJ5Tiega6nwS/ECd/w2Vqd/20AFuJFHzYU6i7Lr8b70cm8yEOs9kWOWscQuVdVj+lfy8Tyr5N7nXPhKV2cxykK/NiK9BSbL92frXNekP9ODHA2AUvEx+XoE3iOB9+BieSJRd225t' ...
'QH3Cbbws7hHoCjHF+8X6flGgD7IdB8tWhi4mT9fBFPiRevsHqpCuE6EbvAavw00k5C34Cp5PuPIwXRXaXJM17dVY5Ov+jaCctGcglYyabrTylaxqnaX2Hj2TwzqNVGtf2xHIftARtqJuTquQui1F17qaHpuaIR3Z2OVd1M+C6pTJLnAL+b0Hnkwk5d1elZb5vr8aXXOm61prPSeRfTozycoQ0lZA3YyAkXCzxo6Ja2HCyZHkx+RG+uIWnwc9f0pypfWgw7wsaQ35s+U03rQhmakJdUrK1m24Pn5tjjcNIL4zCfRI8n0H3AmzyPez0JaIu8G3sAz+UPtIODnU/NdWJcm1T5LL0/w1Wxf8oq976Zbt/D0aW7Y2HJ7Lrt+9FWm35eWvdSDs0xU+cb1dmpRh0xfRv2zPrfyv+uwAzeFBH+lgymMO3AfVSdP9cBoRfQ/5lMUHiaTsqL6km8w/lpxrfNjqyurJ8q1140OC+pXOVB1rnZvWt2nv0zvlOJ9yBWGPgffg/aANWvmnWi+UTbxRWT6UPDwET8ObieS6u0l+XqOt1wGmB3L1r8ZobiTu2tDNEf9qSYZwS1OEO+M/ys6VxNlXPjX1+T58AOcScG8iKyRvx8JjsCThdI1kYEBExky+rNxUZmMCedS6eO1d0biVnkNR4Ncnac3yu4l1c055nIAbwJ+wCWnbSOONWosCXeEWuAMKVA5QUemETxPJ9mb+t32OvmouX9heoXDe3u5J9zxHk/mw3eYyL/aA1wUmV9nYhWx8reoEuB2cC4WUc0ONe1GuJ8F0+dtEHoezoAYRf5NI1s2Zkfo5zteL1YlkyerE1of09Y6v1oXU9nWpetT+bp1tIbnWnq6l5ainPiKuj6Ef5ftQadl2pHK3+d7wXNQlGeJN167/i3y3JKDWxHmzxk3Jf0+YCTXJ92nwErwNnyWcDrBnnV0ZYHtx7Bwlvc7w30lfhPO5oa4wfbGuxytqE8lO0A4qkt5toIPmIWEL' ...
'yuIMmAOTKfBroSYJrAVnwznq88G3iaQMtwxkWGXbIyLLJgcm07KLVtYqZ52LrjPRNQev88919nmbFHVkdk97EKv7tqG5eK3l/DKHfkEqObmAeOZLz0AxAW2SWPksA9W7ybZRI0d9dL7XCfpbm/poYwLcGfaHUsp9OzgQnoNB5OspWAbnkoiGmpcO6i2VHIXl182Xn+TGZE9nBetZjHoOo84J1nif1qBp/ZnWnknWtK/uoxz6L5n0wDaag4e5UEfpg4HE9UWi7PyYtQHZKa0xC9uH9dutTawtv7YOgTWGA6AK5bYTdNJcKml5Bn6FzVR+MDSwAftF6nZgUK/WxlUGoSzY3qqOXg60B1LnIVmZDclxnHuBlzFb91Mefmot0rcj7AeD42XnZaTLw7o/N772x1k2I9CmcCDU0jwRHCrbTHp3g4OVbpgAC+F3uCuetP97R+o9zK/ancrU5ED5D+XFxhW0Lyecx5Ls9PP9Us0h357D+KjVwyKNkyXcmokjfV0PLYd+QRN+sEs8KeP2tzb6Bc0IqDPsSV6OhcWymepjwxGqPyLdHa5KuHpu6etY9bsoUsc2NqgyMnmQLGisQOtSdDaZziXTmWSW57E5trcZcSdLw8qhfv8gXdXiTk4nlCbHG3Kxf5d52bf6nJohnGzGrQ7jh10o21dhS+JpITsOf5e6ut0zRdmr/anOU9X3H6W5l+OH/OCjeHJ8ymQol3J8Mu7q2soxm3ORVtUWLuKHr1EeW1EGLeXDS38Q+FLp3Lgr60URPSMf2fIrXydaD0q39u18Vg7yeTphD6+YHI+3us+lXLeNO1mxch2UIZx0/maqshwru0y4e8Nx0Cju0h7qdo3vjYqU97Y5yImuDa7g6vHf5zZlCCfd+Gtoe3/jR7/DtETZ8XKTiWdzlOu3KjqZK+/yn0CY7VSvpDsPZiWSdRLmSecbqY60F0L7yu7JYdw6LLeXCPNtfvhJ3NWJyk0yMMXLgp1vlo1/FM3rRPLQ' ...
'lXBfhQ/iLk/tvK+hNKgsJINK0/vx8slfnHJKwOOJ5Nk1ymNY3uVZn1eTh8tJf3XC3QgWJFzbUb7DtKgsZHO0vruqH9vMVe/8wA+Wx5P7VD7w5CL3b/r60l+26bOyuZY8/+L1i9KqslqWg741uRtN+t4tdeWu9IbjOl0yhLs68rOxxlnhdT/eYs+eD+s323hCudmccBrA+4mycWot8GZ+bKi8+im3U+75/LiIMCsnXN9kXGly34DqSeWpuvolh3YY5m82YVbih5USzj5a/EqLxjkq5uBfKv5PfP28n0M5Rdvye6StsvqnhPl1omweFJ9sgvap1fT991zSv2nCje9VyiEcfa4ad2mukqN9/rCiy7/1j3Np95M0PhV3YSp9o73/nkt5bRx34U7Jwe/X57pxl7aNc9STjeMuLP3lkp6m3g43zrF8lni/vmkO4ejzF3EX1ic5pufXuLO7X+SYnn/iLqzlOaan1PsD/+SYng0TLqzKObb/2l5/bZhj+6+fcGFtuhrjgqGOtuvzoQE3Lo67vfqaR5D+0xld2hemPSOKo6G3V7Jbzblv60QyrN39+2153S7hzmnU59a87gX7cX97Xrsm3LneWlc7IOGe065nAGsMQ+dLa62t1o2/IH804Z49+aIfA9bz3PVMh5e9bv7Ozw184/O9+yrKLz+Sb7tP5arff1Er79/f56f4fdlyK1wxJrAiz9DLXe7ZS0Yo1u3MFZ9POfvMvr3PiZ3Zt48+ndOja++T/M9XSu8Gq4gv7q9rXYv9/sgM++rapsjv1vlJu13k4y7x96ubUynmxq0UVsLHoXnfcI2jnWWlc63sOdE6m0nn7WlPQ52Ye0aFzkmvG3P7++rF3LnCOiukQcztId4CtoStlC7YxpfjNSRokl+Hcq3Wl2jNXUnZcfIb/VztzX7e9lY/X/to3K1F0nNL9by6DXwb3SrhZHWbhJNPPd+pn5fD/omkbKyvZbM97ACNYMeYa8Pa69445p5vvEvM' ...
'7XtvCrvFnFxpj2gzaA57QgtoCa1iTs/sBXvDPtDGy0s7aA8dYiuvaywO5MjKJJQvfR4Ts7/vW/k3rd3/w9xrrKt7HeRfjxztXt+82r3uea177XF761iZv0h4sSWP+ld/vYK/XsW/Vvev3z+6op1UT7braPuvkVe2neWih9XKrV7La157IkyGRdz4Yl5SfiRXkieTm8M8K8al89LHWydFvDp3LZd1HP+V7WJOpk2WTYZNdk1mTVZDGT0YDoEjYs52qoyHwCVwGVwOo2FsLHmuZfisDHtvbbw4KGtdC9t8oU9vkX+tGyurH8I81Ysl276d+Wf6oGIsOYYcvg/bfHEQbqEPL0xL+H7bWPmtp5sac2sI7vTrOaWLQh0c/ct2nLwoA8fCcTHX3+wWc/u6tFemdXxlnWy2otrKSVspnbn0Xw6FS2NO3iRfkrlLYrn1r/r6ePtYOWZop+nOXVuT7dL0/36wP3SETvA8vALvwAfwGXwBX8OfShvpqgTd4BQ4By7Ic2dP2rlSJrsmyybPYRtUHq1NtPWo3e8TfG9pDe1ueF/4XnpzYvBq76Ofo6/SG8aKfZwZ6rtSinqaGlu9Z50L2fXweRay07LNR8Hx0DXmnoUifSldKT0pHSn92DrmdKC1natStNd0f9nmKzpekg75KvJP5JPID5HvIX/jaDgBhsbcXIlsgeyAbID0v3S/9L70u/SC2qB0warK6TJfTmtjXdfh8B38qs8EVCHPtc2z4DwYBBfD0DynR0K5VxqGeUZGkP1Wu/oseI22KWuHa1ou5QMeEHM69EX4GP5RvHnubFed66ozXaUvpCtMT0g/SCdUirT/1f1bW+ta9oUDoTOcCCPgChin77mhap47v1Zn1+oMTelG6UXpRMlvKNMmB2EfISw/teHQL0lVjsp3NufyRv1FQz7dTJgF98H9MDeDnJr/GGVFujLYqRqp0rUG7dQxoE70BTE3fzMc7oF74X6YB+ocPA47k45D4HjoD8Ng' ...
'2xJ33qHOOdTeQ51LqDWsymvoI0o/pfPnpNuk16TfrO2G+q6pD0f6Tfru8IBhwW8bRd6H91mbC22R1mTo/tY5zJ9Y+/4JEnlOj1Wwm2LZj/uH/txpcHrMjYmE5RL+ZbtvbnXadnc4A5bF3ForrY+dBtNhbyK6IO7avNIpH6Yo0tYlE7Kl3Xw+rKxCP9nkJtd5rNl8MS+QzzL9uIL04TZPEe6MgrXbj1vXnBxz+8cHwigvH+Njrk9fFxrALtARjoE+MACGwB+wHIqooBpQHxpDC2gJ+0JHOBQOg6PgaDgJToXT8t05eX3hXLgELoWRMAkmw+2wPQndDXaHtnAIHA5HQHc4BXrAedAfulGp3WE8zIR7YftE2ef0ylaZ3imKJfup1s7U5sL+opGqD2r9tbA/G7bl4uC7wiAu+xzeZ3FavMODOIZHvrPvo0gnS8cbyqPZ5fC+8J7wemjr5nr7F7WB4Wezk3ODa7OC6+nsaPSz+g527+TYyr9PFfZWiez14Or4cBfDlXA1XAujCWQc7EaFHAMDS5wNDX0h831CO7k6f9n2i/V6Wb6rOwsnG3/jv/p/q8spcCYMhqvgGrgOGvLlsaT7ODgDzlMe4HIYC9fDVJgu3UFjOU06gLI8VmVe4nwY2SjpLhsf1rivdNZhXu+c5HVMOt1yiNch4Xi0dKLsbrTuFa7psFO93koX7uFeJ4VykqudU51elZeUwQYxN+61Qm6K0ofbOZXcFK172/N/Az2gHwyAZ2EhLIbX4d2Y60dXo+A3hI1gY6gDm8IWsA3sALvD/nA4dIcecDrka34KNoSasDnsCE2gGewH+0MnyRycDKfAWXA2jII7YBsSuwPsAu2gIwLRCQ6Fw6AnnAoXwUC4BC6FK+EamATz4TF4DV6HL+GrwuS66MtgOIyEMRWS+4g+rZg8a2yH4LyxvpX8PrZYckw5nY0N7Ws4dhyOa4b9gNB2j/fvxwfhjvLXxvgwRvkwhseS9qHAf7a4R/nf' ...
'jwnCGOXDHe+vh9j14cG9RvSecCwu9PevL0nurZxaktxfeUNJco+l+kjy140w3DC+8ZH3Y1J8H4YTXpc9nudttF5nexs9O7g23n8eE/k8Kpb00SfGkr+d5+3+PG/TZ0d8iXmBzQ+/s3tD30H3hn2U//p+73j2/bbQX+gPlyvvec6vtv5T+JftOEW6sf/RRHwt3Jnv9uTeAzNLytZfmNd0f9n6H7p/gO8TWjjr87l9PeF8qM6HmrAJbAZbymeDRlCBstwYmsJe0BkOhl7QH8aprKWLEYpmBW4/qc5z0vmwek67ntEuv0e2oVqg+6N6P9/r9h0Dfb6v1+NnRfS3dLfqd4jXrdt6XSobJLmTjanh7UvdSDxF3n408X2zjt5mnOb7XhaP9bUkQ9Lp0t/beX2d7bxVuvE1MQEmwRQYyQ8nwCMwP6+sr2htynygzWNJ/2dz/xr2+7N5Dtaa9hXOgrtgmvLHhcdgFoU2Bx6AYSRuBFwBV8I1cD18QR0sha+0h4x62BmawHnQHy6AC+POx7Y1E4M9ob+czsaE96R7f5ivSwvX5tJDvZLut6tjwwbEs19PnqrfdiFcwJsr4Ua4Kd/5aOdF+hap/spj/O4h8jQfnoqURTSe9eKcR6jFmxMojy5wEUyEe0nvbLgP5sLQCm5fzigYC59VdHs1G/mzaM/1ezY1rizderDXm718v046MpR36ctQ5qU7v/D6cyevQyXjqkvpafUT1V+0ep0ZCS/qf37q280Ovs309e0l2/oN9dZDfPlYnjtD1fRW73hSB11o6yML0sezc4p4qhSs+z5NeXAq3ArPwAJ4GV6Dt+F9+BQ+h6XwVczNV/0Gy1UmFEhF2BNOhJPhNDgbzofBcAMsg19VeMhCHlSDTaAu7ACNYA94BRbD1iSsMTQpcPWyNxwMJ0I3OAf6wlS4ocDp0hqx9OtcQhuUbv68ZqxsHyUso5qxZF9D35nPbv0Re9X3PT2jUvxmeCzZV7HX8z3m68i+' ...
'ys5OiLwP7a+9Tol81zNyX/heYctW673stoWb6prZjAnBdbsv1TW7f03P054N06EeAWwF20GcL9rIZsBV8HRB0n6HvmIF7x+aTyibvrp/yle9/PT5Wh+f66Cz9Z+DF+BVeAPegw+hPjdsDSdBTzgD+sKFcAn8pXZNfreAXWEgXA23QnPKrQOcCgPgfvT5aArha/T3LlTwgEpOp6TTJ/LhG2bQF8u8ntjE6waNN17u7Vxjrw9O9DpANk92LjyHQDKSbnzH5CYct4nOkxT7sZvGgUzJJ7E5Dc1haO5Ctlb2Vb5eE+/b5TpueLfKrMDJuORYflzv2P/GOsc74Ev4Fn6BP5Rf0lACteFW+AWqUgibqjzhROgGg2EpbEVAe0Fn6FPg5vhmFrjzkD+HHSnjfpWcrk+3xko23fR1uNYqnOfvG1t5Hugij+ZCw7XYuibbJxv4aeS9fDF9L//C/IyHIv6Z7Fn4nV5NX8pv+8z7Zefm4O+EOvI2uLXAPW9Edl328SILyP9lK6fmM+v8voFx52eGYecyLqGzr+8tSYazPj4f+Rv4AX6Hv5RuLpbC9nAq/A2VKbza0BBaQ3u4RT4w7ERdtIB94Wi4AOaR53EV3POh0rUf09W/eN0ctqFdA92s9rNjpA2ZflafJp3/tp23A5ojlj21OeIW3raqX6YxFI1LS/9rXFpzuprHVX9DfYw74uW3Dvx2uJOwlxW4c4JMpqUb82NJvfh8gZObFX5HBvu8bYp41adc17736nIuzIIHYPM89yyUg+E4eB3eg4vJzyyYDXPgQfgJ/sl3geRBddgY6sAmMBzGwjXwJwX0F1SicAbAaLgC7oEH4SF4CZbA90XunHqdh/oN7Kq+X6Wyz/OJrjGy8X67XsV/tnEOo2ms7HNiG8dWHg+Jrj9qGlxrHPle8V0d0enS/3d76nv7ZNj1gYF90vXB3k5Fr4Wfl+YnCW3b4Mhnex/eLzmWXg39qGzPF1mVH30nLII34SMole6A' ...
'+5CDQXFny+U3ymeUv2i+oGzxwIgtSfVXHuMy9oybhyuVtf3ReNaHcZnZMDfm+j5vwSewI180hkPlD0Av2IAy3BZmwOPQkoI4AI6VjS5w59w+VCm5vk/+u3x3+e3bR9q92Zva3r7MDuxLZW935DepHE13hHWusfNwzaD6ACYH073+aBaxVWrvD66h8eVpqnPieB8+gs/gGziygpPX+yL66k5vO0NbEHKEtwszMtiFrVOkc9D/gF24Hm6Em+HBmFtT04RMHAhHw0SYBNfBR9JLME9+KDwJX8GP8LPKhgA3hI2gAoWxMVSkIGpDL7gAJsPdRcnnEuvZJDq/+VFk4TF4spI746O2398a6mvT/+Garqj+bhxL6vpqwb1mC0JbUSX4bbgGzMLU61V+DDTUG7ID8sHkZ8meGrd7ZFeNVN/Lvuq7md6XCz/b+2XeZ7k4v+x99mrfm88X2k7ds4Hfr7mm9P6P8LfCy3P7Y/eBP+TrkabNC5xvK79WPq35r/IhzGdY1V+2/l90nvQsyuVZymQhvFxp5bJKFW8sQzvfNEW8L62F/kIqboCb4BZ4CB6Dn2Puy8qwK3SCYyWHcBFcKh+d/LWDx+B5+Et9DOpkC9gfjoMz4EzK6RHKaD48Dk9VSu6vnRpLrhlXX0b9GPVhQt0R2jCbV53l7ZX0xobej5TtMnvWy9utUB+k0lGh/IVrVcOxJ5PLeV5XhfKpcSdbX6Y4H47EWV79jx8IvxmBtCx2z32P2iXZl6bFSbKVv3VhO6RXnoDdiH8/OAzOhJfhW3iKfDwNX8M3UCK7AJ3gBBgMDclMU9kKMnImXFvknq2sZ9XrTFedd72hP+dH5yeY3g/XDw2LJXW36frQ328UK7tvyH6baj+BfATpd/lcsvfaBy9/Ypq/ZsgHs+u6z+4PX0N/7BvPjPwkdk390hleZ4uqifKdF50DXbjxdz4kiC9R6PxM+ZI/erste53qL5f1qTpXSuWZSzi6X+f1y5+1cHRT' ...
'unASKcJ5KZadfp0JT0JTPuyh+oQjoCsspNz+zHdzd71gIDxRye2peTzm/PWwXUgHP+bbghqP6WDpVmtH0tfhmsAuvg1Zvdk4+eNryG++h5sfhyfgyTx35stL8EaBa9ehvQnbcHTvU+g7r5DjDPW1UYp0HrSG9Fk/wh0Il8GLlGlHLnaBs+BaeAgehr+hNYnalsT8DVuS+K2K3XPf/yh2z23R8yN0pku4D1FjycMinw3TWzUjmN662q+3kL4JbbXsc2iTQ1v9gydqw+267LfaTrU1vF7+YV9nw2EUjIUNiH+bQndmpZ5NK/9Evkjon5R4/S89ca0/N29Vf7noET3r6JFKyXDW5D7e++ARaMaHzlCVvFYlwB0K3fNnnvZn5UvHqL/f1OsXjbFJ/tR3Ut9IOkV1OMeXs/TQQb58pcdVxpJH+WYnlmafr0x6IWQEP7wCroR7YQ48AC+Qnpfh1QJ3zlgoC2G7C9uc5GLzWHI+PZ0OsXHZnTL4RfVS5Cu2HvS/78xz5w31gSGwCL6Aw/jyZOgN/eBilQdMh0fgALUd6AG9YQCMgathKtwDM+Bh+EJyQIb/gQ0poO1g+2L3XC9by1Do06PPGrO0OS7pqYqxsvrK1i+orMfEkn0p/X5UEFa4TjrUaV29jTzMv78nQHZTutc+y3bqVfbT7Kl+84a3Pfd4OxT9vMi/N/sU2mObE7P2kM2623S67ik4kptvJp4n4SloW+j8BPkGoR1pncan0l+2++3/i//yNBzFm7tgKInflwAPhsEwUT6g0g3fFrq+o8YXJa+SU/nkBwRyd08ga1YGWtOoPUjKv/YVaA+B9g5o/532DGifgPKZzbn9q6uPojxIQA/Do/AsPAe3UxfPwnOwGF6Hg0nQ4XA/wt+9tKxeM90d1nFv30ajOjzV3u/esZXHEq1/J7+hW+n/36e6OjQn8y3z3Dj7VPgdCpG3jUBraHaGPaEDHAiHQHfoCWfCCLgGbst3c3qfw3aqC2gD' ...
'w2AMXA1T4C44kEI/BI6BrrLBcCZcCENgBIyFcXA93A2PwKOwGF6FpdCICtsRdoFW8CJ8AN9BAZVeCNXg+lL3vCzpXRt31Ptc9sRIB4c6Xr8Px1Fr+jhsH4uFEe6DiV4vDOIZFblPPo4Ix01tPLWz938Up/qC8nmaBW2sc+BDPOB9itCvCN/PSfG9wpJNDa99kZ/EfC8Ly3yUOd5nsXB1Td/d66+/EHy2+3Wv2RbTA2Fc/35XkHzuTHmsw7hF8cPOxUkfQfY9/Mt1Hcbr3PB2frJewnDX530dLfjXCvaCG+EA8nAE9IBzYBhcAdfBNH1HYk+GYTABroM5cD88Ac/Am/ADNCcz7Yrc86yiuqhDoG/O9L5dqG8O9vpjsNcXE72umOn1xWNeX8hGmo6QLdoziEfrXbXPT3v8tL9Pe/tkx8O9P9rLp73v2renve/as3evt+3zvX1/zdt4i6d7afb+x3+xxQv48R3I6lx4Dz6ET+Er+Al+hl1JwNHFzlcxOQ/1cmi7Jf/yYUIbG52rM/SdjafKf06XzzYp8im/bV3bvvWNfSigW+A1eFc6Fr6Bn+EfqIIs1oHtYTe4Hx6B76ASAdSEurCl6hFawUHQFc6GITAURsAVMBHuhjzqYkPYEfaA/aELXACXwyvwOeRRcRtARzgHpsIsmA+L4H34FmoiCLVgMNwIb8OPxe7ZvDtBJzgUJiAck+E2uBuehbfBnrUl2yYbGp5zUz2Wft24zqbRmQvdPcf4a6HdDstb84VV/Gtot21NieYRp8WSdtnCsFetIdE8otJpY9b6XDuvrH1W/0BE8yHfWT6y/Gf5yeZL26v5z/ZqfY3wnme9Hy5//MHIe7vH7rPPof8e9eXlvz3nX0Wq+OTbm4+/OHhv90h/ROO08D4PbHiYN72G5wltHewjtX0+0c/lYfen8+VsbqxY7Ppw8k8LU9j9bOIJ50g/ILIHkOmTSl09Wp8oGo/WhKSLx/bKhPEo8rXlB6wp9uZf' ...
'G7gN3oD34Uv4Dn6DAsquOmyW78anmsNBcAycDv1gDEyBu2Bb2TzYBw6Fk+Bc6EzhHQ+nwBlwMYyCa+FGeAAehKclv/AWvAPfwM+wHwV+GIymgu6Gz+DvYucb/VfdHfWhQr8mnf6WXj7C6+aTvX4OfSz5JPd4n+Rhr7df87r7C+9rSXdH9fJePv1a823rE7UGRfOL2gdke4C0/8f2/qgveKTvB/aJ+H/aD6S9QLYPSHuAtP+no+/z6QwhOxNB9uUa38+L+oivez/xS+8rtvPpt3UtH/m5gmzP5fsvfpa4mwAeIB/vFrhxhU/ga/geEsXueQItVJ5wcnFStwwN7K35atI3ob8mHy2Tv2W+VnQee2qG8dqtUuS793owXpsJ9YM+lN0gnb8orVwcD79KL5KZEqgFtWFT2Fw+N9Qlc4NgPJxKgQyD4XA73KE1ATAflsA52I7ztE+WQroPvq/gngOp52l/WOqeUaFnCOwD7aEjnBB3Nlu2O/Qt5DvIR7A1U7b+Sb6DzYGHfoHCCNe9NvJh2ty4/Hn56nq190L9I2HXbA7eXu3+VFg/wF51Tf2DrwrK3qdwo/fqmt1rdnm633Nrr5N9P1xnAIpo2tfU+qib+MGmanekoTUcB91Lks/SVl+1Vgq/0+zwqv5ymZfv7MvBwumdoZ02TBGO1nKta7scpS3/XoGP4U8oIY21oAHsAq3geNkIZGUPaA9HQk84X+/J5OlwNgyFm2AeLIB34QP4Ho6iAM6VvwvNqK82cDz0gA+otzYU4BFx5zeYvsjkJ2TyB0JfQH6AjTXK9iz2tmc/r1OkQzR3r7VGmr/XeiONK+pMK+kI+TBal6M1nOnGUY+JjI/aHJXmp+y8II2F6pygqd4neTrii8gH0Tz54ylkXzpsH6+zsm13q7KDN/ODF+Sfkeb6BL477Amt4fhi1y7NVqp9hvYy4e2czT+ms2vZzGdka3P+4l8DAtwVWsFZRDwO7oXH4EP4vdg9O2ZH2AVa' ...
'Jsqul1W7bxp5H+6hkE1R3mRXvvd+g/kO4mTvM4TX9Zut/PNs7Dy+JRnqM9140qr0aMjt/Ph83oyHG6CUAOOwFdwCC9VWkLNhJc5fD31vs8+be39aPrTZ2v/yt0LvZqj/qinyKXkpDx13IfmYoLZK+Vchku3gOOUDRsOL8D78JL+bBN6ncQ7yNxLaktAdEq5PMszrQcmWfBXTfUO9zrMxFetLaC2Q1i6q7UrOrA6kR638NVetcbYRvh7e9frSZNXqRfpx+0T5nMdwB18+DycWO9lQ268ftGFrr9n0W9e1r5kr7cjQm/ABdKWu/lSeyOhG0FJyQ0Z7UyiXwi3y6eBL+A0epJ4ehQXwIrwHX5Ykn1E/Hq6GW+AueAQeg5dgsZ9wqgffwnfwF+RVoj5gN2gL+8JFMBBGwVj/nPd9kY1DEq4Ow/1f0mWms3RthW6OJcdyTNfp+2beJttYTBtvn+1zleBeWyOqMKr68Oy6hWO/X9VnreGS3dAzk9p6OyTkd8ge2We9lx8RXjve2ydds7EkC98+R+MN42/mvwvTY2fw2Kudw2OvdhaPvcpv2cXbkDW5XqySxhFgb/XHCaQN3AovwEeF7tmAJd53k9/WwNu+m7w/Jl/sg/+wXiyXebEllMs3QVmH4bbO4DfXTxFulfXEb34rz50BkCA920BbuBn2Q/Yqk+jtoQP0hXPhdrgDXoJPYRGZ/hYepjweg8/gJ7iKjE+ChfC++q4ISRHtenc4EAbBVbBZPDmWJl+9lvfRzbZJV9XyfefjvY2TfdN42IPezj3tx7hMV5mOMt30iNdH33r909TrnYu8vtFctOnHUB7lV6hvIN/CZPMc3y+4JSKnpjPt3CdLg53jZXMG33n9t5vXewO9vqtbjvucF3JDZwI5DMbGnW00H+HceNIeCjunKJt+37q2a1E+IYFfgfba3Qt/Q22+2IzE7wzLoQmJbwmjYB6cL9lV/wjyqa8n4TVYDnuT+SkwGz6DpdCG+vsB' ...
'KlJne0BnuBiugbPUt0JfHgMnJZJ2KLpnOfS5w/kX26em/rhsj34z2I9djPSv4XiK7msaS/p10VfZINkfxa/n9j3vfST5jl0D7Lrem5zYd/Kn7Hu9n+7Dnx7EFY33lpLkMwXtuYK3BX7nvp7y3NfQnpv24eYPlXZunFTs/J6W3g+WjzMhMl9if7mMn/zt823hdMnQjhqkCGen9cQOGB349yl8DfeQtvsgnza0KRwDp8OF0J6MfAK/QDMy0hZOgovIfDHl8Qg8Dk/Dr1BIAUzU2m6YCh/Bz/AjbSlB22mm9XMwGK5Tm4q79Rwaw9Ecy82RNh3aq10De2Tte0c/NvN3YBee9PZpeWCfpngb9VkGG6V2Lfky/aK5G52FoLMPdN5BOHZkMvhTkJauXs9Iv5idfMrbSaXF5pevN1tZIb2OGRQvn/7SQfz4UDiyuKydj45vZOPXrGs7IBbnubOy5pKeH6AaFw+E36E5iT4P+sM0uAsqkPjG0AIOUH3BdDhD/VW4Ad6CH2AZ7Ei9HQLPUBBvQanOSYWrKKQn4axgf1q4R3lYLLnPI7pWNLpezu6Tnk81J282Pvqqs3PkV+k5rfIFFnqbaMi3s+vnet/O/Dp9H8qD/Ub3RuPStXRz4PI79CzZY3Lo34f6/W2+fEXjB3Hnsy7yvk34l+15VmtTv77Kvx/gATL1MCyDQgqghvwU+JUE7kHC2sC+cIh8FTI0RbYXXodP4C+N7Ur+oAKZuw5uhN+kY8n4fXE3Bq65aelwawfS5dW8Ppf+Nplv5uVesn6Rl/f7Apl/xOtP6fKJgQ6XvMvmW3vTWh+dB6AzADQnpv3/WuvzcxBXWx+X5r1kpzXvpbpd4scvzW4Uentxg7cViuvectJ/C9Xv1phY3OkF2TPZHFufbX6x1p6li6dpini6FKx73bem2JeMPkG9fglFXDgezoRB0qsUxB9QTCGUQA2oBQdCTzhNuhTOg/4wAkbC1fLVYBrcBQ/AXOhBoQ+C' ...
'qfAAvAnfQyPk4mA4VzKifpv6dVBJ52FDR/gJqmIrm8NRMARukC2lAg+A46AKeqlGwj2jXeujw/HxcB+fzZOGZ02Ybu4bK3u+RIjtNY7+Pt3z0EJ7nO69zhqy84bszCGh7yxdNl8h362D9+GM0H+L2j/5cbpH7UB+nH227+3+dNeP9Ok8qLjs+1TrpKJnRafzATVHe6QPT3Eq7g0S5ffc3s/U3yf+VtCtxPm98l3Ntkf/sj33ZV379KviHf59Do+S1mfgW/gVKiInteCfQpeZOCRgU+gAh8IRmuOT3w8DYSyMg+thJtwLj8Cj0JeCGwl3aR4BPoU/5WdS1vvAKfCsxiMpzMO0joG63jThbKbsuuyl6Z9lXgfVSKN79vC6Z1+ve1LpndXVORrfsjUzsrmytQcEOkS+iWRJa1x1xoHON9CaEJ1voLWudgaazr/ROWgbe/t+oLfvOutA5+GE56Pp7AOdjROek6b5Pq0X0VoRrRHRfJ/G6EMZlj9wo0+fnZWQ7b636LiS8SJ5egVek89CfA3gtApl7cEU76vINwnXB1Uucdg5SvUy2NcdU6Tr+/Wkf5EtV5OZyTAFLuHCSLgSepHRKTAdapLR0+EaeB5eg3fgU/gKlsmmUmhzoR9l+R2F1Qkd2gMGwCh4Bv35PLwEr8M78CEshV+gpJS+KzSBjtqHIz8IjochUBO5aQx7whAYFTl/KeynFMWSa49DOyp/wV6r+ld9b+uT5H8ZdraSzuQJz1cKz+dJd/2owP5dFPhwe/i5bPnCijsV8gMN+d6G+lfyW57zrwv8q6U3XF9UwfvdQr5Hc+9zhO+rel/khsh72TgLU77oCv/fz6Mr3XZu09QM7bckRTuRfcw07/Jjnmt7LfnxiXAZTCXgaXHXP1FfJPS11KcYHOlvRf/K65ymrymX36GS9o7Hy5ZjqjRku75wXdvdTFzDv2vhevgJ5pPe5/Kd/iulbhrApTAKroJZZHBDMlYdNoEjZS9gCrwF' ...
'S+F36EMhPQV7U6cnw+VwDIV0KWX8HOX7ArwCP8I/UIU6OJwCvQTugk0SZc+B+9r3Zc1vMJ9Bezi0f0NrIqXTzIeo6X0H02/h2Z+m02ydjtanyh8YENFnoQ470OsrjcFKZ4X69Ufv02iNpu09kcyHelf75s2vqe19Gp1PN9nr3U+9vtX8uNbYhO1F51kMiJwpliptalO1y2mdw+fc9AVsVZL02+Q/hfb1/0W7+hrpf0tjW2TsKDgBzofhcAU8BC/DZ7ArGW4Nx8Iu6j/Bu7BUvgkFtCWcCQ/Di/APVKeeN9MZqtqzDb2hL/ypyW/quw10gJEwBmZR/89CH43FUff1oQm0gPbQWbIKNyaStrQwtur9vLYnU3rWfC/zna1PpfnMcF2D7lP4uje0s/a76Kt8ORGeQyM72iyeXNOg136JpAzKFwz9wlf85/Ca3as+Q7RPGMYdpucO/35a0DcQ0XUMtm7B1viq/6C+g/oQzbw9bewZ4lkTdvU3/l3KjZfBLfAUPA1DS1yfyvpJ1wf9on4p+prhXy7zUwMruvKycA7KYCc3TxFOvfXITi4gLW/AO7AcDtJYhcao4Sq4Dx6HN+BraEAGGsIwGA63w7Py6dQPVH9fYw/yb9RHgffgbMqrkPZ7AFwJC2ARLIYC5GrLhLPFpm++9zrH9I10zYyIvjG7fLa3yeojW99Ya1FN94Q6p7fXLW28Tgntn2yzdIr8AdurLbnTeQU6o0DnE+hMAvkEOovAziHY1PsG6eQzTIfNa5zl9VsHr9dCH0H+QYMc1gel61+GPMWPnoZnYCk6pB2R7Acd4VgCvyK+sq8U+jvybfrEVz5PKJznUl/03+c1FabPx16p2lnhurd96wPvI38PemNVDRrB7iqbIves4U6qC+gLN8IceFz9KngbtqDQh8BN8A78BNsjiwfJ/5OvA1/AH/JvqIwtYC+4A2bAQ/AELILX4FP4G0oQvrqwFewDR8LNsBz+gQrI8D7QHg6CEXAF' ...
'XA2tNH8FfaEect4BDoajoJvWvsJFcCfMTqTfB2z7fZ+OOfvRPbby3hyRak9v6O+FPns4fmr3VPH3y+7rs/XTda2xv6Y0KqyrI+Gle697FY75Amb/bU2JXu/y7eu8hGt/DXx6Pg9e7b2+V98ket1eU/023RhymE67vrcvm5N9+Vh+mvlrx/tr+r36PKvzbEL10VUOh/v+TxNPe89dvp9+tWdN+BVxyqELN96q/hMBnA4PYI8ujbv+4LG+r2f+rPzPS1ajvz4/gz+wTYp0jlmP/IFMvEk634Ulms+mfB6FfDJTHXaCZnA4nAaXwWSYC0/B2/Ad3EGGF8K78All+gP8AgUUzgJ4Fz6EH+EcZGkGFKA34rA/HArj4Vp4EapTJ90o5C2QkQGJpA/xvp8DTqU/oz7O9IhNHxfoUNORn3o9+ZDXh897fdjbjxEu9z7OPt7PGRH4OvJxjvH6TvrN/C3tC5cM6jy66DkMOiNJZ9PpTKSrU/hhklmNY74TpPFHn0abw3vPz+Od7fWz6WbTy6aTF/kxCe1z3NyfC7+m9g+9SV7fgrdhQ9JaE+qoXLXHMV7WNwn9ErXLvvHU497i8MDfWJKh/W2XIt0z/sf66S+Q3sm8+QU2ITP1yMSWsJX6gDAYroIvYTn8CX9BZQqlATSE0+BB6EPZ/Q6tKZzj4AH4BL6CvZGX/aEE+egEE2Eq9XAL7EbBtoNO0B3GQzPk5mjoDmfKp08kzzwM98+G5yCG9jq8Hp7tKpst2y1fdYS3z+qPL/X2eKm3wfa9IV/22OA+2yur8ezKJUl7qzU9/ROuL6Q+kO43rL+zIHLd+j+6P+wD2fc2lm3psPeD/OvgkuR6zttKyu6jDeORLy6fqYP3lY7yvlF5n7t4Ajc0Jx0nwBg4Xz5g3PmXoc94ru8fpPvLpV/dzdeXhfP/4nkYL1MZ78GHcD35eRx+g0IyWwPqQmPYE46Fs2Ak3ADPwnvwI2xPgewAX0MehZgPG8E2sK3G' ...
'gqnLA6AL9IYrYRnky7/XvCMs0dwL/AqltP1DYDK8qnkWZLUDlXIqTILZsHfC6aY3vf2d7H2EXwI/YZMMvkLYvzd99qXXX8sj+utNbz9kS8yGfOJ1mfyJ47w/8Yn3Jwq8/zDe+w06F1D66wSvu+S/Sn+9FPg4OrNwfoE7f8D2duncAa1713pHjYlqjlHjoVMifo7Oi9X51ppb1BnXOjtW5xHaWddqax18ezvdt7kffPoLvC6WL/Sd94VCHbzY62GdT9DNp19ttWUi9+daLkDf9yt1fpd8q/A8zXp56cOtnCLc72O52blp6n8RYVW4nnRUId9HKu8wnzR9B0Uk5EpoRN531b42GJ8oa0uizxSzcxJ1poLNbe7m13Zq/FW+rfxUvcoHjXu/Uz6n/BRD/spufhz0aO9/Zlv+poeHkL6ZcWeXxwR6doW+z1D+NVKE2yVvzempV0nsR3AjZXQP/AH1SEAf6Ebk3aEGib2EfBSTwF9gGmV5CuU2ARbCvmSiF0yGObBTIqn/pPumed1X1+s602mSCfmP0lfSUZo7kE6S7M737eIYLxeytZKNV7xOnVrgzj3TmuXNvP6U7VM/UGc7D/E6UHrven+WRD8/72D6TuGqjnZMZG/vdO1Ur2tt3cZBGexd4xTh1CtY975oefEc5b4I3oevIE6mN4IGsD20hJslQ/AovAx/QhF1tAlsAa0lX3ABjIRF8DMsg8rIx0ZQG+rDntACjoDjoCv0hEvgUtkHuAXugJnwBSyDYuSgDjTWXCRcAJ2Qg8F6VkHC2dUuJcmxpAP8OElvP04iO7uq/bHyVcM5pRXnVvpwr/Vhms2269eluT4lcj3deg+dR2Zjt7LlNvZj4dzh30/zn6cH39nrAf59b/9Z8ZV4/0EsCMaG5E+kGieSj5FqzEh+Rzh+FNqC8L3aqvyQ2cE6j2zOh8o0bpSKJxDimwnoeVgCJVqnBXVgR9gJTiDCG+Xnx51fF/ps8s/yIj6afDD5WZNW' ...
'MeaU6m9FvjPYi01S5XsN2ot03Es53EZCFqnsqNeXoDoJ3A7awa3qO0EhstMQOsAlMA9eg19gU+q9JZwEl8F0+AH+hsqU32DYjwI4IuFs1Ug/LmU6J+71TKhjpFs28TpF+mRaoE828vrjOK8vbonohwu8bym9MCOQC9vvb/v8tRfS9vjbnv42Pr65Pj7prtpeV3X1uumOFPHJlh6yhueNniEvpQQch82gCewCPQm4B2m4qdS1g1SyLx9Atl/yH57fHiI7KF/TnkeRzbzqurZjxsekpR8JPIWE9YBXqfc/oT2J7wWz4HPYVz4GnA8j4FdoRb0Ohc/hZyiiTDaGneEAuBeegd+hKgVzPuxD3e8HF8MIrSeCGxLJszr6ei7xYxCDvR8cjouENkf3GelshvwXMcH7dDafsbVf2zAnnlzTIF8x9A2nB+GfGonP/EURjpFU9vZatjl8b2Mn9trL+5JijrcDgz3lsW/qJm7aRH2SuPN/5edOjujo/xX9+zGJWEjZvgyvqx9N4hrDgdAXbod7YA5Uoe53gkNhCPwmv4vybw1nwDCYA9/DX5CvfiP8BTdTAG0TTs+bHnw1ogt7Bfp+VkTnn59B11s7+cG3FfULrU0sCezKaxHbovjs/GHtR7ezhw/y8aktylds5X3Dod4XtPj+9vGpHWqdZ5s1rH9vQ9Z+VD9L8/RwHHSB7nCSxnMrOtl8xstnKl0tu2nnTKY6f8ueobGBl8d0+aidKh95a0e33knEv8HlRHo/LJZ+hY81pwQ/wc9wBgm9ibz0lPzBXXoelM7ghSXwGZxNxrpSbxNgKtwBsxIrny+Qas+SkA6V3pP/rPcav+zpsTEGO7fGdKHN68rv6RdgtiL6qrDk85iNvSnQdfbZ/JuLPRM95XkewCf8m0Ue3iItlxHn/aXOzsmHky822NumVH+5jAufWery/m84GfyC+qnCWU/mVz8lHctI3N8whoQ9DG/Am/C55u/hV/gNXkBmXoE3YDMy' ...
'1hQ6Qx+4E2aqXwi1KPfd4Vi4B/Iopw3hVBgLt8JHcBkF1TPhxm0+jrQfnd+u56foDHc9Q0XnuOs5KuYfvxbxkc/IYBfU//7e6361O+mkm317s7YmOdIYtc4OsTND0rXhdLZJabB1KjrHtbpfR6q1KGrzf3nfv6eXHc1Zfejn9k/KoV2k0sv3I/9fQlfpYOK4Pe7ayW1eV9/v7Z/pXenYcL4ylkGe16fn0RaRkJpQRCL6wZ1wHgkfCmNgLNwGM2AmPAvPwRewVBlUf5+6eQh+h22oo73gLBgOc+FY6uZ2uBceTSR1b7jf384qM10c7gmNPsdc16R/NYaSbq/nNoFO1jzgj97Oys4YsrO6ZrY2fG+2OLTJ8o8ezOAjtfU2Z4K3OeXhl/ZXW0DWtoo7322m973Cv1z08OM+TxbO/4J/W5FE1NH4CgkohQvhSpgBj8EAMnAlXKVxL/VZYCG8AF/DN1CIjCyGNzWWR+buhbmwJ2VxNzwM1Sjn7eLJebq/g3YyxrcV6XvtFdF+TZ0/oD2bOn9Ae0ds76bOIdD+zRe8f7yZ1/em60/27Ud6Xuu6rU3q+Rw6b0NnbOgcbJ2zMd+3T2ubmdql2Zqm3rZoHYDsirXXDbxcrY3n2nyLsLchgrbQAfaFA+BApZu0nEsk82Bo3OnedDZU9lC28D5v/6JrVKM+r409mF6ul0Evb5Yin9+vI71sfEZ665OoJpqrJEGnwkToTyYehQ80xih7jv55G5bAl/ArVCDvtaA+7Ai7y6eEQ+BR+XnwBXwLP0IhBbIReusMeCRRdr9/6DPb+IKNc2fah/iT/665/1570+RTj/W+zBX+VT616lI6W/paftWX3gbLvzJkj+263svm7OVtTfh+G//5LG+P5vrrDwZ+9oPez9arwu7p7VR56O3zuPE0yXTc+Xeneh8i/MvWT1gXfu4WJGQ3KCQRlaEO9IaLYQJcB7PhCeljMlSETL6lsSMyMg+6UBdvUP7vwkdQj/LY' ...
'DQ6Gq1T38Ak8QiHUkeyB5h4bB3re5N/0/cRA52vPvM56WRzoc+nysF3U8u1AbUA651HvR2tOw+Te2prWY+vZSDqbQ+dxDCpy6690BoeekfS4b4N53oZ09vZDPnu4jzjcO3yuH+P72MuFztQ4aw2uy6tKuqopb1ADasPG8Cxp7FuaXh/f7W1fuBYvJFw/0CWDv7BhqnZSzvr0Mv6NhgmwHFoQ4QtE9B58A2eSuF9lezX+I/mCb6CAxA6DCbAQXo+X9UnDs0mi50zZs36iaw6051Z2Rz6D9LYh2ydSXQttnyEbKBTOo/E197yFSvzoagK9Bl6Cl6EC9fsIaZoed36W+VEveB9KfpN8o6GrMX/1v9yvv5y6GQeT4B/Yi4RWJYGbyd+DIXAD3Acvw4fwA1xLZq+DV+E1jdVp3pTMXgSvUm5vohPeg49hK+q6JRwFF0sPwQK4nIK6O15237LWYmh9WFT3mt619ddfe//3Qu/3zvY+r+niFzLoJ7UP6Qa1EbUNjdunal/ap6Lns+iZcVqXOrXI7VMJ210qudJc6fk+DelsgdLQ14/naU/79Pjaf35Ad9J3OvSBC2E4jIOF0J90/QZVSMSH8BXURYcPT7i5lnC+Ra/aU2j64iqzdUQyP+73jEbspNlKvZqeNn9loddVso+PxMvvfJ8tuelJvqxIOurFna2XHZcN/yTF2N+KfRsZ6sOehR7G23sN+y0bEOG2UI3I6sO5cBM8AwnycS5lORYWw1vI3PvwCWxH/vaG42AQ/Cl/WWuMoCHlPDbh2n8d7/tY+7e2r75kHy8jCzP4G/29n62x5GGBzEgHb+l1i9Z8274vqw/tnR7lw06nO0wmVXfSHdpDPcr7FS9lkI9KKeppamzVfoXxDuXyAXwMm5LWulAfNoctoCuRDK5QVpdKN17rdeOrEf2Ybh9AeBaOravKZp10uvb+q3wdAvkJ/oILKbtLEk4fC7XTx3xfU3rZ2uOHXgfcHaxLKY/2uDc3' ...
'XaL+L3V+aamzPbI3sh8Xp2mP8zPEm25+anXaVTt+uDk/GKpxDwK6Gj5AcNqRjuUwMOH6BdV8mzN5fcu3LflaKk/lSe1S+bK2qDaotqfyvyiH9e/p5HM3ftAcWkEnOAS2LCkrt6Y3pCNSjSHYORHzM+i7dTlvtjOR7Qmbk7jGpLUJHK62AufDiSSwN1TTuAk0hiZwONxGud8NT8BL0IKMHQVPwDPy/6iTKYmyz1hP1c5tjiydDjCkC3RNvrXalPTs495ntnqQvo4+N3TrIBytWbN1bLa/MZw303vtt1A89b3/rHY9tpznzW7myzcow0uIb0sCGhl39kb2xezIiDQ+crbrrnOxj00JZC+4TeVLxN2J6DyNn8OnWoek8Ql4FbYlQSfCU3BrIiljE7ycSabM5pku0JyU1v9q3YfJkGTHzhBReWnvsvaDmB6R/ZXdvc3Ln8pR52rpXOAbc1yHe0Sx013/Ps86Q3lXTxFO6zXQfrcg4P3hDxhIYq6HN+A72EFjCHABPEWi3oCKmk+BI6AliT4adqdcxsE1fj18ur3Uob6z9+G1LX07tD1TmsOWnleZSdeH9+s103N81QbV5hSmdIhswsA1sJ+pHeG3h1PhNBgtHRNPrfeWp7CT9rc++q/bEclusDccVOQKZwe4BG6Gd+Fn2I+87Q+94EwYByeR6NPVb4RtNB+reWHYSz5MwsmdtUOTP+mAqAxqrKhqZLxIbd30g9YsHO3bqMmh9iaabtHZBdqTuF3xymcUpKq77n6MVOsOVI/Heb3Twu/3WLFfLEM9WVsP6ylWDu12AyI8Be6HvqTzGyI7kDY4FW7X3DwJ2R+OlU8Ir8G7sIfWhibK7o2UHjI0Zyn0/t/zcYudvlV/UG1RPqZ0tP0mPD/P9LXamn2/rbdx0tUtvb4uTzvXQrYXrlC7p57eLC2rq8xmpGtn69P+lp2IYHfYBzqrf0vCqsPpcBncCg/B+/AL7KW2BePhLsp9ttaRkYkecDq0' ...
'pqwfSLi2azayk2+7JkPWfu8P2rD5pRqLtbGG/b38HxXIUaOITigodvumtM/XnkGm/b56JovO2g/rymS1U6APdEbl7Bz6KVH/+gzqfTTcCe+WJnWQyUm30uT8m63/zWY8cG340auiEgkshfqwueYW4A9YDhtTznVko+VjoyurQ031/2EzOEZrIOAE6AKnwE1wM9wGt8M9sIACeRWWwJewM3XVHA6EaQmn9/eL6P5Ua9hS3be616SPtoknx6j0eXf/qrUUqfzvVOFcX5LcCxLuB7F9IOFeENsDYvtAtvE67XmP4td+PLNn5TE/10htiLhOruDsbF9vR8O/FfYng7zWSxFPbD0Yv25PQg6G2iS8F4yAafAIfAzLYbj8PzKxIWwD20IbyEeGC2BzaADtNE8G70nGNV4M3aA7TIO74GAK5gzJCHVzeMLpWPkZmXSr+uSr26ZM91rbsvZkbegg7xvv7NuK6feaxe65JFrLpDVMen6V5st/9XWv85F0jqHOSNJZhjovQWch6RxDnYWkcwx1XoLmQ7Q+0tq0tWNru529TdBe1YNz7Lc0Lnay2Tv2v79f4m3K+HNIkNiG0AIe1Pg//KXxAsq0FfwBf0M9jQepPwk94HIYDTOgF3ZkAEyDx+BT+B7yKJRKcB58AEvhR/gTOlIXDyWSdtz6K+NLVt6vJ70Z2vt07zWO36M0OeZh83+2jsHWBdv4/mNed+q96U0Lb3rwPoxjdc5aku09w9vekHf9q/yTBZ4lHvNXspVP6c3iYuc3xWL/9zwH/XASdg6ZeEL6gbL9Wn0f6SDYCXaGtrA/zIdX5Msgr5Whkda3QHs4BPKR1QbQEPaD0+B0GAezYDb0pn6mw+dQkUI7RGNHkhfq5smE09+9vL62NhTVVS28vrL2FNXbrbzu/iPQ23sHuvvyQH/38u3qU9+eOvn2ZO1HtkTz6FpvZHt5o7ZjL28/bB+vnjOiZz3pWSN63pPOlOvk27l8onq+nZ/i2/po' ...
'7wOprWttuNb1ay2/zgKQfdG+HJ0FO78c/ddKGo+C+aTpw4pOtqV/zd7ZXgqtd7D9E2tzHvI3yrkVAX+s8lX6KJuOMAH6E/kPsBwqUCbt4CA4IeFse/gMRH02bD/XY37sNTyndnpJ2XvDfVpneP36gdevsvVm73PRJxsXOz8lFst+fd661B0fUjbfwl+wqfwG2AV2hQOgEzwOr8IXUEN+BDSF3eBgOBoqyY+CSXAWcj8OJsE9sBQ2ojAO1bioxh4o8x6JpK6SnER9qb28P2X6SjIkfbVBGp21n9dR0gXWHkIdpf6pZK6dlzF7xu+fGXSlnm+tZ1trT2R0/qGjn4MIZbp3abJPqXkJrU2s6vWj9ldrL2T3HPz/sO3X5cfHyC+NOxmULpAOtjb/7zr+DO09kSKel9K05VVxND++gojugccolxdhK8pka+lDlQ3cDw9ACRF3SZR93rfWGGgdd7r18NbWZeu6BXpPmL0yW2V26gdvk7Idh8u1bY0nwlnwEen/Dv6RD0eEe8BB8CS8Dl9CM/LRHI6BJ+CURLLfYzYrbKMtIu1SbbKGb48qf5Wv1Ye1cT3DNGzbOkdVZ6jqebfWnjVWrzX13RK5n9tzgvotcSerN8bLymWXDPWxNtbdPUPkn2ucCzk5HKZADdprTY0PQiPoAPvCl/AzxElobTgHjqR8ToTTEsm1xeF5Plo7bOuKbW2xGFeaZFJp0p7Zfo9jfLsO9Wm6dhSdNzzU61bTr+UxznA8F88m7Afiro1Lt99qAfm/Fes0MtTnxinimboW7d6JRPg8iftK4weU9/clLmGHwKHwHLwDX8Px1NkJ8CTUJa+bwa7QFA6CzvAVbEomR8FDGvekrPsk3PjsE36MwvzeP4M2n6q9q62mkzuzm5I3jUkd6eVNdWLyG+qWTl6v2Pybzks8OtAp2q+vc2K0Z19nxWjf/oFeviXXmgNWPWu/U+9E9usyVqf99SPQf+Az5PgnKFQaYCfYX/2/RHIN' ...
'a7r1+Wov0jEnRNpx+P6UHPSYtYGJ/HBu3Onz2wLZz1aPladsX0DkBdT9z5BHpAPgQvgAfpAMUAa/QUXNUWmOGvbUWgk4QuMA8LBkLOH6kMt9G5FPFrYPtY2wrtLJkvr/qjurX2tr2k/Q37czzUeFezzStTOV+Zk5jkeN9u3U7M7UDOGUpAin9yrk+GRuOhWZPA2GwjDoRZqH+v0n4ZpKofPcNE8mnWTlazpHeuShePmtw3qRAJ5Sn5oAdow7HSi9Zvor+reinWSQ52op4q1XjvI8mYgXa3yGyJbBFaR1DHyDnPwBpZofhm2hNewFx8Cx0IDENoErEq5NyO9Sm1A7sHoJ20I6nWvrfFR/avcqwzzflnQWis7wCp9bla5NWZmPKAc/ahA3XRy07XAd4aAM4aabJ00lx6/w5UfwI4wjoGGJsvsJ7HxaybuhtvVwPHf9WkK498SdHhsd0a/1Msjjmlhn9DqBfAa/QCnpOYWIJlDnE+Fb6nw5xKnfNtAWJpKoWTAmUXYd/Vdejk1mQn1nMqxy1jiFyjos/xI/r5NK/k3ute9DZTayHORrE+KrV5Jsf7ZedU3a/5P4cX+4HBaRnxfhaSJ4AV6BaxNl16JbG1AfsIGXxaaBrhCTvR+s7x8N9EG2417ZytBF5GkSTIbvqLc/IUG6ToAu8Aoslu9PQp6Ft+HmhCsP01WhrTVZ096K533dPx2Uk9b4p5JR041WvpJVrYvUXqGpOayzSLVWdR8CaQ/7Q0PqpkeF1G0pujbV9NjUDOnIxi7vrH4VVKVMdoZB5PdyuC6RlHd7VVpm+f5pdI2Yrmtt9JhE9unMJCuD1Iiom2EwHK4h0EuJ65aEkyPJj8mN9MUgnwc970lypfWbl3pZ0prvG8ppfKkKmakOtUrK1m24nn1tji/1l19JoIeR71vhNphBvp+S7VV/HN6Bj+BzuDvh5FDzXA1LkmuXJJc9/DVbx2vrBFaMJft7NJZsbTg8B12/ezbSbsvL' ...
'X2tL2D3hdeJ6ozQpw6Yvon/ZniP5X/XZvho/h7OkgymPe2EWVCVNsyWbRPQefAf3JZKyo/qSbjL/WHKu8WCrK6sny7fWeQ8K6lc6U3WsdWpan6a9SveW4/zJSMIeBW/DO0EbtPJPtf4nm3ijsrybbBtcD/ckkuvm+vl5jD29DjA9kKt/NUrjUnHXhq6J+FfZ7K9ZXbkZS3xny5+mLt+Bd+EcyvMkImpFvibB/QmnY1T3/SOyJbmyslI5jQpkUGvXtb9EY1N61oPWGWlN8azEujkXvCIB14PfoTbpqqbxRDgajocb4Vb4p9Ql6Gf4HeYlku3L/G37HH3VHL2wvTzhnLzdk+55iSbjYTvNZd5rjm/7JkfZ2IFsfKuqBLg1nAN5lHN9jWtRrifCnZpbIPIKcDLkEfHjiWTdnB6pn6N9vViddA/qxNZ8SH5trUcNX5eqR+2/1nkTkmXtuXqkHPXSB8S1BPpoDKS0bNtRudt8bnguaTbteHVluzmBtCC+GzQmSmAnw91wAHm+DWbCgwnX3u0ZYmMDbP3IeX6Me7q/Lr0QztGaTjC9sK7HI2oQyQ6wDxST1i2hreYVNaZC/k+Fe+Fq+W2wIQmsDqfAoaT/LngikZTZ5oHMqjxPisiu1bvJsOyelbHKV2eP69xxzanrjHGdL75Xinoxu6Y9gVV8W9DcutZgPpqD359KNs7T+CF8DfkEVJRY+WwB1bnJspGXo/7p53WA/taWH1STwBpBB6hAmW8N+8HTcCF5ehx+gNOIMBHUVyr5CcvtSF9uJm86j1fPM9SzDHUWr8bwtHZM68a0ZkzyVTGH/kimtr6l5tDhPqhJgLXgeOJ6OFF2fstkXnZI592E7cH64dYG1lb91CKwHWFfSFBmO8ABcBFpeRJ+gjpEtonaRKDj20fqc0BQl9amVQZh/dvepv193WsPos4gsjI7Mcdx62e8XNm6nfLwOzcifdtDe+gXLzuvIp0d1v1p8bU/brIJgTaB/WAj' ...
'zfNAZ9hUfS/oBANhPDwHy+CGeNK+t4rUe5hftTeVqcmB8h/Ki40TaJ9MOA8l2enj+5maA74uh/FOq4fn1SdKuDUPh/m6Prkc/Pwd+EGjeFLG7S/b89H+S93tRkAdYQ/ychS8JBtJwHtID6gvS6SN4eyEq+fmvo5Vv89H6tjG+lRGJg+SBfX9ta5E54HpLDCdA2Z57pVje7sl7mTpwnKo319I1wZxJ6fjS5PjB7nYuyFe9q0+p2YIJ5txqIP54XGU7cvQgHiayW7DH6WubvdIUfZqf6rzVPX9S2nu5fgSP3g5nhxvMhnKpRzvj7u6tnLM5lyiVbWFC/jhK5RHQ8qguXx0eJDA34S34q6sn4/oGfnDll/5NtF6ULq1t+a1cpDPnoR9WcXk+LrVfS7l2jDuZMXKdVCGcNL5l6nKcrTsMuG2gqNh67hLe6jbNV53eaS8G+YgJ7o2sIKrRxuf7pIhnHTjqaHt/ZQffaa0J8qOf5tMPJijXL9e0clceZf/eMLch/L8hkC+hdGJZJ2EedL5Qqoj7V/Q3q/LcxiHDsvtBdl6frg47upkxRh93OlUvdr5Ytn4R9G8Xkkejifcl2FR3OVpH+9rKA0qC8mg0vRCvHzy9ys/+k35SSTPjlEew/Iuz/q8ijwMJf3/KBDCvinh2o7yHaZFZSGbo/XZ2otyfQ7+ieX1fX7wRTy5v2SRJxe5f83Xl/6yTZ+VzTXk+WOvX5RWldVHOehbk7sRpO+tUlfuSm84btMlQ7irIz8F1EshTPdjK/bs9rB+s40nlJtSwonDnETZOLWWt4IfAyqvfsotlPvf6uvKpsRd3+SK0uS6f9WTylN19XEO7TDM30zCLOaHy+LOPlr8SovGNX7OQU4V/1xfP3PKqT7eJl2l/PCxRDLtikN2QPvJHs7BH1b8xQm35npZDvnW50TcpTOeoz1+v6LLs/WHc2nnE6nbanEXptI3wvvruZRXjbgLd3IOfr4+bxx3aauRo17cPu7C' ...
'0l8u6dnJ293tcyyfF70fv1OO8vRG3IW1OMf0fBJ3dvaNHNPzddyF9UWO6fnF28Wvc0zP33EX1h85piff66u/c0xPpYQLq3g17IP9JmofFEbC2x/ZIZ1rqHu24HXLhBtT0HnLWsOqddjSiU/6sffHfby7ryL9+ZF4Q3u1Yv/I73n//j4/xe/LprtwRR9cn7eFXu5yz17KfKzbmSs+n3L2mX17nxM7s28ffTqnR9feJ/mfr5TeDVYRX9xff2jj5O+PzLAPrW2K/G6dn7Q7RT5uv3R3xTovzSGV+rASPo7KsbJrBO3sJp3jZM85rhVz58spaXVi7hkMOhe8bszth6sXc+dmaC94g5jbc7sFbAlbKV2wjS/HEUQ4EkbBaLgCxsBYGAfj4Uq4CibARLgaroEKJKIiVIJSGAmjYA7cB/fDA7AHCW0GzWHPjZOysb6WzfawQ8ztA98x5vyEnWNuT3gT2AV2jbl9lLvFnFztAc2gOewJLaAltIq59rYX7A37QBsvL+2gPXSIrTzfWBzIUQVfHqF8qYymxuzv+1b+TWv3/zD3GuvqXgf519/GuNdqU91rjTvda8Pp7rXiA61jZf4i4caWPOpf/fUK/noV/1rdv9byr98/uqKd/5xs51F90DWvbLvLRS+q1Vs9l9e88USYDIu48cW8pDxJziRfJkfWT1gxLpyXPt46KeKdkZfbOon/ynYxJ+Mm2ybTJssmwya7ocweDIfAEXCkL+MhcAlcBpfDaBgLz22w8jMi7L21+eKgrHUt1AGFPr1F/rVurKy+CPNUL5bUBXbmnemHirHkGG74PtQBxUG4hT68MC3h+21j5bc+bSpMQrFdC1MqO90U6uToX7bj1EUZOBaOi7n+UzcYSrzDYNNaK+tosx3VVk7aSunMpT9xKFwac/Im+ZLMXRLLrb/T18fbx8oxQztNd97fmmyXZg/2g/2hI3SC5+EVeAc+gM/gC/ga/lTaSFcl6AanwDlwASwgkxWpxw6V' ...
'k7JrsmzyHLZB5dHaRFuP2v0+wfeW1tAOh/eF76U3Jwav9j76OfoqvWFkuw4n2s7SITsv2y57Lhsuuy1bfRQcD11heGWnL6UrpSelI6UfW8ecDrS2MzRFe033t6bXCcp3sWdUyC+RLyL/42g4QWmFyys7WyA7IBsg/S/dL70v/S69oDYoXbCqcrrMl9PaXL98OHwHv+ozAVbIc230LDgPBsHFMBRGUtlX5zu9ErYDpWmYZ2QEk0fZdbW3z4LXaFuz9mnfr2m5lc94QMzp2BfhY/hH8RLgB0Rel7o4rrLTJ9IlpkekP6QzKkX0w+r+rbX10XAgdIYTYQRcAeP0PTdUhSUkZjPSfnxlpzulN6UzJd+hzJt8hH2KsPzUxkO/JVU5Kt9jMuTbdGiY7y6xlf1JQz7fTJgF98H9MDeD/Jp/GWXFPEaG9rZRinQdtIbs2DGgDvcFMTe3MhzugXvhfpgH6kA8DjuThkPgeOgPw+B5MlOJst4X6uJ7nFdr5efzSm+l8/Ok8+wZZNaGQz2oMKTzpAMPDxgW/K5R5H14n7Wz0D7pXvlJ2Y4/h236J0hww435Tq9Jn11tAyP+L9t4Qn/vNDg95sZQwvKJxrMm7VN3OAOWxdx6qFvJ52Tq5jq4HjajTEfVcm1f6ZWvU+T1eNjuJSeyu918nsIyDP1qk6dc551m88W8QGbDdti6KH24nVOEq2fmrM1+3/+tnAznwUAYFXN6ejzUoLDrQgPYBTrCMdAHBsAQ+AOWQxEVXwPqQ2NoAS3hdpgOs2A2PABz4Ul4DhbAi/nuecuv5bvnZOu5x1/B7/AHlJDIEQXueUkT4eYC9yztOXAfPAFPF7jnub8Bb8IXCEtJkTs/+JAid0aPnqukZ37cCy8Vub2xOjtY+wD1rAqdp91B+1z93h+dtabzMPTMO5391rqiO2f/gopuL9A0WKp105XKPndXttb0Z1Es2Q83PSGdEfaHjVR9bOuPhv31UBcVB98VBnHZ5/A+' ...
'i9PiHR7EMTzynUjV/xiegnT9EiH7PCMvaa9nBvbars3w12T/DJWd+SthXOE94fXQB5jr/YKobzArRdxzg2uzImlK5V9EPyuvdu/k2Mq/n5vid6niS5W2VGlMl8+Z/rr06PzYf98fvTo+88VwJVwN18JoAhkHHxJpPWzECZWd3xL6nuZrhr7J6vytiXEaPf/0Cwrga4jTZveE1v58ruGx9HW+qnTOz0ufznTPsVldO58Lp8CZMBiugmvgOmjIlw9SFg/BQnhD5QJL4Xv4G/6BOErkAVhQ4PZ0fCU9SFl9RKbrU49dKjt/VX7IwFhy3kDzAbIZs73ef9Lr+HS6/V6vw5sH+jScs5B9kq8VlT/FYfbkOW9D0sUxx9uH1kEcodzm6teoTq/KS7aJBjE3Lroi3OL04Z6YKtzide8T/H8cPaAfDIBnYSEshtfh3Zhbw16NytsQNoKNoQ5sClvANrAD7A77w+HQHXrA6ZCvOVHYEGrC5rAjNIFmcAfcCXfDHHgKnoaX4GX4GiqQ0GEwEsbDLfAlQlUJYWpV5J6126vIPVtSz9kbBsOL3HMupxS5ZyzpWUJ6Bu8DMBc+gCXyj2AZVCx25znqnHGd+dwMjipxz6uIV3TnYFap6J6nof3Vek6C9hQlaGdnQGMcpCawK+wOzaEVPEvn8zl4HtrRCW0P+8KT8BQ8A/1rlZ37SOcrhX5SOMcRjr+HfdPQBxvv348Pwh3lr43xYYzyYQyPJe1mgf9scY/yvx8TW9mHGuUZ7xkTwa4PD+41ovcozOi4m+zWbE/Ul5jlbVk47hz2Xcf6eeqJft76Kj9PPd7PW2u+Wn1/9TuNMD1hOsdH3o9J8X0YTnhd5TTP+1XzfF50bXZwbbz/PCbyeVQs2b+cGEv+dl5ektm+HOblJcsr9LPmBWU3O1J+YbnODcKzPkQ732+YF3wfxmvoc9hX/6/vN6uVvX+Uyb/rD5erPOEHBPtXAujGD7sXuf5hONag/pX1qzL9' ...
'ZbufIZMfJ74hDcuhIums4s+gnErZ3AA3VS4rU6nKfFV/2c6T6f7Rfuzl33Dy04dTP1U4+WvHP1wVPeF8qM6HmrAJbAZbwrbQCCqQ1o2hKewFM2AmvABvwg+QKHDPO74GehS5Z/Rob9uAiu45FJX9OaI3Ui+7oJwWYAs6oPefru58WNnfaoF9jdrWfG8/dwxs5u3eVr4UsZGyjxoTkB0r9fbq9sBOSYYae7vUztsh+QBqG7LxNbx9rxtJQ5G33038uMd0b7MX+HENS4ONY6hdacyhih9PmBakQTIsWym72N7bwWznDdKNn6djAkyCKTCSwCbAI3muj7OswO1P1Zn5Oqde51OH/QrTHeYLS4dEfYXNY0nfeHP/amOAeq99kyEr8p2XPt+bpMp33tr3E8+Cu2AacTchQbvAMeR3AEwucfuUb6Feb4M7YTfqtxm0hH2gA3SERdT5i/AyHEC9HwidYAE8Dy/AFbVcv87WbA32ROffwn5aOrsf3pPuveqmdxCPreX5NfAxZSNC/ZourNXxM0bXyn6+KJ1tuxDe5s1P0q1UWD78Vuj8+jci/V75zun+ymP+4G7yeC/cHymbaDzZPF+zvG3ARVBLOoByeRTeg1/gZtJ7K9wO06ApwrUH7AmtYSHy+xLsR0I7wrOwsLqb25I9meltxQt+7EG6P2wfsgNhG5FNWOTtwgHeNqhNqF5lmzSWoTENq+ObIuFF+x3P+3a2r29jz/j2la2/siq9+hA/eAwOLXRnMNSBehXcswXG1ErqWunYqN7oXyupI1sWrqwjrzB/MMM4wykp0t37/48zrNecCrfCM7AAXobX4G14Hz6Fz2EpfBVz/sFvsFx1TUVXhD3hRDgZToOz4XwYDDdI3qTHJRTSi1ANNoG6sAM0gj1gfzgQjoDjoAv0grPgcpgA18LOJLwxDIWxBe4Z9dfDDTATHoPH4RV4FTZEKKvDQngFFsOH8BkshWIEtQLUhs2gXpF7NmpzaFHknqNz' ...
'KPxY7J7XWEh7qagxCdA5inp+7lbQpsQ9K7VLiXsm1Ck66weGlbjzTnX+jZ7hob3/en6H9pNqT9fDFd2za3TekZ5f8w/sVMnZ3hqx9OswQz+nbSz1+q6awf3R9Zg1Y8kxBn1n/Wwbh7DXMZF4pvjwp/g4zJ/T+56eUSnCHu7jDV/P94zx4U3x907yTPCMCr4fleJ7Y0zw3fjgN/b98OD74cH34ZhOdFwn1XyX9VumBOkI34c+7qTYyumY5MMI7wvfK2z5mHov39jCTXXNfGe9fuHv+cy/2lonfWc+1YTg9xZeqmt2vz7bmITusXEHe9X3NnbxSN7K4xjhd3ZtfvB7G/94JHg/P3hv/QDrF2zs+wb2OdpfWNPrus6G6VCPALaC7SDOF23gHfhZ+qww6a+H/dkKvg9r/dZdMviB0b8V9jdDP3+rFPnqvZ7089NxDjwHL8Cr8Aa8Bx9CfW7YGk6CnnAG9IUL4RL4S/aH/G0Bu0I3mALvw69QRIOdBLfBc/BOgXt2kvaNfg8/VnTPpWwDd+C/tcBnewV/7SB8tEXVnW1MZxc1TtEwg91b5u3dJt7GHeftl+bClnr/dqy3W495W9XI24OoHZAPLL9Xvm5H7+NKBtPNFZhchnMA0fUUmg/QPEBjb2evDWRX/RZbA6E1D1rr0MqvR4jObco3lz+uvmQn33fMdZ7rbmhR6NqY2pH6hb1N/gvTh9s+lfwXrnsfa33mDvgSvoVf4A/VDwVYArXhVvgFqlJpm8LusC90zHfPOD0YDoFj4FjoCmfA2dAP+sP5cBEMg+EwAsbAVTARHoPH4UPoQKIug6kwAxZDA+qwISyAFyCPiq2pMT44EL5BIOrKv9JZiqBn6A0pST4TVs9V1HPT7DxenS+v843zkN+dQc+E7QpvVSN85Hh/ZPi56s73SrcmX/0k85+ia/Mb+ntkSyf730Z9JoUjm6s5hLaRz22C34brSPvGVl6nc5HHfK3Qf7M5kVT+V2EkrFR+' ...
'T+h3av1euPdQcapPoL7Bp5H36svre/VFrU/6UPBePv5S/xv5/J/7ez+Nrfy9fmP3fO4/f+rjCccL1B8I49Kr+S/qD9v18H30s723PnO0D13HX4te1zjFQj8O8WwO+s/8i9ugdqHrl1UP/INsw7W6/Rb5HlvLjaOMqVU23NYZws1LEa7NQ7xfxeXfwtmpIH04O6UIR8K2rn2QXPkGfoDf4S+VCxdLYXs4Ff6GylRObWiY7+Zq2sNh0B36wiAYDeOgkDKpAlfAtXA7zIW34U+N+6IsJpQkn0mp58XqLDKdDz2kojtHWs+9+h2WV3Tn925ayT23Vc9s7APnwl3U215V0+t/871+8b5WaAN29fr/GN9H7+f1++WB7yU9Pjqiy6XDNTejORrpZuloe6al6efJ3kczP0h6Wr6QdPVOgb42ny3duMR23m/U2lH557Z2tIX31Q/x9upsb5/MLmnsVvNJI73/qLUOWgOqdZ8az63rbYytSdjT9+f7+XUJ032f3nxMzR1W9+vA2vi1YJpL1JimxjHLax/s7bApb87WuEaNpB6RL5UfS/pRGt9Tu1W8VTK010Yp4l2Sv+59lmw5F2bBA7B5nnsm2cFwHLwO70Fn8nc6nAdX5rv8VuPHG0J12BgOhuPhBOgC50B/OB8uUBuFQgouDnUo3E1gm2L3nJnpcDcsgrfhnWJ3XvkseAI+oF72w5Yshs7Ykheruz6SrUuJ7rWwdSbmp4T+SRVPo1hyXsZoGkvO11g40fmbcA7HsGuNI98rvssjPoL8lbs99b0/adj1joE/ua/vu5k/qPs+9H5h9Fr4WT6jEfqS4X3h+/B+tQPZxbDft2J/eCx9u0h3bmj+f+BOWARvwkcKk4tbwSlwA2xDBDsQ8LhazkdX/1h94w9jyT6v9XflG8sfHhvY9NX5K495pr03wp+FthuV9Z2j8UivpotnyxTxqE+6ru16OmbD3JgbY3oLPoEd+aIxHAonQC/YgDxsC0fBqdAH' ...
'BsAkuAUqU8D14TqYBg/Ce7BzkXv+ic7B1lnLejatzqXTuWw6E1vPYe8EF8FAPSeHcm+zUXIPl8ZTNJaicZTtI3rO/BH5Ip29DxLqu9He/9gw8D8qe39Fex3kf4R+R+hzpOpPST5M54byrnUd4f4yje1YGzjCtwON+5/v+4hqE3Gvf6+J+ERqJx38+HoDP74+2vfzHvX+T7vA75F+lcxmu74p0xzcNNhB8/JwAnSDU2FJFdfm1a5D+yB7LT8stM0hH3g7PSND+9k6RToH/Q/Y6evhRrgZHoy5tSRNyMSBcDRMhElwHXwESyW3/LAONID9oDMcAifB2dAHLqUwJsLWWkcKo2ASzIMXYA8qdhL01doSeBs5/Q7aIxP7wgEwrnZZe2j2NtyDE7WPjWNJW1otuNdsbWiLqwS/DffsCFtvaTZ2qJ/7DvWr/Db5M8btHvk1Rqrv5c/oO/1ehJ/t/dneh9Tn8D57tf6H3Wf9iNBn0TlD2e4z/y921PgR/lYcee5Mp33gZBj8f9g7D3ify/f/H9l7H+ecdpoSRVGojDRQaCBUKommkoYSiRAKLSmrRQqpVJSRRFMqlAYyy6aolPo/X97X9f3c593nHBmlf7/O4/E8n/0e97ju13XdS/aX6+4Kd8G7+aN9088vEPls8tfkq7lfJn9MdefcQNPJl9rffKdd+dtVfR8fj7iJwtSIsnk+XFj6j2me9LzZ2I1Dk533H9jujoAn4Wl4A96EH1KiD4vCCdAQWqrMw53QA47mXk6HdtADDiIvy0FLuBu6w2h4Az5Qfcqb2JNWa34fRX5vIM1PJ63PhHpwdunEOlTDUxLzpRUDkP8v3z+0YaFG8DGMF5oWKGHtfz2zXR1MC7hukA5Q+3+Etf3y52Wn1NaHtiqZHQ3rQzivMuw/ideTdLOrYX1R34nPz9GcxQtNj3g90vXUjV3Pnp6Hfx3/ivDDA+EwOCpftF+I2lm35WF7m2z8io/zW5yNPfonrPskP+It' ...
'qMp568EFcD18DOtkp/jSYVAfGihP4EoYC1PgGxjBTbyktOFG74PXoTlpNIab/BBWpaakPJCeaMfCeQ9qe7wt8rYr9A/D9qlv8NtwzkPf4LV0j3SudJGQTnakkf19fUfvxR9DXXyVaSl95kgn+/uKeXi7syvjWHe2zZmgcstB7t4n6pdtxvVcA0thPdybK1rv/jDqyQUFIr9BvoH7AI1Nt1xl/oB0S6jvd/ZvV+O4evymWJRXu3Mcff+mkpE/4sfZm/tYjYcZUIUXJ0EDaJojWs/uHtL7KTia9G8B18OHsDBntAfB0aR/C6hfOlofY3pK5N+F9VLtjWK3A61tUZ1UTMjbnQct/qp2RO2H1221V+FcrbAMqX57OfI+67AM1Su96+MbsvNbQsbxw+nwFsyAFVzD91CLD+tAPSiVL7JLYdvs5T60RbI78fVQDkmJtEfo57h93pU4wd9pn3eGW7jQLiprUIE3xsBUmCPbxY1UhGPhdpgMZ3HjnUivj+Fn2AoXcePL80V78Z1LOWidP9o/TWt1T8kf7QepPfIuIdN/KBDttT20ULSni9bx3gjfF4rW8a5PvexYMvP4bfVx9oq9drx9KGOflQnwNsL7CT1vc9t7F1gaKC+9Hy589OfiXhv/HWo36bRQm4WaTXpA6DvSbMk+k1aQZnA956+l61xL6PeuB8Nj+KO0n+zZ3xEPnJwS2cre0A8GwLVcwzL4Dp7hBEvIjNWpkQaW3g01sHSA61y1/7Lnaud35m937H7X1Egn+3GOzcbuF0tynJQ9YPdfgSlQjReNoT1pch8nGp0r2nNJ+y5uzB/tf9kReihWpTE1XPfc1Ki9UFyvirUVivHfbrEE1b92VtfUNlxi7YNiB2ojVE4mWD6qrWlk+ScNoLzzuUia336+zUVS7E51Uj6F0k/pdlA26VY0SbptSNn5+TchfTjY/fAgvAgT4DVYybWvgZp86TQ4AxrAuZDOxaxJzVxWQ1vnZTa0d96GyL6p' ...
'DKsNKJuSeW6Otw16Px4H8zbC+61q5v5vHZ+9wWgS9VVszKewBI7hzTPgZXgbPoL5sBiKkQkHwXGwIVeUB4fBaXA13AY94X54DMbBqzAVZsNH8BXkJaPPhF/gGMpPbagD58Dl0Bquh55wP3wCKzT+B36HffJHe98eAlXhxPzRfofX5Y/2Oh8CT8JT+aN9FrSXhPYjXQ4r1KlGPc0JreFe6FMg2gv3e9hSINob53Z4Ep6Cb0F7Z2iv3GHwRKFo3/T34a7UxJjuXJameq2+Mu+7U1ubPyVze1wm5Y/z0fV71YH+KYkYkY7XLzh27+B7ZYLf+1gjvfaxRjrmUPvc2/lLTS/7nHIdR/pQ+HxxP4+/r+9eEHsvV0riGB4Lld/oOkD3H/ZPhn2Tcf1wgV3XuADpeGksf/2hPZeed32v39Qz/Von0LJ61HdrJXldy577d3Uef+7nqpXkuR79vH7dfmxpZx8H7efUe/rMx0rrffkhevRx0P4dfd91oPSfrklI+32WP/Nn/rxFkA7C25vFKX+trnkbmnGAVdJTUIYDVoUTYTqMtcXjtS+ufLWmgW8WamTp4xGBlt2Zv93xi5flj/LTj9M/m/Y5NclxWu0BXZMVM+FCnjwPK0ivmZz8Bk46Al6BT2EpFOaC62rMTd5or1ftNa89UFfBVihNuekM3eHNAlF8Vf2YsvWy8YolXR3Y6NmBXa5j9re02VK3mV+Z3ZROam4208uC5q9qnSTlv9YM0fogWhdE66Utzh2tAXKazZ+RzX4+OK70W1HTb3eaHd7V9TV3RzdlxescdzJMhXfgXVhLuf8B9uUL1aEGnC5/D86GhnAyF1orX7TfofY41t4fN6MNu6Vm1miucZPVp4+s3XXt5to3rGOud5OtU+p6rH1K1v2RHksNvyOf8i63J/myzoc+SfLhhXx7X9P8x/8/VKfwnJIjmoc8HH5WPcaWlFYMTn0mUANGwvPwIrwF78BsWAU/KcbEwSrC6XAvPARP' ...
'wi+Qk0JaUD4bHAjvqC2GBbAMlsNvkIsCnBtKwwFwOJwE1aAu1ING0BhawjVwI3SCrnAX3AePwxMwGl6A8TAFPoSvYSFsgu8hH5XrbDgHzoOLYRVsgI3wK+TFbuaDkrAfHAY14Gy4Du6E++AJeBGmw3z4DJaD9mzXPuzaG1z7fWtv6Yz80f7SlaBK/mhf3JPzR/u03wgd4CboCLflj/YS7AdD4Yn80X5yz8IEWAS5sNv5oUCBaC/u4+EkqAbtCkR7qj8NM6W9C0Z7xl5YMNqvsVPBaA/5lVAXI9MW+sAseA/WYosGp0ftsffR67nr5ryx566PVb5yB89zBa+lhUONrt+H4wPKpCR0vWto19X6vevtXEk+z2e/CzV5qLd1Lb1TMo/xD993re8aO/yeYiHC0yFXStbaP49dW87gPnPatYZjHRpbfEX3/GKOBK5dHwiuTdrJ9auuaUKOBK6B/X7i3++Xklinys/h9+bHeM3wfPD2sWNK5rEaoc+h91yTq89D7Vm1oG1tHDu2n3tC8NqfT0jyuY4lvzh8Tz6y47EpxVL0uWIrfq4GwXN9rmOclitxjtMsDuP377/1z86wz2rmSlyf3vNj6P2awWv/vr7raeK6oUHsvOE5z82VuF4/5rn2GN6rH1P3q+/7nE+/Rx1X8aQzcmUuG3798e+fYd8P0yR+X14O/bjx9bTk3yv25/e5xWKB/r4emxdMoGsXinn1KLDr6zfsyFdK40dHql3hAA9z3v058AEwrlC0X7LHUxTTuD2IMTxhsYUd/RWx68jquj0mkUknp/xxHIo4gfQ4CfKRHidC2wKJ+hOW+6yuQz5dVtdRM8l16I0cKf+3OZl/p0IteAKeo9C8ArPgE1gJ6+BXKEDezCHNVkJOEjA/7A+nQEO4AG6GHjASJsAbMBfmwxJYAT9CMY0fgCtgPXwPBSiDh0ItuAcKqF8FqsEpUBduhk75o/2jn4HRMAMKqg7BAVAdToG6cDVcB9PgGxhi' ...
'+5kfBvNS/6j9Rgb6brbFI0N9906g1VynVTNdJk12g+mwEaa7XjHNNcd012LTXQViWks6K59pqxqmp/KZZjrRYozHBJqoWxBflO/tuicl0DwVA91zr/nhF5vGUTxRvmCN4P61robW7NR6nVqrU+t0KgYQrlmnuZJa40LzJbW+heZLaj0LzZnUehZaq1PrlWtdTq1XrjU5P7a4wSKLHfxg8QO/f8211DoY+YP5lppr6TrRdWGtQAv2C/TflOD+Swf3f2oS3RfawG6p/yw//z2Oux9PykMjOA+aw8VwGbTNFc09vgHycXF14TUu+Bs4CD/8KKgEp0MzuLBwFM/xNsBjBqE/EsYP1EYo3uNtQ6iDwxiCr6uVzJePo++Evn3BwsnZ3v7lzzofBiXJh675977v+B//bupQ4J6GefAVfAtr4Qf4PUe05uW+UB6qwplQDxpAE7hkn2i8bGe4Hx6DVA68P5wD7eBm6Aw9oD8MhXEwDT6GLbAVfoN9qAQF4GC4E/rD89Kj8D58DgthMayXrjOHsyikQWU4AepDA2gBV0EXGAzPwkbIQ0XUet7HwLUwEKbCJ7AIVsMayIGdzgkl4EAoDyfDKRpnApfAXTACxsObsEr9tXAtFbsfvA1fQw7q83FwrTQzVMZeXw4PwINqu2EsjIPX4B2ojD1vBW2hHdwIU2EWvAMfa+952AhbCyb2Ty8N5aACVCwU7aV9GpwNjeFcOA+uhHuhLzbqYXgXPoXjMFjVoSW0gQ/gYyioNQuhLk5hPWgCF8Et0Btehy/h8XT0S3rk+8rHD/c1KpWSeZ68tw96L+zjrpuSfH0m7VmkfSZaGy3svVwpmWMRjsbyF7PHMPbg8+k0xl/jKX1taP3e15325x5fyJWSOV7gsZCcwbn9UfPsNDdAaeDjN/U6Pccfj5PPzpPfjtU7eBRhLEH9FyKepu77h+s761ExdaE0UmxdtLB0mGlp4u+3trTy37QOnrcIvtfE0tM/E57G/h3h' ...
'6T3W3h9rvxllr58LjqF4vt5TTN/7AfzRY/3+qDZX7a/354Tf1aP6EtSn8HrsedjX4I9TY5/5cfxY/jr8bbzPQjHRd+1RZHVN6sNQ34V+630Zr9tzfe6f+fve5xE++nM/tjRN/Fr993680+344Tn9s6nBdQuPP4TprcesrsPniOo7muuieaP6jfrGdG161DwYjT329/11+Bs992P5OXU9iolo3qlimbWSvOfva17Nyfao11fZa41tC/c2E74mqq/zGX+taxycvufXOx3DF4/gB19hOB7iuj+HzwpF/ZGKmyue7LHa97KJT+yJeain8KVbMB53p0b1yPvO4ud5IZu4w5lJztP1v7jDDqnNv9NgJHwGC2EVrIefICeFpRQcCMdCdRgHk+B9mA/rYRsUJB97w4PwBLwEM2AezCcv1kAh+aRwCNSCZnAhtIfOcA/0heHwPLwOb8Jn8AUsh2/hJ9gKhSgQJaEd3AQ/wc9QlPJbDupBfbga+sBtFJZH4WP4DprR0J1NHZsOS+FxyvsiOJ4C1rRQFLPZWW0aj+2EcY2stOcc05O/W8xnf9OQ9S3mc5XFfLpY3GdwLPYj33+2+f5fmbb8wfRlXosBXWt6cr3pyUNNQ9YyDXlPEq2oWFBF04SK7bSycVLlTMPVsvTRWlO+DoPmemq+i9YN9TVDtV6orxWqvr1XrV/v01jcS+uCak1QXw9Ua4FqHdBPLR6mWJjW/DzQ4mGKhWmNT+1hor457d/me5dIY2u/kilJYmObLT6mfUuKWXzsWouPbbYYmdYF1diLM2z8Ra9g3umHNrZb47rrBjrZbemxpmv/SXGPsRz3aJ5cCBfBpdAOrpUfo/LABR0J5aGx2kMu9kA0+JHS4XAGNILHuKmnYEyRRDuyNfCZPLaitiWMqyiW8pnpf9f7yeIq2cU8PM4RklW8Y2CRBNvbj9xZ50OzJPmg+OLe9ov/7cwhwb+RBqT+N4er4WboCQ/AEXzpArgM8pBBN8Hd' ...
'0nLwEDwMg2EYjJe+gkWQSt4dr5gpGT4MXoR9KI/7a54odNHcFjK+A9wED8CD8DQ8B+/DHOrzxxonDqvgbup1d+gHz8MYeEV9TBSmm6Aj3AwPwApYCZdSDq+GB+EhGA3PwcfwCayEb+EH+BV+gxIU1pOgIdRDAzaERjgwV8Aw+B3a4TgWSKOdg4PgUDgaakArGIVmfDE98sdKpmS9Fl7ot8pnkh/kYze931U+ks8VdJ/SbUroS8Z9Xp07XG+mgl2Lzy9UHFboGlKD1y2C535d/lqE81yes89CP0+EvqDfg/9e9+Lf1WvFd/2zuhbvVZ+Fv/a5lP6o92WLLgiO2cDiUWfuk/l5eN2Ox5b9Ue8p5iwUi24UPIa/axT7XNcWP5be82O5b6P31Cfj/k3dwL/x+w19mbDvpq75LX58j3fHX/t55esoLt7WHt3PGWZ7GPij+mPzp0XE01543ObvXIfgSQ6ygYrxHpXkUNV70uFLOJCTLuVCVsEhXPtRcCsFuXtq1JenGJv6xtQnNtViYYp7xWNV7uPsyt/ujIOtYGnsx5mWjR91VpLj9P/Pj/pT1OXfJ7AUfoW8FKo0KAvHw6lwPlwM18Pt0A8ehcl6Tt0bBM/Aq/AOLICPSP8vYSlsghJkSknYD46CE+EMuBgugVugDwyAZ2A6LIDv4Bf4TXFqCsCt8Bv8Dnkow6lQFo6FRtAYLoMboAcMhEspJOPhIsr7HChHmV+mPl/K/BI4nALVCZZR0NZBWcr9MXAwZfD4tMjf9DY/K/8yKy0gvzMr/1Lt/nxr++VnyseUr5lqvubxSfzN0NeUn+lj9uQbbDLfoJ35kz+ZfihqGqKc+ZX1TE9cbZqij+kK6Ygjrf9c47TlXz5pemGraQbN09WaCJqrq3URrkuJ2nD541ozQOvmZDVGUmv3as1erderdXq1Nu9D5peHYyJ9bo/m9WgPBfVbaP8E9Vmor0LzerR3gsY/at8Eze9RX4XGPPpekBrnqD0g' ...
'p5ofvjzmf99k83s0fjGXjV3U3grH2LhFzfVpZeMXu9k8H82NHWP+9//sbczm3pzE7h5kOmdX1wnYWZ/pKQ7wIVzDix9UPzj4EXC04pDQkAZoMBfzJDxfJGpD3M9SWxL6WvKx4j6VfBfftyWZb5PMj/n/Yb+rTlzEcHgR3oCWXFxnGALPwwewTDEY8rwp+f0QNzIFruJ+u8JQ+BK2QUluuho0givgdngZbTAJpsK76ZnXeVK7VyX23DWoz9dy/eh60D+P60PXkMoj6W3liTT3teY7u/8sGpvfHL6/1HwHjyvpPfnQ4XflV/ujfy79PiE9OtcE00Gtssn3kknyXfN4d0UHZcUojreAJ5v2iTK5FyfsDU/BDE64Gs7jXh/hPkdzgdvgN41p4H5egwO5iUupw22LRvHGMHboPp38uDctxqe4nHyt0J9y/6lE4Bvtyb/t6bxP1ulcNlk677P3tUdIM67nMugAXWAADIGvYDM8Rt714yZGwTxYC2W5kdpwBwyEMbAOtkEJxciwXWlwFFwDfdXfTIKMgAu1bgH59KbsGgl4GXlyDRySlrXeUex4pWmeTubHf2QaZz/TNK5jnjH94v3l0irSLWVNn/QI4rrSI+qb7mp+tdbA0HpDajeyGifgZVray8uz9hrS/kIH5Y72EtJ8V811HW3l/BfTUIVMN2kfIe0bpL2C3M55XYiX/YN3Y/+6rNqpZ/ni+3A2P36Jg+XhnHkLR3VWbZjarrBOersTnw+0/bqy8Q9OT3ZdufZ+HOmfyukk1OewCKZJq+WK+qUGwutwBwndQnkA/WGCYg+wFC5HF82D1ZSjJpSj2mTGFdALJsNU+Bbakc9dIA+ZVwdaQyfFZilr4+ENeBM+gq9gHxq0dGgJvaA2Dd0ZcD60gGuhPXSBbjAOPoJDaRgrwKVwNcyl0ZkHS2ElnFuKMg+XwhUwBz6GRbAUulDul9CWrUmPylq4LnLYBhezsqh22/uTvW2vkJKY8+ZteTg3' ...
'IIwNeVvu7b+35cvML/E+VvkpxwSv/fNiwTl9Da13ciTGKVQIjhuOGfDf+3F39FprqEj/vZIe+ZAfGvIJpTv9tZ7LZwvfO8t0qN5zn0z+mOsqJ/TP9F3p1vC3eu19z359/tqvM3794X0ss8/Kxr4fvu97e/qj7+/pj77Hpz/KX5xqGm9X1yXZXc1TgH+HQ214WtoENsPRnOBSuAzehjWQg4t7XuOd1Z/BBfcqEsUAyprvP9y0sHz4o8xXv9j88+/ML3cdXNJ07u7+bV/HK2XX9534hHxYFOR1eNxdWX9+b2ujXWVBjmj9wcLcw1GKm0JO7v9Z6MuNPgtvw1fwPRzJDVeEM6ENPKi8hVnwDqyHXCReadrlinAjDICJJN4CuFv9reoTI6EHwDjS/iX4HJbDaRihs+B26Afzsb+r4XzsbDv4BFaWSvTpKx6VZnEo14Bqi9SHMj6mA0uaFlRMqbNpQulB9cd/YbqwWEwLjrc+dWnBLtav0TBog7zt8bbmWmtf5lr7ca61G3OsvfA2M6x/KRYbk9/hdVHzOrU+idYmUZ2sa/VyoMW/ZsTqZwkbO6k1RzSP0ttbzaGXn+L11vfg9ev2PZh9fOE8a/POs7buY2vjtteLbOxUkWT1ImXX+3Q/4EA1OHBNaQdOtlBj7rmPI+BYqK1x5NAEXuHkUxWjSIv0ovsAbrNCfRFqSNf1XdISmvHPjDX3mIXvP9s/G3tRJUm6tMq59/XbX8UybnS1yjjlujhvXAS3wuMkwljIIKHOhYvUpsACjVEgoUbBO7AWelNmB8JTsA9texrcBk/Ac7ACcpDQBTROA1pDT3gYOpA/15Epr1C2Z8Fatbc0opPhbMr35fAQDILvYSRCajx8RplfDxdQ1q+FT2E1dFJsJCOh0+J7XYQxmHAMqa+37X143l/nOsvnpZUIvue67N0cf9R+vrbdZdbPdI096nXYj6fjeF+e+pvcZ40/Spu9mh75VkI+9LQAf1/PvT75Z/LF' ...
'/POzTc/rfWn6//nf+TO/78+l9x351vq9GGbXNsyuz681ft3+/BFjkPGocYhpcdXLXVmP8s/qpzP44RU8uQuG7RP1PelkXaEHJ5irMlkk8pMus3iFYhXyjRR7kH+kOIP8nU47oYd2p79sg6WdH+f/ks45k3/LYQ205T66w5NQhDQoDZfCHTAJ3oevYAYJsBWu5OZzStPAhdAaukM67WxljZ2CB6EdCbcRplK4+pPAL5DWL8Nr8B1sgdOp1PWhIQyAJ+Fz7M730AR7cwPMhfXwQFo0v1L9bhq72MxiXwNMo4X2NdRvL5peOzPQY25zz7F+McW8KpqGU9/Xd2Z3GwXa5hXTZWsDXXa2abOHstFmspmqH94WhPVEYym1Z5HaQO1LFPYHTjMfRL6HCmaJ4Lq7JtGUV1h7oXaiZ6AlXzUtqev2eRTnmJ7UOJOsbP3AtL2z3mF1Dnwq1IGvOeH+tGGHQ0U4Dc6GR7mwJ+A5mABTYFaRzBp9bqw9TKabQu29s2PN4v01NbOJp9VKZof+i6dt59McUV9XGi8awQ3wPNxM+rwGj5BYg+A9eB+OIJEbQ0u4Gh6FD6CZYhzQF2bAV/mitY4epz6Mke6HWZCDdrYMHAeXwA3QDabAHFgPP0MpMvEoaKA5m+T9SMVZ4R1YBss1z5KMPxbqQwuYAwuhKBVjf7iZ+tULJsEXcAyipA5cBV1hJHXssWCd93A9jF4pCZ0TXwcqvreXf086Jz5PJ5yL4/NwXG/5fJzWKQnN1TolMf/Gx2WJsSmJcVdjUxIaTscbZe9rnJb8FPkg8lXkh7jfEj6Gn/e3/jb5OB+YVnbkd/v7D5l/7b61Pg/ru/9G342fz/0nfV7T/O7wt3pd0z7Xc/9u/NqF+1k1gufyv/RZbXt/R/M/ltl7Ze19+Wp3F9j1/Y6y02Zf8OUt/Kg8X57MQR6kbO/Hgb9Li+IdHsdQTOI28yWe3ME+ZbrOrtn0nx2W5Dob/UP10lz+bYQylLX9' ...
'4Hy4HDrCnfALN3IsN5AqGwOXQ1u4ESqRIedrbg3cKs0Ag+BN+Ai+hSXk62Oka1kSqTI0UVtEnk+ErdCAitNYvheMJd3XpkXjizQ3Q1rM7eKlZhulyzROqITpMLeFF5o9lA5znSZ72M5s4ojALkqTXWK+o9u4F0zjfGe6zDWZbJT8DLfTmm+r/Z20p5PG62o/J8239TJWMrim1nZNPtZIY4s0Dlc+gcbhqjxqDK7GCMg2e9msaHNGXS9KK0onNjKNqGv6Lm3X13nZkQY5lX+n8eMG1OdBnGQEjIZ34MG0qH2SHo7rE+lc6VRfhy+ZZvA4icbOZHXd1ye5bq0ftrfb6v/Ydc4iMw/hyVnQGibDbFgEaaq3cBgcDidAVfUBQS+4F/rCIzAIRsNz8CpMhPfgffgMPocq6iuHR+E8CtTV0AeehLfgS+in9ZVkm2AUPKv1geA9+Ag+h0rUx8vgSo1lg85wJ/SBZ2AkvKwxATATPoJVsBp+gtyKL6qfA46E+nAdXEK96Az3wizYBMWoFBXhbGgOt8JH8LX0NfV/PzgbWkBHbEBPGAITYQFsg/LazxDaQRcYB2/DAsTQj9AUQdQR5sH3UJi6uC8cBdXgPLgY7keTDYChMDI9sfax92X2DQjXLQv3kxO+xpnHv+LrJ1dI8vtewbGl30I955rO42tNUhJj71ukJGJd0nAz7X2fZ+3X1CJ43sSO43Ov/bgtguOGGtDnDvgcazEq5Y8aUPcjP06+mXw5+Wfy5+Sjhf5d/Hmy72u/Wt+z1vetFf55PN4n27s9jpEneq5Yh147YUwj7lvoN0XMtnfPk3jtn/v3s3o/jH/UsXurni/zc/+unvvv9ZkfU9/V+f31qcH36gS/rxP8JjxWeI5TY2ks5D+H13WavdZjdfs8rl/jOnZYoGVbJdGzHrvMKpbjcwL8mmYVSdyP9ocSj/3N8wJWcJAlpOW3sA42c4IF2LAJ6lOB/biY7+B3OJJ7O6VoFEML42eK' ...
'd8mPdF+xSBKfcFf+tvfv5sw6HXzdyDAdDsq597X1nuJL/q2EA7inw+FsaAJt4RY4gIQ5EI6G8lADroQOcDMMgCEwFF6A8TAF5sDH8DUshPOkTzWOmUS9RfUIxsEcWAk/K6ZA/lYiAy6A2zQ+h3w+jAxaC/nI3/JwBkyCczGIlSjnN8PD6ZGvsThH5Ge4Fjjf9EDHLHRAM9MBbU0HJNMA8fbffZas2n71Pav/KGyTO1tMQ/NDNfdTc0Q1/3OC+ShHWfuotlE+peqL1t3RXnfa507z97TPndbf8T3Vtb+r9lU/yfyma8xv0p532u813G9de+Bp79dw3/XGNi9B44o1h0/z9zRvT+OKNXbK66jWnWlsc/OyqqvytxoH9/HAbuxDt7MxzeWkyWrYBLV5o67aJSjISdLgAKjCdVeD74tltkOhTgx1XW/zM+VDHpKSWMcm2Vrg7ouI/+1XnPu/ebL/NAaR4I/BUPiRN36HvGREP8Vu4AOoQqb1gdfkI1AOGkBTzemHfjAIhsIoGAuvwRR4R7EK1Wk4Mz+6HRbC++j8BfAt/K41/6hPl0NftX0wHU6kgLSA6+FOeBCWQyvK0x0qs3ALheocymJLGEo9+w1eQJTNhMWwDYqgBRoiZs+DZnAxXA7t4Aa4E+6Hp+B1mA+/QblUfAatL0i93Q/KQXWNO4ZL4CGYDv2p08PgJZgMs2Ae1MmgzcjIHGMN46e5UxLrKsX32lTMrW9KYm6tnsuXK2aPxe1Rv/N5uBrz2y8lWh9Jx5e2Dte6dr3u+tvfvzklsYaVz3t1ba3zKSahGIQeHb32/ae133C4B3W493BW7y8wv0g+kR8vrqkVo33Q4hqKg/n4EPlPA63vRHErpUMyFE9x9HtH8TO9d37exOeKpckfkd/7rj2+Z49+z/HjnWZxNreJqcF3U82H9t/r0eNxHuPxx/g8VtexsrEjLUYXplf4XP5lR/Mrs3ruujfMOz0qbRVzTTX9K5+zsM0J2ddi' ...
'gidl/H37pm7iAF2kqzjhPfAt/AZHkA4nQxu4Q2OnNL4gLYqfKlZabAd++1grRzv7p/tun819ezsb3nfNlD+uiXwTtuQu7R0Pj6Vlzr9k17X9vNno7uOTnfdfpLudR/n3OAyD7+FA7vFIaAhXQTf4KWeUGPngExKiEolWGarDLdAfJsPz1O834AO4JF+0v0herSMLNRQbgluhm8bIqq9WMVNYA3kpQ0crPg1XQQ9YimHMI3umPVOgOXSCnjAIKpOvt0h/w1K1FdSpR7iHwTAkRzQGQrF/9yvcp9A6kVojUutRqN11H6OK+RbeBj/JfbwEbwXtq7ejvr6Q2k3Nl73D+g7VX6g5hppTqHmGmleo9Vi01or8BrWVYTsZto3lrN1Tmyf7pDYv1A2bzE/Smhq+JqbqcqgntG+b+0onmp/UDybliXTDa6YXNGdB8/h8fwfXATeZDpBvvCMboT0xdT+NuPbz4cJs7ke2ZGD6ru97tTOavD7/zoHG0BqugEIcvDjsD6dwby9zIZOLZNbv7otWNd0lvSW/0P3ArPZFTDbXU/epepHVfbZJcp+t8ux9nfofyTmefyfCZ2TaOsUhybBDFauD5tAOboU74VEYBWPhS9gAucnb8+ESuB22QnHK19HQTH2M8KsJ0TQoD8dCQ2gL10B36AuPw+uwAPbBHlVQPF9rlsNlWs+cSnQBvKGxwJTJt+EYCmQzmAelqLuz4UvIQR1Og0bQAu6AnvAjXIMmulN9l/AWzIalkEadLwtV4AJoBR3gS9gIW6ASdnsJrIA02uCDoRW0hodhGCyEJVAKW7E/5CiDToLO2Io+MBp7MQXegfmwGFbBT9AGzdQ+I6Gvd2d/GR8z0T4l8x4zHqvXd6X5w71VXHeEe8KE+8H0Cz7PY9/xfoNk69h6jECxpvJBDDafxWDPsBis9kwJ5zXpd7p//dbH3eo9H1+r90MfQnErP0c+i2ft6LXiFkJjaUW/dNsz3HwEn/sk+6fn1TIS' ...
'ttTjIaJ2rswxkvB53SSf+zEU5wvf91ieYit+HMVa6lrcxd+va+/XtvcL5sv8Xf+ebLx8ZMX/lF6eF1UK/zE+7mnzmD0fYnFBpY9/tta+X95+k8/eW2L5qPcPDuKI55r/sbPzq75LjdbhCeOQRcy3kC892Xxl95PrZPw9+042pQI8xQmehhmwDJYrpsnJfoUeXMSVXH/nolGs1+O3U4J4rcchwtjDzvzpPltlc59uA8L7jK9rmo/EOKBgVEm9LCqv4ucZnjPr81RNch75HXtb9/+VHMX9VYFq0Byu56a7wzB4GebBN7AFCqpuQx0YKY0Ks2AlfAu5MMTHQ3tYov3PqKdtoLD8fKgK/amnH8IJZEYr9SvC1ZSXe+Az2U/oQP0cBr9BJ/KwLzSgneoN38Mq8rgchrgtjIIVcDgG+lxoAi2gT+nIP3ItIB+pXdDmq73/KNbmu680wPykF4K+CbX35a19V1tewdpw1+Rqx+Ptt/rQtXaJ1irxNryRtdthm51mbbPa4yXWBreytnehtbmhHyK/Sn6f7y2kOqw987RPnvbI07548v20H57vhVfDfMBkdT1co35RsEa9+4Naj15rxWudeK0Rr/XhQ7uQ7N58zGUdG2O5qUSkLw42XTHM9IS0ROgzyl9UPa2ZI+t6WjxJPdU8sJ3tD0jG2xxnJsyCNrxRghOWgePgBDgJXuaCcpMWL3Ghb8AMWMY9j8COL077o5/umjH0ud2+hr61fGjXU+E407jvEp8TFo5rUr+Cxjb5+CbNdc8qHbsnSUeNn9zb+v0//lmczL8KFJTOcD88BxNgFnwN26CUYk1wFhxCgasI10En6QN4E+bCN/CdCiR1YF+orn5FreMBQ2AM/KT1qyiH98FMWAi/wIHYpkZwJTwCb8AXsA0uwl4NgpfgWuzVB7AZilHoj4aacA5cDvfAetgEF1H/BsBs2CAdSaW5FD6Er6AQdm1fOA8+hC9gjfQN9awMVIaG0Bxuh3tgPLwB' ...
'zTBUl8DVcCN0hu7wIIyBV9RPoDkrsAnyYiPLwCFQC86HS+BOeAyegYnQGDv6DSyHdVAGO3oQVIZL4HK4Bh6CoTAevoZvYBWUxMbuBxWhJHbiRGgGd0JfeA4N+g2shp8hL1q0NJwC/TJ2fn8P37tjZkpkr1qn/Pk9PESyfTvcV3T9lzMl4c/5Z74XR3wfjni/UbjPpe7D13vQfWk+ocatKzalOJTiU4pFKS6lWOjRFgMNx+HkNT/wdPMDe1gfhse3to/vzxWdW6+9H0zvVbL3lManBH6izu1+4uQiwTirwpGfF15LXovN9tiF93U873cKfcjQb3zVfErFcatnRG2cYs9XBDG81hbTU2yvfuy5f0e/U0zav+/vhzHBZPHBZOfa32KGhfJlfh7GEv378fPpUTGYK+xR6BxC6eHfCZ/vaFxWmL6P2eshFjcfFrw/xD5bYt8/2D7Te8vsvbL23jDLqzV2rtPteEMs766y8qc4vPuljxTN/Nz900Gx5+6nPhp7rn4y3bfwGP5DFuuZEsR6FOdR31ibjL9u38+ryY8uHPRt+FT2mxMdp/vFQDySFvWB3G79G4qnefxMsaqH/0R/13bdmc1150hy3T6P9cSCUXn24wzPZlxH0yTH0RqZe9sX/DdTlbJRHU6F66ASGdAFBsAYeBVmwxLYh7zYF6rCOdAR7oWnYRJ8DsvgZyhCJr8D6yA3uuUQqAmXQncYBuMgNxqlJJwGN0AXGA5LYb32CES31IErtaYaFKc8HQEnawy31oqg/g2Gz+AnjRWlkF0F8ynfS+Fb2Aw3UiCHwiiYC7fRaPSB/jBC83wx7r1gIMyGH6AN9uI72ARH0QDWgCuhPYyESbAc1sFhNPgnQlN4HGqmJXxs6cTLd1IrxuMNH8T81vF/Qi9KG3rs4UqLPzxi2nCJ6UPFIi6yeIT3C8qv/dY0oMclNgSxCdd7n5nma2gar4NpvKtN03UyTVfGNFsD02sbbcyNtNoq02nlTKO1' ...
'NX02yrTZCtNlHsdQ/EK6zGMz2rdH9u+4XMn3yFtsIkr74WkvPO2DdyP0hCfg1SSxHNlR7Xenve60z532t/O97YbauKV9gv1qr7O9aofAYlilvSoLRPvSti4Q7Usbxnqkr7Umv/aY0/5yWndf+8u1CdJ2WSxth1na+tyCvja/oLbNJehtcwm+Nx3sGtj1r2tf172ueV3vNrH+6Bppu77O1e7GGC7gXxNoCl9x0qKkS0koozGT6r+EClAHzoeZXGgB2rAnuOZv0jLHKNQOhrGJmoGP43EKxdjURrq+j+/xkdWaMuF864WxuEKrbNq385Kk27H/jVvco5TnXxESuQM8CqeSGXXhdDgDRsDL0kLU4dnwEcyBJbAFfoQmZNYzcBD1+GjoA4PgN+3LTF2eB2thHWyCzdCLej1e87XJ9EHwKAyB4fAmrILV0IZy8zN8SWHJoH7Xh2awGipRll6A12E5lKB+XwkPwGDYCFuhJnW8MwyGp2E6rKWuV6I+Xw0vwHdQgfq8Dof0eyhI+UyDslAeakEjeBqmqe5o3DTkQ6emwuEZiXF+Pm6wdUriPfme4Rzs8P343hjyTd2Hjfddyv8sY79zXzP0R+Of+Wsh/1N+qMcbFZecYXHzVhY7l3+p/kbFIduYT9nG/Eg9+m/db/Tf67fxx2XBcWYUybwXh577OETZBsUP3B+UPVF/gvoR9FvH+wyOir3vfQj6ftiP4J977FWUyJd4HT9mdsfN6thx322Y3b8/LrN+VH/dyh4vC/y2e4LfZLX2j/f7+ZjD8DqVtooZi5LWF/iNxVxKmx81LSVrO5s/5Y92Vn3Yf6bf707F/jnBNjiU66wB7WEf6t1KrmVbWhS7SxYH+y2Idf+ZP93H7qyLuJrzXZGWKJPhcVtlM27n8iTHPTbP3vdF/iPBsdTPGjmj8ZolyKwToCPcBQ/AYzAOJsJcWA0FyciDoSY0hduhPzwH02Al/ArFyev60AB+hCK0eUfCWXAV3AtT' ...
'YS7Mg281rge2QSkq135wgvYsBO3L3htG5I/2dF8HP0Be2sSSUBXOhA5wK/wCR9NO1tIcXY09xFY+oXkfsI/GFsCNsAK2SJ9Rrw6DE6Au3AQr4Qf4GUZS9j+Fr2GFtBj19Al4RmMRMMofwefyOWjAqtOQXQ8TYS1UpX1sCeuxQ4dpHSTooPnzsBryYG8+TI80RVXz46QtKpm+cD/50V3wlcP+VdcnWfnKk02nzI7pFPedj475z4MCH3qR6Rb50dIulc2XVj/mavOn1Uf7cDa+tHS5tLjWNZI+lybX+kbS5fNNu3xrPvYL5mMvNx/7AfOx65tekX/9nfnTV5ofvdz8Z/nOa1MjjVIj0Cc+llYapWIQryjOtVTOFe3H1jVXtJ619mHT2oVam+djWAa5SOcD4CRolDsa46Y5KxrfNjkWszgTzsoTrWeQlzQ+DGrD5dDT5qp8DJ/Aco2thK1QgDROh0pQDzrBPTAURsNKi2fk0joqcLzFNa6zuIY0pMc1pBm1X5vvP6H92LSmttZKVNu0KWifjgvaqKWWF4p3DLW8mGt5oVjHUIt19LJ5L7Oz0Y0tTDtqT7eaQV54G/jubuwHnJX/V5/7fISDDodnoTfX9lBq5AuG/p/iMoqxxNev6Mj7d6Wa/5rN+i8HJbkuNbZ723c5gItaSllaBtO56JnwLjzDfS6FotxYA2hO/s5QPIX73QJ1ybOb4C3YBLU0VgCBXAlugX6QQZ6dC8/AmzCR/JsGn8ARaKqqGZk1fKi5fb6Rzz2S3y3UB5LV/HfX3HNTo33sZhbJrJGliQsGY+/Un6/4o2KG4aM43/z9OobrUsXoFJurYTG5SRaLUxxOcYEQaUxdg2IFoqDpSvlE7u9sj09nU559LGZYbna0vtHvGs/AgatzvZfDbbKVnPO3tCh+GfcDPZaR3Z+uUxeS1XWenOQ65+Tc+5pmb1CZ+64FpUmQQ+AWGAJfwEYoTuIcAafDRfAAdCNh74ZtUIpMrwAN' ...
'oT30h+9gf2z5YVAHmkAvGADj4DXYDD9CCex6GtSGBnAb3AF1tR6JxgZSnguQobnJ+9OgNXSDn+Ar6s/TWgORcn4p5bwH9ehLyKA8H04ZqQ8dYQysgbyU59fTE9pRuvEA042P7UAn7kgPLv0T2m+xjQGT9stp2q+CxUAvNt031TSftJ6vXaR4n9ZKXGl67n7TbhqLLX2mdkD27FDrk3c75n65bNlxppVLcqyDc0Xr82kd46zGuksXy9dTv1k4jr1BMFd1BWTkj8ZXnGJjLHpYPOgZmBDo3YKmd6vH9K50rmy41jrW3hhxWyAdK/0qzfqR2XTt6ah2T+PIXZf6PbvtmJS+6+NDwzY3n9a34fzHFY9slTS1tLTsmsZM/Tcf+5/L7eTdzWTO6+TZNJijvFMcAvKSb6XhADgWzoHzNW4UusIEOI88bw7XQVd4Dl6G92EurIdUyuR+cBScBxeqXwyGwSLpR/gVClNuD4fjoB98ofHGsBl+gd8hL21zKhyoubzQDC6EDnAbdIYemusIQ2A6zIfPYKPmqsIvkBObUAL2VT8btIfOcB88CZNgHmyCbXAAdekoOA8uhkehF3VoLnXoW9gM2+BENEBtaADNMxLrIMkXlQ/qY1m22BgE+aRlzSfNY5/LR/XxLuEch0opf9y7JVxnyce9hONcNOchnPdQxcbZ31wycU332fWcEFxHXXvfv3N/Ft+5P/hO/yy+o/ezm7O9wD5rap9rrmq31Egb+txr6XSNkfF52atN90nvC48b+rU8Zs+HmO8/zN7bYu/5Nfr3/XGLxQ1OsN/5ffj7dYtm/sxt3TMWL1CcQI+9g3EiG7MYM6JYgo8Tub5U8vEjijP4mJG1pZKPJVEMQhr+JtPu4fO69vot0/fS9XpfbYPiFNL0H5qG/9B0/Gqbi51nL+5XU4WDvsXBVsHv8AXt6JewTv2mGkeruaTqhyPv9+cib1dMh4vZwH29kBbFusJ41TyLRYVxqGfMLypq/pBi' ...
'P4rjPL8L87fjf7sbl72Ua+lXLFEuw+N2zZn1cU9IctxG/1Ldfhg3OpMbXAtlyM/D0VANYCBMhDfhJ8VU0FD7wllwO0wmzw8nIbuTrpNhuuo4ab0/nAg3wBC4gHrcEl6CT+FHqEf97gm5qVNnwW3wIHwFOalXR0JzuAuegc/hdziUencb3AOPQGnKWS24GYbDEZS5DemRf/GcjYOR77C/+Qe9Ar/gC4sBaezF8Tb24nbz70cHbbna8NJB290paK+fszba2+fzrA1W+3tp0P6q3U21dvY2a1fnWztaItZubrJ28jxrHxWDU9tYNqjL8oXUJ3pW/mgO5yv5ozmcm2N+jnycsG773m++59vxwT35fm++v5v2+ahlY3v9nm61e/rSdMSBphs6m074zHTBvju4J/lMa3Zj3bYdjV9IRjX+LSTdFsEmyMMJ8sIrmnvPiTYqj7nne7i+jfB1WmQ/s7KZ0uvuG8of3GBaxuc8JMPXVRKKj/mYhe12Lps4Qu0k6XBQrr2ve/8p1ObfwyTKPSRgT8WNtc4oebMOTiKNz1YMHMbBFihOPl8GD8NPUJryfS48Cs/DQlgDv0AhyvlhcCx8DaUp3wfAcdBCWgIeh3GwAIpT1jPgGLge7oB+8ARMhLmwEX7VPGXKwJFwLlxkAb/S0BjugkfhbsrHvVqTgvryo9aAR1PUgvpwIVwB10PnjMQ+nh2N7WPZTQOrX9hjG92CuGDYd+462fvms9K9rWPH2tHrndWt8oPdF/7SYi0+1tvHePscozVB7FJzhfWZ4kxh/EgxnmF2Xa2LZh4H7edqHXwev5cwBuRxID3Gxy7HxyzHxyrLB+tgPlT4/DR7Pd18MPlSet/75r9LTTz3WJPiS3PNZ1pjWlNxp9rmOzX/i/vnU/nhD1COH2ms1Xrs47m0N/M5SXdOPD4tivUptneExfQUr1PsTfE2+ctjdqJ/vmY295EjyX34uOfplrd+nBey0X0nJjlO13+p7gv5mZuu' ...
'wM1eAfuQOMeRTxdQOFrCdMUaybP62n+bBJxCWr4F70Bh0vZQOFVxKnhcPhx8AtugKXXkYtkLmAqLICd15yy4B/rD+5CLsn8mLISClPsjoBq0hN7wNLwGX0Be6kZZqAK3Qg+4Fx6GUtSPmlAPOkIP7OcraVGMubjFll3nSuMebhrXx5OpT8c10syYTvI25IagHXFte1lM33p7Us/aFLUjhwX6tnRM4z4Q07lqQw4N2o/brA3ZaG1GaWszbrH2IayH8vO2x8ktHv6GaXfpdtVL1+qzYnrd729IcH9NuJeLikf7v70uW6zYZDDuraeNefP7+9piS2H72CPWPuZM0j7eE7u/WnZ/agNfTPv791HM4N/18D3peIbWdYD60BAawSIuoC7tzIvyE6AT970oLbKJ0pmyhcm0pmyj9Kb7TvJ77jXN6GNds5pHG/axqn/VdeOu+LF7W6/9Fbyrek1CPAvz4RnSfSS8Aq/CTJgFfakHT6MHcpFYVaAqXAjNte6W1reFZ0nrFTCWOrAZilHmB2ltKtL9YmlByvFYKK/54JTTl2ETbIXfoRTlthpUhxrQCNrCdTADbifvctM+l4IMKAut4Tq4A/rC4Iw/7ptYLOWPa8j73DxpuEopmdeJrJSSWMPdf989pv1cV3UPUNxQfpB/b2OAtNL35it5n7LrM58H/mp6Yvy2azLNw9NnijU8HOCaPf74Z74jv01Ix/n16fo9rvBIoMPusb6cjYbrqY2x98LXHk+Q7t4QaO9agfbunPHX75tYhwJ+OAeYhS0/mIOdTfkdxP09xTXmpjxdDFvTIj9I8RzFbLbHagpGcZXh5lvIr/h6J+Jyu6O7+lkZ8uP810/+5ziN+y6lmBWMg6/gXOxWB3gARmttBpgEr8N78D60IM8/hCPI98Zae4hErq65Q3AxdIW7YJzmBcNU6sQMeBeKk2lHQh35OPAxfAm/woXU81bQBmZp7C0UxHDcDx/CfLhCvgychE18FU5QXzE8' ...
'BmdRBrooNgLz4Qe4inI4iHKYU+uXZkRjA6Q7Q/sdatIR3N8TMB5ehDc1Lidv1O8/wPr3NZ5R661r7yStud7E1ofU2us+rtFjerNicT1p17GmXTfvQLcOMt3qfW5HmD4ta3r0XtOh0qBqG6QN1Da0Nbsvn1K2X3Va4z+1t6/v6RuObciq/ZIuD+3AjtqwrPT643bPn9g9+1oAVxSP1mdbavP9pdNnmE5P1v71sFhsTYvD9rR6r7kO7Wzeq2xT/t2Yd7sjvVaOf1dCAw5wjta4UX8X574SJqVFtjPD9Jy0m/wYt5uvBPorXHdRsbkwPjcnG51VLcl1D/+X6qxkdOPmH4RD1W7Du3CCxmqSODfC7XAHDITH4HF4CV6GT2Gu+iLhUsr1SI3LoVx/pzk85MUD8DgMgTmwAL6AXMpDKA61oDacA9fAF5BOeT+VMnsHNKTMXgS3wyhpdShK+a0DF0E/eBO+hIKU5VPhMMrr8dAHHoXnMhIayrWXnvey55VSErqsQkrmfQ9LBJ/pvQtSEtrMtZv6oV2zqW+6QvBZleAclYJzuP/hj67l1C8tu+NjAsNxgeHYwP5FE2P+XJ+dYr6PkKZ2FBOQD6T33Q8Kn7ufFPpLih+Ex/gzv5dfFT7Xb+LrF3i8QPfYO4gbhDGDMF6gWEGpQGffYfp6V+3RjvTaO9z3IWqHtY8omZULO3MRrIJf0zLHVBQnkc8gH0HxikV/8ToAd1m6+XH6ZzM+9/Akx2n1D92fUdzDxQ7SuDNuqBw8Di/BR7AYruSmukBXGAbD5avAa/AZfA7rYTb5cyR50xTKkEjnw9uUu/egPAn5BVxKvraF1TCPytmaNL0R7oDBlLc7ydN15Gfu9MRcEWk6t5HjzE5K32l9a+0jo70htZeM9obUete+p4z2iNS+MgOtL1YaT2MVNUdjqsWqipt2uzDQavcHfRmyfb1Nj31vfpLb7YPyRPvlao/cF/NE++QuyhPZb7fd2dntsLwXNzvs' ...
'2vJI05OtbA6l9OOHMZus2J3idV4/dnW8xK7Ge5yr+VeAE1SEY6EyHA9V4US9rzH7XO8s9VdzvZ9CPq65jfpq0iIdckI2Gl2a2rWytLF0sduGQWlZr6PmqN9QsR8fX+99iKFOmZaNn3VWknTr/18/4p+iLv+GklYvwPEkcG94BZqQr7fAI9CaRB4N78EauIx6MRd6Ui/ehWZomks1rwSmwe9wI23cnfALnEgGXqu4IFwo3U49WQ2Hkt+1acumwSmUm4vgMmgLN6ocQX8YDs/CqzANPoEvYYPGNsF+lJdDoDE0hcKUu+PgamgPN0Mn6AtjYaL0M6RTthrDFLgPezYEjtY6W9AMRsMbGZn3PwxjVn0DvL/Rx+FdkJKIc+n9jimJfRAr2DFc/6iP8t0cCX0lnS+8j/K+QN/sbJ+j3v/U3m9s7+v7HgObb/7rXHucFzwXbwfzKlSP5cO/ZmPtwrkV8u+vNH9F33FCH19+jH9Hz923lz7Wd+Xf69Ff69F9n/B35wRzNGR75KuHPrp08EWme8PnRe11P9PH0sRfml4ualpZn0kn6zP5WuJ/c4nLRPEz98HyB3M/lE7yyXTdfc3/l9ZWLMB19nZdkrLz85my0mMvqX5x0GpFowLVW/G9tCgW4r6CYh2KUUzKRn/t6jjv3AE5OUdFaJ2aOc3j59mQjS4rn+Q80/7BuiwrnuAmXoay3GgFqAb3w3CYAG/Ap7AE2nLjG6AZdrQbDIDR1IP86m8mH7uQaLnIxzrwPpxBfrYjr4tS5s8gnS+hnLaGq2AUTIUvoCT5cCrcBF/At5BOWb0GbtJcJdisuVLp0XyVcYG+9HbAdeYrgdbU3oDa19t1pNqA4WbzNddEc2t9jt3bpisvNT0pex/a+OFm0z8xW76f2XDXIrLjiqm5jdaYWtlpb6+03uUxeaK9grU/8LA80dob2hP4kzzRmpetrc061+bFaM9f7durfXnVPqlN8jokHaxYYVuLBep6wz26wn25' ...
'wut1zVTa2hxdr/bjUl0ckP739/MV46CpsB8U5h6LQHGtLwilIVXzHLnHntzfTHiAa/8kNXObn5VWlI/gPoH7A8n22YuTTOPpvndlf6G9rZn2ND/zL4c0MtwKk2A4efACTIPmJMYStXu0h5PgU/hc4z4py09qHhDleQQsLxgl4jFQBxppPRjNDYLe0JZ8uJxEX0XZLks+9IWRsJ583Fe+OgyCl6AQ5fhYaAgdoQ+MgddgMOV6FJTQGvrwKTSlfbsdXo/tMxfOQQj77SpYfip/L7B0SPY7vVbcSM+lkfTa10PRoz5zneTxoVAjxfv8Kgb9e65zfM6oyq98W++PVrnVtUkjO/KlRLL35GMVMD+7QKCTxWXBo34jzRx/9OOojsn3lh3sFdPID5q9kX+Wz7SJP29jj/LZhO4lX3qkc+Wvu6b9q/v1evLjuzlQd3gd3oDvYV+NKSCvOnNPy9KiuIbHLV6zmIXiFGXMT1DM4dG/qV9vVlriXNv9zWzs0klJjtM/597XHX8H27jP3Nx8YbgDpuSK1nY5BR6AJ2AazIOnsF0vwwytbUDC9YKpMA1+hG+oC3dR2PrDI/AcdKUePAsvwFrIp3Xa4Cy4Bu6HN6iXh5JJd1NGviUD81CnT1c7Bq2oI1fA1TAOZsI3UIJ6cgqcCR1gGCyAlZBGPXmcvP8Alqdl3stN83m1Bkpcx7mG83UmtZ6J4nBtLf42zGNv+SNt18u0XWivRwc2W3rP93/rZtpP/Zlap8B1n9vsrDSJ2/GSgS33Nr6Q2W3pEo0bTNbmaO3wk2Fgnmgds6l5orXDw7YoWb3WPqqaO9EPHoRR0Fnrr8AYWAW5uadC1i61sfZI/ovbBM3P0RpIfo9Z6Vq/x1ODe3T9ovEpj5m2XZb2n75wtnKzB5BH5aAN3AsPw69QnrxqCU/ADD2XjofXYRk0IF9uhVK0R43hK1gGm+E3KEBelYRy0BL6wDNQivZqfxgIj0Ex8i1dfark04twDnnV' ...
'VfFBeAsWQG/NzaKdOlV7+sGzsAXOos26GDrBoIwoz/LYveUOnucKXoexGtcS2+Or5ku5tshqLLieh31O/rv4o+sL6ekvUhN8G44dsnXa+qUn9LB8Lx/vLZ0eavZUex2+J83XzXxEf67H//UdJfER3U8M/cWeRnz/pP/tm2T1KRyb7WOIbjLNJ3T+B037bbZx2q4B93Sc40m+vJQf/cCP7+bgLSkrS8tEfrZ8aPnP8pMbmn+b1d/u6IOqJaN09OMszsauVE9ynBf+j+gDpw8JMBKOI5FqwkMwHVbATyRSTspuZbgehsFayE2ZOgGugIcVV4DnYTx8qPexR3fBPTAOXoMZsE5rgEMRMiIN+pJB15Nxj8GZlPse8COUIA9vgIFwODbpKTgEm3QptIFr4CV4D5bDGZT5zjAUulOulsAyGEJ5nwMjKPuNMyIdNMjiPa6DXAOp7032122v7O43Mdvr+ucJ00ChHQ71kNvkUBepDy9uozebXVaMvY/Z4oFmg7OKv5QwbST7fLPFyeUvDbbYyyCzw9L2T5rm09qnvseI109NvtCejNqLUXswLssf7b+ovRe17+ID8Dg8C2PhPb3P/dwJd8Pz8DK8CathAxTkPksViuq+36uPgdA+ikWCtmd/a2/U1mSlBU+xuJjutau1PUsDDTg0Pdovfbu9yLF39kNqxr+W0Ar2ld6FY+B4OEF9KnAS1IDxij3Dd6RLAY114l4WpmXW6qF+lg7vaTp8qmlx19Sup1taexyuWfxn1iv2vZAWxfvvsknH9CTp2D/H36ON3tZYBfhN66uo/wGOgYu0N6j0K/fwCGWsBWWrIuVqDBytvimNAYPp8Dm0VJwfSlJuTobT4BF4NiPR5xMfv+z9SPJjfMzy3QELUhPITymQnoizKT+WpyWey49Klq96XwyzY54eGz8cb+Olv/R96a7l1q677to+Lj8l63z0eE6Yj41SkrfpU2VHONAjXM+TnLdFmciXlP8oP26YacRk' ...
'f9v70bNpf49Nch0p/4L29y1uqhY3/QyUwK7WhjthLHwPxbUeENyg/IYXYRLMhrmQW3Fv2Bf20xhLaAPXQE/tEQgT4W14H36AX6EMCfwUBXUO3EdB/QB+gnTyqT2cSJ14BY6nXlwJszX/hfy7m/z7RjpNmj4j6hM5zrRAvP1fmKT997b/bWv/f7O6Gq+ncV3wRhJdID0wxvTAI0G7oVhoXAu8ZG1/R4t5ql6rTqvMSsuo3ObheqvAjfCE6Zd8XNuJ0BYeg3HwCrwPH2vMFNeyj9IT0qASXA7toDv0hQkwHd6BjdqDAkoWirSMrl9a5q1Az8TtUhvTL4pxdDHbNCw92kPq75yXfggHPFy6B6rJRsHJnOBh9dvCKHhLfURc/8fqNyyTuc1z/SitGLZ/0nbScJ3NZiQbTxJftzFcu1FtktJheDb2o2qSdGj/L4wLhDQiMVrAZi1CSJlLhQoar0ritCA974Ge8BbMgHVwNAlZHppAU/gU5sICjRmgbSkJadAYVpHuPyntafTehOnwDSyB3JTl4+EEOAVugBs1tgtelZ4l336F4uT3AXAaPA/FtZYBNIHClPGn4FDK+TVwF4yCScH+1xzif/tYq/1V86Iu6tIxSgaUMlx3SWu59pLmkv7yvgU9JtNn2f1Wms2Rditg/RP6zMeUyOdwDabyrblHPu7C64n8qrDO6HWN4Dr8GpK9l2xPLSe8NsUaPN7g88y1JtUSG8N6sKHPWiXRFnp+hY2XqGHXov6JEaabGhuum7brxpS/Zp73Wxw0gwM+TCY/oevjun6HoVq3C35Ji/xV+ZPyF0Mf0P2/hX/DPO8yxaP09+Psit3a27rlr+QCjUmAmfALtmtfCkV9jU2DV2ELlKHtPQNugddhimJn8DUUxMYVgoPhEDgBaqgvDm6C++E9+BS2QWvK7H1wP7wPH8CPUJnMOR4uhktkA8mzNZCq+kxF/hn2pxxdi4H5DlZQnrZo3Brlaa366ShLp0Iu6sIY' ...
'uCkjYZMnmF2Oa77PY771i6b7XO/F9UYF0xyh5gu1XmjnZ5itD+18U7P10oKrzJbfF8QbXPupTdd8KK0j6utdyE7L/5CNln0+n3u6JE9UD7XvaBr3ciZ0h5eT6NlXTcvOgQVJtOxxpmfbQnvoA7PgI/gZWnEf90IfmAXvwPdQkfs5FppDiyKRxtW+B9obJdS511hMSFpF7ZHaIbcZ1c1ejObe2mfsmXUza/PFGZx3Tmqk+6Wz77CxFuE61P/1b6AHSICr4EOtJ8uN3wvTNVYFBlNWJsAaOJZycD3Mhh+hBAl2BNSDR6Al5aE3zIT1GiOjfmiYDYUpu+dCU7hJ6ynBa/A55KGMHA1t4TV4E2ohGqbCyZSZ5ygjJSgfZaAqNISm8DTl5S34HE6g3FwJE22dbLX7egw1iXRIk5RoXxxpl5kpf9zT9eaUxN6t+v5YQ78flRLtlxPqcWlwfx2+H/9OOAZV+sTf97Eaul6PEUmXSZtUs7ne8llVhuW3huepFjz378Tf90f9Vuf098LnWe0H6utpSqdoPc2ypkv0OvRZW5dJ7BPj96VH+a26lwmmK081Tbk9/p9N/S6YpN5pPs7OrHH4gGwbB97AyTbCVqjIdR8LJ8F16vvmun8rE/nt8tGz09/ui+/M3/Y4S66s77NmkvvUG3tbE+xt6pFgTTR+Ga7XOIG8UYJdD/fDLFgEh9LGnQ/9YRpkYKPqQSeYDF/BIihK/haDw+BwqA6nQkcYDHOlX8icQ6A8NITLKb/XwiB4FObBfNgCOVS+NXYb2kI7+AE2Q07KSmU4HmrDjbCW9nA/9YdS70fBcml5ylJexYfhdGgJY6knH6RH9tjbd7fLvySxzXGtFvaJDDeNNiVJfPY4i/24RnvPtJliVW7PZcuTabX1ptek1SoHek1jJAtbfMLHSipOofGSq0wPuHZTu+zr6smeVzeb7vZc+8C5LtVe7Nr/7be8f9xbXX3y51h//KQkOvVz06jSpwWTaNQb' ...
'CkZ2Yk7ByJeRvdCe69pv/RKuux08CA/Bx/AJbIJt8v9k96E1XFEkezvjOlbjy7U2gzSJ255qplu1j7n2L38nfdf9Hb13TPFIO/u64O2zGS9+aJLj1PwH7LMR5xutIcYFPwGfkZ/3kl8vwbXc0DStY0B+bIQGpPXj3P+vMJZG9Ts4hLJ2NlwA6yh7GaR9Q/iMtC9Emh+pGD1cBMVJ+33hKHgBZsDHsACa0G71hqEZf9xzL9QOaiKkEaQVpEFDfJyEz8cNx1nKn9F3XAtobKa06lobTykd4HG5EsHadpqfK98tfi4n/MznfPi6fyonoW8Vai7FG9Seh8daa+Mh5WvJx3JNpvY9l/lcN/2F82cHkufzYSUnOJzrvx5uhR+51sPLRL6m/My43nQ/cUd/2/tnsvEHTkhy3f/W9X8bkghN4TJor3546uBKaEpC3AADYKTKFHwDzbG/i6mbR5H+5aAmPApfq71RPzvcCNdRhjvCcBgBX8PCwlHi54O6cDq0V5waVkM58rAD3AUHUX/qUlYvg6uguLQ03KgxyuTxMZTHunCWxunB+5TLhTAgI9IVHhO4znSF2xbXFk/E9IV0hLRDUfP/O1ofj+uEa/+EVjjF9IJrBY/tax6B4viKA8hO+diw0E4pTisbVc1itdIJbpdkj86OaaX5tj+R9khtD/3zRXulvgOL80V6Sboo1EJer46xMe/aI/WqwtE6C77Ggq+v8GvhaI0FX1tB6ypobmK8Tu5XPHvbWz7QPq1glu1v2s/sh9beyKoeuo+fqd1K+WMfSh+lH/wE5cok9Jfbi/hcWZ33oGz0+qlJzrvhXxgP2BlWalwuCbUUlsGv5P02+U4aTwMVoD6cC+fBLXAndIGX4FnKyWh4F96DtVCSOpAB+2ptGWgKzWCI2irK0lbYBr9BbtqrkrAf3AK3wu1wB9wNA2Cw1lGFLfAzbIUclMeikAZnUxbmQzHKXwYcCcerzw8awHh4A2bCCvgFbsvIvI+u' ...
'2Gx+gOt/af+cQYy/dhDj9/0nfBxlOM6yQkpijms43iGr4+u4u/qZ9OJyi4utKZPQFfnTE/M39FkhGyvh6+zKrxoc+E3J+jYeC849pGjm82d1Tf5+7dj3BxRNjLmM7/UwsGhiHGZ8j4cHiibGZsb3dvjfGE3TNXlNAxY3DSh/rJDpmw+MJn/RPmQ5pNWwzQeRro3gM/XLc43rikUHDf1b+asNzK/M7k/X2T8bPVMlyXW2+pfqGdGGhLgB1pBBF5IAN8PD8CzMVp8ffKD1X0njDVCHdD4NFsItKuOwFtbBzdSB/GrPyYdc5ENu2Fd+PlSBZlpLA8ZTv16Ej+ET2AwHUdEvgjuxX49DDuzRPnAYdIGu8CRsg9/gYGzU6ZTTRZTTipTHenAVvEl5XJ8e6TTFCbLTZ/2tL2dloNE0/lOabIDZ7qWmz1RwNO4gK1t+SzZ2W/batZnb6pKBbR4Q2GLZX+m350y3VTUt8IbZWdeeq7ivZvmiNaO0VtSofNFaCkuCOqP93k813am6ozl72ufd93XXegpaF0p1SkY2B5SBtGLRvu7ae0n7Lo2R76i1SGB28WhPd+2vpH2VNO9qUND27Be0NYODtkVtijSp2pQKpkelRbWf4+rd9O9z54tsRfuU/9Yf2xGtKBsrKBcDSZjX4QP5vPA7pGouI1yoMUHwPLwMV5Hfd8Dz6r+CdXAweX8xPAxDoTl5v1hz8CAP+V0BLobLoDs8D19pjQjVa8pCOehLeRgML8DPUFRlA6rCtXCrxouq/YUXpU0pL5U1bgrqQwtoByvhB/gVHqYtGmd9BKEOcZ/J4/cdgvj9XYH28PXCfF0NzQX1fa/UNihGEfe/dvTa53PoMRzXoT74+LzRebE5HtIV4RhN35dKz2tkJHxM9ytdb/g1DIs97xC8Dq/Tn99lr+uWzLxe/yOBfhhkhOv1C/kWoX/hPsZPSV7rUf6o9GWxQF9KW7p/+r5pygG74f/ENcUC7OahZHJzzr+t' ...
'TOTDy3+W3l2cJB6yq3ZJjxMtPfw4i7OxS//N70hJ6UjiXExijIUmlOmN8LPG9pNYT8MM2AI/wseUt4VQkMQuBIdoLiNUhZOhFfSFiXA9+XsXTIYp8DUshC2wDxX7SLgCnoTrKfffQn7sVAGoCm2gJ/SCCbAMcmO/8kBluJ08vg9eg1+gCuXoehgAeSjjx8J10syaP02ZzpER6a4LTWdJW60wfTXQNNXrga5yGx1voytaO+266vnAVsc11rqYznrYYsGLY1rr4pje+iqJ5uob2OwKZqtlpzUPvrzF7WWr3S5LX2q9Aa33JB2/Dr6XzeLehsGb6pOEjYUS+0HG9WNl05AtoVexaC9I3wNyIkxSjF/z5WAT/Ka1Qbi/S0tE+z42t7ZJvrG3T5eZP+zt02Lzgb19UvxMazNrzXKtV669qbUueT+zHRVNc2r/jlXp0X6M2+Ol2diLrMazJxvv+jW26Rx+1IXrHg6Xl4nsl/SO62TZMdlFH8MhPG4zLcc/c37EJ7RZ96hfivbqTBgGv8EkaVPy/jiufxIMJA83wFNal0/6mfz5VusvkN7NuYG20AkWwXeQk3qVBiOD9eDbGz5vU+a4nbX3iveHfQt631Eb7O2uj5NUu6tHX7NdfpH0lPwh+UWt7LV8o2FFMx/PCedJ1DM9U990zJvpCf9lvWmZIim7tq+ft3drtf9gmci/WxS0b9vbtWzao+OSHLfYv6Q96krZux+2wijyKq/mIsDb8KHGPJA3i2E9FKUQFYPD4Qg4BWpBG5VPeBNuoGDdDY/A2zBT8SNYATkoYPmhktoWeA42UJavoxyvgfspkFMU/5UvC9ugJvl0g8aEQm7KyHFwI7ysOeiKv2RE7eM91kZ6/VE7OcnaSW8fVZ/iPmtl81vdloZt5EBrIyfvoJ1UG9nG2sK+ZiPdTsXbQM1jPtL6s1V3F1ld1ZgE7THxQ4HEPhNDYTrMgk+45kVFo73JdtTOT4b2nKdb8Wivsvh48G02' ...
'JrwCXA0jYzbF22/Xrxobrv0otNaf9hZTHfJ2XPt9ao+xfLsxfymZvd9IHT2dH73FdX2k60mL6q/aAekS6QxpiNDeK1bv8+E2ZGPv90tyHdP+JnsfchsX2IkLGgwjyPebyfel8lvwaz6HrtzTffCU1uoiX4pATeijcgZTID9tcwGoAaPJlyPkJ0Af9blq7WlIh9dsnzefExfGk+Xfyc/zufh6/DNrQMtPC9coDPfx0GtpWLXZQu2c4++pjng9CTVmqC9DbXm5aUhv61w/6nHkHp4/V18xVBjFQbbCL4USbfTTpru3+Alif7vjJ42xNPHj7Mr4jL3dpsS5k4sdCg9RxkdDQ9KwEXSBsbAGCnNzs2Eu5eob2AjlSJSjoba0PDwMs6ADhbcHPKqx+7BK8zoozNXgFpgA3UjD52E6ZXQZnEnZKUgZOSAjEddVuzfC2r6frf6NsjqY19pA1+Bh+1cxiAdOjrV5M63dyxFr57paPZavIJumds3rp9uAgQWidey97Gk9++cKRmvaF+Ba3gna4w1FM7fDYRt8I+fvDoOCtldjaKtABxhfIlrPW2vaq72VfdWcn7y2r9CetOP1+MF4DpBT/cIwMS2y7WG9ejktsV+V43b8hWzK/5FJrqPrP3B8UpwXZQ/VtpHXLaT1ISc3W1N9W+TJjdi9DTAUmzcMJsArMEfj42Et/ACbteYLeXcQHAznwAXQROMdyM874EEYAVPhA71HuvZUDB0Ox27Wg3vhEchD3h+VkXwtXvkFaifia+X6GCUfpyR8TdxwXdxwbVzxWWqCRcGjj33qn5Z5jThvV7Q2rnSBkHZ1/L1QT3qb6e2lt5U1g8+mBJ+rDfXvxOdW/WSvXX9Kj0iPenura3A9uifboc4c5FnpP+jP+denRbrhKdPn95s2Svan6yiWjV9TIcl1LP4Hth9/lru40Ve4sfnwKPnxAnwAralfPeBFeAs2QXESY55i4LBJMV4K+emKo8BgeB9u1Vg8zcuD' ...
'wprPrDV+oDtMhrspay9qPSbKy0iYDFPgc1gAW+Fw8qcFdKDuPa25wuTV2/A5fA/D06OxVGOtj9HbSLcN3kZOCtpJj4GtC9pI73ebkEX7GLaNXc32Z2df0s2euO91h9kM2Q71t8teqGy6LRvE9Y4pEK1XrrXKu8H4gtF65es1vjrWttdK0q77vI/BxSM/sYDNV9U81YlBm649kZ8sHe2LPKl0tDfyvNLRWuVap7yp2b8RNt/wTZtzqLozZA/HpV7kx19CTezUuXBe4UR9Dds9b9fC9Ty2X0c2fkrpZNfxF/kpl3HCVXAeeXW+5nhxfVdzgdcppqv+KRgBr8Gn8AscQTq3VD8N6TxZY+pI2yvhEGxguYyEf9HRqGI2J6s11rW+utZW17rq0mxqA3wNL/kWsv3SE8I1pL8O282snsuOTwzaPWnBgnuwP6UbX/6YH8/kPBvSIt0rTTvdzhv/2z5OJBt9c0SS87b/h9vnNlz4Oul97MDL8AlcRT71hlfhXdgCqdzsCuzA9/AkheQjyKW4BNwHw6EfBeg9eIU87EB56woDYAyM1TwBzYWERbBYsWrF4OFyjdmjTM7Q+E74ASpmRP0pK3aibVC86DrrS/D24VZrD86wNkCaPqwjWdmmsC0YbfVFdkn9i6ovXv80n+4l+Aiu5Fp62Vj2mbC5YDSnztssb6ck0nJYW6Xx7d1tjpzapnCfh6zaqd8U4+e6LrG6PM3aKJXho/ewP/AFP65Fna6nMb4c/6u0qM64HR1mbWNoK+UL/M8fyMZepiW5jq5/kb0M6aF5d1zMqXApXAbdoYdiqVz/0/ANLIFC3MRZGu9H/iyFfIp9wJFwlOKI2KVb4UnNcyHtW9r+GMVSku/h6q/9c38vXHfR114UYQxfaSsNIt3kdj/+6G2aP9Y0vD64LvJHbwOka3Tsk/agfZ3El7uTRss177lMpPWkwVxbxf+2xwH/D+yHcA83MwUmYjPmw3Xk233wIfwCZ3DjZ2rM' ...
'NlwN/eA+GEM+jtX8K1gNpUmwc+FHys3n5O1TlJdPydNiGkev/jTsRDd4AMbDi/AOvAtLYRnkw4YcD+1gBXmyBd6jHMyG56V1M6I2QvGgePvgbYP2H9U+pNp/VPuQav9R7UM6wuYFLLR5AT4fYIW1IfdZm+F1KmwzstK6oe3zdTimmdb1Oqh2XWVP85znwbUFozlGHxSM5jnvbN1Xm6f2Tm2c2rdCiu/CTVzLXTDwT7ZxXg+8ndN6rvX30Pz4s5S+shfFI5vtbbPvNeDzx2pmY4+LJzlPsT1kj5/OS37A23ACJ24Gt0MnzTPkwupBR3iKdJkKt2g+BFQmfc6Ei2Lr6Ps4pyopmW2rvuPr13ucWygdpCtk+5Oh9q1W4cxtnXD7Lj3yQ2Af+2eTX3mSpKPyN6uxwpv4Ubr6v9T/RPlYwXl+Tot0mXSX9JT0kbe/Wf1t72/Nxn4ekuS6DvoH2c9nKRsT4V3YwgW/Qd39EjpQZz+Bg7ihk6AldIG7yadUbvo8uBPWk/lHUgjKkF5p6heh/t0ND8IH8CEUoh6eCNdCLtVB+EhjIGAf8rlRRuZ12uebNnY77Tba50BpHHFHGzvs85zcHrudCDWd2+HQ99WYfZV7acx2No5NZT6sM5usvdB8SV+zQWUmu7qkseYaL5asPfB2ILT/Knvax0L238tgg92Y/5dMT4akc70ZcAiUhaOhPFSGqoWjNvAMawOvCtpBbz93tP7mP1V//koeliD/buMab+IiCylepT5r9U3DVihIfh0MFTUumXzZH2pDHc1zpZyWhDQ4BnrBOLiKvOqSkXkMqOyhxmuKrNb29nbDH2U3pQWUhtIDbkN9rS1Pf7U5YbsT6hDXInoM185eYzpD8zO22KNsvWuNhns4HjtAcS2u8UVI58CfpEVaSzpqjGmo2dnEY3elX/rvtpsLKU+5uKcMGKRYHvc1SfWKG+gMpciD0vC75mCpPEEFuIX63x0egpXwLRTT2AHFEdVPQf4c' ...
'DKPly5E/B8GNGZFd9jIs26y5E3ebJr0hKM9bA213cMzvdnscxi6170S62aBCVr5VptUG+Bp8A6zejLf8VP0pxrmKF4/W33fbXy5m/13vhvbf65XaAK2Xp717rrPytyGb8lcoWb6n7PyakBU4WCWoAtW1NgEnfkhzq2AoPAMjYQN1qnzxP7aPWdlPbwd3tAZkfH3i7fohm/JeIsl9H7QH7WV58naJtDjXOh3KcUEXqM5CcWzLNO5pMVTmQtrDYeRXTc0D1pg5uBq6ZmS9VpC3K/FHpYHSaFVa4rnsnNJYmiP+m6zW1cllOkIa0bVEoz3oT89THedg3eDTtEgTpZr2+SiLeOWutH9/tb3Kz3UfCMfDV+onUdtOur4O76ksc+GV4CLoAxnk+b6KmZGRVaAXmVqXDH4GRsJzmpOjmBx0yEjYwvIWw/Qy1c3K1aqgbJ0b2A/ZR7eLsoNuE6XNagZlLB/HPKBgtH6W8kRrgva2NkZrZSmPfK2sboH9VUGsVDKyubKxWmdRaz3Lvp5me3pcv4fjd4W4nmJQCsZx4IlFMtsdbyeSrVv+T9VPy2kP+nMxzbnWtdCIuvcD9qsoaZxL8Wc4j3Q+X/O6SN+S2PiToIHmBHPRJ8AFUIU6Wh3OVF2FnqT948E84FJRlm23zT73Rc+F93vLNjuy0frMx+X6Pifb+0TSE+t7qL1WO+3HerdI4hi+noe30/F+ba3h4b/zNvmwoG2+cQ/rp7vkV6nMcE2Hkn6HlYk0hdtk1wjJ/nQdKdn4o/snuY45e0E/ifXkSQH5mHASDOZiNys+pPoAH8FmtQHc1GVwr+JCslOkwc/k2wHk/YEaa0qe1YC20A4epa53It/2kY6Gk8m/OuTV/RlROXZdI1uoMr3GynU/s4Uq324L5ed6fVZ5d50l3SO74jFqt4/bbByVynt1K99a98/t74kFo3X+1heK1twZALMLR2vvVOFclxbJnP9arzhui72eSUNKM6q+qZ5pDR7t' ...
'W9RnN+ZXZ6edXuCgr8GbMFptABzJeY8qE7UjZa3t8DbCy26oe5KtF5GSjb0rnKy8puyaDZvIwT/jhGVI1xrkWSeNTya9psNncDnpdi3cCr1giNklt+H+6PalmMW7pFv02m2N2te4XpG90/c1D17tZth2dtgD4/av5Rzj0iK7/FygS3Tcadmkb1bzOv6O+v8T9aIIaXUoVIMnubi34ErS8hGYC1uhBjdxJdzAvW2lzOTU2EAYDI9p3iGZ9B7UVhxF8zxIzx7QPyOyMe43HWs2ZmI2NkZttuqc/KhySWyKbMl0KyteTjbF7NiQQtGaWm041gMwB34uHO1Br71PrzX75XZL6z9rD4r/x955QElRdG+/Z3q3R8l52VWSYAAkKkGRpICKEUUQRVlAogSJigEWFBQEQQVBUYKIBAEVFUVUEAExZ0QxYM7Z1xy+59m6165tZmZhehb0f74957cz09NTXV11Q1V1VV3OXeJz8baVzT4Z3IuTe4hPzQm33nmj2E5tX6QyXlnU7YvdZTtuoBLK7yzwO9fj4CY7gSvAUtjIrSAbddcSdAFjwHrwC8r3D/ZP0cC4lHMewC9gFcr7bnA418+Dq8E14B5wL6iIujiFa9RQH4PBaLAyp6AtVJ+kfRIdM+eYEM/juFDw3OAr1/rqel/CeeO61pfwt2zj0MYUk3YN1/PG23M03jX4XePS/r4iiWKvBe168JVtIeaF/pT0Eb+aqr9Jtp/Hr0jkFyTcnM//UaA1gYs8dMsy7QS15f+0A8TfJ/v7L7WPDuNzMz5DQyYHwX7MB2+Bv0E73MhQEOE8MeCynQB+B/egLF4E7aQTPhb8AdagXh/k2DPbJ2A6mMHxTa6PA7nZxh6zD5fMDs+U8RLVvx8t3eOY0y+iZz8m0a+2ll6p/d9SwsSH1rUdv5c08305x0rlQPcdoB/Q/QXaiG5fKjrN2I6MH83Y0Y2yTNzoqVnGPzBOQ/fsomkfRZHfecjHfHADrv88iOG6' ...
'vbKMLAf9lcoy0w3GJbfbR7lJ/Hf5OPlsmOb+YBeUeT3kZTX4kvNnYIg2gFNx8Qyur2SnDf6xEsr2VM5/RPm+AD4Cv3HuNOzDLLAqx/iiYdLf0j5bvn8qbY4rG8XecQxcx4e4npLtK93LQPditH/Hz2wf2OsmabOYHm13RWkjBNsJ6RovWoIf/orEmuG6o0ubNo3ts4J/vG6ZJPaoapzr7txH9ogcCz0dCTmPIeNR3E8bMA7sB9moBppwfi1k5DXwI+iNutgP8jEJZEBGHoFsPwrepoyDVpD/1mAuuBW0Q/2cC3rzuSvq6Ctwe46xhYPE9nG8lmO1HKdVu1fPsntfynMd2/apTVD9DNrAo0R2aQdVdimzrWSeJ9ce2PUaY/+zjFl7fD+u92pZs/Y4qBNqc9WvHo1rtcgycdvmiO3lPuw9Kps92LkueV6I/sA/fTX8oFNJI4+0SzpXLN/uJbEnWXHSvSjN9iTIiSjDUaAsbQr3CeL8ZbCIz1BRjjlc9wrmcE0C7Qy4CWV5LyjOdfVgJJjC5wrgQTAW5fhitu8ftU2m8XSJfhd81f1XdPwpuOdK8Wxjk7S9pb+jv1X5StS+ol+4QfyCTS95pQ+uVDn1+Sm2LXqRz8rpM8uYNgTtONsH9t9/zf7k0Z7jHqqDo0EXMAE8iMp9HfwKqkKGzgVDUA8TwXJwF6gJ+VkIqkF+5qIONrBdDcqg3DuA48EYzpkDJ6AOenFuAHg72zwXUp2njVOZtW2dyi+fJ/cOyPB0kV3KrbaJKLtq/0aK7DYR+0d7QPm92LKtR5Uxe0By78c1uN428EtZs89jV9Ebzv1j7Osl5Y3eUGeoL9w3SW1vaeu5NvdMWi1293yxu29kh7c/b3C+V0kjg7RFtv1Jpf29L/qaHTgmwXFo0BFlPhrcBcqhrE8DszgvDeVbDhwA6oEpYAa4GdwF9kPZlwJZoDbn13FOEef7gWc4Nw1lHYW9zwJ3BtYf2/7VnofF9WX2d9MD' ...
'n2cEPquv1Vcdq9J9KejT6SuI2rT5gTTow+39nejP7f2d6Nvt/Z2C8w/Ul6s/pxzMSCIHh8SRg9x/0bypICtQdp+BYqioGnxmAbqC88GVYAptFHgElfgW+J19VlTmIaA77QVYCO6B3t7LNaegFsq4Kbgd3A+qo4wbg1tRnuUgO5eBReAO8BjoD90dBP5GGRdDGd+XY/UZpd9EG9JR7OZosZ13Bewn5buqyPi5IudqU2hTKe81Rc5pTynf1cTGlBEbqu052tLzpd+lsk45V72ybTn3tj2njNnXdlIZs7etxrf5razZy/agcmYf2x7lzF62ats5j091UHVPdY62nnH7Ls3y9e/hLN++/y7rOu9OQ7vrBNzTpPLG/tH3UNfYr2O61ZO0u0rHSffbkParOC56AsfqUY4zUVaHo0yWg8NQJreB+8EL4AfWH8qoM8jjmrtsf25nnvTT+KokWpvEthXvt7UwX863+2IlxEbSLtrvTxA/m452T0fYs024l82VjA1XP2///V+zP6fiPivgpjpxjBf1fTA4BvQAF4BrwQzqE1gPNqFyPxSHcihoCC4Ag8HtYBm4H3X7AGiCOroPNEI9LWYfDrxOGUKZbgdZfD4JtoLBXJcC7uMziBwzxs++YjtrvKiR2MZzxDZS15fvhn2cKTZS21W1xDZWD8gz21jUQbWRtI1dZbxJ5Zsyovph2+xzxWZfLTab+1muK+PPg2FcjJrUJZALBpQz+1kutmy3rWf2esBbpe3PZ+Ncd77Jstl8dvNHdshxfvEbam9eTJJOsTjpLHB237ZcAv0ewXEbXGsxaIX7fQQcjfsszf46eNBa36j7pthr4zmO85Dsg0K7qbaTNBWfR39n+7N02Id7cJ1vUfbfZRm/rT7U/uN1/gvzEMcj/5cjs7VRyG1AH9AfXE+bT7kFm8GnnGuKymgEjmLfCIyi/6Seg+nsJ6GsHwdvce4e5PRFlMmPHGsHwyCfB+aYsZ+hYmPqib6cIfoy' ...
'VuzLOrEvyWxLvtxYtoSyS/uh81o5FkM5UjlLZM8eEXv2ocxDqVfOxPAdWM7E8L2TelnO7BG0DNfZAHZUNGOz3OtB5YB2q3LI52wPit37Z3+lJOkkms+4pz7+DNix1tCTR0EL3NcX7GtwPgAYi/u6CTwOJiJPZWSdXHB/CvXl2yv5TBH9pF+x7b+t5/Y8mYvE3qdrHLUyn68hb2vBwkrGt6k/ui3gy/mXb++S6GtOnOsu2Iv6uhZyXIN+EMIyAAwCs8AcsAU8BUpATpuD9mA0uBLcB9aBGWznUk/A2+AXUAvl0I3PDVG/21D+VXKMPWA/pLa0p0+U9vQo0ZX7xBYksgNBPbHl6QpLjmhDWUfJbA7tDWNqc67FcJlvcXc5E087aG+4Vwv3aDlL5JZzxrNFnsokqddScep1Zwp6pLTEBXK5zoXzgpCnysjPKRz7Q54mIU/rQCX4oyxQFxzOeWCBdVK2Tn1Qyd+rRef6qU1l35v6q9h6TN2izaVN0fPz40ZlGzscdr5IHhL4urLxHQ8G5os0TNIurh4nXedf0C7ugIwOAFM5L5RzLFAhN4OF4GnwPHBRQR1QQRPAteARsBVcj/pagTJ/ArwDfuUEZpT/wXxuCc4BPTl+gjp4AmX1OvuyoCrqohrXg+QUXCPFNriOFw2SNiT72NT95qLb7S3dpi+024lfin5T9mqJ/HUTf0z5oxzyWZfKIeXPllvW7YA49oXjwC1lTgRty0MyNyJoW7hn0h8VzX5Jh1UyeyWdJzrAdYKcB03ZYZyX/FhvaVpPuYqyCN6s7NvLbZX9uWPqV1PxL0E9fw/3HcN9H8p1EjkF1+hQL9uJPSZVQrQLqGufZBkbrfqVm8SeJXqem05duR0Zew68Dqbi/p4CL4PSuPg9qPcnwfsggjr3QD3QGPQC/cAX7OuhLurnGD1bLnrWQXTqWilbu0/2q8jUwSJT54hMcf4tdYp1cLOlqxPkGTP1s3hAP/8U/awt+nm+6CfL' ...
'+cnKZl+V/P59kvpKtF400bP9ypRHzmEHG/gsAHKyo/Kudoc25vXKu87t5loPld+dSfJVPE6+7okjv8nYhotUhDy3QNldQj8PHT0anMr1XqARyqcDODfH1zl9/Wf9SraBfTPeA+1dcJ6R2j/bDn5f2V+vm5vkPnennzYL9f4b6vTnysZG0/6+GVhzka+XSfQp0frqdOjRNtTpIbjASyjjCsjfM5DLGOSwGDgCNAX9wYWc68HyY95RTm3BsayPHKOLqoeqf39Ke4jyXV3km+0iznWn/eV4vNYp65G6zPlR1OPy5Y3+JtLd30R3WaaMi8H4XB3TZL9vRCK3gsWlCuqLPf93b/WLOnMsEmXyGMrkY1CN48OcdwQqcI0t+5e492zQOMfoNJ/38lV9QUzYIHNRqBe0fdSJp8QGcIyT9Uf7qf0hzjfhb76QNlv9NOnDz0ikKa73S2Vfx3fE0YdU1pOly7dwILs1KI+yOZRrcDgeBj6GTBZH2ZQCzTgPAgwCQ0E1zoPCfTwHIiivCtm+LLEOqWeU62qiY/+TfgnbJ1nSPjlZxiFPljY6x51Zv1pmpWX+IPWU+8i8n0RXKSdnib6yrMuHHJerU9bYCV3vtzNJOumw/5+gkqtzfBT57gK6ggvBIPA86Ax5HADGWu0e3aNY55cWy/Z1VtfmsR5o62jL1IbpawWxbbRpp4ZsL40qbfRX5Xlf2fexyENlXKASyrIe5wyB0pCPFuA4jnmAxWx74N4b4d7PBz3ADpCLMhiWY2whdYFtmOqiC9qvLCVte+oG5d+uL7ueWB5Zokvc/6hheaNLth5xjITxl7k2nbEOzpU1Dd1lTUMY+a0ruqzyuzf74yfgmiNBGcjdKaAM+sfZ4DowG5RA2VUEHaGzjXG/x4AzOdgjdkj75fo5+FqnrB87yZ7To98nmsdDW19BbFUkxHwJte01kf+XKhtb+FygP76v5P8sFN54kI2LVEHZnwNy+DwIHA0OQvkvAFVR/u1Q' ...
'HpeAM5H/vsh/M5RJzxy//mh/tQ5jok+U4zJSl6zH0qJXnItDnWosdanz+yvL3H7O66dONhKdzBZZoBy0EJ9Ceegj6w3PS8Nz3WVI89Aso++sK52jmz+fJUn9pHP90jJc70bce13c6zJwKO73JM5bwj1eDq4A33HOEPeLAHNzjA2jz+erQn3O75tkCyULrl+aL+fZz20p74ls3DAd901SDhXilEObNPdryXkoo8lgDaiC+zwYN98LLAAt+JyKMsP5oKAhym8M7msrn32jHPtBXjrjvv4CV+KersvxdYBlX9zSA9ZDI2lLxNMDziWjPT4+UCcaK2+16JXGxeOcatUru37pY/gs+yTRq9NlTjX3HJkSYt1F0mcKyMNKXLMuxzzB3Wyf4Zqjc8xYpq5T0XmRxUSGaBtUTxS1A2HaA12zjF3hX6rzKMLIVC9k5DrwGKiDeuoHloLWuN9jQT8+l8B9P8W2JPJ5HbgQdXVVTkF5tGWxtrRnOQ7Fsh5jlTfbnizrnvjNtDImtlFtnNe3nIltpHLMeuIcWM5zaCDzXynDeWmwd88izdwsoxtdA/Yu3fLWErK+DhwFeb+AvhT5nwlW5Oz6vFjh/H9bj4N6G9Yf14Bunp1lbEhn69nwvpC/3hw74jgZaID6H0SZAceh/m/m3CfUTXPk8UYwlGPDHJdFGSyw7E1Qdqtbcqsyy76TXf4q9xtBXfymP1ghcs+xGcYrZOzNG0TeuT6O8xhvTYP8Pcd2dZbRqbMD8pfKuF4i2euK+/icc8ppY8ESlqPYOfs5Dm0d5Y76bssrdeSqnH0jF/3YHgCbQDPUy0iwmvKBPP6MvNVk2YF1oCXyOQvcDxZabaqHAzLFsRK7PO61ZEvLxpZH3RdmVTlTlvZcMsol94BgfAWup7wtZD/kNpF3nd+STjk4G2kuZV1CjkdxPJN9N5GDVyv5MVYV6l7POPrGfOUlkYOKcfJ1ehG0g8iFKLjZYCufPaF+xoOHOQ8DeX8E' ...
'/I3M1KWdB+vBW6A97ukW8AB4BLyG+5vA55y4t3ut9vzqgMx9Ekfu6NdYZyp7S0X+gmVsy7GOWXM/EdYJ5wDY+6hTltnGaCtzG7hG9yHpO3HNB+cdrQxhf1QeFuK6d+SYeUusb97HwpzUxy/3tO4WoCyeBVNQDk9yzgyu/yjIwL03BH3Ao7jvLWB1jqnrZVLPrGPmf3CgjrVOeV8qF5QJjpEulrkWLtsS4AKwFuduzDLr9sLa8w2cE1vZyB1lijqsz0PykqSbGU9fnPg6PI/+gm0oyEFD5HlNjpFpwjFbRcdpbbkO0z59QvSHf6nOu9tduXgNF32R9hbll8k+GegL3gO38/kXeD7LyM8UkRtbf1gP1G+VHcoY5WtlQLbY/mN5PpFl1iqEsduPi+yq3U4lHdbvAzmm/laHrK+fKhtZ1Pq6J0k6+8VJJ2836ulgtBvvxv3uj3JsAgaC98ELKMu/K5t6XBzwlywn1h/73mx/BuuYbSKuGfkpxPowW18+Qr1XxTVezvLHgSlHKmPUkzDl/E2WkUkt5wVJ0knUb0hWxnWR9/tASbYzwBCwA9f7Icvc18JA2456wWc2fOYfrBuWwTch5bx2WVPv/+zrlySdwvzPK8jLGTlGZjguybr4O8T8h2DZHcG+K20jrtMjx5RlSZFPXpd7oLJMmY9zQzy/suXtRKRVETa3TrYpq/y99bPMvf0gz8rC9tseRL5/yTJysSPQb8tLkm4iPxNP7poj7YuR5zOQfoTz7rL98mT7iWPKvM9m5Y1M8r6Zp+wQz5FYfqNyTJn1CGn/fs0y9a7lkg55Ooq2C/caZXtR5IdlxLFG5ptlRj/Ja49NkzwdhPJsDk7J9p9TcRxf66RKiPJmOXXJMnWs5ZRKfu0yaokyaIA8tck2Nkjzz7KrK88uwraznkEZ98gyddEl0G8OY49qsoxz/HLWek5HubTlswCkPz/H2G29FsuL8yvnhphXHGwj3okyac95LWBgtunb6dg3' ...
'xzFZdlpHbbLTc3/3UY74HCK74PU5rso5Od1CXMe+ty4orw5Ia1GOvxaL92WXb7r0/UKkuY7jskj3nhzTluB96vWZF67D53yjFWnoj/VCOpdly95r2X55pqN+1iGvG9iXz/bvi9ejL2FMyAtD6KXmvzfSuD/H5J9tWC23VNPVvG9G/i7KNvnnNTjXf1DI+Qrry5syCdteH5Ft5G9omuppJ9vAuL+8bJNH3juvQZvHft/lIf3rSMnvRSHS4efx2SatK9IgNy9xvCTb3Lv2XfNC5u/NLFOOL4Vo7zJvE7NNnsaH9LM/Z5k88S/MfXFzXLYrfw55XzWkPeFUDpef+tkmrToh5bKdPF+rH7LeO2WbtE4JmZ+eYoc7hczPkGyT1sCQ+RkuejskZH7GZZu0LguZnytFL8ZlFz4edJjj2zc9vkDS4DgWdYz6z+8Zr55xiBmjh3tsaQwKfncv/Ul2QXu5Gp/vo9+R8TDG9eFcR87/5ffN2C7nczTQBDTNMT6K6zYfkPEznvcIXteBh8FDYK34reaFlE80cF/2+Ff++P15/u+jcX5fsFwy8scI+LkOGGIODxjCxozTe2j+537Dh466aIQzdNRIfhrRv+dFfeTnu+S3VCHXKyHHZ7r+75dGEt9vgzj3e0nE92uZcu2YnL+/lEVxSaukXIPPiShHupYIbs6RraTy96KlmZSpdvlr2g5wzFpU7pvCvXqqOcZ/1HDMXp41QS1wsGPWtDNe5jHIVEtwPDgBnAg6giFgKLgIDHP9Oox3D8WKOM+aV+pHbcfUeV3Q2jF62RYcC44D7UB70AEcD05wdh3X8wL1pTKn9cX6yHP079vW8qZN/v+8zuZ1Qa55rd7TvM65yrw6k8xrm6vbOAX+Auk4O9fLqxzfT46Xkddv1+ePk3Xz8x3Un0VOQTkNY++GOX59pNovyAgwk8UCLsOJl0f8eqc8UA60vs8Q8p+nJNGrROusU5k/FQaVw8NBPce0TRuBI0ETx9iW' ...
'o8AxoKVTUEZPc0wbsLNj/MJgx8jaeHAluBpcC64DT0EoP4uacikp5WG/Vx3U55uql7ZdyZA8Z8prjlNQf+37OlDSV/0lMv0x/9j+jj8+a7+39daz0s6QNO382O9piz6Npm+d8K3gY7z5DhztGpti27rgX6rj0JlJgLo65wC4s/w+zvvIywfgh+iutlPtm/qfRH/p6C91AhPA91Ejg3mOkS3KImXvu2i4fuJwx9TBMCf1+Q9hdFJtv9r8k8DJYBN4BrwKtoMGuOgRoDU4Hjwd9eVR5VNl1NatTOtVr8n7pE63lXKz39PuzbReZwaOPRVN/flgUO4TQT9Z3/HjNB4NWoEu4FxwPvgwamwZ7RhtGO0XbRftFu2TyvL72ijbjb+ifu5J38821hGgGWjhmLZAV9AdXAU+iho7TRtNXaBtpl2mTabtpZ5SH6ibhZXTlVJOqT4fLEx2z2S+8KOWoB04GZwCzgQnuUZ3JwqTA1Cf6TuDcq0yz3ZdqvNjEskV21cnglPAVvAWeDlq9I+6p3pHfXs6idwU1fNWtv06glNBD3ANmAqmg1eixlbQTtBGUF5sGSoWuD/qiO2TX46mfz1pf5w4AFwIhoChYFgksUxoeylIqvOu090+Ohv0ApeAK8AksBTcJfV9H3gIrAN/gmrIQx3QHnSm7KKMPwc/guKuuTe77UP9TtRGoW2gXaB9UB05QuDvaRdoJ860mGj9pm7gvX2eyjptN9stPO+HaOr+2W439AcDwIVOQftm/6XzuWVPMBD8D/kvjwye7BpdYT5Y7u9LHeRKvrQuTnLDP5cahC+GW/Vty+9/OR5Fb8fsqXM5mAKmOcZOvA8+B984JvM54NCI0b0TwGngdrAErASrwGpwH3gMPAE2gafA8+AF8DZ4B3wEfgA/ggjK4lTX74uz/Gj7VA9UPphXlS/KWrC/YPcLbBn1rO8yrLTsdq2eR9mhHVB4fbXBkyzsc+zjwwL2UG3kMOvYhdbxRDZU/V+e' ...
's+d6E8/3jQXXg1ngZvBq1Ng42+c8k8Dnpdq+5uu7EVMumk5uEjtfPk466d434gIwCIwDN4CbwC2Oacc/gBPWgC3gJfA++AB8Dn4BvzLvKKPXwCdR4ytoi6g3Ok5UwzH6skp04jGR/0Ryz7Ez2jTq4IVx6olpqU49IXqUKC3W6cfaL01ij2rFKec2/yJ7pHDgk6OgY8DjYDN4FrwAXgNvgHfAu+A98DH4BHwGvgP/A7/yXnGjWeCgiJGnI0FzsAjcETFjoneD9REzLvM0fTn4GERRLiWQmW5uwTGMRGMKth2yxyrs/rPtp4M2bIqcM0nOnya/n2SlzbYAxzx7Oj5qs2dIGrYdt99Pi/O9nY59nL6Or/R70wKfpzi+P6QvPtkN9/xstGN8EP/S0S75hPkCbrTgPdl/qeaX51dwTftD00ll3CCMHesLLnbMuuQPwKfgC/A9+An8BpbjxLvAk+Bl8AWIRY0NpF5Rd1RvgjpD3bhddOJpSxf6SF1R59g+oL59HvjtEtEp+v4XrN+mWq92n+NGMBvMdQrab3ssL53zsflMZjHojZMr4kAr1/gPfUbA9h99AcdDxwmUjWPc9PdfLwWv4uSvwO/gD1DHNfbxpYCfqiCyGe+vKOaxXgY+BA/hw1rwesSMidd1TX9qp2NkcbnII30r+7S8J8ov/S79r95fnRD2hMcqucZuV3T/Pf3LfmC+Y9ZSPAGeBs+DV8DrzAuuWR80Bs1AK9ABnAq6sSxRXoeDS8CYqJHBck7i8fTyTkG/Y+eF3/V1fDtysfWeukUduzHwvq9TUP/s9/ydPi/R11TlLNnY4FBwJ/gS/AB+Bq8hga8jvq7adlDtXrK/f0O7lPe9EWwBzzlmHHIbeBN8BX4EjXBiE3AUaAtOjJh1V9vBd+Bv0MI1crbBiS9j9BP0PYnkjG3fDyzdZXk/7sRve2kd2G0qu2+o9UI7dXRIfV4i9T5Y6mtDknT2j5MO7fDu6Ojt4CNwPn68DjwC' ...
'doBjIXzXgMmid2c4vv1X+CzhMosP5dW2idRfWz9yk9xHIn9o68MCMJZ2wTW2hXahUsD2h+m/Zbl+eukcx/kFNMWbv0Ax5Lme68u4yjL7WdTvJuLvYnKfYcdxFoIJUb/sKFMqV/8GPzECrAD3gq/BH6AqrlMbXAmmgDdBCeS9JNtVoALb4By7AN3AOWAYGO4a26L9luCYpPZD9HgJ+axjMYqOQ9K+UM6XCLRNH1no8e2W/vD4DtEj+xh1akgRtJMWgSfBS7wuuA4HK7tGt2lfaVtpV6nLWYW0k5wk8pBoX5RU7P9KsBo8BV4Gb4PfwV+O6VvUpQ0F+yPPB4ARrj8uTb9Bn0F/Qb2y5UV1rKTomMqVXT7sK9jj2fQvnsjUcG0/Jamf3Z1XcQe4AWnOAfOjpp6uEzmdYOnhjVFDvp4nKf9E+8ClSw9vA/eDteBvkI20DwFngengJlAe+awIqvA5EjgJnAJ6gLZIZJTr61BJp+AYp47vN3B8XSxlnXOE4+ss6452YaHwtYV9nHaBx2hTSfCz6lubJPWZyB9Qt84UO+M4e1c/5oEHwMP8jAMHgMPol0FH0AnkIF+1QBfQ2jXzKvSZjV1/to6VEH1i3f0eqHNeWMe87fZWealvlkWrNPijRThhU9TXDcr+hn+B/C8Dj/A90qwEaoAWYCyYC6oij9VAe9AB5IKeYAU4FgkcB/JcX97t8TN9dlXX8WVddcD2QZR91gvn9NF+3CGfFdpEPb6/1GHwlbaG79knHxHCngX9zCpwOE46Ax/6Ro0Np50+SfQ/+FfU8wuWg0eZN3zIBJVBTVAPHIz8nAUGRM0zTT7D/CtQt4eJDrWXNoTWP/XNHkM9XOpe7zus/PfDFyNEtuY5BZ+rLUiSbir79BzH+mGd8X6RsZFgDe/ZLTg/QfvWvCbnmdp2Rm3MIrEz6WjHrwEH4oR+UWPnaN9yAzKUzvb33eBBpoUPVcDAqJEftkGiIjtsS66SvFGeNH/pGMcb' ...
'iC8HR0x7266T4LyAopi30gs/uBc8B96ifaevBqPAxKg/pqLPCfl5uOPLBPWpnwV16zBLv9JlXx4DtXDS5fiwLmp0m/qsMhv8S6d8cJLvwXhzQcTESl0fNb6X/qWXlBvtvOaR46N81rcuTfIxCl+OBnlRX1ZZDiob2l/bl/4xhrSKgRLUFbAQ3MlyAY+CjWAr+BB8HzGVWjtqnrXx+dxocJXIm86d0DwX9gyJYw/DpQzKy++oy1pWVUS3bD0bLJ/tY54l/2oHUrXnKrdX4N80S5/0L9V09ZlOA5xwhCUPdrrfJkm3RJx0Nzh73gbdH/+Kg5LgHLAY3AMeB8+C98Cn4Cf6y2h8+VDZ2Co6ZMvGftb5HO/ls0k+l9wQMc8jqYf2c610z+e6GCeOR7rXg9ngNrA1amyB1inlljq5Purrod1n03br3txftzQSOg9MAJPBLHBLxMSEzgIngN5gKJgEFlOGoqbNSb2x52Oxn8M5U5zX0VNQHVvomHam2kbap1HWq77Xz9Rz+7ywetUHX0yNGpt8VUCv2iRJNxInXR3fay71q+mkUm97qkdKqYi5Xg/eD7gWzAa3gmXgfrA5YmJifQZ+BplRo4OJ6jyok7Z+lZTfcWxXx9HYh2dfhnabbQLa7OcCepxuPesbMXE7bwLzwO3giahfv5RTWw+DOrav9OwKJHQdqIFrnwa6gwvZbgTPgpfAF+Bb8BP4DURcI2vULeoS9Yr6xTEL9u9oc2hj9NUea+SxeNAuPRX15zN+GvW/0zTaJKmvRPpAlTo3Ymy744TTqwzX5EfTSUV+EulNWfwbRxkCD1IvkPFirtEnrSPqD+cT5Zd/xPTZp4tO/ST1kq5xve444VKwEOlujJoytGWcsktfYcttXpLr7snz+bvYXwKn4EMn0MUtONb9hVxT9YyfObfu2xB6HWynK7k48RXwJfgNbMPBt6PGvtk2THUl0V+65WUb/n0DXsc13wO/UH9dY1vZZmHfe5PoLMtR' ...
'70HzT/k6NQ3jXD0jZj0py4kyo3JRFP38cjh5Iu0peJhyz3Y2vujpmusGn4d8JHa1rMjypaJbC0W3urjh7MrDIqdav3lJ0tmTftok/JsG/gSPIf1zXN+Xss6XS11rWVAumZduaajPMfiitmvqlWXLstT5FhuSpBvm+ez1+NEc8AYojgx2BUvo2/FldzDA9ccZ7WddDRx/3hyPXyKyuE3k42H5rLrRM0T5qD0ojy/WRo0s3h9orxXF+pEK+HcDuBnsh+uVpi0Gj4Js1/Rf6DNmi7xo+d0l5cf8avmyncXninyOyHuoHEL+eWxL1Min2v9U7FsimcjDibdRBpF2R3Av28iuP+6sz1PYx+Y6ccrtGJGhN+T9OWmo76vxRRPX6CT1wq7vBUnSTWW+1Xj8mwfK4sKVaJ/BeeAo17QN2IZm/WuZnCu2X8uKfSM+tzpF2nFN0mAPnsQJOa4vb6xrtQdFMY5XET84ENc4DpwPXgBfg79BG9cfH1FbTxncIvJHG1BB9ETR9uQW+RzG3t8ouqj1vyFJOonsYWH6Tq7Bv5mgMi7KNSXHR81alF68B5RBO9fICn0E5UTL61QpMy0ryi7zzP4yn+nweQ7b+D3lnOOKsB674AeDcI0XwTdRc/AA0Blc4fp9AsrXk1IvlUS+8mUsYtD6Uzn8WvQhHePz8/HlDryp7xq9e0GuYf+F6S/UcP309tZ4Vlf8WwCycS8HgRNpN8Fg8C7YH/k5EDQAHVzz3PtmsTkqa5Qz9gGfsOqN7UzKHet1vsgm+4w6DsO63mGdzzJtnwb7czNOuCXq64Q9jyCd/qY+0mwMyrBMQA9wjeuP4X4kcqnX1/xQHynftlyH8Ted8O8t0fcXA+2LvCTp7kn7smbUxFI+kvkGO6NGXrQMKDMbRX50fFbzlY7nACPx5Vykdajry2sZ1+9PFnV7sxmucQdYBcriQC7oB0aCS8AM19gmHTvUfoQ+p2ggeWW+KZs3i16p3PD7ISI/occH' ...
'8a+Ka3T4wCJufzRim4H2FfQHd4J7wGjXlw2W3XlW+bHMVJY47sj86ljsqBD3r7IyEycc5hqZYV3Z8pHK/SeTi0OQ9gjwHPgS/Aqi+KK/6z8npNzOjfr+i3JQU/RIfZWekxuifc1yOcI1OqL1vSFJOmHaG3VwsabgaHAxWApWg99Z32xruKZsGkn9j7Bk41fxK5SR2pb88DkY+3Bst3PMkPeS56Y+PhWsqytpI2k/wJVSPzdKvXFeSX95z3Gh0WnQw+2UcdfIxmEBPSyKfl89XKcFuBRcDd4Af1DHaHtcv85YXyyLmVLOO6Vc6kp9cl0Bn49sl/rkPXQKUR5a/pfj37XSXuO+XConqaar9z0FJ/wp90zZukbuO53ji8cgvXPxphe4DFzt+uNWJ7i+n2f5nyHlzXK/PKQ+Xyb1yb9U0+Hn81yT/+4h8sNj46ImT/rcPTdJOon8ul2upfBvEpjuFvSZrE8t57B62BL/ro2aOpwiZanlmUr+bZ1rhfSq4sQ+rtE/3g/LuqX64DT4s+k44Va5h3FR/xlQWH0ciH/XuWYshGV+ntRF2PwuwAnVXJPvqgH/m0p52/LSGmktA4Nc069nn577/bWSMuoTQr75eaX4smXR9OR3CNK5D1R3/XEo9ll5H1pOYexDQ9ekwb9U/WTQjwxHwg+Cg5BuI9f0A1fLPdCn6D2xr9owZHnXdE26B4W0S7OiJt/p0IuL8W+syG0jKYOw86UfkjLVegrj7x7BCWNcI6vMK9O+JGT5PR41ZajjsqneZy3X1KneZ6r52Rw197khDfU5Af8mi41jO2+MEEZur3JNulemya49j5v4CvwVNfe+We5b+webQ5SDyo2LC011zTWY/6i0x8KW75n4d73VrvtK0g8jR29GTZnwLx1++h2klYkTz3aNrLMsmG9eh8/ou4bIL69/o2v2mZ0aUq48qZfMkPk5X+zX2WloX8eQRm+RG6brSTs4rNyUxr++0u47w7pO2PwejDQu' ...
'dP30aZMGhqyXwZLmoJB29hDX5K9iiHR4/41dkxb/wtxXU9foRuOQ8nap6H/TkOU8zjVpjQ2Zn4ki/+NC5meKa9KaHDI/08T/TAmZnxtck9b1IdPhXuBM60a38HHxyo6vW3o81zH7XXDdg37XQd5zvRvX/XBvR+4Hw2eqbJdTh/hcnuOmHB/jGlKuwxkvdpN54jgq+4LXSb5S2ZddfQJ/v32Z//tonN8XvK99sy/7rTH/9/9X9mV/GRl5BXwDvgXfge9BB2TueHACODHm12G8e/gv7Mu+wfHrywvU1/6B+uLnGY7+7ea+7KdPM69v3WReG84xr87NbZwCf3u6P3sFeTX7tC9d7N9HUJ+2OwXlNozdKcp92jmfnvus/f992vdsn/aKKIi2XsE5EvZ71Ul9Pqp6+l/ap72Nl7q8RQNwPXErJHIKeNH7d+zTfjQSbwFO83a1pWrv1B8l+ktHP0v3aT/V8/dpp2xRFil7p3jh2s/BfdrzkuhxovjkRaGr6iMK279d9yj8yDH7pOnaW86DzY2YvfT43LKS58tvYfu6q14c6xTcw12/1zyWcvZ8v/dE+7/ra0Wpz1TWMwf1KhG7sw/8Md7u7QN/tDrp3fhL9b4iu8nu7APf0tu9feCp+7uzD/wxXurzivZUJ7i+41O5Fvci4fpx7nHLdYfc25bzLTm/mjr8g2dshy3vzMtEJ/6+8bQv9OXUpXet16Aeqe5946X+3LUw+WS7MLifPPdf4bq/g7z4+8pT913R88L+iloO2aZNtN8894ThWsSaXvJ957WOC9t/3i6XVOdjBdt/iu7jyjVcXPfCPQZXJJG5/0v70HO/Hu6xz7lR3IuVcz2zcAPH0veCsV5696GnXQq7Dz19B9tlPO80L/xz3i/524ixORE9yUm9XWO3t/o7u7e//YIk10llflVPx+wt/bVj5u13QuJTwI+ev9892xJsR7Cej5Y6z5X8apmoDPwQopxVz3Sfd5UzW292uonTbREn' ...
'3Xvcvd+v2pf0duLvsc/1qNxXhXtrcF8JxkBhbAGuz+eaYe4TyHVj3NuV+3xzXQbn7nM+LfcS5NwDzqXjvAPO6+Y+Rpxny3mZnGeme8FxPxrOC+ScO87J4h4SnM/BPdA4N4LrTDkXl2PLnEfGuT8cy+O8XI7v8ZkJ10DxeYmO4zVHpR4F+oNJ4GrwkxduH38lXj8wuL+26xTUVc/6LsO6ln62z9Nr6nUnWdeYFPhOvw9CfQsTK8D2VSvEfwV9mP1Z/dwK69id1vFEfjD4mW14PXeOs+vv46Wt7agFzp7buWRtqOB+91yHwLVrtbxd4xNomySrkLZTmHn43LNikpVOKv3M3W1/7QkXOPHjFnDPDu43xT3ZuI6H+/Po/sB5UbO/ns4j4nw1jskfjBtq7SWOX0Bb1E7sSWexHYlsxrFiGwqLY8A01S51E1uUKM32YmcoA63S4Le4PwDXRKts2fuE52YkTve4OOk2zNj3vuTfBB+CFBajgfs1cE8Trk/nGkOuu+KeY9yjkvuJcU8+7vvKeFHcN5j7OnBNKfdD4F6w3O+E+8dzT0quPeHeY1xvwDnEnD/MuaucB8Z9y7gHE/fmyo2atUvcM4h76nH9IufEc44K17rVRD3WArVBnQwTe7k1OBN0Bt3AOWAAGAKGglngJrAc3AXWgw1gHH1erODYaVHEh5gh72dY6U6RY9Mkjd2JHzFFfj/NSmOK48ePmBZAj0+yzrVjSNjnsH/A5z60BUpRxKag31opvoyvS8SXLbGOzZDP0wKfpzh+W3am4/92pfjHleL7lgR87krLN9rf6bm2j+W5naS9no71Z4y5wD1LuIab7UjtF9h/6ejvcJ8fzjflOpWiiJtxrfRjNJ1/i3/t65g97LlHDPfL4HpC7oHHPXG55xr3AOXeDdxHkvu9cR1Lm6jZN4trXLiGgHu2cG8Szn3l+l/6bNrG4pbtC9q978S2VbXsWXOxY7kB+0Xb1Udkgfa0tNjSrECa7Cd4' ...
'YiPrSd+glfQD+lhpans/1XZdovEYYscG4N4D3HuE++swjpHdflGZVh9tP+upKq9FuR8kn+0vdsyazvk4sABMxQVe9QrG+dDYHswH2052vA99/kjZfjnE+FaiNjJjZHBfNq7d4J5A3Cf2Ic/43H6Bdt61SdrGRTFOwf3tuWcG1xNzvTDnDHMNyVrPjF9Rn9qKrpwnbVOOKfKeqGdst7L9qvf3UAh7acsf903jXjfTPF/+xnm+LE3V51Fu4us0inMdrj3c122udFBYLBLGBtrpmBg/Hzp+fCDu0c+9wrlHKPfl514/3N+Ge5Ixhh33kmF8A6535d5bjP3DfUj43D0/3lnU7EXOdejcQ5n7ZnJeJteQci92zi3nnHCui+T8a84p4hokrqvh3EOuq+Dcrjy38Pgnti051on//KuwGCnahuJ32obRdpa+8vu+wpQ4v5nk+G0wfd3dmCu2HdXXuYHv+gbOC8Zloc3le9pfTTfeMbVjN1rH9bx4x/T8on4OqDFfuH939YjZb5TxILjWmGvPuRfeYte35bbfps9uaPln2vfd/csf10zSPjkgzn3dU0Ttk0TQPm904seN4d7l3NeZ+91xz1buycUYk9yPkPuEcY8nxoviPv/c05jrO7iWjusBGH+J6/S4TxDnv77kJY8rw/ZSlST24EOxA8VF9zlWMUZ8RQ3R906i4/QdyeLOqBzY/cTgeCn7jOwr1rBkhH5TxzY5lskxzBfTMS4OlrlGRimHdjyRBUnkJytOunz+VJR2/3bHxNti3DbGlmT8Hu6RzkxwnyLu78C4krxp7o3PvWG5np97fTNOA9eGch0T1//Qd3LeNudtzhB7nGjugsbLsefuZDq7xs8Jju/a8XToi3Y6xjfZ79n+4Pf09+r37w60Sehf7O/4atuv3CT1n6i9YduoBY6ZL/ywZ/wq/dO0QFsszLjkdZ6fXn77MolcVYqTTm4R2qWPHRMDUGNuMdYC94vn3qfcF5rx3BiDhHvq' ...
'MHYC94ngemSuQ14QNevYGNeH62a5JpFz9td5ieVUbdpHYsNsWa1l2TDKadWArHLsM1F7ppbYyc/Fv+izFj5nOULa3uzfcRyJ9pHjSHw20k/qPR3t1oWOmXP+tOvL1DLLpix3zXWqRxNfp1qc63xbxHalMOyYRtzbnrFpuOc794jhPoTcq5V7C3OPRu6rzz0juHcd43lzHx/um8I9G7l+h/tncE8+xvXm+reXcLMvg3dBJ9xsb3ABmAg6xtIX/0jnUtuxWuo6BZ8L29Bn2rGScsTGKnp8iGVjeXyY2NrgMfvz9oBdtr/ndx1iRTfvZZETiB8UMXtLzaIv8HaNs6RtDPqI6wp5duNIueYmsW97Ix5fvHhMjI/B+B6nRMx+3tz7n/vocT8cxhjh/hWM08P1DYw3z3UPJ8Xix2k6OKADaif3E7u4yLKLtJ20l7SJqkN2+XNsyp4Hwnae1smtoke1A/a1Yyx987DvADfTZoONrpGPWaKbkwO2S+3Xf2Eeth0LiDFPGCPxzIjxvYy3yhhnXC/O/RO5LpprCrnH3gdRExOZ6/m4xvBt8A14Bzf1NTgON3Q6uAi8jkJ4F5wS821NqnGibNtVwvFtkv2sPX8vIpElO24UbbJiH6dN5rEF4qvtz/r+afFXF0ULnqfvOSZWlPaI8T4ZJ5AxSrh/Hfce+ixqxmq4DxDbJmyXsE2i7Q/6FfUjhf2l2o4vqvYWseNhMQYf4y5r/FjG3+RebUMjZg9q7v3MuD7cb4f78HD/V+53w/jVjBPM2Jxcr8U9Ql7zCsbNYtuO7Tq26WwdsO2ijonfLjbwTZF9+mraQ7WRtJ+2Ttn1Zs99sfuoWp/LRMfsemX/VJ9pv5qGftwW2rBM35bRVj2Y+d+xVxqvib6QMXUYz7V/xOTl7YjZg5Z7EHPvPe7Pxv2eubczY5hxf2euY/6V7SrczDegHW5kGHgXbMfNvwF2gs/BBTHfPtnPPXUuYLK4XjxH5wTpb+1nnnyl' ...
'naK80K9yPRnXjtHP3CHHFfpgPT4/6v/GfrX98UZhftRHP78s4/e0ySfJ/eUlkSedz2TX++lOfBu1yjExPbimn3sUve+aNgbbEe+Jv3g7gS1Kdd72ntoUjR/WIGJiA7ePmOdt3A+fcX24dzr3AuV+MdwXg3NSOQeVbSJb5mh77hE5Y7tdbY/KJ22U/by/m8imlo2OOaVa/vGeRzGWPeOLr0S6d4M1rtEN2lFb/nUsQtsq2l5pk0T/y8bJR5k06T/9CNd6ck9f7p/MWGTcnzrXNfskzQW3gldARWTib3AjMvAz+BAZ/sLbNa7ZRGfXOGflHF+fywvUReoesX0J/YftM2xfskVQH7NFfMp2r2jmjzE2GeMyMg4I911mTA/uIfWXa/wjfaHtH2nzfi3E5xfFczKNWXRExMSRY+V+DKIZfty1BqJz7O++Im3GVXKP1McT5d5oO/5yd12HGsxnon3+kj23VbiHPPct5b7BjKnC9cl3gRWumbt7n1uwzG05tWXUfgZjj/UF9YuVmeg+qsS5jxf3gX8l3Dub+95yH1vuO8S9rnW/W93Tk3tPcD8U7gHH9e23gRq4gQagJWjPcQrQBwwGo8BVYCK4ATwK/gIzcaNLMxPHo9Ox1clS17Y+ax+ZZTrN8ed38PdTrLTseUHlLWjzb7eg/af90c/0AXylH1C/wN+sEft6u9ja4OeV8l5tsO1X0v3cnLHpGK+Re/UsAneAnAzj4+jXbPtJ25noL/85UJJ8FY+Tr3ucPfO9XLTN+IfcL5n7YVZFgoeCrmAQmAxuBk9kmDY/xyAoi5RBttdqWDJ1lSVHWgac38C5rbx/znvjHDfObeO8bc5p4zy2VNsZu2NPbFZFzHOy1RETY+OhiNnvbwnbFGA1bTd4Ahd4MrOgLVI7atdpD9E3tafx1vYMdnYdh2DbXtv3eW7i+24S5765b+a+sD9FzZG4yWYREwOc+8EzDtYPgHGwGE+A487cL5R7u3JfRcZwZxxk' ...
'xgrlfvLcs5L7cDLuD2PEMYYM9zXn3jfc15X7lnHva+4/dRAK9bAMM6e2KWjGPgfrD5wNODe3L+gHRoIr2bahXQRLwTLKN3BRIRlgf1CB8gLmsB8HlmTuGl8xzNxMjbtoz8ss5fgxGHUepf52kuPPBwgez7DSnxI4j+0EYo8td5S2Q3n5XnWho+Wf7xJ/bfts+/3SON8zLfox+xh9mrZTNA31+0ulHaDp8Ri/WyzHV1if9Xyeq8/bVE95DT3G64RdB8a9x2Zaflf/Uk1XfSb3YON+bPHiTrJvnSjd7DjpcuxwT/xCqjTFv+YREx+bsfG4Py1jOjDeC/fs517AY6Mm3hz3JT8cGW0BzgMXguFgCpgK5oBbwUqwBZTBjRyQuautaGbZg/OlfWTbg0NFz7uKXg8SnZ4ken2T6DV9kepyE+sanFPEud6c58053pzfTV9pz1nlfG6uS+Lcba5L4rztq8V/zhIfulz8qF4j1XHJwvzc2ojZ130OeBhsAFvBU+CZTOPzVWZpF20fWDWjoN+y28v2uFSZJH6rfpx874zuex+TKsdETGyiTRETD/X1iImh+gH4GvwNiuH+DoiaPci57zj3yuQ+Z9wfmvvXMc4R92Cr7pq4E9zHir6c8Z649zf32NoGPgUZbBOB6qAJOB30AEvAI2Ab+ADURMGeAEaBK8EKsJJj++CbzMRxRtWnBOetBeOPasxE2w/Z5aL+R58nLnTMeJj6F/2NvvL5IcftmS8dR8vfnz5i0Pxpm/Qhq532oLTb2H5bFXiv5+h5+tlu79nv2TaIlz7bftoGXG2913OoG3ruNsuHsK34RGaa5nNEzB5p8zJNm5ztFbYn7L8w8zm4x2WBuKsp6PHe8CNFQQv8axkx8Vq3REy8Vcbheidi4hszXmt+fOOoiUXE/eu5b7LGseobNfthMx4xYycw1hT3euRehoxTxPgq3HfuEBTaEeAYcCzoAnqBYeBiMA3MAHPBPLAK3AM2gqdANRR0' ...
'HfAB+D3T+NM9tUFBv2v7w0R2iPbmcLE5LcTu2H6Z/uwq8Wc3iD1aLjbpUfHPNS37c7Tkm3O7dK4Fn13ymQDn5+rcXM7L1Tm5bNsfL+363oG2Aufp6h7RnJ/Lubmcl1tT2vJcE6xrqWgvh0j7PdieuEvaFOulXXGA5PtdGb8sinUJjME9G3ldCx4Hm8Ht+OHDmb7O0w+o36b+03fH88P8rH6Y41GJ8pkTJ5+81t7ym+sjJn/ch5p7rnJ/xuH44lmwA7wFvgJfg+/Bz2B/ZPgHcBYy2x+8DSrjBquA48AJnEsPuoDzwBAvcZxf+iJ9pq3PqRc6/rMf+h/6I/ol9nXYbmL7SF/1OZK+8ngitH2lrzzGdtcGt+B5/Mx9KHQvCqLf8Zp63TD9EcaWXp1p2t8rLd8Rxm/kSj41nVTGTfeFzW8VMTG5XwZfRExs7VjUxCdkTBzGDGIsQsZOYMwU7ifLeCzcx5h7h9bDjbQFx4Pu4BIwHcwH94L7wWZQHzd5Jgqkr2f8jMp+Mr+SzH/YvmNYhj8GcZf0VdaLn+CaZ+oB/Rr7hJwfkmjspGNgTETHjjlurGtROQ7CNaijxE/NDfgn+qUzRPfSvZ8O44M+Qh+H/KyhHoIXMo08q/2kXK8V26nxUGyb+I9dTJKvROsCdteuvYx/v4BiSKQCeAcJ/AT+hwv+Cv4C+wXm1ei8GJ0LQ1vGvNKebRafoH5BX3nON2LzdB+EnUnuK9F4cKJx6ngwJv0AvJkQNXG0dyIf74E/wKVIfCE4BBmo55l2lN0mUptOO36xtG3Udu/JX/480yR+rXSc+/zWCWcnGBtwIvUEef9IGuqNwQmgN7gD3Ae2gkORsUagM/jZM23Di8WGvCz+TO1Gd7EX2nfjs+B1okOUFy3rw6xy5vMaPqvJlfK+V2yMljvtzE9pmvfLeK2MQfxKpql76uAaS7f+6e8nqY9Sca6z00m93dAaCT0Jno+YGIMv4eB28Dkoz3rBBT6hvoGJ' ...
'9KXQtWqxXeNrM1+qczym3/Mz14vTbnDNeCuxO4S+gPZHP/N9fbFDfN9X9Psvr+jmlf0aMTFyGcvsT1wzG4lcBm4HD2YYH1ZOfBftUAXxS/PFHxX2l9++SFKf5eLku3oa/fdW/HsB/BExMToZl497pzNm6ocggotXAR3BSeAKMBYsBg+DLyiTMb8P94X49JqWDr8kbUu2J48QXaYesx82Q/SZ/Svqr8qaXe60fWwL0P5pHZwg7YBLA/VBWSyZxnmt63DCRny5hX0Dz+io2iTKu+ol0fWkqdRnutr5ryCtN8HQqIlbz3gcjDn6I/Bw4RfBfrhoedALvAn+Bnlsu6PcaoMjrH0sgnPl7Tla9nMJjsXwPN37gb/jvt8aV502/XQLPc73Wp56nPZP7TntScUQ9RnU5zaUc5y4BjTNNPatvPiTxoGxHcfZ9/rZFv9eBTvAvKiJlfkdKOGa2FeM68a4FAciE2vBM6A0MpHDPj9wkfEZnnkWwHY3x1huDMiGrfvFLN1WOcmQsQ/KCMtPZYzjLlyjwTUZxQNtdS3jrVY6TUXWpqfJXz6Og5vBU5kFbZXqo/rLBUnqb1+sv9uI9N+NmFhj+WN4OHgMeB6UQWZOAaeCPDAevA1iyFg5UAOcBraBr8H34A7cXC3oSFtrPqY9d3yiU3Dut40931LnmOvYL8dWud5M9++nLVwntkWhn9DjJ4mfUB/B7+164WfaUdpTnk97WkpsTth+9lP44gnP+LMFVhs31Xl76dDdJyJm7TDjmq5gWYAfQH58H/AsLlwKF8wGVcFh4D3wG7iLvtAz/WWOiVLvVV6+E5mhDVhryUZpkQ+VjTukbazyxmchXKfwgYz/cF0Cn4U8ZaWRI2m8Lf0opvFEmvT1Lpz0NL643jPyTps1w/OfZan/bJhkPKN6nOtQAIpSX3eHYyMmTh5j5P3IcQzXxEtizLHnkeEXwA7wFttM4CtwEDLfCrQBx4JTwKkgF/Rkux8MBa+Br8AB' ...
'KJQO7OOAQWAbeAu845n5CHb/1p7vqeNt9poS1XWNo6jrSWx0rrbag6fE1urvtb9Pv9RW/JNi+6agPaOP4jmsf/oo/azf6/l6nDaetl7H6TQf/I7n6H4rYezHa2y3esbXugH7kcq8/3T5/93lafzbFjExtteAt8HH7JNETWytV5HJ18B74H3wPW0yMlsbHA6OB2ey3QX6gn5gJHgf/AqKowAuAG+CDzxj29hvoF1Tuf9QZD8zgczT1h0ktq5NAnlXWWe/4lxLxmnfWUd8lsv1C1y7wHFsrl3gM11d/8n1VVwDyrUL2XI92lWuY+B6K3ttKNc1cLyIfdeY6JWub0iHvVuFk+4F97sF7UFw3uu/Yb/p6yMmHtNxuNgIMAF8CdrigkPY9gNTwIHI6PGgOxgMbgBvgz+ABz9+FugR821EpuM/g7btE+0lP9MfPG3ZlGmWP+gg43L0gzyf0Ico9J8Kx8NbWTZC06Wv4fcdZNyOaXVI87qO9yIm3lxdJHY3eMQzfp8+njabvvz6BONuYZ4DzLHS/bftB3AD/r0P7o6aGKWM+c544+VQJiPBNcjMp+Az8B2ox/oGI8B1oAFupA+4ETwK3gcfeeYed0ibSu2c2jg+z6Lcqq37UmycyjDXgvMZX3eR20NFdmnTKP/vif3kMzKdL8J6pV5MtGwn12/SbnIN50WiF3U9P13WP9dzfpgmO/IITnoUVPB8O1/c821ICe/f2c/ZhPLbCqrhwvXBkeA0cD64AFwP7gTrQDHqLmgErsRNfAI+A3+CGPS1PKgCBoHRMb/PkuEUPl9T5+xxzLGljE28IrbleM8fe+Qr15hpGdNu2zb8XvlsH9Nz6UMvEN/4ptjIb8QukrPENqbT7jAG3zn0k+BS+nHP+Hz14yPFXsf7+zesr1/L/iB4GnwODmZ7EJwFBoJrwWywAjwOfgG/gvOQmfPBFaAhbuBrz9gZlbd3ReZU3ihrEwPyprbneLE7bPPwGRfljvZK53uy' ...
'jDlHmfOSOSeZ85Bpuzj/WOcefy82LFgXX3jpG4dcgxMeg7ytZ7vX8+3rdaIv2ha3+1E7k9Rvon2r9maf6TmU7S148xr4BLjIUEmwHXwEarF+QUdwMdgOvgU1cFMng4HgKvApqADdqgoOBY3AyeB0kAemxBLPv9N5dpyHRfvQU1jomDkLtLkVpDxbWuVsj3Hy9VF5ZWxD1ks5sdmPWK/6nt/T3wW/17ZLBfF974v9I+XFBj4q7ZdBQrrGRX/Hvyb48jIw0zO+upH44xvj2JB8O5ZEvvbmvq1Psh8IXoiaOMXzUJavg89AJjJRGtQFbcC54CJwHbgF3A02gbHI4HDczFfg1JhvS56TMZt4chq0VxMCdoF9qIEin5RHtXWc98fy5pqw4DxTroXg+jCufRgcxwayfjjPhuuvdb+I3CT1vzvtiwdxUhkkMN8zdoY25irPb1uoPfk3z29ivHjGDn4GfAf+h8z8Dv4Af4KurAswDsxgvwDcAO4A2bipdvTR4HwwAtwOMlC+h4HGoDWYE/PX1tnznOz1dvacJ/s4X2m/iT2Hif2dEpYt4TgrY6OuFZ+ovyHq/9YGjqs/5PlXWH0g+5x5YjNpJyuIncwLIT+27TgSB5sggcc9Y69pn+cFbEaq+1UVVf9kd9iA/D4LXoyamNQLwXPgDfAF+AHEkOmyoBH7mKAnGA1uA6vBkyCCm4mC8eAmMBssB0ehMLqCMWAZ2ExZQJ30iRl5flLsD+V6nsi22rXvktg2u52jOjBOZH6GyHwZkfchIusNRN5p+9Zb9pTrtLgnMucJ6nN/zg/ks8Qy0q4/Ttr0IwI2letXuRadYwdcj861rEtEVjhncLhcm3LDOTq6n0Qqz/ELsw+Mvb0YJ98JFiHxX8Df1BNcs1+soK7qGEQ70Uf2CehX6CP4Ol/sBdv3h0mZhR1/PAw/3OgZWzTf0p388fAkdrdMnHSdNOjNE8jUS1ETn5vxuF+gTQUn4mLNKbvgLlAbGTsb' ...
'XMEyA1vYdvB83aHeTBG9ob40svSB9UHf00XacqyXhlI3j4vecZ9frsfgszE+w6aO5dubTLMu+jBLhxZJGf4aot0dlJsDULedwfngspj/XJG6yrYe9XWztMn6FOH+RrcjM2PwwwXgAXArfngbuAes9Ixtsu3ObLE1tDPLEvQB7b9U+6XxZIfx6S/HyYtANyRYM2ZkqKe0u2h3WK7TrXuiDFVL47yNO5H2Any5ENyfacrPLjN7LbDu07ozyXUTzefbkzbKy6jIk5HIMfhxSzAZFyuNe64EzgTngQvBqJg/52u4oH0P9jsof1s8f7yCemrr5RWig7+JPnYQGe6cJn8/ASfdiy9WecY+0A4sj+PvU7mOLUcP4YT7kEDZmJElLS/KP8dZy8TSP+91EjL2JHgAJz4HngcvZZp7vlPu25YrXQ9gz3nVeQdFLU/jkMBzoAd+fA3liW0M+nKUy0AwEowDk2MF5/EoOu9O5Uj7r9TdkzMKyqrq8ZnChUJYv/cK/t3gGt2g3bDlZ0OSdBPta7I7vu1V9sPw41dAH/xwKpgGZuFiB+OemsWM/3vIKl+u6btKypfyyDJm3tm+45yqXlYdsP9cy5pHlQ57dhPKZj3LifLlmTKbJHJKHVE5LDD+U8Ty9yb+fQnepKwggY/Ax+BPUAf3PhZcA2bH/Oc++vzZXguiYyiUPfZ9nhQdpHzny7ilh2VFtgeKbBelnLyDPHzLNjcS2AnOwI8HgM/Y1wIRz+8LUJa0HChTfG7KuRx8dqrlxLWinMvD+Tv9A+WVLjl5Atd5FF8+Rv/vGbmx5dve80LlZG/Eg34NuvIT3uyHxD4HrZHQIPAW29RgBzLQHPXZEtwUKzifIThvn6+8j+9Fbigz1On1oiPUbUV1hu9Vt8fGUn/uRpv1jGd00JG8OUna5yXjpPPibspfkN9wLyWQ2BvgQ/AtaI8Eu4ALwXC2q5GRF8B7oH3MtNnZR1UZ1rJXWWYdcL4R+6KsA5a/1hPH' ...
'Ybm2mXNVOD+F68A4hjJU6ozlwLknbUP4AZXbUvTtni+7HBP557lWknRjcdItLN7PKPx7EZTDDyfgBz+C2bjAYq/g3BedM8f+IJ+zUoapX0Tf5+uYl5521bs4KRMJPOYZ2xORtO2/vbUP4Bhc/1VQCYl9DH4EJyKxs8FoMAnsj0zcDNZ75pku+4hl48gm5XK82E2WM/uMdh1wrJ/rDLl+nuN0XEPPemFZzJHySFW+tM4/xg/P1XaQ6McLIdL9Z9wciXue0c1ooN+eyrqn3a2fD3C9v8EnSOQncBISuAQUwwVvAV+C3jFTh/Rhb1h1OFr8F+tCy4Wyx3thXXPsVJ+5eFLHfBbbIw16/hDr3DPytb9X8Pl1mPo9DXnrEjPprReZ7BAiv1q/WezDZho9oOzb9ZuKvw7W4wE46WfQHSd0ihn7/onUJ+8pS+qXeTg9je3Jh/DFBrAJlPdMvahMFfMK9mW0flLpZyWywR7bcqAaftgR9AfDref6lJFycl3mQfOmY9vlRL7D1u8YHJjrGd25JaC/eUnSzYyTbqLxkOKUH3A5GIYEL43590+/rfeucyCYJ86tGh2incJjWzONfO2t/uhvSKA6fjgdvAq+BNVxwZPAABDF/fTl2IaMt+ozWX0WSzksL3Wuz0TYL6V+HCA6sknkVuWgvMgPdadTyHbdEZ6RR63/veFn+cMSIAscDGaBN8B3oBkufhFlExTHvfWPmTJWOQmWdSkp58FWWfPZl8ofn6fzmZc+R+f9ch4xZTIm4+BF0d5ahJNy2B4F54ALgYuEJokcUE63ZvrPxUqIX7jcqmc95yTRnzD1fKRn5FLruXqS9ntRrG/NRCIlQWVwCO0OWAZ2gB9Ac/pacDG4DBTjmAzHUGMmA2o7aom8LLJkprSU8SCxqa7IDcvaDcga98fj8xCuAeM6EpbL+ZbMeTLmPSWE3wnKwu9IIBPpZYPxMp7eXvwN+/98/40l72HquY5n5E7ruSjbYwfiB4eC' ...
'VWAn+AXUx8V6gst5UdzLQTFT79UD9U1f3EN0l+XDslHZ4D5S7COzj8L7yRW54LOrqmmsl6tZVhyTBzNjZmyQdXKitJmDchimXuaKzGu95CVJZ0/8bF182QsJrQY1kMdbY6ZeKNN6f7w31hPrhePXnFM4J6SfnZ9p7kmfI6SjPq5hG4f5B/ViBddI59tGkSmVqzD1cbfIrdZHOtq1vZHAvSALeWsaMzZJ74n3w3ricys++2gc4rmE3aa9DwefBQ945p5YL5QFHZv/Z31ukusU1s9oQL2O+eOtlLkaIcqfn5vETJqN0tC/ehEH1nimLO71Ct53XpJ0E+lZPH/+Ib6cgIQOQX4bghYyvqvPqHQ8l3XRW2RA5SBse/0IHHjKM/XwQKC9nkr/JJE9b4YTPgW34ofPgbrIe7uY8d075f6bSRnw/pkvlgv7Eswfx7/bhLhfLes/cOCYmPPPPgqs3yYh9f1pz8iIlls69J0JPA+OQt6Oixn/11zKjfnnffC6HONtHdLe3uaZelG5zk2STiK7YctzCxxshTx1k3FnjiuzDUoZYP6f88Lpd09J+7wQdq6Ar8bBhWznSXo6h4z3cZvUQ1g9y8APN3gmgdsCepaXJN098dfX4sv9kNCdYBPoFTPjip/K/dWXe+T9Mj+LJU/nh5Aflt9F0u7sGUI/9R6WsK0cM3ljuryXkWmw44/gQFnPLyN7HCY3Sbq7Iz9nIH/dwTAph02e/8oxs14h5NSu36X4cVekNSZm6vMMuSbLjGN1o0LagZKeKSctl3S0u6oigRNBP3BVzNRBWUl/uTX+VFbqPaz8DKUdi/nXY9/4mjS26yNIawAYASbG/L41x1X4eqLUkdZTWLvRGD9c4ZlyXFpEdqMpdQzsj/wOAdNiRhZYlnq/vFfmhXN52d/kmNPkkHbjBukLTU1DvY/CD2+JmfwxXd7PTWms98pI6wraTnCj6Lk+Y+erlp2WX7raAaORQHWkNwHMFXnWvDAfvO8D' ...
'pe8/Ow3leCl+OEP0h9fk9aenod11ONKYpToS8+8pTDvgyJhJt2FIOZzkmbb2pSHbJfd4Jq0VIdJhfo4WmToyZPkcGzNptQrpF+73zL1NDXFflI+tnkmLf2Hu61nP2KytIcv5bLHfz4as99yYSat7SDkcKnYlN2S9XxwzaY0ImZ8rRV8vDpmfa2MmratD5ud60YtrQ+bn5phJa1as8PlOtRyrTybH2S9u7ZkYbPrdR/KecQ4Zl+1L+cz1T1xPeSr4kXIWM/Nm2K/jPj1cN8I579TV9tLXY7+Yca4ZL5FzoDlGSJvM9SWco8X5NryHW8Un3CL30byQ8ogG7kPPY9ny92cv8X8fjfP7guWQkT9cxs91wBBzeMAQOj2n99D8z/2GDx110Qhn6KiR/DSif8+L+sjPd8lvqUKuV0KOs42ov2f8okT3WzfO/TIupLazM+XaMTmf89o4Zl3cKTivTp+lcY2jrmfgHhJcj8c9ALgOvLJj4pJwzRbXgXIPE+4TbMdpqwEOAjUdM6eeewBxfhD34uCaec774RhHXfFpHNPTOouX56LM3yHgUHAYaO0YPWsLjgXHgXagPegAjgcnOLvqkTZVtT72D9QHP89w9O/b1vKmTf7/vDPNa/Vc87pAXhtOM6/P3iTfzzGvb8lrovScnRIWYKcc30+Ol5HXCvL67Xrex9JF/n0E9WW7U1Auw9ghjnlqvaRrHgLLdKZj1sJx7z+tf8oF5UHr/VQh/zl2Ej36N6xrpg0+2DHyWBscDuo5pn/cCBzpmHhitCdHgWNAS9AKnAROdkzbtRMYAC4HV4Bx4EpwtWNiRbEPqvMiaQfs96p7nlXWPGbbjwzJb6a8ZjsF9da+J5ar6m4Zx58nV9pJHEvL1lnPSjdD0rPzYr+v6YRrt81xjM1wnNSfZ2cm4SzQBXQD3R3zHJ3PTrlHdND2qZ0q6ST/C9sPOgWMdYz8UF4oQ1eEKEceGyLX/ee5VhK921v7FKl9V7uu9nwD' ...
'eNIxz3hfBTscE5f8PfAd+M0x8cvpU7tHTNxf3o/KnMqgyqGtO7wXleVWAvX1GOt7zZ/9nf2eNm6G9arvg5+Dr6k+t47uJvSdbA/VB41BU3C0Y9qtXcE5jlmvSXtGW0Y7RhtG+0XbRRulunCENd5T2F9RP49ne8De17IZaOH4+z3kOaZPRltNO00bTftM20y7TF2knlOnqNuFldM4Kae9Mc/qNPAh+BL8Av4EfZBgXzAYjAKjweURYxds+WYexgsTA9C/Umd2WK9BfVEdS9WuJpNFttnYTjsRbHJM2+VH3nPE6Dz1XXWdOk69/ttJ/leU60PYvmSbsiM4F1wFrgHXgp94zYixV7RVtFOUO1sWtf7s+6a+2T5e7z/V55vB9pbCeFYLIiYOL2M03hkxMRoTyZG2v4L8W/xCZ3A+YM9tDJjgmP1b0EV0VjhmD6j7HbMP1CERExP8TDAEXBEx80n5vJLrurkunfdmt6nynMTtH9oa3UdXdamBwN/TztDunGYx3vrNoYH39nmqB2zr8XkzzzvOCz9O/ylfI8aO/On4f6k+97HbRxcAdpz7OQXtsP2X7uf154G+4HOeGzHzyMZ6Ri+ZH7YD2AZg/dJPdZc8ajlovYd9brcIXyyz5KpAv8VNnG6LOOkyfure7Lfsa3qAYeASx8TG5d61U0FxFEp5UBnUBsdFzF5CA8CwiIk5/1GkYByzElE/jlntqNnb/KioifXTBrSLmhii3HP+rKiJJcrYIblRE1OUe1VfFDWxRBjHYFLU7Juucc9qgoaglWvinx3rmnj3jIN2Jujtmnho3IOMMdy4Bxn3B2LsoJ2eP2ZDG0O/oXYj0/H7Zao31CG7f6TE63Op37X7b7ZuetZ3Gda19LN9nl5TrzvBusaEwHf6fRDaVNpmhfeoPtI+zz7HPm77pqURP/a8fdz+rH5tqXXsdut4Ir8X/EzbpOfOdHb9fby0d3hF0y661DExoa8Hs8CV+PHVERPLh77Obodo' ...
'u6NcIW3xVPuFfB0WNXWj6aTi/3enfbUn5IL+4DJwHbgB3ASyIyaG4QlRP47hSDAKXA6mRE3c4DlRE4Ori2ueXbMtQX9yieOPT1Z3jA1qI3bkdLEZiWxFK7EJ7MvQtvWLU5dMT23RWWJ/EqXXVmxLlTT4qYn4YkrElyUdp8lPNyNxusfGSzdj3/uOfws9HaPPo8Cj4HGwFTwDXgKvgRgKbz9QDJSOmHgDjHuYw3oAB4F6EaMnJ4Fu4DzQE3wFvgN/gWjUxOvMAVXBwaAJaBo1MbLbgk7gDNAdnAcuATNBBWS2Mqjmmhie3C+T9cg97RjzjvvaMe4o98+kPHCPO8a/65Nh9rpjHFLuM8XYo9xrijG1uN8U42qNCIxLJvJVtp+yxxzt8TO7XWz7wKnyfqqV7iQ5NlnSmCRpTJD0Jkv6E6xrT5LfT7bSmCTpTnUK7qM/2To+wTpXCZ7Ddj/bpYr9nf2bqYH3k+N8b6djH6dvWib+iq+LxF8tso5Nlc+TA58nOX57dYbj/3aZ+MBl4t8WBfzqMsv/2d/pubYf5bntvfSsj+bczHER8xyN7URt69t/6ei/jMHFrgazogXLOnidNkmuk8h/8vxx0jfRdPKS+M+9uY9mL8fsW7g/PpQAZUGFiInLWg3UjJhYlpkolxrg8KiJEdwSdAMXgCvAzVE/tiXrgvYwZtm7oK37SuxZjmXDjhTb1T1gs2iveoos0IYWF/tZPpDmt2Ifq0r7/yixiV2kfa9pans+1XZbovEVMh3cCGaD8fjhtWAluDtSsI2iMq0+2X5uUkVe7X5kOtfhDnTMXreMHzkXB24FeZ5pS+kz2ssEXn+A9Vmf2Y3zUp/fF6+9O9opGMvyuqjxp70DbbZ4f+keV7gYlIyYeK0nRf0YkRxnop60FB3oJu1K5p26w/Ym2516H+lY33JXxDzL5B5EKk8jPF828qQe2riJr9MoznUYd35ft5vSQW8wFzzimP2ct4CnwQvgFfAmeAu8' ...
'45gx+o/AV45Zz/kr+Ivlg4LpCs4FuaAfGAoujpjYAzsjZv9mxjn8EvwZMfEO94+aGGrZoBZ4FDwGyrsmFmlV18RCrAdauiYeyKmuiQmSCy4Dl7v+/tSJnt/atiHRs6ZyTsE2lF1G5Ry/LcTvtD2i7SV95fe9hElxfjPB8dtS+jpCUD9Cu0f7Nz3w3raL+jo78F2vwHn2e6ZNG8r3tKeabrxjaqOmW8f1vHjH9Pyifu7GWNG3g4pI4EBQHfwMGuDLfiAvavZ0VPts+2H64MMtf0ubvbt/+feVpL2RaB/nomhvxGMQeAxsBE+BZ8HLYBuoRN8IzgHng15gIBgOxkRMrO0f2R5AmVQHA8GV4HpwiGvibDPGdj/X2IpEdoLtnuwkdmBnxI9zSp3nuMIo8QtVRM813g/rOVE/UOve7t8FxzTZ12Mfr4olF/SHOv7I8cYL3DSMW4PFrpFJyh39/ACRlwVJ5GVfxBWZB94FH4AvwDfgZ/AH84trz4qYWC6Ma7lf1MSiZSzhU8HgqNkrjPvzH+6aOHQ9wLVgqtjfRHMC6GPVftpzA+znYUOcXcdfL7ag76EPejPwnm0Mfk//rn7+rkC7g/7E/o6vtr3KTVL/idoXtk261TH7eXI+OP0o/dH4wDhimHFDrpnU9PLbaUnkam/HK3offAy+Bt+D3x3zRQ3QA3wGfgMZKKjSoC5oHDWxiW8FB7gmbviRoD3o65r1zYnkVO3Ye2K3bFmtbtktymlOQFY5PrnTid9+qS628WPxJ/oshM9BGkh7mv0zjv3QJnLsh88uerv+OoBU5Mhup94GJuLELa4vU4stm3Kn2Cva6UTXqRrnOjuL2K4kYyhYClaCLOTjYHA8OCNiYnQy7ihjHDMm4XywIGribTKOFPfl/wJ8Cf4GjI/HmHWMWcV907jHKOPlMVYeY+Jxv9HcTLNn2iDHH0cLPpPWcTE9Xlw+67MlpYHjzxPW35WUc+3nsza0Y4sE+t1SFnp8oGVX' ...
'eXyw2NfgMfvzqwFbbH//qvST7kkifzq31JaLPKfw9tZ88AR4Drzu+HHbuecs4+fQp7DNwfYG2xrajqBPmFDIsxT+5fvfJPasqONELwOrwGbwPHgD1MIXh4ITQWfQO+LHVWfsZsZSrI37a+aa2M2M26zzJdgGY/uLba8aAXlXe5gh9m++Zf9oI2kXVVfsMuf4kT33gu03rYc5oi8HB2xouuYZLwCzXLPfPONhUB6uF/2bGLBNap9Sifu5t+3SzY7RlwfAYRETI/E0MBU8FzHxTBk7mPHyGCNrW9TEzGOMLMYRZjwDJqT72HIPW90jlHvZcn9Q7m/PNfDc89jet9d+hq12o65T0MboOWqDbBtV3PFtj/2sm/aMPpX+k3b3NoF2V7GP0+7y2K3ii+3P+n6L+KNB0YLn6XuucagTKzr78wn4gb/DD8vjQP2oiV/KGM6Mwcy2B9sdTFjbF+9YvqKwv39be+oWcC9YAz4D/+P18UUd0A50AheCEeBSUAn32ihq4skyruOnURN7kWNTTcEJroktz7ndOpeLbTa219hWs2XftoE6Vj1P7N02kfm/xfapPbT1yK4re76J3dfUOlwsemXXJfuZ+iw5bL9so2vW2Kntom3i3i7/hXUQi8FD4HBctzXoCC4Aj4A3wD24+XvB62B71MQkZ6yto10TP3qw6+9fzPjBbTJNjGDum8W4Bozlyr0utnm+HbKfO453fJuiNkhtk9ohnqNzb+w9prVtxVfaI/pS+kyug1rgGHhMoW/V4zxPz7dfbT+rcZnmRn30M20R2ZzmcfXl4KyIidPMmKncY5jtBrYN3hZ/8EYCW5PvD5Pko0ScfGxw9txu3AnWstzxoX7ExBU/GXSJmLisjMfI2GndkM+BrpnjyTmdbOfYckb7skJki21vtS8qk7RD9jP2s0QetWx0nCjV8o/3PGgeTroXLHNN/OLVrtEH2kpb5nUsQdsi2h5JJQ5QWB0ehDRGgsvAwyiXo3DwJNAd' ...
'XAxm0ya7/t7PjDfFPSm5rx3XlqpuEY6tjA98VlR/NQ4TdY+6ZvsI+gXbF9g+YqOgvoPvtxTRfKzVoD1+MBZMAJMiJlYw94Cmz6N/s30e7dr/CvHhqeYzmS7dBe4DDfChA/gD+Xgf+fjLNXrG/kJd0TH2UV+QNuByuUfqX3u5N9qK39zU59Mne06q5OFHV4HJYCG4AywBS3HdFeBut2CZ27Jpy6X9jMQemwvqEysz0X1UiXMfL+5l/6nczDYI8toDDIma+H+MPdIGX3YC54JeYBC4BFwDbmY5ZJjYcEeBthxbyDAxmAaAYSAPjM8wMZnWZpi9ZTU+nD6DypA88PMQxx8LnSh1beux9nFZppMdfz4Ffz/JSmuCdV45C9r4eRa097Q5+pk2n6+0++oH+JvVYk/niW0Nfl4m79Xm2n4k1efFiWzDw+CUiIlbxrh5C1yzdzh9Gv2YbTNpLxP9pbqOaE987TpwKtsnYDgyn4MEa4IzQf8MEzN5FlifYdrxHEegLFIG2SarYslUniVHWgacU8C5orx/zi3jPDLOH+M8aM4b41yxVNsVu2NPbJazPQBWgfvA/eBK1MEitiFcP6Y3Y58+kVnQFqkdtev0XNE3tafx1sYMcHYdV2DbXdvveW7i+24S575Pd/eN/Slq2K45AjQB09k+Bd/wxiE7xcGB4FBwBGgOWoHTQGdwDhgNrgI3gHVRE0uqEhKuARqAEa6JN3A1qIpCrQUOB43BEexXgFNBZ9Ad9AK9M0wsTcYfmk67CO4AiynfGSauJSuF+0GWobxkmviWuh8z7aH2H/g+zBxI2kbb9vL3JR0/nrXOV9TfTnD85/XB4xlW+pMC57GdQOwx4Q7Sdign36sudLD88xLx17bPtt/fEed7pkU/Zh+jT9N2iqahfv8OaQdoejzG7xbK8aXWZz2f5+rzMdVTXkOP/RENv46KOjzD8rv6l2q66jMZ/5Ix6LW87XQ5zpgo3ew46XJcaE/8Qqo0xr8j' ...
'QVNwPWiG/B8LzgTngxHgUnANuClqYl03A91APzAETALXZJg42nMyTCztjUD3LQ/aiiMse3COtI9se1BT9PxM0ev+otMTRK9vEL2mL1JdbmRdg2XH+dScS8151JxDTV9pzxHlnGmu8+H8aK7z4dzoK8V/Xi8+9E7xo3qNVMcZC/NzD9BvQQ5ngjWuiSu/CWwGT2Yan68yS7to+0D6f9tv2e1le9ypTBK/VT9OvndG972PSZXmuJGZEaNzT9JGge3gXfA5+J26iPvLAgeB28Ey8Cb7fCCKRPYHZcGBoA5oAU4G54HhYDJ4GXwohrkYODDDxMplDEbGdWb8S8YjfBm8C6qhYNuBYZkmtjNj4XJP+VfAF5nGdtM32OtVSzuJ55VxrSnXXukc885yzPZDdrmo/1kkcBx+geP7F/2NvvLZH8fhmS8dM+N7tj+J5k/bpPdb7bT7pN3G9tvywHs9R8/Tz3Z7z37PtkG89Nn20zbgKuu9nkPd0HNftnwI24rrM9M0/yJiYuJyb3y2ydlemZXpFPgLM//i6agpX00nFT3eG36kKGiGf0eBm8BG8BR4DbwJPgBfg79BMdzjAeAQ0ILtEdAV9AKXgclgNqiIsqsO6oPWrmmb9wQHodAagOagFTgjw8RGH5xh4qNPBlPB7AwTK305WAEeA5vBAZkm7sO74OdM40/31AYF/a7tDxPZIdqbw8TmNBO7Y/tl+rM88WfXiT26U2zSWvHP1Sz701TyzblYOj+CzyI57s/5szp3lvNmdc4s2/bHSbu+R6CtwHm0nEOr82c5dzbXNeuW2JbnGltdr0R7OVDa78H2xBJpU6yTdkWW5FtjcRTFOoDbcPKNyOsD4FHwOJiHH67J9HWefkD9NvWfvjueH+Zn9cOpzOPcW35zHa71LO0l6u498DXbZvhiK3gdbAefgc/B166JDZ+JDH8DOiGzF2SamDaM71TZM/EpW4EOnsR78kwMCfoMloXts4ZKHeozan3uTB+l' ...
'z3jof+iP6JfY12G7ie0jfdXnRfrK44nQ9pW+8hjbXY+4Bc/jZ91Pupmg3/GaT2aG74/cEDGxPNj+Xmb5jjB+o7PkU9NJZdx0X9j8o/HvUfA8+AR8T/lnnw9UA3XAibQ/qJdaoDE4DnQGfUBt3EhLcBw4G4wE14K5YCW4BzwO6uAmj/dMjBP6GZX9ZH4lmf+wfcfgDH8MYon0VdaJn+B6YuoB/RqfqXK+R6Kxkw6BMZE2rhk75rixrvfkOAjXeQ4TPzU74J/olzqI7qV7P5obceJD9HHIz+pME9f6mUwjz2o/KdcPiO2kHdQxfbWJ/9jFJPlKNG9/d+3a8/j3I9tNSKRMhh87611c8APwqWfiR9jzZHSei85toS1jXmnPHhefoH5BXzUebyvP31dgZ5L7SjQeHG+MOhGz8eM+eDMWTAVvIR9vg1/AaCR+W4aJj3eIZ9pRdptIbTrt+Ahp26jt3pM/3mf1JH6tKOKx9Uf+x1NPkPf3wB/US1ykHegBFoC7wSZQ3TNxuE7wTAzZrjKuQRvyvPgztRtni73Qvhuf/T4oOkR50bKuZZUzn9fwWU13Ke+VYmO03GlndqZpnu4cfLkGvJBp6p46uNrSrX/6+0nqo1Sc6+x0Um83tEBCT4Cnwckom+dcE8P2Y1AaF6qPC3yQaWLdjUGm/vRM7MIBTsF5stQ91Tke0+/5meuyaTe4l+3RYncIfQHtj37m+zpih/j+HNHvT72imyf2P/ygLN7UA7/imhWRyMVgHrgvw/iwUuK7aIfKiF+aK/6osL/8dkCS+iwbJ99l0uS/N+HfM+AXUAH5bwimgyau2RvpT5CNi3cAx4Mx4FKwEKwBn2T6fbdPxJdXs3T3OWlTsh3JPlh90V/2v6aKHrNfpfJllzXtHf0/bZ6Wezvx/aMDdfBBZvrmpT4YMfHON4KZntFJtUGUb9VDous7U5lnnK52/QtIaxu4EOV1G/gMZLgmxnQUF34WZOCipcH5YBv4PdPE' ...
't/iF7fWYiW+ovjE4p92ee2U/h+DYC8+j7r4l5cJ9qNeIDaMNP9lCj/O9lqcep71T+/2nkGp9BvX3GMo2TlwNGmcae1Za/Ef9wFgO//b1vPGWEdM+fx3cghtYCL4C+6G8OoCuoD+ojEw8AJ7M8OPJNgV/g6s8M/bPdjbHVKYHZMPWd8/SZ5UTR8Y6KCMsP5UxjrNwHQXXTcQCbXMt401WOo1F1q5Mk398FAcfB5szC9on1Uf1j6nMu02XPgZ5DGnvAHew/Qb+5LgKvngaMLb4iaAjuBxckWHiwjMubClQJdPEHX8508SH/xrM8cz+/zo/y57zPd4pOGfbxp4/qXPDdYyXY6hcB8Y95Gn/HhR7otAf6PHjxR+oL+D3dl3wM20nbSjPnyk2Jmw/enPExBfcJGnq3770n+vx7y2wCBlcGjXjsd+ACMqiGNia4ceGzsk08YHfBj+B+cjwWs/0hznmST1XGflK5IQ6/4AlD8VFJlQe5kjbV2WMzzq4ruBdGd+hAPJZx2YrjUqSxhvST2IaD6RJP5fgpC34YqJnZJw26irPf1al/rJhkvGK6nGuQwEoKv3cXVohQ6uQj9fAtxynYPsTXEhdRoafAa+D7WwXgc9AVWT+aHAM+5bgRNAx08RNP4/t+kwTb/4l8BnrhvYWnAZyPRP/jTEaGV+G8w3s/utECx1Ps9eA2OvG7PUfNjrnWu3AZrGt+nvtz9MPtRR/pNi+KGjD6JN4DuufPkk/6/d6vh6nTadt13E4zQe/4zkbvfD24yXaeM/41r8tv5/quqJ0+fvdZQv+vQyW42ZWgzfA++xzUDdQBy8iky+Bt8E74GuQnWniih8GjgOngdNBL9AbXATeAf8DMRTA2Z6JicTYMbRt7BvQrqnc7xTZjySQedq6qmLrjkkg7yrr7DucZsk47TvriM9quQaB6w84Ts31B3xmq2syuR6K6zK5/qCiXI92lWsRuD7KXq/JtQkcD2Lf1BW90jUK6bB3jG20' ...
'0jX7wtr2IDiv9d+wH/M0pDkUb1rjYkPBWPApaIkLDgSXZ5pYn1meiWV2umdicjMe2TPgY8/Eum4GX9425tuITMd/xmzbJ9pLfqY/2GLZlPGWPzhGxt3oB3k+oQ9R6D8VjncfbdkITZe+ht8fI+NyTEvXjeUlqV/Nt13uidZpvI2TiiM/tZDYIs/EKaffp4+nzaYvn5hgXC3MOP9UK938+0kiR3tzX7Lr8O8dcBcK536wA/wESqE8LgJXISMfgo/AV6A2MnMsGAqm0B7hJrp5Jgb83bTJnlkf+bq0pdS+qW3jcyrKq9q4T8W2qexyXTaf3Z0u8lpdZJYy/7bYTD730jkgrEvqwnjLXnKNJW0l11kOEl2o5flpss7/H3tnAS9V1f3vc2sGLncGsAUDUFGxsFuxA7GwC1BRDMAWFRFUFMUEW1Rs7O7C7m5FRVHs7v4/X/Za7+x7nBnxzr3q+/u/9/N57tQ5++xYe+211y4/d7hvmfKcHr1xKxfdBu0yBb2ezRR0RqvMv3Ofj4nk3QPQkQd3g+7QE7aBvnA8XAC3QEZ1FRaBA0nE85lw3tn7mXAe+c+gc0A3yIazZ71vUpv8+fxLn4MnH+Iy5nu433TJypmCL1GvOg/L81h6OtbZV9nn+Du/Vm3mVtYWPmI68XXTg1NNDy7bzHpmCv+24IIt4QC13ZnQxnu7vZfp52J/0+SyjLzMWEwum1k/3KS+HzwEU6Gz7D/YBHaBo2EsTIC74Bv4FrYmMtvAQbAgCXgtE3SLy9vrJnMub5K1ESl5c32zhuka2Tgas5LcSUf5/E3lseYca56x5hhrXrH0leYT+1ziz0xvpcvi5Qr8UrUprueC25G3O7hgTKagU4+1+uK2d9xvmlymfP8N60sfJW9P482zMAV+h9ZE6gV4GzoRqYVhbdgXXoBPYA4StTrsAEPgBfgFMrIzYFZYFJbIhrPGB2RLz6fzeXOaVyX94PPnfD6cdK7wcyA8n2Mfpl6vsVed' ...
'padyyZvOvjV69ff6XW1c+ne3VdpZe/eM6b/3Tf/9bO1fN9ODG2Sbz+/5Pf8WlyzBqExonxexNvjoIjrk32Rf3K9+HzwOP6m/SV4+D+9BFZFoA/PL5oMtYU84Fk6DK2AiHEwEdyExr2bC+b6uSx41H00xOU3rq2EpvaA+0w4mn5JH13Wax6f81hqv9LxRrW3Qei+tZditiA5U+WjejNZML5ZtHvviBi7SubRjM0HPSMcMyRRsC9cn/+b5SreSnwfw5mH4FL4kMt/DD/Aj9Fb5wiFwHBwPJ8B4mIlErZAJZ6lvmglnUZ+WCeeo6vxUnX89D+yXLayVi+ctxevn4jlM8fd6lf4W8Zwk9W9aRbpEPlWdxXmTtYl+j/D276bU994e6vqDoj5PfM0Y05m/GDnTjc0x77U7Xy4qeyoT9LX085iUzmjqflEtoS+mhzuJ6yPwBBxMJpwDj8KL8D58DjVEOAeLwOqwPewDZ8LVcD/8Cr/BoWq3YSxcUhfOtu8JA+EcuEU6NxPk+H7TO5Lns0ymXZ99WkanxfaNy/4hJuvHmaw3mJzvaDK+gMn5HZEO1Vor7SWsuX4+dq85fhofbDBbflWz4wen9KjWoGoNufwDWkeu9agXmnxo3t8u9lzJyleZpo/D/5k+OIp/53PxBXC67GL4EOZF5tfJNq6b7mNYweqf+gBqR9Qm6HWs6YfXTR/4+e+V+Bc7Z8LZ5DOZ3o3rSVP2CahU3u8hUk/CoeTDsfC4dCisxcOW4iFLw6XQhYhtAHvDuZJXeDdTqC+qK0dZXVEdWSSqAyoPtTXrm+2mclnQyuYuq2vaR1frKTTepTFp1SvpF9kmWtfcOao3p1seTsk0XY81khvKdRnokS2MD3q9vCXTsvsLnUsE9ufGcXAdnMGNZ8KVcH4m6J9Yt4w1fSJdck4R+yz919R+ZzFZOZ64DOHi86AXAbbJBpnZ3uwq6Rfl5egoTZKZbAX2aro/dAFhj1Pa4dq6kH9xnsVr' ...
'd30f1Mllntsc5zo+RUGuSyDLcfPycCgP+x5+g6VJ+6rZcMb65tnCHK1Bhvct1K+Q3N2aKfgjVC/jeri31bl3rf51M7ldppna82FcdJV0ZyboA9X7c4u05015TixHN3LBpQTwYybIkueX5F9+0x8yzT9P9XAidj9cx4WPwmPwZF1I8wWW7liufP5+PEf1P/s3tbA8HUIAj8K23HwkjIT9eeDMlPP6sBlsD7tmG8/DcXyenMuR909Vd9etbSyrXo+XNnoalbZzT/PvhJpQN6Q3Yvlpih79s3bsGfWxuPFp6Ke+LBwjeNCc2dDO3Rjlq9beDY/yVfGV3aZ5UDtE+a4+8ezNqL/GkBd3KF+44IpMyKPDTS5VJ1zuGvlzWljeXuLfB/CSZIMA3oZ34EdoR9q3g11g32xh3MbHj+O1Gu4TkaypL3O/1TnJ8zSZjuqd6v76Js/bZ5u+P8302DivEYdPZEsTwCTYkJv7w3vqO8GvdQX7XvLj+SA50rin5mJo7NPzSWs5Nf9Gc252TuVXc8nJPTznNn68HY7NBLmJZTrek+LvkpNnqSNf8aaWgKbCigQyAF6RvSy9ysM7U5b7ZBvPQ0jPp9er4i9ZkZyo7t5h9UJ12PF6ovdzmhw2dZxMOumuTKhz+pu2HqaMvZ0rEs4z0ylvab4jHa0I7EWYDJ/AagS4KewKg+A3uJfIPC3bOBtscPUzXWY9v112le+aH6T+pOe7l438qFprrLklmk+idVnygexh5aR80FyR+SrQ8y6n9Wo/MgVZlU/jP+NSZcIttR6vnPztzb8nIM+Nw7jhCxjNA87MNJ6r4nPb1L/TuKjkVvVJ+HvVqWMr6D/EdtPrXFRFANdmgq751eps/NfU/XL+qqztz/OfgRkI7B34AtYisM1gHzgc6ojE8bK3MmEcVn2+XBHZlFweanpS+aw+YFwG8tVr3Z/Ws8vPpjXtKhflxXGWH02VLy/z57hxZbNhWln9uLeCcP/j9ybw6kyo' ...
'm6p7cTm15Pn2b/G8n2EKgXwF6xDAfpCRLQCvwFrZUIZqs16MynAfa69UFp4vkj2lRWUt36ePmVRbGWssdbVmqOc3qswzQb7qMo3Hnysp38WJ23LZEN51JpPdmsH+nJEfN68L9WCzVPk2pX1Ol+OsXPQ1bMUFS2aDfp9i5ak0zWjlqzgs0Yz24438cCdMhLaZUC4uU5lM476Kl09znjtWzQU56MCNPWA72DQal5eM5E0fKw4eN/dN502+Ky3f/fnixEyoOydEurY5/R1ZyQ8MUZtLgNtkC+lXu+1p9zkMipPmQm1RgZ2i7x6oC/L1d/U3vyOAOaRX4Bn4ADpKb8D28AmsTZp6mf/Ux1R9LFVy2NbK3Mc01O9U/ZjV6shEk1uXg7YmP6o7S1Zo1y2cCfLo5f93tLO/EEgrbp4ROsPJ8CJ8Ct15+M6wJ3wL62ZDHrucpPO63vK5X5TXGrty+dN4uMasfBxc6dW8X8mk5sisk20Ze+s8LpqZAFdUmUIf+FRpMzmQnAof12pl7cKQqJz9mtWs/lRSzotkglx6OTdlfWNT7PdpEEBrmAm6wGlwMbwMn0vnE5HesAcMhm9U/tkgJ64zOpmcnBfJShvL276mSz1/f0/Jl/ao05iG1mVpfYfyYtNIzjTnckAF7Uy67N8jgM+hijD7mF98RWtf1L/X+9cj+a6kXOfJBDnzcm1J+2s2bpgHLodJ8A3Mz8M2ly0MH0F9NpT1HKkyVtvb2+rqe5Y3Lg/ax0n9YPVJlJ7NTBY09pSpwD8bl8kh3FxNWHtlg49PZSFdG8tbJeVwusm1l8PwMuH8lXZ0fn7cQroBWssPmQ3lIPmN06RyUTnI/1xn4+6VtKNn14U0+ThAc9SLoQTwE9TKxss2XpOsV5chl6NKyuMKk1Mvj+awW7ckgIvhd5gjG3SPp0npUTlp3EljF7M10zyTa/jyEbgsE9KkcpEsuG/9P+tjyzznz/oRC0k3Zwv+U8lc6wryX587ZkOY' ...
'szZD/+kJlWUm5MXFmcbpHl4m3FL1rFh7PZkfDyCgBuI7C8xt/lofY3L/rMpiS5MBl4NK7fHF+OKOTCiHy0yX66+p/Y9S+ntJLngXTuLGe6A9cV8gG9rnSZb+7pYHSr/ipXxRX0Hxkz973grS63n9g9rzbGHfApVvxwrr+52ZICOeb33LhFOq3jWyUflyIgHMnw3tnGwUxVlx17PmqVC/npwJ5eBy3JT4xvK7rNpS2RbmP9acDNmUKnOV8z2ZyurzGhb2qs3UHh/Bl6cSwErZYAP7nC6lQ3kzsQK95vVKN16fCWV5cqpeDS8T7l9pn4/mx1oCOgtuhjWzwU/4rqVvfkuj0qsHnmlx6lGB/Cj/Nja7co0K6qOn4Wxu3Cob4qZwlZbNmkFv38oXuUwhj2K/St8y4U6P/CxF/FaBTSwfbs4UXuUDW7MCOY3Ldxw3L09YW2dDeS5lz1Seyfe2eYV6oHUm5JPnS3PYWbMTwKqwLeyYDWUwjSS0796/zFm5Vyo/O3Hj7tnC89TX3aUZ+1MfE8B6hNcbdsoW+soLme9zVSsjL6dK9cZC3Dg+E/JxXAvpjcUIZAB8LbuCOO+RDbKgvPT0Kq2Ki+bWqj8pH9KuFeqNQTYesHszlPtu3HhANsRP4So9+zRjucvxsi30h8HZQp9tYUuD553nX3PZ+burLSK8vnCgybPHRfFQumutb79vhXbyIKunuzeDHT8Dcdnb6oTGhj0NlcSvQzaEO0uFcndwJtjSgyq0Qy7KhLDGVxCO4jOXyVCHCvOnazaE1aXCdmBCJqRteAXpknzcnglh6a+SdN2dCTrq9grzeQXT13dXWO6rZ0NYq1QohxuZHlm9wnLfMhvC6l1hfPpZfd2ywvjslg1h9a8wPgOtXuxWYXz2z4aw9p4OO6whKehe/152mMZz9Z3WF2m9ouqa5nfMb/1WPWOI6egD7DnL/Ul8q1PP8XZBaZ82v27Rqv/cX13k/sbxrJ02NqDP3ZLQ71LW' ...
'DVIjlOw0eNrnXfcZvP9e+yaD999Pn/Yd0G+v/nb7H+Kb/5PnNXi62hbuH15VOr3diqRX68nc7rUuSaMzVuQjjueo+TiVytXn/mudq/ZU0Ho17fWkddKzJeEcDq1p0jpJ7ekRn0nWCTpDF5hEwG9AHYFnIAut4Bg4FkbDcflCeRWLb0vEax7omoTx2AVg1STI/2qwOqwBa8JasDasA+smf/S7u8no5VCfKgfl8/jE/75Y1d70CP97h9ekb3gdbq99Twqv754bXr+4NLzOdll4vd1eS4WbTL7HXu37VvZ9O3udyV5ns9cv7plWH7oV6kO63mgv6Vg+K9EXeyaFsmqu8f4TYWwS9rXU2QUuE5IVyYjLQi9j2nhxmfr0b1j/KxmdNynIqOYNLJyEMUTpzCVhKVg2CbplRVgJVob1oWcS1trJzhwAh8BQGJaEs5KOSsLZSOc1FOYd1ieN33s9zER5re9iPeI6tc5eZ0sa1+E4TR2SaDw8KcxHyyelz5CK63EmCrfWwovjEr/vklQ4zpMEOUiSpo8b15VBayE3h61gW3iVQF+DLxv+qAc7JUF3+XNL/VXaz9sADk2C/EheJENDK8hHfTfQnrunhfNv2L9nlSTofNf1ruOlOB+Cp+F5eA0mJWFMXPMlfoTfYEvitC3sCoOrCjLnMuhyGNcdpcVleWVD9XXF6HePX/xb/F467sTo1d+nP6dfmzpeXD2dzAcLwiKweBLO91seNoEtYGt4vSHoM+ky6THpMOkv6S7JrNeFV/9MyKO/lh4Hl40g22pRWAKWgRVgU9gSDoNJDUFXS0/7fpDSzdLLvn+C6pTq9p/l0zDLp2n2YZl6UmredVPqgvoAU+Bj+B5+ScK5zf2rCmfQ7l8VzqHVWSuHVwc9Ecu74jTcODKFy6DaXdWl16LXdD3yuue/N1XvlpPVHkmw7WTP3Q8vw9f6rSroBOkD1wXSAar3vyXl/xTPiWXiWcm6DNmkskPXg23gCDgajk3C' ...
'Gcx1VUGfSZdJj0kuY1n1co3TrfoY2wCe/qaOQ6btMUfn0p5XVTgH8eKqcG5hKfly+yzNtHatTH1o6X2heydhL4N9YUgS9oa9MAnnTGv/pKuTsIeSzpGdj+euA5vCQBgKXxHhDXIhLbGNdVhS2h6S7pHekf7xuqT7pG+kfzaMGB5d2zX1Pr7O5V2/f9nQPPP639fvVWGPcekR6Y/DvUNtf019Tmwv7QQ7wy5JY72cfs74Ms8ppS/K1b/tQB15nXmu885PIm1fE3C/XKiPitfkJNgG0o8qa7Vh21p84/xxOah0vO0CfpgQyVdcT3rUlQ53kyLh6rzGv7Nf83+VHZIgSwcmYR/ZUTAa6snsGapCH3oBWB02ggFVwRY+sCqca/NeVfGzbRaoDmebab9w7Tt+bnXYm1h7+2kvUe3Fpz25dN7s3dWFvQq0plT7jGqPrnfhy+qwLmE4jKgJayrH1RTOfPY923QuoM5oua8mnOuhPUl1/pnmnemMHK150ToWjX2Prwv7FmjfUc1z1NwZjR9oTtQyNk53BYL3OkyCt2AyzEqD2BHWgZ5wDLzRuuCPko5UO+d6ry4p9DO93ksHxP09p1gf0ut93B+NdUsm+q02epZ/jq/zZ/pzR0TPGJH6TRSz2UcUoZQtL9R++jnx5xnenvp359p3aqsc5Z3bCvGz4mvi7+M2On3u8cVVjc8+jp99afTd+ak4FWv/05+VVr92bPLH+y8tcl+x5xWLW7E4lkrnefZ9U+2gUjbnQUk4g1phngKHc+NRVcGWWC0p2Hduz5X6awk/hNZ0j0JQj4MrYRJMhob6IBOlyrDc37T8qyodz1LnBsTtbnPSJwnniR0Mx8PJcCrMpvSQ/kvg5uqwr6HOP9U52trf9IPqcM6D9nvT/gdaR/Q2CRhN/rzVOtiEsg2k890nLV+zdP25pq+vNt1cSiePM90rHel6UG2J7Jy03Chc1/03mL4vFe55pssnR+FWanccyQ/HVBXk1/1y' ...
'0+y7MnZH7yLhdv+f3dGs9E3CvmoafbozCf3Rh+GxJPgGXoAMBZCF1tJx0Bbaw+wqS+gMC8OqsD5sBdtVhbqpM021t7vONa1CUBqqw9mmc1aH803HwilwhmQProFr4fbqsH/WS7J/q8NZoNq7S3un6GxQ7QWofch1xon2INZabO07qvWyWhOl/du097jW2WrNptayaY6dr/PXXGHtRaL1M9rnXmcxaJ/yh2xuR72NJWq/jisRxmvgWpiN+jAnrAu94CrIofN65Rr7wEvZFLE9Efu6Y79t3A+LbZXR9n50FO5I+26UhTHSwhhh4Y2y8EdEzx5p949K/mhrjDRGG6NS+PcjksbnH4wsco3CHJ409u+oPbjASLe551sbob6q+k9OHGb8rNGp96OK/B6HE3+vtE4wG2KCxUffXRB9N9o+j0p9HpkU+lInJoV7J1QVuMDSMqGqkObYppgQpf+CVB7EeXNpFJ7by7OYjTwh+j1+rqPPXze0jD9sbxjGDUdXhXXSOiNCc4m1n5Lujfu96g94P6DcX1PnzxWzT17mue9Vh7MLrkXI29U3Ln/Pn1Lx6FEmHlVF4tHOrt8xF/r4Hs5/w7kW/WAfxYkPbarC2r8ZoQPMBV2qwhl7teRlJ1ioOpwLcjbcUh32YNX+0Np/dQiycERN2ANJ63SuI6FzkP8bwDXQtj7YVWpzMlGbkm5P/CxsPwd7rPVnr7G2IW4X1CY0mO6+wnT0upFu7psEeVUbpn612q8ZUs/73NqnOa3vfLq1STda39if531hybr6rWoTOlp/1J83rdzLyE9DsXJPSvtDS3ECjIHTkjDP41i4Eq6uCmvD76Ji3wP3w2PZxjas1123zVSH0+1ePIY6h726z0jvb8s2pqnjKtNrq+xm159ZFfbU0D4ZmuO7gc3v1Bq9nXLBZvd5Hwcb6fEFpWFA9LvPAXg4siuky3bMNX+/bv8k7IP8BnxcHc5y0/kZssHuTfUhZOeU+mvu9T8HKIyq' ...
'cN6MzoDR3qWTq4P/WrrhbKv3t1h/R+mQvlA/SP0hT9O0eSFl4tWqSLyGJ38u75dzwzVV4QzLBynrx+EZeBZ2zhXqgGQ/LRe9cgXZ1ZlIadndycpZ80ZLxXvXIvHWmsR/2ob/H6XZEc5Kwl70d8OD8Cg8Bc/Bq/A6vAFvwbvwCXwOP8CvSdg7dgvYBvrALjAIDoATJW/wNnwEH8MvavOpB61gVpgN5oGlYVlYDdaB9WEr2Bb2g+FwFHQk4nPUhP2AtHfr0Jqwf6v2/tQewlfAlXAn3F0T9i/WXsLaE1R7FetsZe33qPMkb6sNe67pfCjtWaU9hbTnjfZL0Fl2WjuvNdY6v0lnfD2YCXura06l1t1q7bv2atUekr5eU3v1aj9Dnb2hPTq0RkTrKu6lkjwFX8LXsCjt4fLyd0AfOAQOhfPgmdaFcwNiX6rXdX0Xtz+l5ja0j65PzxtqnxT6QPrN+xDeT/LXUannnGbhn2bP8HZW7/sZI4uEPSIp9LX8dR9jlIV3ml07xjjBGBn9PrLI786o6LfR0T3++4jo9xHR73GfM93vLOa3dpvwtCge8fvY9hiT/DEeYyyM+Lr4vcKWnaL3slk83GLfuU2j10l2zWv26mP++s3b8BOi+z28Yt/59frs/S1d430qf9Xv3i+7suqPfbT4N//u6uh+79tdGb2/Onrv9pnba4+Zzeaf03ZcS8/L2R3Oh5kIoCPMDd+p3a0O57e8WR32YHJ7LO4rqJ+wUNQnyJexX9J/0/yM1aXT1aVIutQfKWXP/N3sAXfBvfAIPA7PwoswMxfMAVvD9tAPdoO9YUhVOLv7a2hbHc7v7gWjqsP+3zqDT+dlHEkFPbkm7Pf9ILxPpmyCHj0JxsCN8G7r0OaVau/Ut5P/ulR79pa1Yxlru9axdkl+7ufNHvT9xK+wNkg6f/ki+l1yVMqn6LIV+wrTY5vqO8tfOIe1lUdF8ieb2ccjNf6ocUeNE2psMD0uUfG4eRL2WlKd' ...
'kNyr3zDA5LVvbelw1ygSrs5P+qdton8TOhPoTXgHPoLP4Dv4GXJk3ClVYc71z5CloLrAkrAcrAArwcqwFqwNPWFL2A76wU6wc3U4C30f9WXUb4GD4TDJUHU45+rK6nBOg867176N2ntd50TcVRPOVf5Nnym7c2rD+Xc6a1Pn1ekcX+35qfMetF+Uzlne2Nb9nIsQnAf3w9NQr7FqWAxWhPPhWVtUUVUfbKF4DDieE6p+i9sz6bmhc9k1atvG2r1pG0bhqA2Uv3Ll1OeVonvj+VMDkz+Ofx9guO0T21Pufy1mD9Wmwipmh8R2oJ4hm1y2+aup9+qj6nf1Bb1PeHn0Xjb2G3aPbO7X7dpXkz/+rnv8mtft86v2nLgfLHs8fpZe3X5Qf9S/j9+nP/t777Om+7CP23fp75uqv7w9Pxu+rgn9IPUT/K+pfk699s+FPreH066mdDiLFgln8r+o3f6rvA3vwafwJfwEvyvP+XEH+AB+hBrZP9ANFodVYUPoA7vDEBhaHc4J15koOiNG53xoP+oL4YGasGe61hJrvfzNZOYtMBV+hM5U9HmgN+wEZ8LZcDPcBVPhM5gJ3TJLfWk963bJZLNDYl07t+nZtayv2s/06H6RXSJ9OSSlM6Ur5f+VH1g68FzTge9HelA6cJPIbjjfbIdnzX5wvViqXz632VKaAyX71OdAaf7TotYu9LS2YECk9+Vzk69a44myqTSeOL4mzF+SH066fONo3G+S9WdntbG/XtandbvrWrO9Jpv9pTkQ7eqbZ3+ncUnYg1Zntng9njWyQeTLmjZuUsZunq/Ic2Rn/9NtfzG0JvJSuBJmIcLzwtqwSVUYG3kYViTuW8COMKw6nP32C/wKv0EtAa0E69aEM6HXh+1hJ9gZ+teE85c+rgt7Pmpvee0np7MyhmXCuRzaK0j7mWv9vux6H9dNz8X1cVpvt+P2ut7omjQ+G14smhTWUno4DXZtPE/V8e/8e7XNFxjqW+Qi/Pvl' ...
'IltpSetLuK2j6x43myf9XfxZ9lBsH8W/x+913bT1cWXkvdR+qtV/gXPhPngCXoJvCaw9P2wCoyXTteFspF1ywba8Nwn9MPXBvH/lfSvZdLLj+ls7Nr1/09Yjlalv8xZJZ49/YXs3Aa6CB+BJeAXm4YeusC70hh3hB5iJ+K8Bm8EOsAscCSfCj9XhPOej4VS4uCacr6Z9w7QP/sNkyqPwPSxFJVka+sM98DnMRUWYu74wL159aPWf1XfulNIB3r6qbV3R2tRYFwyx9vTXqD1VW6z2V3NS1Z7G7WjchqbtcddDsbxpLDSeq69+vMvgaiaH8ueqzzHCZPI700lHpNp2yels5je93/ymi1r/oI+141Oj9ru51r2eB9nacP7uCrWhTqneSCeqrYnbFm9fOpWR97mLPFd993+yHTkDroEbYX7ishpsCKPhCXhe8ePCOsjBUrAirAwbwXawA2xOwnatDfu6aZ8K7U+qvVh0BoHOCNM+iNorZ2YyYml4J1fQ8a7bfW6y6/JuSWOd79d4mxC3GfVJQefHc5jF8CSMZXobJBtS7ec4Q+2nE3+v9lLf/WR2Z/zZ38veEI9VN77OX90m9esm5Zq+/uyv6H9nKnxlz5uBLxapDjbNntJTlNvusAfsRv25H75pHWx22euy1d0ulz0uW3ylyD7Yyexn2c5N+ZuWD2Xqy5zF8qHqn2kDzkxCG3wTfADfQA0/LAhrVIX1U7vDPnAQzEy6ukNvGAz15NdMsDYMhEFwSk3Ys+TmmrDf9m8k+ncYTH4+2jqskfa1T28noR+lPlRcT+M2yeedrGFtzy/W3ixl9XR7a3u8nVK7o/ZG7c7S1i+K9UEsO/Haitgfm5apGtMTsWzJF+vze7Vu4Udr41zmmktfr8K/uwn/aXgxG3S3650la/84np1P/t3nCl8Et8BCPHMVWA92gjvgFdA5321haeUrbAybwBkwoSacqbI3CTiiNuyJpnMvdW6H9vXrRQIHwpRcQe/G' ...
'8zKHJwUd6jrXdbHrXV1zZFJYO9cmaTwn88jos2wftadCtpMju8m/1zX6Lv0a20orWFv8Y3UB2U7+vevXpswr+qu69TLYjEAG8uFYWJ34bQFPwqs14YzaPZDvB+Hb1sGOlK3oNuGK1oZuZvah2tDY3vurf9P8VGXk2ceA43S3ayZ9ejHcqrLmwyJVIR49YfOq0Ac4AWYmrWvB1nBLTTjjd2/S+Tj83Dqs+dQaT9nVscxLt8oXNNT0qORd/VXXsUuZP0c60+uM9HI81zouJ9UbLysfI4rLqaXm5ZxTFfY50bk6b0BH+cVrw7nrD2RD3VY74/IT1+NpdTYJuC/b7U7Xa4p39zLtaaci8ZYg/532ZjH2IEL7wsEwG1+cDpfVhLPDP6wJ593rfPqeteGcae0nqTP7RsBlcDn8CiNJ5DnwFdRSjnXQGnaAA2Eo/A6noMBOhxtRWLe0aTzfrV3SWK+1i3A92d5+ax/hutL9815WPhe3l6VVZeP+cH+N7YaZ0nZBZC+ofRMzmb1Q7De1fXdHtoR/lk3hbaPud1tENHV9/fToyOtgTW48FEbASNiSZz5VE84VP6A21DXZULFdpbbMbSe1YdPz11S7uin67nK4XuXOh7VgG+K7A4EfDDfxsC5k2snwE8yM0MxXH3Sk/AjdTD/K79bT+k2S29Ymo4+bnEonXmZ5KJ26puWd2hXlm88ZHm12e1vzD0wbZyiTD/ki+TA5+evzap3DCOgIGFUV7KML4RJ4tiacV9mBi+aCztAVFoZHs41lItYBLhuxHnCduX5qvm08Duffx3oxrR+V2FL50quYfNT+8/rxv5EzyMTzqwtnq8/Kl4vXhLOyr4HbYGJNOGv9I/gJ2pDXE2vDGYDf1oZzTXTe5HqwJfSpC+dH6txc7YV9IpxbF86y0bnbOiNlNgr3cfg1E/Zb1XkS2ldU5ztpz2ntu649IrXn7OFwGlwN18AFCMFtcB+8DK/AR5Cnbq0AK8MasCZsAQfA' ...
'cBgJR8F42TBQSx3sBgvB2jAWToOfoCPtzRqwJtwEt8Kb8HabwphhreWhPst/7b5ytTmtk8btUvvkj+undL9kfFRSGD9WeCOjsEdE17WP7vexbn32sW6FeZr97u3d5mbbKczRFo7sGzEqabyeyr/Xtb1S39UmhTDcp6N+hLeNSn88HpBuOzevKoQlZGPKhvDPt9h72Zpue+qeec3umjOywfSqazsW+dzR3vu1eo6/92d1LPJer/5cj7OHLZvP58H5M/WdfvO5cvpeNrJefR6cX6Pr3c6RfaM4Cdk2+uy/rRWlfesWbu9vgw248YWacA6pzpBtXxvOQByj9LUJ/YSeUb8gtvFk38kmm56/Ssblj2wdysfD+Tetp74devHmrKpwLvFpteE8VJ1tehRcWBf23tWZ0Do3XPvnP0JENyVNR8OxcBbcpHFYZGFe6FcffFcar5Bulk6WX2DFSKeeG+nRGU1fypZZIdJxQ03P/W62jXScl7nWm2i9u8pZ60y1plRrScfXhTWkWjc6k82Hlo7dIApXttI1ZivNZXqzqf3ZptoxMZcRzhVwFVwPN8DLyOmb8K3qGRfNAp1gHpgfFoQ3SNvb8GSbxnaR24vF6sVt1g66veR2pOpKsf2a3PYZkPxxDCK2d8QAk+++rUrn4xFF8rF7q3/ehvgf/x4WQziWgKXgBJgCn8HvUE+d7whd4WTpKxgHV8H1cCu8AO/AFzA7AXaH/eAwOB7eg4/hRzhD7R9cBjeqPwVP1YYzxXUW8XvwWW04z1Jn5NVLD0IH6FQXzipcGFaC1WF92LgunEG+A+xZF84xPhiGw4i6cLblOXAVXA33wf114Ty9Oak4c2XCmXqLZsJe7hMz4QxonWH+cibssT0lE87O1HmEOvtJ58Vrn3Wdq7BDNpzpcBQcDafCJdSxS2ECXAZXwe3wJDwHL8Gr8AZ8CDOgH2fUOKf0JMwOXWERWAVWV1sP68HmcJj8YepDwuXwNLwAr8Jr8o2g' ...
'Y+thLdgFLpQuhx/hN+iA/tkezoc3YDJ8lAttqM+z0Hu3O7PJX1/DLx0e27i6v8G+97babU+3R3Wf26m1RX5vZffFtmxspyoOI5LGczPj791Gdts0vk79feHpr01K28wZi1tNlL4ai6v8RWuZ70BpHV9VwG2/0VGcZKu4/ae4XFhVwG1IT0f6+pFJYR8Cf4anycO4xPAxVm+vVDbx2Gxsg6t9WTRq29ZKheXPujD67O8vLPK7wlI/Mf5OfUb3r8hvoO/lR/BndI3e63fdO1dtIey5zOfg6fR7/bfO9luH2kK8OtcWwtD3HaLPfr2u9Xzw9rpr6rnxMxeuLcTXw1zYXpVGD0vp1HW+JsbTpvDkM+lc27jsPd7p6zvb9XFepNPjcubhpvdSUP9WfitP32nmx/Lv1Z9VfMV89c2//vcrwq1WG0D8lkEIH4TP2hT8Beqzd7Q+9Ntl+gzNuV/C3Dx3HphAHrwCreoL8h/Lbal46EGl4rFykXjI71WV/P/H4vxbEpauCn2zUxGI8XAd3AnPwiswFb7Rb+o3wvPwKnwKeTJwbpgP1obN4UAYCcfBRXAJXA83w8N14ZzGbhTQ0plw1t/9mXBmhs621fl/Olf9cgrrangN3oT3YBZkoQMsCWvD+rAzXAFXy/cOr8Ob8B60UX3RngvaBwxWbvNHG+vkyI661fxosR11RmQbuV1Ub3aQbKDVzO7Z2+yco8zGGW92zrVm56hfFts295o984nZMbJfJpit8or5xmSjuC3SJfKLbRrZG+MjW+PpyN7oZv1R2RjdozRrjbD2ONL+RtrbSPsaqf8b71GidSVar6u1JVqrq7UlWpur9SVam6u9jbSHovYx0h6K2sPofOszX2P95ges7+xp1roUrel9NVqbonUpbpO5Daa9ydzuWiSytXaI0nxTlOa3ithY0mPT5olVldYDbYvogS+SyvqzNxLYd+iSDB+6wSKwBCwHPWA1uJU0vwdPEcfvoY6Izd4Q/BGu' ...
'i70PLHs97gdLR8tP4TpaNuOTbQr7RxTrozr6zfuq4oc2gWnrObKl82mfIvmks0X/6b7S/2gelqVgx8I98BA8By/Dm/Ah/AR16IRZoDMsobkAsEx1mEe8HmwDu8JBMLI6BJyF5aA39IVdYTAcDKPgTLgc7oB34WfYEEHrC0PhKDgbJsDVcC3cA0/XhvGit+ADqEEg66BjXTjHXecSrwAbwe5wENwLL9WFM9t/hZUR9h0z4axgnUF+TSacGayzcp+F5+GdTDjH8BfIaVwrG86pWywbztTUWVFnwdmQo6IsAv3hUDgfnoWcbDh4HmrQS0vCUmqHYEPYCLaCAfC8OeVbQWuYAfrArjAA9obxsBAVdGnYAvrCJ/QVv8uFvo76cvE+3Pmksv0MtN+29j30Pct623dx3zKWJe9TXmBofqfmHKkP1DoprMVrFb33fmO6H+h925roWf6qtQCaF6o0+xwnfdb36XBa2XNaJ4V+nr8KhSE/sEjnnffpvF/qr/JVCuWFfJait6X/9lCM//le+VYf3bOdXTfOrjnPfpNulp52v/QNVQWfqF7lI5Wv9LLU+9iH6q9XpX7zcDws/xzfG7+X36hUHOSLlQ9W17pP9jJ7r9/9N//efbfxq7/3sNWmpePm93t4nSz8+Jn+m8fZ+3fyDbuPWK+lnu/rRXSN5hFrDYnukS9fcdLrTzb/zb/3z7pHPpy3bV6cPq9i93zUAvs0nc2FVdxwHM9ZGgEbAp+2CeMX8ufJ3+W+pMl/0k/rUSZeVUXi5T6iBWqCfHo4J5XpZ61dLH21/3yf59/KMvxbDk6Fe+EReAFehXfgU/gNWiMMHWA+OBMugptgIrwK78O3sC9lNQyOg3PgargHLqEM7oRJkln4CtpTOAvAgtADesEWsB3sBUNhNJwMl8LlcFNdOAv6EXgMJsEUWB6BWBMegUfhLfgpE84u7ZgN57LrbNrZEZLlYW84Bn6AT1HSO1J/joCVNLbTJvRP/6qNku7H' ...
'xv25UjbIeLMznrb+7admW3S0/u0K1r/dyPq4u6f6uer/nGv9nyvN5njA7I6Xrb+7stkZ95id8Y3ZFu3NttiiiC2hfq/6dStbPzaxeQ1LW75oT4KJVWEtotaRaM6y9n/yvZ+075Pv+aQxg/NtvOCuVN9e+ztpbyff10l7Omk/pwutz6/+vvZu+tz6/Orva68m7Xcr37/20/d9bmVzaW/bE4r0/x80H8Cr5gdY2vJFPoAHzQ+g/Z005jqrjbtqTydf06L51JqDqPmH6uO7/eQ6sanz05rS3xsnuePN4rA8rAwnEdcX4Ev4jvjUEoEOOl8JTm0o6HHZvN5XlE5fwvqGn5qdF/cPi/XtvD/nfTrvz4nj/FyUMvp5jSL58L/9QBpzO5nzOCxP/VgTNoe+qitwKLTnolVhA5gMa5J/vWEz6A+7wO4wGEbAmXANTIXaunCm/WA4HJ6DT+UryYazer/VvCoKaiZYEpaCtaAn7AF7IfN7w8FwLMxDuc8Li8AG8gnAFnAUHAujJRdwmXQqwrAejIeL4U2YAt/AD/A7tKOiLAU/QHU+yFMuKb0nSNw/0Pou2bW+5sznHI1LCmsY3Jb3uhTb8Om+hZ7t6427GoqLr3uQ30UoDu2iz72j9x4v/yx0rWzNNva9/DL+6usx/FXfq971isJYxvrCS1Q3fh8/w3H/j7/qO/mFhPxE3aLX+L5uqd8Vt3RY+s7DcvtU38nn6XatPru9+575oGQza1xE66XlG9X98kWdZ7xheFz8PuH9zua2c0/mwvGEvzsC9gAcTLwOaRP80+pr72x+3j7WJy71V4mdW50L6fVw9iqjR9csEk6P/9m5f2B5/t0JT8JU+BKqKfAczAULwiqwLmwN/eFAOAIu1Xtk9HA4Cc6H6+F+OE/9OPUf4T54B6bAJ/AjtKJAZoVFYTFYB7aFfnAAjIHL4DZ4HJ6Ct2BdCvwpeBpegqnwtYQAGZT/s7PabFgNNocdoQqB2AR+lX5GRh+D' ...
'IzX2gJweLhmGbxGgVrlg73v7Usq+L9XunFnGvlcbc4m1M3eajT/J2pyvrN1J2/uxrS873+doyFa7z2y15c2ef8TaqresvZJtL7te9v2iZt9vZDa+2jC1WZo3t6TNl5N9v0bUNu2ShPZGfR+tudN66FLzXrS/lvbV0p5a2ktL+2cdZn2geJ6Lz3+eWBP2IZUPUXuQyn8ov6HmPmv/Uc1t0d6jM5nfUPNZ/MwGzWHRWQ0nWp/nplRfR32cx21uygs2L0X7k2pOtOakaD50d5ubon1JNRda62d6WV/nP/qtvqDj1D5/Y+1vS62PGsMNt8BKfLiI+DwPH0IXHnBKQ9C/btdKDy9uNq3bsrI1fd/i2AaN7c6mzPNsKRtu/dqgvw+XnQ2/aM4QEVkZNoA94Uj1QSmH7+EK0vECLEXE14c+sD/UkrB6aAuz5xuvq/f19PF7t1V8frnPJXd7Q36uestL2V/KQ9lgK1tfwvsT4kvrT8TfH2F2n/eT9X0Hu199jR/szHqFWZdv+nqVUu30n3EaAd3Pm0nwEWxF4FvDfnAKgd8BXyP/yxL3iXCDxsAagv8j9mW4PS0b+mTzOchPsIjZsm7DNvVvmp1QXTpfOhfJl3bV/3x7KlYnHhvA9rAbHAJHw0PwFoykAmxP5IfAxXAXfA0zkIgNYEc4FO6GJ+Ed9cnJiA/gR1gJmdtObR0ZsRr8qDlw5PmNZNLd8F1D6TZbPqlnrd1e3/pC51k7/Ym1y94WH2BtsI/TvGRtr9rbJax9dX+R2lSNjWiNp9afS1+WGody+ZPd4LKnPam1D7X2ndae01r3ojUvB5tMPm7t/yRr87XftPaX3jrSGy63LrPfNjTf+vrTueAm2QM879E2oR5JZ0tXq564/o3nHTflXI+/uy+9As+8Dx6Fy1VeRGpj2BFGwwYk4GfS1K5VmBe9OewPR0AN+b0/jEbffQfnkg/Pw4uwMgneAfaD3ui8JciQlfIhb1wf97J8cZ2s7/S7' ...
'9LSPO7gu75oU5oC77m5ICvpbYbju1tlAagcz+WDf3mLIXlX76p/1XvZk/N2H1u7qO7cXZSt6O+Q2o1/TxezGttYGNXV+Q1P1ufimKui+hWF/6WN4EH6GxXnAEnAq3AnPynYk/h8rHQ3B3s+Znb+XtcX3mY2+mNnnY8wOlw3u7fD+Feh2/U1r98ro97mK5NPkqn9Op9/Pv8fge5iReC8Gn8JYKtF2RPQgOBWuhPvhB/gdZiPiy8DO0B9OhzPgHngB3iMDfofVkad+0mck/iCYB1kb3VAYc5hq/bK5ojZEdVX+rBGpdmSKtSXqX/WyNkXticYLLrd2ZXKqLdnEfP5qS+SDcp0Qy5bsBfXzZDO4nGme+sTasGZR8qa56ItbG6a+3Ckp2XvHxu61FlHzwl2faK3O4S1oX9/MDZN43mR4XPY81BD4zHBgLuh3b5O9fkifSdf3zhV0e7G5On4uSFPk+Z/yoT6ldlplTJx/hnX4ckfYk0gOg4+IYBcSswgMhcugjoSsCwPgeFiQMlsC1oQL4FaYnfxYHXrCOXCl2kYyY0PyaOt8QZ+n90iMbfOuSeP9rHSN/D43VBV8ltebve7zTxui67xdUDhqC7L50HYL2WCXR/j3eu/l77+prfff9V7tnb5Xm+fX6r1/rzZQdpiulQ22RL7l9+FfkRs34s0ecEx1GPt9hkA25oHz8YCPiM+IhtDOb2D2qGxRte2yLdW+y45Uu73fX9Dp/236eyX+PQ0vwabEexAcDz/A79AT2d8FLoKb4CE4hQQ8BssS+eelq+WbIcFLwWbwIdTIlyL/J7Qm4SdDH/UByZBdc2Eur3xrGjNe3foEh1jbEde7uF053NqR2aJ2wuviXOb7Ul9A7Yvaliobq1V9XN/qmuTC63gsHxqD1v6n2u+0f8pnd5LZDbIXnrF+hz9X8pRuq+pMD6j+S8Z2yTV9fe2f6W/xOs98S/1x+Bp5rSbwWaETjIVzGhq3xR+ZDor1/eiGxvtg' ...
'FRujc3/JxDLyvWCxdFT/82Nj08NdRPo12RN8WAG2hdNgbRI0CnYlMQPgLDgbvofOZMTCsCLsBuPgB43HkBkLw84wFIbDSshDL9gSdoXz4RZ4Fn6H9uRzF9gB9oJuZO5asDkcggx9HO3L1SYpvB+eFPaaSa8L9bbD2w2/Tu1Bev5YPEfM54d5O+LzxLaze+vt/Tj7XuNn2tNcsiOb4mZrQx3Zg/59f7P73ObT77F8+j26VnaJ2yeTsgV7Rb/rO9mD8b36PNl+13u/V/aM3summacF1qU8oDaUG36B7TX+SabclQv2sdu9smFlBxxYZs/cpvaP/+52427+va7nUq4ZWAV6QR8YAI/XhshNhQVIzJKwnHQkVGtuGvSH2aSfYTnoB4NhFBxOGa2ovhh5dW8ujMVobpHaJK+fPa2Oqn3SmIrGUp6P6uSCVi/VHnl7pXrZ2urmalH97GN1UPVMviLXBVIM2udUe5tq3Fz7mmpusJf1lOh5S9nzfMxFYywaD5/PxsO3t7Fw+W9V/yUjet5dFYxLlmoTZuffuzx/bgIaA+fKF54L+kztt7cT3h77+vBY17v9rvGHUvHqWSRemvv8T+vy/yZWlm3OmyVhQ7gUboVH4QMy9EP4Fr6DOgoiq/4pbAXbwHawKwyAg+EQOBqOgbPgbLgUJkCGMl4PdpOtAG0oxIVgDdgJDoFFkM1FVf9gXVgPtoDdYTAMgeegGlnJQjuYE+aChWBtWAc2g34aM4PBcCQsiACtA5vBPnAhXAdvw+fwq2wM5G5++cbgLXgbPoPvcwX/lvvKjozwPpDP4/C5EL7nu77zflOM7ula5P7hUdiqB3F76W2m98s2TApzPnonhTkYaiNvt+99frXHqXf0fkMLx+dc+57D3rYqXrLvZMv5azznw+d7yG6XPa73su1/qC4Q2/BpW0b36BrpBtnw/tl/9+tLfR/b+1PMHn099d6v1Xu/X795mLpWz/fPb0XXTYnunxLdEz9DNq8+' ...
'd2r445yQKdnG+af7tS/oJLOrmtse0B6yT5DPz8ErcKr8V21CXyvuZ6lftMOfzAu5toy9vUCReA2v/uf6k9PLg/x7FlrVhPNvloUesCn0g89IyOfwM/yidpsMWBbWgLWhHwyEQTAcRsAJMB7Oh6vgapiHsl4zGzJrVlgWNpL/Go6GM2Wbk/8nQgY5WB+m5oJ9I7+mbBvXzauYfu5TQi8vYHp5OdPLxXRyWh+7nVRKF8vnubrpTunG+U0nyt6UjGndkvb71V6/mtunvX771hTO59De6zqjo7XZYCuZDaZ9f7UXe3x2h/YB1r7s8RkenW3OiMahNb9Pc/t62ji0xjpcrkdH8ZvidkOZ+tSmiNxem/y1+axPk84XYRLMwRdzQxe4g7g+Ak/J98CDcw2N62Lcvsbt4YJmg8ZrjYrtn+N2kq9H1Bk+pdK5VJF0Ss7/aZujuTmOBL7Nm+1J4PEwDjJkyrYwSjYLeTYHzA8rw/byMcAgGKJxUdVTMuwD2Kw18gh70OgdBKPgPLgJasjzhWFz2BFGwilwuebXkfkXwfXwDnwBv0Fb5HEBWBJ2kw0Mk+FzqKEAczArzAdj4Zx8oW2tSwrrumK7Y3gS5pIemRT8N3o/zZZLCvNPRyWFdVkKz+d8ep/c7QVv/wclhbVxeo5seNnu/ppu89XnHmD2u/pa7o9/22x4vVf/SfES6hc4U+sKqE+m7+bNFn5X/0zPkJ2p57+b/eP9+k59Na87/p3w97pffbm5i7TLfq2nUWlR/3iqtc+y+ZQWzQmRfai0HGP+4/FJ6XqXLVLvNN5dzmc8iYt3o6CHE9it8BQcxfNuzoW+rvq1sc16uOV9ub9K5nUOjsL/b/MrH8+/N6A1eTYDLA+bwZ7wDlwgmZOfGNrAOtAXjoehFN7vsDEJuxTZugtOQH7OgGNI+J3wssYvyJuesDvcAu/lwhklL5lfwu0Ktykm1wS95LZFxmwK11H7RnrI9c1ImwcpP5zWSZxqOmUB' ...
'0yWaWyJdIv03yewZzbP3tcSSJ+nF8yJbppXZMToPRWehSP9pLoHmd/l+S8eaXotlMX6uZPKdFvYrz8e/BWAhWAqWhjulT+BJaN/QuA12my5rel76XfZVqb1347Z0mr1Qph1dsUg6rv0/2I6WYy7+dYFLyYi74U34BmYkM7rB8rAubAi7wRAYBlfARHgR5iWDF4Oe8onB2/CzbFfKYV0YR2aPh1vhCXgGPodWCFIDzAsLw0qwLRwEF8BT8Bz8BtXI79PwrfwElO38FOamsAny2gd+ktxS4LNBV+gOK8C6cDNMzBfax0r2EXPf9YCk8V5i3qfXtWqbR9u9I5LCnj6jksZ7Z7kNMDL6PWPXuH9Betv9AhpfFW+YT/wda499/o1kXu+PzRfqjduvYo7axjZt/H7uIr97GOobxd97/0e2sIcj23hus5P9+7nt+zns+zuyja/161SfZY+pzyS7WvZ13G96x9pq2V45s63crhr7N4z7rkYh7Ufg+8MpcCPcBPdq3qnsIemshmCDe//xhKi/mLYjp/dv2r4kZdJVXSRdnSJ5m0DC764vlGMc7n/rfM8ZyeNOMC+sCasSuc1gMBwJF8N18JB8QjADiZwRDlSbCKfDLXArXERiX4B2VODD4SXIkF9Xwf3wMixG5mwDo+S/h1cagv3helM2yPKRfpRuPC+lH90m6Wf2yPDIpzDOdGIr03tPmb7zNls6z3WdfJyaq6456rJ/fI8wyaf2oNS+k9pzUvtMyhbS/pK+t2SD2UTF5Djeq+OwaK8Ot5O0L4f23NB+G7G8t6SdcB03LcOb+0jvw/AqPEY9OouH7C8bKVewB72dkY13r9lz3i74PP30OLSPRfh4RFJmPKLUfmn/dNv9TzA//1qRGb2gDxwCI+F0uAqehHehmkyaHb6C32EVMnd92BlOVt2D6+A2eAY+lnxSNgtDL5gAeTJ/UdgFhsHZcA98AVnNP4bttH4EzoFfYTlktTfkkIM9YRx0p0C3' ...
'hcvgffV3KfOFYVPoCz9r7ghCsCKsB1tCfzgB3sj/9X1l1O9W/1s+esna9O4dU2zfGLdJXKe7PVIT/eZ7wfg+MJJfzaPSuLbs6fZRHz+2IWK7QfO2VDfU5xmdD/VK/aqlIzt9KbPbZb/Pl3rv1+g+9bv8ev8+tvvj98We8aT1B+7MNn4f9xP8er9HdqG/d1+Ap937dO+ZjZiPbETZh8eYjagyHZ789f0bi9kMm5OujQjoVPiQ/N0jF/qqPa0/Kht29xL9/Er696/UhzLwcLS+tVQ43YuEI8H6p9v4SulMGuaDBWEraCCRG0E/OBSOhnPhengOPoYsiZ8L1oJtYH84FibAjfAovAlnkJl3w4vwFbRDFheHzeBiMvUGeBfao4vmhh5wBJwIl8AUyFJGM8B18LDKC5ancHaGmXIF20K6ttdf1Ldpe2hcyg4YUUbnSr+6TST92s507MFmH51jNtKvZie5P+P5yE6SbnX7THvlqB7ovJVi+5ppTF/7mGkPM+1fpr3LtI+2zmDRvtlHF7HnVJ+0R5n2J9PeZNqTzPcj07kqvl+mzlLRXpk6S0Vnp+isggttX0ydm9ImZedpPzHtJdYu13Lzohfj31fU+1+gikBngXFwAM+8KRdsHukK2Tpqt2TvyO70dsrXG6bn0MV2zPAy9X3pIvHe+P+oHTML/z6ANUjwbtCWTJkZZoFZYW84EgaS18PgMBgOY+ASuBS+g7XJuInwuMbRZF/AufCk1uMgN8fLjwhj4FRYgDLZBI6Gq+EauAFuhpfhfArlangLPoHvVUiU3cwwLxwEp+gzhdkNtoJd4IB8Yf2NjwO439/P54n3noi/j8+Wk00xLinYHmkfh+wHP3vH9xLzPSlWLvKb3stOl13ur25r+PxwH0+QvMr+cltD8qz+nPpxutfxPtuMqe+9D6fr436c/+59BXFftvA5HWa5cD3s9JhCfL33QcT75ptY3GzH/vmmr4NL2xAbEsB93HwHz3k2F+zn' ...
'y6L+T/qvErth+VxIm4fzv/0eKqcDstQVusEn0JY8Wgs2gZ1gDzgMjoGL4A54Hb6EdmTq/NAT+sIhcBLcAk/A29BRfjl4GN6EH2B25H0F2AYGw5EwEs6AK+Eqjb9RiHfCi/ApdEKXLQirwcZwApwCl8IN8DJ8ADOi32aDs+FxeBvupE6vhoDsCQ/Bj9ARWVoHhsM98BrMmQ86ubPZNR+YXbZGZJvt1gT7LPazuH4vZZ8NND0/LKXn3W57PGW7LRfZb4eZ3r/EdP/zZsfJTzLabDn5arQGx205tfPfm03hut3HmaTfZ4/sVJ1JkqsN+yf5mlDtm6T1QZonrnNKdEaJzibRmSQ6j6RTXfDNa3xcfvnjU7aqzqjTGaY6Q0Rnh+i8EJ1VpzPqtrRxcp1tqvPpdE6In3Gqfcd1Pp3OBtG5dNpvXOd/6OwP7Td+tNmzOvNDe46/YHZt3uzaUyO7Vu2e1qdqXZJ02Q9m43p+uG6bPd90f6fr07m44eSGYGPJvor3Y+hR9dfPd2oOO+QH/o2Vzw5eIT6T4C3NZyQS18Jn0JX0HwynQmu189AFDoSj843b8rjt1byBcWZDxu2s2tW3orEB+cDUD1LfJX4Vs0TtnNui4i1r12SjuP3RXO3aTdz4ONzJc57LFWwit4PTf9PKr4xdu3ix8vs/0I8Vc5KOheBz+AXWIaED4XK4F96G72EWEr0I7ASbklG94Ul4F36DuZG/HtBX46dwFxn3IEyB72AB6u/isJH2E4RT4XS4Hm6Fd+ATmJ06PQe8J2TXUhgvwE8wN2W3HoyAiZrfAG3yhXZQbaDqw1rW9pVr8/6sbRs7He3YcPOpX2p9v5fNv67+n3zsasO0fl79srGmm9R/9fr4H38/aeho7finNWGfbq3f0frNUuOmarNlv8kHFI+Jar6Sz1XSmaC3m0/zTfNraq9s9TN0tsPmUVt8hbXFr6faYrXB0idep7z99TR4HauvYJxsenXdXgS4nXQ7D1oO' ...
'1oJeMArGwDi4PF/YN8DnEklPyw/p84xkM+g36XPZEdKRc5pOnNP04j02Z+c16/d+USZdDUXSNTH562v/20lOuPl2eFr2B3EdDefC9XAD3E9anuSBR+aCvRfbbCPNHottMdlPageG/8mcn2J/TW3XmkMv/U6Bn0aAd8H7ROAhHvgJLIFsbg394Ay4De6AD6EjBf8SkfwZeuSDPjvEfGzSVXeZPlog0kMHm51xjtkZ8j2NsX6zZOzXmkKZSNepr64zzDSfQGfnbmu6LNZj0mFPms5aKd9y/p6Z+HcCZXyifFNws/zr8ARlfl0uyFMpGVI9kq+nFO7v6V6m/NsViXfSDHbNwvzbhcC24MFbyr+t9YfEZwdYkkitAzvCyXA2XAY3qc7Ck/nC/i0DDX32cQkfj/Cxuom5gh1zrP2m9jBu59QWeduj9mZe0z0TTUeoHRpjOujyfMueS/sFcXuAm3+C7tx4Hmn4Sm0n8R7Gg0bmQlt+r7XbarPVHqttVXsqHTpiOnVBU/XeX63rjxLIb7A0ATwHVcT3Wx7wC+xIvO+Ej9Uv4IHH5oJt8rbZJK4fpBukI7aO/GeygSU3cX5Jr8pe+dzsku1Mh0h/KP+Oyv0988C/oYxW5c2FpPV9+AA+hs/hC6Vfc2148A25UOaq6yrrYvVdZa86v0OusIexXuMx6fQaaa/fe5Wp3zMVSWePZuq3xJypMoSDiMglcADxPFDjBtS7tYjrGBgLGxHnzYn0zrA77As3wt3wBEyCj/J/3I+iweiaFNYu+Vilj93LZ+jz/FwPjDY/otqhXSJcL6U/e7sj/dQj0lEnRzrqyXzzr9tZxBysuyLD98KnJP6pXNCjakf7eRtZH9qFUn+KV98y8jBjkXh1b6b23lmU+L5LwJ/CYUTkSuhCGawBO8HBcAj8TIQGkqaH4UvSdRrldbrG5Enfy7B9PvRtnkvJVqxrdL6MzjJVP2Vx64+cbfN2TzR5U99DMqc8lk9Me6n4Hipx' ...
'n8dlVnorLgeXXY3Pqky2rqD8S+oT/i0Ln/D8zgR2NpyQCz9Kz1xo+sT1p+uIeO3sf+O+N5sSmZ2VRtVDIn0m1JGmGiI7A3SEOWQzwoqwEvSGzWBf2A9GQxVltY76neTFirLZYF35JeQLJ1OOVBsPH8LP+cJ6CtctvrZC77slhbWYXZPC+kzXQf6bvuuVNN4bp1t0n/tVXAfp86qG9KVTZe2Gvve2I37vbUvcxqhd9fv9e7U1+m3nSK8+Yfq0ufwyA8jn+1Rf4Zlc47b9hhJ+mfFl9NGsRZ67VzProzRbqG2VP4GH/QR7ErkjNJ4D10KWiM0tXwGsCj1gS9gKDoQhcCIMIs2PwPewIQl7NVfw20v3uUwfZnItPaj1BVoPqP0HtCZQ+w9ovYGvDdQ+BEdbH+kM043ynatP5HVF53NpDxDt+6E98bX3h87mqonqS7m6Epeh6sgzuabPaymmy1bk3+2k82X5M+VTzwX9Vhfp/j1zf5xz5/qrbxn9NU+ReHT/l+3zshj/BhHJ4VBLQraGo6AraVwHdoVaErM+7A7HQTVlsR/Mj1LZDX6AKhRJD+gLS5ARu8K+cA18CvOpzwJvwqdwCJl3FEyAn6ChbeN16/6aXr+u711/uU5z+0vfD0wK69el17Se3PXi2dZWuW9ZZaq2v5XZcLF/WXbBstbO6Rontg3U/vk1n0Q2gvS7rpWdoFf/HLeZ7qP2tlO/TzI7Qm2AbArX/00dB5UOfDBnbXPS9H2cW0q37cPDjoSv1UeCeiLWB/aCkXAcXAjXQysieBL8QF52IV8Xh/URkIPUdpK+s+BR5WMu+JMPi3Smy7XrzqMi/amEay8V142SacnxnpHMahxQcuv1RHNAdeag9pjQvhI670NzL7SXhM4e1DzQWqsr6ivLv6y9IrTfw74WrtZXqmzebmZ9NhH5ekg+GfiJ5/3cpnFddj1Xap1uU9q/ltRPU/i3rvpIsJfSBIcTmc9gG/J2XxgCC5C/a8iH' ...
'rPFbzZmG82B7EjGIPB4K85DAS+Fx2VRtG+9t4X20rlF+97I4xLaX8Hkg2ofCx6h8Pxjlo+6TXlXbIuL3amuE2mO9ui4Veq9rpU91rdoi8am1164rm+rf+zNfz5bcNA83zwvbylcBY+EJHnBrLtgibmtsZXaGbAvp+IHT4eNpqh7T69m5wjOm+YnKyOm/Zf+n9ynLDeQzrQ2JzsNOsA+cBBfDfsjA/ER6AegDfeF0GIEsdEYOusOy0BM6IVvrwcZwMbxIwvciT8bDbbmwZlTjaZp/kdanrks1h0I2YyuzFVd1O7F10K0LmG6N69L6tq70ZKtL0l0aJ4vrpubE6+wjncGquWg6h1Vz4lVni8nUMPOfax8dnZ+qPXS0P472xelldVdyN9h0+625f985BGfx0LvhMciQnm6wDIyDJ+AXWJ107Qy/wKykaVvpJNLyAfwIa5OoM+FqeAw+yE/fur3YRnIdNsnGnzQX3nX6o7mC/1ltQtw+PGSf4+/2tfZV+Hu1r3p913Too+aHdl3aXP21fbnoBgI5hZsObQj2gdp+tfsHeaDR37TxgjL2d6ciz03+Beu+tiVSB0IVEW8H/WEM3AxnEPEL4XloS/6vCsfDxfAi1FEOy8hGgQ1gExgIdZRxZ7X18iPBVrAzHEWm7E15XQRfam5CPuikAWZ3uU5yfaT+4lmRTEueR6Rk2nXS6qaXYvmOdZRkfUPTGWNM5iXramf2NSHXPFZfQ+Nlr7W1WlOrtbRaQ3tk67B+VmtntW5WZy5rn0jtuaUzl7XnlvbZ0t5aOjNNZ6X5vlqHRjpS+2Od04LjYzprT4FloRW0UV8D2sL1udAeSG9L189vur6P6fvtrT8Sz4WO+Y+/rIz+yxeJ9+Sk6fqtP/l6DpwLN8CNGmeEX2E74vQhcdqJhx4Pp8D78GO+0PcS7meSbeX9Obc7p/Wpc4X3au+K5Y2+d6QvbzP94/pS6W7KPCvXOydKHjOhnVbb7H9N9U/+U3pl' ...
'LJFpr/EM9ZmI4Dswl/w9MBaug7ehPfm4KmwK28Ag2A8uhkvgDs2D1Ng2ZCi0BpgfusPW0F/+ZfiKcjgxH/pwVabH0rprWBHd5Xqrv+muc03O0jKW1mnbmU6T3EnmVG7Snyq7S3jmSzCD2lzTmRPgFWhVH/bp09ns2qNPe+bonEXtLau9x7W/rPYf13592jtHZ7Xr3MV4Dx2d1669cE5oAX/6c8j/a/AmtCOwk+DMhqBPvK04wx50VMMf+27xvsP/hvG1TkRgIbUnxG88eXqzxodgPiLUFTaGTeBSeA/qyddu8A3sRyLuhGc1Jgb1bQt6RH2By5OwX4H0SS4prF0UbU3Xuo8o3kfj2HzBt+N5qvY2zl/X166/3Ufj4X5p+u58w/Vdc9k/Y9U3UD8Pns4Fm8Db7utL+Kub4n/8p+2fmPmIfHc4Da6gnO4g4h+rDaDebgmnwS3wPsyKDG0LO8g2hUPhCrgS7oX74EWYBG2oFzNpLhzsLr8LLEIGLQpbwdYwI3n6CvyqMft8QW5HmuymdeiQlB2yqelR159pffKU6ZRYh7ru9LqwidUH1QH151QHJP++B4lkQmuHtdeI9v3S3iKbFdHnW5ou1xmyBxXR5c+aPm/VJuxFqj1Id20T9hzVfqPaR1v7jWof7bYmf9qDZGIF/kd99042tEuqgwonKSOvcxYJ55kW7L+VYyYiuQIcSrzriVw32BEOhhXIx83hOHgG2pKHg+Aq2XYkqjdMgKtgqsa5ZAuq7wQLwbcwI5mxAIyEW6B125BniybF12ZvmIT1UJoDp3XYvgZbn31tdTtrN/zV/VWuC9VWSN9KBx5rPm/ZCyof2QxvRu3Qa9F7v8a/j69NryuK4yD7QM/TvGvp9RNNp1dqry1JOiY2BHvk0qhfOM1/WUa+5i8S7l7/Mn2YpoPGYmBxWFX+a/L8WmhLghaDXeEweAC+ge7og77yLcJH0AH53B6GwmFwDVwLD8JD8Dq8BTOTlyvAfrAs' ...
'Gbcc7Ag7wQMwA2XZAbrDbzBHPtQR11NeV64oUl/SOj3uS/YwXb5Dkb7Gs2YLui6XHpf+XiTS4fJxq261tfrldUtrIr1t0V4NWgt5dfaPezDcbb5k+W62KdLWDLF25kpra9LtjM4jkDzqLAKdwa0zJnV2mc6YlIxqn2a1M9qfQfsyzJb/99hpJ5MfX8Hq8gGSlm6koTccAS/BBURsMvwCOeK+uCmjmaAzLAiXwKvwWf6Paznj9ZvSU2oLhOsk+dGlg9yGndpQGIPTPATZBH5PGv3meif+Xm2561zpnVesbX+gGe20JYjvAXAvATzWEGwM2Reu89N/09rP/9L9ieYm0vPDEtADRpHHp8P3aheI/OKwDuwmnzX8BMORpUfhMZgMy8sPA6NgVRLfA3aHPeBBeB6qKKfZYU5YDjqSaYvC2/mgA902W8V0oMuu68HVU7pwe9Nz15gdNrP1XSXb0m3LRvpNY2QnmZyrvtabnnM5l3zPmdLDR2XDGiitqfbzDbW2WudbDTddPDSlZ11utJba5/1ozo/Gyl2WVHlc1y6VC3uuat30GxX4rf5MDxxN3C4lTlXy3cAssAz0lK83X1ivpboqO26y9UF9brPaFbUdahcmW72bw7ikgv5yqXGq63j2LujoifAFHMizb2kI7WLc9u1nOqzUX1PHO1uyvi1DZFaDcaTlR5iFiCwD68EgOAr2JG0PwUnk+xR4F4aR1uPhOriDhNRQFnPBKtCehK6aD/VY7XS5+tvd+lxHR3V4K6u7khH5KlRX25h8NpisuH44KxvO9tF8OM2D05lvmjeiMVsvs+PN5pBuUNlprPZqK8Nq0wPSAVo3uGKF/Y+bskFeBiQtv15IE+2PIpAJpOVZ+Y5Iw7I8dE353GEq/J4vnEPq+LiNrxvS++PyBV3q+nPOSC92tLr5dgX5o7p0TDbodK8PTfEvN1XW1+JBv/HsDQn8O/LuZNJ6JlwvGYbXoJY0ry5/r2SZCGySD3VEdUN1' ...
'4iHL85Ms36+zvE/M5orLQPVK8wc0l0l6Q/tcjK0Pe1rc1CbsZ1FjdUbrGrTfZq8K+ituTxzPMz/Lhry+KVuYK69wm7Le4a/aefuQ1q6k8334QD4L0vkMbEEaFyMSy0NvGADf5wvzqQYYDZGc+h5bevU57NJHkv13TR/pvfTRXKZ7XP+sanWgEnk9Jxt0o8vr37FepBNpWgzOgnVJ1+3wOkyBOo3hwijpQyK0XT7IsvL7ZMvr6y2/Jc+yMdRP8bxXvquPprUHp9SH9Qc3tglrq9+I5F/r77QWaSvLv75l0u1jxXG6fW8s53zycKr0TC7kqWRUdcxl08ebJpZ5TusizzlpOmVyPQLtIF8KrEa6Z9GYHQ/sB7tBq7aNz3tuY8+P109ITqVDPrP6JTkXridWMXluan7FNsfHROITuLtNoR5JR8V/es7kMs9pU+Q51/4FORRzEdAqsDTPXx8+hy9gbgLfEN6FbYnIoHzBdpDsrmbye6bl9bomw57nXhY6k1Vz0z29mqOu81jfbBP2Edy9meTvI8rrYdksuSCLytdRucKaIZe/v0M/bkpg+8BOpPdn+VHlC5FfljhsCydp7FZ1lggdlC8+R7VbUljz52f8SUY1t3Sq1TXpEUefXXeoDuo71x/N1U/tRQD3EMEP4P5cqHO3m946rsR4Qqcy7X+p88crsXc34WFbEPgBsDx5sDHsCbXykcOmsJP615o7AFfCw/BFLvRNNzS72OuDl6HXB5XlxlaGKkv5slSWyhsvd+2xqTMnNZdZ85h1vqT2vNJcZo3HnGpjMsrDT3PNI/+PEPaXMGNDoYxUH7zN9fmYLdHfq+bGY+Fr0vsN9Cfgk0nXPjzw4HxhPtFAQ+NvPl9a8qy6K1z36L3qsXTOts2kb7tw4fvkwQO5oPPeNV0R/+k5SRl5zRV5zjNNkFGRIcATpHtJ72awD9Rr7ER6EXaDM3jgefAIHJYPtu1RfyLXJ5t8yQ+i/Pey0RiD9n3VWXI6' ...
'P24B883pnLhTrC4obw7JN+/84S/kayWAOWE/wr82F8rB5XVfq4Muoz43xfX1+DLxyBaJx15l5FRsrj4lzzgb1iDAr3nO6TzoynxhvYDrYR/jkH6QXnH5Vh37wvSGn4vSo0w8y9mf27QK+srl7+/sL3Ul0B1ga9J0AORJ66IwEC6Ei2ADInEu6bwAfpE85oPsymZIy61kVmsYTzO/3CmmJz2PVQeVXo11aW9A7UEsH7H2IY7LxOVe8xnPrrC/PkdDkEHXfxPLhFOJ/bm/fIg8Y00CHQxDiPtYOIKHngFX5Qt+am/jfa63+6xVzyWfIq4z+1n9fySSt75l0jE9+nAMF95OeE/mgh7yuhn//d3yeJD88AS8HZlziOqZ2ks4FXopT+FQ4ngh3A0vwfh8mPN8gOlSl+OB5r9y37DKQ7rxDvMPq0xUZmNM/jVe4eOucTlqnr/k3/NqXAX2VFo3/sZzfpePhgDqGwp1zutles5eU/2epWR2nHwjMIiAflcaecDT+cL8GMmo+2g1vuvxUp1yXXBeBf4Ml8XFSdsluaB7LohksKn6v5yMDSNRF8HtsBzPO5BAh/HM+/JB7jxPJHt7WPkrXySPPvdI8R1ksnh3M8rDS/LhcPMJcGJDoT64nBSbn9US9twTpHFeAtsITuIhZ8HFcAc8ky/MlcqbbKgu+l5FkhPFWfIsub7bdJbX1fHNpL/2Jx+GcuOluaAjpBsuLKK/Jpd5TnP0ny8jr+6BF2AoAS7MQ7aEkXCYbDEicT3cny/InfJXNp7n8Qamn06K8tnPJtF8EKXV54EMNXnV/FjN8b+nwvbxxzZB7lqyfzCSNFyiOk6A70Jr4r8gvMwDP8lH+/Y2BLyd9HHbYVZXfXzWr1Odva9C++uQhqADXF6a4s+fXlk5kQAuh4nwKlxLmhbnIdvBkdCePHkrH/LLdc0LlncuV70s/5R3mi/k8qd97TVfyM9yULo0xv56hfJxuslyS+qbp4n3DAQ+P9wA' ...
'd8nWgVfgU5MPyee7DY33N3H5GGq/aZzw1HzjOnd/M7RP93DDEbkgv4el2qe/0z46gzK+Gh6A1+A20v0qLMOD+8H9MAvx68CDb4UXYXI+yJ23a8+Y3D0dyZ50gGRvBst/z/sxKXnVPt2ax6H12FoHqXzRvtwa39WcM82xnVShvJ1hdeE/84/LhFOqXU3L1xXc+CF0Jq6/5oNMn256RuNirlf03Vv5lrE7HiH/3oR3yL9VCHA3mFU2Ty6UqdqEuCyVr4qvl/Uk8yH2tzLu1sL+9CsJ7CPoIr8YD1oa1ofX4D35IvKhrM7wfGwojOH7nh9x3p5hZSDZTMtnpfXzLvWdGkJ9uMJvTpqur/6sHr5DeTwrXUTeLAbLwsI8bGX4Kh/K+kTTv12sjD0PlXeSg0es/DV/U2fkau6mxs0+q7D+PNQm5MeApOnhqPw75UOZftRQeflMJT6PNgTZvzJVPsPLhFvKz1SsTJ7j5jnIx2VgZVgkH+zo1lZGymOl6VErtyWs3BasQP5c/3yu9qshpPOhNo39rU1JX7H6OBWZWZ0AN4Vd4bt84Tnx2Klk02XR5bE583kl8qwHbESg20BN25CX0kceP8XNy0FzfjTO8XuFct2xIeSz52vfMuGU6j/E+bk6N21G/NbIh36Axll+sHKcw+SnErvyo/pQZvpTOE3pt5fSP58Rbk8CWY14rglHw8b5YB+obVnI2g5Pn+Ki9HrZyZbZIN987etAbuxDYEMg27awJs/3QVHZxfLS1PKL8+AAblqLdOyZD22p9KziMNDyZUCF8jba8vU/+/I0Ib5xHn1FpmxNWH3zwc/sc3RUlmta+TVVD3meXE44A/OF58inslszlvOZGv8izBNhr3wIx8cnpXuURpXJaCuXStuNg9XHy4WyHp2yu5uzPl1Auo6Q/cczroCH4NB88Duqnim9Srfsa6Vb+aC4yb8r/4PieFCF8nZ1LpSfy1tTwlEZ7W3twMBmkKdxxGVYPuSLwtWe' ...
'GQfnm2e88leNE3DjNblC/ivv0/v5NeU5scyOIJDT4Ip8wc/u5ftQrvLxm8dzoez01xx67RzCekE+53yQL9mZir/KQs86q0I5O74h5H1z9q8u58YPoBPxOzwfyvU06xcoz70PoO+GVZjfT+SCzDRXfi9CWOfDi7kQf9V12ZLyT6ksnsg1Xz7NRUAXqW8ET+ULflz3myoPvezPrTCfHm4I5eL5NLxMOH/F/nuGm5dWv4VAr4V780GmlI9x+vR8re+QT0djq3dVkB7l3YWWXy9WoB+VLxdbeXu+VKIfVyCc6/IhPxQ/nRF1VTO2t6spH+El+DhfGAdyv1dcBvdW8Nx0Ga9IOjYksOfhzXwoxzguSrd8ARoreq3Ccn3I0nVdM7RXq0p35kPdVbhKxzMVtFdxWexAIO/CL/nCWnn5N+J8ag59tAZx3oOAvsgHfeTPVdrU7/ukwvyeYvF/oYJw9PnLfAjr02bK361I32AC+jZfmBcs4vxojvy9jPCGElBV28bPlF5Q/+XXCvP3G7O/vqwwf6vbhrB+q7C9vyoX0uz2VFPql5fRcALItC3sken5WEl+1Vl41RWEo3g/lgtp1V8l+f58LrRxj1Voh19g7dXzFYSjz9fkQ1hXVCiXD5qevaZCuXwuH8J6qsL4vGN66LkK4/N5PoT1cYXx+drq7ecVxkeTWr+2dqKS+NRavUisXkwoE85cSUG/+fdDkjCnY9r3CiDfWA9W87kGavOhXmuekmz3EXadzlXTuUTaO1x7CmhvXcVJ/h3VWekBXad9drX3pfZV0Rz71hbf5f4k3dWp+Or7eku77n9mpsL91UXub5ze2mljMvqseSuDwte7DZIxlOw0eNrnXfcZvP9e+yaD999Pn/Yd0G+v/nb7H+Kb/5PnNdj3E6L7e1SVTm+XIun18/Nq7bPuzdr1rZPGaxRy9gzNl5Z8aO3zDEk4z0Bru2dOwl6FWl84G8wOHaBjEvau1D4YkpG5k6DPO1uc5oF5' ...
'o/IoFp+/Kw7zJX/sp2RS+ViXykfl08aJ/32xqr3pMe3/xN7htUdf+2yvpa5PJt9jr1pWlIxqV4hHWk67Jo3loRJ9MSjKo6a2z27XnwynJoW897yeVp/KyGeHIuGOr5q+ccLmYD7L0wWTUH8XScL8D51buEQSzuVeBpaHFWBlWAVUgBskQU9uApvC7nAoDEuCLB0Jo2B0EmRXeZFLvXd5d7+h14G4PtZaXOvstWPSuK7E6fG6IXxuS3sLp5WFG7+P60QmClPhz5mKR/y+EnvprCTUxyRper+xLsUWsCVsA9snf9Qn6b9K+3sbwmFJkAGVueRgWAX5ou8G23MHJc0/31JxWi0J50OvBevCekmhPL18vYwl35LzlVPvFa+JZeJVaty/1Pr3GO1psxAsBkvCsrBiEvbe2Aq2TQrzQ1VHVT9VN1UvVf+8/Kfnr6npSPsrirEALJyE/t9SSWjfV4LNYGsYkQS9I50jfSNdIz0jHSNdIlk+bDryY3hSmZ0n+Zccb5Q0z7zI1WFtWD8JsiY5W69Ivo8v85ymzG9ZA9aBnknYq2UkHAPHWd5I5te1vI/LI46vZCvW12l7oJLx882hD+wPB8MRludxWyCZ2MzCcA5Pml4usW6UsblLEsbsY9mM/yrVhzvArpb/et729szm1mP6bR84CI6GY+H4pGAfKk9V/kcZm0fos8tFU9udtM46BE6AMXBaEso3lsf0X1Pzo5Ts94PdYCicCGPh9CTI266WT24bd7GwBhSJd3P40XaEveGApLGNs0NEJXbDvkkoe8/HSuR1J9jP8m9vi/u+FeRDPL6o8j0Fzkgal0lsa1XqD9sDLklC2asfJNtzaIX5e2ASyi6pIBx9Vv9/fwuv0nTunIT2YkbDy62p4Xq93RMujfLR/ypJ90CL754VhKPvJljcdq8gnGnjVpZnQyoIR3l1fhLKoJL80XcXWFiVpkt6W3k9uMJ0XWR5VGm6LrawPF19y4QzPXr0zCTsg3lu' ...
'0tj3sVdEc4xHnA3nJGG/TfeFnJV6/jQ7qEz/fbMoPP9+46pg48TPOjr1+djU5+NTn93WPtleT4l+k5/hjNT19anPbVKfG4qkPf58TurzeanPC6Q+L5z6nM7bC1KfL059npD6PFPqs3xas0Wfm+rXrLWwdP+QJf79fs33qwr3L1BG7uYukt4fkn/Wr+llUCwO/1X+y8T8lxP7hNe+f81/ue6ipf2XmyaNy72S9naPKL+aas/XpnCb+EEufKiqUC4qL5WTl8cGxr/dv+lyIr+J/Amqy/IpyH8iv4J8KPItyI8i/4J8KfIxqH+svrv6xu4jUH9C/Rv1HeTzGpGEvtYoS7evLY/fN8W/OVvSuP7E6fF65H09r8el/Jtx/Un7NzskLePflK3f0b5vLv+mfD5qa93H1dL+TfVd1Z+QDKjMJQeHVJAv+m5Pe+4eFs6/6fwr9+uvlgS/kHxX8g3dB4/Cc/ASvAFvwRT4Gn5RHInXNrAD7A77wNSq0JaV8q/GdUJpczldyVAdXCH63ePpeie+Jn4v3XVC9Orv05/Tr67vWtK/q7aqmG9Ucir/jHya0lXF/J7SPy7/0/PXkv7dP/PdahxAereYr1q6VHV56HTkx6GWjsll0lFqHflfkX2NXUyFz+An+B12JcABMBgOhCEwrCrohVieFYfDjCNSSE5VV96IXtP1xOtWU/3C5eRNRor74h6C1+A73VsV6rr7f1XHVbdVn6v8ASX+WlKueiSNfdXy/7rPUrZtq6qgp6SjpJ8ka7H8efnF6VadittpT39T/ZBpe8m5lAsnwOVwFVwN11aVliPXY2kUr+5l2oV2ReKVNEO7ILtUvmv5F+W3Gp4Ev9BlcDVcBzfDbUnol6wPm1eFPZQPs/TEto+PBRazVaQ/pDukQ7yuSHf0ijgsuma+1Pv4OpfrSv1hH+n3qqAHfk8Kf80x/iDfqvx2/ZPGujP+a6qdlK5DGseRD+4TyFaFeqTnq71WW72NxcXTW+m8' ...
'hyv44bqUHLgcDy8jxzMXCXfjFrJvNBYjX5l8uxrj8nGTHM+bGTrAQrAWbAp7wL5wMDwiHQ2Pw1PwNDxb1fisTukpl+O6pGDPezmrzGPbulTd3zRCYbnuGx4RXxN/X0r/NFXPlWpT5EvV+KD79Udy4zFVQWf0SAr62/V1qb+WGAfV+IrG3DTmc1xSGIfoWBV0m+qFZMD9DvInqOwlH/2LpK1DM9SPo/nhuKpCPnlf7N/eb9b4mXxcGhOSc+N+eAyehOfhZWhNfOqhAdrDDDATzAGdYF5YDFaHXrAt9IGd4Al4rqpxX7lUH7Y2KfSD4z5x3P+L24didW3bCK//4siksU6I3x9d5Pc4nPh714PNMY9Acj6CC46tCnrLdXn815J2mOKvMcE2Sg/MCLNIdqEzzFcV6togkwEv/3TZ97G0SEZyJh8zp65pqh4oZYcJ+dJ9Pt4R3Hg83AS3VDXWC57HXkdjX8kc9hq3Z00p17hODUjCeMsFVUFPuS/Ux6kPSirzu8gLva99X6n/Q+OXbauCPSg5mDbm2Az68AZ+uLWqUC5x/k4uow87Fgn32r9RH4p+SRgnuRvuhUfgCXgWXoRJ8GYS+qvvwPvwOXwFPych8kvC1mpzYEfYDfaGg+AMeAleqSrMXSzlP4xltZQvpH3SWEfGaWmfFPK+bxLqu+qL6s3xqfdxffLXU1O/9U1dF79X2F7/mjqvqJgtorF/jTvOysVzQZeqQh2L9VWxP8WjUxl5a4n9sTU+OhEegMfhKXgBXoHZ/l9v5/JbUxSF8bP8AWIqBoKEECT1LEoJoUKIkDIw6KCYYMYEExGRSIj3o6otqXhG4k2LPoikSUNSVX2rtgkRAwkRA+L7uvZO993uvZGzT3uTX2/X3efu51rr7LPOuvfigLFgM2Ccrxhsp92BPaK6l0nv6J/HZNErzlOmc7idO/fc7O5/k7gvvC0anjhOOegB/eAr+AZ+gT+R5vyXgreg1dhXptgkbcK1j12m' ...
'77TtDu9/+kiWW78W4r95v7nUvD4yGprvT+oDnyLV5e/gN9tGwQTqmGSeP6ubmfzaeKO3IfpSZubA6kt5lnrifP80cyaug9tgNN44CawEG0Rt0+5D/VgG4/aVBtrpKIek8ugqwEvwGrSasdNP0Ee8j/59DFw/ZGk39PsSb0Sqf69MO+1gIgomg1WgEGyRwfhQTaQ+jf5sgje31Cs77+4YuY90Y0nFgfpj82uGy98wb5C5Isyl4O9YPwRTUOEysA4cAcfASUm99271yo0huHGhHQ5lBuqrxS1P4nrjM/jBY0V9A/3CCPsG82A7w/p9i5Hm4jAP5y54BL6AnxwrDpgKloP1nA/6YLBXdK85LtJ7kDZmSZ9Hf/fbWx9Xt9OtpTsvbnzIPS8nnd/LvDf+JvB0vGEJWA22yqCeuNfLjJFeMtA2LVskPB56E2wU9QOFji4MRdzmKqgC00Rj30vBGrBJNAbNmDP9jjsnXHc7V9QFN86wMcAv+9eSV3DAY/AEVJm1cHUzXfy+KEu7/3OduBOFu8E+Sb2f5Op5kvvoe2CFaLz2ADgkanO0L9fm0j2SilvfAvdBDoQCUZ2gP55m9OGm6Sf1Y0WA3WWKGezHgQfBYXCN7YHb3py46+Jef/nrH2dd0vmCCvoo0AbaQYfouc7XuQE78fQ01P6rwVpRu1zj2X9Rlnoz6be71k8jjfVfFvXr3E9wrLbNSwH6nW5t74j+PvED8BzUSOp6W93LdD+uPEs/4uxDZ+Dg2WAuOAMaQKNoPJjra/cC/lrnOH0t8PQ0KTuchT9zQC44J//2daYjn5Ww/VqtqC4M1TzPx8EXQBNoBi2iMaYe0X1WOlsiVj/T6U1QvrXR+ShKxo7m4c8CcNGsmR1vrvm/NHB9KkX7bPfTcerhOD6Kzmtt4PydNzpp5y9OPZTzZHDuQuOZJSh4Idq3SjNXVp/jjrPMrKkdZ0j/ylFQJ1pnide/kM+lLERBv1NfnpmHEH2rF+1vyPyx' ...
'b72mjrpAfVskOk67DnHqoZwv6lcXBfSH4+oz46oPrGexaEwjX5LZrx5F4XFwSlKvc9mOJQl/x3zJE+C0pF5bu+3HbcfdL1TzvASeSWqbSe/zO1HYBbq9ut32437+hPtGvmbzFxqMzDwG3nttNDLzGZjX8MbIvCfL/IYmGayXMdNmI78zzy3mmbFU3q9ok9S1avfkDk/u9OQuT+725A+e3OPJHz2515P7PLnfk22+qvuaS+jnT/4CyMj+Ig==' ...
];
end
