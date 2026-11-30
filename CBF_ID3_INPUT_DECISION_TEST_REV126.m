function report=CBF_ID3_INPUT_DECISION_TEST_REV126(horizontal,ascent)
% Same-state replay of shipped SIGNED_ONEPASS and solver-only changes.
% No production writes, no generate, no HLC/Sim calls. Optimization Toolbox.
% Exact saved affine rows and physical input box, not a new obstacle model.
root=fileparts(mfilename('fullpath'));
if nargin<1||isempty(horizontal),horizontal='fa_Log(27-Nov-2026_16_39_41).mat';end
if nargin<2||isempty(ascent),ascent='fea_Log(27-Nov-2026_16_46_23).mat';end
paths={horizontal,ascent};labels={'HORIZONTAL','ASCENT'};
% Follow C_Logger_Storage.get_data_root and its normal Sim_data layout.
for i=1:2
 paths{i}=findlog126(paths{i},root,labels{i});
 fprintf('[REV126] %s input: %s\n',labels{i},paths{i});
end
opt=optimoptions('quadprog','Display','off','ConstraintTolerance',1e-10);
lp=optimoptions('linprog','Display','none');c=cfg124();
P=struct('m',.762,'J',[.02237568;.02985236;.0480374],'gravity',9.81,'mL',.14,'cableL',2);
methods={'A_CURRENT','B_EXACT_NOM','C_BASE_ANCHOR','D_SIGNED_BOX'};
F={};G={};E={};Q={};H={};PAIR={};warmed=false; counts=zeros(2,4);periods=cell(2,1);
for f=1:2
 tmp=load(paths{f},'log');D=tmp.log.Data;R=D.agent(1).controller.result;N=numel(R);
 for k=1:N
  try
   cr=at126(R,k);if ~isstruct(cr)||~isfield(cr,'cbf'),continue;end;cb=cr.cbf;
   if ~isstruct(cb)||~isfield(cb,'paperAngleSDMode')||~isfield(cb,'paperInputLower')||isempty(cb.paperInputLower),continue;end
   if double(at126(D.phase,k))~=102,continue;end
   t=double(at126(D.t,k));counts(f,1)=counts(f,1)+1;
   [r,a,err]=snapshot126(cr,cb,P,c);periods{f}(end+1)=a.H;init=initial126(r);baseNom=baseOK126(r,a,a.wn);allLower=lower119(r);
   % Angle rows independently recomputed from the exact original angular equations.
   % Do not benchmark or accept a mismatched reconstruction.
   assert(err<1e-7,'REV126:Replay','Independent angle row/parameter mismatch %.4g',err);
   counts(f,2)=counts(f,2)+1;
   if ~warmed
    for j=1:4,run126(j,r,a,c,opt);end
    % Warm a genuine QP separately (not included in recorded timings).
    quadprog(eye(3),[-1;0;0],[1,0,0],.5,[],[],[-1;-1;-1],[1;1;1],[],opt);
    warmed=true;
   end
   out=cell(1,4);ms=nan(1,4);
   for j=circshift(1:4,[0,mod(k-1,4)])
    tick=tic;out{j}=run126(j,r,a,c,opt);ms(j)=1000*toc(tick);
   end
   old=out{1};savedOK=logical(cb.success);savedNom=logical(cb.nominalFeasible);
   savedW=[cb.paperNu;cr.input(2);cr.input(3)];
   diffW=NaN;if old.ok&&savedOK,diffW=norm((old.w-savedW)./a.S,inf);end
   match=old.ok==savedOK && (~savedOK||diffW<=1e-5);counts(f,3)=counts(f,3)+match;
   counts(f,4)=counts(f,4)+(old.nom==savedNom);
   % Common repair mask: raw nominal violates original top rows/box OR
   % reference A cannot certify/changes the candidate. Exclude t=0 separately.
   baseRepair=~baseNom; common=baseRepair||~old.ok||norm((old.w-a.wn)./a.S,inf)>1e-8;
   needLP=init&&(~savedOK||~old.ok||any(cellfun(@(x)~x.ok,out)));
   if needLP
    non=~ismember(r.names,{'BODY_TILT','CABLE_TILT'});rn=r;rn.A=r.A(non,:);rn.b=r.b(non);
    [m0,e0]=margin126(rn,a,lp);[m1,e1]=margin126(r,a,lp);
   end
   for j=1:4
    o=out{j};delta=NaN;cost=NaN;rawMin=NaN;normMin=NaN;
    if o.ok,delta=norm((o.w-a.wn)./a.S,inf);cost=.5*sum(a.W.*((o.w-a.wn)./a.S).^2);rawMin=min(r.b+r.A*o.w);normMin=min((r.b+r.A*o.w)./scale126(r,a));end
    own=baseRepair||~o.ok||delta>1e-8;
    F(end+1,:)={labels{f},k,t,methods{j},savedOK,savedNom,match,init,allLower,baseNom,baseRepair,common,own,o.ok,o.nom,o.status,ms(j),o.qpMs,o.calls,o.bounds,o.pointCalls,o.v(1),o.v(2),rawMin,normMin,delta,cost,o.w(1),o.w(2),o.w(3),err}; %#ok<AGROW>
    if j>1&&o.ok&&o.nom,assert(all(o.w==a.wn)&&allLower,'REV126:NominalFlag','False nominal flag');end
    if o.ok&&j>1,assert(baseOK126(r,a,o.w)&&all(o.v>=0)&&init,'REV126:FalseSuccess');end
    if needLP
     % Diagnostic LP outside the measured decision time. All base rows and
     % physical input bounds, then the last local/strengthened rows.
     ml=NaN;el=NaN;mt=NaN;et=NaN;
     if ~isempty(o.local),aa=a;aa.lo=o.local.lo;aa.hi=o.local.hi;[ml,el]=margin126(r,aa,lp);rr=r;rr.A=o.local.A;rr.b=o.local.b;[mt,et]=margin126(rr,aa,lp);end
     Q(end+1,:)={labels{f},k,t,methods{j},m0,e0,m1,e1,ml,el,mt,et,o.status}; %#ok<AGROW>
    end
    % Dense independent angular flow, NOT an online prediction or proof.
    % All recovered failures and critical first failure neighbourhoods.
    critical=(f==1&&(abs(t-73.15)<.126||abs(t-86.7)<.151))||(f==2&&abs(t-28.9)<.501);
    if o.ok&&((~savedOK)||critical||mod(k,250)==0)
     v=dense126(a,c,o.w);H(end+1,:)={labels{f},k,t,methods{j},v(1),v(2),v(3),v(4),v(5),v(6),v(7),o.v(1),o.v(2)}; %#ok<AGROW>
    end
   end
   G(end+1,:)={labels{f},k,t,match,old.nom==savedNom,diffW,err,init,baseNom,savedOK,old.ok}; %#ok<AGROW>
   if init&&(~savedOK||~old.ok||any(cellfun(@(x)~x.ok,out)))
    for j=2:4,PAIR(end+1,:)={labels{f},k,t,methods{j},old.ok,out{j}.ok,old.nom,out{j}.nom,ms(1),ms(j),ms(j)-ms(1)};end %#ok<AGROW>
   end
  catch ME
   E(end+1,:)={labels{f},k,ME.identifier,ME.message}; %#ok<AGROW>
  end
  if mod(k,500)==0,fprintf('[REV126] %s %d/%d\n',labels{f},k,N);end
 end
 clear tmp D R
end
T=cell2table(F,'VariableNames',{'Flight','Index','Time','Method','SavedOK','SavedNom','ReplayMatch','AngleInitialOK','AllLowerOK','BaseNominalOK','BaseRepair','CommonRepair','OwnRepair','OK','NominalOK','Status','DecisionMs','SolverMs','QPCalls','BoundCalls','PointCalls','BodyHoldLB','CableHoldLB','MinRawResidual','MinScaledResidual','DeltaInf','Cost','Nu','TauX','TauY','AngleReplayError'});
GT=tab126(G,{'Flight','Index','Time','Match','NomMatch','InputDiff','AngleError','AngleInitialOK','BaseNominalOK','SavedOK','ReplayOK'});
ET=tab126(E,{'Flight','Index','Identifier','Message'});QT=tab126(Q,{'Flight','Index','Time','Method','NonAngleMargin','NonAngleFlag','FullBaseMargin','FullBaseFlag','LocalBaseMargin','LocalBaseFlag','TightMargin','TightFlag','Status'});
HT=tab126(H,{'Flight','Index','Time','Method','MinBQ','MinBL2','MinFQ','MinFL','MinBodyH','MinCableH','MinTension','BodyHoldLB','CableHoldLB'});
PT=tab126(PAIR,{'Flight','Index','Time','Method','CurrentOK','NewOK','CurrentNom','NewNom','CurrentMs','NewMs','DeltaMs'});
U={};V={};
for f=1:2
 for j=1:4
  a0=strcmp(T.Flight,labels{f})&strcmp(T.Method,methods{j})&T.Time>0;
  for s=1:6
   mask=a0;
   switch s
    case 1,name='ALL';
    case 2,name='COMMON_REPAIR';mask=mask&T.CommonRepair;
    case 3,name='BASE_REPAIR';mask=mask&T.BaseRepair;
    case 4,name='OWN_REPAIR';mask=mask&T.OwnRepair;
    case 5,name='COMMON_REPAIR_INITIAL_VALID';mask=mask&T.CommonRepair&T.AngleInitialOK;
    case 6,name='OLD_FAILED_INITIAL_VALID';mask=mask&~T.SavedOK&T.AngleInitialOK;
   end
   x=T.DecisionMs(mask);p=stats126(x);U(end+1,:)=[{labels{f},methods{j},name,nnz(mask),nnz(T.OK(mask)),nnz(T.NominalOK(mask)),sum(T.QPCalls(mask)),sum(T.BoundCalls(mask)),sum(T.PointCalls(mask))},num2cell(p)]; %#ok<AGROW>
  end
  mask=a0&T.AngleInitialOK;V(end+1,:)={labels{f},methods{j},nnz(mask),nnz(T.OK(mask)),nnz(mask&~T.SavedOK&T.OK),nnz(mask&T.SavedOK&~T.OK),nnz(mask&T.BaseNominalOK&T.AllLowerOK&~T.SavedNom&T.NominalOK),nnz(mask&T.OK&~T.NominalOK&T.DeltaInf<=1e-8)}; %#ok<AGROW>
 end
end
UT=cell2table(U,'VariableNames',{'Flight','Method','Scope','N','Success','NominalOK','QPCalls','BoundCalls','PointCalls','MeanMs','MedianMs','P95Ms','MaxMs','Over3ms','Over25ms'});
VT=cell2table(V,'VariableNames',{'Flight','Method','InitialValid','Success','RecoveredSavedFailure','LostSavedSuccess','NominalFlagRecovered','TinyDeltaButNotNominal'});
CT=array2table(counts,'VariableNames',{'Eligible','RowsVerified','BaselineMatch','BaselineNomMatch'},'RowNames',labels);
denseBad=0;if height(HT)>0,denseBad=nnz(HT.MinFQ< -1e-8|HT.MinFL< -1e-8|HT.MinBQ< -1e-8|HT.MinBL2< -1e-8|HT.MinTension<=0);end
report=struct('counts',CT,'timing',UT,'comparison',VT,'errors',height(ET),'denseBad',denseBad);fprintf('[REV126] dense violations %d; errors %d\n',denseBad,height(ET));disp(CT);disp(VT);disp(UT(strcmp(UT.Scope,'COMMON_REPAIR_INITIAL_VALID'),:));
work=tempname;mkdir(work);cleanup=onCleanup(@()rmdir(work,'s')); %#ok<NASGU>
files={'DETAIL.csv','REPLAY.csv','ERRORS.csv','LP_DIAGNOSTICS.csv','DENSE_ANGLE.csv','PAIRED_FAILURE.csv','TIMING_SUMMARY.csv','COMPARISON.csv','COUNTS.csv'};
tables={T,GT,ET,QT,HT,PT,UT,VT,CT};for j=1:numel(files),writetable(tables{j},fullfile(work,files{j}),'WriteRowNames',j==9);end
fid=fopen(fullfile(work,'SCOPE.txt'),'w');fprintf(fid,['REV126 same-state input-decision replay, not closed loop.\n','All saved rows/actuator boxes preserved. H read from each paperHold.dt. P and 40/60 degree limits fixed to the two audited original logs; independently check angle rows. For changed P or limits use a separate audited replay.\n','A exact shipped solver + final raw residual gate. B raw nominal identity path then A. C exact base QP anchor + old bounds. D singleton interval + signed box, then narrower signed box if needed.\n','DecisionMs excludes MAT read, row reconstruction, evaluator, LP diagnosis and dense flow. Includes all attempted proofs and QPs, including failure. Not full CBF time.\n','Initial-invalid states cannot be certified by any candidate. A executes original ordering; B/C/D early reject. Compare initial-valid scope separately.\n','ReplayMatch requires success match and scaled input diff <=1e-5 on saved success. Disclose mismatches; no claims if baseline replay fails materially.\n','LP margins are numerical diagnostics, not physical impossibility or certificates. D reports last attempted local box. Dense angular integration is independent numerical check only.\n','No obstacle hold or recursive feasibility guarantee. No HLC/Sim/geometry/gain/rho changes.\n']);fclose(fid);
fid=fopen(fullfile(work,'INPUT_PATHS.txt'),'w');for i=1:2,fprintf(fid,'%s: %s\n',labels{i},paths{i});fprintf(fid,'Saved hold dt [s]: %s\n',mat2str(unique(periods{i}),16));end;fclose(fid);
files{end+1}='INPUT_PATHS.txt';files{end+1}='SCOPE.txt';output=fullfile(root,'CBF_ID3_INPUT_DECISION_REV126_RESULTS.zip');if isfile(output),delete(output);end;zip(output,files,work);fprintf('[REV126] %s\n',output);
end

function path=findlog126(request,root,label)
% Exact-name search only: never substitute a different flight or newest log.
request=char(request);
if isfile(request),[ok,at]=fileattrib(request);assert(ok);path=at.Name;return;end
[folder,stem,ext]=fileparts(request);name=[stem,ext];
if ~isempty(folder)
 candidate=fullfile(root,request);
 if isfile(candidate),[ok,at]=fileattrib(candidate);assert(ok);path=at.Name;return;end
 error('REV126:ExplicitLogMissing','%s log path not found: %s',label,request);
end
% Prefer the same root used by LOGGER, then script/current parent Data roots.
roots={fullfile(pwd,'Data'),fullfile(root,'Data')};
loggerPath=which('LOGGER');
if ~isempty(loggerPath),roots{end+1}=fullfile(fileparts(fileparts(fileparts(loggerPath))),'Data');end
for start={root,pwd}
 parent=start{1};
 for k=1:4
  roots{end+1}=fullfile(parent,'Data'); %#ok<AGROW>
  next=fileparts(parent);if strcmp(next,parent)||isempty(next),break;end;parent=next;
 end
end
roots=unique(roots,'stable');hits={};
if isfile(fullfile(root,name)),hits{end+1}=fullfile(root,name);end
for k=1:numel(roots)
 if ~isfolder(roots{k}),continue;end
 for sub={'Sim_data','Exp_data',''}
  candidate=fullfile(roots{k},sub{1},name);
  if isfile(candidate),hits{end+1}=candidate;end %#ok<AGROW>
 end
 % Also support nested Data layouts, still requiring the exact filename.
 d=dir(fullfile(roots{k},'**',name));
 for j=1:numel(d),if ~d(j).isdir,hits{end+1}=fullfile(d(j).folder,d(j).name);end;end %#ok<AGROW>
end
for k=1:numel(hits),[ok,at]=fileattrib(hits{k});if ok,hits{k}=at.Name;end;end
if ispc,[~,ii]=unique(lower(string(hits)),'stable');hits=hits(ii);else,hits=unique(hits,'stable');end
if numel(hits)==1,path=hits{1};return;end
if numel(hits)>1,error('REV126:AmbiguousLog','%s exact-name log occurs in multiple locations. Pass the intended absolute path:\n%s',label,strjoin(hits,newline));end
error('REV126:LogNotFound','%s log %s not found. Searched Data roots:\n%s\nPlace the exact log in Data/Sim_data or pass its absolute path.',label,name,strjoin(roots,newline));
end

function [r,a,e]=snapshot126(cr,cb,P,c)
x=double(cr.x(:));assert(numel(x)==19);x(1:4)=x(1:4)/norm(x(1:4));x(14:16)=x(14:16)/norm(x(14:16));
validateattributes(cb.paperHold.dt,{'numeric'},{'scalar','real','finite','positive'});raw=double(cb.nominalRaw(:));
a=struct('y',[x;cb.paperThrust0;cb.paperRate0],'P',P,'H',cb.paperHold.dt,'tz',double(cb.input(4)), 'S',double(cb.paperControlScale(:)),'W',double(cb.paperObjectiveWeight(:)), 'wn',[cb.paperNominalNuRaw;raw(2:3)],'lo',double(cb.paperInputLower(:)),'hi',double(cb.paperInputUpper(:)), 'o',struct('bodyDeg',40,'cableDeg',60));
r=struct();r.names=cellstr(string(cb.constraintNames(:)));r.A=double(cb.paperControlEffect);r.b=double(cb.nominalBarrierResiduals(:))-r.A*a.wn;r.stages=cb.paperAllStages(:);r.lower=[];
for j=1:numel(r.names),v=double(r.stages{j}(:));r.lower=[r.lower;v(1:end-1)];v(end)=r.b(j);r.stages{j}=v;end
assert(rel126(r.lower,cb.paperAllLowerStages)<1e-12,'REV126:LowerReplay');
assert(all(isfinite([a.y;a.wn;a.lo;a.hi;a.S;a.W;r.A(:);r.b;r.lower]))&&all(a.lo<=a.hi)&&all(a.S>0)&&all(a.W>0));
r0=anglefast119(a,zeros(3,1),c);ix=[find(strcmp(r.names,'BODY_TILT')),find(strcmp(r.names,'CABLE_TILT'))];assert(numel(ix)==2);
e=max([rel126(r.A(ix,:),r0.A),rel126(r.b(ix),r0.b),rel126(r.stages{ix(1)}(1:end-1),r0.stages{1}(1:end-1)),rel126(r.stages{ix(2)}(1:end-1),r0.stages{2}(1:end-1))]);
end
function e=rel126(x,y),e=max([0;abs(x(:)-y(:))./(1+abs(y(:)))]);end
function x=at126(a,k),if iscell(a),x=a{k};else,x=a(k);end,end
function ok=initial126(r),i=find(ismember(r.names,{'BODY_TILT','CABLE_TILT'}));ok=numel(i)==2&&all(cellfun(@(v)all(v(1:end-1)>=0),r.stages(i)));end
function sc=scale126(r,a),sc=max([abs(r.b),max(abs(r.A.*a.S.'),[],2),1e-12*ones(size(r.b))],[],2);end
function ok=baseOK126(r,a,w),ok=numel(w)==3&&all(isfinite(w))&&all(w>=a.lo&w<=a.hi)&&all(r.b+r.A*w>=-1e-8*scale126(r,a))&&all(r.b+r.A*w>=-1e-7);end
function o=empty126(),o=struct('w',nan(3,1),'ok',false,'nom',false,'status','UNSET','qpMs',0,'calls',0,'bounds',0,'pointCalls',0,'v',[NaN,NaN],'local',[]);end
function o=legacy126(r,a)
 [w,ok,ms,nom,~,d]=baseline126('solve',r,a);o=empty126();o.w=w;o.ok=ok;o.nom=nom;o.status=d.status;o.qpMs=ms;o.calls=d.iter;o.bounds=d.boundCalls;o.pointCalls=double(d.pointTried);o.v=[d.v(2),d.v(1)];o.local=d.local;
 if ok&&any(r.b+r.A*w< -1e-7),o.ok=false;o.status='OUTER_RAW_RESIDUAL';end
end
function [ok,v]=point126(r,a,c,w)
 [ok,v,sl]=pointnorm122(r,a,c,w);if ~ok,[ok,v]=pointsign123(r,a,c,w,v,sl);end
end
function o=run126(j,r,a,c,opt)
 if j==1,o=legacy126(r,a);return;end
 o=empty126();if ~initial126(r),o.status='ANGLE_INITIAL_SET';return;end
 % Exact nominal input, no divide/multiply roundtrip; lower flag remains legacy.
 bn=baseOK126(r,a,a.wn)&&all(r.b+r.A*a.wn>=-1e-10*scale126(r,a));
 if bn
  [yes,v]=point126(r,a,c,a.wn);o.pointCalls=1;
  if yes,o.w=a.wn;o.ok=true;o.nom=lower119(r);o.v=v;o.status='EXACT_NOM_POINT';return;end
 end
 if j==2
  pc=o.pointCalls;o=legacy126(r,a);o.pointCalls=o.pointCalls+pc;
  % Preserve certified A input, but a fallback nominal flag must refer to
  % the actual exact raw input, not the normalized comparison.
  o.nom=o.ok&&lower119(r)&&all(o.w==a.wn);
  return;
 end
 % Full original physical box: exact KKT shortcut or full basic QP.
 if bn,wb=a.wn;bok=true;
 else
  [wb,bok,ms,~,~,calls]=solve119(r,a,opt,2);o.qpMs=ms;o.calls=calls;
 end
 if ~bok||~baseOK126(r,a,wb),o.status='BASE_SOLVER_OR_RESIDUAL_REJECT';return;end
 if ~bn
  [yes,v]=point126(r,a,c,wb);o.pointCalls=o.pointCalls+1;
  if yes,o=accept126(o,r,a,wb,v,'BASE_OPT_POINT');return;end
 end
 if j==4
  % Fixed input interval proof; accepts the true basic optimum if certified.
  [rr,L,C,D,~]=tight120(r,a,c,wb,wb,[true,true]);o.bounds=o.bounds+1;
  [yes,v]=verify120(r,rr,wb,L,C,D,[true,true],a.H);
  if yes&&all(v>=0),o=accept126(o,r,a,wb,v,'BASE_OPT_SINGLETON');return;end
 end
 % C: original sufficient bounds, different center ONLY.
 % D: signed-body box envelope plus original cable bound; retry one smaller
 % box to reduce overestimation. Neither box is a physical input constraint.
 rad=[25;.15;.15];cc=c;if j==4,cc.guard=33;end
 factors=1;if j==4,factors=[1,.25];end
 for factor=factors
  lo=max(a.lo,wb-factor*rad);hi=min(a.hi,wb+factor*rad);
  [rr,L,C,D,~]=tight120(r,a,cc,lo,hi,[true,true]);o.bounds=o.bounds+1;
  o.local=struct('A',rr.A,'b',rr.b,'lo',lo,'hi',hi);aa=a;aa.lo=lo;aa.hi=hi;
  [w,ok,ms,~,~,calls]=solve119(rr,aa,opt,2);o.qpMs=o.qpMs+ms;o.calls=o.calls+calls;
  if ok
   [yes,v]=verify120(r,rr,w,L,C,D,[true,true],a.H);
   if yes&&baseOK126(r,a,w),o=accept126(o,r,a,w,v,'CERTIFIED_LOCAL');return;end
  end
 end
 o.status='SUFFICIENT_BOX_REJECT';
end
function o=accept126(o,r,a,w,v,status),o.w=w;o.ok=true;o.nom=lower119(r)&&all(w==a.wn);o.v=v;o.status=status;end
function [m,flag]=margin126(r,a,opt)
 % max min scaled row slack, independent of objective. Offline only.
 if isempty(r.b),m=inf;flag=1;return;end
 sc=scale126(r,a);A=(r.A.*a.S.')./sc;b=r.b./sc;
 [z,~,flag]=linprog([0;0;0;-1],[-A,ones(size(b))],b,[],[],[a.lo./a.S;-inf],[a.hi./a.S;inf],opt);
 m=NaN;if flag>0&&numel(z)==4,m=z(4);end
end
function v=dense126(a,c,w)
 [~,X]=ode45(@(s,x)angular126(s,x,a,w),linspace(0,a.H,33),a.y,odeset('RelTol',1e-10,'AbsTol',1e-12));v=inf(1,7);
 for i=1:size(X,1)
  b=a;b.y=X(i,:).';b.y(1:4)=b.y(1:4)/norm(b.y(1:4));b.y(14:16)=b.y(14:16)/norm(b.y(14:16));r=anglefast119(b,w,c);
  % r.stages ends are actual evaluation at w (not affine zero bias).
  q=b.y(14:16);qd=cross(b.y(17:19),q);R=rot119(b.y(1:4));
  tension=a.P.mL*(a.P.m*a.P.cableL*dot(qd,qd)-b.y(20)*dot(q,R(:,3)))/(a.P.m+a.P.mL);
  v=min(v,[r.stages{1}(1),r.stages{2}(3),r.stages{1}(end),r.stages{2}(end),r.h(1),r.h(2),tension]);
 end
end
function dx=angular126(~,x,a,w)
 Q=x(1:4);om=x(5:7);q=x(14:16);ol=x(17:19);R=rot119(Q/norm(Q));f=x(20)*R(:,3);J=a.P.J;
 dx=zeros(21,1);dx(1:4)=.5*[-dot(Q(2:4),om);Q(1)*om+cross(Q(2:4),om)];dx(5:7)=([w(2:3);a.tz]-cross(om,J.*om))./J;
 dx(14:16)=cross(ol,q);dx(17:19)=-cross(q,f)/(a.P.m*a.P.cableL);dx(20:21)=[x(21);w(1)];
 % Translation is dynamically decoupled from the angular subsystem; frozen
 % coordinates unused by anglefast119. No claim of obstacle flow validation.
end
function p=stats126(x)
 if isempty(x),p=[NaN,NaN,NaN,NaN,0,0];return;end;x=sort(x(:));i=1+.95*(numel(x)-1);p=[mean(x),median(x),x(floor(i))+(i-floor(i))*(x(ceil(i))-x(floor(i))),max(x),nnz(x>3),nnz(x>25)];
end
function t=tab126(x,n),if isempty(x),x=cell(0,numel(n));end;t=cell2table(x,'VariableNames',n);end

function varargout=baseline126(action,varargin)
% Sampled-data angle safety constraints (SIGNED_ONEPASS, guard=32).
% Fixed candidate coefficients and input box radius; exact original non-angle rows.
% No numerical prediction. Angle rows come from the generated evaluator. Simulation only.
% Binary64 padding is not a directed-rounding proof; no recursive feasibility.
switch char(action)
 case 'solve'
  r=varargin{1};a=varargin{2};c=cfg124();
  persistent opt;if isempty(opt),opt=optimoptions('quadprog','Display','off','ConstraintTolerance',1e-10);end
  [w,ok,qp,nom,res,d]=solveguard119(r,a,opt,c);
  % Guard initial angle set separately; other lower rows keep legacy recovery semantics.
  j=find(strcmp(r.names,'BODY_TILT'));k=find(strcmp(r.names,'CABLE_TILT'));
  d.angleInitialOK=all([r.stages{j}(1:end-1);r.stages{k}(1:end-1)]>=0);
  if ~d.angleInitialOK,ok=false;d.status='CERT_REJECT_ANGLE_INITIAL_SET';end
  if ok
   sc=max([abs(r.b),max(abs(r.A.*a.S.'),[],2),1e-12*ones(size(r.b))],[],2);
   ok=all(isfinite(w))&&all(w>=a.lo&w<=a.hi)&&all(r.b+r.A*w>=-1e-8*sc)&&all(isfinite(d.v(1:2)))&&all(d.v(1:2)>=0);
   if ~ok,d.status='CERT_REJECT_FINAL_CHECK';end
  end
  varargout={w,ok,qp,nom,res,d};
 otherwise,error('CBF_REAL_ANGLE_SD:Action','Unknown action.');
end
end

function q=lower119(r),q=all(r.lower>=-1e-10);end

function R=rot119(Q)
 a=Q(1);b=Q(2);c=Q(3);d=Q(4);R=[a*a+b*b-c*c-d*d,2*(b*c-a*d),2*(b*d+a*c);2*(b*c+a*d),a*a-b*b+c*c-d*d,2*(c*d-a*b);2*(b*d-a*c),2*(c*d+a*b),a*a-b*b-c*c+d*d];
end

function [w,ok,ms,nom,res,calls]=solve119(r,a,opt,useProj)
 if nargin<4,useProj=false;end
 tt=tic;calls=0;S=a.S;z0=a.wn./S;lo=a.lo./S;hi=a.hi./S;A=r.A.*S.';b=r.b;w=nan(3,1);ok=false;res=NaN;
 sc=max([abs(b),max(abs(A),[],2),1e-12*ones(size(b))],[],2);A=A./sc;b=b./sc;zb=min(hi,max(lo,z0));nom=lower119(r)&&all(z0>=lo&z0<=hi)&&all(A*z0+b>=-1e-10);
 if any(b+sum(max(A.*lo.',A.*hi.'),2)<-1e-10),ms=1000*toc(tt);return;end
 if all(A*zb+b>=-1e-10),z=zb;flag=1;
 else
  flag=0;z=nan(3,1);
  if useProj==2
   [zp,ord]=project122(A,b,lo,hi,z0,a.W);if ord>0,z=zp;flag=1;end
  elseif useProj
   % Exact weighted projection on a single halfspace. If feasible for ALL
   % rows and the box, this is also the full QP minimizer (real arithmetic).
   G=A./a.W(:).';den=sum(A.*G,2);v=-(A*z0+b);ix=find(v>0&den>0);
   if ~isempty(ix)
    [~,i]=max(v(ix)./sqrt(den(ix)));j=ix(i);zp=z0+(v(j)/den(j))*G(j,:).';
    if all(zp>=lo&zp<=hi)&&all(A*zp+b>=-1e-10),z=zp;flag=1;end
   end
  end
  if flag==0,calls=1;[z,~,flag]=quadprog(diag(a.W),-a.W.*z0,-A,b,[],[],lo,hi,[],opt);end
 end
 if flag>0&&numel(z)==3&&all(isfinite(z)),z=min(hi,max(lo,z));res=min(A*z+b);ok=res>=-1e-8;if ok,w=S.*z;end,end
 ms=1000*toc(tt);
end

function [w,ok,qp,nom,res,d]=solveguard119(r,a,opt,c)
 d=struct('base',false,'status','BASE_ONLY','ms',0,'iter',0,'v',nan(1,6),'fastPoint',false,'pointTried',false,'boundCalls',0,'pointMin',nan(1,2),'baseProjectionOrder',0,'local',[],'intervalCalls',0,'signedPointUsed',false,'bodyTaylorBox',false,'cableUniformBox',false);
 if c.guard==0,[w,ok,qp,nom,res]=solve119(r,a,opt);d.base=ok;return;end
 tm=tic;qp=0;w=nan(3,1);ok=false;nom=false;res=NaN;
 d.status='CERT_REJECT_BASE_ROWS';
 sc=max([abs(r.b),max(abs(r.A.*a.S.'),[],2),1e-12*ones(size(r.b))],[],2);
 d.base=all(r.b+sum(max(r.A.*a.lo.',r.A.*a.hi.'),2)>=-1e-10*sc);
 if ~d.base,d.ms=1000*toc(tm);return;end
 x=min(a.hi,max(a.lo,a.wn));protect=[true,true];if c.guard==14,protect(1)=false;end
 % An optimizer of the *base* QP which also has a mathematical hold
 % certificate is necessarily optimal for the more restricted problem.
 xp=nan(3,1);ord=0;
 if c.guard>=27
  [zp,ord]=project122((r.A.*a.S.')./sc,r.b./sc,a.lo./a.S,a.hi./a.S,a.wn./a.S,a.W);
  d.baseProjectionOrder=ord;
  if ord>0
   xp=min(a.hi,max(a.lo,a.S.*zp));
   if all(r.b+r.A*xp>=-1e-10*sc)
    d.pointTried=true;[yes,val,sl]=pointnorm122(r,a,c,xp);
    if c.guard>=31 && ~yes
     [yes,val,sl,d.signedPointUsed]=pointsign123(r,a,c,xp,val,sl);
    end
    d.pointMin=val;
    if yes
     w=xp;ok=true;nom=lower119(r)&&all(a.wn==w);res=min((r.b+r.A*w)./sc);
     d.fastPoint=true;if all(w==x),d.status='CERT_NOMINAL';else,d.status='CERT_QP';end
     d.v=[val(2),val(1),sl(2),sl(1),0,min(val)];d.ms=1000*toc(tm);return;
    end
   else,xp(:)=NaN;ord=0;end
  end
 end
 % If the exact base candidate was already tested, the one-pass candidates
 % intentionally omit the extra singleton interval proof. This changes the
 % sufficient set; baseline 31 retains it to measure the loss/gain.
 if all(r.b+r.A*x>=-1e-10*sc)&&~(c.guard>=32&&d.pointTried)
  [rr,L,C,D,meta]=tight120(r,a,c,x,x,protect);d.boundCalls=d.boundCalls+1;d.intervalCalls=d.intervalCalls+meta(1);
  [yes,val,sl]=verify120(r,rr,x,L,C,D,protect,a.H);
  if yes
   w=x;ok=true;nom=lower119(r)&&all(a.wn==x);res=min((r.b+r.A*w)./sc);d.status='CERT_NOMINAL';d.v=[val(2),val(1),sl(2),sl(1),0,min(val(protect))];d.ms=1000*toc(tm);return;
  end
 end
 if c.guard==11,lo=a.lo;hi=a.hi;else
  % Fixed, inexpensive row projections to choose exploration centre, NOT QP.
  % They only select a local box; they do not assert feasibility.
  if c.guard==30&&ord>0&&all(isfinite(xp))
   x=xp; % exact base optimizer anchor; omit all three heuristic sweeps
  else
   xx=x./a.S;lb=a.lo./a.S;ub=a.hi./a.S;A=r.A.*a.S.';W=a.W(:);
   for k=1:3
    for j=1:numel(r.b)
     v=r.b(j)+A(j,:)*xx;g=A(j,:).'./W;den=A(j,:)*g;
     if v<0&&den>0,xx=min(ub,max(lb,xx-v*g/den));end
    end
   end
   x=xx.*a.S;
  end
  rad=[25;.15;.15];if c.guard==13||c.guard==14,rad=[100;.4;.4];end
  lo=max(a.lo,x-rad);hi=min(a.hi,x+rad);
 end
 [rr,L,C,D,meta]=tight120(r,a,c,lo,hi,protect);d.boundCalls=d.boundCalls+1;
 d.intervalCalls=d.intervalCalls+meta(1);d.bodyTaylorBox=logical(meta(2));d.cableUniformBox=logical(meta(3));aa=a;aa.lo=lo;aa.hi=hi;
 d.local=struct('A',rr.A,'b',rr.b,'lo',lo,'hi',hi);
 proj=double(c.guard==25||c.guard==26);if c.guard>=27,proj=2;end
 [w,ok,qp,nom,res,ncalls]=solve119(rr,aa,opt,proj);d.iter=ncalls;
 d.status='CERT_REJECT_TIGHTENED_ROWS';d.v(5)=hi(1)-lo(1);
 if ok
  [ok,val,sl]=verify120(r,rr,w,L,C,D,protect,a.H);
  d.v=[val(2),val(1),sl(2),sl(1),hi(1)-lo(1),min(val(protect))];
  if ok,d.status='CERT_QP';else,d.status='CERT_REJECT_POSTCHECK';end
 end
 if ~ok,w=nan(3,1);nom=false;res=NaN;end
 d.ms=max(0,1000*toc(tm)-qp);
end

function [rr,L,C,D,meta]=tight120(r,a,c,lo,hi,protect)
 % L is a hold-chord slope lower row (legacy: pointwise Fdot bound; signed method: may use signed Taylor chord).
 C=lo+(hi-lo)/2;D=max(C-lo,hi-C);
 meta=[1,0,0];
 if c.guard<21,L=slopelower120(a,c,C,D);
 elseif c.guard>=33,[L,meta]=hybridbox123(r,a,c,C,D);
 else,cc=c;if c.guard>=31,cc.guard=27;end;L=slopelower121(a,cc,C,D);end
 rr=r;
 names={'BODY_TILT','CABLE_TILT'};
 for i=1:2
  if ~protect(i),continue;end
  j=find(strcmp(r.names,names{i}));ix=D>0;
  sr=max([abs(r.b(j)),abs(r.A(j,:).*a.S.'),1e-12]);rr.b(j)=rr.b(j)-5e-8*sr;
  for m=1:size(L,3)
   slope=zeros(1,3);slope(ix)=L(i,find(ix)+1,m)./D(ix).';
   ar=r.A(j,:)+a.H*slope;br=r.b(j)+a.H*(L(i,1,m)-slope*C);
   se=max([abs(br),abs(ar.*a.S.'),1e-12]);
   rr.A(end+1,:)=ar;rr.b(end+1,1)=br-5e-8*se;
  end
 end
end

function [ok,val,sl]=verify120(r,rr,w,L,C,D,protect,H)
 val=nan(1,2);sl=nan(1,2);z=zeros(3,1);ix=D>0;z(ix)=(w(ix)-C(ix))./D(ix);
 ok=all(abs(z)<=1)&&all(w(~ix)==C(~ix));names={'BODY_TILT','CABLE_TILT'};
 for i=1:2
  if ~protect(i),continue;end
  j=find(strcmp(r.names,names{i}));f=r.b(j)+r.A(j,:)*w;sl(i)=min(reshape(L(i,1,:),[],1)+reshape(L(i,2:4,:),3,[]).'*z);val(i)=min(f,f+H*sl(i));ok=ok&&isfinite(val(i))&&val(i)>=0;
 end
 % All original non-angle rows still enforced with original QP tolerance.
 ok=ok&&all(isfinite(rr.A*w+rr.b));
end

function [z,ord]=project122(A,b,lo,hi,z0,W)
% Exact real-arithmetic KKT candidate for weighted Euclidean projection.
% Box faces included as halfspaces. A,b already row-scaled. No optimizer
% call. At most four two-row candidates; return failure for normal QP.
z=nan(3,1);ord=0;W=W(:);sw=sqrt(W);zb=min(hi,max(lo,z0));
if all(A*zb+b>=-1e-10),z=zb;ord=1;return;end
G=[A;eye(3);-eye(3)];d=[b;-lo;hi];
G=G./sw.';d=d+[A;eye(3);-eye(3)]*z0;
n=sqrt(sum(G.^2,2));valid=n>0;
if any(~valid&d< -1e-10),return;end
G=G(valid,:)./n(valid);d=d(valid)./n(valid);
[v,j]=max(-d);if isempty(v)||v<=0,return;end
p=v*G(j,:).';[yes,zz]=projectcheck122(p,z0,sw,A,b,lo,hi);
if yes,z=zz;ord=2;return;end
% Any pair with positive multipliers and feasible full solution satisfies KKT.
viol=-(G*p+d);viol(j)=-inf;[~,ix]=sort(viol,'descend');
for k=1:min(4,numel(ix))
 i=ix(k);if viol(i)<=0,break;end
 B=G([j,i],:);Gram=B*B.';if rcond(Gram)<1e-12,continue;end
 lam=Gram\(-d([j,i]));if any(lam<0),continue;end
 p=B.'*lam;[yes,zz]=projectcheck122(p,z0,sw,A,b,lo,hi);
 if yes,z=zz;ord=3;return;end
end
end

function [yes,z]=projectcheck122(p,z0,sw,A,b,lo,hi)
z=z0+p./sw;tol=32*eps(max(1,max(abs([lo;hi;z]))));
yes=all(isfinite(z))&&all(z>=lo-tol&z<=hi+tol);
if yes,z=min(hi,max(lo,z));yes=all(A*z+b>=-1e-10);end
end

function [ok,val,sl]=pointnorm122(r,a,c,w)
% Fast sufficient test for a single held input. All quantities below are
% analytic norm bounds on [0,H], not a predicted state. Exact model/unit
% rotation and cable assumed; conservative binary64 padding, not formal IA.
y=a.y;P=a.P;H=a.H;J=P.J;ml=P.m*P.cableL;Tr=ml/(2*c.cL);
om0=y(5:7);tau=[w(2:3);a.tz];R=rot119(y(1:4));b0=R(:,3);q0=y(14:16);ol0=y(17:19);
[tl,th,dl,dh]=thrusttube122(y(20),y(21),H,w(1),w(1));
Tm=min(20,max(abs([tl,th])));Td=max(abs([dl,dh]));
% ||omega|| bound from Euler kinetic energy. Component gyro products
% satisfy |omega_i*omega_j|<=O^2/2; derivative product bound <=2 O Od.
O=(sqrt(sum(J.*om0.^2))+H*sqrt(sum(tau.^2./J)))/sqrt(min(J));
O=O+128*eps(max(1,O));g=([J(2)-J(3);J(3)-J(1);J(1)-J(2)])./J;
Od=norm(tau./J)+norm(g)*O^2/2;Od=Od+128*eps(max(1,Od));
Odd=2*norm(g)*O*Od;Ot=min(O,norm(om0(1:2))+H*Od);
B1=Ot;B2=O*Ot+Od;B3=O*B2+2*Od*Ot+O*Od+Odd;
F1=Td+Tm*B1;F2=abs(w(1))+2*Td*B1+Tm*B2;
F3=3*abs(w(1))*B1+3*Td*B2+Tm*B3;
% ||qdot|| <= ||omega_L||. Tighten with initial force/cable angle.
f0=y(20)*b0;olD=Tm/ml;OL=norm(ol0)+H*olD;
olD=min(olD,(norm(cross(q0,f0))+H*(OL*Tm+F1))/ml);OL=min(OL,norm(ol0)+H*olD);
V=OL;Ac=olD+OL*V;olDD=(V*Tm+F1)/ml;
Je=olDD+2*olD*V+OL*Ac;olDDD=(Ac*Tm+2*V*F1+F2)/ml;
Sn=olDDD+3*olDD*V+3*olD*Ac+OL*Je;
% Initial values for tighter norm bounds, using original angular equations.
v0=cross(ol0,q0);old0=-cross(q0,f0)/ml;ac0=cross(old0,q0)+cross(ol0,v0);
od0=(tau-cross(om0,J.*om0))./J;bd0=R*cross(om0,[0;0;1]);
bdd0=R*(cross(om0,cross(om0,[0;0;1]))+cross(od0,[0;0;1]));
fd0=y(21)*b0+y(20)*bd0;fdd0=w(1)*b0+2*y(21)*bd0+y(20)*bdd0;
oldd0=-(cross(v0,f0)+cross(q0,fd0))/ml;je0=cross(oldd0,q0)+2*cross(old0,v0)+cross(ol0,ac0);
z0=f0/Tr-[0;0;1]-c.kap*v0;zd0=fd0/Tr-c.kap*ac0;zdd0=fdd0/Tr-c.kap*je0;
e0=zd0-v0/c.mu+c.kb*z0;ed0=zdd0-ac0/c.mu+c.kb*zd0;
Zdd=F2/Tr+c.kap*Je;Zddd=F3/Tr+c.kap*Sn;
Zd=min(F1/Tr+c.kap*Ac,norm(zd0)+H*Zdd);
Z=min(Tm/Tr+1+c.kap*V,norm(z0)+H*Zd);
Edd=Zddd+Je/c.mu+c.kb*Zdd;
Ed=min(Zdd+Ac/c.mu+c.kb*Zd,norm(ed0)+H*Edd);
Ee=min(Zd+V/c.mu+c.kb*Z,norm(e0)+H*Ed);
% -Fdot <= M follows termwise from Cauchy-Schwarz; positive g terms
% are discarded only in the lower bound, not from the barrier or dynamics.
MQ=B2+2*c.cQ*(Od^2+Ot*Odd)+c.kQ*(B1+2*c.cQ*Ot*Od);
ML=2*c.kap*V*Ac+2*c.mu*c.kb*Z*Zd+c.mu*(Zd*Ee+Z*Ed)+c.kb*c.mu*Z*Ee+c.nuB*(Ed^2+Ee*(Edd+c.kb*Ed));
M=[MQ,ML];M=M+256*eps(max(1,M));
% Exact invariant pure-yaw case: transverse angular rate and torque zero
% imply b3 constant and BQ constant; no artificial negative slope needed.
if all(om0(1:2)==0)&&all(w(2:3)==0),M(1)=0;end
j=[find(strcmp(r.names,'BODY_TILT'),1),find(strcmp(r.names,'CABLE_TILT'),1)];
f=(r.b(j)+r.A(j,:)*w).';sl=-M;val=min(f,f+H*sl);
sc=max([abs(r.b(j)),max(abs(r.A(j,:).*a.S.'),[],2),1e-12*ones(2,1)],[],2).';
margin=5e-8*sc;if M(1)==0,margin(1)=0;end
ok=all(isfinite(val))&&all(val>=margin)&&all(w>=a.lo&w<=a.hi);
end

function [yes,val,sl,used]=pointsign123(r,a,c,w,val,sl)
% Existing point norm certificate remains valid. Only spend extra work if
% the cable has already passed and the body is the blocker. Same held input.
j=[find(strcmp(r.names,'BODY_TILT'),1),find(strcmp(r.names,'CABLE_TILT'),1)];
f=(r.b(j)+r.A(j,:)*w).';sc=max([abs(r.b(j)),max(abs(r.A(j,:).*a.S.'),[],2),1e-12*ones(2,1)],[],2).';
margin=5e-8*sc;if sl(1)==0,margin(1)=0;end
used=false;
if val(2)>=margin(2)&&val(1)<margin(1)
 L=bodytaylor123(a,c,w,zeros(3,1));st=min(reshape(L(1,1,:),[],1));
 v=min(f(1),f(1)+a.H*st);
 if v>val(1),val(1)=v;sl(1)=st;used=true;end
end
yes=all(isfinite(val))&&all(val>=margin)&&all(w>=a.lo&w<=a.hi);
end

function L=bodytaylor123(a,c,C,D)
% For ALL held inputs w=C+D.*xi, |xi|<=1, construct an affine-envelope
% lower bound on Fdot(0) - H*M2/2, M2>=sup |Fddot| on the entire hold.
% F(s)>=F(0)+s*(Fdot(0)-H*M2/2) by the Taylor integral remainder.
% NOT a pointwise bound on Fdot(s). No state integration.
y=a.y;J=a.P.J;H=a.H;o=y(5:7);R=rot119(y(1:4));ez=[0;0;1];
t=[C(2:3);a.tz];tm=abs(t)+[D(2:3);0];
g=(J([2 3 1])-J([3 1 2]))./J;
if all(o(1:2)==0)&&all(tm(1:2)==0),L=zeros(1,4,8);return;end
O=(sqrt(sum(J.*o.^2))+H*sqrt(sum(tm.^2./J)))/sqrt(min(J));O=O+128*eps(max(1,O));
Od=norm(tm./J)+norm(g)*O^2/2;Od=Od+128*eps(max(1,Od));
Odd=2*norm(g)*O*Od;Ot=min(O,norm(o(1:2))+H*Od);Ot=Ot+128*eps(max(1,Ot));
Oddd=2*norm(g)*(O*Odd+Od^2);
B1=Ot;B2=O*Ot+Od;B3=O*B2+2*Od*Ot+O*Od+Odd;
M2=B3+2*c.cQ*(3*Od*Odd+Ot*Oddd)+c.kQ*(B2+2*c.cQ*(Od^2+Ot*Odd));
M2=M2+512*eps(max(1,M2));
% Initial angular acceleration affine in xi. Initial angular jerk also
% affine, because omega is fixed and torque held. Only square term is odxy.
od=t./J+g.*o([2 3 1]).*o([3 1 2]);K=zeros(3,3);K(1,2)=D(2)/J(1);K(2,3)=D(3)/J(2);
odd=g.*(od([2 3 1]).*o([3 1 2])+o([2 3 1]).*od([3 1 2]));
Kodd=g.*(K([2 3 1],:).*o([3 1 2])+o([2 3 1]).*K([3 1 2],:));
bd=R*cross(o,ez);bdd=R*(cross(o,cross(o,ez))+cross(od,ez));
Kb=R*[K(2,:);-K(1,:);zeros(1,3)];
cq2=2*c.cQ;
f0=bdd(3)-cq2*(dot(od(1:2),od(1:2))+dot(o(1:2),odd(1:2)))+c.kQ*(bd(3)-cq2*dot(o(1:2),od(1:2)));
lin=Kb(3,:)-cq2*(2*od(1:2).'*K(1:2,:)+o(1:2).'*Kodd(1:2,:)+c.kQ*o(1:2).'*K(1:2,:));
% K has orthogonal columns: negative squares bounded by -q_j*abs(xi_j).
pen=cq2*sum(K(1:2,:).^2,1);b=f0-H*M2/2;
% Padding for practical floating evaluation; not formal directed rounding.
pad=512*eps(max([1,abs(b),abs(f0),sum(abs(lin)),sum(pen),M2]));b=b-pad;
persistent signs;if isempty(signs),signs=2*(dec2bin(0:7,3)-'0')-1;end
L=zeros(1,4,8);for k=1:8,L(1,:,k)=[b,lin+signs(k,:).*pen];end
end

function [l,h,dl,dh]=thrusttube122(T,Td,H,ul,uh)
% For s>=0, T(s,u) monotonically increases with u. Exact real-arithmetic
% extrema of two endpoint quadratics, including the stationary time.
vl=[T,T+H*Td+.5*H^2*ul];vh=[T,T+H*Td+.5*H^2*uh];
if ul~=0,s=-Td/ul;if s>0&&s<H,vl(end+1)=T+s*Td+.5*s^2*ul;end,end
if uh~=0,s=-Td/uh;if s>0&&s<H,vh(end+1)=T+s*Td+.5*s^2*uh;end,end
p=64*eps(max([1,abs(T),abs(H*Td),abs(H^2*ul),abs(H^2*uh)]));
l=min(vl)-p;h=max(vh)+p;pd=64*eps(max([1,abs(Td),abs(H*ul),abs(H*uh)]));
dl=min(Td,Td+H*ul)-pd;dh=max(Td,Td+H*uh)+pd;
end

function L=slopelower121(a,c,C,D)
 % Exact real-arithmetic interval enclosure of Fdot for both angles.
 % Each array is n x (1 or 4) x 2: constant/affine coefficients, lower/upper.
 % Affine independent variables z in [-1,1]^3; multiply only by state-only terms.
 P=a.P;H=a.H;y=a.y;J=iv121(P.J);ji=recip121(J);gyro=mul121(ji,sub121(J([2 3 1],:,:),J([3 1 2],:,:)));mi=recip121(mul121(iv121(P.m),iv121(P.cableL)));
 % Tref as defined in REV119 backrow, fixed for this hold.
 Tref=P.m*P.cableL/(2*c.cL);fi=recip121(iv121(Tref));
 % Physical tube: energy bound for angular speed, unit q/R, thrust in [0,20].
 ta=[abs(C(2:3))+D(2:3);abs(a.tz)];
 O=(sqrt(sum(P.J.*y(5:7).^2))+H*sqrt(sum(ta.^2./P.J)))/sqrt(min(P.J));
 O=O+64*eps(max(1,O));
 R0=rot119(y(1:4));om0=y(5:7);q0=y(14:16);ol0=y(17:19);
 si=range121(0,H);s2=mul121(iv121(.5),mul121(si,si));
 U=aff121(C,D);nu=U(1,:,:);tau=cat(1,U(2:3,:,:),affconst121(iv121(a.tz)));
 ur=rangeaff121(U);T=add121(iv121(y(20)),add121(mul121(si,iv121(y(21))),mul121(s2,ur(1,:,:))));T=inter121(T,range121(0,20));
 Td=add121(iv121(y(21)),mul121(si,ur(1,:,:)));
 if c.guard>=28
  [tl,th,dl,dh]=thrusttube122(y(20),y(21),H,ur(1,1,1),ur(1,1,2));
  T=inter121(T,range121(max(0,tl),min(20,th)));Td=inter121(Td,range121(dl,dh));
 end
 Tm=max(abs(T(:)));ml=P.m*P.cableL;oldMax=Tm/ml;OL=norm(ol0)+H*oldMax;OL=OL+64*eps(max(1,OL));
 if c.guard>=28
  F1=max(abs(Td(:)))+Tm*O;
  % Both bounds hold on the same full interval; no numerical prediction.
  crossBound=(norm(cross(q0,y(20)*R0(:,3)))+H*(OL*Tm+F1))/ml;
  crossBound=crossBound+128*eps(max(1,crossBound));oldMax=min(oldMax,crossBound);
  OL=min(OL,norm(ol0)+H*oldMax+128*eps(max(1,OL)));
 end
 odmax=ta./P.J+abs([P.J(3)-P.J(2);P.J(1)-P.J(3);P.J(2)-P.J(1)])./P.J*O^2/2;odmax=odmax+64*eps(max(1,odmax));
 om=inter121(add121(iv121(om0),mul121(si,range121(-odmax,odmax))),range121(-O*ones(3,1),O*ones(3,1)));
 % Enclose initial floating point rotation (mathematical exact unit state assumed).
 R0i=range121(R0(:)-16*eps,R0(:)+16*eps);Rspan=H*O*ones(9,1);
 if c.guard>=28
  omm=max(abs(om(:,:,1)),abs(om(:,:,2)));rs=H*min(O,sqrt(omm([2 3 1]).^2+omm([3 1 2]).^2));rs=rs+128*eps(max(1,rs));Rspan=repelem(rs,3);
 end
 R=inter121(add121(R0i,range121(-Rspan,Rspan)),range121(-ones(9,1),ones(9,1)));
 q=inter121(add121(iv121(q0),range121(-H*OL*ones(3,1),H*OL*ones(3,1))),range121(-ones(3,1),ones(3,1)));
 if c.guard>=28,olspan=H*oldMax;else,olspan=H*Tm/(P.m*P.cableL);end
 ol=add121(iv121(ol0),range121(-olspan*ones(3,1),olspan*ones(3,1)));
 % Two fixed enclosure contractions (not numerical time steps). If X is a
 % valid tube then x0+[0,H]*f(X,U) is also one. Intersect valid tubes.
 nContract=2;if c.guard==24||c.guard>=26,nContract=1;end
 for it=1:nContract
  od=gyro121(om,urTau121(ur,a.tz),ji,gyro);
  rd=cat(1,mat121(R,cross121(om,iv121([1;0;0]))),mat121(R,cross121(om,iv121([0;1;0]))),mat121(R,cross121(om,iv121([0;0;1]))));
  qd=cross121(ol,q);old=neg121(mul121(mi,cross121(q,mul121(T,R(7:9,:,:)))));
  om=inter121(om,add121(iv121(om0),mul121(si,od)));R=inter121(R,add121(R0i,mul121(si,rd)));
  q=inter121(q,add121(iv121(q0),mul121(si,qd)));ol=inter121(ol,add121(iv121(ol0),mul121(si,old)));
 end
 % Derivatives of body axis and cable, with constant held torque and ddT.
 e3=iv121([0;0;1]);od=gyro121(om,tau,ji,gyro);
 odd=mul121(gyro,add121(mul121(od([2 3 1],:,:),om([3 1 2],:,:)),mul121(om([2 3 1],:,:),od([3 1 2],:,:))));
 t1=cross121(om,e3);t2=add121(cross121(om,t1),cross121(od,e3));
 t3=add121(cross121(om,t2),add121(cross121(od,t1),add121(cross121(om,cross121(od,e3)),cross121(odd,e3))));
 b=R(7:9,:,:);bd=mat121(R,t1);bdd=mat121(R,t2);bddd=mat121(R,t3);
 f=mul121(T,b);fd=add121(mul121(Td,b),mul121(T,bd));
 fdd=add121(mul121(nu,b),add121(mul121(iv121(2),mul121(Td,bd)),mul121(T,bdd)));
 fddd=add121(mul121(iv121(3),add121(mul121(nu,bd),mul121(Td,bdd))),mul121(T,bddd));
 v=cross121(ol,q);old=neg121(mul121(mi,cross121(q,f)));
 ac=add121(cross121(old,q),cross121(ol,v));oldd=neg121(mul121(mi,add121(cross121(v,f),cross121(q,fd))));
 jerk=add121(cross121(oldd,q),add121(mul121(iv121(2),cross121(old,v)),cross121(ol,ac)));
 olddd=neg121(mul121(mi,add121(cross121(ac,f),add121(mul121(iv121(2),cross121(v,fd)),cross121(q,fdd)))));
 snap=add121(cross121(olddd,q),add121(mul121(iv121(3),add121(cross121(oldd,v),cross121(old,ac))),cross121(ol,jerk)));
 % FQdot = BQddot + kQ*BQdot. Negative squares bounded by secant.
 cq2=iv121(2*c.cQ);omxy=om(1:2,:,:);odxy=od(1:2,:,:);
 BQd=sub121(bd(3,:,:),mul121(cq2,dot121(omxy,odxy)));
 if c.guard==29,nq=negsqcenter122(odxy);else,nq=negsq121(odxy);end
 BQdd=add121(sub121(bdd(3,:,:),mul121(cq2,dot121(omxy,odd(1:2,:,:)))),mul121(cq2,nq));
 FQd=add121(BQdd,mul121(iv121(c.kQ),BQd));
 % Backstep E, z, e. These formulas are the exact derivatives of REV119.
 z=sub121(sub121(mul121(fi,f),e3),mul121(iv121(c.kap),v));
 zd=sub121(mul121(fi,fd),mul121(iv121(c.kap),ac));
 zdd=sub121(mul121(fi,fdd),mul121(iv121(c.kap),jerk));
 zddd=sub121(mul121(fi,fddd),mul121(iv121(c.kap),snap));
 mui=recip121(iv121(c.mu));kb=iv121(c.kb);mu=iv121(c.mu);nb=iv121(c.nuB);
 ee=add121(sub121(zd,mul121(mui,v)),mul121(kb,z));
 ed=add121(sub121(zdd,mul121(mui,ac)),mul121(kb,zd));
 edd=add121(sub121(zddd,mul121(mui,jerk)),mul121(kb,zdd));
 % Exact cancellation on |q|=1, q dot v=0: Ed = v dot (f/Tref-e3).
 if c.guard==21
  fn=sub121(mul121(fi,f),e3);
  Ed=dot121(v,fn);Edd=add121(dot121(ac,fn),dot121(v,mul121(fi,fd)));
  Bd=sub121(sub121(Ed,mul121(mu,dot121(z,zd))),mul121(nb,dot121(ee,ed)));
  Bdd=add121(sub121(Edd,mul121(mu,add121(dot121(zd,zd),dot121(z,zdd)))),mul121(nb,sub121(negsq121(ed),dot121(ee,edd))));
  FLd=add121(Bdd,mul121(kb,Bd));
 else
  % Bdot = g - nuB * e dot ed, with g=kap*v^2+mu*kb*z^2-mu*z dot e.
  % Fdot = gdot+kb*g -nuB*(ed^2+e dot (edd+kb*ed)).
  g=sub121(add121(mul121(iv121(c.kap),dot121(v,v)),mul121(mul121(mu,kb),dot121(z,z))),mul121(mu,dot121(z,ee)));
  gd=sub121(add121(mul121(iv121(2*c.kap),dot121(v,ac)),mul121(iv121(2*c.mu*c.kb),dot121(z,zd))),mul121(mu,add121(dot121(zd,ee),dot121(z,ed))));
  if c.guard==29,nl=negsqcenter122(ed);else,nl=negsq121(ed);end
  FLd=add121(add121(gd,mul121(kb,g)),mul121(nb,sub121(nl,dot121(ee,add121(edd,mul121(kb,ed))))));
 end
 if c.guard>=23&&any(D>0),L=cat(1,signrows121(FQd),signrows121(FLd));else,L=[robust121(FQd);robust121(FLd)];end
 assert(all(isfinite(L(:))),'CBF_REAL_ANGLE_SD:BoundNonfinite');
end

function b=negsqcenter122(a)
% a = a0 + sum aj*zj, |zj|<=1. For fixed actual coefficients,
% (sum aj*zj)^2 <= (sum Mj)*sum Mj*|zj|, Mj>=|aj|.
% Use lower constant -max(a0^2); retain affine cross term and absorb the
% |zj| penalty by widening each interval coefficient symmetrically.
a=affconstif121(a);ac=a(:,1,:);aj=a(:,2:4,:);
M=max(abs(aj(:,:,1)),abs(aj(:,:,2)));S=sum(M,2);S=S+8*eps(max(1,S));
pen=S.*M;pen=pen+8*eps(max(abs(pen),realmin));
cc=mul121(iv121(-2),mul121(ac,aj));
cc=out121(cc(:,:,1)-pen,cc(:,:,2)+pen);
v=max(abs(ac(:,:,1)),abs(ac(:,:,2)));v=v.^2;cv=out121(-v,-v);
b=sum121(cat(2,cv,cc));
end

function [L,meta]=hybridbox123(r,a,c,C,D)
% All certificates valid on SAME box; no reuse of fixed-input proof when
% optimizing a different input. Selection uses center only for performance;
% it never asserts one envelope dominates the other everywhere.
B=bodytaylor123(a,c,C,D);meta=[1,0,0];
if c.guard==34
 ml=cableuniform123(a,c,C,D);
 j=find(strcmp(r.names,'CABLE_TILT'),1);fmin=r.b(j)+r.A(j,:)*C-sum(abs(r.A(j,:).*D.'));
 scale=max([abs(r.b(j)),abs(r.A(j,:).*a.S.'),1e-12]);
 % Uniform certificate for every candidate in the local box. Then the
 % full interval routine is unnecessary; still enforce body Taylor rows.
 if min(fmin,fmin-a.H*ml)>=5e-8*scale
  L=cat(1,B,repmat(reshape([-ml,0,0,0],1,4,1),1,1,8));meta=[0,1,1];return;
 end
end
cc=c;cc.guard=27;L=slopelower121(a,cc,C,D);
if size(L,3)==1,L=repmat(L,1,1,8);end
if min(B(1,1,:))>min(L(1,1,:)),L(1,:,:)=B;meta(2)=1;end
end

function ML=cableuniform123(a,c,C,D)
% Uniform extension of the existing fixed-input norm certificate. Initial
% ed uncertainty is bounded analytically by ||delta fdd||/Tref. Everything
% else uses bounds valid on the complete input box. No numerical prediction.
y=a.y;P=a.P;H=a.H;J=P.J;ml=P.m*P.cableL;Tr=ml/(2*c.cL);
om0=y(5:7);tau=[C(2:3);a.tz];tm=abs(tau)+[D(2:3);0];R=rot119(y(1:4));b0=R(:,3);q0=y(14:16);ol0=y(17:19);
[tl,th,dl,dh]=thrusttube122(y(20),y(21),H,C(1)-D(1),C(1)+D(1));
Tm=min(20,max(abs([tl,th])));Td=max(abs([dl,dh]));numax=abs(C(1))+D(1);
O=(sqrt(sum(J.*om0.^2))+H*sqrt(sum(tm.^2./J)))/sqrt(min(J));O=O+128*eps(max(1,O));
g=(J([2 3 1])-J([3 1 2]))./J;Od=norm(tm./J)+norm(g)*O^2/2;Od=Od+128*eps(max(1,Od));
Odd=2*norm(g)*O*Od;Ot=min(O,norm(om0(1:2))+H*Od);
B1=Ot;B2=O*Ot+Od;B3=O*B2+2*Od*Ot+O*Od+Odd;
F1=Td+Tm*B1;F2=numax+2*Td*B1+Tm*B2;F3=3*numax*B1+3*Td*B2+Tm*B3;
f0=y(20)*b0;olD=Tm/ml;OL=norm(ol0)+H*olD;
olD=min(olD,(norm(cross(q0,f0))+H*(OL*Tm+F1))/ml);OL=min(OL,norm(ol0)+H*olD);
V=OL;Ac=olD+OL*V;olDD=(V*Tm+F1)/ml;Je=olDD+2*olD*V+OL*Ac;olDDD=(Ac*Tm+2*V*F1+F2)/ml;Sn=olDDD+3*olDD*V+3*olD*Ac+OL*Je;
v0=cross(ol0,q0);old0=-cross(q0,f0)/ml;ac0=cross(old0,q0)+cross(ol0,v0);
od0=(tau-cross(om0,J.*om0))./J;bd0=R*cross(om0,[0;0;1]);bdd0=R*(cross(om0,cross(om0,[0;0;1]))+cross(od0,[0;0;1]));
fd0=y(21)*b0+y(20)*bd0;fdd0=C(1)*b0+2*y(21)*bd0+y(20)*bdd0;
oldd0=-(cross(v0,f0)+cross(q0,fd0))/ml;je0=cross(oldd0,q0)+2*cross(old0,v0)+cross(ol0,ac0);
z0=f0/Tr-[0;0;1]-c.kap*v0;zd0=fd0/Tr-c.kap*ac0;zdd0=fdd0/Tr-c.kap*je0;
e0=zd0-v0/c.mu+c.kb*z0;ed0=zdd0-ac0/c.mu+c.kb*zd0;
% Only fdd0 depends on w in ed0, and initial jerk is independent of w.
er=(D(1)+abs(y(20))*norm(D(2:3)./J(1:2)))/Tr;
Zdd=F2/Tr+c.kap*Je;Zddd=F3/Tr+c.kap*Sn;
Zd=min(F1/Tr+c.kap*Ac,norm(zd0)+H*Zdd);Z=min(Tm/Tr+1+c.kap*V,norm(z0)+H*Zd);
Edd=Zddd+Je/c.mu+c.kb*Zdd;Ed=min(Zdd+Ac/c.mu+c.kb*Zd,norm(ed0)+er+H*Edd);Ee=min(Zd+V/c.mu+c.kb*Z,norm(e0)+H*Ed);
ML=2*c.kap*V*Ac+2*c.mu*c.kb*Z*Zd+c.mu*(Zd*Ee+Z*Ed)+c.kb*c.mu*Z*Ee+c.nuB*(Ed^2+Ee*(Edd+c.kb*Ed));
ML=ML+512*eps(max(1,ML));
end

function L=slopelower120(a,c,C,D)
 % Exact real-arithmetic interval enclosure of Fdot for both angles.
 % Each array is n x (1 or 4) x 2: constant/affine coefficients, lower/upper.
 % Affine independent variables z in [-1,1]^3; multiply only by state-only terms.
 P=a.P;H=a.H;y=a.y;J=iv120(P.J);ji=recip120(J);mi=recip120(mul120(iv120(P.m),iv120(P.cableL)));
 % Tref as defined in REV119 backrow, fixed for this hold.
 Tref=P.m*P.cableL/(2*c.cL);fi=recip120(iv120(Tref));
 % Physical tube: energy bound for angular speed, unit q/R, thrust in [0,20].
 ta=[abs(C(2:3))+D(2:3);abs(a.tz)];
 O=(sqrt(sum(P.J.*y(5:7).^2))+H*sqrt(sum(ta.^2./P.J)))/sqrt(min(P.J));
 O=O+64*eps(max(1,O));
 R0=rot119(y(1:4));om0=y(5:7);q0=y(14:16);ol0=y(17:19);
 si=range120(0,H);s2=mul120(iv120(.5),mul120(si,si));
 U=aff120(C,D);nu=U(1,:,:);tau=cat(1,U(2:3,:,:),affconst120(iv120(a.tz)));
 ur=rangeaff120(U);T=add120(iv120(y(20)),add120(mul120(si,iv120(y(21))),mul120(s2,ur(1,:,:))));T=inter120(T,range120(0,20));
 Td=add120(iv120(y(21)),mul120(si,ur(1,:,:)));
 Tm=max(abs(T(:)));OL=norm(ol0)+H*Tm/(P.m*P.cableL);OL=OL+64*eps(max(1,OL));
 odmax=ta./P.J+abs([P.J(3)-P.J(2);P.J(1)-P.J(3);P.J(2)-P.J(1)])./P.J*O^2/2;odmax=odmax+64*eps(max(1,odmax));
 om=inter120(add120(iv120(om0),mul120(si,range120(-odmax,odmax))),range120(-O*ones(3,1),O*ones(3,1)));
 % Enclose initial floating point rotation (mathematical exact unit state assumed).
 R0i=range120(R0(:)-16*eps,R0(:)+16*eps);R=inter120(add120(R0i,range120(-H*O*ones(9,1),H*O*ones(9,1))),range120(-ones(9,1),ones(9,1)));
 q=inter120(add120(iv120(q0),range120(-H*OL*ones(3,1),H*OL*ones(3,1))),range120(-ones(3,1),ones(3,1)));
 ol=add120(iv120(ol0),range120(-H*Tm/(P.m*P.cableL)*ones(3,1),H*Tm/(P.m*P.cableL)*ones(3,1)));
 % Two fixed enclosure contractions (not numerical time steps). If X is a
 % valid tube then x0+[0,H]*f(X,U) is also one. Intersect valid tubes.
 for it=1:2
  od=mul120(ji,sub120(urTau120(ur,a.tz),cross120(om,mul120(J,om))));
  rd=cat(1,mat120(R,cross120(om,iv120([1;0;0]))),mat120(R,cross120(om,iv120([0;1;0]))),mat120(R,cross120(om,iv120([0;0;1]))));
  qd=cross120(ol,q);old=neg120(mul120(mi,cross120(q,mul120(T,R(7:9,:,:)))));
  om=inter120(om,add120(iv120(om0),mul120(si,od)));R=inter120(R,add120(R0i,mul120(si,rd)));
  q=inter120(q,add120(iv120(q0),mul120(si,qd)));ol=inter120(ol,add120(iv120(ol0),mul120(si,old)));
 end
 % Derivatives of body axis and cable, with constant held torque and ddT.
 e3=iv120([0;0;1]);od=mul120(ji,sub120(tau,cross120(om,mul120(J,om))));
 odd=neg120(mul120(ji,add120(cross120(od,mul120(J,om)),cross120(om,mul120(J,od)))));
 t1=cross120(om,e3);t2=add120(cross120(om,t1),cross120(od,e3));
 t3=add120(cross120(om,t2),add120(cross120(od,t1),add120(cross120(om,cross120(od,e3)),cross120(odd,e3))));
 b=R(7:9,:,:);bd=mat120(R,t1);bdd=mat120(R,t2);bddd=mat120(R,t3);
 f=mul120(T,b);fd=add120(mul120(Td,b),mul120(T,bd));
 fdd=add120(mul120(nu,b),add120(mul120(iv120(2),mul120(Td,bd)),mul120(T,bdd)));
 fddd=add120(mul120(iv120(3),add120(mul120(nu,bd),mul120(Td,bdd))),mul120(T,bddd));
 v=cross120(ol,q);old=neg120(mul120(mi,cross120(q,f)));
 ac=add120(cross120(old,q),cross120(ol,v));oldd=neg120(mul120(mi,add120(cross120(v,f),cross120(q,fd))));
 jerk=add120(cross120(oldd,q),add120(mul120(iv120(2),cross120(old,v)),cross120(ol,ac)));
 olddd=neg120(mul120(mi,add120(cross120(ac,f),add120(mul120(iv120(2),cross120(v,fd)),cross120(q,fdd)))));
 snap=add120(cross120(olddd,q),add120(mul120(iv120(3),add120(cross120(oldd,v),cross120(old,ac))),cross120(ol,jerk)));
 % FQdot = BQddot + kQ*BQdot. Negative squares bounded by secant.
 cq2=iv120(2*c.cQ);omxy=om(1:2,:,:);odxy=od(1:2,:,:);
 BQd=sub120(bd(3,:,:),mul120(cq2,dot120(omxy,odxy)));
 BQdd=add120(sub120(bdd(3,:,:),mul120(cq2,dot120(omxy,odd(1:2,:,:)))),mul120(cq2,negsq120(odxy)));
 FQd=add120(BQdd,mul120(iv120(c.kQ),BQd));
 % Backstep E, z, e. These formulas are the exact derivatives of REV119.
 z=sub120(sub120(mul120(fi,f),e3),mul120(iv120(c.kap),v));
 zd=sub120(mul120(fi,fd),mul120(iv120(c.kap),ac));
 zdd=sub120(mul120(fi,fdd),mul120(iv120(c.kap),jerk));
 zddd=sub120(mul120(fi,fddd),mul120(iv120(c.kap),snap));
 mui=recip120(iv120(c.mu));kb=iv120(c.kb);mu=iv120(c.mu);nb=iv120(c.nuB);
 ee=add120(sub120(zd,mul120(mui,v)),mul120(kb,z));
 ed=add120(sub120(zdd,mul120(mui,ac)),mul120(kb,zd));
 edd=add120(sub120(zddd,mul120(mui,jerk)),mul120(kb,zdd));
 Ed=sub120(neg120(v(3,:,:)),mul120(iv120(2*c.cL),dot120(v,ac)));
 Edd=sub120(neg120(ac(3,:,:)),mul120(iv120(2*c.cL),add120(dot120(ac,ac),dot120(v,jerk))));
 Bd=sub120(sub120(Ed,mul120(mu,dot120(z,zd))),mul120(nb,dot120(ee,ed)));
 Bdd=add120(sub120(Edd,mul120(mu,add120(dot120(zd,zd),dot120(z,zdd)))),mul120(nb,sub120(negsq120(ed),dot120(ee,edd))));
 FLd=add120(Bdd,mul120(kb,Bd));
 L=[robust120(FQd);robust120(FLd)];assert(all(isfinite(L(:))),'CBF_REAL_ANGLE_SD:BoundNonfinite');
end

function r=urTau120(u,tz),r=cat(1,u(2:3,:,:),iv120(tz));end

function a=iv120(x),x=x(:);a=cat(3,x,x);end

function a=range120(l,h),a=out120(l(:),h(:));end

function a=out120(l,h)
 a=cat(3,l-eps(max(abs(l),realmin)),h+eps(max(abs(h),realmin)));z=l==0&h==0;
 % Do not zero underflow products; eps padding remains safe. Exact zero
 % coefficient identities are handled explicitly by multiplication/addition.
 assert(all(isfinite(a(:)))&&all(l(:)<=h(:)),'CBF_REAL_ANGLE_SD:Interval');
end

function a=aff120(C,D),x=[C(:),diag(D(:))];a=cat(3,x,x);end

function a=affconst120(a),a=cat(2,a,zeros(size(a,1),3,2));end

function a=expand120(a,b),if size(a,2)==1&&size(b,2)==4,a=affconst120(a);end,end

function c=add120(a,b)
 a=expand120(a,b);b=expand120(b,a);c=out120(a(:,:,1)+b(:,:,1),a(:,:,2)+b(:,:,2));
end

function b=neg120(a),b=-a(:,:,[2,1]);end

function c=sub120(a,b),c=add120(a,neg120(b));end

function c=mul120(a,b)
 assert(size(a,2)==1||size(b,2)==1,'CBF_REAL_ANGLE_SD:NonAffineProduct');
 p=cat(3,a(:,:,1).*b(:,:,1),a(:,:,1).*b(:,:,2),a(:,:,2).*b(:,:,1),a(:,:,2).*b(:,:,2));c=out120(min(p,[],3),max(p,[],3));
end

function b=recip120(a),assert(all(a(:)>0));b=out120(1./a(:,:,2),1./a(:,:,1));end

function c=inter120(a,b)
 l=max(a(:,:,1),b(:,:,1));h=min(a(:,:,2),b(:,:,2));assert(all(l(:)<=h(:)),'CBF_REAL_ANGLE_SD:EmptyTube');c=cat(3,l,h);
end

function c=cross120(a,b)
 c=sub120(mul120(a([2 3 1],:,:),b([3 1 2],:,:)),mul120(a([3 1 2],:,:),b([2 3 1],:,:)));
end

function s=sum120(a)
 s=a(1,:,:);for i=2:size(a,1),s=add120(s,a(i,:,:));end
end

function c=dot120(a,b),c=sum120(mul120(a,b));end

function c=mat120(R,v)
 c=add120(mul120(R(1:3,:,:),v(1,:,:)),add120(mul120(R(4:6,:,:),v(2,:,:)),mul120(R(7:9,:,:),v(3,:,:))));
end

function b=rangeaff120(a)
 a=affconstif120(a);r=iv120(zeros(size(a,1),1));for j=2:4,r=add120(r,range120(zeros(size(a,1),1),max(abs(a(:,j,1)),abs(a(:,j,2)))));end
 b=add120(a(:,1,:),cat(3,-r(:,:,2),r(:,:,2)));
end

function a=affconstif120(a),if size(a,2)==1,a=affconst120(a);end,end

function b=negsq120(a)
 % For every component l<=a(z)<=h: -a^2 >= -(l+h)*a+lh.
 r=rangeaff120(a);l=iv120(r(:,:,1));h=iv120(r(:,:,2));b=sum120(sub120(mul120(l,h),mul120(add120(l,h),a)));
end

function v=robust120(a)
 % For affine interval coefficients, pick slope midpoint and subtract
 % each coefficient radius, valid for all normalized input coordinates.
 a=affconstif120(a);lo=a(1,2:4,1);hi=a(1,2:4,2);m=lo+(hi-lo)/2;
 rad=max(m-lo,hi-m);b=a(1,1,1);for j=1:3,b=b-rad(j);b=b-eps(max(abs(b),realmin));end
 v=[b,m];
end

function r=urTau121(u,tz),r=cat(1,u(2:3,:,:),iv121(tz));end

function a=iv121(x),x=x(:);a=cat(3,x,x);end

function a=range121(l,h),a=out121(l(:),h(:));end

function a=out121(l,h)
 % Same binary64 outward padding as REV120. Hot operations checked at
 % tube intersection and final rows; not a directed-rounding proof.
 a=cat(3,l-eps(max(abs(l),realmin)),h+eps(max(abs(h),realmin)));
end

function a=aff121(C,D),x=[C(:),diag(D(:))];a=cat(3,x,x);end

function a=affconst121(a),a=cat(2,a,zeros(size(a,1),3,2));end

function a=expand121(a,b),if size(a,2)==1&&size(b,2)==4,a=affconst121(a);end,end

function c=add121(a,b)
 a=expand121(a,b);b=expand121(b,a);c=out121(a(:,:,1)+b(:,:,1),a(:,:,2)+b(:,:,2));
end

function b=neg121(a),b=-a(:,:,[2,1]);end

function c=sub121(a,b),c=add121(a,neg121(b));end

function c=mul121(a,b)
 assert(size(a,2)==1||size(b,2)==1,'CBF_REAL_ANGLE_SD:NonAffineProduct');
 p=a(:,:,1).*b(:,:,1);q=a(:,:,1).*b(:,:,2);r=a(:,:,2).*b(:,:,1);t=a(:,:,2).*b(:,:,2);
 c=out121(min(min(p,q),min(r,t)),max(max(p,q),max(r,t)));
end

function b=recip121(a),assert(all(a(:)>0));b=out121(1./a(:,:,2),1./a(:,:,1));end

function c=inter121(a,b)
 l=max(a(:,:,1),b(:,:,1));h=min(a(:,:,2),b(:,:,2));assert(all(l(:)<=h(:)),'CBF_REAL_ANGLE_SD:EmptyTube');c=cat(3,l,h);
end

function c=cross121(a,b)
 p=mul121(a([2 3 1 3 1 2],:,:),b([3 1 2 2 3 1],:,:));c=sub121(p(1:3,:,:),p(4:6,:,:));
end

function s=sum121(a)
 % Only one, two or three vector components; preserve outward rounding.
 s=a(1,:,:);for i=2:size(a,1),s=add121(s,a(i,:,:));end
end

function c=dot121(a,b),c=sum121(mul121(a,b));end

function c=mat121(R,v)
 p=mul121(R,v([1 1 1 2 2 2 3 3 3],:,:));c=add121(p(1:3,:,:),add121(p(4:6,:,:),p(7:9,:,:)));
end

function b=rangeaff121(a)
 a=affconstif121(a);r=iv121(zeros(size(a,1),1));for j=2:4,r=add121(r,range121(zeros(size(a,1),1),max(abs(a(:,j,1)),abs(a(:,j,2)))));end
 b=add121(a(:,1,:),cat(3,-r(:,:,2),r(:,:,2)));
end

function a=affconstif121(a),if size(a,2)==1,a=affconst121(a);end,end

function b=negsq121(a)
 % For every component l<=a(z)<=h: -a^2 >= -(l+h)*a+lh.
 r=rangeaff121(a);l=iv121(r(:,:,1));h=iv121(r(:,:,2));b=sum121(sub121(mul121(l,h),mul121(add121(l,h),a)));
end

function v=robust121(a)
 % For affine interval coefficients, pick slope midpoint and subtract
 % each coefficient radius, valid for all normalized input coordinates.
 a=affconstif121(a);lo=a(1,2:4,1);hi=a(1,2:4,2);m=lo+(hi-lo)/2;
 rad=max(m-lo,hi-m);b=a(1,1,1);for j=1:3,b=b-rad(j);b=b-eps(max(abs(b),realmin));end
 v=[b,m];
end

function L=signrows121(a)
 % Exact lower envelope of uncertain affine coefficients on [-1,1]^3.
 % For every z, min of all 8 corner slopes is a valid lower bound.
 a=affconstif121(a);l=a(1,2:4,1);h=a(1,2:4,2);
 persistent bits;if isempty(bits),bits=dec2bin(0:7,3)-'0';end
 L=zeros(1,4,8);for j=1:8,L(1,:,j)=[a(1,1,1),l.*(1-bits(j,:))+h.*bits(j,:)];end
end

function od=gyro121(om,tau,ji,g)
 % Euler equations with moment differences factored BEFORE interval evaluation.
 od=add121(mul121(ji,tau),mul121(g,mul121(om([2 3 1],:,:),om([3 1 2],:,:))));
end


function c=cfg124()
% Fixed as tested (P0); Tref uses actual m*l/(2*cL) in each hold.
c=struct('kind','NEW','cableKind','BACK','cQ',.0105,'kQ',4, ...
 'cL',.762*2/(2*(.762+.14)*9.81),'mu',.25,'nuB',.005,'kap',.1,'kb',4,'guard',32);
end

function r=rows119(z,o,c) %#ok<INUSD>
 r=z;r.A=zeros(0,3);r.b=[];r.names={};r.stages={};r.h=[];r.hTaylor={};
 for j=1:numel(z.names)
  if strcmp(z.names{j},'BODY_TILT')
   om=z.omegaTaylor(1:2,1);omd=z.omegaTaylor(1:2,2);
   B=z.hTaylor{j}(1)-c.cQ*(om.'*om);dB=z.hTaylor{j}(2)-2*c.cQ*(om.'*omd);
   aa=-2*c.cQ*om.'*z.omegaA(1:2,:);
   r=append119(r,z.names{j},[B;dB+c.kQ*B],aa,z.h(j),z.hTaylor{j},z.w);
  elseif strcmp(z.names{j},'CABLE_TILT')
   [s,aa]=backrow119(z,c,j);r=append119(r,z.names{j},s,aa,z.h(j),z.hTaylor{j},z.w);
  else,error('CBF_REAL_ANGLE_SD:UnexpectedAngle');end
 end
 r.lower=[];r.last=zeros(numel(r.stages),1);for j=1:numel(r.stages),s=r.stages{j};r.lower=[r.lower;s(1:end-1)];r.last(j)=s(end);end
 assert(all(isfinite([r.A(:);r.b;r.lower])),'CBF_REAL_ANGLE_SD:Nonfinite');
end

function r=append119(r,n,s,A,h,v,w)
 r.names{end+1}=n;r.stages{end+1}=s(:);r.A(end+1,:)=A;r.b(end+1,1)=s(end)-A*w;r.h(end+1,1)=h;r.hTaylor{end+1}=v;
end

function [st,A]=backrow119(z,c,j)
 % All derivatives from the original 3D model. Force f=T*b3, not virtual input.
 % E=h-cL|qdot|^2; fref scale m*l/(2*cL), fixed during hold.
 Tref=z.ml/(2*c.cL);v=-z.cableAxisTaylor(:,2);a=-2*z.cableAxisTaylor(:,3);jerk=-6*z.cableAxisTaylor(:,4);
 f=z.forceTaylor(:,1)/Tref;fd=z.forceTaylor(:,2)/Tref;fdd=2*z.forceTaylor(:,3)/Tref;
 zz=f-[0;0;1]-c.kap*v;zd=fd-c.kap*a;zdd=fdd-c.kap*jerk;
 ee=zd-v/c.mu+c.kb*zz;ed=zdd-a/c.mu+c.kb*zd;
 E=z.hTaylor{j}(1)-c.cL*dot(v,v);dE=z.hTaylor{j}(2)-2*c.cL*dot(v,a);
 B1=E-.5*c.mu*dot(zz,zz);B2=B1-.5*c.nuB*dot(ee,ee);
 dB2=dE-c.mu*dot(zz,zd)-c.nuB*dot(ee,ed);
 st=[E;B1;B2;dB2+c.kb*B2];A=-c.nuB*ee.'*z.forceA/Tref;
end

function r=anglefast119(a,w,c)
 % Exact time derivatives at an angular state, independent of RK4 prediction.
 y=a.y;P=a.P;R=rot119(y(1:4));e=R(:,3);om=y(5:7);J=P.J;ml=P.m*P.cableL;
 omd=([w(2:3);a.tz]-cross(om,J.*om))./J;ed=R*cross(om,[0;0;1]);edd=R*(cross(om,cross(om,[0;0;1]))+cross(omd,[0;0;1]));
 f=y(20)*e;fd=y(21)*e+y(20)*ed;fdd=w(1)*e+2*y(21)*ed+y(20)*edd;
 q=y(14:16);ol=y(17:19);v=cross(ol,q);old=-cross(q,f)/ml;acc=cross(old,q)+cross(ol,v);oldd=-(cross(v,f)+cross(q,fd))/ml;
 jerk=cross(oldd,q)+2*cross(old,v)+cross(ol,acc);olddd=-(cross(acc,f)+2*cross(v,fd)+cross(q,fdd))/ml;
 snap=cross(olddd,q)+3*cross(oldd,v)+3*cross(old,acc)+cross(ol,jerk);
 Db=[zeros(3,1),-R(:,2)/J(1),R(:,1)/J(2)];G=[e,y(20)*Db(:,2:3)];Dp=-(eye(3)-q*q.')*G/ml;
 b=[e(3)-cosd(a.o.bodyDeg),ed(3),edd(3)/2,0,0];l=-[q(3),v(3),acc(3)/2,jerk(3)/6,snap(3)/24];l(1)=l(1)-cosd(a.o.cableDeg);
 z=struct('names',{{'BODY_TILT','CABLE_TILT'}},'h',[b(1);l(1)],'hTaylor',{{b,l}},'A',[Db(3,:);-Dp(3,:)],'b',[0;0],'stages',{{[b(1);0],[l(1);0]}},'w',w,'omegaTaylor',[om,omd],'omegaA',[zeros(3,1),[1/J(1);0;0],[0;1/J(2);0]],'bodyAxisTaylor',[e,ed,edd/2,zeros(3,2)],'bodyAxisA',Db,'cableAxisTaylor',-[q,v,acc/2,jerk/6,snap/24],'cableAxisA',-Dp,'forceTaylor',[f,fd,fdd/2],'forceA',G,'ml',ml);
 r=rows119(z,a.o,c);
end

