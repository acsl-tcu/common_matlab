function result=CBF_ID3_TRAJ_GEOMETRY_TEST_REV232(inputZip)
% REV232: exact-state HLC longitudinal-demand replay of archived REV230.
% Offline only: no flight, CBF dispatch, controller.do, or plant integration.
% No production source is generated, copied, modified, or installed.
root=fileparts(mfilename('fullpath'));
if nargin<1||isempty(inputZip)
    inputZip=fullfile(root,'CBF_ID3_TRAJ_GEOMETRY_REV230_RESULTS.zip');
end
inputZip=char(inputZip);
assert(isfile(inputZip),'REV232:MissingArchive','Original full REV230 results ZIP required: %s',inputZip);
out=fullfile(root,'CBF_ID3_TRAJ_GEOMETRY_REV232_RESULTS.zip');
work=tempname;mkdir(work);
cl=onCleanup(@()clean232(work)); %#ok<NASGU>
oldpath=path; cp=onCleanup(@()path(oldpath)); %#ok<NASGU>
data=fullfile(work,'old');mkdir(data);
bundle=fullfile(work,'results');mkdir(bundle);
t0=tic;
project=root;
if ~isfile(fullfile(project,'DRONE.m'))&&isfile(fullfile(root,'project','DRONE.m'))
    project=fullfile(root,'project');
end
S=table();G=table();E=table();manifest=table();
fatal="";
try
    sourceCheck232(project,bundle);
    unzip(inputZip,data);
    plan=readtable(fullfile(data,'ABLATION_SUMMARY_217.csv'),'TextType','string');
    assert(all(ismember({'section','method','cycles'},plan.Properties.VariableNames)),'REV232:ArchiveSchema');
    assert(height(plan)==21&&numel(unique(plan.section))==21,'REV232:WrongArchive','Expected original 21-run REV230 result.');
    assert(all(endsWith(plan.section,"_230")),'REV232:WrongArchive','Use full REV230, not compact REV231.');
    for k=1:height(plan)
        name=plan.section(k);method=plan.method(k);tt=tic;
        try
            runDir=fullfile(data,char(name),char(name+"_"+method));
            [summary,grid,episodes,trace]=replay232(runDir,name,method,plan.cycles(k));
            if isempty(S),S=summary;G=grid;E=episodes;else,S=[S;summary];G=[G;grid];E=[E;episodes];end %#ok<AGROW>
            writetable(trace,fullfile(bundle,char(name+"_TRACE_232.csv")));
            status="RECORDED";
        catch ME
            status="ERROR";
            write232(fullfile(bundle,char(name+"_ERROR.txt")),getReport(ME,'extended','hyperlinks','off'));
        end
        row=table(name,method,status,toc(tt),'VariableNames',{'section','method','status','seconds'});
        if isempty(manifest),manifest=row;else,manifest=[manifest;row];end %#ok<AGROW>
        fprintf('[REV232] %d/%d %s %s\n',k,height(plan),char(name),char(status));
    end
catch ME
    fatal=string(getReport(ME,'extended','hyperlinks','off'));
    write232(fullfile(bundle,'FATAL_ERROR.txt'),char(fatal));
end
if ~isempty(S),writetable(S,fullfile(bundle,'REPLAY_SUMMARY_232.csv'));end
if ~isempty(G),writetable(G,fullfile(bundle,'SCALE_SUMMARY_232.csv'));end
if ~isempty(E),writetable(E,fullfile(bundle,'EPISODE_SUMMARY_232.csv'));end
if ~isempty(manifest),writetable(manifest,fullfile(bundle,'SECTION_SUMMARY.csv'));end
done=height(S);n=0;bad=0;
if done>0,n=sum(S.closedCarryCycles);bad=sum(S.invalidActualReplay);end
status="FINISHED_WITH_INCOMPLETE_OR_ERROR";
if done==21&&bad==0&&strlength(fatal)==0,status="FINISHED";end
write232(fullfile(bundle,'REPORT.txt'),sprintf(['REV232 %s\nArchived runs analyzed %d/21; closed-gate CARRY intervals %d; invalid actual replay %d\n' ...
    'Elapsed %.3f s\nNo flight, no CBF/plant calls, no production changes.\n' ...
    'All summaries use every selected interval before trace compaction.\n' ...
    'Fixed state counterfactuals are not closed-loop or safety guarantees.\n'],char(status),done,n,bad,toc(t0)));
write232(fullfile(bundle,'SCOPE.txt'),['Replay of archived J/N/P REV230 only. REV231 compact archive lacks exact full-state and yaw-adjusted jet inputs. ' ...
    'Scale grid 0,0.25,0.5,0.75,1; additional XY-only and Z-only probes at unit scale. ' ...
    'Previous filtered error reconstructed exactly from issued target and measured load velocity; first onset uses -ev. ' ...
    'The actual original raw map is checked before counterfactual results are included. ' ...
    'No HLC gain, reference derivative, yaw, state, safety condition, or online controller is changed. ' ...
    'A grid result is not a feasibility proof over all continuous scales. ' ...
    'Trace is nonuniform; do not compute counts/RMS from it.']);
archive232(bundle,out);
result=struct('status',status,'completedRuns',done,'expectedRuns',21,'cycles',n,'invalidActualReplay',bad,'output',out);
disp(result);
end

function [summary,grid,episodes,trace]=replay232(runDir,section,method,expected)
D=readtable(fullfile(runDir,'DETAIL.csv'),'TextType','string');
M=load(fullfile(runDir,'HLC_MAP_INPUTS_212.mat'),'S','A','P','par');
Jt=load(fullfile(runDir,'JETS.mat'),'B','J','H');
C=load(fullfile(runDir,'RUN_CONFIG.mat'),'opts','H');
N=height(D);S=M.S;A=M.A;B=Jt.B;J=Jt.J;H=Jt.H;o=C.opts;
assert(N==expected&&isequal(size(S),[N,19])&&isequal(size(A),[N,28])&& ...
    isequal(size(B),[N,28])&&isequal(size(J),[N,28]),'REV232:RecordLength');
assert(isscalar(H)&&isfinite(H)&&H>0&&abs(H-M.par.dt)<1e-12&&abs(H-C.H)<1e-12,'REV232:DtMismatch');
assert(all(isfinite([S,A,B,J]),'all'),'REV232:InvalidArchive');
assert(all(abs(D.time-(0:N-1)'*H)<1e-8),'REV232:ClockMismatch');
assert(max(abs(S(:,11:13)-D{:,{'vLx','vLy','vLz'}}),[],'all')<1e-8,'REV232:VelocityStateMismatch');
assert(max(abs(A(:,5:7)-J(:,5:7)),[],'all')<1e-10,'REV232:JetVelocityMismatch');
assert(all(D.detourWeight==0),'REV232:UnexpectedGuide');
assert(isfield(o,'progressCarry228')&&isfield(o,'progressGuard229')&& ...
    isfield(o,'zeroDirectionSpeed')&&isfield(o,'fullDirectionSpeed'),'REV232:Options');
beta=-expm1(-H/.15);
v=S(:,11:13);vr=B(:,5:7);ev=v-vr;
speed=vecnorm(vr,2,2);n=zeros(N,3);w=zeros(N,1);
mov=speed>o.zeroDirectionSpeed;
n(mov,:)=vr(mov,:)./speed(mov);
a=min(1,(speed(mov)-o.zeroDirectionSpeed)/(o.fullDirectionSpeed-o.zeroDirectionSpeed));
w(mov)=a.^2.*(3-2*a);
da=-.5*w.*sum(n.*ev,2);
quiet=D.prevActive~=1;da(quiet)=min(0,da(quiet));
d=da.*n;
oldNominal=[true;D.phase(1:end-1)=="NOMINAL"];
anchor=[zeros(1,3);J(1:end-1,5:7)-v(1:end-1,:)];
anchor(oldNominal,:)=-ev(oldNominal,:);
v0=v+(1-beta)*anchor;dv=beta*d;
actualScale=ones(N,1)*double(o.progressCarry228);
if o.progressGuard229
    use=D.progressGuardChecked229==1;
    actualScale(use)=D.progressScale229(use);
end
mask=D.phase=="CARRY"&(D.prevGate~=1|D.prevActive==1);
ix=find(mask);K=numel(ix);
assert(K>0,'REV232:NoClosedCarry');
assert(all(isfinite(actualScale(ix)))&&all(actualScale(ix)>=0&actualScale(ix)<=1),'REV232:ScaleMismatch');
issuedErr=max(abs(v0(ix,:)+actualScale(ix).*dv(ix,:)-J(ix,5:7)),[],2);
assert(max(issuedErr)<1e-8,'REV232:IssuedVelocityReconstruction');
raw=D{:,{'Traw','tauXraw','tauYraw','tauZraw'}};
% Only instantiate algebraic class with OFF configuration; never call do().
hlc=HLC_SUSPENDED_LOAD_CBF_REAL([],M.par,0);
assert(isempty(hlc.cbfConfig.lifecycleFcn),'REV232:UnexpectedLifecycle');
scales=[0,.25,.5,.75,1];
labels=["L0","L025","L050","L075","L1","XY_ONLY","Z_ONLY"];
L=numel(labels);
U=nan(K,4,L);util=nan(K,L);rc=nan(K,L);parity=nan(K,1);
validActual=false(K,1);validProbe=false(K,L);rawActual=raw(ix,:);
outActual=false(K,1);mapStatus=strings(K,1);
for t=1:K
    k=ix(t);x=S(k,:).';j=A(k,:).';
    try
        [ua,rActual]=raw232(hlc,M.par,M.P,x,j); %#ok<ASGLU>
        parity(t)=max(abs(ua-raw(k,:).'));
        validActual(t)=all(isfinite(ua))&&isfinite(parity(t))&&parity(t)<=1e-8*(1+norm(raw(k,:),inf));
    catch
        validActual(t)=false;
    end
    if ~validActual(t),mapStatus(t)="ACTUAL_MAP_MISMATCH";continue;end
    outActual(t)=outside232(ua);
    mapStatus(t)="OK";
    vBase=v0(k,:).';dd=dv(k,:).';
    for l=1:L
        if l<=5,delta=scales(l)*dd;
        elseif l==6,delta=[dd(1:2);0];
        else,delta=[0;0;dd(3)];end
        jp=j;jp(5:7)=vBase+delta;
        try
            [u,r]=raw232(hlc,M.par,M.P,x,jp);
            if all(isfinite(u))&&isreal(u)
                U(t,:,l)=u.';util(t,l)=usage232(u);rc(t,l)=r;
                validProbe(t,l)=true;
            end
        catch
            % Nonfinite or singular counterfactuals are explicitly unavailable.
        end
    end
    if ~all(validProbe(t,:)),mapStatus(t)="COUNTERFACTUAL_UNAVAILABLE";end
end
outProbe=false(K,L);
for l=1:L
    for t=find(validProbe(:,l)).'
        outProbe(t,l)=outside232(reshape(U(t,:,l),4,1));
    end
end
common=validActual&all(validProbe(:,1:5),2);
allGridFeasible=common&~any(outProbe(:,1:5),2);
someGridFeasible=common&any(~outProbe(:,1:5),2);
noneGridFeasible=common&all(outProbe(:,1:5),2);
noAdded=validProbe(:,1)&validProbe(:,5)&validActual;
deltaUse=util(:,5)-util(:,1);
% Unitless diagnostic scale only, not a controller objective.
unit=[20,1,1,1];
nonaffine=nan(K,1);nonadd=nan(K,1);xyChange=nan(K,1);zChange=nan(K,1);
for t=find(common).'
    u0=U(t,:,1);u1=U(t,:,5);
    r=0;
    for l=2:4,r=max(r,max(abs((U(t,:,l)-((1-scales(l))*u0+scales(l)*u1))./unit)));end
    nonaffine(t)=r;
end
for t=find(validActual&all(validProbe(:,[1,5,6,7]),2)).'
    u0=U(t,:,1);u1=U(t,:,5);ux=U(t,:,6);uz=U(t,:,7);
    xyChange(t)=norm((ux-u0)./unit);zChange(t)=norm((uz-u0)./unit);
    nonadd(t)=norm((u1-ux-uz+u0)./unit);
end
episode=cumsum([true;diff(ix)>1]);starts=find([true;diff(episode)>0]);ends=[starts(2:end)-1;K];
summary=table(section,method,N,K,numel(starts),nnz(validActual),nnz(~validActual),nnz(common), ...
    max(issuedErr),maxfin232(parity),nnz(outActual&validActual),nnz(allGridFeasible),nnz(someGridFeasible),nnz(noneGridFeasible), ...
    nnz(noAdded&outProbe(:,1)&~outProbe(:,5)),nnz(noAdded&~outProbe(:,1)&outProbe(:,5)), ...
    nnz(noAdded&deltaUse>1e-9),nnz(noAdded&deltaUse< -1e-9), ...
    maxfin232(nonaffine),p95232(nonaffine),p95232(xyChange),p95232(zChange),p95232(nonadd), ...
    'VariableNames',{'section','method','recordedCycles','closedCarryCycles','episodes','actualReplayPass','invalidActualReplay','validFullScaleGrid','maxIssuedVelocityError','maxActualRawParityError','actualRawOut','allFiveScalesInBox','atLeastOneScaleInBox','noSampledScaleInBox','L1FixesL0Out','L1MakesL0Out','L1IncreasesBoxUsage','L1DecreasesBoxUsage','maxNonaffineResidual','p95NonaffineResidual','p95XYOnlyChange','p95ZOnlyChange','p95Nonadditivity'});
grid=table();
for l=1:L
    good=validActual&validProbe(:,l);
    paired=good&validProbe(:,1);
    delta=nan(K,1);dT=delta;dTau=delta;
    for t=find(paired).'
        dif=U(t,:,l)-U(t,:,1);
        delta(t)=norm(dif./unit);dT(t)=abs(dif(1));dTau(t)=norm(dif(2:4));
    end
    T=table(section,method,labels(l),nnz(good),nnz(~good),nnz(good&outProbe(:,l)), ...
        nnz(paired&outProbe(:,1)&~outProbe(:,l)),nnz(paired&~outProbe(:,1)&outProbe(:,l)), ...
        p95232(util(good,l)),maxfin232(util(good,l)),p95232(delta),p95232(dT),p95232(dTau), ...
        minfin232(rc(good,l)), ...
        'VariableNames',{'section','method','probe','validCycles','unavailableCycles','rawOutCycles','fixesBaselineOut','createsOutFromBaseline','p95BoxUsage','maxBoxUsage','p95NormalizedRawChange','p95AbsThrustChangeN','p95TorqueChangeNm','minRcondBeta'});
    if isempty(grid),grid=T;else,grid=[grid;T];end %#ok<AGROW>
end
episodes=table();
for e=1:numel(starts)
    jj=starts(e):ends(e);early=jj(D.time(ix(jj))-D.time(ix(jj(1)))<=1+1e-10);
    T=table(section,method,e,D.time(ix(jj(1))),D.time(ix(jj(end))),numel(jj),numel(early), ...
        nnz(validActual(jj)),nnz(outActual(jj)&validActual(jj)), ...
        nnz(noAdded(jj)&deltaUse(jj)>1e-9),nnz(noAdded(jj)&deltaUse(jj)< -1e-9), ...
        nnz(noAdded(early)&deltaUse(early)>1e-9),nnz(noAdded(early)&deltaUse(early)< -1e-9), ...
        nnz(common(jj)&noneGridFeasible(jj)),maxfin232(abs(deltaUse(early))), ...
        'VariableNames',{'section','method','episode','startTime','endTime','cycles','firstSecondCycles','actualParityPass','actualRawOut','L1WorsensUsage','L1ImprovesUsage','earlyL1WorsensUsage','earlyL1ImprovesUsage','noSampledScaleInBox','firstSecondMaxAbsUsageChange'});
    if isempty(episodes),episodes=T;else,episodes=[episodes;T];end %#ok<AGROW>
end
% Keep onset, final, failure and raw-out records at full rate, plus 0.25 s
% background. All exact counts have already been evaluated above.
take=false(K,1);take(1:10:K)=true;
for e=1:numel(starts)
    jj=starts(e):ends(e);take(jj(D.time(ix(jj))-D.time(ix(jj(1)))<=1+1e-10))=true;take(jj(end))=true;
end
take=take|~validActual|outActual|D.cbfSuccess(ix)==0;
trace=table(ix,D.time(ix),episode,D.prevActive(ix),D.prevGate(ix),D.cbfSuccess(ix),actualScale(ix), ...
    v0(ix,1),v0(ix,2),v0(ix,3),dv(ix,1),dv(ix,2),dv(ix,3), ...
    rawActual(:,1),rawActual(:,2),rawActual(:,3),rawActual(:,4), ...
    issuedErr,parity,validActual,mapStatus,nonaffine,nonadd,xyChange,zChange, ...
    'VariableNames',{'sourceRow','time','episode','prevActive','prevGate','cbfSuccess','actualScale','baseVx','baseVy','baseVz','addedVx','addedVy','addedVz','actualT','actualTauX','actualTauY','actualTauZ','issuedVelocityError','rawParityError','actualReplayValid','status','nonaffineResidual','nonadditivity','XYOnlyChange','ZOnlyChange'});
for l=1:L
    key=char(labels(l));names=strcat(key,{'_T','_TauX','_TauY','_TauZ'});
    trace=[trace,array2table(U(:,:,l),'VariableNames',names)]; %#ok<AGROW>
    trace.([key '_usage'])=util(:,l);trace.([key '_rcond'])=rc(:,l);
    trace.([key '_valid'])=validProbe(:,l);
end
trace=trace(take,:);
end

function [u,rc]=raw232(hlc,par,P,x,j)
% Same original five generated HLC formulas as REV230 rawMap212.
vf=hlc.Vfd_SuspendedLoadxyDst(par.dt,x,j.',par.F1);
vs=hlc.Vs_SuspendedLoadxyDst(x,j.',vf,P,par.F2,par.F3,par.F4);
uf=hlc.Uf_SuspendedLoadxyDst(x,j.',vf,P);
M=hlc.Beta2_SuspendedLoadxyDst(x,j.',vf,P);
b=hlc.V2_alpha2_SuspendedLoadxyDst(x,j.',vf,vs.',P);
rc=rcond(M);u=[uf(1);M\b];
end

function b=outside232(u)
b=any(u<[0;-1;-1;-1]-1e-9|u>[20;1;1;1]+1e-9);
end
function q=usage232(u)
q=max(abs([(u(1)-10)/10;u(2:4)]));
end
function q=maxfin232(x)
x=x(isfinite(x));q=NaN;if ~isempty(x),q=max(x);end
end
function q=minfin232(x)
x=x(isfinite(x));q=NaN;if ~isempty(x),q=min(x);end
end
function q=p95232(x)
x=sort(x(isfinite(x)));q=NaN;if isempty(x),return;end
i=1+.95*(numel(x)-1);a=floor(i);b=ceil(i);q=x(a)+(i-a)*(x(b)-x(a));
end

function sourceCheck232(project,bundle)
assert(isfile(fullfile(project,'DRONE.m')),'REV232:ProjectRoot','Place test at common_matlab root.');
controller=fullfile(project,'controller','HLC_CBF_CONTROLLER');
assert(isfolder(controller),'REV232:ControllerRoot');
addpath(genpath(controller),'-begin');addpath(project,'-begin');rehash;
f=which('HLC_SUSPENDED_LOAD_CBF_REAL');
assert(~isempty(f)&&startsWith(string(f),string([controller filesep]),'IgnoreCase',ispc),'REV232:ClassPath');
names={'HLC_SUSPENDED_LOAD_CBF_REAL.m','Vfd_SuspendedLoadxyDst.m','Vs_SuspendedLoadxyDst.m','Uf_SuspendedLoadxyDst.m','Beta2_SuspendedLoadxyDst.m','V2_alpha2_SuspendedLoadxyDst.m'};
want={'db06d033ecf1bc1639bfb7f8aa84dccdf79e0c362908cd92cf8fb52b812ec4f3','1e449c6165412692895aee2abf769bf4bd08f9eba61df0a4045e31dace203e5c','780d7e83ec099da2b005f5bddf07b2c9553f14fea60a41a68d1360eca7bbea97','2e8d53881045046ce6ef8451834517ac43ed721d02b06e0ed98ea07475751c63','12f7bea641e30ccec044bbffac7e375c4238a537d7db0a9bd0cea07a9c10d4ed','1aeb6c07441e8eb46cc6cb6a7c1a1b8babdbe3c9a80b4c54b2c3813a461fe361'};
actual=cell(size(names));paths=actual;
for k=1:numel(names)
    paths{k}=fullfile(fileparts(f),names{k});
    assert(isfile(paths{k}),'REV232:MissingHLCSource','%s',paths{k});
    actual{k}=hash232(paths{k});
end
ok=strcmp(actual,want);
writetable(table(names(:),paths(:),actual(:),want(:),ok(:),'VariableNames',{'source','path','actualSHA256','expectedSHA256','match'}),fullfile(bundle,'HLC_SOURCE_CHECK_232.csv'));
assert(all(ok),'REV232:HLCSourceChanged','HLC source differs from archived GUI baseline; do not replace any files.');
end
function h=hash232(p)
id=fopen(p,'rb');assert(id>=0,'REV232:SourceRead');
c=onCleanup(@()fclose(id)); %#ok<NASGU>
b=fread(id,Inf,'*uint8').';b(b==13)=[];
d=java.security.MessageDigest.getInstance('SHA-256');d.update(typecast(b,'int8'));
h=lower(reshape(dec2hex(typecast(d.digest(),'uint8'),2).',1,[]));
end
function clean232(p)
try,if isfolder(p),rmdir(p,'s');end;catch,end
end
function write232(p,s)
id=fopen(p,'w','n','UTF-8');assert(id>=0,'REV232:Write');
c=onCleanup(@()fclose(id)); %#ok<NASGU>
fprintf(id,'%s\n',s);
end
function archive232(data,out)
root=fileparts(out);staged=[tempname(root),'.zip'];
listing=dir(data);listing=listing(~ismember({listing.name},{'.','..'}));
zip(staged,{listing.name},data);assert(isfile(staged),'REV232:ZipMissing');
src=java.io.File(staged);dst=java.io.File(out);
opts=javaArray('java.nio.file.CopyOption',2);
opts(1)=javaMethod('valueOf','java.nio.file.StandardCopyOption','REPLACE_EXISTING');
opts(2)=javaMethod('valueOf','java.nio.file.StandardCopyOption','ATOMIC_MOVE');
try,java.nio.file.Files.move(src.toPath(),dst.toPath(),opts);
catch
    opts=javaArray('java.nio.file.CopyOption',1);
    opts(1)=javaMethod('valueOf','java.nio.file.StandardCopyOption','REPLACE_EXISTING');
    java.nio.file.Files.move(src.toPath(),dst.toPath(),opts);
end
end
