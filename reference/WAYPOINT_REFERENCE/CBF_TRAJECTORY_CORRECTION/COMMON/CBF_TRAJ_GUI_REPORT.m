function output=CBF_TRAJ_GUI_REPORT(action,varargin)
% Offline logging only; never used to compute the flight command.
output=[];
switch lower(char(action))
    case 'preflight'
        a=varargin{1}; h=varargin{2}; folder=varargin{3}; method=varargin{4};
        names=["mass","jx","jy","jz","gravity","loadmass","cableL"];
        values=a.parameter.get(names);
        writetable(table(names(:),values(:),'VariableNames',{'parameter','value'}),fullfile(folder,'GUI_PHYSICAL.csv'));
        for k=1:4
            name=sprintf('F%d',k);
            writematrix(h.param.(name),fullfile(folder,[name '.csv']));
        end
        writematrix(h.param.dt,fullfile(folder,'DT.csv'));
        writetable(table(string(method),'VariableNames',{'correctionMethod'}),fullfile(folder,'METHOD.csv'));
    case 'report'
        app=varargin{1};
        folder='';
        if numel(varargin)>=2,folder=varargin{2};end
        method=varargin{3};H=varargin{4};
        output=reportFlight(app,folder,method,H);
    otherwise
        error('CBFTraj:AuditAction','Unknown audit action.');
end
end

function output=reportFlight(app,folder,method,H)
info=CBF_TRAJ_METHOD_INFO(method);
logger=app.logger;D=logger.Data;
assert(isfield(D,'agent')&&~isempty(D.agent)&&isfield(D,'phase')&&isfield(D,'t'), ...
    'CBFTraj:Logger','No recorded GUI data.');
A=D.agent(1);n=min([logger.k,numel(D.t),numel(D.phase)]);
t=double(D.t(1:n));t=t(:);phase=char(D.phase(1:n));phase=phase(:);
% Warm-up passes may be marked 'f' by the GUI but are actually phase '0'.
% Require the wrapper's actual phase diagnostic, not just the outer label.
idx=find(phase=='f' & isfinite(t));
K=numel(idx);
clock=nan(K,1);cmd=clock;rate=clock;active=clock;gate=clock;valid=clock;src=clock;
jetError=clock;pvError=clock;highError=clock;onsetOK=clock;sourceOK=clock;clockOK=clock;
traj=clock;loop=clock;cbfSuccess=clock;reportedStage0=clock;bodyTilt=clock;cableTilt=clock;mode=strings(K,1);status=mode;
p=nan(K,3);v=p;pd=p;w=p;wl=p;base=p;target=p;targetV=p;
raw=nan(K,4);applied=raw;
isFlight=false(K,1);missing=false(K,1);
for j=1:K
    k=idx(j);
    rr=sample(A,'reference',k);r=member(rr,'cbfTraj');
    actualPhase=member(r,'phase');
    if isempty(r)
        missing(j)=true;continue
    end
    if ~strcmp(char(actualPhase),'f'),continue;end
    isFlight(j)=true;
    before=vec(member(r,'before28'),28);after=vec(member(r,'after28'),28);
    issued=vec(member(member(rr,'state'),'xd'),28);
    pos=vec(member(member(rr,'state'),'p'),3);
    vel=vec(member(member(rr,'state'),'v'),3);
    base(j,:)=before(1:3).';target(j,:)=after(1:3).';targetV(j,:)=after(5:7).';
    jetError(j)=max(abs(issued-after));
    pvError(j)=max(abs([pos-after(1:3);vel-after(5:7)]));
    fixed=setdiff(1:28,[1:3 5:7]);highError(j)=max(abs(after(fixed)-before(fixed)));
    mode(j)=str(member(r,'mode'));status(j)=str(member(r,'sourceStatus'));
    previousMode=str(member(r,'previousMode'));d=member(r,'physicalPrevious');
    active(j)=scalar(member(d,'active'));gate(j)=scalar(member(d,'returnGate'));
    valid(j)=scalar(member(d,'valid'));src(j)=scalar(member(r,'sourceIntervalStart'));
    clock(j)=scalar(member(r,'virtualTime'));cmd(j)=scalar(member(r,'governorCommand'));
    rate(j)=scalar(member(r,'governorRate'));traj(j)=scalar(member(r,'elapsedMs'));
    if previousMode~=""&&mode(j)~=""&&isfinite(active(j))
        onsetOK(j)=~(previousMode=="NOMINAL"&&mode(j)~="NOMINAL"&&active(j)~=1);
    end
    if isfinite(active(j))&&isfinite(gate(j))&&isfinite(valid(j))
        if active(j)==1||gate(j)==1
            sourceOK(j)=double(valid(j)==1 && isfinite(src(j)) && abs(t(k)-src(j)-H)<1e-7 && ~(active(j)==1&&gate(j)==1));
        else
            sourceOK(j)=1; % no claimed intervention or permission
        end
    end
    e=member(sample(A,'estimator',k),'state');
    p(j,:)=vec(member(e,'pL'),3).';v(j,:)=vec(member(e,'vL'),3).';
    pd(j,:)=vec(member(e,'p'),3).';w(j,:)=vec(member(e,'w'),3).';wl(j,:)=vec(member(e,'wL'),3).';
    ctrl=sample(A,'controller',k);
    raw(j,:)=vec(member(ctrl,'tmp'),4).';applied(j,:)=vec(member(ctrl,'input'),4).';
    loop(j)=1000*scalar(member(ctrl,'controllertime_total'));
    info=member(ctrl,'cbf');
    cbfSuccess(j)=scalar(member(info,'success'));
    bodyTilt(j)=scalar(member(info,'tiltBodyDegrees'));
    cableTilt(j)=scalar(member(info,'tiltCableDegrees'));
    stages=member(info,'discreteCurrentStages');
    if isempty(stages),stages=member(info,'stageValues');end
    if isnumeric(stages)&&isreal(stages)&&~isempty(stages)
        h0=stages(1,:);h0=h0(isfinite(h0));
        if ~isempty(h0),reportedStage0(j)=min(h0);end
    end
end
% Exclude warm-up explicitly; preserve missing diagnostic count.
missingCount=nnz(missing);
sel=find(isFlight);
assert(~isempty(sel),'CBFTraj:NoFlight','No actual phase-f trajectory diagnostics recorded. Start a simulation flight first.');
for q=1:numel(sel)
    j=sel(q);k=idx(j);
    if q==1 || idx(sel(q-1))~=k-1
        % The first recorded flight cycle has no elapsed flight time.
        if isfinite(clock(j)),clockOK(j)=abs(clock(j))<1e-7;end
    else
        prev=sel(q-1);kp=idx(prev);
        if all(isfinite([clock(j),clock(prev)]))
            clockOK(j)=abs(clock(j)-clock(prev)-(t(k)-t(kp)))<1e-7;
        end
    end
    if all(isfinite([clockOK(j),cmd(j),rate(j)]))
        clockOK(j)=clockOK(j)&&abs(cmd(j)-1)<1e-10&&abs(rate(j)-1)<1e-10;
    else
        clockOK(j)=NaN;
    end
end
T=table(t(idx),mode,status,src,active,gate,valid,clock,cmd,rate,jetError,pvError,highError,onsetOK,sourceOK,clockOK,traj,loop, ...
    'VariableNames',{'time','mode','status','sourceStart','previousActive','returnGate','packetValid','virtualTime','governorCommand','governorRate','jetDifference','pvDifference','unchangedOrderDifference','onsetOK','sourceOK','unityClockOK','trajectoryMs','controllerCalculationMs'});
T=[T,array2table([base,target,targetV,p,v,pd,w,wl,raw,applied], ...
    'VariableNames',{'baseX','baseY','baseZ','targetX','targetY','targetZ','targetVx','targetVy','targetVz', ...
    'loadX','loadY','loadZ','loadVx','loadVy','loadVz','bodyX','bodyY','bodyZ', ...
    'bodyWx','bodyWy','bodyWz','cableWx','cableWy','cableWz','rawT','rawTx','rawTy','rawTz','appliedT','appliedTx','appliedTy','appliedTz'})];
T.cbfSuccess=cbfSuccess;T.reportedFirstStageMin=reportedStage0;T.bodyTiltDeg=bodyTilt;T.cableTiltDeg=cableTilt;
T=T(sel,:);
checks=[jetError(sel)==0,pvError(sel)<=1e-12,highError(sel)==0,onsetOK(sel)==1,sourceOK(sel)==1,clockOK(sel)==1];
available=isfinite([jetError(sel),pvError(sel),highError(sel),onsetOK(sel),sourceOK(sel),clockOK(sel)]);
labels=["published28","publishedPV","preservedHigherOrdersAndYaw","confirmedOnset","causalPreviousEvent","unityClock"];
if ~info.modern
    % The legacy waypoint governor is adaptive by design.
    checks=checks(:,1:5);available=available(:,1:5);labels=labels(1:5);
end
C=table(labels(:),repmat(numel(sel),numel(labels),1),sum(available,1).',sum(available&~checks,1).',sum(~available,1).', ...
    'VariableNames',{'check','flightRows','available','mismatched','missing'});
modePath=which('SimSuspendedLoadCBFTrajectoryIntegrated');
assert(~isempty(modePath),'CBFTraj:AuditPath','SimSuspendedLoadCBFTrajectoryIntegrated not on path.');
outDir=fileparts(modePath);output=fullfile(outDir,['CBF_TRAJ_GUI_RESULTS_' info.name '.zip']);
tmp=tempname;mkdir(tmp);cleanup=onCleanup(@()rmdir(tmp,'s')); %#ok<NASGU>
writetable(C,fullfile(tmp,'GUI_INVARIANTS.csv'));
% Decimate only after full-record checks. Retain every mode/event change,
% every anomaly, and a +/-4-cycle neighbourhood of these points.
bad=any(~available|~checks,2);
change=[true;T.mode(2:end)~=T.mode(1:end-1)|T.previousActive(2:end)~=T.previousActive(1:end-1)|T.returnGate(2:end)~=T.returnGate(1:end-1)];
event=find(bad|change|T.controllerCalculationMs>1000*H|T.cbfSuccess==0|T.reportedFirstStageMin<0);
keep=false(height(T),1);keep(1:10:end)=true;keep(end)=true;
for i=1:numel(event)
    keep(max(1,event(i)-4):min(height(T),event(i)+4))=true;
end
writetable(T(keep,:),fullfile(tmp,'GUI_TRACE.csv'));
vbody=w(sel,:);vcable=wl(sel,:);
S=table(numel(sel),missingCount,nnz(T.previousActive==1),nnz(T.returnGate==1),nnz(T.packetValid==0), ...
    rmsNorm(vbody),rmsNorm(vcable),finiteP95(T.trajectoryMs),finiteP95(T.controllerCalculationMs), ...
    nnz(T.controllerCalculationMs>1000*H),finiteMax(T.controllerCalculationMs),height(T(keep,:)), ...
    'VariableNames',{'flightRows','missingOuterFlightDiagnostic','previousInterventions','returnGateRows','invalidPacketRows', ...
    'bodyRateRms','cableRateRms','trajectoryMsP95','controllerCalculationMsP95','controllerCalculationOverPeriod','controllerCalculationMsMax','retainedTraceRows'});
S.correctionMethod=string(info.name);S.periodSeconds=H;
S.cbfSuccessAvailable=nnz(isfinite(T.cbfSuccess));S.cbfReportedFailureRows=nnz(T.cbfSuccess==0);
S.reportedFirstStageAvailable=nnz(isfinite(T.reportedFirstStageMin));
S.reportedFirstStageNegativeRows=nnz(T.reportedFirstStageMin<0);
S.reportedFirstStageMinimum=finiteMin(T.reportedFirstStageMin);
S.bodyTiltMaxDeg=finiteMax(T.bodyTiltDeg);S.cableTiltMaxDeg=finiteMax(T.cableTiltDeg);
writetable(S,fullfile(tmp,'GUI_SUMMARY.csv'));
% Preserve only small preflight tables from this flight initialization.
if ~isempty(folder)&&isfolder(folder)
    dest=fullfile(tmp,'PREFLIGHT');mkdir(dest);
    fs=dir(fullfile(folder,'*.csv'));
    for i=1:numel(fs)
        if fs(i).bytes<=1024^2
            copyfile(fullfile(folder,fs(i).name),fullfile(dest,fs(i).name));
        end
    end
end
fid=fopen(fullfile(tmp,'REPORT.txt'),'wt');
assert(fid>=0,'CBFTraj:Report','Cannot create report.');
fprintf(fid,'CBF trajectory GUI log audit (simulation only)\nMethod: %s\nFlight rows: %d\nMissing outer-flight diagnostics: %d\n',info.name,numel(sel),missingCount);
fprintf(fid,'Invariant checks: mismatches %d, missing values %d\n',sum(C.mismatched),sum(C.missing));
fprintf(fid,'This is an interface audit, NOT full parity against the true-state harness, NOT a safety certificate.\n');
fclose(fid);
% Write temporary archive first; retain previous report if compression fails.
zipTmp=[tempname(outDir) '.zip'];
fs=dir(tmp);fs=fs(~ismember({fs.name},{'.','..'}));
zip(zipTmp,{fs.name},tmp);
[ok,msg]=movefile(zipTmp,output,'f');assert(ok,'CBFTraj:ReportZip','%s',msg);
fprintf('[CBF trajectory] GUI audit: %s\n',output);disp(C);disp(S);
end

function r=sample(A,kind,k)
h=member(member(A,kind),'result');r=[];
if iscell(h)&&k<=numel(h),r=h{k};end
end
function v=member(s,name)
v=[];
if isscalar(s)
    if isstruct(s)&&isfield(s,name),v=s.(name);
    elseif isobject(s)&&isprop(s,name),v=s.(name);end
end
end
function x=vec(v,n)
x=nan(n,1);
if isnumeric(v)&&isreal(v)&&numel(v)==n&&all(isfinite(v(:))),x=double(v(:));end
end
function x=scalar(v)
x=NaN;
if (isnumeric(v)||islogical(v))&&isreal(v)&&isscalar(v)&&isfinite(v),x=double(v);end
end
function x=str(v)
x="";
if ischar(v)||(isstring(v)&&isscalar(v)),x=string(v);end
end
function x=rmsNorm(v)
ok=all(isfinite(v),2);x=NaN;if any(ok),x=sqrt(mean(sum(v(ok,:).^2,2)));end
end
function x=finiteP95(v)
v=sort(v(isfinite(v)));x=NaN;if ~isempty(v),x=v(max(1,ceil(.95*numel(v))));end
end
function x=finiteMax(v)
v=v(isfinite(v));x=NaN;if ~isempty(v),x=max(v);end
end

function x=finiteMin(v)
v=v(isfinite(v));x=NaN;if ~isempty(v),x=min(v);end
end
