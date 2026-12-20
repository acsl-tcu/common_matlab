function T=CBF_ARPI_TIMING_REVIEW(file)
% Analyze the actual Sim log. No flight, model or configuration changes.
% Usage: T=CBF_ARPI_TIMING_REVIEW('your_Log.mat');
if nargin==0,[f,p]=uigetfile('*.mat');if isequal(f,0),T=table;return;end;file=fullfile(p,f);end
L=load(file,'log');D=L.log.Data;C=D.agent.controller.result;R=D.agent.reference.result;t=D.t(:);n=min([numel(C),numel(R),numel(t)]);
cols={'time','cbfMs','trajectoryMs','trajectoryOnlyMs','totalMs','cbfCpuMs','trajectoryCpuMs','visible','kind','admissionMs','inputWallMs','coefficientMs','coefficientAdapterMs','coefficientMexWallMs','coefficientKernelMs','coefficientMexInsideMs','prepareMs','screenMs','screenAll','mexGateMs','matlabGateMs','rayCapMs','objectiveMs','regionOldMs','regionCacheHit','planeMs','stopNativeWallMs','stopMexMs','stopKernelMs','stopIndependentMs','stopNativeRejected','localGuideMs','localCorrectionMs','planeRefresh','planeIntentMs','planeRowsMs','planeEigenMs','planeNormalMs','planeSupportMs','applicationSyncMs','packetMs','eventMs','governorMs','nativeSelectionMs','nativeSelectionUsed','nativeSelectionFallback','trueMassKg','massEstimateKg','massUsedKg','massCell','massObserverUpdate','massCellChanged','trueMassVariable','massRateLimitKgPerSec','endpointNativeMs','endpointNativeUsed','endpointExactRows','endpointSkippedRows','endpointMarginLowerBound','massGroup','massGroupChanged','massRenewalTargetIndex','massRenewalRepair','massRenewalMs','massTransferMs','massRenewalMargin','massInputKg','directMassRefresh'};
A=nan(n,numel(cols));used=false(n,1);status=strings(n,1);seen=false(n,1);
for i=1:n
 c=entry(C,i);r=entry(R,i);b=get(c,'cbf',[]);tr=get(r,'cbfTraj',[]);
 if ~isstruct(b),continue;end
 st=string(get(b,'status',''));if isscalar(st)&&startsWith(st,'ARPI_'),status(i)=st;seen(i)=true;end
 if ~strcmp(get(b,'status',''),'ARPI_admitted'),continue;end
 s=get(b,'stepReport',[]);it=get(s,'inputTiming',[]);d=get(it,'coefficientDetail',[]);ss=get(s,'stopSearch',[]);
 cb=num(b,'elapsedMs');rt=num(tr,'elapsedMs');used(i)=true;
 A(i,:)=[t(i),cb,rt,num(tr,'trajectoryOnlyMs'),cb+rt,num(b,'cbfCpuMs'),num(tr,'cpuMs'),num(b,'observedParts'),num(b,'rpiInputMode'),num(b,'admissionMs'),num(s,'inputWallMs'),num(it,'coefficientMs'),num(d,'adapterMs'),num(d,'mexWallMs'),num(d,'kernelMs'),num(d,'mexInsideMs'),num(it,'prepareMs'),num(it,'screenMs'),num(it,'screenAll'),num(it,'mexGateMs'),num(it,'matlabGateMs'),num(it,'rayCapMs'),num(it,'objectiveMs'),num(s,'regionOldMs'),num(s,'regionCacheHit'),num(s,'planeWallMs'),num(ss,'nativeWallMs'),num(ss,'mexMs'),num(ss,'kernelMs'),num(ss,'independentMs'),num(ss,'nativeRejected'),num(tr,'arpiGuideMs'),num(tr,'correctionStepMs'),num(s,'planeRefresh'),num(s,'planeIntentMs'),num(s,'planeRowsMs'),num(s,'planeEigenMs'),num(s,'planeNormalMs'),num(s,'planeSupportMs'),num(tr,'applicationSyncMs'),num(tr,'packetMs'),num(tr,'eventMs'),num(tr,'governorMs'),num(it,'nativeSelectionMs'),num(it,'nativeSelectionUsed'),num(it,'nativeSelectionFallback'),num(b,'simTrueMassKg'),num(b,'massEstimatorKg'),num(b,'massUsedKg'),num(b,'massCell'),num(b,'massObserverUpdate'),num(b,'massCellChanged'),num(b,'trueMassVariable'),num(b,'massRateLimitKgPerSec'),num(it,'endpointNativeMs'),num(it,'endpointNativeUsed'),num(it,'endpointExactRows'),num(it,'endpointSkippedRows'),num(it,'screenMarginLowerBound'),num(b,'massGroup'),num(b,'massGroupChanged'),num(b,'massRenewalTargetIndex'),num(b,'massRenewalRepair'),num(b,'massRenewalMs'),num(b,'massTransferMs'),num(s,'renewalMargin'),num(b,'massInputKg'),num(b,'directMassRefresh')];
end
T=array2table(A(used,:),'VariableNames',cols);[~,ia]=unique(round(T.time*1e8),'last');T=T(sort(ia),:);
S=sortrows(T(T.totalMs>25,:),'totalMs','descend');S10=sortrows(T(T.totalMs>10,:),'totalMs','descend');[folder,name]=fileparts(char(file));if isempty(folder),folder=pwd;end
writetable(T,fullfile(folder,[name,'_ARPI_TIMING.csv']));writetable(S,fullfile(folder,[name,'_ARPI_SPIKES.csv']));writetable(S10,fullfile(folder,[name,'_ARPI_OVER10MS.csv']));
writetable(sortrows(T(T.totalMs>7,:),'totalMs','descend'),fullfile(folder,[name,'_ARPI_OVER7MS.csv']));
writetable(table(t(find(seen)),status(seen),'VariableNames',{'time','status'}),fullfile(folder,[name,'_ARPI_STATUS.csv']));
fprintf('[ARPI Timing] cycles=%d over25=%d\n',height(T),height(S));if ~isempty(T),fprintf('CBF + trajectory mean=%g ms, max=%g ms\n',mean(T.totalMs,'omitnan'),max(T.totalMs,[],'omitnan'));end
disp(S); % nested timers overlap; do not sum all nested columns.
end
function x=entry(a,i)
if iscell(a),x=a{i};else,x=a(i);end
end
function v=get(s,k,default)
v=default;if isstruct(s)&&isscalar(s)&&isfield(s,k),v=s.(k);end
end
function v=num(s,k)
v=get(s,k,NaN);if ~(isnumeric(v)||islogical(v))||~isscalar(v),v=NaN;else,v=double(v);end
end
