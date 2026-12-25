function ctx=ROMCBF_INIT(agent,hlc,policy,cells,pythonExe)
% Sim実行時のみ呼ぶ。MEX生成時には機体パラメータも認証行列も確定しない。
% cells: 任意候補セル。空でも支持面閉包の検証は可能。
if nargin<5,pythonExe='python';end
here=fileparts(mfilename('fullpath'));out=fullfile(here,'GENERATED');
assert(isfolder(out),'先にgenerate_ROMCBFを実行');
addpath(out,'-begin');m=load(fullfile(out,'ROMCBF_GENERATED_MANIFEST.mat'));
assert(m.schemaVersion==170 && strcmp(m.mexExtension,mexext) && strcmp(m.matlabRelease,version('-release')));
assert(strcmpi(which('ROMCBF_step_mex'),fullfile(out,['ROMCBF_step_mex.',mexext])),'MEXパス不一致');
assert(isequal(m.sourceSignature,ROMCBF_SOURCE_SIGNATURE(here)) && strcmp(m.mexHash,ROMCBF_FILE_HASH(fullfile(out,['ROMCBF_step_mex.',mexext]))),'生成物の整合性エラー');
tmp=tempname;mkdir(tmp);cleanup=onCleanup(@()rmdir(tmp,'s')); %#ok<NASGU>
cfg=fullfile(tmp,'flight.json');cert=fullfile(tmp,'flight.mat');
policy=ROMCBF_export_config(agent,hlc,policy,cfg);
assert(~any(ismember(char(pythonExe),[char(34),char(10),char(13)])));
cmd=sprintf('"%s" "%s" --config "%s" --out "%s"',pythonExe,fullfile(here,'certify_REV167.py'),cfg,cert);
[status,log]=system(cmd);assert(status==0 && isfile(cert),'機体値の認証失敗: %s',log);
s=load(cert);theta=s.certificate;
if isempty(cells)
    % 制御ループ前はセンサ結果が未生成でもよい。初回観測で種集合を検査。
    known=[];graph=zeros(53,256);nCell=0;
    report=struct('closedCells',0,'rounds',0,'physicalEdges',0);
else
    [O,n,known]=ROMCBF_obstacles(agent.sensor.result.cbfObservedWorld,[]);
    [graph,nCell,report]=ROMCBF_graph_init(theta,O,n,cells);
end
ctx=struct('certificate',theta,'policy',policy,'graph',graph,'nCell',nCell,'report',report,'known',known,'ready',false);
% 実EKF誤差/入力適用/実HLCの等価性と安全な初期所属が未確認ならreadyにしない。
% 閉包非空だけでは実Simを有効化してはならない。
end
