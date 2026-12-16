function zipPath = CBF_COLLECT_ACTIVE_GUI(action, varargin)
% CBF_COLLECT_ACTIVE_GUI  Runtime-first GUI dependency snapshot.
%   CBF_COLLECT_ACTIVE_GUI('start');
%   mainGUI
%   % Run flight, result plots, video and other required GUI callbacks.
%   zipPath = CBF_COLLECT_ACTIVE_GUI('export');
%   disp(zipPath); % one char path, or a cell array of paths if split
%   Each final ZIP is at most 500,000,000 bytes (500 MB).
% All observed user files are included, regardless of Sim name.
% mainGUI is archived but its unrelated mode menu is not expanded.
% Expand direct, named, handle and configurable branch references recursively
% from observed/explicit source files. ONLY CBF_GENERATOR is copied in full.
% ExtraRoots are path mappings/search roots, NEVER recursive copy requests.
% No simulation source is changed.
% See README_JA.txt. Profiling is not suitable for real-time benchmarks.

if nargin < 1 || isempty(action), action = 'export'; end
zipPath = '';
switch lower(char(action))
    case 'start'
        profile off;
        profile clear;
        profile on;
        fprintf('[CBF EXPORT] Recording started. Run mainGUI and exercise the GUI.\n');
        fprintf('[CBF EXPORT] After all GUI actions: CBF_COLLECT_ACTIVE_GUI(''export'')\n');
        return
    case 'selftest'
        cbf_selftest();
        return
    case 'export'
        % continue
    otherwise
        error('CBF_COLLECT_ACTIVE_GUI:Action','Use ''start'', ''export'' or ''selftest''.');
end

ip = inputParser;
addParameter(ip,'ProjectRoot','',@(x)ischar(x)||isstring(x));
addParameter(ip,'ActiveSim','',@(x)ischar(x)||isstring(x));
addParameter(ip,'GeneratorRoots',{},@(x)iscell(x)||isstring(x)||ischar(x));
addParameter(ip,'ExtraRoots',{},@(x)iscell(x)||isstring(x));
addParameter(ip,'ExtraNames',{},@(x)iscell(x)||isstring(x));
addParameter(ip,'ExtraFiles',{},@(x)iscell(x)||isstring(x));
addParameter(ip,'OutputZip','',@(x)ischar(x)||isstring(x));
addParameter(ip,'IncludeCommentedChoices',true,@(x)islogical(x)&&isscalar(x));
addParameter(ip,'MaxRounds',50,@(x)isnumeric(x)&&isscalar(x)&&x>=1&&x<=200);
parse(ip,varargin{:}); o=ip.Results;
if ~usejava('jvm'),error('CBF_COLLECT_ACTIVE_GUI:JVM','MATLAB with JVM is required for ZIP creation.');end

% Capture the table even if profiling was stopped manually. Do not clear it.
prof=struct(); profilerOn=false; profileError='';
try
    st=profile('status');
    profilerOn=strcmpi(char(st.ProfilerStatus),'on');
    prof=profile('info');
    profile off;
catch ME
    profileError=ME.message;
    try,profile off;catch,end
end

% Use the actual observed mainGUI path if available (not a Sim-name guess).
mainPath=which('mainGUI');
observedMain={};
if isfield(prof,'FunctionTable')
    for k=1:numel(prof.FunctionTable)
        f=cbf_profile_field(prof.FunctionTable(k),'FileName');
        [~,base,ext]=fileparts(f);
        if strcmpi(base,'mainGUI') && strcmpi(ext,'.m') && isfile(f)
            observedMain{end+1}=cbf_abs(f); %#ok<AGROW>
        end
    end
end
observedMain=unique(observedMain,'stable');
if isempty(char(o.ProjectRoot))
    if numel(observedMain)==1
        mainPath=observedMain{1};
    elseif numel(observedMain)>1
        error('CBF_COLLECT_ACTIVE_GUI:MultipleMain', ...
            'Multiple mainGUI paths observed. Specify ProjectRoot; all observed files will still be collected.');
    end
    if isempty(mainPath)
        error('CBF_COLLECT_ACTIVE_GUI:MainMissing','mainGUI not found. Specify ProjectRoot.');
    end
    root=cbf_abs(fileparts(mainPath));
else
    root=cbf_abs(char(o.ProjectRoot));
    mainPath=fullfile(root,'mainGUI.m');
end
if ~isfolder(root),error('ProjectRoot not found: %s',root);end
if cbf_is_matlabroot(root),error('ProjectRoot must be outside MATLAB installation.');end
if ~isfile(mainPath),error('mainGUI.m not found: %s',mainPath);end
mainPath=cbf_abs(mainPath);
entryFiles=unique([{mainPath},observedMain],'stable');

extraRoots=cbf_as_cell(o.ExtraRoots);
for j=1:numel(extraRoots)
    extraRoots{j}=cbf_abs(extraRoots{j});
    if ~isfolder(extraRoots{j}), error('ExtraRoots{%d} not found',j); end
end
extraNames=cbf_as_cell(o.ExtraNames);
extraFiles=cbf_as_cell(o.ExtraFiles);

zipPath=char(o.OutputZip);
if isempty(zipPath)
    stem=['CBF_ACTIVE_GUI_' datestr(now,'yyyymmdd_HHMMSS')];
    zipPath=fullfile(root,[stem '.zip']);
    suffix=1;
    while cbf_output_exists(zipPath)
        zipPath=fullfile(root,sprintf('%s_%03d.zip',stem,suffix));
        suffix=suffix+1;
    end
elseif ~cbf_is_absolute(zipPath)
    zipPath=fullfile(root,zipPath);
end
[~,~,ext]=fileparts(zipPath);
if isempty(ext),zipPath=[zipPath '.zip'];elseif ~strcmpi(ext,'.zip'),error('OutputZip must end in .zip');end
zipPath=cbf_abs(zipPath);
if cbf_output_exists(zipPath),error('Output already exists: %s',zipPath);end
[outdir,~,~]=fileparts(zipPath);
if ~isfolder(outdir),mkdir(outdir);end

found=containers.Map('KeyType','char','ValueType','char');
roots={}; problems={}; unresolved={}; runtimeFiles={}; runtimeUnresolved={}; runtimeRows=cell(0,5);
branchRows=cell(0,5); branchFiles={}; branchReview={};
toolboxNames={};
if ~isempty(profileError),problems{end+1}=['Profiler: ' profileError];end
if ~profilerOn
    problems{end+1}='Profiler was OFF at export: saved table may be incomplete or stale. Repeat start -> mainGUI -> GUI actions -> export.';
end
for k=1:numel(entryFiles)
    cbf_include(found,entryFiles{k},'entry-only:not-analyzed');
end

% No Sim-name exclusions. Every observed file is considered before analysis.
if isfield(prof,'FunctionTable')
    tab=prof.FunctionTable;
    for k=1:numel(tab)
        raw=cbf_profile_field(tab(k),'FileName');
        name=cbf_profile_field(tab(k),'FunctionName');
        calls=cbf_profile_field(tab(k),'NumCalls');
        f=raw;
        status='NO_FILE_REPORTED';
        if ~isempty(f)
            if isfile(f)
                f=cbf_abs(f);
                if cbf_is_matlabroot(f)
                    status='MATLAB_INSTALLATION_NOT_COPIED';
                elseif cbf_is_exporter(f)
                    status='COLLECTOR_NOT_COPIED';
                else
                    cbf_include(found,f,'runtime-observed');
                    runtimeFiles{end+1}=f; %#ok<AGROW>
                    status='RUNTIME_SOURCE';
                    if cbf_is_source(f) && ~any(strcmpi(f,entryFiles))
                        roots{end+1}=f; %#ok<AGROW>
                    end
                end
            elseif cbf_is_matlabroot(f)
                status='MATLAB_INSTALLATION_NOT_COPIED';
            else
                status='REPORTED_FILE_NOT_FOUND';
                runtimeUnresolved{end+1}=['Profiler file not found: ' raw ' (' name ')'];
                unresolved{end+1}=runtimeUnresolved{end}; %#ok<AGROW>
            end
        end
        runtimeRows(end+1,:)={name,raw,f,calls,status}; %#ok<AGROW>
    end
end
runtimeFiles=unique(runtimeFiles,'stable');
if isempty(runtimeFiles)
    problems{end+1}='No user runtime files observed. This is not a valid runtime snapshot.';
end
if ~any(ismember(runtimeFiles,entryFiles))
    problems{end+1}='mainGUI was not observed. Verify start was executed before mainGUI.';
end

% Legacy ActiveSim is accepted only as an optional extra seed; never filters.
if ~isempty(char(o.ActiveSim))
    extraNames=[extraNames,{char(o.ActiveSim)}];
end
for k=1:numel(extraNames)
    f=cbf_resolve_name(extraNames{k});
    if isempty(f)
        unresolved{end+1}=['ExtraNames not found: ' extraNames{k}]; %#ok<AGROW>
    elseif ~cbf_is_matlabroot(f) && ~cbf_is_exporter(f)
        cbf_include(found,f,'manual-extra-name');
        if cbf_is_source(f)&&~any(strcmpi(f,entryFiles)),roots{end+1}=f;end %#ok<AGROW>
    end
end
for k=1:numel(extraFiles)
    f=cbf_abs(extraFiles{k});
    if ~isfile(f)
        unresolved{end+1}=['ExtraFiles not found: ' f]; %#ok<AGROW>
    elseif ~cbf_is_matlabroot(f) && ~cbf_is_exporter(f)
        cbf_include(found,f,'manual-extra-file');
        if cbf_is_source(f)&&~any(strcmpi(f,entryFiles)),roots{end+1}=f;end %#ok<AGROW>
    end
end

% Multiple rounds: MATLAB DIRECT static dependencies (toponly), iterated
% until closure, with no Sim-name filter, plus literal names/data.
% mainGUI is intentionally not expanded. Generator is copied separately.
analyzed=containers.Map('KeyType','char','ValueType','logical');
scanned=containers.Map('KeyType','char','ValueType','logical');
roots=unique(roots,'stable');
for roundNo=1:o.MaxRounds
    todo={};
    for k=1:numel(roots)
        f=roots{k};
        if cbf_is_source(f) && ~any(strcmpi(f,entryFiles)) && ~isKey(analyzed,f)
            todo{end+1}=f; %#ok<AGROW>
            analyzed(f)=true;
        end
    end
    if ~isempty(todo)
        fprintf('[CBF EXPORT] Static round %d: %d roots\n',roundNo,numel(todo));
        try
            [deps,products]=matlab.codetools.requiredFilesAndProducts(todo,'toponly');
            [found,roots]=cbf_add_deps(found,roots,deps,entryFiles);
            if ~isempty(products), toolboxNames=[toolboxNames,{products.Name}]; end %#ok<AGROW>
        catch ME
            problems{end+1}=['batch static round ' num2str(roundNo) ': ' ME.message]; %#ok<AGROW>
            for k=1:numel(todo)
                try
                    [deps,products]=matlab.codetools.requiredFilesAndProducts(todo{k},'toponly');
                    [found,roots]=cbf_add_deps(found,roots,deps,entryFiles);
                    if ~isempty(products),toolboxNames=[toolboxNames,{products.Name}];end %#ok<AGROW>
                catch E
                    problems{end+1}=[todo{k} ' : ' E.message]; %#ok<AGROW>
                end
            end
        end
    end

    % Includes code/string-selected branches and narrow commented choices.
    % Arbitrary commented-out code is not traversed.
    scanPaths=keys(found);
    newly={};
    for k=1:numel(scanPaths)
        file=scanPaths{k};
        if ~strcmpi(cbf_ext(file),'.m') || isKey(scanned,file),continue;end
        scanned(file)=true;
        % Do not expand mainGUI candidate arrays.
        if any(strcmpi(file,entryFiles)), continue; end
        try
            [candidates,assets]=cbf_literal_candidates(file,o.IncludeCommentedChoices);
            for j=1:size(candidates,1)
                name=candidates{j,1}; kind=candidates{j,2};
                [dep,status]=cbf_resolve_reference(name,file,kind);
                if ~isempty(dep) && cbf_is_callable_file(dep) && ~cbf_is_matlabroot(dep) && ~cbf_is_exporter(dep)
                    wasPresent=isKey(found,dep);
                    cbf_include(found,dep,[kind '-in:' file]);
                    branchFiles{end+1}=dep; %#ok<AGROW>
                    if ~wasPresent && cbf_is_source(dep) && ~any(strcmpi(dep,entryFiles))
                        newly{end+1}=dep; %#ok<AGROW>
                    end
                    branchRows(end+1,:)={file,name,kind,dep,status}; %#ok<AGROW>
                elseif strcmp(status,'UNRESOLVED_EXPLICIT')
                    branchRows(end+1,:)={file,name,kind,'',status}; %#ok<AGROW>
                    branchReview{end+1}=[file ' : ' kind ' : ' name]; %#ok<AGROW>
                end
            end
            for j=1:numel(assets)
                dep=cbf_find_resource(assets{j},file,root,extraRoots);
                if ~isempty(dep) && ~cbf_is_matlabroot(dep) && ~cbf_is_exporter(dep)
                    cbf_include(found,dep,['literal-data-in:' file]);
                    branchFiles{end+1}=dep; %#ok<AGROW>
                    branchRows(end+1,:)={file,assets{j},'literal-data',dep,'RESOLVED'}; %#ok<AGROW>
                else
                    branchReview{end+1}=[file ' : resource candidate : ' assets{j}]; %#ok<AGROW>
                end
            end
        catch ME
            problems{end+1}=['literal scan ' file ': ' ME.message]; %#ok<AGROW>
        end
    end
    roots=unique([roots,newly],'stable');
    hasMore=false;
    for k=1:numel(roots)
        if cbf_is_source(roots{k}) && ~any(strcmpi(roots{k},entryFiles)) && ~isKey(analyzed,roots{k})
            hasMore=true; break
        end
    end
    if ~hasMore,break;end
end
% Explicitly report any incomplete closure when iteration cap was hit.
for k=1:numel(roots)
    if cbf_is_source(roots{k}) && ~any(strcmpi(roots{k},entryFiles)) && ~isKey(analyzed,roots{k})
        unresolved{end+1}=['UNANALYZED (MaxRounds reached): ' roots{k}]; %#ok<AGROW>
    end
end

% Full generator snapshot, independent of which generated function ran.
% Search known project locations plus ancestors of actual files/path entries.
% All discovered copies are retained separately; no generator is executed.
[generatorRoots,genIssues]=cbf_generator_roots(root,extraRoots,keys(found),o.GeneratorRoots);
unresolved=[unresolved,genIssues];
generatorDirs={}; generatorFiles={}; generatorRows=cell(0,4);
for k=1:numel(generatorRoots)
    gr=generatorRoots{k};
    [gf,gd,gi]=cbf_walk_generator(gr);
    generatorFiles=[generatorFiles,gf]; %#ok<AGROW>
    generatorDirs=[generatorDirs,gd]; %#ok<AGROW>
    unresolved=[unresolved,gi]; %#ok<AGROW>
    for j=1:numel(gf),cbf_include(found,gf{j},'generator-full-tree');end
    generatorRows(end+1,:)={gr,num2str(numel(gf)),num2str(numel(gd)),num2str(numel(gi))}; %#ok<AGROW>
end
generatorFiles=unique(generatorFiles,'stable');
generatorDirs=unique(generatorDirs,'stable');
if isempty(generatorRoots),unresolved{end+1}='CBF_GENERATOR folder not found. Use GeneratorRoots to specify its actual folder.';end

% Warn about dynamic file loading in included executable sources. Comments
% are stripped before checking. This is a review list, not automatic copying.
dynamicReview={};
allPaths=sort(keys(found));
for k=1:numel(allPaths)
    f=allPaths{k};
    if ~strcmpi(cbf_ext(f),'.m'),continue;end
    try
        code=cbf_strip_comments(fileread(f));
        pats=regexp(code,'(?<![A-Za-z0-9_])(feval|str2func|eval|load|fopen|readtable|readmatrix|imread|readstruct|importdata|addpath|run|load_system)\s*\(', 'tokens');
        if ~isempty(pats)
            dynamicReview{end+1}=sprintf('%s : %s',f,strjoin(unique(cellfun(@(x)x{1},pats,'UniformOutput',false)),', ')); %#ok<AGROW>
        end
    catch
    end
end

% Stage ordinary new files using byte copies, not source ACL/attributes.
% Only the private temporary directory is deleted; original files are not modified.
stage=cbf_abs(tempname);
mkdir(stage);
cleanup=onCleanup(@() cbf_remove_stage(stage)); %#ok<NASGU>
original={}; inside={}; why={}; copyErrors={};
for k=1:numel(generatorDirs)
    dest=fullfile(stage,cbf_archive_name(generatorDirs{k},root,extraRoots));
    if ~isfolder(dest)
        [ok,msg]=mkdir(dest);
        if ~ok,copyErrors{end+1}=[generatorDirs{k} ' : ' msg];end %#ok<AGROW>
    end
end
for k=1:numel(allPaths)
    f=allPaths{k};
    if strcmpi(f,zipPath),copyErrors{end+1}=['Output cannot be included in itself: ' f];continue;end %#ok<AGROW>
    rel=cbf_archive_name(f,root,extraRoots);
    dest=fullfile(stage,rel);
    try
        folder=fileparts(dest);
        if ~isfolder(folder),mkdir(folder);end
        if isfile(dest)||isfolder(dest),error('Archive path collision: %s',rel);end
        cbf_copy_bytes(f,dest);
        original{end+1}=f;inside{end+1}=strrep(rel,filesep,'/');why{end+1}=found(f); %#ok<AGROW>
    catch ME
        if isfile(dest) && ~any(strcmpi(strrep(rel,filesep,'/'),inside))
            try,delete(dest);catch,end
        end
        copyErrors{end+1}=[f ' : ' ME.message]; %#ok<AGROW>
    end
end
runtimeMissing=[setdiff(runtimeFiles,original,'stable'),unique(runtimeUnresolved,'stable')];
branchFiles=unique(branchFiles,'stable');
branchMissing=setdiff(branchFiles,original,'stable');
selectedMissing=setdiff(allPaths,original,'stable');
generatorMissing=setdiff(generatorFiles,original,'stable');
for k=1:numel(generatorDirs)
    if ~isfolder(fullfile(stage,cbf_archive_name(generatorDirs{k},root,extraRoots)))
        generatorMissing{end+1}=['DIRECTORY: ' generatorDirs{k}]; %#ok<AGROW>
    end
end
cbf_csv_manifest(fullfile(stage,'MANIFEST_FILES.csv'),original,inside,why);
sizeRows=cell(numel(inside),2);
for k=1:numel(inside)
    a=dir(fullfile(stage,inside{k}));
    sizeRows(k,:)={inside{k},num2str(a.bytes,'%.0f')};
end
cbf_write_csv(fullfile(stage,'MANIFEST_FILE_SIZES.csv'),{'zip_path','bytes'},sizeRows);
cbf_write_csv(fullfile(stage,'MANIFEST_RUNTIME_FUNCTIONS.csv'), ...
    {'function_name','profiler_file','resolved_file','num_calls','status'},runtimeRows);
cbf_write_csv(fullfile(stage,'MANIFEST_GENERATOR_ROOTS.csv'), ...
    {'source_root','discovered_files','discovered_directories','walk_issues'},generatorRows);
cbf_write_list(fullfile(stage,'MANIFEST_EXECUTED.txt'),runtimeFiles);
cbf_write_csv(fullfile(stage,'MANIFEST_BRANCH_REFERENCES.csv'), ...
    {'caller_file','reference','reference_kind','resolved_file','status'},branchRows);
cbf_write_list(fullfile(stage,'MANIFEST_BRANCH_FILES.txt'),branchFiles);
cbf_write_list(fullfile(stage,'MANIFEST_BRANCH_MISSING.txt'),branchMissing);
cbf_write_list(fullfile(stage,'MANIFEST_BRANCH_REVIEW.txt'),unique(branchReview,'stable'));
cbf_write_list(fullfile(stage,'MANIFEST_SELECTED_MISSING.txt'),selectedMissing);
staticFiles={};
for k=1:numel(allPaths)
    if contains(['|' found(allPaths{k}) '|'],'|static-dependency|')
        staticFiles{end+1}=allPaths{k}; %#ok<AGROW>
    end
end
cbf_write_list(fullfile(stage,'MANIFEST_STATIC_DEPENDENCIES.txt'),staticFiles);
cbf_write_list(fullfile(stage,'MANIFEST_NOT_EXECUTED_INCLUDED.txt'),setdiff(original,runtimeFiles,'stable'));
cbf_write_list(fullfile(stage,'MANIFEST_MATLAB_PATH.txt'),[{['pwd: ' pwd]},strsplit(path(),pathsep())]);
cbf_write_list(fullfile(stage,'MANIFEST_RUNTIME_MISSING.txt'),runtimeMissing);
cbf_write_list(fullfile(stage,'MANIFEST_GENERATOR_MISSING.txt'),generatorMissing);
cbf_write_list(fullfile(stage,'MANIFEST_GENERATOR_FILES.txt'),generatorFiles);
cbf_write_list(fullfile(stage,'MANIFEST_GENERATOR_DIRS.txt'),generatorDirs);
cbf_write_list(fullfile(stage,'MANIFEST_ANALYSIS_ERRORS.txt'),unique(problems,'stable'));
cbf_write_list(fullfile(stage,'MANIFEST_UNRESOLVED.txt'),unique(unresolved,'stable'));
cbf_write_list(fullfile(stage,'MANIFEST_COPY_ERRORS.txt'),copyErrors);
cbf_write_list(fullfile(stage,'MANIFEST_DYNAMIC_REVIEW.txt'),dynamicReview);
cbf_write_list(fullfile(stage,'MANIFEST_TOOLBOXES.txt'),unique(toolboxNames,'stable'));
complete=profilerOn && ~isempty(runtimeFiles) && isempty(problems) && ...
    isempty(unresolved) && isempty(copyErrors) && isempty(runtimeMissing) && ...
    ~isempty(generatorRoots) && isempty(generatorMissing) && ...
    isempty(branchMissing) && isempty(selectedMissing) && isempty(branchReview);
summary={...
    'Collector: runtime + referenced branches, full-generator only, 20261125 REV3',...
    ['Generated: ' datestr(now,31)], ...
    ['MATLAB version: ' version], ...
    ['ProjectRoot: ' root], ...
    ['mainGUI entry (NOT statically expanded): ' mainPath], ...
    ['Profiler on at capture: ' mat2str(profilerOn)], ...
    sprintf('Profiler function records: %d',size(runtimeRows,1)),...
    sprintf('Runtime files: %d',numel(runtimeFiles)),...
    sprintf('Runtime files not archived: %d',numel(runtimeMissing)),...
    sprintf('Generator roots: %d',numel(generatorRoots)),...
    sprintf('Generator files: %d',numel(generatorFiles)),...
    sprintf('Generator files not archived: %d',numel(generatorMissing)),...
    sprintf('Static dependency files: %d',numel(staticFiles)),...
    sprintf('Branch candidate files: %d',numel(branchFiles)),...
    sprintf('Branch candidate files not executed: %d',numel(setdiff(branchFiles,runtimeFiles))),...
    sprintf('Branch candidate files not archived: %d',numel(branchMissing)),...
    sprintf('Branch review items: %d',numel(unique(branchReview))),...
    sprintf('Selected files not archived: %d',numel(selectedMissing)),...
    ['IncludeCommentedChoices: ' mat2str(o.IncludeCommentedChoices)],...
    sprintf('Archived files: %d',numel(original)),...
    sprintf('Analyzer/review errors: %d',numel(problems)),...
    sprintf('Unresolved items: %d',numel(unresolved)),...
    sprintf('Copy errors: %d',numel(copyErrors)),...
    ['Recorded-scope checks passed: ' mat2str(complete)],...
    sprintf('Dynamic-call review sources: %d',numel(dynamicReview)),...
    'Dynamic references may remain unresolved even when recorded-scope checks pass.',...
    'No selected-Sim filter; every observed user file is eligible.',...
    'Only CBF_GENERATOR is recursively copied in full; mainGUI mode menus are not expanded. ExtraRoots do not trigger recursive copying.',...
    'This is an export-time source snapshot, not a historical byte trace or proof of all dynamic dependencies.',...
    'Review all MANIFEST_* and remove sensitive content before sharing.'};
cbf_write_list(fullfile(stage,'MANIFEST_SUMMARY.txt'),summary);
cbf_write_list(fullfile(stage,'README_RESTORE.txt'),{...
    'Runtime-first MATLAB GUI snapshot; no Sim-name filtering.',...
    'project/ contains paths relative to mainGUI; extra_N/ and external/ contain other sources.',...
    'CBF_GENERATOR is included in full at its mapped original path (including unexecuted code/data).',...
    'MANIFEST_RUNTIME_FUNCTIONS.csv records profiler entries, including MATLAB/builtin records when reported.',...
    'MANIFEST_FILES.csv gives actual archived paths and provenance.',...
    'MANIFEST_BRANCH_REFERENCES.csv records resolved branch candidates with caller provenance.',...
    'MANIFEST_BRANCH_REVIEW.txt lists unresolved explicit references and resource candidates; review dynamic calls separately.',...
    'Review missing/error lists and generator roots; do not treat a ZIP as proof of completeness.',...
    'Configure MATLAB path after extracting. MathWorks installation is not copied.',...
    'Source content is read at export; do not edit files between flight and export.',...
    'No original file permissions, owner, ACL or elevated privileges are requested by the collector.'});
% Only the archive-output step is changed: retain ordinary, independent ZIPs.
zipPath=cbf_zip_export(stage,zipPath,500000000);
if ischar(zipPath), displayedPaths={zipPath};else,displayedPaths=zipPath;end
for j=1:numel(displayedPaths)
    info=dir(displayedPaths{j});
    fprintf('[CBF EXPORT] Created %s (%.3f MB)\n',displayedPaths{j},info.bytes/1e6);
end
fprintf('[CBF EXPORT] Branch candidates=%d (missing=%d, review=%d)\n',numel(branchFiles),numel(branchMissing),numel(unique(branchReview)));
fprintf('[CBF EXPORT] Archived=%d, runtime=%d (missing=%d), generator=%d (missing=%d)\n',...
    numel(original),numel(runtimeFiles),numel(runtimeMissing),numel(generatorFiles),numel(generatorMissing));
if ~complete
    warning('CBF_COLLECT_ACTIVE_GUI:Review', ...
        'ZIP created with review items. Inspect MANIFEST_SUMMARY and missing/error lists.');
end
end

function c=cbf_as_cell(x)
if isempty(x),c={};elseif isstring(x),c=cellstr(x);elseif iscell(x),c=x;else,c={x};end
c=c(:)';
for i=1:numel(c),c{i}=char(c{i});end
end

function [found,roots]=cbf_add_deps(found,roots,deps,entryFiles)
if isstring(deps),deps=cellstr(deps);end
for j=1:numel(deps)
    f=char(deps{j});
    if ~isfile(f),continue;end
    f=cbf_abs(f);
    if ~cbf_is_matlabroot(f) && ~cbf_is_exporter(f)
        cbf_include(found,f,'static-dependency');
        if cbf_is_source(f)&&~any(strcmpi(f,entryFiles)),roots{end+1}=f;end %#ok<AGROW>
    end
end
end

function cbf_include(mp,f,reason)
if ~isfile(f),return;end
f=cbf_abs(f);
if cbf_is_matlabroot(f),return;end
if isKey(mp,f)
    val=mp(f);
    if ~contains(['|' val '|'],['|' reason '|'])
        mp(f)=[val '|' reason];
    end
else
    mp(f)=reason;
end
end

function out=cbf_resolve_name(name)
out='';
name=char(name);
if isempty(name),return;end
if isfile(name),out=cbf_abs(name);return;end
try
    x=which(name);
    if ~isempty(x) && isfile(x),out=cbf_abs(x);end
catch
end
end

function tf=cbf_is_source(f)
ext=lower(cbf_ext(f));
tf=any(strcmp(ext,{'.m','.p','.mlx','.mlapp','.slx','.mdl'}));
end
function tf=cbf_is_callable_file(f)
tf=cbf_is_source(f) || startsWith(lower(cbf_ext(f)),'.mex');
end
function ext=cbf_ext(f)
[~,~,ext]=fileparts(f);
end
function tf=cbf_is_exporter(f)
[~,name,~]=fileparts(f);
tf=strcmpi(name,'CBF_COLLECT_ACTIVE_GUI') || strcmpi(name,'CBF_COLLECT_RUN_PACKAGE');
end

function [candidates,assets]=cbf_literal_candidates(f,includeComments)
% Lexical supplement to MATLAB dependency analyzer. Never execute code.
% Keep branch bodies irrespective of if/switch outcome; no folder sweep.
raw=fileread(f);code=cbf_strip_comments(raw);
candidates=cell(0,2);
% Extract string literals BEFORE masking them for code-token scanning.
% Match paired quotes; doubled quotes are not bare identifiers.
q=regexp(code,'(?:"([A-Za-z][A-Za-z0-9_.]*)"|''([A-Za-z][A-Za-z0-9_.]*)'')','tokens');
for j=1:numel(q)
    t=q{j};t=t(~cellfun('isempty',t));if isempty(t),continue;end
    name=t{1};kind='literal-name';
    if ~isempty(regexpi(name,'\.(m|p|mlx|mlapp|mex[a-z0-9]+)$','once')),kind='literal-source';end
    candidates(end+1,:)={name,kind}; %#ok<AGROW>
end
% Explicit string dispatch references are stronger than ordinary labels.
t=regexp(code,'\b(?:feval|str2func|run)\s*\(\s*[''"]([A-Za-z][A-Za-z0-9_.]*)[''"]','tokens');
for j=1:numel(t),candidates(end+1,:)={t{j}{1},'explicit-dispatch'};end %#ok<AGROW>
% Use the same quote/transpose lexer to mask strings, so messages containing
% e.g. foo() do not turn into fake direct function references.
mask=cbf_strip_comments(raw,true);
t=regexp(mask,'(?<![A-Za-z0-9_.])([A-Za-z][A-Za-z0-9_]*)\s*\(','tokens');
for j=1:numel(t),candidates(end+1,:)={t{j}{1},'direct-call-candidate'};end %#ok<AGROW>
t=regexp(mask,'@\s*([A-Za-z][A-Za-z0-9_.]*)','tokens');
for j=1:numel(t),candidates(end+1,:)={t{j}{1},'function-handle'};end %#ok<AGROW>
t=regexp(mask,'(?m)^\s*classdef[^\r\n<]*<\s*([A-Za-z][A-Za-z0-9_.]*(?:\s*&\s*[A-Za-z][A-Za-z0-9_.]*)*)','tokens');
for j=1:numel(t)
    names=regexp(t{j}{1},'[A-Za-z][A-Za-z0-9_.]*','match');
    for k=1:numel(names),candidates(end+1,:)={names{k},'superclass'};end %#ok<AGROW>
end
% obj.method(...) inside @Class: resolve only exact sibling method files,
% never every method in a class or every file in a directory.
t=regexp(mask,'\b(?:obj|self|this)\.([A-Za-z][A-Za-z0-9_]*)\s*\(','tokens');
for j=1:numel(t),candidates(end+1,:)={t{j}{1},'sibling-method'};end %#ok<AGROW>
% Narrow commented choices: only standalone assignments of a quoted name
% to a variable that also has an active quoted assignment in this source.
% Examples: sceneName='scene_gate_square'; flightRouteGenerator="gen_wp_x".
if includeComments
    a=regexp(code,'(?m)^\s*([A-Za-z][A-Za-z0-9_]*)\s*=\s*[''"]([A-Za-z][A-Za-z0-9_.]*)[''"]\s*;','tokens');
    vars={};
    for k=1:numel(a)
        [activeDep,~]=cbf_resolve_reference(a{k}{2},f,'literal-name');
        if ~isempty(activeDep) && cbf_is_callable_file(activeDep) && ~cbf_is_matlabroot(activeDep)
            vars{end+1}=a{k}{1}; %#ok<AGROW>
        end
    end
    c=regexp(raw,'(?m)^\s*%\s*([A-Za-z][A-Za-z0-9_]*)\s*=\s*[''"]([A-Za-z][A-Za-z0-9_.]*)[''"]\s*;','tokens');
    for j=1:numel(c)
        if any(strcmp(c{j}{1},vars))
            candidates(end+1,:)={c{j}{2},'commented-choice'}; %#ok<AGROW>
        end
    end
end
% Do not resolve names of local functions/arguments/assigned variables as
% external direct calls merely because a similarly named file is on path.
locals=regexp(mask,'(?m)^\s*function\s+(?:(?:\[[^\]\r\n]*\]|[A-Za-z]\w*)\s*=\s*)?([A-Za-z]\w*)','tokens');
localNames=cellfun(@(x)x{1},locals,'UniformOutput',false);
assigned=regexp(mask,'(?m)(?:^|[;,])\s*([A-Za-z]\w*)\s*=','tokens');
assignedNames=cellfun(@(x)x{1},assigned,'UniformOutput',false);
keep=true(size(candidates,1),1);
for j=1:size(candidates,1)
    name=candidates{j,1};kind=candidates{j,2};
    if any(strcmp(name,localNames)) || (strcmp(kind,'direct-call-candidate') && any(strcmp(name,assignedNames)))
        keep(j)=false;
    end
end
candidates=unique(candidates(keep,:),'rows','stable');
a=regexp(code,'[''"]([^''"\r\n]+\.(mat|csv|json|xml|yaml|yml|txt|dat|stl|obj|ply|urdf|png|jpg|jpeg|bmp|fig|slx|sldd))[''"]','tokens','ignorecase');
assets={};for j=1:numel(a),assets{end+1}=a{j}{1};end %#ok<AGROW>
assets=unique(assets,'stable');
end

function [out,status]=cbf_resolve_reference(name,source,kind)
out='';status='NOT_A_RESOLVED_REFERENCE';
folder=fileparts(source);
if strcmp(kind,'sibling-method')
    d=folder;
    while ~isempty(d)
        [parent,n]=fileparts(d);
        if startsWith(n,'@')
            p=fullfile(d,[name '.m']);
            if isfile(p),out=cbf_abs(p);status='EXACT_CLASS_METHOD';end
            return
        end
        if isempty(parent)||strcmp(parent,d),return;end
        d=parent;
    end
    return
end
% Caller-local/private names take precedence for explicit file references.
% For bare names, MATLAB which() resolves the current search path; private
% sibling fallback is needed when the caller is not on our call stack.
[~,~,ext]=fileparts(name);
if strcmp(kind,'literal-source') || any(strcmpi(ext,{'.m','.p','.mlx','.mlapp'}))
    file=name;
else
    file=[name '.m'];
end
if ~contains(name,'.') || strcmp(kind,'literal-source') || any(strcmpi(ext,{'.m','.p','.mlx','.mlapp'}))
    for d={fullfile(folder,'private'),folder}
        p=fullfile(d{1},file);
        if isfile(p),out=cbf_abs(p);status='CALLER_LOCAL_FILE';return;end
    end
end
out=cbf_resolve_name(name);
if isempty(out) && strcmp(kind,'literal-source')
    [~,stem,~]=fileparts(name);
    alt=cbf_resolve_name(stem);
    if ~isempty(alt)
        [~,bn,be]=fileparts(alt);
        if strcmpi([bn be],name),out=alt;end
    end
end
if ~isempty(out),status='RESOLVED_ON_PATH';return;end
% Explicit source filename selected in an unexecuted branch may be off path.
% Look in this caller's own subtree only, by exact filename, not by copying
% the subtree. Never do this for arbitrary bare names/variable labels.
if strcmp(kind,'literal-source')
    matches=dir(fullfile(folder,'**',file));matches=matches(~[matches.isdir]);
    if numel(matches)==1
        out=cbf_abs(fullfile(matches(1).folder,matches(1).name));status='EXACT_CALLER_SUBTREE';return
    end
end
try
    if ~isempty(which(name)) || exist(name,'builtin')==5,return;end
catch
end
if any(strcmp(kind,{'literal-source','explicit-dispatch','function-handle','superclass','commented-choice'}))
    status='UNRESOLVED_EXPLICIT';
end
end

function code=cbf_strip_comments(code,maskStrings)
if nargin<2,maskStrings=false;end
% Remove % line comments and %{ %} block comments, preserving strings.
out=repmat(' ',1,numel(code));
quoted=char(0); block=false; i=1;n=numel(code);
while i<=n
    c=code(i);
    if block
        if c=='%' && i<n && code(i+1)=='}'
            block=false;i=i+2;continue
        end
        if c==newline || c==char(13),out(i)=c;end
        i=i+1;continue
    end
    if quoted~=char(0)
        if ~maskStrings || c==newline || c==char(13),out(i)=c;end
        if c==quoted
            if i<n && code(i+1)==quoted
                if ~maskStrings,out(i+1)=code(i+1);end
                i=i+2;continue
            end
            quoted=char(0);
        end
        i=i+1;continue
    end
    if c=='%' && i<n && code(i+1)=='{'
        block=true;i=i+2;continue
    end
    if c=='%'
        while i<=n && code(i)~=newline && code(i)~=char(13)
            i=i+1;
        end
        continue
    end
    if c=='"'
        quoted=c;
    elseif c==''''
        % MATLAB transpose apostrophe (x', A') is NOT a string opener.
        % This heuristic handles the common expression endings.
        before=' ';
        if i>1, before=code(i-1); end
        if isstrprop(before,'alphanum') || any(before=='_])}.')
            out(i)=c;i=i+1;continue
        end
        quoted=c;
    end
    if ~maskStrings || quoted==char(0),out(i)=c;end
    i=i+1;
end
code=out;
end

function f=cbf_find_resource(name,source,root,extraRoots)
f='';
if cbf_is_absolute(name)
    if isfile(name),f=cbf_abs(name);end
    return
end
folders=[{fileparts(source),pwd,root},extraRoots];
for j=1:numel(folders)
    candidate=fullfile(folders{j},name);
    if isfile(candidate),f=cbf_abs(candidate);return;end
end
w=which(name);
if ~isempty(w) && isfile(w),f=cbf_abs(w);end
end

function f=cbf_abs(f)
f=char(f);
if ~cbf_is_absolute(f),f=fullfile(pwd,f);end
try
    if usejava('jvm'),f=char(java.io.File(f).getCanonicalPath());end
catch
end
end
function tf=cbf_is_absolute(f)
f=char(f);
tf=(~isempty(f) && (f(1)=='/' || f(1)=='\')) || (numel(f)>1 && f(2)==':');
end
function tf=cbf_is_matlabroot(f)
tf=cbf_within(f,matlabroot);
end
function tf=cbf_within(f,folder)
a=strrep(char(f),'\','/');b=strrep(char(folder),'\','/');
if ispc,a=lower(a);b=lower(b);end
if ~isempty(b) && b(end)=='/',b(end)=[];end
tf=strcmp(a,b) || strncmp(a,[b '/'],numel(b)+1);
end
function rel=cbf_archive_name(f,root,extraRoots)
if cbf_within(f,root)
    rel=fullfile('project',cbf_rel(f,root));return
end
for j=1:numel(extraRoots)
    if cbf_within(f,extraRoots{j})
        rel=fullfile(sprintf('extra_%d',j),cbf_rel(f,extraRoots{j}));return
    end
end
p=strrep(f,'\','/');
if numel(p)>1 && p(2)==':',p=[p(1) '/' p(3:end)];end
p=regexprep(p,'^/+','');
rel=fullfile('external',strrep(p,'/',filesep));
end
function rel=cbf_rel(f,root)
a=strrep(f,'\','/');b=strrep(root,'\','/');
if strcmp(a,b)||(ispc&&strcmpi(a,b)),rel='';return;end
if ~isempty(b) && b(end)=='/',b(end)=[];end
rel=strrep(a(numel(b)+2:end),'/',filesep);
end
function cbf_csv_manifest(file,original,inside,reason)
fid=fopen(file,'w','n','UTF-8');if fid<0,error('Cannot create %s',file);end
c=onCleanup(@()fclose(fid)); %#ok<NASGU>
fprintf(fid,'"source_path","zip_path","reason"\n');
for i=1:numel(original)
    fprintf(fid,'"%s","%s","%s"\n',cbf_escape(original{i}),cbf_escape(inside{i}),cbf_escape(reason{i}));
end
end
function s=cbf_escape(s)
s=strrep(char(s),'"','""');
s=strrep(s,sprintf('\n'),' ');s=strrep(s,sprintf('\r'),' ');
end
function cbf_write_list(file,lines)
fid=fopen(file,'w','n','UTF-8');if fid<0,error('Cannot create %s',file);end
c=onCleanup(@()fclose(fid)); %#ok<NASGU>
for i=1:numel(lines),fprintf(fid,'%s\n',char(lines{i}));end
end
function cbf_remove_stage(stage)
try
    if isfolder(stage)
        [ok,msg]=rmdir(stage,'s');
        if ~ok,warning('CBF_COLLECT_ACTIVE_GUI:Cleanup','Temporary folder %s: %s',stage,msg);end
    end
catch ME
    warning('CBF_COLLECT_ACTIVE_GUI:Cleanup','Temporary folder %s: %s',stage,ME.message);
end
end

function val=cbf_profile_field(row,name)
val='';
if ~isfield(row,name),return;end
x=row.(name);
if ischar(x)||isstring(x),val=char(x);
elseif isnumeric(x)&&isscalar(x),val=num2str(x);end
end

function [gr,issues]=cbf_generator_roots(root,extraRoots,observed,manual)
gr={};issues={};
% Exact known layouts, not a recursive search of the project or disk.
base=[{root},extraRoots];
for j=1:numel(base)
    b=base{j};
    candidates={b,fullfile(b,'CBF_GENERATOR'), ...
        fullfile(b,'model','substance','CBF_GENERATOR'), ...
        fullfile(b,'substance','CBF_GENERATOR')};
    for k=1:numel(candidates)
        c=candidates{k};[~,n]=fileparts(c);
        if strcmpi(n,'CBF_GENERATOR')&&isfolder(c)&&~cbf_is_matlabroot(c)
            gr{end+1}=cbf_abs(c); %#ok<AGROW>
        end
    end
end
% Recognize generator ancestors of resolved files and MATLAB path entries.
pp=cellfun(@fileparts,observed,'UniformOutput',false);
gr=[gr,cbf_generator_ancestors(pp)];
if isempty(gr) && isempty(manual)
    gr=cbf_generator_ancestors(strsplit(path(),pathsep()));
end
manual=cbf_as_cell(manual);
for j=1:numel(manual)
    d=cbf_abs(manual{j});[~,n]=fileparts(d);
    if isfolder(d)&&strcmpi(n,'CBF_GENERATOR')&&~cbf_is_matlabroot(d)
        gr{end+1}=d; %#ok<AGROW>
    else
        issues{end+1}=['GeneratorRoots entry must be an existing CBF_GENERATOR folder: ' d]; %#ok<AGROW>
    end
end
gr=unique(gr,'stable');
if numel(gr)>1,issues{end+1}='Multiple CBF_GENERATOR roots found; verify MANIFEST_GENERATOR_ROOTS.csv.';end
end

function gr=cbf_generator_ancestors(pp)
gr={};
for j=1:numel(pp)
    d=pp{j};
    if isempty(d)||cbf_is_matlabroot(d),continue;end
    d=cbf_abs(d);
    while ~isempty(d)
        [parent,n]=fileparts(d);
        if strcmpi(n,'CBF_GENERATOR')&&isfolder(d)&&~cbf_is_matlabroot(d)
            gr{end+1}=d;break; %#ok<AGROW>
        end
        if isempty(parent)||strcmp(parent,d),break;end
        d=parent;
    end
end
gr=unique(gr,'stable');
end

function [files,dirs,issues]=cbf_walk_generator(root)
% Explicit traversal includes hidden files and empty directories. Do not
% follow symbolic links/junctions to unrelated paths or loop recursively.
root=cbf_abs(root); files={};dirs={};issues={};queue={root};
visited=containers.Map('KeyType','char','ValueType','logical');
while ~isempty(queue)
    d=queue{end};queue(end)=[];
    key=cbf_abs(d);if ispc,key=lower(key);end
    if isKey(visited,key)
        issues{end+1}=['Repeated directory not followed: ' d];continue; %#ok<AGROW>
    end
    visited(key)=true;
    dirs{end+1}=d; %#ok<AGROW>
    try
        jf=java.io.File(d);
        stream=javaMethod('newDirectoryStream','java.nio.file.Files',jf.toPath());
        guard=onCleanup(@()stream.close());
        it=stream.iterator();
        while it.hasNext()
            jp=it.next();
            child=char(jp.toString());
            canonical=cbf_abs(child);
            if ispc,same=strcmpi(child,canonical);else,same=strcmp(child,canonical);end
            if javaMethod('isSymbolicLink','java.nio.file.Files',jp) || ...
                    ~same || ~cbf_within(canonical,root)
                issues{end+1}=['Linked or redirected entry not followed: ' child]; %#ok<AGROW>
            elseif isfolder(child)
                queue{end+1}=child; %#ok<AGROW>
            elseif isfile(child)
                files{end+1}=child; %#ok<AGROW>
            else
                issues{end+1}=['Unsupported or missing tree entry: ' child]; %#ok<AGROW>
            end
        end
        clear guard
    catch ME
        clear guard
        issues{end+1}=['Directory enumeration failed: ' d ' : ' ME.message]; %#ok<AGROW>
    end
end
files=sort(files);dirs=sort(dirs);
end

function cbf_write_csv(file,header,rows)
fid=fopen(file,'w','n','UTF-8');if fid<0,error('Cannot create %s',file);end
c=onCleanup(@()fclose(fid)); %#ok<NASGU>
allRows=[header;rows];
for i=1:size(allRows,1)
    line=cellfun(@(x)['"' cbf_escape(x) '"'],allRows(i,:),'UniformOutput',false);
    fprintf(fid,'%s\n',strjoin(line,','));
end
end

function cbf_copy_bytes(source,dest)
% No copyfile('f'), no ACL/owner/attribute copying, no chmod/attrib.
% Copy the bytes to a newly created ordinary file via OutputStream.
src=java.io.File(source);dst=java.io.File(dest);
initialSize=src.length();initialTime=src.lastModified();
fout=java.io.FileOutputStream(dst);
guard=onCleanup(@()fout.close());
n=javaMethod('copy','java.nio.file.Files',src.toPath(),fout);
clear guard
if n~=initialSize||n~=src.length()||n~=dst.length()||initialTime~=src.lastModified()
    error('Source changed during copy or copied length differs: %s',source);
end
end

function tf=cbf_output_exists(zipPath)
% A previous multipart export occupies the same output stem too.
[d,stem,~]=fileparts(zipPath);
tf=isfile(zipPath)||isfolder(zipPath);
if ~tf,tf=~isempty(dir(fullfile(d,[stem '_part*_of*.zip'])));end
end

function paths=cbf_zip_export(stage,zipPath,limit)
% Normal exports preserve the original filename and char return value.
% Multipart exports return a column cell array; disp(zipPath) still works.
% No output is published until ALL archives pass size and CRC verification.
[outdir,stem,~]=fileparts(zipPath);
work=tempname(outdir);mkdir(work);
workGuard=onCleanup(@()cbf_remove_stage(work)); %#ok<NASGU>
whole=fullfile(work,'whole.zip');
cbf_zip_stage(stage,whole);
info=dir(whole);
if info.bytes<=limit
    cbf_publish_zips({whole},{zipPath},limit);
    paths=zipPath;return
end
fprintf('[CBF EXPORT] ZIP exceeds %.0f MB; splitting automatically.\n',limit/1e6);
% Use real compressed entry sizes from the original ZIP, plus conservative
% header overhead. The final on-disk size is checked again for every part.
budget=limit-max(128,min(1000000,floor(limit/20)));
[names,weights]=cbf_zip_entries(whole);
chunkRows=cell(0,5);
chunkRoot='__CBF_SPLIT_FILES__';
chunkId=0;
for j=1:numel(names)
    if weights(j)<=budget,continue;end
    name=names{j};
    if endsWith(name,'/'),error('ZIP directory entry exceeds size budget: %s',name);end
    if chunkId==0
        if isfolder(fullfile(stage,chunkRoot))||isfile(fullfile(stage,chunkRoot))
            error('Reserved split-file directory already exists: %s',chunkRoot);
        end
        mkdir(fullfile(stage,chunkRoot));
    end
    chunkId=chunkId+1;
    [cn,cr]=cbf_split_large_file(stage,name,chunkRoot,chunkId,budget);
    chunkRows=[chunkRows;cr]; %#ok<AGROW>
    % Mark the original entry as replaced; retain its staged bytes until
    % all output parts are verified. Original source files are untouched.
    names{j}='';weights(j)=0;
    names=[names,cn]; %#ok<AGROW>
    for q=1:numel(cn)
        weights(end+1)=cbf_raw_zip_weight(stage,cn{q}); %#ok<AGROW>
    end
end
keep=~cellfun('isempty',names);names=names(keep);weights=weights(keep);
readme='README_SPLIT_ZIP.txt';
cbf_write_list(fullfile(stage,readme),{...
    'This export is split into independent standard ZIP archives.',...
    'Keep all partNNN_ofNNN.zip files from the same export.',...
    'Extract every part into ONE common destination folder (merge directories).',...
    'Original project/, extra_N/, external/ paths are unchanged.',...
    'MANIFEST_FILES.csv and MANIFEST_FILE_SIZES.csv describe the complete original snapshot.',...
    'If MANIFEST_SPLIT_FILES.csv exists, individual oversized files are stored as binary chunks.',...
    'The CSV lists original zip_path, chunk_path, chunk_index, chunk_bytes, original_bytes.',...
    'After extracting all ZIPs, concatenate each original file''s chunks in increasing chunk_index.',...
    'Concatenate bytes (not text), without separators, and verify original_bytes.',...
    'All other files can be used directly after extraction.'});
names{end+1}=readme;weights(end+1)=cbf_raw_zip_weight(stage,readme);
if ~isempty(chunkRows)
    manifest='MANIFEST_SPLIT_FILES.csv';
    cbf_write_csv(fullfile(stage,manifest), ...
        {'zip_path','chunk_path','chunk_index','chunk_bytes','original_bytes'},chunkRows);
    names{end+1}=manifest;weights(end+1)=cbf_raw_zip_weight(stage,manifest);
end
% Put the complete snapshot manifests near the beginning and retain lexical
% tree order for all remaining entries. Every entry occurs in exactly one ZIP.
[~,order]=sort(names);names=names(order);weights=weights(order);
assert(numel(unique(names))==numel(names),'Duplicate archive entry in multipart plan.');
if any(weights>budget)
    error('An archive metadata or chunk entry exceeds the split budget. Nothing published.');
end
groups={};current={};used=0;
for j=1:numel(names)
    if ~isempty(current)&&used+weights(j)>budget
        groups{end+1}=current;current={};used=0; %#ok<AGROW>
    end
    current{end+1}=names{j};used=used+weights(j); %#ok<AGROW>
end
if ~isempty(current),groups{end+1}=current;end
% Verify the actual output length, not just the packing estimate. In case
% header/compression overhead differs, bisect and retry before publishing.
temps={};done={};seq=0;
while ~isempty(groups)
    g=groups{1};groups(1)=[];
    seq=seq+1;z=fullfile(work,sprintf('candidate_%06d.zip',seq));
    cbf_zip_stage(stage,z,g);
    info=dir(z);
    if info.bytes>limit
        delete(z);
        if numel(g)==1,error('Single ZIP entry exceeds size limit: %s',g{1});end
        mid=floor(numel(g)/2);groups=[{g(1:mid),g(mid+1:end)},groups];
    else
        temps{end+1}=z;done=[done,g]; %#ok<AGROW>
    end
end
assert(isequal(sort(done),sort(names)),'Multipart entry coverage mismatch.');
paths=cell(numel(temps),1);
for j=1:numel(temps)
    paths{j}=fullfile(outdir,sprintf('%s_part%03d_of%03d.zip',stem,j,numel(temps)));
end
cbf_publish_zips(temps,paths,limit);
end

function [names,weights]=cbf_zip_entries(zipPath)
zf=java.util.zip.ZipFile(zipPath);
guard=onCleanup(@()zf.close()); %#ok<NASGU>
it=zf.entries();names={};weights=[];
while it.hasMoreElements()
    e=it.nextElement();n=char(e.getName());
    names{end+1}=n; %#ok<AGROW>
    weights(end+1)=double(e.getCompressedSize())+cbf_zip_name_overhead(n); %#ok<AGROW>
end
end

function n=cbf_zip_name_overhead(name)
% Local header, central directory, UTF-8 filename copies, data descriptor,
% extra fields and generous ZIP64 allowance.
n=2*numel(unicode2native(name,'UTF-8'))+256;
end

function w=cbf_raw_zip_weight(stage,name)
f=dir(fullfile(stage,strrep(name,'/',filesep)));
if numel(f)~=1||f.isdir,error('Missing staged entry: %s',name);end
n=double(f.bytes);
% New chunk/metadata entries lack measured compressed lengths. Allow for
% DEFLATE expansion (1% plus 128 bytes is conservative for Java zlib).
w=n+ceil(n/100)+128+cbf_zip_name_overhead(name);
end

function [names,rows]=cbf_split_large_file(stage,name,chunkRoot,id,budget)
% Only an INDIVIDUAL oversized archive entry is byte-split. Chunk paths are
% unique and the manifest retains the complete original hierarchical path.
f=fullfile(stage,strrep(name,'/',filesep));info=dir(f);total=double(info.bytes);
folder=sprintf('%s/file_%06d',chunkRoot,id);
mkdir(fullfile(stage,folder));
chunkMax=floor(0.90*budget); % room for DEFLATE/header overhead
if chunkMax<1,error('Invalid chunk size budget.');end
fin=fopen(f,'rb');if fin<0,error('Cannot open oversized staged file: %s',f);end
guard=onCleanup(@()fclose(fin)); %#ok<NASGU>
names={};rows=cell(0,5);remaining=total;part=0;
while remaining>0
    part=part+1;want=min(chunkMax,remaining);
    rel=sprintf('%s/chunk_%06d.bin',folder,part);
    cbf_write_chunk(fin,fullfile(stage,rel),want);
    names{end+1}=rel; %#ok<AGROW>
    rows(end+1,:)={name,rel,num2str(part,'%.0f'),num2str(want,'%.0f'),num2str(total,'%.0f')}; %#ok<AGROW>
    remaining=remaining-want;
end
if ~isempty(fread(fin,1,'*uint8')),error('Oversized staged file changed: %s',name);end
end

function cbf_write_chunk(fin,dest,n)
fout=fopen(dest,'wb');if fout<0,error('Cannot create chunk: %s',dest);end
guard=onCleanup(@()fclose(fout)); %#ok<NASGU>
remaining=n;
while remaining>0
    [bytes,count]=fread(fin,min(8*1024*1024,remaining),'*uint8');
    if count==0,error('Unexpected end of oversized staged file.');end
    if fwrite(fout,bytes,'uint8')~=count,error('Cannot write complete chunk: %s',dest);end
    remaining=remaining-count;
end
clear guard
info=dir(dest);if info.bytes~=n,error('Chunk length mismatch: %s',dest);end
end

function cbf_publish_zips(temps,paths,limit)
% Reserve output names without overwriting any pre-existing user file. Roll
% back only files created by this call if a later reservation/move fails.
owned={};
try
    for j=1:numel(paths)
        f=java.io.File(paths{j});
        if ~f.createNewFile(),error('Output already exists: %s',paths{j});end
        owned{end+1}=paths{j}; %#ok<AGROW>
    end
    for j=1:numel(paths)
        [ok,msg]=movefile(temps{j},paths{j},'f');
        if ~ok,error('Cannot publish ZIP: %s : %s',paths{j},msg);end
        info=dir(paths{j});
        if numel(info)~=1||info.bytes>limit,error('Published ZIP exceeds limit or is missing: %s',paths{j});end
    end
catch ME
    for j=1:numel(owned)
        if isfile(owned{j}),try,delete(owned{j});catch,end,end
    end
    rethrow(ME);
end
end

function cbf_zip_stage(stage,zipPath,names)
% Standard ZIP with explicit relative paths, including hidden files/empty dirs.
stage=cbf_abs(stage);
if nargin<3
    [files,dirs,issues]=cbf_walk_generator(stage);
    if ~isempty(issues),error('Cannot enumerate temporary stage: %s',strjoin(issues,' | '));end
    dirs=dirs(~strcmp(dirs,stage));
    names=[cellfun(@(d)[strrep(cbf_rel(d,stage),'\','/') '/'],dirs,'UniformOutput',false), ...
           cellfun(@(f)strrep(cbf_rel(f,stage),'\','/'),files,'UniformOutput',false)];
end
fos=java.io.FileOutputStream(zipPath);
fosGuard=onCleanup(@()fos.close()); %#ok<NASGU>
zos=java.util.zip.ZipOutputStream(fos);
zipGuard=onCleanup(@()zos.close());
sizes=zeros(1,numel(names));
for j=1:numel(names)
    name=names{j};
    ze=java.util.zip.ZipEntry(name);
    zos.putNextEntry(ze);
    if ~endsWith(name,'/')
        f=fullfile(stage,strrep(name,'/',filesep));
        jf=java.io.File(f);
        n=javaMethod('copy','java.nio.file.Files',jf.toPath(),zos);
        if n~=jf.length(),error('ZIP copy length differs: %s',f);end
        sizes(j)=double(n);
    end
    zos.closeEntry();
end
zos.finish();clear zipGuard
% Verify actual ZIP entry names and uncompressed sizes before success.
zf=java.util.zip.ZipFile(zipPath);
zfGuard=onCleanup(@()zf.close()); %#ok<NASGU>
if zf.size()~=numel(names),error('ZIP entry count mismatch.');end
for j=1:numel(names)
    entry=zf.getEntry(names{j});
    if isempty(entry)||double(entry.getSize())~=sizes(j)
        error('ZIP entry missing or wrong length: %s',names{j});
    end
end
clear zfGuard
% Verify decompressed contents/CRC, not only the central directory.
fis=java.io.FileInputStream(zipPath);
fg=onCleanup(@()fis.close()); %#ok<NASGU>
zis=java.util.zip.ZipInputStream(fis);
zg=onCleanup(@()zis.close()); %#ok<NASGU>
count=0;
while true
    ze=zis.getNextEntry();
    if isempty(ze),break;end
    while zis.skip(int64(1048576))>0
        % Decompress in bounded chunks; CRC checked by ZipInputStream.
    end
    zis.closeEntry();count=count+1;
end
if count~=numel(names),error('ZIP stream entry count mismatch.');end
end

function cbf_selftest()
% Optional isolated smoke test of lexical references, local resolution, ZIP.
% Does not run project sources, profile, or modify MATLAB path.
if ~usejava('jvm'),error('Selftest requires MATLAB JVM.');end
root=cbf_abs(tempname);mkdir(root);guard=onCleanup(@()cbf_remove_stage(root)); %#ok<NASGU>
src=fullfile(root,'cbf_fixture_dispatch.m');
cbf_write_list(src,{...
    'function x=cbf_fixture_dispatch(id)', ...
    'sceneName = "cbf_fixture_scene_a";', ...
    '% sceneName = "cbf_fixture_scene_b";', ...
    '% cbf_fixture_unused();', ...
    'switch id', ...
    'case 1', ...
    'x=cbf_fixture_branch_a();', ...
    'case 2', ...
    'x=cbf_fixture_branch_b();', ...
    'otherwise', ...
    'fun=@cbf_fixture_handle;', ...
    'x=fun();', ...
    'end', ...
    'file="cbf_fixture_named.m";', ...
    'f=str2func("cbf_fixture_dynamic");', ...
    'end'});
expected={'cbf_fixture_scene_a','cbf_fixture_scene_b','cbf_fixture_branch_a', ...
    'cbf_fixture_branch_b','cbf_fixture_handle','cbf_fixture_named','cbf_fixture_dynamic'};
for k=1:numel(expected)
    name=expected{k};cbf_write_list(fullfile(root,[name '.m']), ...
        {['function x=' name '()'],'x=1;','end'});
end
cbf_write_list(fullfile(root,'cbf_fixture_unused.m'),{'function x=cbf_fixture_unused()','x=0;','end'});
[c,~]=cbf_literal_candidates(src,true);found={};
for k=1:size(c,1)
    [f,~]=cbf_resolve_reference(c{k,1},src,c{k,2});
    if ~isempty(f)&&cbf_within(f,root),[~,name]=fileparts(f);found{end+1}=name;end %#ok<AGROW>
end
assert(all(ismember(expected,found)),'Selftest: missing expected lexical branch.');
assert(~any(strcmp(found,'cbf_fixture_unused')),'Selftest: arbitrary comment included.');
[c,~]=cbf_literal_candidates(src,false);
assert(~any(strcmp(c(:,1),'cbf_fixture_scene_b')),'Selftest: disabled comment choice included.');
% Verify normal staging and ZIP, without putting output inside stage.
stage=fullfile(root,'stage');mkdir(stage);
for k=1:numel(expected)
    f=[expected{k} '.m'];cbf_copy_bytes(fullfile(root,f),fullfile(stage,f));
end
z=fullfile(root,'fixture.zip');cbf_zip_stage(stage,z);
zf=java.util.zip.ZipFile(z);zc=onCleanup(@()zf.close()); %#ok<NASGU>
assert(zf.size()==numel(expected),'Selftest: wrong ZIP entry count.');
assert(isempty(zf.getEntry('cbf_fixture_unused.m')),'Selftest: unrelated file archived.');
clear zc
cbf_selftest_split(root);
fprintf('[CBF EXPORT SELFTEST] PASS: literal/branch selection, local resolution, ZIP/CRC. Full profiler integration not tested.\n');
end


function cbf_selftest_split(root)
% Exercise the production splitter with a tiny cap, not 500 MB of test data.
stage=fullfile(root,'split_stage');mkdir(stage);
folder=fullfile(stage,'project','nested');mkdir(folder);
mkdir(fullfile(folder,'empty'));
rs=RandStream('mt19937ar','Seed',12345);
originals={'project/nested/a.bin','project/nested/b.bin','project/nested/large.bin','project/.hidden'};
lengths=[40000,40000,130000,17];
for j=1:numel(originals)
    f=fullfile(stage,originals{j});fid=fopen(f,'wb');assert(fid>=0);
    guard=onCleanup(@()fclose(fid));
    bytes=uint8(randi(rs,[0 255],lengths(j),1));
    assert(fwrite(fid,bytes,'uint8')==lengths(j));clear guard
end
cap=65536;
paths=cbf_zip_export(stage,fullfile(root,'split_fixture.zip'),cap);
assert(iscell(paths)&&numel(paths)>1,'Selftest: expected multipart ZIP.');
restore=fullfile(root,'merged');mkdir(restore);
for j=1:numel(paths)
    info=dir(paths{j});assert(info.bytes<=cap,'Selftest: ZIP exceeds cap.');
    unzip(paths{j},restore);
end
assert(isfolder(fullfile(restore,'project','nested','empty')),'Selftest: empty directory lost.');
for j=[1,2,4]
    assert(isequal(cbf_test_read(fullfile(stage,originals{j})), ...
        cbf_test_read(fullfile(restore,originals{j}))),'Selftest: normal file mismatch.');
end
% Read back the split-file manifest and reconstruct by ordered binary chunks.
t=readtable(fullfile(restore,'MANIFEST_SPLIT_FILES.csv'),'TextType','string');
assert(all(strcmp(t.zip_path,originals{3})),'Selftest: wrong original chunk path.');
assert(all(t.original_bytes==lengths(3)),'Selftest: wrong original size.');
[~,order]=sort(t.chunk_index);data=uint8([]);
for j=reshape(order,1,[])
    bytes=cbf_test_read(fullfile(restore,char(t.chunk_path(j))));
    assert(numel(bytes)==t.chunk_bytes(j));data=[data;bytes]; %#ok<AGROW>
end
assert(isequal(data,cbf_test_read(fullfile(stage,originals{3}))),'Selftest: chunk reconstruction mismatch.');
% Also check unsplit char return and overwrite protection.
small=fullfile(root,'small_stage');mkdir(small);cbf_write_list(fullfile(small,'a.txt'),{'hello'});
z=fullfile(root,'small_fixture.zip');r=cbf_zip_export(small,z,cap);
assert(ischar(r)&&strcmp(r,z));
assert(cbf_output_exists(z)&&cbf_output_exists(fullfile(root,'split_fixture.zip')));
fprintf('[CBF EXPORT SELFTEST] PASS: multipart size cap, hierarchy, hidden/empty entries, oversized file reconstruction, single ZIP compatibility.\n');
end

function bytes=cbf_test_read(f)
fid=fopen(f,'rb');assert(fid>=0);guard=onCleanup(@()fclose(fid)); %#ok<NASGU>
bytes=fread(fid,inf,'*uint8');
end
