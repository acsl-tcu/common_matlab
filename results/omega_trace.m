function omega_trace
out=fileparts(mfilename('fullpath'));
root=fileparts(out);
addpath(genpath(root))
load(fullfile(out,'omega_profile.mat'),'p')
T=p.FunctionTable;
names=string({T.FunctionName});
for token=["run_auto_trials","reset_app","SimMEC_K","gen_ref_random","TIME_VARYING_REFERENCE","body_rates_from_xd","gen_ref_for_rigid_body","do_calculation","do_prop","HLC.do","MECKC.do","LOGGER.logging","save_log","plot_sim_mec_k"]
    ix=find(contains(names,token));
    fprintf('%s matches=%d\n',token,numel(ix));
    for j=ix
        fprintf('%s %d %s\n',names(j),T(j).NumCalls,T(j).FileName)
        if contains(names(j),'TIME_VARYING_REFERENCE') || contains(names(j),'run_auto_trials')
            lines=T(j).ExecutedLines;
            disp(lines(:,1:2))
        end
    end
end
for j=find(contains(string({T.FileName}),["\HLC.m","\MECKC.m","\LOGGER.m"]))
    fprintf('%s %d\n',names(j),T(j).NumCalls)
end
for seed=1:15
    files=dir(fullfile(root,'Data','Sim_data',sprintf('*_random_%03d_*.mat',seed)));
    files=files([files.datenum]>dir(fullfile(out,'omega_start.txt')).datenum);
    assert(isscalar(files))
    a=load(fullfile(files.folder,files.name),'log');
    D=a.log.Data;
    idx=find(D.phase==double('f'));
    flight=D.agent(1).reference.result(idx);
    hasW=cellfun(@(r)isprop(r.state,'w')||isfield(r.state,'w'),flight);
    fprintf('Trial=%d allF=%d init=%d withW=%d\n',seed,numel(idx),sum(D.t(idx)==0),sum(hasW));
end
end
