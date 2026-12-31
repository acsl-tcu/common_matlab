function omega_check(first)
if nargin==0,first=1;end
root=fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(root));
out=fullfile(root,'results');
for name=["mainGUI","SimExp","SimExp/run_auto_trials","SimMEC_K","TIME_VARYING_REFERENCE","gen_ref_random","gen_ref_for_rigid_body","HLC","MECKC","LOGGER","plot_sim_mec_k"]
    disp(which(char(name),'-all'))
end
% Diagnostic only. Obtain the existing ref.w handle outside the simulation.
calc=gen_ref_for_rigid_body(@(t)[t;0;1;0],3);
for seed=first:15
    pattern=sprintf('*_random_%03d_*.mat',seed);
    for attempt=1:180
        files=dir(fullfile(root,'Data','Sim_data',pattern));
        files=files([files.datenum]>dir(fullfile(out,'omega_start.txt')).datenum);
        if ~isempty(files) && (now-files(end).datenum)*86400>8
            try
                file=fullfile(files(end).folder,files(end).name);
                data=load(file,'log');
                break
            catch err
                if attempt==180,rethrow(err);end
            end
        end
        pause(2)
    end
    assert(~isempty(files))
    disp(file)
    D=data.log.Data;
    idx=find(D.phase==double('f') & D.t>=7-1e-7 & D.t<47-1e-7);
    t=reshape(D.t(idx),1,[]);
    n=numel(t);
    fprintf('seed=%d n=%d t=%.5f..%.5f\n',seed,n,t(1),t(end));
    X=zeros(20,n); Q=zeros(3,n); W=nan(3,n); present=false(1,n);
    for k=1:n
        s=D.agent(1).reference.result{idx(k)}.state;
        if k==1,disp(fieldnames(s));end
        X(:,k)=s.xd; Q(:,k)=s.q;
        present(k)=isfield(s,'w') || isprop(s,'w');
        if present(k),W(:,k)=s.w;end
    end
    f=gen_ref_random(T=50,start=[0;0;1],seed=seed,plot=false,verbose=false);
    delta=max(abs(X-f(t-t(1))),[],'all');
    fprintf('present=%d regen=%.4g\n',sum(present),delta);
    B=zeros(3,n);
    for k=1:n,B(:,k)=calc.w(X(:,k));end
    writematrix([t;present;X;Q;B;W].',fullfile(out,sprintf('omega_%02d.csv',seed)));
end
end
