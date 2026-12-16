function report_mec_disturbance_comparison(outputDir, comparisonsOnly)
% Generate plots and RMSE reports from the saved experiment logs.
if nargin < 2, comparisonsOnly = false; end
addpath(genpath(fileparts(fileparts(mfilename('fullpath')))));
outputDir = char(outputDir);
files = dir(fullfile(outputDir,'*_scale_*.mat'));
figDir = fullfile(outputDir,'figures');
rmseDir = fullfile(outputDir,'rmse_after_disturbance');
mkdir(figDir); mkdir(rmseDir);
for fileIndex = 1:(numel(files) * ~comparisonsOnly)
    filename = fullfile(files(fileIndex).folder,files(fileIndex).name);
    opts = struct('target',["p1-p2","input1","input2:4", ...
        "controller.result.delta_u1","controller.result.delta_u2:4", ...
        "controller.result.disturbance1","controller.result.disturbance2:4","q"], ...
        'phase',"f",'time',[7 46.975],'fsave',2,'savefolder',figDir, ...
        'visible','off','attribute',"ep",'fcolor',false);
    figs = plot_from_severalData_2(filename,opts);
    close(figs);
    opts.target = strings(1,0);
    opts.time = [37 46.975];
    opts.savefolder = rmseDir;
    figs = plot_from_severalData_2(filename,opts);
    close(figs);
end
summary = readtable(fullfile(outputDir,'summary.csv'),'TextType','string');
for scale = unique(summary.scale)'
    fig = figure('Visible','off','Color','w','Position',[100 100 1100 850]);
    xy = subplot(2,1,1); hold(xy,'on'); grid(xy,'on'); axis(xy,'equal');
    inp = subplot(2,1,2); hold(inp,'on'); grid(inp,'on');
    methods = ["KMEC","LKMEC"];
    for j = 1:2
        name = sprintf('%s_scale_%s.mat',methods(j),strrep(sprintf('%g',scale),'.','p'));
        s = load(fullfile(outputDir,name),'log');
        d=s.log.Data; n=min([s.log.k,numel(d.t),numel(d.phase)]);
        idx=find(d.phase(1:n)==double('f') & d.t(1:n)>=7 & d.t(1:n)<47);
        p=zeros(numel(idx),3); r=p; u=zeros(numel(idx),4);
        for k=1:numel(idx)
            p(k,:)=d.agent.plant.result{idx(k)}.state.p(:)';
            r(k,:)=d.agent.reference.result{idx(k)}.state.p(:)';
            u(k,:)=d.agent.controller.result{idx(k)}.plantInput(:)';
        end
        plot(xy,p(:,1),p(:,2),'DisplayName',methods(j),'LineWidth',1.2);
        if j==2, plot(xy,r(:,1),r(:,2),'k--','DisplayName','Reference'); end
        plot(inp,d.t(idx),u(:,1),'DisplayName',methods(j),'LineWidth',1.2);
    end
    xlabel(xy,'x [m]'); ylabel(xy,'y [m]'); title(xy,sprintf('Circle trajectory, scale %g',scale)); legend(xy,'Location','best');
    xlabel(inp,'Time [s]'); ylabel(inp,'Plant thrust input'); title(inp,'Plant input (thrust)'); legend(inp,'Location','best');
    exportgraphics(fig,fullfile(outputDir,sprintf('comparison_scale_%s.png',strrep(sprintf('%g',scale),'.','p'))),'Resolution',150);
    close(fig);
end
fprintf('REPORT_COMPLETE %s\n',outputDir);
end
