function report_no_mec_disturbance(outputDir)
% Create per-trial figures and RMSE using the designated plotting function.
addpath(genpath(fileparts(fileparts(mfilename('fullpath')))));
outputDir=char(outputDir);
figDir=fullfile(outputDir,'figures'); postDir=fullfile(outputDir,'rmse_after_disturbance');
mkdir(figDir); mkdir(postDir);
files=dir(fullfile(outputDir,'HL_scale_*.mat'));
for i=1:numel(files)
    filename=fullfile(files(i).folder,files(i).name);
    opts=struct('target',["p1-p2","input1","input2:4","controller.result.disturbance1", ...
        "controller.result.disturbance2:4","q"],'phase',"f",'time',[7 46.975], ...
        'fsave',2,'savefolder',figDir,'visible','off','attribute',"er",'fcolor',false);
    fig=plot_from_severalData_2(filename,opts); close(fig);
    opts.target=strings(1,0); opts.time=[37 46.975]; opts.savefolder=postDir;
    fig=plot_from_severalData_2(filename,opts); close(fig);
end
fprintf('NO_MEC_REPORT_DONE %s\n',outputDir);
end
