function verify_mec_disturbance_comparison(outputDir)
% Verify paired forcing and plot position and yaw errors.
summary = readtable(fullfile(outputDir,'summary.csv'),'TextType','string');
fid = fopen(fullfile(outputDir,'waveform_verification.txt'),'w');
cleanup = onCleanup(@() fclose(fid));
for scale = unique(summary.scale)'
    fig = figure('Visible','off','Color','w','Position',[100 100 1100 700]);
    ax1 = subplot(2,1,1); hold(ax1,'on'); grid(ax1,'on');
    ax2 = subplot(2,1,2); hold(ax2,'on'); grid(ax2,'on');
    series = cell(1,2);
    for j = 1:2
        methods = ["KMEC","LKMEC"];
        name = sprintf('%s_scale_%s.mat',methods(j),strrep(sprintf('%g',scale),'.','p'));
        S=load(fullfile(outputDir,name),'log');
        d=S.log.Data; n=min([S.log.k,numel(d.t),numel(d.phase)]);
        idx=find(d.phase(1:n)==double('f') & d.t(1:n)>=7 & d.t(1:n)<47);
        time=d.t(idx); err=zeros(numel(idx),1); yaw=err; force=zeros(numel(idx),4);
        for k=1:numel(idx)
            ref=d.agent.reference.result{idx(k)}.state;
            plant=d.agent.plant.result{idx(k)}.state;
            err(k)=norm(plant.p-ref.p);
            yaw(k)=rad2deg(atan2(sin(plant.q(3)-ref.xd(4)),cos(plant.q(3)-ref.xd(4))));
            force(k,:)=d.agent.controller.result{idx(k)}.disturbance(:)';
        end
        series{j}=struct('t',time,'d',force);
        plot(ax1,time,err,'DisplayName',methods(j));
        plot(ax2,time,yaw,'DisplayName',methods(j));
    end
    [~,ia,ib]=intersect(series{1}.t,series{2}.t);
    difference=max(abs(series{1}.d(ia,:)-series{2}.d(ib,:)),[],'all');
    fprintf(fid,'scale=%g matching_samples=%d max_disturbance_difference=%.17g\n',scale,numel(ia),difference);
    assert(~isempty(ia) && difference < 1e-12,'Disturbance mismatch');
    ylabel(ax1,'Position error norm [m]'); legend(ax1,'show'); title(ax1,sprintf('Tracking errors, scale %g',scale));
    ylabel(ax2,'Yaw error [deg]'); xlabel(ax2,'Time [s]'); legend(ax2,'show');
    exportgraphics(fig,fullfile(outputDir,sprintf('errors_scale_%s.png',strrep(sprintf('%g',scale),'.','p'))),'Resolution',150);
    close(fig);
end
disp('WAVEFORMS_VERIFIED');
end
