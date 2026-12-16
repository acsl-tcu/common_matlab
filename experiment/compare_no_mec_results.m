function compare_no_mec_results(outputDir)
% Compare saved plant trajectories and forcing with the previous two methods.
oldDir=fullfile(pwd,'Data','Sim_data','disturbance_comparison_20261215_195355');
outputDir=char(outputDir); scales=[0 0.25 0.5 1 2 4];
fid=fopen(fullfile(outputDir,'waveform_verification.txt'),'w');
cleanup=onCleanup(@() fclose(fid));
for scale=scales
    tag=strrep(sprintf('%g',scale),'.','p');
    paths={fullfile(outputDir,['HL_scale_' tag '.mat']), ...
        fullfile(oldDir,['KMEC_scale_' tag '.mat']),fullfile(oldDir,['LKMEC_scale_' tag '.mat'])};
    names=["MECなし","KMEC","LKMEC"]; data=cell(1,3);
    fig=figure('Visible','off','Color','w','Position',[100 100 1300 900]);
    a=subplot(2,2,1); hold(a,'on'); grid(a,'on'); axis(a,'equal');
    b=subplot(2,2,2); hold(b,'on'); grid(b,'on');
    c=subplot(2,2,3); hold(c,'on'); grid(c,'on');
    d=subplot(2,2,4); hold(d,'on'); grid(d,'on');
    for method=1:3
        S=load(paths{method},'log'); D=S.log.Data;
        n=min([S.log.k,numel(D.t),numel(D.phase),numel(D.agent.controller.result)]);
        ix=find(D.phase(1:n)==double('f') & D.t(1:n)>=7 & D.t(1:n)<47);
        t=D.t(ix); pos=zeros(numel(ix),3); ref=pos; signal=zeros(numel(ix),4);
        input=signal; err=zeros(numel(ix),1); yaw=err;
        for k=1:numel(ix)
            z=D.agent.plant.result{ix(k)}.state; r=D.agent.reference.result{ix(k)}.state;
            pos(k,:)=z.p(:)'; ref(k,:)=r.p(:)';
            err(k)=norm(z.p-r.p);
            yaw(k)=rad2deg(atan2(sin(z.q(3)-r.xd(4)),cos(z.q(3)-r.xd(4))));
            signal(k,:)=D.agent.controller.result{ix(k)}.disturbance(:)';
            input(k,:)=D.agent.controller.result{ix(k)}.plantInput(:)';
        end
        data{method}=struct('t',t,'signal',signal);
        plot(a,pos(:,1),pos(:,2),'DisplayName',names(method));
        if method==1, plot(a,ref(:,1),ref(:,2),'k--','DisplayName','目標'); end
        plot(b,t,err,'DisplayName',names(method));
        plot(c,t,input(:,1),'DisplayName',names(method));
        plot(d,t,yaw,'DisplayName',names(method));
    end
    for method=2:3
        [~,i,j]=intersect(data{1}.t,data{method}.t);
        difference=max(abs(data{1}.signal(i,:)-data{method}.signal(j,:)),[],'all');
        assert(~isempty(i) && difference<1e-12,'Disturbance mismatch');
        fprintf(fid,'scale=%g comparison=%s samples=%d max_diff=%.17g\n',scale,names(method),numel(i),difference);
    end
    title(a,'位置軌道'); xlabel(a,'x [m]'); ylabel(a,'y [m]'); legend(a,'Location','best');
    title(b,'位置誤差'); xlabel(b,'Time [s]'); ylabel(b,'Position error [m]'); legend(b,'Location','best');
    title(c,'プラント推力入力'); xlabel(c,'Time [s]'); ylabel(c,'Thrust [N]'); legend(c,'Location','best');
    title(d,'ヨー角誤差'); xlabel(d,'Time [s]'); ylabel(d,'Yaw error [deg]'); legend(d,'Location','best');
    exportgraphics(fig,fullfile(outputDir,['comparison_scale_' tag '.png']),'Resolution',150);
    close(fig);
end
disp('NO_MEC_WAVEFORMS_VERIFIED');
end
