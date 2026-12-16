function plot_mec_roll_pitch_inputs()
% Compare plant torque inputs for the baseline-amplitude disturbance.
root = fullfile('Data','Sim_data','disturbance_comparison_20261215_195355');
methods = ["KMEC","LKMEC"];
colors = [0 0.4470 0.7410; 0.8500 0.3250 0.0980];
inputs = cell(2,1); times = cell(2,1);
for methodIndex = 1:2
    S = load(fullfile(root,methods(methodIndex)+"_scale_1.mat"),'log');
    data = S.log.Data;
    n = min([S.log.k,numel(data.t),numel(data.phase),numel(data.agent.controller.result)]);
    idx = find(data.phase(1:n)==double('f') & data.t(1:n)>=7 & data.t(1:n)<47);
    times{methodIndex} = data.t(idx);
    inputs{methodIndex} = zeros(numel(idx),4);
    for k = 1:numel(idx)
        inputs{methodIndex}(k,:) = data.agent.controller.result{idx(k)}.plantInput(:)';
    end
end
for component = 2:3
    names = ["roll","pitch"];
    fig = figure('Visible','off','Color','w','Position',[100 100 1100 500]);
    ax = axes(fig); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
    for methodIndex = 1:2
        plot(ax,times{methodIndex},inputs{methodIndex}(:,component), ...
            'Color',colors(methodIndex,:),'LineWidth',1.3,'DisplayName',methods(methodIndex));
    end
    xlabel(ax,'Time [s]'); ylabel(ax,sprintf('%s torque [Nm]',names(component-1)));
    title(ax,sprintf('Plant input: %s torque (disturbance scale 1)',names(component-1)));
    legend(ax,'Location','best'); xlim(ax,[7 47]);
    exportgraphics(fig,fullfile(root,"plant_input_"+names(component-1)+"_scale_1.png"),'Resolution',180);
    savefig(fig,fullfile(root,"plant_input_"+names(component-1)+"_scale_1.fig"));
    close(fig);
end
disp('ROLL_PITCH_PLOTS_OK');
end
