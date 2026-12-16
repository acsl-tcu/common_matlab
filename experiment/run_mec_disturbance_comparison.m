% Compare the specified gains under the same deterministic plant disturbance.
clearvars
addpath(genpath(pwd));
matlab.desktop.editor.openDocument(fullfile(pwd,'mode','MEC_Koopman','SimMEC_K.m'));
outputDir = fullfile(pwd,'Data','Sim_data',char("disturbance_comparison_"+string(datetime('now','Format','yyyyMMdd_HHmmss'))));
mkdir(outputDir);
gains = {
    '4reiki_last_KL_err_20261106_173753_gain_controllable_dlqr_QW_0p5_R_95_20261119_172222_850.mat'
    '4reiki_last_LYKL_err_20261106_163610_gain_controllable_dlqr_QW_0.5_R_10_20261119_173557_829.mat'};
methods = ["KMEC","LKMEC"];
scales = [0 0.25 0.5 1 2 4];
summary = table();
for scale = scales
    for methodIndex = 1:2
        method = methods(methodIndex);
        s = struct('mode',"SimMEC_K",'fExp',0,'fDebug',1,'PInterval',0.6, ...
            'mecGainFile',gains{methodIndex},'disturbanceScale',scale);
        app = SimExp(s);
        app.logger.display_on = false;
        evalc('app.run_auto_trials(1)');
        D = app.logger.Data;
        n = min([app.logger.k, numel(D.t), numel(D.phase), numel(D.agent.controller.result)]);
        idx = find(D.phase(1:n)==double('f') & D.t(1:n)>=7 & D.t(1:n)<47);
        t = D.t(idx);
        p = zeros(numel(idx),3); ref = p; q = p; yawref = zeros(numel(idx),1);
        u = zeros(numel(idx),4); du = u; disturbance = u; plantInput = u;
        for k = 1:numel(idx)
            j = idx(k);
            p(k,:) = D.agent.plant.result{j}.state.p(:)';
            ref(k,:) = D.agent.reference.result{j}.state.p(:)';
            q(k,:) = D.agent.plant.result{j}.state.q(:)';
            yawref(k) = D.agent.reference.result{j}.state.xd(4);
            c = D.agent.controller.result{j};
            u(k,:) = c.input(:)'; du(k,:) = c.delta_u(:)';
            disturbance(k,:) = c.disturbance(:)'; plantInput(k,:) = c.plantInput(:)';
        end
        err = vecnorm(p-ref,2,2);
        yawerr = atan2(sin(q(:,3)-yawref),cos(q(:,3)-yawref));
        flightComplete = ~isempty(t) && t(end)>=46.95;
        status = string(app.data_file_name);
        diverged = startsWith(status,"false_");
        divergenceTime = NaN;
        if diverged, divergenceTime = max(D.t(1:n)); end
        recoveryTime = NaN;
        if flightComplete && scale > 0
            good = t>=37 & err<=0.25 & abs(yawerr)<=deg2rad(10);
            count = 0;
            for k=1:numel(t)
                if good(k), count=count+1; else, count=0; end
                if count>=81, recoveryTime=t(k)-37-2; break; end
            end
        end
        post = t>=37;
        if any(post), postYawRMSE=sqrt(mean(yawerr(post).^2)); else, postYawRMSE=NaN; end
        row = table(method,scale,flightComplete,diverged,divergenceTime, ...
            max(err),max(abs(u),[],'all'),max(abs(du),[],'all'),postYawRMSE,recoveryTime, ...
            'VariableNames',{'method','scale','flight_complete','diverged_input20','divergence_time_s', ...
            'max_position_error_m','max_control_component','max_compensation_component','post_yaw_rmse_rad','recovery_time_s'});
        summary = [summary; row]; %#ok<AGROW>
        log.Data = D; log.k = app.logger.k; log.target = app.logger.target;
        log.fExp = app.logger.fExp; log.items = app.logger.items; log.agent_items = app.logger.agent_items;
        metadata = struct('method',method,'gainFile',gains{methodIndex},'scale',scale, ...
            'waveform','experiment_disturbance_sweep','start_s',7,'end_s',37,'ramp_s',2, ...
            'divergence','any abs(controller input) >= 20', ...
            'recovery','position error <= 0.25 m and yaw error <= 10 deg continuously for 2 s after 37 s');
        name = sprintf('%s_scale_%s',method,strrep(sprintf('%g',scale),'.','p'));
        filename = fullfile(outputDir,[name '.mat']);
        save(filename,'log','metadata');
        writetable(summary,fullfile(outputDir,'summary.csv'));
        fprintf('TRIAL %s scale=%g flight_end=%.3f diverged=%d recovery=%.3f saved=%s\n',method,scale,t(end),diverged,recoveryTime,filename);
        delete(app);
    end
end
save(fullfile(outputDir,'summary.mat'),'summary','scales','gains');
fprintf('EXPERIMENT_DIR %s\n',outputDir);
