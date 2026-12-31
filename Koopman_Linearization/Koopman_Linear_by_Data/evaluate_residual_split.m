function evaluate_residual_split(out,limits)
% Use held-out segments only. Every column is a different rolling origin.
if nargin<2, limits=[14 100]; end
destination=out;
if isequal(limits,14)
    destination=fullfile(out,'baseline14');
    if ~isfolder(destination), mkdir(destination); end
end
load(fullfile(out,'split.mat'),'segments','sz','su','kl','origin','keep');
test=segments([segments.id]>=13 & arrayfun(@(s)numel(s.t)>1,segments));
assert(isequal([test.id],13:15));
models.KL=kl;
cert=[];
for r=[990 995 999]
    for limit=limits
        label=sprintf('rho%d_%d',r,limit);
        file=load(fullfile(out,[label '.mat']),'model');
        m=file.model;
        models.(label)=m;
        P=m.P; A=m.A; rho=m.rho;
        M=[rho*P A'*P; P*A rho*P];
        D=rho^2*P-A'*P*A;
        % Verify by block elimination and by congruence on [I; -A/rho].
        S=M(1:25,1:25)-M(1:25,26:end)*(M(26:end,26:end)\M(26:end,1:25));
        T=[eye(25);-A/rho];
        err=max(norm(D-rho*S,'fro'),norm(D-rho*T'*M*T,'fro'));
        Q=m.previousP;
        prev=[rho*Q A'*Q;Q*A rho*Q];
        mineig=@(H)min(eig((H+H')/2));
        cert(end+1,:)=[rho limit size(m.history,1) m.converged max(abs(eig(A))) ...
            mineig(P) abs(trace(P)-25) mineig(M) mineig(D) err mineig(prev) ...
            mineig(M)-m.history(end,7) m.history(end,3:4)];
        assert(err<1e-10);
    end
end
out=destination;
writetable(array2table(cert,'VariableNames',{'rho','limit','iterations','converged','radius','minP',...
    'traceError','minBlock','minDecay','identityError','minBlockAtUUpdate','etaGap','UChange','objectiveChange'}),fullfile(out,'certificates.csv'));
horizons=[1 10 50 100 500];
labels=fieldnames(models);
states={'px_m','py_m','pz_m','roll_rad','pitch_rad','yaw_rad','vx_mps','vy_mps','vz_mps','wx_radps','wy_radps','wz_radps'};
rows={};
for j=1:numel(labels)
    name=labels{j};
    model=models.(name);
    model.A_original=(sz.*model.A)./sz';
    model.B_original=(sz.*model.B)./su';
    models.(name)=model;
    ss=zeros(12,5); count=zeros(1,5);
    for i=1:numel(test)
        s=test(i);
        n=numel(s.t);
        assert(n>500 && all(diff(s.indices)==1));
        x=s.z./sz;
        u=s.u./su;
        path=zeros(12,501);
        path(:,1)=s.z(1:12,1);
        for h=1:500
            % Drop the last origin as its target would be outside the flight.
            x=model.A*x(:,1:end-1)+model.B*u(:,h:n-1);
            path(:,h+1)=x(1:12,1).*sz(1:12);
            col=find(horizons==h);
            if isempty(col), continue; end
            pred=x(1:12,:).*sz(1:12);
            if h==1, curves(i).(name).one=pred; end
            delta=pred-s.z(1:12,h+1:end);
            delta(4:6,:)=atan2(sin(delta(4:6,:)),cos(delta(4:6,:)));
            sums=sum(delta.^2,2);
            ss(:,col)=ss(:,col)+sums;
            count(col)=count(col)+n-h;
            rows(end+1,:)={name,s.id,h,n-h,sqrt(sums'/(n-h))};
        end
        curves(i).(name).path=path;
        curves(i).truth=s.z(1:12,:);
        curves(i).time=s.t-s.t(1);
        curves(i).id=s.id;
    end
    for col=1:5
        rows(end+1,:)={name,0,horizons(col),count(col),sqrt(ss(:,col)'/count(col))};
    end
end
rmse=[cell2table(rows(:,1:4),'VariableNames',{'model','fileID','steps','starts'}),...
    array2table(vertcat(rows{:,5}),'VariableNames',states)];
assert(all(isfinite(rmse{:,5:end}),'all'));
writetable(rmse,fullfile(out,'rmse_all.csv'));
writetable(rmse(rmse.fileID==0,:),fullfile(out,'rmse_pooled.csv'));
save(fullfile(out,'validation.mat'),'models','sz','su','origin','keep','curves','rmse','cert','horizons');
save(fullfile(out,'curves.mat'),'curves');
disp(cert);
end
