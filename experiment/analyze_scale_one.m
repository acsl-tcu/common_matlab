function analyze_scale_one(folder,out)
root=fileparts(fileparts(mfilename('fullpath')));
if nargin<1, folder='C:/Users/yuriy/Desktop/００研究室/報告会/１１月中間報告会/data/励起入力アリ'; end
if nargin<2, out=fullfile(root,'results','disturbance_scale1'); end
if ~isfolder(out), mkdir(out); end
names=["HL","KMEC","LKMEC"];
folders=["nominal","mec","mec"];
runs=struct([]);
for k=1:3
    file=fullfile(folder,folders(k),names(k)+"_scale_1.mat");
    s=load(file,'log','metadata');
    d=s.log.Data; a=d.agent(1);
    ix=find(d.phase(1:s.log.k)==102 & d.t(1:s.log.k)>0);
    t=d.t(ix); t=t(:);
    assert(all(diff(ix)==1) && all(diff(t)>0));
    y=zeros(numel(t),26);
    for row=1:numel(ix)
        idx=ix(row);
        c=a.controller.result{idx};
        assert(isequal(a.input{idx},c.input));
        p=a.estimator.result{idx}.state.p;
        r=a.reference.result{idx}.state.p;
        y(row,:)=[t(row);p(:);r(:);p(:)-r(:);c.input(:);c.delta_u(:);c.disturbance(:);c.plantInput(:)]';
    end
    assert(all(isfinite(y),'all'));
    cols=["time_s","x_m","y_m","z_m","ref_x_m","ref_y_m","ref_z_m","err_x_m","err_y_m","err_z_m"];
    for field=["input","delta_u","disturbance","plantInput"]
        cols=[cols field+["_thrust_N","_roll_Nm","_pitch_Nm","_yaw_Nm"]];
    end
    runs(k).name=names(k);
    runs(k).metadata=s.metadata;
    runs(k).fExp=s.log.fExp;
    runs(k).data=array2table(y,'VariableNames',cols);
    writetable(runs(k).data,fullfile(out,names(k)+".csv"));
    disp(names(k)); disp(s.metadata);
end
common=min(arrayfun(@(x)height(x.data),runs));
summary=table;
for k=1:3
    data=runs(k).data;
    assert(max(abs(data{1:common,[1 5:7]}-runs(1).data{1:common,[1 5:7]}),[],'all')<1e-9);
    for window=["common","recorded"]
        n=height(data);
        if window=="common", n=common; end
        e=data{1:n,8:10};
        row=table(names(k),window,n,data.time_s(1),data.time_s(n),sqrt(mean(e.^2,1)), ...
            sqrt(mean(sum(e(:,1:2).^2,2))),sqrt(mean(sum(e.^2,2))), ...
            'VariableNames',{'method','window','samples','start_s','end_s','xyz_m','xy_m','rmse3d_m'});
        summary=[summary;row];
    end
end
writetable(summary,fullfile(out,'RMSE.csv'));
save(fullfile(out,'analysis.mat'),'runs','summary');
disp(summary)
end
