function check_saved_rates
out=fileparts(mfilename('fullpath'));
root=fileparts(fileparts(out));
addpath(genpath(root))
stats=[];
for seed=1:15
    for attempt=1:120
        files=dir(fullfile(root,'Data','Sim_data',sprintf('*_random_%03d_*.mat',seed)));
        files=files([files.datenum]>dir(fullfile(out,'start.txt')).datenum);
        if isscalar(files) && (now-files.datenum)*86400>10,break;end
        pause(2)
    end
    assert(isscalar(files))
    disp(files.name)
    old=load(fullfile(out,'before',sprintf('%03d.mat',seed)),'log');
    new=load(fullfile(files.folder,files.name),'log');
    A=old.log.Data; B=new.log.Data;
    assert(isequaln(A.t,B.t)&&isequaln(A.phase,B.phase))
    a=A.agent(1); b=B.agent(1);
    assert(isequaln(a.input,b.input),'Controller input changed')
    id=find(B.phase==double('f') & B.t>6.99);
    assert(numel(id)==1600 && all(abs(diff(B.t(id))-.025)<1e-10))
    X=zeros(20,1600);Q=zeros(3,1600);W=Q;
    n=0;inactive=0;init=0;maxW=0;maxQ=0;count=0;
    for k=find(B.phase(:)'~=0)
        s=a.reference.result{k}.state; r=b.reference.result{k}.state;
        for key=["xd","p","v"]
            if isprop(s,key),assert(isequaln(s.(key),r.(key)));end
        end
        if ~isempty(a.plant.result{k}) && ~isempty(a.plant.result{k}.state)
            assert(isequaln(a.plant.result{k}.state.get(),b.plant.result{k}.state.get()),'Plant changed')
            count=count+1;
        end
        if B.phase(k)~='f'
            assert(~isprop(r,'w')||all(r.w==0))
            inactive=inactive+1;continue
        end
        assert(isequal(size(r.w),[3,1])&&isequal(size(r.q),[3,1])&&all(isfinite([r.w;r.q])))
        if B.t(k)==0
            assert(all(r.w==0));init=init+1;continue
        end
        n=n+1;
        assert(k==id(n))
        X(:,n)=r.xd;Q(:,n)=r.q;W(:,n)=r.w;
        maxW=max(maxW,norm(r.w-body_rates_from_xd(r.xd)));
        acc=r.xd(9:11)+[0;0;9.81];
        z=acc/norm(acc);x=cross([0;1;0],z);x=x/norm(x);
        maxQ=max(maxQ,norm(RodriguesQuaternion(Eul2Quat(r.q))-[x,cross(z,x),z],'fro'));
        assert(isequaln(a.controller.result{k}.plantInput,b.controller.result{k}.plantInput))
    end
    assert(maxW==0&&maxQ<1e-12&&n==1600&&init==1)
    R=RodriguesQuaternion(Eul2Quat(Q));
    err=zeros(1,n-2);
    for i=2:n-1
        S=R(:,:,i)'*(R(:,:,i+1)-R(:,:,i-1))/.05;
        S=(S-S')/2;
        err(i-1)=norm(W(:,i)-[S(3,2);S(1,3);S(2,1)]);
    end
    jumps=vecnorm(diff(X(13:15,:),1,2))>1e-10;
    keep=~(jumps(1:end-1)|jumps(2:end));
    row=[seed,n,count,inactive,init,maxW,maxQ,numel(err),max(err),sqrt(mean(err.^2)),sum(keep),max(err(keep)),sqrt(mean(err(keep).^2))];
    stats=[stats;row];
    fprintf('PASS %d flight %d plant %d inactive %d init %d w %.4g rotation %.4g N %d max %.6g RMS %.6g smooth %d max %.6g RMS %.6g\n',row)
    writetable(array2table(stats,'VariableNames',{'seed','flight','plant','inactive','init','wError','rotationError','N','maxError','rmsError','smoothN','smoothMax','smoothRms'}),fullfile(out,'summary.csv'))
end
fprintf('ALL max %.12g RMS %.12g smoothMax %.12g smoothRMS %.12g\n',max(stats(:,9)),sqrt(mean(stats(:,10).^2)),max(stats(:,12)),sqrt(mean(stats(:,13).^2)))
end
