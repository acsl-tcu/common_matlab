function prepare_residual_split(out)
% Preserve contiguous flight segments, including isolated phase markers.
folder=fileparts(mfilename('fullpath'));
root=fileparts(fileparts(folder));
addpath(fullfile(root,'assets'),fullfile(folder,'ObservableFunctions'));
files=dir(fullfile(root,'datasets','*.mat'));
assert(numel(files)==15 && ~isfolder(out));
mkdir(out);
origin=quaternions_all(zeros(12,1));
keep=[1:15 17:26];
segments=struct('id',{},'t',{},'z',{},'u',{},'indices',{});
for id=1:15
    assert(contains(files(id).name,sprintf('random_%03d_',id)));
    s=load(fullfile(files(id).folder,files(id).name),'log');
    d=s.log.Data;
    a=d.agent;
    f=find(d.phase(:)==102)';
    z=zeros(25,numel(f));
    u=zeros(4,numel(f));
    for j=1:numel(f)
        k=f(j);
        e=vec_state(a.estimator.result{k}.state)-vec_state(a.reference.result{k}.state);
        e(4:6)=atan2(sin(e(4:6)),cos(e(4:6)));
        y=quaternions_all(e)-origin;
        z(:,j)=y(keep);
        u(:,j)=a.controller.result{k}.delta_u(:);
    end
    assert(all(isfinite([z;u]),'all'));
    if id==1, base=u; end
    ends=[0 find(diff(f)>1) numel(f)];
    dt=[];
    for j=1:numel(ends)-1
        ix=ends(j)+1:ends(j+1);
        t=reshape(d.t(f(ix)),1,[]);
        dt=[dt diff(t)];
        segments(end+1)=struct('id',id,'t',t,'z',z(:,ix),'u',u(:,ix),'indices',f(ix));
    end
    audit(id,:)=[id,numel(f),numel(dt),min(dt),median(dt),max(dt),isequal(u,base),max(abs(u-base),[],'all')];
    fprintf('%d lengths %s dt %.12g max difference %.12g\n',id,mat2str(diff(ends)),median(dt),audit(id,end));
end
writetable(array2table(audit,'VariableNames',{'id','flight','pairs','minDt','medianDt','maxDt','exactMatch001','maxDiff001'}),fullfile(out,'inputs.csv'));
train=segments([segments.id]<=12);
parts=arrayfun(@(s)[s.z(:,1:end-1);s.u(:,1:end-1);s.z(:,2:end)],train,'UniformOutput',false);
D=[parts{:}];
sz=sqrt(mean(D(1:25,:).^2,2));
su=sqrt(mean(D(26:29,:).^2,2));
X=D(1:25,:)./sz;
U=D(26:29,:)./su;
Y=D(30:end,:)./sz;
kl=residual_KL(X,U,Y);
save(fullfile(out,'split.mat'),'files','segments','sz','su','origin','keep','kl','audit');
save(fullfile(out,'train.mat'),'X','U','Y');
end

function v=vec_state(s)
v=[s.p(:);s.q(:);s.v(:);s.w(:)];
end
