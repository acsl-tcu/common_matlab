function [graph,nCell,report]=ROMCBF_graph_init(theta,O,nObs,cells)
% Flight初期化：任意の3Dセルと候補入力を対象に、全後続集合が閉包に
% 含まれるものだけを採用。未認証のセルを実行時に追加しない。
% cells(k): center(24),lower(24),upper(24),actions(4xM)
nCell=numel(cells);assert(nCell<=256);
graph=zeros(53,256);lo=zeros(24,nCell);hi=lo;edge=cell(nCell,1);
ex=theta(18:23);M=theta(12:13);rep=[3 3 3 3 9 3];
for j=1:nCell
    c=cells(j).center(:);l=cells(j).lower(:);h=cells(j).upper(:);
    assert(all(isfinite([c;l;h])) && all(l<=c & c<=h));
    lo(:,j)=l;hi(:,j)=h;delta=max(c-l,h-c);
    rad=[norm(delta(1:3));norm(delta(4:6));norm(delta(7:9));norm(delta(10:12));norm(delta(13:21));norm(delta(22:24))]+ex;
    A=cells(j).actions;assert(size(A,1)==4 && size(A,2)<=16);edge{j}=struct('a',{},'l',{},'h',{});
    for k=1:size(A,2)
        U=zeros(4,24);U(:,1)=A(:,k);
        [s,~,~,~,~,~,y,r]=ROMCBF_step_mex(int32(2),theta,c,rad,M,O,int32(nObs),zeros(9,1), ...
            zeros(16,1),zeros(19,1),zeros(28,1),zeros(4,1),zeros(4,1),zeros(24,1),int32(0),U,int32(1),zeros(53,256),int32(0),zeros(195,1));
        if s==1
            rr=repelem(r+ex,rep(:));rr=rr(:)+1e-10;
            edge{j}(end+1)=struct('a',A(:,k),'l',y-rr,'h',y+rr); %#ok<AGROW>
        end
    end
end
active=true(1,nCell);rounds=0;
while true
    rounds=rounds+1;new=false(1,nCell);
    for j=find(active)
        for k=1:numel(edge{j})
            e=edge{j}(k);
            if boxCover(e.l,e.h,lo(:,active),hi(:,active))
                new(j)=true;graph(:,j)=[lo(:,j);hi(:,j);e.a;1];break
            end
        end
    end
    graph(53,~[new false(1,256-nCell)])=0;
    if isequal(new,active),break,end
    active=new;
end
report=struct('closedCells',nnz(active),'rounds',rounds,'physicalEdges',sum(cellfun(@numel,edge)));
end
function yes=boxCover(l,h,L,H)
% 盒の合併被覆を面で分割。探索上限は不採用扱い、安全性を緩めない。
stack={ [l h] };used=0;yes=false;
while ~isempty(stack)
    B=stack{end};stack(end)=[];a=B(:,1);b=B(:,2);used=used+1;if used>50000,return,end
    valid=all(H>=a & L<=b,1);
    if ~any(valid),return,end
    if any(all(L(:,valid)<=a & H(:,valid)>=b,1)),continue,end
    best=-1;ix=0;v=0;
    for j=1:numel(a)
        vals=[L(j,valid),H(j,valid)];vals=vals(vals>a(j)&vals<b(j));
        if isempty(vals),continue,end
        [q,k]=max(min(vals-a(j),b(j)-vals)/(b(j)-a(j)));
        if q>best,best=q;ix=j;v=vals(k);end
    end
    if ix==0,return,end
    left=B;right=B;left(ix,2)=v;right(ix,1)=v;stack{end+1}=left;stack{end+1}=right;
end
yes=true;
end
