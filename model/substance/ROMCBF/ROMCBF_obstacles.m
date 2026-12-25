function [O,n,known,changed] = ROMCBF_obstacles(observed,known)
% 現在センサ検知部品を蓄積。未観測障害物・真値は読み込まない。
% 静的楕円体/球のみ。動的障害物は本証明の対象外。
assert(isstruct(observed) && isfield(observed,'parts'),'観測障害物なし');
if isfield(observed,'dynamicIndices'),assert(isempty(observed.dynamicIndices),'動的障害物は未認証');end
if isempty(known),known=struct('O',zeros(12,64),'n',0);end
changed=false;
for j=1:numel(observed.parts)
    p=observed.parts(j);
    R=double(p.R);assert(norm(R'*R-eye(3),'fro')<=1e-6 && det(R)>0);
    if strcmp(p.kind,'ellipsoid')
        a=p.params.axes(:);
    elseif strcmp(p.kind,'sphere')
        a=repmat(p.params.radius,3,1);
    else
        error('ROMCBF:Shape','未認証の障害物表現');
    end
    assert(numel(a)==3 && all(a>0) && all(isfinite(a)));
    S=R*diag(a);col=[p.center(:);reshape(S.',9,1)];
    duplicate=false;
    for k=1:known.n
        if all(known.O(:,k)==col),duplicate=true;break,end
    end
    if ~duplicate
        assert(known.n<64,'固定容量超過：障害物を黙って除外しない');
        known.n=known.n+1;known.O(:,known.n)=col;changed=true;
    end
end
n=known.n;O=known.O;
end
