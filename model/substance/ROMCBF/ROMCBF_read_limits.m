function [fmax,taumax] = ROMCBF_read_limits(hlc)
% 現行HLCでは制限値がソース内にある。初期化時のみ読み、変更は拒否/再認証。
path=which(class(hlc));assert(~isempty(path),'HLCソース不明');
src=fileread(path);
tok=regexp(src,'max\(\s*([-+\d.]+)\s*,\s*min\(\s*([-+\d.]+)\s*,\s*tmp\((\d)\)\s*\)\s*\)','tokens');
assert(numel(tok)==4,'HLC飽和形式変更：明示的な制限値取得が必要');
lo=zeros(4,1);hi=lo;
for i=1:4
    assert(str2double(tok{i}{3})==i);
    lo(i)=str2double(tok{i}{1});hi(i)=str2double(tok{i}{2});
end
assert(lo(1)==0 && hi(1)>0 && all(lo(2:4)==-hi(2:4)) && all(hi(2:4)>0));
fmax=hi(1);taumax=hi(2:4);
end
