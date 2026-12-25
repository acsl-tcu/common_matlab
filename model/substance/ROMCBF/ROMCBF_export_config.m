function policy = ROMCBF_export_config(agent,hlc,policy,filename)
% 証明に必要な物理値は実クラスから取得する。安全方針のみ呼出元から指定。
[fmax,taumax]=ROMCBF_read_limits(hlc);policy.fmax=fmax;policy.taumax=taumax;
P=agent.parameter.get(["mass","jx","jy","jz","gravity","loadmass","cableL"]);
% 既存の安全形状設定（実機寸法＋安全余裕）。Flightごとの上書きも取得。
assert(isfield(policy,'geometryOptions'),'geometryOptionsを現行Flight設定から指定');
G=CBF_COMMON_GEOMETRY(struct('cableL',P(7)),policy.geometryOptions);
assert(G.includeGround && G.groundZ==0,'地面モデル不一致');
policy.radii=[G.loadSafetyRadius;G.droneSafetyRadius;G.cableSafetyRadius];
p=struct('m',P(1),'J',P(2:4),'g',P(5),'L',P(7),'H',hlc.param.dt, ...
    'fmax',fmax,'taumax',taumax(:).','mmin',policy.mmin,'utilization',policy.utilization, ...
    'rate',policy.massRate,'radii',policy.radii(:).','e',policy.epsX(:).');
fid=fopen(filename,'w');assert(fid>=0);c=onCleanup(@()fclose(fid)); %#ok<NASGU>
fprintf(fid,'%s\n',jsonencode(p));
end
