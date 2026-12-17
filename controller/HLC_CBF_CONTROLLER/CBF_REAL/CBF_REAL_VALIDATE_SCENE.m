function CBF_REAL_VALIDATE_SCENE(cfg,world)
% Generic method capability. Never pass the obstacle map to bank synthesis.
if isfield(cfg,'staticSceneRequired')&&cfg.staticSceneRequired
    assert(isfield(world,'dynamicIndices')&&isempty(world.dynamicIndices), ...
        'CBFReal:StaticSceneRequired','Selected method requires a static scene.');
end
end
