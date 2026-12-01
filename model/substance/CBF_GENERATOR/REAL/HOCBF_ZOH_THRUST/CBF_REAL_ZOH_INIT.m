function cfg=CBF_REAL_ZOH_INIT(cfg)
% Scheme-owned settings. No generated math or solver modification.
        cfg.name='JOINT_ZOH_SPHERE_CABLE_ELLIPSOID';
        cfg.schemeFile='CBF_REAL_SCHEME_01_JOINT_ZOH.m';
        cfg.requiredGenerated={'CBF_REAL_ZOH_DIAG_EVAL.m'};
        cfg.inputProfileKind='ZOH';


end
