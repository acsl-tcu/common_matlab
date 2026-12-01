function cfg=CBF_REAL_D2T_INIT(cfg)
% Scheme-owned settings. No generated math or solver modification.
        % PAPER-STYLE augmentation, not original physical thrust ZOH.
        % Physical thrust T(s) varies quadratically while nuT/tau are ZOH.
        cfg.name='PAPER_DYNAMIC_THRUST_IHOCBF_INPUT_ADAPTER_SIM_ONLY';
        cfg.schemeFile='CBF_REAL_SCHEME_03_PAPER_EXTENSION.m';
        cfg.requiredGenerated={'CBF_REAL_D2T_JET.m', ...
                           'CBF_REAL_D2T_OBSTACLE_EVAL.m', ...
                           'CBF_REAL_D2T_ALL_EVAL.m', ...
                            'CBF_REAL_D2T_ANGLE_ROWS.m','CBF_REAL_D2T_CABLE_ANGLE_ROWS.m','CBF_REAL_D2T_SAMPLED_EVAL.m'};
        cfg.paperThrustState=struct('initialized',false,'T',NaN,'q',NaN);
        cfg.paperThrustBounds=[0;20];
        % REV60: no fixed dT/ddT caps. Kernel uses current T,q,H and bounds.
        cfg.paperTorqueBounds=[-1,1;-1,1;-1,1]; % existing physical limits
        % cfg.paperControlScale=[100;1;1]; % objective weights ONLY, not bounds
        cfg.paperControlScale = [100; 0.42725; 0.57001];
        cfg.paperPlaneMethod='CENTER'; % CENTER / SHAPE / PW / SELECTIVE / FIXED_SHAPE
        cfg.paperDroneSphereEnabled=false;
        cfg.paperLoadSphereEnabled=false; % master switch: original/offset payload sphere + ground
        cfg.paperCableObstacleEnabled=true; % cable geometry + corresponding ground
        cfg.paperLoadSphereOffsetM=0.10; % TEST candidate [m]; 0 = original sphere
        % Shape switches are independent of body/cable tilt and tension switches.
        cfg.paperBodyTiltEnabled=true;
        cfg.paperBodyTiltMaxDeg=40;
        cfg.paperBodyTiltLambda=[2;2]; % design gains (REV58 trial values)
        cfg.paperCableTiltEnabled=true;
        cfg.paperCableTiltMaxDeg=60;
        cfg.paperCableTiltLambda=[1;2;8;16];
        cfg.paperGroundEnabled=true; % flight phase only, point heights
        cfg.paperGroundZ=0;
        cfg.paperGroundLambda=[2;4;8;16];
        cfg.paperTensionEnabled=false; % generated, opt-in (REV58 conflicts)
        cfg.paperTensionMinN=0;
        cfg.paperTensionLambda=[2;2];
        cfg.paperLambda=[2;4;8;16];
        cfg.paperCableRadiusM=0.20;
        cfg.paperCableAxialMarginM=0.02;
        cfg.paperPhysicalCableRadiusM=0.015;
        cfg.paperStateProjectionLimit=0.005;
        cfg.paperMaxParts=36;
        % REV69 追加設定
        cfg.paperThrustRateRho = 0;
        cfg.paperTrajectoryPVZ = true; % legacy compatibility; common trajectory no longer branches on this
        % Research-only legacy continuation policy; not a safety certificate.
        cfg.failurePolicy='continueBounded';
        cfg.inputProfileKind='QUADRATIC_THRUST';
        cfg.lifecycleFcn=@CBF_REAL_D2T_LIFECYCLE;
        cfg.sourceTemplateGenerated=true;
        cfg.requiredSource={'CBF_REAL_D2T_INPUT_KERNEL.m','CBF_REAL_D2T_LIFECYCLE.m'};



end
