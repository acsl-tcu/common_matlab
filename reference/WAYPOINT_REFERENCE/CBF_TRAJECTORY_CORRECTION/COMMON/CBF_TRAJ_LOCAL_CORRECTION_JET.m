function jet=CBF_TRAJ_LOCAL_CORRECTION_JET(mode,j0,s,omega)
% Single mode-dependent local analytic correction, evaluated for diagnostics.
% No future plant input is assumed. The same j0 is sent to HLC at s=0.
if s==0,jet=j0;return;end
switch mode
    case 'CARRY'
        % REV69: exact local affine jet (P or PV_Z).
        jet=[j0(:,1)+s*j0(:,2),j0(:,2),zeros(3,5)];
    case 'RETURN'
        jet=CBF_TRAJ_RETURN_JET(j0,s,omega);
    case {'NOMINAL','DEGRADED'}
        jet=[j0(:,1),zeros(3,6)];
    otherwise
        error('CBFTraj:CorrectionMode','Unexpected correction mode');
end
end
