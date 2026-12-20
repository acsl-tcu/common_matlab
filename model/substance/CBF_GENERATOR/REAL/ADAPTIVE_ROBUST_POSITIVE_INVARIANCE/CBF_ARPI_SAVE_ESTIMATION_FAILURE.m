function CBF_ARPI_SAVE_ESTIMATION_FAILURE(t,C,A,xHlc,x,xt,zh,zt,vh,vt,P,raw,plantParam)
% Failure-only diagnostics. No modification of the certificate or command.
labels={'p_x','p_y','p_z','v_x','v_y','v_z','att_x','att_y','att_z','omega_x','omega_y','omega_z','cable_x','cable_y','cableRate_x','cableRate_y'};
e=abs(zh-zt);E=A.B.E(:);ratio=e./max(E,realmin);bad=find(~isfinite(e)|e>E);
detail=struct('time',t,'labels',{labels},'error',e,'bound',E,'ratio',ratio,'bad',bad, ...
 'estimatedChartValid',vh,'trueChartValid',vt,'hlcState',xHlc,'cbfState',x,'trueState',xt, ...
 'zEstimated',zh,'zTrue',zt,'massInterval',A.S.I,'bankGroup',A.B.group,'cell',A.S.cell, ...
 'referenceP',A.S.p,'referenceV',A.S.v,'referenceA',A.S.a,'P',P,'raw',raw,'plantParam',plantParam, ...
 'design',C.design,'settings',C.settings,'stateSource',C.stateSource);
fprintf(2,'[ARPI estimation contract] t=%.9g chart estimate=%d truth=%d\n',t,vh,vt);
for k=bad(:).',fprintf(2,' %s: abs=%.9g bound=%.9g ratio=%.6g\n',labels{k},e(k),E(k),ratio(k));end
try
 save(fullfile(pwd,'CBF_ARPI_ESTIMATION_FAILURE.mat'),'detail');
catch ME
 warning('CBFARPI:EstimationLog','%s',ME.message);
end
end
