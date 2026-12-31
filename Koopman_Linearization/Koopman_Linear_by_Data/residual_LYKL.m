function model = residual_LYKL(Z,dU,Znext)
% Keep the reference SDP and check its certificate in normalized coordinates.
assert(size(Z,1)==25 && size(dU,1)==4);
[~,A,~,P,model] = rensyuuLYKL_error(Z,dU,Znext,struct('weight',false));
rho = 0.99;
block = [rho*P,A'*P; P*A,rho*P];
check.minP = min(eig(P));
check.traceError = abs(trace(P)-25);
check.minBlock = min(eig(block));
check.etaGap = check.minBlock-model.eta_history(end);
check.minDecay = min(eig(rho^2*P-A'*P*A,'vector'));
tol = 1e-7;
check.passed = check.minP >= 1e-6-tol && check.traceError <= tol && ...
    check.minBlock >= 0 && check.etaGap >= -tol && ...
    check.minDecay >= -tol && model.max_abs_eig <= rho;
model.certificate = check;
disp(check)
if ~check.passed
    warning('Lyapunov certificate failed numerical checks.');
end
end
