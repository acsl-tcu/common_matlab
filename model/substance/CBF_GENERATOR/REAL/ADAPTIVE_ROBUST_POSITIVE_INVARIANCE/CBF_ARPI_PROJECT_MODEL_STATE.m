function y=CBF_ARPI_PROJECT_MODEL_STATE(x,kind)
% Projection of the cable direction onto S^2, after the original projection.
% Original Euler-coordinate plant: 24 states; mass-estimation model: 25.
% pT is state 19:21 in both; the other states are deliberately untouched.
assert(isnumeric(x)&&isreal(x)&&iscolumn(x)&&all(isfinite(x)), ...
 'CBFRPI:ProjectionState','Invalid suspended-load model state.');
y=x;
if strcmp(kind,'plant')
 assert(numel(x)==24,'CBFRPI:ProjectionLayout','Expected the original 24-state plant.');
elseif strcmp(kind,'estimator')
 assert(numel(x)==25,'CBFRPI:ProjectionLayout','Expected the 25-state mass estimator.');
else
 error('CBFRPI:ProjectionKind','Unknown state projection kind.');
end
c=x(19:21);n=norm(c);
assert(isfinite(n)&&n>sqrt(eps),'CBFRPI:UndefinedCableDirection','Cable direction is numerically undefined (norm %.17g).',n);
if strcmp(kind,'plant')
 % Same numerical consistency check used in the independent HLC tests.
 % This is NOT a relaxation of the STEP unit-vector check (1e-9).
 assert(abs(n-1)<1e-7,'CBFRPI:PlantCableIntegrationDrift', ...
  'Plant cable norm %.17g exceeds the numerical integration budget (1e-7).',n);
end
% For EKF the unconstrained posterior can have a radial component. Project
% the estimate onto the physical state space before HLC/CBF and prediction.
% The post-projection estimation error contract is still checked in SCHEME.
y(19:21)=c/n;
assert(abs(norm(y(19:21))-1)<=8*eps,'CBFRPI:ProjectionResidual','Cable projection did not produce a unit direction.');
end
