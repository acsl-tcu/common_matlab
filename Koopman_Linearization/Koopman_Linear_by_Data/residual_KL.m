function model = residual_KL(Z,dU,Znext)
% Inputs are normalized centered observables and normalized compensation.
assert(size(Z,1)==25 && size(dU,1)==4);
model = KL_error(Z,dU,Znext,struct('weight',false));
model.max_abs_eig = max(abs(eig(model.A)));
end
