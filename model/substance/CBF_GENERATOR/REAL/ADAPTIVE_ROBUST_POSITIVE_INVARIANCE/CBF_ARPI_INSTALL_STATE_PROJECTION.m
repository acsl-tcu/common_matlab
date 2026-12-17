function CBF_ARPI_INSTALL_STATE_PROJECTION(agent)
% Instance-specific hooks; called only by RPI INIT before the plant ZOH adapter.
% Preserve original projections, including nonnegative mass projection.
plant=agent.plant;ekf=agent.estimator.ekf;model=ekf.model;
assert(isa(plant,'MODEL_CLASS')&&isa(ekf,'EKF')&&isa(model,'MODEL_CLASS')&&~isequal(plant,model), ...
 'CBFRPI:ProjectionModel','Expected separate original plant and EKF prediction model instances.');
checkLayout(plant.state,false);checkLayout(model.state,true);checkLayout(ekf.result.state,true);
p0=plant.projection;e0=model.projection;
assert(isa(p0,'function_handle')&&isa(e0,'function_handle')&& ...
 ~contains(func2str(p0),'CBF_ARPI_PROJECT_MODEL_STATE')&&~contains(func2str(e0),'CBF_ARPI_PROJECT_MODEL_STATE'), ...
 'CBFRPI:ProjectionAlreadyInstalled','Use fresh plant and estimator instances for a flight.');
% Validate both original projection interfaces before installing either hook.
CBF_ARPI_PROJECT_MODEL_STATE(p0(plant.state.get()),'plant');
CBF_ARPI_PROJECT_MODEL_STATE(e0(model.state.get()),'estimator');
plant.projection=@(x) CBF_ARPI_PROJECT_MODEL_STATE(p0(x),'plant');
model.projection=@(x) CBF_ARPI_PROJECT_MODEL_STATE(e0(x),'estimator');
% EKF.do already applies model.projection to both the prediction endpoint
% and the corrected posterior, then stores it in result.state and model.state.
end
function checkLayout(s,isEstimator)
expected=["p","q","v","w","pL","vL","pT","wL"];
counts=3*ones(1,8);
if isEstimator,expected=[expected,"mL"];counts=[counts,1];end
assert(isequal(string(s.list(:))',expected)&&isequal(double(s.num_list(:))',counts), ...
 'CBFRPI:ProjectionLayout','Suspended-load state layout differs from the audited Euler model.');
x=s.get();assert(isequal(x(19:21),s.pT(:)),'CBFRPI:ProjectionLayout','Cable coordinate indexing mismatch.');
end
