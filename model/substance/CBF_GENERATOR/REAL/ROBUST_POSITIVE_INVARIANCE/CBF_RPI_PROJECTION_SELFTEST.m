function CBF_RPI_PROJECTION_SELFTEST()
% Run from the generator before compiling. Source fixture is the GUI log.
here=fileparts(mfilename('fullpath'));
q=load(fullfile(here,'DESIGN_DATA','CBF_RPI_CABLE_PROJECTION_TEST_DATA.mat'));
for k=1:size(q.loggedCable,2)
 x=(1:24)';x(19:21)=q.loggedCable(:,k);
 y=CBF_RPI_PROJECT_MODEL_STATE(x,'plant');
 assert(abs(norm(y(19:21))-1)<=8*eps&&isequal(y([1:18,22:24]),x([1:18,22:24])));
 assert(norm(cross(x(19:21),y(19:21)))<=8*eps);
 % Test the estimator composition with the actual original mass projection.
 xe=[x;-.01];xe=[xe(1:end-1);max(0,xe(end))];
 ye=CBF_RPI_PROJECT_MODEL_STATE(xe,'estimator');
 assert(isequal(ye([1:18,22:25]),xe([1:18,22:25]))&&abs(norm(ye(19:21))-1)<=8*eps);
end
x=zeros(24,1);x(19:21)=[0;0;-(1-1.1e-9)];
assert(abs(norm(x(19:21))-1)>1e-9);
y=CBF_RPI_PROJECT_MODEL_STATE(x,'plant');assert(abs(norm(y(19:21))-1)<=8*eps);
x(21)=-.999;rejected=false;
try,CBF_RPI_PROJECT_MODEL_STATE(x,'plant');catch ME,rejected=strcmp(ME.identifier,'CBFRPI:PlantCableIntegrationDrift');end
assert(rejected,'CBFRPI:ProjectionSelftest','Excessive plant integration drift was not rejected.');
x(21)=0;rejected=false;
try,CBF_RPI_PROJECT_MODEL_STATE([x;.14],'estimator');catch ME,rejected=strcmp(ME.identifier,'CBFRPI:UndefinedCableDirection');end
assert(rejected,'CBFRPI:ProjectionSelftest','Undefined estimator direction was not rejected.');
fprintf('[CBF RPI] Cable projection self-test passed (%d logged vectors + invalid cases).\n',size(q.loggedCable,2));
end
