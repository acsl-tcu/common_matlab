function polynomial=CBF_REAL_JOINT_ZOH_HLC_RESIDUAL_POLYNOMIAL_SOURCE(stateVector,nominalInput,context,hlcGains,referenceJet)
% Fixed 40-node exact polynomial representation (degree T<=3, total tau<=2).
% Input basis is independent of obstacles, reference and physical parameters.
persistent nodes inverseBasisMatrix
if isempty(nodes)
 unitAxes=eye(3);torqueNodes=[zeros(3,1),unitAxes,-unitAxes,unitAxes(:,1)+unitAxes(:,2),unitAxes(:,1)+unitAxes(:,3),unitAxes(:,2)+unitAxes(:,3)];nodes=zeros(4,40);nodeOffset=0;
 for thrustNode=[-1,-.5,.5,1],nodes(:,nodeOffset+(1:10))=[thrustNode*ones(1,10);torqueNodes];nodeOffset=nodeOffset+10;end
 basisMatrix=inputBasis(nodes);inverseBasisMatrix=basisMatrix\eye(40);
end
inputMidpoint=(context.inputLowerBound+context.inputUpperBound)/2;inputHalfRange=(context.inputUpperBound-context.inputLowerBound)/2;inputSamples=[inputMidpoint+inputHalfRange.*nodes,nominalInput];residualSamples=virtualResidual(zohTaylorJet(stateVector,inputSamples,context.physicalParameters),hlcGains,referenceJet);
polynomial.coeff=residualSamples(:,1:40)*inverseBasisMatrix;polynomial.raw=residualSamples(:,41);
% Explicit test normalization: maximum sampled residual change per row,
% floor at one in corresponding derivative units. Not original REV033 weights.
polynomial.scale=max(1,max(abs(residualSamples(:,1:40)-polynomial.raw),[],2));
end

function basisMatrix=inputBasis(normalizedInputs)
thrust=normalizedInputs(1,:);torqueX=normalizedInputs(2,:);torqueY=normalizedInputs(3,:);torqueZ=normalizedInputs(4,:);torqueBasis=[ones(size(thrust));torqueX;torqueY;torqueZ;torqueX.^2;torqueY.^2;torqueZ.^2;torqueX.*torqueY;torqueX.*torqueZ;torqueY.*torqueZ];basisMatrix=[torqueBasis;torqueBasis.*thrust;torqueBasis.*thrust.^2;torqueBasis.*thrust.^3];
end

function residual=virtualResidual(stateTaylorJet,hlcGains,referenceJet)
% True right-sided ZOH output jets; no derivatives of sampled Vfd values.
inputCount=size(stateTaylorJet,3);loadDerivatives=reshape(stateTaylorJet(8:10,:,:),3,7,inputCount).*reshape(factorial(0:6),1,7,1);referenceDerivatives=reshape(referenceJet,4,7);trackingError=loadDerivatives-referenceDerivatives(1:3,:);
% MATLAB implicit expansion of reference along input columns.
residual=zeros(4,inputCount);residual(1,:)=reshape(trackingError(3,3,:)+sum(reshape(hlcGains.F1,1,2,1).*trackingError(3,1:2,:),2),1,inputCount);
residual(2,:)=reshape(trackingError(1,7,:)+sum(reshape(hlcGains.F2,1,6,1).*trackingError(1,1:6,:),2),1,inputCount);
residual(3,:)=reshape(trackingError(2,7,:)+sum(reshape(hlcGains.F3,1,6,1).*trackingError(2,1:6,:),2),1,inputCount);
quaternionJet=stateTaylorJet(1:4,:,:);yawNumeratorJet=zeros(3,inputCount);yawDenominatorJet=yawNumeratorJet;
for k=0:2
 yawNumeratorJet(k+1,:)=2*(coefficientProduct(quaternionJet(1,:,:),quaternionJet(4,:,:),k)+coefficientProduct(quaternionJet(2,:,:),quaternionJet(3,:,:),k));
 yawDenominatorJet(k+1,:)=coefficientProduct(quaternionJet(1,:,:),quaternionJet(1,:,:),k)+coefficientProduct(quaternionJet(2,:,:),quaternionJet(2,:,:),k)-coefficientProduct(quaternionJet(3,:,:),quaternionJet(3,:,:),k)-coefficientProduct(quaternionJet(4,:,:),quaternionJet(4,:,:),k);
end
yaw=atan2(yawNumeratorJet(1,:),yawDenominatorJet(1,:));yawDenominatorSquared=yawNumeratorJet(1,:).^2+yawDenominatorJet(1,:).^2;assert(all(yawDenominatorSquared>0),'CBFJointZOH:YawSingular');yawRateNumerator=yawDenominatorJet(1,:).*yawNumeratorJet(2,:)-yawNumeratorJet(1,:).*yawDenominatorJet(2,:);yawRate=yawRateNumerator./yawDenominatorSquared;yawAcceleration=(2*(yawDenominatorJet(1,:).*yawNumeratorJet(3,:)-yawNumeratorJet(1,:).*yawDenominatorJet(3,:))-yawRate.*2.*(yawNumeratorJet(1,:).*yawNumeratorJet(2,:)+yawDenominatorJet(1,:).*yawDenominatorJet(2,:)))./yawDenominatorSquared;
residual(4,:)=yawAcceleration-referenceDerivatives(4,3)+hlcGains.F4(1)*(yaw-referenceDerivatives(4,1))+hlcGains.F4(2)*(yawRate-referenceDerivatives(4,2));
end

function stateTaylorJet=zohTaylorJet(stateVector,inputSamples,physicalParameters)
% Fixed-size vectorized copy of the polynomial coefficient recurrence in
% generated CBF_REAL_ZOH_DIAG_EVAL. No state propagation or finite differences.
inputCount=size(inputSamples,2);stateTaylorJet=zeros(19,7,inputCount);stateTaylorJet(:,1,:)=repmat(stateVector,1,1,inputCount);thrust=inputSamples(1,:);inertia=physicalParameters.J(:);
for k=0:5
 quaternionJet=stateTaylorJet(1:4,:,:);bodyRateJet=stateTaylorJet(5:7,:,:);cableDirectionJet=stateTaylorJet(14:16,:,:);cableAngularRateJet=stateTaylorJet(17:19,:,:);rhsCoefficient=zeros(19,inputCount);
 rhsCoefficient(1,:)=-.5*(coefficientProduct(quaternionJet(2,:,:),bodyRateJet(1,:,:),k)+coefficientProduct(quaternionJet(3,:,:),bodyRateJet(2,:,:),k)+coefficientProduct(quaternionJet(4,:,:),bodyRateJet(3,:,:),k));
 rhsCoefficient(2,:)=.5*(coefficientProduct(quaternionJet(1,:,:),bodyRateJet(1,:,:),k)+coefficientProduct(quaternionJet(3,:,:),bodyRateJet(3,:,:),k)-coefficientProduct(quaternionJet(4,:,:),bodyRateJet(2,:,:),k));
 rhsCoefficient(3,:)=.5*(coefficientProduct(quaternionJet(1,:,:),bodyRateJet(2,:,:),k)+coefficientProduct(quaternionJet(4,:,:),bodyRateJet(1,:,:),k)-coefficientProduct(quaternionJet(2,:,:),bodyRateJet(3,:,:),k));
 rhsCoefficient(4,:)=.5*(coefficientProduct(quaternionJet(1,:,:),bodyRateJet(3,:,:),k)+coefficientProduct(quaternionJet(2,:,:),bodyRateJet(2,:,:),k)-coefficientProduct(quaternionJet(3,:,:),bodyRateJet(1,:,:),k));
 rhsCoefficient(5:7,:)=-coefficientCross(bodyRateJet,inertia.*bodyRateJet,k)./inertia;if k==0,rhsCoefficient(5:7,:)=rhsCoefficient(5:7,:)+inputSamples(2:4,:)./inertia;end
 rhsCoefficient(8:10,:)=reshape(stateTaylorJet(11:13,k+1,:),3,inputCount);thrustAxisJet=zeros(3,k+1,inputCount);cableDirectionRateJet=thrustAxisJet;
 for j=0:k
  thrustAxisJet(:,j+1,:)=reshape([2*(coefficientProduct(quaternionJet(2,:,:),quaternionJet(4,:,:),j)+coefficientProduct(quaternionJet(1,:,:),quaternionJet(3,:,:),j));2*(coefficientProduct(quaternionJet(3,:,:),quaternionJet(4,:,:),j)-coefficientProduct(quaternionJet(1,:,:),quaternionJet(2,:,:),j));coefficientProduct(quaternionJet(1,:,:),quaternionJet(1,:,:),j)-coefficientProduct(quaternionJet(2,:,:),quaternionJet(2,:,:),j)-coefficientProduct(quaternionJet(3,:,:),quaternionJet(3,:,:),j)+coefficientProduct(quaternionJet(4,:,:),quaternionJet(4,:,:),j)],3,1,inputCount);
  cableDirectionRateJet(:,j+1,:)=reshape(coefficientCross(cableAngularRateJet,cableDirectionJet,j),3,1,inputCount);
 end
 for j=0:k
  cableForceCoefficient=thrust.*coefficientDot(cableDirectionJet,thrustAxisJet,j)-physicalParameters.m*physicalParameters.cableL*coefficientDot(cableDirectionRateJet,cableDirectionRateJet,j);rhsCoefficient(11:13,:)=rhsCoefficient(11:13,:)+reshape(cableDirectionJet(:,k-j+1,:),3,inputCount).*cableForceCoefficient/(physicalParameters.m+physicalParameters.mL);
 end
 if k==0,rhsCoefficient(13,:)=rhsCoefficient(13,:)-physicalParameters.gravity;end
 rhsCoefficient(14:16,:)=reshape(cableDirectionRateJet(:,k+1,:),3,inputCount);rhsCoefficient(17:19,:)=-coefficientCross(cableDirectionJet,thrustAxisJet,k).*thrust/(physicalParameters.m*physicalParameters.cableL);
 stateTaylorJet(:,k+2,:)=reshape(rhsCoefficient/(k+1),19,1,inputCount);
end
end

function productCoefficient=coefficientProduct(leftJet,rightJet,order)
inputCount=size(leftJet,3);productCoefficient=zeros(1,inputCount);for j=0:order,productCoefficient=productCoefficient+reshape(leftJet(:,j+1,:),1,inputCount).*reshape(rightJet(:,order-j+1,:),1,inputCount);end
end

function dotCoefficient=coefficientDot(leftJet,rightJet,order)
inputCount=size(leftJet,3);dotCoefficient=zeros(1,inputCount);for j=0:order,dotCoefficient=dotCoefficient+sum(reshape(leftJet(:,j+1,:),3,inputCount).*reshape(rightJet(:,order-j+1,:),3,inputCount),1);end
end

function crossCoefficient=coefficientCross(leftJet,rightJet,order)
inputCount=size(leftJet,3);crossCoefficient=zeros(3,inputCount);for j=0:order,crossCoefficient=crossCoefficient+cross(reshape(leftJet(:,j+1,:),3,inputCount),reshape(rightJet(:,order-j+1,:),3,inputCount),1);end
end

