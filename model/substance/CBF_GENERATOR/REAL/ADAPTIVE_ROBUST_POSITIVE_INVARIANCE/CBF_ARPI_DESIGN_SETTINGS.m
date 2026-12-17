function [cfg,settings]=CBF_ARPI_DESIGN_SETTINGS(raw,dt,hlcParam,sensorRadius,massMode)
% User settings: physical error assumptions and design search bounds.
% Change these deliberately; they are NOT guaranteed EKF error estimates.
% Physical mass may differ between flights. A changing estimate is NOT a
% changing true mass. Set a nonzero rate if the payload can change in flight.
% This is an explicit model contract, not an estimate of the true mass.
Tmax=20; % declared physical thrust limit [N]
% Optional fifth argument, set by Mode 9 Init. Default remains constant.
if nargin<5||isempty(massMode)
    massMode=struct('trueMassVariable',false,'massRate',0,'massOperatingRange',[]);
end
assert(isstruct(massMode)&&isscalar(massMode)&&all(isfield(massMode, ...
    {'trueMassVariable','massRate','massOperatingRange'})), ...
    'CBFARPI:MassMode','Invalid mass mode configuration.');
flag=massMode.trueMassVariable;
assert(islogical(flag)&&isscalar(flag),'CBFARPI:MassMode','Flag must be logical scalar.');
massRate=massMode.massRate;
assert(isnumeric(massRate)&&isreal(massRate)&&isscalar(massRate)&&isfinite(massRate)&& ...
    ((flag&&massRate>0)||(~flag&&massRate==0)), ...
    'CBFARPI:MassMode','Flag and mass rate disagree.');
% Optional KNOWN physical range of the true payload during the entire flight.
% [] means no additional bound beyond the thrust-limited physical domain.
% A nonzero-rate indefinitely invariant certificate needs such a range
% contained in one common certified bank; otherwise the old finite horizon
% is retained, not silently removed.
massOperatingRange=massMode.massOperatingRange;
assert(~flag||~isempty(massOperatingRange),'CBFARPI:MassMode', ...
    'Variable mass mode requires an explicit operating range.');
if massRate==0
    epsMass=0.008;
    % Synthesis candidates centered on the configured nominal mass only.
    % Never used as proof of the measured mass interval. For a different
    % initial nominal mass the grid is regenerated before flight.
    top=Tmax/raw(5)-raw(1);
    massGridRange=[max(0,raw(6)-2*epsMass),min(top,raw(6)+2*epsMass)];
    assert(all(isfinite(massGridRange))&&diff(massGridRange)>0, ...
        'CBFARPI:MassGrid','Nominal payload outside the thrust domain.');
else
    epsMass=0.018;
    massGridRange=[]; % full thrust-limited search for variable payload
end
if ~isempty(massOperatingRange)
    massOperatingRange=double(massOperatingRange(:)');
    top=Tmax/raw(5)-raw(1);
    assert(numel(massOperatingRange)==2&&all(isfinite(massOperatingRange))&& ...
        massOperatingRange(1)>=0&&diff(massOperatingRange)>0&&massOperatingRange(2)<=top, ...
        'CBFARPI:MassDomain','Declared mass range outside the physical domain.');
    massGridRange=massOperatingRange;
end
settings=struct('trueMassVariable',flag,'massRate',massRate,'massCompensationError',epsMass, ...
    'massGridRange',massGridRange,'massOperatingRange',massOperatingRange);
% Amax/AZ/Jmax are search ceilings, NOT certified numerical limits.
% The generator and independent audit decide the actually admissible values.
if massRate==0,Asearch=.65;AZsearch=.15;Jsearch=.3;
else,Asearch=.5;AZsearch=.15;Jsearch=.1;end
L=raw(7);rCable=.015;half=L/2;long=half+rCable;short2=rCable*long;
d=struct('localErrorComponentBounds',[1e-3*ones(1,6),1e-5*ones(1,3),6.685161120849339e-5*ones(1,3),1e-5*ones(1,4)], ...
 'DU',[.05,.002,.002,.002],'lo',[0,-1,-1,-1],'hi',[Tmax,1,1,1], ...
 'thetaBodyLimit',0.10500811384842026,'thetaCableLimit',0.08311268367444874, ...
 'parts',[L,.3^2,0;L/2,short2,long^2-short2;0,.5^2,0], ...
 'clearance',.05,'Amax',Asearch,'AZ',AZsearch,'Jmax',Jsearch,'positionEnvelope',.218, ...
 'lqrQ',[4,4,16,1,1,4,1,1,1,.2,.2,.2,128,128,64,64], ...
 'lqrR',[.1,.01,.01,.01]);
% 40/60 deg are physical limits, NOT the certified operating subset.
assert(d.thetaBodyLimit<=deg2rad(40)&&d.thetaCableLimit<=deg2rad(60), ...
 'CBFARPI:Angles','Design domain exceeds declared physical angle limits.');
cfg=CBF_ARPI_GUI_CONTRACT(raw,dt,hlcParam,sensorRadius,d);
end
