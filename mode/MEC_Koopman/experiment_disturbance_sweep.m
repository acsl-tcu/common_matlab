function d = experiment_disturbance_sweep(t)
% Sweep from 7 to 37 seconds, followed by 10 seconds of flight recovery.
amplitude = [1; 0.1; 0.1; 0.1];
f0 = [0.1; 0.2; 0.3; 0.4];
f1 = [2.0; 1.8; 1.6; 1.4];
startTime = 7;
endTime = 37;
rampTime = 2;
if t < startTime || t >= endTime
    d = zeros(4,1);
    return
end
tau = t - startTime;
phase = 2*pi*(f0*tau + 0.5*(f1-f0)/(endTime-startTime)*tau^2);
ramp = min([tau/rampTime, (endTime-t)/rampTime, 1]);
d = amplitude .* (0.5*(1-cos(pi*ramp))) .* cos(phase);
end
