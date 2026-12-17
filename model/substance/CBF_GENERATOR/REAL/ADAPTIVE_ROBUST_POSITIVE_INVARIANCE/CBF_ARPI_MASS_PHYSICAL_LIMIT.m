function [physical,hoverCap,hoverPossible]=CBF_ARPI_MASS_PHYSICAL_LIMIT(m,g,Tmax,DU)
% Physical prior is NOT a certification of full-range flight.
assert(all(isfinite([m,g,Tmax,DU]))&&m>0&&g>0&&Tmax>=m*g&&DU>=0);
physical=[0;Tmax/g-m];
% Actual applied input has additive error [-DU,DU] and hard upper Tmax.
hoverCap=(Tmax-2*DU)/g-m;hoverPossible=hoverCap>=0;
end
