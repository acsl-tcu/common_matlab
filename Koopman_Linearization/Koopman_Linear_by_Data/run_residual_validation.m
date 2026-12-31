function run_residual_validation(out)
% Run from the repository root in MATLAB R2024b. Choose a new output folder.
%   addpath('Koopman_Linearization/Koopman_Linear_by_Data')
%   run_residual_validation('validation_repeat')
% To generate the PNGs and report afterwards (NumPy, SciPy, Matplotlib):
%   python Koopman_Linearization/Koopman_Linear_by_Data/plot_residual_split.py validation_repeat
prepare_residual_split(out);
for rho=[0.990 0.995 0.999]
    fit_residual_split(out,rho);
end
evaluate_residual_split(out);
end
