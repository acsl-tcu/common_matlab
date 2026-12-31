function fit_residual_split(out,rho_bar)
% SDP steps from rensyuuLYKL_error, keeping the stopping criterion.
load(fullfile(out,'train.mat'),'X','U','Y');
E=X; dU=U; E_next=Y;
max_iter=100; tolerance=1e-5;
prefix=fullfile(out,sprintf('rho%03d',round(1000*rho_bar)));
assert(~isfile([prefix '_100.mat']));


psi        = [E ; dU];
Theta_plus = E_next;

[p, q]             = size(psi);
[p_theta, q_theta] = size(Theta_plus);
n_u = p - p_theta;

N = size(E,2);

assert(N > 0, '学習データが空です');

assert(size(dU,2) == N, ...
    'EとdUのデータ数が一致しません');

assert(isequal(size(E),size(E_next)), ...
    'EとE_nextのサイズが一致しません');

assert(all(isfinite([E(:);dU(:);E_next(:)])), ...
    'NaNまたはInfが含まれています');

fprintf('====================================\n');
fprintf('p         = %d\n', p);
fprintf('p_theta   = %d\n', p_theta);
fprintf('n_u       = %d\n', n_u);
fprintf('q         = %d\n', q);
fprintf('rho_bar   = %.4f\n', rho_bar);
fprintf('====================================\n');

dyn_idx = 1:p_theta;
p_theta_dyn = p_theta;




fprintf('\n===== Numerical diagnostics =====\n');

fprintf('max|E|      = %.3e\n', max(abs(E(:))));
fprintf('max|dU|     = %.3e\n', max(abs(dU(:))));
fprintf('max|E_next| = %.3e\n', max(abs(E_next(:))));

s = svd(psi, 'econ');
tol_rank = max(size(psi)) * eps(s(1));
rank_psi = sum(s > tol_rank);

fprintf('rank(psi) = %d / %d\n', rank_psi, size(psi,1));
fprintf('max singular value = %.3e\n', s(1));
fprintf('min singular value = %.3e\n', s(end));

row_rms = sqrt(mean(psi.^2, 2));

fprintf('max row RMS = %.3e\n', max(row_rms));
fprintf('min row RMS = %.3e\n', min(row_rms));

zero_idx = find(row_rms < 1e-8 * max(row_rms));
fprintf('Nearly zero rows: ');
disp(zero_idx');


G = (1/q) * Theta_plus * psi';
H = (1/q) * psi * psi';
c = (1/q) * trace(Theta_plus * Theta_plus');

[Usvd, S, ~] = svd(psi, 'econ');
L = (1/sqrt(q)) * Usvd * S;
L_error = norm(H - L*L', 'fro');

fprintf('size(G) = %d × %d\n', size(G,1), size(G,2));
fprintf('size(H) = %d × %d\n', size(H,1), size(H,2));
fprintf('size(L) = %d × %d\n', size(L,1), size(L,2));
fprintf('||H - LL''||_F = %.6e\n\n', L_error);

yalmip('clear');
options = sdpsettings('solver', 'sdpt3', 'verbose', 0);
epsilon = 1e-6;

P_val = eye(p_theta_dyn);

U_previous          = [];
objective_previous  = [];
objective_history   = nan(max_iter,1);
U_change_history    = nan(max_iter,1);
P_change_history    = nan(max_iter,1);
max_eig_history      = nan(max_iter,1);
eta_history          = nan(max_iter,1);   % 元々未初期化だったバグを修正

converged = false;

eig_save_iters = [1, 14];

eigenvalue_history = complex(nan(p_theta, length(eig_save_iters)));

for iter = 1:max_iter

    fprintf('---------- iteration %d ----------\n', iter);


    U  = sdpvar(p_theta, p, 'full');
    nu = sdpvar(1,1);
    W  = sdpvar(p_theta, p_theta, 'symmetric');

    A = U(:,1:p_theta);

    Constraints_U = [];


    Constraints_U = [Constraints_U, trace(W) <= nu];
    Constraints_U = [Constraints_U, W >= epsilon * eye(p_theta)];

    matrix_M = [W,       U*L;
        (U*L)', eye(size(L,2))];
    Constraints_U = [Constraints_U, ...
        matrix_M >= epsilon * eye(size(matrix_M,1))];



    A_dyn = A(dyn_idx, dyn_idx);
    matrix_P = [rho_bar * P_val,        A_dyn' * P_val;
        P_val' * A_dyn,         rho_bar * P_val];
    Constraints_U = [Constraints_U, ...
        matrix_P >= epsilon * eye(2*p_theta_dyn)];

    Objective_U = c - 2*trace(U*G') + nu;

    diagnostics_U = optimize(Constraints_U, Objective_U, options);

    if diagnostics_U.problem ~= 0
        error(['Uの最適化に失敗しました。\n' ...
            'iteration : %d\n' ...
            'problem   : %d\n' ...
            'info      : %s'], ...
            iter, diagnostics_U.problem, diagnostics_U.info);
    end

    U_val = value(U);
    A_val = U_val(:,1:p_theta);

    if n_u > 0
        B_val = U_val(:,p_theta+1:end);
    else
        B_val = [];
    end

    objective_val = value(Objective_U);


    P   = sdpvar(p_theta_dyn, p_theta_dyn, 'symmetric');
    eta = sdpvar(1,1);

    Constraints_P = [];
    Constraints_P = [Constraints_P, P >= epsilon * eye(p_theta_dyn)];
    Constraints_P = [Constraints_P, trace(P) == p_theta_dyn];

    A_val_dyn = A_val(dyn_idx, dyn_idx);

    Stab_P = [rho_bar * P,        A_val_dyn' * P;
        P * A_val_dyn,      rho_bar * P];

    Constraints_P = [Constraints_P, Stab_P >= eta * eye(2*p_theta_dyn)];
    Constraints_P = [Constraints_P, Stab_P >= 0];

    diagnostics_P = optimize(Constraints_P, -eta, options);

    if diagnostics_P.problem ~= 0
        error(['Pの最適化に失敗しました。\n' ...
            'iteration : %d\n' ...
            'problem   : %d\n' ...
            'info      : %s'], ...
            iter, diagnostics_P.problem, diagnostics_P.info);
    end

    P_new = value(P);
    P_new = (P_new + P_new') / 2;
    eta_val = value(eta);


    if isempty(U_previous)
        U_change = inf;
        objective_change = inf;
    else
        U_change = norm(U_val - U_previous, 'fro') ...
            / max(1, norm(U_previous, 'fro'));
        objective_change = abs(objective_val - objective_previous) ...
            / max(1, abs(objective_previous));
    end

    P_change = norm(P_new - P_val, 'fro') / max(1, norm(P_val, 'fro'));



    eigenvalues  = eig(A_val);
    max_abs_eig  = max(abs(eigenvalues));

    save_idx = find(eig_save_iters == iter, 1);

    if ~isempty(save_idx)
        eigenvalue_history(:, save_idx) = eigenvalues;
    end

    objective_history(iter) = objective_val;
    U_change_history(iter)  = U_change;
    P_change_history(iter)  = P_change;
    max_eig_history(iter)   = max_abs_eig;
    eta_history(iter)       = eta_val;

    fprintf('Objective          = %.8e\n', objective_val);
    fprintf('max|eig(A)|        = %.8f\n', max_abs_eig);
    fprintf('U change           = %.6e\n', U_change);
    fprintf('P change           = %.6e\n', P_change);
    fprintf('objective change   = %.6e\n', objective_change);
    fprintf('stability margin   = %.6e\n\n', eta_val);

    U_previous         = U_val;
    objective_previous = objective_val;
    history(iter,:)=[iter objective_val U_change objective_change P_change max_abs_eig eta_val];
    model=struct('A',A_val,'B',B_val,'P',P_new,'previousP',P_val,'rho',rho_bar,...
        'history',history,'converged',iter>=2 && U_change<tolerance && objective_change<tolerance);
    if iter==14 || (iter<14 && model.converged)
        save([prefix '_14.mat'],'model');
    end
    if mod(iter,10)==0
        save([prefix '_progress.mat'],'model');
    end
    P_val = P_new;

    if iter >= 2 && U_change < tolerance && objective_change < tolerance
        converged = true;
        fprintf('収束しました。\n');
        fprintf('iteration = %d\n\n', iter);
        break;
    end
end
save([prefix '_100.mat'],'model');
end
