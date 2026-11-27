% SPDX-License-Identifier: Apache-2.0
% Copyright 2026 Türkay Kurtaran
%RUN_ESTIMATION_EXPERIMENTS Reproducible entry point for krBMS MATLAB & Simulink verification.
% Executes Jacobian checks, all 18 synthetic comparative scenarios, native Simulink
% .slx generation & runs, SOH tracking, float64-vs-single parity, golden C fixture
% export, CSV saving, and representative estimation PNG plots.

clear; close all; clc;
models_root = fileparts(mfilename('fullpath'));
addpath(fullfile(models_root, 'parameters'));
addpath(fullfile(models_root, 'matlab'));
addpath(fullfile(models_root, 'profiles'));

res_dir = fullfile(models_root, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end

fprintf('=== krBMS MATLAB & Simulink Estimation Experiments ===\n');
params = krbms_p42a_params();

% 1. Verify Analytical Jacobians vs Central Finite Differences
jac = krbms_verify_jacobians(params);
fprintf('Jacobian Max Error | 1RC F: %.3e, H: %.3e | 2RC F: %.3e, H: %.3e\n', ...
    jac.max_err_f_1rc, jac.max_err_h_1rc, jac.max_err_f_2rc, jac.max_err_h_2rc);
T_jac = array2table(jac.table, 'VariableNames', {'SOC','Err_F_1RC','Err_H_1RC','Err_F_2RC','Err_H_2RC'});
writetable(T_jac, fullfile(res_dir, 'ekf_jacobian_verification.csv'));

% 2. Generate all 18 deterministic synthetic verification profiles
exps = krbms_generate_profiles(params);

% 3. Run CC, 1RC EKF, 2RC EKF, and SOH across all 18 profiles
n_exp = numel(exps);
results = struct([]);
metric_rows = cell(n_exp, 14);
soh_rows = cell(n_exp, 7);

for idx = 1:n_exp
    e = exps(idx);
    t0 = tic;
    cc   = krbms_coulomb_count(e.t_s, e.i_meas_a, e.valid_mask, e.soc0_est, params.pack.q_nom_ah, params.pack.eta_chg);
    ekf1 = krbms_ekf_1rc(e.t_s, e.i_meas_a, e.v_meas_v, e.valid_mask, e.soc0_est, params);
    dt1_ms = toc(t0) * 1000.0;

    t1 = tic;
    ekf2 = krbms_ekf_2rc(e.t_s, e.i_meas_a, e.v_meas_v, e.valid_mask, e.soc0_est, params);
    dt2_ms = toc(t1) * 1000.0;

    % Compute cumulative charge (Ah) from valid current samples via cumtrapz on valid segments
    q_cum = zeros(size(e.t_s));
    for k = 2:numel(e.t_s)
        dt = e.t_s(k) - e.t_s(k - 1);
        if e.valid_mask(k) && e.valid_mask(k - 1) && isfinite(e.i_meas_a(k)) && isfinite(e.i_meas_a(k - 1)) && (dt > 0) && (dt <= 1.0)
            q_cum(k) = q_cum(k - 1) + 0.5 * (e.i_meas_a(k - 1) + e.i_meas_a(k)) * dt / 3600.0;
        else
            q_cum(k) = q_cum(k - 1);
        end
    end
    soh = krbms_soh_eval(e.t_s, e.i_meas_a, e.v_meas_v, e.temp_c, ekf1.soc, q_cum, params, true);

    results(idx).cc   = cc;
    results(idx).ekf1 = ekf1;
    results(idx).ekf2 = ekf2;
    results(idx).soh  = soh;

    err_cc   = (cc.soc - e.soc_true) * 100.0;
    err_1rc  = (ekf1.soc - e.soc_true) * 100.0;
    err_2rc  = (ekf2.soc - e.soc_true) * 100.0;

    % Tail steady-state bias (last 20% of run)
    tail = max(1, floor(0.8 * numel(err_1rc))):numel(err_1rc);
    % Convergence time to stay within +-2.0% SOC error (for Exp 9 or any init error)
    outside = find(abs(err_1rc) > 2.0, 1, 'last');
    conv1_s = 0.0;
    if ~isempty(outside) && (outside < numel(e.t_s)), conv1_s = e.t_s(outside + 1);
    elseif ~isempty(outside), conv1_s = NaN; end

    metric_rows(idx, :) = { ...
        e.id, e.name, numel(e.t_s), ...
        mean(abs(err_cc)),  sqrt(mean(err_cc.^2)),  max(abs(err_cc)), ...
        mean(abs(err_1rc)), sqrt(mean(err_1rc.^2)), max(abs(err_1rc)), ...
        mean(abs(err_2rc)), sqrt(mean(err_2rc.^2)), max(abs(err_2rc)), ...
        sqrt(mean((e.v_true_v - ekf1.v_pred).^2)), sqrt(mean((e.v_true_v - ekf2.v_pred).^2)) ...
    };
    results(idx).conv1_s = conv1_s;
    results(idx).bias1_pct = mean(err_1rc(tail));
    results(idx).bias2_pct = mean(err_2rc(tail));
    results(idx).runtime1_ms = dt1_ms;
    results(idx).runtime2_ms = dt2_ms;

    soh_rows(idx, :) = { e.id, e.name, soh.cap_valid, soh.soh_cap_pct, soh.res_valid, soh.r0_est_mohm, soh.soh_res_pct };

    fprintf('EXP %02d %-30s | RMSE: CC=%5.2f%% 1RC=%5.2f%% 2RC=%5.2f%% | Max1RC=%5.2f%% | Div1=%d | SOHc=%d(%5.1f%%) SOHr=%d(%5.1f mO)\n', ...
        e.id, e.name, sqrt(mean(err_cc.^2)), sqrt(mean(err_1rc.^2)), sqrt(mean(err_2rc.^2)), ...
        max(abs(err_1rc)), sum(ekf1.diverged), soh.cap_valid, soh.soh_cap_pct, soh.res_valid, soh.r0_est_mohm);
end

T_metrics = cell2table(metric_rows, 'VariableNames', { ...
    'ExpID','Name','Steps','CC_MAE_pct','CC_RMSE_pct','CC_Max_pct', ...
    'EKF1_MAE_pct','EKF1_RMSE_pct','EKF1_Max_pct', ...
    'EKF2_MAE_pct','EKF2_RMSE_pct','EKF2_Max_pct', ...
    'EKF1_V_RMSE_V','EKF2_V_RMSE_V'});
writetable(T_metrics, fullfile(res_dir, 'soc_estimation_metrics.csv'));

T_soh = cell2table(soh_rows, 'VariableNames', {'ExpID','Name','CapValid','SOH_Cap_pct','ResValid','R0_Est_mOhm','SOH_Res_pct'});
writetable(T_soh, fullfile(res_dir, 'soh_estimation_summary.csv'));

% 4. Generate & execute all 6 Native Simulink .slx models
slx_summary = krbms_build_simulink_models(params, exps(4), exps(3));

% 5. Single-precision MATLAB 1RC reference + Golden C fixture export
res_f32_exp4 = krbms_ekf_1rc_single(exps(4).t_s, exps(4).i_meas_a, exps(4).v_meas_v, exps(4).valid_mask, exps(4).soc0_est, params);
parity_stats = krbms_export_golden_vectors(params, exps(4), results(4).ekf1, res_f32_exp4);
fprintf('Parity (MATLAB f64 vs f32) | Exp4 max dSOC=%.4f%% dV=%.2f mV | GV max dSOC=%.5f%% dV=%.2f mV\n', ...
    parity_stats.exp4_max_soc_diff_pct, parity_stats.exp4_max_vp_diff_mv, ...
    parity_stats.gv_max_soc_diff_pct, parity_stats.gv_max_vp_diff_mv);

% 6. Generate representative PNG plots directly from executed runs
plot_files = krbms_generate_plots(params, exps, results);
fprintf('Generated %d PNG plots under %s\n', numel(plot_files), fullfile(res_dir, 'plots'));
fprintf('ESTIMATION_EXPERIMENTS_COMPLETE\n');
