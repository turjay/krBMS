% SPDX-License-Identifier: Apache-2.0
% Copyright 2026 Türkay Kurtaran
%BATTERY_CONTROL_EXPERIMENTS
% Runs:
%   1) Complete 1RC vs 2RC vs CC 18-experiment review (SOC/V errors, convergence, runtime)
%   2) Reference simulation DCL/CCL piecewise-linear derating & rate-limit sweep
%   3) Reference simulation passive balancing convergence on 130s4p with measurement hysteresis/noise
% Control curves belong to the reference simulation parameter set (target HW commissioning required).

clear; close all; clc;
models_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(models_root, 'parameters'));
addpath(fullfile(models_root, 'matlab'));
addpath(fullfile(models_root, 'profiles'));

res_dir = fullfile(models_root, 'results');
plot_dir = fullfile(res_dir, 'plots');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end
if ~exist(plot_dir, 'dir'), mkdir(plot_dir); end

fprintf('=== krBMS Estimator Review & Battery Control Experiments (Reference Sim) ===\n');
params = krbms_p42a_params();
exps = krbms_generate_profiles(params);

%% 1. Complete 18-Experiment Estimator Comparison Review (CC vs 1RC vs 2RC)
n_exp = numel(exps);
cmp_rows = cell(n_exp, 16);
for idx = 1:n_exp
    e = exps(idx);
    t1 = tic;
    ekf1 = krbms_ekf_1rc(e.t_s, e.i_meas_a, e.v_meas_v, e.valid_mask, e.soc0_est, params);
    ms1 = toc(t1) * 1000.0;

    t2 = tic;
    ekf2 = krbms_ekf_2rc(e.t_s, e.i_meas_a, e.v_meas_v, e.valid_mask, e.soc0_est, params);
    ms2 = toc(t2) * 1000.0;

    cc = krbms_coulomb_count(e.t_s, e.i_meas_a, e.valid_mask, e.soc0_est, params.pack.q_nom_ah, params.pack.eta_chg);

    ecc  = (cc.soc - e.soc_true) * 100.0;
    e1   = (ekf1.soc - e.soc_true) * 100.0;
    e2   = (ekf2.soc - e.soc_true) * 100.0;
    vrmse1 = sqrt(mean((e.v_true_v - ekf1.v_pred).^2));
    vrmse2 = sqrt(mean((e.v_true_v - ekf2.v_pred).^2));

    % Convergence time to stay within +-3.0% (or NaN if diverges/bias exceeds)
    o1 = find(abs(e1) > 3.0, 1, 'last');
    o2 = find(abs(e2) > 3.0, 1, 'last');
    c1_s = 0.0; if ~isempty(o1), if o1 < numel(e.t_s), c1_s = e.t_s(o1+1); else, c1_s = e.t_s(end); end, end
    c2_s = 0.0; if ~isempty(o2), if o2 < numel(e.t_s), c2_s = e.t_s(o2+1); else, c2_s = e.t_s(end); end, end

    cmp_rows(idx, :) = { ...
        e.id, e.name, numel(e.t_s), ...
        sqrt(mean(ecc.^2)), sqrt(mean(e1.^2)), sqrt(mean(e2.^2)), ...
        max(abs(e1)), max(abs(e2)), ...
        vrmse1, vrmse2, ...
        c1_s, c2_s, ...
        1000.0 * ms1 / numel(e.t_s), 1000.0 * ms2 / numel(e.t_s), ... % us/step MATLAB host
        sum(ekf1.diverged), sum(ekf2.diverged) ...
    };
end
T_cmp = cell2table(cmp_rows, 'VariableNames', { ...
    'ExpID','Name','Steps', ...
    'CC_SOC_RMSE_pct','EKF1_SOC_RMSE_pct','EKF2_SOC_RMSE_pct', ...
    'EKF1_Max_pct','EKF2_Max_pct', ...
    'EKF1_V_RMSE_V','EKF2_V_RMSE_V', ...
    'EKF1_Settle3pct_s','EKF2_Settle3pct_s', ...
    'EKF1_us_per_step','EKF2_us_per_step', ...
    'EKF1_DivCnt','EKF2_DivCnt'});
writetable(T_cmp, fullfile(res_dir, 'estimator_comparison_summary.csv'));
fprintf('18-Exp Estimator Summary | Mean RMSE: 1RC=%.2f%% 2RC=%.2f%% | Mean V_RMSE: 1RC=%.2f V 2RC=%.2f V | Host us/step: 1RC=%.1f 2RC=%.1f\n', ...
    mean(T_cmp.EKF1_SOC_RMSE_pct), mean(T_cmp.EKF2_SOC_RMSE_pct), ...
    mean(T_cmp.EKF1_V_RMSE_V), mean(T_cmp.EKF2_V_RMSE_V), ...
    mean(T_cmp.EKF1_us_per_step), mean(T_cmp.EKF2_us_per_step));

%% 2. Reference Simulation DCL / CCL Piecewise-Linear Derating Curves & Rate-Limit Response
% Reference simulation limits (hardware commissioning required before vehicle use)
hw_max_dcl_a = 120.0; % SYNTHETIC conservative test envelope
hw_max_ccl_a = 40.0;  % SYNTHETIC conservative test envelope
dcl_v_bp  = [2700, 2900, 3100, 4200]; dcl_v_lim = [0, 40, 120, 120];
dcl_t_bp  = [-200, -100, 0, 450, 550, 600]; dcl_t_lim = [0, 30, 120, 120, 40, 0]; % ddegC
ccl_v_bp  = [2700, 4050, 4180, 4250]; ccl_v_lim = [40, 40, 10, 0];
ccl_t_bp  = [-50, 0, 50, 150, 400, 450, 500]; ccl_t_lim = [0, 0, 15, 40, 40, 15, 0];

T_sweep = (-25:2.5:65)'; % degC
dcl_vs_T = interp1(dcl_t_bp/10, dcl_t_lim, max(min(T_sweep, 60), -20));
ccl_vs_T = interp1(ccl_t_bp/10, ccl_t_lim, max(min(T_sweep, 50), -5));

V_sweep = (2500:25:4250)'; % mV
dcl_vs_V = interp1(dcl_v_bp, dcl_v_lim, min(max(V_sweep, 2700), 4200));
ccl_vs_V = interp1(ccl_v_bp, ccl_v_lim, min(max(V_sweep, 2700), 4250));

% Transient thermal surge test: rapid heat to 58 C (instant restriction), cool back (15 A/s relax)
dt_ctrl = 0.1; % 100 ms Task_AppEst
t_ctrl = (0:dt_ctrl:30)';
T_traj = 25 + 34 * (t_ctrl >= 3 & t_ctrl <= 12); % step overheat -> return to 25 C
raw_dcl = interp1(dcl_t_bp/10, dcl_t_lim, max(min(T_traj, 60), -20));
rl_dcl = zeros(size(raw_dcl));
rl_dcl(1) = raw_dcl(1);
max_relax_step = 15.0 * dt_ctrl; % 1.5 A per 100 ms tick on relaxation; ZERO rate limit on restriction!
for k = 2:numel(t_ctrl)
    if raw_dcl(k) < rl_dcl(k-1)
        rl_dcl(k) = raw_dcl(k); % Instant restriction!
    else
        rl_dcl(k) = min(raw_dcl(k), rl_dcl(k-1) + max_relax_step);
    end
end
T_oplim = table(t_ctrl, T_traj, raw_dcl, rl_dcl, 'VariableNames', {'t_s','T_max_C','DCL_raw_A','DCL_ratelimited_A'});
writetable(T_oplim, fullfile(res_dir, 'operating_limits_sweep.csv'));

%% 3. Reference Simulation Passive Balancing Convergence (130s4p Imbalanced Pack @ Rest)
% Note: Bleed current is a synthetic simulation assumption (~50 mA equiv) — hardware resistor sizing commissioning required
rng(42);
N_sg = 130;
dt_b = 1.0; % 1 s synthetic evolution step
t_bal = (0:dt_b:600)'; % 10 min synthetic convergence trace
v_cells = 3800 + 25 * exp(-((1:N_sg)' - 65).^2 / (2*20^2)); % 3800..3825 mV bell imbalance
v_cells(12) = 3845.0; % High outlier
start_delta = 10.0; stop_delta = 5.0; max_conc = 16;
bleed_mv_per_s = 0.08; % SYNTHETIC bleed droop rate for control validation only

max_spread = zeros(size(t_bal));
active_cnt = zeros(size(t_bal));
active_state = false(N_sg, 1);
for k = 1:numel(t_bal)
    v_meas = v_cells + 0.8 * randn(N_sg, 1); % +-0.8 mV ADBMS6830B synthetic noise
    v_min = min(v_meas);
    delta = v_meas - v_min;
    max_spread(k) = max(v_meas) - v_min;

    % Hysteresis selection + concurrency cap
    want = active_state;
    want(delta >= start_delta) = true;
    want(delta <= stop_delta) = false;
    cand = find(want);
    if numel(cand) > max_conc
        [~, ord] = sort(delta(cand), 'descend');
        keep = cand(ord(1:max_conc));
        want(:) = false;
        want(keep) = true;
    end
    active_state = want;
    active_cnt(k) = sum(active_state);
    v_cells(active_state) = v_cells(active_state) - bleed_mv_per_s * dt_b;
end
T_bal = table(t_bal, max_spread, active_cnt, 'VariableNames', {'t_s','MaxSpread_mV','ActiveChannels'});
writetable(T_bal, fullfile(res_dir, 'passive_balancing_convergence.csv'));
fprintf('Ref Sim Bal Convergence | Init Spread=%.2f mV -> Final Spread=%.2f mV\n', max_spread(1), max_spread(end));

%% 4. Export Representative Operating Limits & Balancing Plots (PNG)
f16 = figure('Visible','off','Position',[100 100 1000 620]);
subplot(2,2,1);
plot(V_sweep, dcl_vs_V, 'b-', 'LineWidth', 1.8); hold on;
plot(V_sweep, ccl_vs_V, 'r--', 'LineWidth', 1.8); grid on;
xlabel('Worst-Case Cell Voltage [mV]'); ylabel('Limit [A]');
title('Voltage Derating (Ref Sim)'); legend('DCL (Disch)','CCL (Chg)','Location','best');

subplot(2,2,2);
plot(T_sweep, dcl_vs_T, 'b-', 'LineWidth', 1.8); hold on;
plot(T_sweep, ccl_vs_T, 'r--', 'LineWidth', 1.8); grid on;
xlabel('Worst-Case Cell Temp [degC]'); ylabel('Limit [A]');
title('Thermal Derating (Ref Sim)'); legend('DCL','CCL','Location','best');

subplot(2,1,2);
plot(t_ctrl, raw_dcl, 'k--', 'LineWidth', 1.4); hold on;
plot(t_ctrl, rl_dcl, 'b-', 'LineWidth', 2.0); grid on;
xlabel('Time [s]'); ylabel('DCL Recommendation [A]');
title('Instant Restriction vs Rate-Limited Relaxation (15 A/s, Reference Sim)');
legend('Instant Target','Applied Output (Instant Down / Bounded Up)','Location','best');
print(f16, fullfile(plot_dir, '08_dcl_ccl_derating.png'), '-dpng', '-r150');
close(f16);

f17 = figure('Visible','off','Position',[100 100 960 540]);
subplot(2,1,1);
plot(t_bal, max_spread, 'b-', 'LineWidth', 1.8); hold on;
yline(start_delta, 'r--', 'Start = 10 mV'); yline(stop_delta, 'g--', 'Stop = 5 mV'); grid on;
ylabel('Cell Spread [mV]');
title('Passive Balancing Convergence (130s4p, Max 16 Ch, Reference Sim)');
subplot(2,1,2);
stairs(t_bal, active_cnt, 'm-', 'LineWidth', 1.6); grid on;
xlabel('Time [s]'); ylabel('Active Channels');
ylim([0 max_conc+2]);
print(f17, fullfile(plot_dir, '09_passive_balancing_convergence.png'), '-dpng', '-r150');
close(f17);

fprintf('CONTROL_EXPERIMENTS_COMPLETE\n');
