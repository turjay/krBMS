% SPDX-License-Identifier: Apache-2.0
% Copyright 2026 Türkay Kurtaran
function plot_files = krbms_generate_plots(params, exps, results)
%KRBMS_GENERATE_PLOTS Export representative PNG estimation & SOH figures from executed runs.

this_dir = fileparts(mfilename('fullpath'));
plots_dir = fullfile(fileparts(this_dir), 'results', 'plots');
if ~exist(plots_dir, 'dir'), mkdir(plots_dir); end

plot_files = {};
function save_fig(fig, stem)
    png_p = fullfile(plots_dir, [stem '.png']);
    print(fig, png_p, '-dpng', '-r150');
    close(fig);
    plot_files{end+1} = png_p; %#ok<AGROW>
end

prov_tag = 'Reference Simulation Parameters (130s4p)';

% 1. OCV vs SOC
f = figure('Visible', 'off', 'Position', [100 100 760 440]);
s_g = linspace(0, 1, 201);
v_p = krbms_ocv_lookup(s_g, params);
plot(s_g*100, v_p/130.0, 'b-', 'LineWidth', 2); grid on;
xlabel('SOC [%]'); ylabel('Cell OCV [V] (x130 for Pack V)');
title(['Molicel P42A OCV-SOC Curve - ' prov_tag]);
save_fig(f, '01_ocv_vs_soc');

% Exp 4 Dynamic Endurance
r4 = results(4); e4 = exps(4);

% 2. Reference vs estimated SOC (1RC & 2RC EKF, Exp 4)
f = figure('Visible', 'off', 'Position', [100 100 760 440]);
plot(e4.t_s, e4.soc_true*100, 'k-', 'LineWidth', 2); hold on;
plot(e4.t_s, r4.ekf1.soc*100, 'b--', 'LineWidth', 1.6);
plot(e4.t_s, r4.ekf2.soc*100, 'g-.', 'LineWidth', 1.4); grid on;
legend('Plant Reference SOC', '1RC EKF', '2RC EKF', 'Location', 'best');
xlabel('Time [s]'); ylabel('SOC [%]');
title(['Reference vs Estimated SOC (Exp 4) - ' prov_tag]);
save_fig(f, '02_ref_vs_est_soc');

% 3. Coulomb Counting vs 1RC EKF vs 2RC EKF (+20% Initial SOC Error, Exp 9)
r9 = results(9); e9 = exps(9);
f = figure('Visible', 'off', 'Position', [100 100 760 440]);
plot(e9.t_s, e9.soc_true*100, 'k-', 'LineWidth', 2); hold on;
plot(e9.t_s, r9.cc.soc*100, 'r:', 'LineWidth', 1.6);
plot(e9.t_s, r9.ekf1.soc*100, 'b--', 'LineWidth', 1.6);
plot(e9.t_s, r9.ekf2.soc*100, 'g-.', 'LineWidth', 1.5); grid on;
legend('True SOC (65%)', 'Coulomb Counting (85% init)', '1RC EKF', '2RC EKF', 'Location', 'best');
xlabel('Time [s]'); ylabel('SOC [%]');
title(['Estimator Comparison with +20% Initial SOC Error (Exp 9) - ' prov_tag]);
save_fig(f, '03_soc_estimator_comparison');

% 4. SOC estimation error (Exp 4)
f = figure('Visible', 'off', 'Position', [100 100 760 440]);
plot(e4.t_s, (r4.cc.soc - e4.soc_true)*100, 'r:', 'LineWidth', 1.3); hold on;
plot(e4.t_s, (r4.ekf1.soc - e4.soc_true)*100, 'b-', 'LineWidth', 1.5);
plot(e4.t_s, (r4.ekf2.soc - e4.soc_true)*100, 'g--', 'LineWidth', 1.3); grid on;
legend('CC Error', '1RC EKF Error', '2RC EKF Error', 'Location', 'best');
xlabel('Time [s]'); ylabel('SOC Error [%]');
title(['SOC Estimation Error vs Time (Exp 4) - ' prov_tag]);
save_fig(f, '04_soc_estimation_error');

% 5. Voltage prediction residual (Exp 4)
f = figure('Visible', 'off', 'Position', [100 100 760 440]);
plot(e4.t_s, e4.v_meas_v - r4.ekf1.v_pred, 'b-'); hold on;
plot(e4.t_s, e4.v_meas_v - r4.ekf2.v_pred, 'g--'); grid on;
legend('1RC Residual', '2RC Residual', 'Location', 'best');
xlabel('Time [s]'); ylabel('Voltage Error [V]');
title(['Pack Terminal Voltage Prediction Error (Exp 4) - ' prov_tag]);
save_fig(f, '05_voltage_prediction_error');

% 6. Capacity degradation SOH tracking (Exp 1 vs Exp 14)
soh_14 = results(14).soh; soh_1 = results(1).soh;
f = figure('Visible', 'off', 'Position', [100 100 760 440]);
bar([1, 2], [100.0, 82.0; soh_1.soh_cap_pct, soh_14.soh_cap_pct]'); grid on;
set(gca, 'XTickLabel', {'Healthy (100% Q)', 'Aged Exp 14 (82% Q)'});
ylabel('Capacity SOH [%]'); legend('True Plant SOH_{cap}', 'Estimated SOH_{cap}', 'Location', 'best');
title(['Capacity-Based SOH Estimation (Exps 1 & 14) - ' prov_tag]);
save_fig(f, '06_capacity_degradation');

% 7. Resistance growth SOH indicator (Exp 3 vs Exp 15)
soh_3 = results(3).soh; soh_15 = results(15).soh;
r0_nom_mohm = params.pack.rc1.r0_ohm * 1000.0;
r0_true_3   = median(exps(3).plant.r0_true_ohm) * 1000.0;
r0_true_15  = median(exps(15).plant.r0_true_ohm) * 1000.0;
f = figure('Visible', 'off', 'Position', [100 100 760 440]);
bar([1, 2], [r0_true_3, r0_true_15; soh_3.r0_est_mohm, soh_15.r0_est_mohm]'); grid on;
set(gca, 'XTickLabel', {'Nominal Pulse (Exp 3)', '1.65x Aged R (Exp 15)'});
ylabel('Pack R_0 [mOhm]'); legend('True Plant R_0', 'Estimated R_0 (|dI|>=30A)', 'Location', 'best');
title(['Ohmic Resistance Health Indicator (Exps 3 & 15, Nom=' num2str(r0_nom_mohm, '%.0f') ' mOhm) - ' prov_tag]);
save_fig(f, '07_resistance_growth');
end
