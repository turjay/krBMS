% SPDX-License-Identifier: Apache-2.0
% Copyright 2026 Türkay Kurtaran
function exps = krbms_generate_profiles(params)
%KRBMS_GENERATE_PROFILES Build all 18 deterministic reference simulation verification profiles.
% Notice: All profiles represent a synthetic reference simulation test suite.

dt_sim = 0.1; % 100 ms estimator step grid (aligned with Task_AppEst)
exps = struct([]);

% Helper to add an experiment descriptor cleanly
function add_exp(id, name, t_s, i_a, temp_c, plant_cfg, soc0_est, inject_nan_idx, irreg_mask, valid_mask)
    if nargin < 8, inject_nan_idx = []; end
    if nargin < 9, irreg_mask = true(size(t_s)); end
    if nargin < 10, valid_mask = true(size(t_s)); end

    pl = krbms_sim_plant(t_s, i_a, temp_c, params, plant_cfg);
    % Apply irregular/dropped sample transformations if specified
    t_sub = t_s(irreg_mask);
    i_sub = pl.i_meas_a(irreg_mask);
    v_sub = pl.v_meas_v(irreg_mask);
    s_sub = pl.soc_true(irreg_mask);
    vt_sub = pl.v_true_v(irreg_mask);
    T_sub = temp_c(irreg_mask);
    val_sub = valid_mask(irreg_mask);
    if ~isempty(inject_nan_idx)
        for jj = 1:numel(inject_nan_idx)
            idx = inject_nan_idx(jj);
            if idx <= numel(i_sub)
                v_sub(idx) = NaN;
            end
        end
    end
    idx_out = numel(exps) + 1;
    exps(idx_out).id          = id;
    exps(idx_out).name        = name;
    exps(idx_out).provenance  = 'SYNTHETIC_FS_TEST_PROFILE';
    exps(idx_out).t_s         = t_sub;
    exps(idx_out).i_true_a    = pl.i_true_a(irreg_mask);
    exps(idx_out).i_meas_a    = i_sub;
    exps(idx_out).v_true_v    = vt_sub;
    exps(idx_out).v_meas_v    = v_sub;
    exps(idx_out).soc_true    = s_sub;
    exps(idx_out).temp_c      = T_sub;
    exps(idx_out).valid_mask  = val_sub;
    exps(idx_out).soc0_est    = soc0_est;
    exps(idx_out).plant       = pl;
    exps(idx_out).cfg         = plant_cfg;
end

% 1. Constant-current discharge (45 A, 600 s)
t = (0:dt_sim:600)';
add_exp(1, 'CC_Discharge', t, 45.0*ones(size(t)), 25.0*ones(size(t)), struct('soc0', 0.90, 'seed_offset', 1), 0.90);

% 2. Constant-current charge (-35 A, 600 s)
add_exp(2, 'CC_Charge', t, -35.0*ones(size(t)), 25.0*ones(size(t)), struct('soc0', 0.25, 'seed_offset', 2), 0.25);

% 3. Pulse-current HPPC-style (alternating +60 A / 0 A / -30 A, 400 s)
t = (0:dt_sim:400)';
ip = zeros(size(t));
ip(mod(floor(t/20), 4) == 0 & t >= 10) = 60.0;
ip(mod(floor(t/20), 4) == 2) = -30.0;
add_exp(3, 'Pulse_Current', t, ip, 25.0*ones(size(t)), struct('soc0', 0.75, 'seed_offset', 3), 0.75);

% 4. Dynamic endurance-like synthetic FS profile (900 s lap cycles + regen)
t = (0:dt_sim:900)';
ie = 32.0 + 28.0*sin(2*pi*t/18.0) + 18.0*sin(2*pi*t/5.3) - 22.0*(sin(2*pi*t/29.0) > 0.65);
ie(t < 5) = 0.0;
temp_dyn = 24.0 + 14.0*(t/900.0);
add_exp(4, 'Dynamic_Endurance_Synth', t, ie, temp_dyn, struct('soc0', 0.92, 'seed_offset', 4), 0.92);

% 5. Autocross-like synthetic FS profile (aggressive sprints, 120 s)
t = (0:dt_sim:120)';
ia = 55.0*sin(2*pi*t/12.0).^2 + 45.0*(sin(2*pi*t/7.5) > 0.4) - 35.0*(cos(2*pi*t/9.0) > 0.75);
ia(t < 3) = 0.0;
add_exp(5, 'Autocross_Synth', t, ia, 28.0 + 8.0*(t/120.0), struct('soc0', 0.85, 'seed_offset', 5), 0.85);

% 6. Acceleration-like peak burst (75 m ~ 4.5 s full power + regen decel, 60 s)
t = (0:dt_sim:60)';
iac = zeros(size(t));
iac(t >= 2 & t < 7) = 135.0;
iac(t >= 7 & t < 11) = -40.0;
iac(t >= 20 & t < 25) = 135.0;
add_exp(6, 'Acceleration_Synth', t, iac, 26.0*ones(size(t)), struct('soc0', 0.90, 'seed_offset', 6), 0.90);

% 7. CC-CV charging-like (16.8 A until V approaches ~544 V taper, 500 s)
t = (0:dt_sim:500)';
icv = -16.8 * exp(-max(t - 280.0, 0.0)/85.0);
add_exp(7, 'CC_CV_Charge_Synth', t, icv, 25.0*ones(size(t)), struct('soc0', 0.80, 'seed_offset', 7), 0.80);

% 8. Frequent current sign reversals (+/-80 A, 300 s)
t = (0:dt_sim:300)';
isr = 80.0 * sign(sin(2*pi*t/14.0));
add_exp(8, 'Current_Sign_Reversals', t, isr, 25.0*ones(size(t)), struct('soc0', 0.65, 'seed_offset', 8), 0.65);

% 9. Incorrect initial SOC (+20% initial error on dynamic endurance)
t = (0:dt_sim:600)';
i9 = 28.0 + 25.0*sin(2*pi*t/15.0) - 20.0*(cos(2*pi*t/23.0) > 0.7);
add_exp(9, 'Incorrect_Init_SOC_p20pct', t, i9, 25.0*ones(size(t)), struct('soc0', 0.65, 'seed_offset', 9), 0.85);

% 10. Current sensor offset bias (+1.8 A constant bias, 600 s)
add_exp(10, 'Current_Sensor_Bias', t, i9, 25.0*ones(size(t)), struct('soc0', 0.80, 'i_bias_a', 1.80, 'seed_offset', 10), 0.80);

% 11. Voltage measurement bias (+1.8 V pack voltage offset, 600 s)
add_exp(11, 'Voltage_Meas_Bias', t, i9, 25.0*ones(size(t)), struct('soc0', 0.80, 'v_bias_v', 1.80, 'seed_offset', 11), 0.80);

% 12. Model parameter mismatch (+25% resistance increase vs estimator)
add_exp(12, 'Param_Mismatch_R_p25pct', t, i9, 25.0*ones(size(t)), struct('soc0', 0.80, 'r_scale', 1.25, 'seed_offset', 12), 0.80);

% 13. Temperature-dependent parameter mismatch (5 C -> 50 C thermal swing)
temp13 = 5.0 + 45.0 * (t / 600.0);
add_exp(13, 'Temp_Dependent_Mismatch', t, i9, temp13, struct('soc0', 0.80, 'seed_offset', 13), 0.80);

% 14. Capacity degradation (Q = 82% of nominal, 600 s)
add_exp(14, 'Capacity_Degradation_82pct', t, i9, 25.0*ones(size(t)), struct('soc0', 0.85, 'q_scale', 0.82, 'seed_offset', 14), 0.85);

% 15. Resistance growth (R = 1.65x nominal on pulse + drive, 400 s)
t15 = (0:dt_sim:400)';
ip15 = zeros(size(t15));
ip15(mod(floor(t15/20), 4) == 0 & t15 >= 10) = 55.0;
ip15(mod(floor(t15/20), 4) == 2) = -25.0;
add_exp(15, 'Resistance_Growth_165pct', t15, ip15, 25.0*ones(size(t15)), struct('soc0', 0.70, 'r_scale', 1.65, 'seed_offset', 15), 0.70);

% 16. Missing measurements (30 s invalid window from t=150..180 s)
val16 = ~((t >= 150.0) & (t <= 180.0));
add_exp(16, 'Missing_Measurements_Window', t, i9, 25.0*ones(size(t)), struct('soc0', 0.80, 'seed_offset', 16), 0.80, [], true(size(t)), val16);

% 17. Irregular sample timing (keep every 2nd or 3rd sample unpredictably + small gaps)
irreg = true(size(t));
irreg(mod((1:numel(t))', 5) == 2) = false;
irreg((t >= 210.0) & (t < 211.2)) = false;
add_exp(17, 'Irregular_Sample_Timing', t, i9, 25.0*ones(size(t)), struct('soc0', 0.80, 'seed_offset', 17), 0.80, [], irreg, true(size(t)));

% 18. Estimator numerical failure injection (outlier spikes + NaN injection + recovery)
t18 = (0:dt_sim:200)';
i18 = 35.0 * ones(size(t18));
add_exp(18, 'Numerical_Failure_And_Recovery', t18, i18, 25.0*ones(size(t18)), struct('soc0', 0.75, 'seed_offset', 18), 0.75, [400, 401, 402, 403, 900]);
% Inject large outlier spike before NaN to test outlier rejection gate
exps(18).v_meas_v(300:303) = exps(18).v_meas_v(300:303) + 60.0;
end
