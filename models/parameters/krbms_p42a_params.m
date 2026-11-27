% SPDX-License-Identifier: Apache-2.0
% Copyright 2026 Türkay Kurtaran
function p = krbms_p42a_params()
%KRBMS_P42A_PARAMS Complete cell, 130s4p pack-equivalent, and independent plant parameters.
%
% Provenance classifications:
%   - MFR_SPEC  : Directly from Molicel INR-21700-P42A v1.7 manufacturer specifications
%   - DERIVED   : Exact 130s4p electrical topology scaling (Ns=130, Np=4)
%   - SYNTH_LIT : Literature-anchored synthetic parameters for SW/SIL verification
%                 (Zero physical lab HPPC/OCV test curves supplied)

p.provenance = 'SYNTHETIC_AND_MFR_ANCHORED_NO_LAB_CURVES';

% --- 1. Topology & Manufacturer Cell Baseline (MFR_SPEC) ---
p.cell.model_name       = 'Molicel INR-21700-P42A';
p.cell.Ns               = 130;      % Series cell groups (130s4p reference)
p.cell.Np               = 4;        % Parallel cells per group (130s4p reference)
p.cell.q_nom_ah         = 4.2;      % Ah, Typical capacity (MFR_SPEC)
p.cell.q_min_ah         = 4.0;      % Ah, Minimum capacity (MFR_SPEC)
p.cell.v_nom_v          = 3.6;      % V, Nominal voltage (MFR_SPEC)
p.cell.v_max_v          = 4.2;      % V, Max charge voltage (MFR_SPEC)
p.cell.v_min_v          = 2.5;      % V, Discharge cut-off (MFR_SPEC)
p.cell.r_ac_1khz_ohm    = 0.010;    % Ohm, 10 mOhm AC 1 kHz typ (MFR_SPEC)
p.cell.r_dc_1s_ohm      = 0.016;    % Ohm, 16 mOhm DC 10A/1s typ (MFR_SPEC)

% --- 2. Synthetic/Literature-Anchored Cell ECM Branches (25 C, SOC~50%) ---
% Total 1s DCIR approx R0 + R1*(1-exp(-1/tau1)) ~= 16 mOhm (synthetic reference simulation set)
p.cell.rint.r0_ohm      = 0.0155;   % Ohm, effective Rint lumped resistance

p.cell.rc1.r0_ohm       = 0.0120;   % Ohm, instantaneous ohmic resistance (SYNTH_LIT)
p.cell.rc1.r1_ohm       = 0.0085;   % Ohm, polarization branch resistance (SYNTH_LIT)
p.cell.rc1.c1_f         = 1400.0;   % F, tau1 = 11.9 s (SYNTH_LIT)

p.cell.rc2.r0_ohm       = 0.0120;   % Ohm, instantaneous ohmic resistance (SYNTH_LIT)
p.cell.rc2.r1_ohm       = 0.0045;   % Ohm, fast charge-transfer R1 (SYNTH_LIT)
p.cell.rc2.c1_f         = 450.0;    % F, fast tau1 = 2.025 s (SYNTH_LIT)
p.cell.rc2.r2_ohm       = 0.0065;   % Ohm, slow diffusion R2 (SYNTH_LIT)
p.cell.rc2.c2_f         = 7500.0;   % F, slow tau2 = 48.75 s (SYNTH_LIT)

% --- 3. Identical-Cell 130s4p Pack Scaling (DERIVED: Ns=130, Np=4) ---
scale_r = p.cell.Ns / p.cell.Np;    % 32.5
scale_c = p.cell.Np / p.cell.Ns;    % 4/130 ~= 0.03076923

p.pack.Ns               = p.cell.Ns;
p.pack.Np               = p.cell.Np;
p.pack.q_nom_ah         = p.cell.Np * p.cell.q_nom_ah;          % 16.8 Ah
p.pack.q_min_ah         = p.cell.Np * p.cell.q_min_ah;          % 16.0 Ah
p.pack.v_nom_v          = p.cell.Ns * p.cell.v_nom_v;           % 468.0 V
p.pack.v_max_v          = p.cell.Ns * p.cell.v_max_v;           % 546.0 V
p.pack.v_min_v          = p.cell.Ns * p.cell.v_min_v;           % 325.0 V
p.pack.eta_chg          = 1.0;      % Explicitly 1.0 (no unverified Peukert/Coulombic loss claimed)

p.pack.rint.r0_ohm      = scale_r * p.cell.rint.r0_ohm;         % 0.50375 Ohm

p.pack.rc1.r0_ohm       = scale_r * p.cell.rc1.r0_ohm;          % 0.39000 Ohm
p.pack.rc1.r1_ohm       = scale_r * p.cell.rc1.r1_ohm;          % 0.27625 Ohm
p.pack.rc1.c1_f         = scale_c * p.cell.rc1.c1_f;            % 43.0769 F (tau1 = 11.9 s)

p.pack.rc2.r0_ohm       = scale_r * p.cell.rc2.r0_ohm;          % 0.39000 Ohm
p.pack.rc2.r1_ohm       = scale_r * p.cell.rc2.r1_ohm;          % 0.14625 Ohm
p.pack.rc2.c1_f         = scale_c * p.cell.rc2.c1_f;            % 13.8462 F (tau1 = 2.025 s)
p.pack.rc2.r2_ohm       = scale_r * p.cell.rc2.r2_ohm;          % 0.21125 Ohm
p.pack.rc2.c2_f         = scale_c * p.cell.rc2.c2_f;            % 230.7692 F (tau2 = 48.75 s)

% --- 4. Strictly Monotonic 21-Point Synthetic/Literature-Anchored P42A OCV-SOC Table ---
% Anchored to Molicel P42A datasheet boundaries (2.50 V .. 4.20 V, 3.6 V nominal near 40-50%)
% and NMC811/SiOx equilibrium curve shape (SYNTH_LIT, 5% SOC grid).
p.ocv.soc_bp = (0.00 : 0.05 : 1.00);
p.ocv.cell_v = [ ...
    2.500, 3.120, 3.310, 3.385, 3.445, ...
    3.505, 3.560, 3.605, 3.645, 3.685, ...
    3.725, 3.775, 3.835, 3.900, 3.965, ...
    4.025, 4.075, 4.115, 4.148, 4.176, 4.200 ...
];
p.ocv.pack_v = p.cell.Ns * p.ocv.cell_v;
p.ocv.ref_temp_c = 25.0;
p.ocv.d_ocv_dT_cell_v_per_k = -0.00025; % Synthetic small entropic term (SYNTH_LIT)

% --- 5. Independent Reference Plant (3-RC + Temp + Hysteresis + Noise -> Avoids Inverse Crime) ---
p.plant.rng_seed        = 20260601;
p.plant.q_pack_ah       = p.pack.q_nom_ah;
p.plant.r0_cell_ohm     = 0.0124;   % Slight structural difference vs estimator 0.0120
p.plant.r1_cell_ohm     = 0.0046;   p.plant.c1_cell_f = 420.0;   % tau1 = 1.93 s
p.plant.r2_cell_ohm     = 0.0058;   p.plant.c2_cell_f = 5500.0;  % tau2 = 31.9 s
p.plant.r3_cell_ohm     = 0.0032;   p.plant.c3_cell_f = 45000.0; % tau3 = 144 s (diffusion tail)
p.plant.arrhenius_k     = 2600.0;   % K, Ea/R Arrhenius factor for resistance vs temperature
p.plant.hyst_max_cell_v = 0.006;    % +/-6 mV charge/discharge hysteresis blend
p.plant.i_noise_std_a   = 0.15;     % A std noise on pack current
p.plant.v_noise_std_v   = 0.25;     % V std noise on summed pack voltage (~1.9 mV/cell * sqrt(130)/approx)

% --- 6. Reference EKF Tuning Parameters ---
p.ekf.p0_diag_1rc       = [0.02, 4.0];
p.ekf.q_diag_1rc        = [1.0e-7, 0.02];
p.ekf.p0_diag_2rc       = [0.02, 4.0, 4.0];
p.ekf.q_diag_2rc        = [1.0e-7, 0.015, 0.015];
p.ekf.r_meas_v2         = 1.25;     % (1.12 V)^2 pack voltage measurement covariance
p.ekf.s_min_v2          = 1.0e-4;   % Innovation variance floor
p.ekf.max_innov_v       = 25.0;     % Divergence / outlier threshold (pack V, ~192 mV/cell)
p.ekf.p_max_soc         = 0.5;
p.ekf.p_min_soc         = 1.0e-9;
p.ekf.p_max_vrc         = 250.0;
end
