% SPDX-License-Identifier: Apache-2.0
% Copyright 2026 Türkay Kurtaran
function plant_out = krbms_sim_plant(t_s, i_true_a, temp_c, params, cfg)
%KRBMS_SIM_PLANT Independent 3-RC + Arrhenius + Hysteresis reference pack plant.
% Avoids inverse crime relative to 1-RC / 2-RC / Rint estimators.

if nargin < 5, cfg = struct(); end
if ~isfield(cfg, 'soc0'),       cfg.soc0 = 0.85; end
if ~isfield(cfg, 'q_scale'),    cfg.q_scale = 1.0; end
if ~isfield(cfg, 'r_scale'),    cfg.r_scale = 1.0; end
if ~isfield(cfg, 'i_bias_a'),   cfg.i_bias_a = 0.0; end
if ~isfield(cfg, 'v_bias_v'),   cfg.v_bias_v = 0.0; end
if ~isfield(cfg, 'seed_offset'), cfg.seed_offset = 0; end
if ~isfield(cfg, 'ideal_no_noise'), cfg.ideal_no_noise = false; end

rng(params.plant.rng_seed + cfg.seed_offset, 'twister');

N = numel(t_s);
q_ah = params.plant.q_pack_ah * cfg.q_scale;
Ns = params.pack.Ns;
Np = params.pack.Np;
scale_r = Ns / Np;

r0_nom = scale_r * params.plant.r0_cell_ohm * cfg.r_scale;
r1_nom = scale_r * params.plant.r1_cell_ohm * cfg.r_scale;
c1_nom = (Np / Ns) * params.plant.c1_cell_f;
r2_nom = scale_r * params.plant.r2_cell_ohm * cfg.r_scale;
c2_nom = (Np / Ns) * params.plant.c2_cell_f;
r3_nom = scale_r * params.plant.r3_cell_ohm * cfg.r_scale;
c3_nom = (Np / Ns) * params.plant.c3_cell_f;

soc = zeros(N, 1);
v1  = zeros(N, 1);
v2  = zeros(N, 1);
v3  = zeros(N, 1);
v_true = zeros(N, 1);
r0_arr = zeros(N, 1);

soc(1) = min(max(cfg.soc0, 0.0), 1.0);
hyst_state = 0.0;

for k = 1:N
    if k > 1
        dt = t_s(k) - t_s(k - 1);
        ik = i_true_a(k - 1);
        Tk = temp_c(k - 1) + 273.15;
        arrh = exp(params.plant.arrhenius_k * (1.0 / Tk - 1.0 / 298.15));
        soc_factor = 1.0 + 0.35 * exp(-8.0 * soc(k - 1));
        if cfg.ideal_no_noise
            arrh = 1.0;
            soc_factor = 1.0;
        end

        r0_k = r0_nom * arrh * soc_factor;
        r1_k = r1_nom * arrh * soc_factor;
        r2_k = r2_nom * arrh;
        r3_k = r3_nom * arrh;

        a1 = exp(-dt / (r1_k * c1_nom));
        a2 = exp(-dt / (r2_k * c2_nom));
        a3 = exp(-dt / (r3_k * c3_nom));

        soc(k) = min(max(soc(k - 1) - (ik * dt) / (3600.0 * q_ah), 0.0), 1.0);
        v1(k) = a1 * v1(k - 1) + r1_k * (1.0 - a1) * ik;
        v2(k) = a2 * v2(k - 1) + r2_k * (1.0 - a2) * ik;
        v3(k) = a3 * v3(k - 1) + r3_k * (1.0 - a3) * ik;

        hyst_tgt = -sign(ik) * Ns * params.plant.hyst_max_cell_v;
        if abs(ik) > 0.2
            ah = exp(-dt / 15.0);
            hyst_state = ah * hyst_state + (1.0 - ah) * hyst_tgt;
        end
    else
        r0_k = r0_nom;
    end

    [ocv_k, ~] = krbms_ocv_lookup(soc(k), params);
    if ~cfg.ideal_no_noise
        ocv_k = ocv_k + hyst_state + Ns * params.ocv.d_ocv_dT_cell_v_per_k * (temp_c(k) - params.ocv.ref_temp_c);
    end
    v_true(k) = ocv_k - v1(k) - v2(k) - v3(k) - r0_k * i_true_a(k);
    r0_arr(k) = r0_k;
end

if cfg.ideal_no_noise
    i_meas = i_true_a + cfg.i_bias_a;
    v_meas = v_true + cfg.v_bias_v;
else
    i_meas = i_true_a + cfg.i_bias_a + params.plant.i_noise_std_a * randn(N, 1);
    v_meas = v_true + cfg.v_bias_v + params.plant.v_noise_std_v * randn(N, 1);
end

plant_out.t_s      = t_s;
plant_out.i_true_a = i_true_a;
plant_out.i_meas_a = i_meas;
plant_out.v_true_v = v_true;
plant_out.v_meas_v = v_meas;
plant_out.temp_c   = temp_c;
plant_out.soc_true = soc;
plant_out.v1_v     = v1;
plant_out.v2_v     = v2;
plant_out.v3_v     = v3;
plant_out.r0_true_ohm = r0_arr;
end
