% SPDX-License-Identifier: Apache-2.0
% Copyright 2026 Türkay Kurtaran
function res = krbms_ekf_1rc_single(t_s, i_meas_a, v_meas_v, valid_mask, soc0, params)
%KRBMS_EKF_1RC_SINGLE MATLAB single-precision (float32) 1-RC EKF reference for parity audit.

N = numel(t_s);
Q_ah = single(params.pack.q_nom_ah);
R0   = single(params.pack.rc1.r0_ohm);
R1   = single(params.pack.rc1.r1_ohm);
tau1 = single(params.pack.rc1.r1_ohm * params.pack.rc1.c1_f);
bp   = single(params.ocv.soc_bp);
pv   = single(params.ocv.pack_v);

x1 = single(min(max(soc0, 0.0), 1.0));
x2 = single(0.0);
P  = single(diag(params.ekf.p0_diag_1rc));
Qd = single(diag(params.ekf.q_diag_1rc));
Rm = single(params.ekf.r_meas_v2);

res.soc    = zeros(N, 1, 'single');
res.v_rc1  = zeros(N, 1, 'single');
res.v_pred = zeros(N, 1, 'single');
res.innov  = zeros(N, 1, 'single');
res.p_soc  = zeros(N, 1, 'single');
res.k_soc  = zeros(N, 1, 'single');

res.soc(1) = x1;
res.p_soc(1) = P(1, 1);
[ocv0, ~] = eval_ocv_single(x1, bp, pv);
res.v_pred(1) = ocv0 - x2 - R0 * single(i_meas_a(1));

for k = 2:N
    if ~valid_mask(k)
        res.soc(k) = x1; res.v_rc1(k) = x2; res.v_pred(k) = res.v_pred(k-1); res.p_soc(k) = P(1,1);
        continue;
    end
    dt = single(t_s(k) - t_s(k - 1));
    ik = single(i_meas_a(k));
    vk = single(v_meas_v(k));

    a1 = exp(-dt / tau1);
    dsoc = -(ik * dt) / (single(3600.0) * Q_ah);
    x1p = min(max(x1 + dsoc, single(0.0)), single(1.0));
    x2p = a1 * x2 + R1 * (single(1.0) - a1) * ik;

    F = [single(1.0), single(0.0); single(0.0), a1];
    Pp = F * P * F' + Qd * max(dt / single(0.1), single(1.0));
    Pp = single(0.5) * (Pp + Pp');

    [ocvk, docv] = eval_ocv_single(x1p, bp, pv);
    vp = ocvk - x2p - R0 * ik;
    innov = vk - vp;
    H = [docv, single(-1.0)];
    S = H * Pp * H' + Rm;
    K = (Pp * H') / S;

    I_KH = eye(2, 'single') - K * H;
    P = I_KH * Pp * I_KH' + (K * Rm) * K';
    P = single(0.5) * (P + P');

    x1 = min(max(x1p + K(1) * innov, single(0.0)), single(1.0));
    x2 = x2p + K(2) * innov;

    res.soc(k)    = x1;
    res.v_rc1(k)  = x2;
    res.v_pred(k) = vp;
    res.innov(k)  = innov;
    res.p_soc(k)  = P(1, 1);
    res.k_soc(k)  = K(1);
end
end

function [v, dv] = eval_ocv_single(s, bp, pv)
sc = min(max(s, bp(1)), bp(end));
idx = find(bp(1:end-1) <= sc, 1, 'last');
if isempty(idx), idx = 1; end
slope = (pv(idx+1) - pv(idx)) / (bp(idx+1) - bp(idx));
v = pv(idx) + slope * (sc - bp(idx));
dv = slope;
end
