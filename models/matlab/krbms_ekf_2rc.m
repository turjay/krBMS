% SPDX-License-Identifier: Apache-2.0
% Copyright 2026 Türkay Kurtaran
function res = krbms_ekf_2rc(t_s, i_meas_a, v_meas_v, valid_mask, soc0, params, dt_max_s)
%KRBMS_EKF_2RC Float64 2-RC Pack-Equivalent Extended Kalman Filter with Joseph-form P.
% State vector: x = [SOC; V_RC1_V; V_RC2_V]

if nargin < 7
    dt_max_s = 1.0;
end

N = numel(t_s);
Q_ah = params.pack.q_nom_ah;
R0   = params.pack.rc2.r0_ohm;
R1   = params.pack.rc2.r1_ohm;
C1   = params.pack.rc2.c1_f;
R2   = params.pack.rc2.r2_ohm;
C2   = params.pack.rc2.c2_f;
tau1 = R1 * C1;
tau2 = R2 * C2;

x = [min(max(soc0, 0.0), 1.0); 0.0; 0.0];
P = diag(params.ekf.p0_diag_2rc);
Qd = diag(params.ekf.q_diag_2rc);
Rm = params.ekf.r_meas_v2;

res.soc       = zeros(N, 1);
res.v_rc1     = zeros(N, 1);
res.v_rc2     = zeros(N, 1);
res.v_pred    = zeros(N, 1);
res.innov     = zeros(N, 1);
res.p_soc     = zeros(N, 1);
res.p_vrc1    = zeros(N, 1);
res.p_vrc2    = zeros(N, 1);
res.k_soc     = zeros(N, 1);
res.diverged  = false(N, 1);
res.valid     = false(N, 1);

[ocv0, ~] = krbms_ocv_lookup(x(1), params);
res.soc(1)    = x(1);
res.v_rc1(1)  = x(2);
res.v_rc2(1)  = x(3);
res.v_pred(1) = ocv0 - x(2) - x(3) - R0 * i_meas_a(1);
res.p_soc(1)  = P(1, 1);
res.p_vrc1(1) = P(2, 2);
res.p_vrc2(1) = P(3, 3);
res.valid(1)  = valid_mask(1);

last_t = t_s(1);
consecutive_outliers = 0;

for k = 2:N
    dt = t_s(k) - last_t;
    if ~valid_mask(k) || ~isfinite(i_meas_a(k)) || ~isfinite(v_meas_v(k)) || ~isfinite(dt) || (dt <= 0.0)
        res.soc(k)    = x(1);
        res.v_rc1(k)  = x(2);
        res.v_rc2(k)  = x(3);
        res.v_pred(k) = res.v_pred(k - 1);
        res.p_soc(k)  = P(1, 1);
        res.p_vrc1(k) = P(2, 2);
        res.p_vrc2(k) = P(3, 3);
        res.valid(k)  = false;
        if isfinite(t_s(k)) && (t_s(k) > last_t)
            last_t = t_s(k);
        end
        continue;
    end
    last_t = t_s(k);
    dt_eff = min(dt, dt_max_s);

    a1 = exp(-dt_eff / tau1);
    a2 = exp(-dt_eff / tau2);
    dsoc = -(i_meas_a(k) * dt_eff * params.pack.eta_chg) / (3600.0 * Q_ah);
    x_pred = [min(max(x(1) + dsoc, 0.0), 1.0);
              a1 * x(2) + R1 * (1.0 - a1) * i_meas_a(k);
              a2 * x(3) + R2 * (1.0 - a2) * i_meas_a(k)];
    F = diag([1.0, a1, a2]);
    P_pred = F * P * F' + Qd * max(dt_eff / 0.1, 1.0);
    P_pred = 0.5 * (P_pred + P_pred');

    [ocv_k, d_ocv] = krbms_ocv_lookup(x_pred(1), params);
    v_pred = ocv_k - x_pred(2) - x_pred(3) - R0 * i_meas_a(k);
    H = [d_ocv, -1.0, -1.0];
    innov = v_meas_v(k) - v_pred;
    S = H * P_pred * H' + Rm;

    if ~isfinite(v_pred) || ~isfinite(S) || (S < params.ekf.s_min_v2) || any(~isfinite(P_pred(:)))
        x = [min(max(x_pred(1), 0.0), 1.0); 0.0; 0.0];
        P = diag(params.ekf.p0_diag_2rc);
        res.diverged(k) = true;
        res.valid(k)    = false;
    elseif abs(innov) > max(params.ekf.max_innov_v, 5.0 * sqrt(S))
        consecutive_outliers = consecutive_outliers + 1;
        x = x_pred;
        P = P_pred;
        res.diverged(k) = (consecutive_outliers >= 3);
        res.valid(k)    = ~res.diverged(k);
    else
        consecutive_outliers = 0;
        K = (P_pred * H') / S;
        I_KH = eye(3) - K * H;
        P_upd = I_KH * P_pred * I_KH' + (K * Rm) * K';
        P_upd = 0.5 * (P_upd + P_upd');
        ev = eig(P_upd);
        if any(~isfinite(P_upd(:))) || min(ev) <= 0.0 || (P_upd(1, 1) > params.ekf.p_max_soc)
            x = [min(max(x_pred(1), 0.0), 1.0); 0.0; 0.0];
            P = diag(params.ekf.p0_diag_2rc);
            res.diverged(k) = true;
            res.valid(k)    = false;
        else
            x = x_pred + K * innov;
            x(1) = min(max(x(1), 0.0), 1.0);
            P = P_upd;
            res.valid(k) = true;
            res.k_soc(k) = K(1);
        end
    end

    res.soc(k)    = x(1);
    res.v_rc1(k)  = x(2);
    res.v_rc2(k)  = x(3);
    res.v_pred(k) = v_pred;
    res.innov(k)  = innov;
    res.p_soc(k)  = P(1, 1);
    res.p_vrc1(k) = P(2, 2);
    res.p_vrc2(k) = P(3, 3);
end
end
