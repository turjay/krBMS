% SPDX-License-Identifier: Apache-2.0
% Copyright 2026 Türkay Kurtaran
function res = krbms_ekf_1rc(t_s, i_meas_a, v_meas_v, valid_mask, soc0, params, dt_max_s)
%KRBMS_EKF_1RC Float64 1-RC Pack-Equivalent Extended Kalman Filter with Joseph-form P.
% State vector: x = [SOC; V_RC1_V]

if nargin < 7
    dt_max_s = 1.0;
end

N = numel(t_s);
Q_ah = params.pack.q_nom_ah;
R0   = params.pack.rc1.r0_ohm;
R1   = params.pack.rc1.r1_ohm;
C1   = params.pack.rc1.c1_f;
tau1 = R1 * C1;

x = [min(max(soc0, 0.0), 1.0); 0.0];
P = diag(params.ekf.p0_diag_1rc);
Qd = diag(params.ekf.q_diag_1rc);
Rm = params.ekf.r_meas_v2;

res.soc       = zeros(N, 1);
res.v_rc1     = zeros(N, 1);
res.v_pred    = zeros(N, 1);
res.innov     = zeros(N, 1);
res.p_soc     = zeros(N, 1);
res.p_vrc1    = zeros(N, 1);
res.k_soc     = zeros(N, 1);
res.k_vrc1    = zeros(N, 1);
res.diverged  = false(N, 1);
res.outlier_rejected = false(N, 1);
res.valid     = false(N, 1);

% Step 1 initial record
[ocv0, ~] = krbms_ocv_lookup(x(1), params);
res.soc(1)    = x(1);
res.v_rc1(1)  = x(2);
res.v_pred(1) = ocv0 - x(2) - R0 * i_meas_a(1);
res.p_soc(1)  = P(1, 1);
res.p_vrc1(1) = P(2, 2);
res.valid(1)  = valid_mask(1);

last_t = t_s(1);
consecutive_outliers = 0;

for k = 2:N
    dt = t_s(k) - last_t;
    if ~valid_mask(k) || ~isfinite(i_meas_a(k)) || ~isfinite(v_meas_v(k)) || ~isfinite(dt) || (dt <= 0.0)
        res.soc(k)    = x(1);
        res.v_rc1(k)  = x(2);
        res.v_pred(k) = res.v_pred(k - 1);
        res.p_soc(k)  = P(1, 1);
        res.p_vrc1(k) = P(2, 2);
        res.valid(k)  = false;
        if isfinite(t_s(k)) && (t_s(k) > last_t)
            last_t = t_s(k);
        end
        continue;
    end
    last_t = t_s(k);
    dt_eff = min(dt, dt_max_s);

    % 1. Exact exponential prediction
    a1 = exp(-dt_eff / tau1);
    dsoc = -(i_meas_a(k) * dt_eff * params.pack.eta_chg) / (3600.0 * Q_ah);
    x_pred = [min(max(x(1) + dsoc, 0.0), 1.0);
              a1 * x(2) + R1 * (1.0 - a1) * i_meas_a(k)];
    F = [1.0, 0.0; 0.0, a1];
    P_pred = F * P * F' + Qd * max(dt_eff / 0.1, 1.0);
    P_pred = 0.5 * (P_pred + P_pred');

    % 2. Measurement model & Jacobian
    [ocv_k, d_ocv] = krbms_ocv_lookup(x_pred(1), params);
    v_pred = ocv_k - x_pred(2) - R0 * i_meas_a(k);
    H = [d_ocv, -1.0];
    innov = v_meas_v(k) - v_pred;
    S = H * P_pred * H' + Rm;

    if ~isfinite(v_pred) || ~isfinite(S) || (S < params.ekf.s_min_v2) || any(~isfinite(P_pred(:)))
        % Numerical recovery fallback
        x = [min(max(x_pred(1), 0.0), 1.0); 0.0];
        P = diag(params.ekf.p0_diag_1rc);
        res.diverged(k) = true;
        res.soc(k)    = x(1);
        res.v_rc1(k)  = x(2);
        res.v_pred(k) = ocv_k - R0 * i_meas_a(k);
        res.innov(k)  = 0.0;
        res.p_soc(k)  = P(1, 1);
        res.p_vrc1(k) = P(2, 2);
        res.valid(k)  = false;
        continue;
    end

    if abs(innov) > max(params.ekf.max_innov_v, 5.0 * sqrt(S))
        % Reject outlier measurement; accept prediction-only state, trigger divergence after 3
        consecutive_outliers = consecutive_outliers + 1;
        x = x_pred;
        P = P_pred;
        res.outlier_rejected(k) = true;
        res.diverged(k) = (consecutive_outliers >= 3);
        res.soc(k)    = x(1);
        res.v_rc1(k)  = x(2);
        res.v_pred(k) = v_pred;
        res.innov(k)  = innov;
        res.p_soc(k)  = P(1, 1);
        res.p_vrc1(k) = P(2, 2);
        res.valid(k)  = ~res.diverged(k);
        continue;
    end
    consecutive_outliers = 0;

    % 3. Joseph-form covariance update
    K = (P_pred * H') / S;
    I_KH = eye(2) - K * H;
    P_upd = I_KH * P_pred * I_KH' + (K * Rm) * K';
    P_upd = 0.5 * (P_upd + P_upd');

    % Check PSD / boundedness without hiding instability
    ev = eig(P_upd);
    if any(~isfinite(P_upd(:))) || min(ev) <= 0.0 || (P_upd(1, 1) > params.ekf.p_max_soc)
        x = [min(max(x_pred(1), 0.0), 1.0); 0.0];
        P = diag(params.ekf.p0_diag_1rc);
        res.diverged(k) = true;
        res.valid(k)    = false;
    else
        x = x_pred + K * innov;
        x(1) = min(max(x(1), 0.0), 1.0);
        P = P_upd;
        res.valid(k) = true;
    end

    res.soc(k)    = x(1);
    res.v_rc1(k)  = x(2);
    res.v_pred(k) = v_pred;
    res.innov(k)  = innov;
    res.p_soc(k)  = P(1, 1);
    res.p_vrc1(k) = P(2, 2);
    res.k_soc(k)  = K(1);
    res.k_vrc1(k) = K(2);
end
end
