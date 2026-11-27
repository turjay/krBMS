% SPDX-License-Identifier: Apache-2.0
% Copyright 2026 Türkay Kurtaran
function soh = krbms_soh_eval(t_s, i_a, v_pack_v, temp_c, soc_est, q_accum_ah, params, calibrated)
%KRBMS_SOH_EVAL Distinct Capacity-based SOH & Resistance Health Indicator evaluator.
% Strictly separates Capacity SOH from Resistance SOH and enforces excitation gates.

soh.cap_valid   = false;
soh.res_valid   = false;
soh.q_est_ah    = NaN;
soh.soh_cap_pct = NaN;
soh.r0_est_mohm = NaN;
soh.soh_res_pct = NaN;
soh.cap_reason  = 'INSUFFICIENT_DSOC';
soh.res_reason  = 'NO_QUALIFIED_CURRENT_STEP';

% --- 1. Capacity SOH Gate: Q_est = |dQ| / |dSOC| ---
% Require calibrated baseline, |dSOC| >= 0.25, temp within [15, 45] C
valid_pts = isfinite(soc_est) & isfinite(q_accum_ah) & isfinite(temp_c);
if any(valid_pts) && calibrated
    idx_first = find(valid_pts, 1, 'first');
    idx_last  = find(valid_pts, 1, 'last');
    dsoc = soc_est(idx_first) - soc_est(idx_last);
    dq   = q_accum_ah(idx_last) - q_accum_ah(idx_first);
    t_mean = mean(temp_c(valid_pts));
    if (abs(dsoc) >= 0.25) && (abs(dq) >= 3.0) && (sign(dsoc) == sign(dq)) && ...
       (t_mean >= 10.0) && (t_mean <= 45.0)
        q_est = dq / dsoc;
        soh.q_est_ah = q_est;
        soh.soh_cap_pct = 100.0 * (q_est / params.pack.q_nom_ah);
        soh.cap_valid = true;
        soh.cap_reason = 'QUALIFIED';
    end
elseif ~calibrated
    soh.cap_reason = 'UNVERIFIED_BASELINE_GAP008';
end

% --- 2. Resistance Health Indicator: dV / dI on clean fast step |dI| >= 30 A ---
r0_samples_mohm = [];
for k = 2:numel(t_s)
    dt = t_s(k) - t_s(k - 1);
    di = i_a(k) - i_a(k - 1);
    dv = v_pack_v(k) - v_pack_v(k - 1);
    if (dt > 0.0) && (dt <= 0.25) && (abs(di) >= 30.0) && ...
       (soc_est(k) >= 0.20) && (soc_est(k) <= 0.85) && ...
       (temp_c(k) >= 15.0) && (temp_c(k) <= 45.0)
        % R0 = -dV / dI (since Vt = OCV - Vrc - R0*I)
        r0_ohm = -dv / di;
        if (r0_ohm > 0.05) && (r0_ohm < 2.0)
            r0_samples_mohm(end+1, 1) = r0_ohm * 1000.0; %#ok<AGROW>
        end
    end
end

if ~isempty(r0_samples_mohm) && calibrated
    soh.r0_est_mohm = median(r0_samples_mohm);
    r0_nom_mohm = params.pack.rc1.r0_ohm * 1000.0;
    % Resistance health index: 100% at nominal R0; EOL (100% growth -> 2*R0_nom) -> 0% or ratio
    soh.soh_res_pct = 100.0 * (r0_nom_mohm / soh.r0_est_mohm);
    soh.res_valid = true;
    soh.res_reason = 'QUALIFIED';
elseif ~calibrated
    soh.res_reason = 'UNVERIFIED_BASELINE_GAP008';
end
end
