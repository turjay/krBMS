% SPDX-License-Identifier: Apache-2.0
% Copyright 2026 Türkay Kurtaran
function out = krbms_coulomb_count(t_s, i_meas_a, valid_mask, soc0, q_ah, eta_chg)
%KRBMS_COULOMB_COUNT Timestamped baseline Coulomb Counting estimator (float64).
% Sign convention: I > 0 discharge (-SOC), I < 0 charge (+SOC).

if nargin < 6
    eta_chg = 1.0;
end

N = numel(t_s);
soc = zeros(N, 1);
valid_out = false(N, 1);
soc(1) = min(max(soc0, 0.0), 1.0);
valid_out(1) = valid_mask(1);

last_valid_t = t_s(1);
last_valid_i = i_meas_a(1);
has_valid = valid_mask(1);

for k = 2:N
    if ~valid_mask(k) || ~isfinite(i_meas_a(k)) || ~isfinite(t_s(k))
        soc(k) = soc(k - 1);
        valid_out(k) = false;
        continue;
    end
    if ~has_valid
        has_valid = true;
        last_valid_t = t_s(k);
        last_valid_i = i_meas_a(k);
        soc(k) = soc(k - 1);
        valid_out(k) = true;
        continue;
    end
    dt = t_s(k) - last_valid_t;
    if dt <= 0.0 || dt > 1.0
        % Duplicate timestamp or excessive sample gap: do not blindly integrate giant step
        last_valid_t = t_s(k);
        last_valid_i = i_meas_a(k);
        soc(k) = soc(k - 1);
        valid_out(k) = (dt > 0.0);
        continue;
    end
    i_trap = 0.5 * (last_valid_i + i_meas_a(k));
    eff = 1.0;
    if i_trap < 0.0
        eff = eta_chg;
    end
    dsoc = -(i_trap * dt * eff) / (3600.0 * q_ah);
    soc(k) = min(max(soc(k - 1) + dsoc, 0.0), 1.0);
    last_valid_t = t_s(k);
    last_valid_i = i_meas_a(k);
    valid_out(k) = true;
end

out.soc = soc;
out.valid = valid_out;
end
