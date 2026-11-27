% SPDX-License-Identifier: Apache-2.0
% Copyright 2026 Türkay Kurtaran
function [v_pack, d_ocv_dsoc] = krbms_ocv_lookup(soc, params)
%KRBMS_OCV_LOOKUP Clamped piecewise-linear 130s4p OCV(SOC) and exact slope dOCV/dSOC.
%
% Returns:
%   v_pack      : Pack open-circuit voltage [V]
%   d_ocv_dsoc  : Piecewise-constant segment derivative [V / unit SOC]

bp = params.ocv.soc_bp;
pv = params.ocv.pack_v;

soc_clamped = min(max(soc, bp(1)), bp(end));

% Vector or scalar evaluation
n = numel(soc_clamped);
v_pack = zeros(size(soc));
d_ocv_dsoc = zeros(size(soc));

for k = 1:n
    s = soc_clamped(k);
    if s <= bp(1)
        idx = 1;
    elseif s >= bp(end)
        idx = numel(bp) - 1;
    else
        idx = find(bp(1:end-1) <= s, 1, 'last');
    end
    ds = bp(idx + 1) - bp(idx);
    slope = (pv(idx + 1) - pv(idx)) / ds;
    v_pack(k) = pv(idx) + slope * (s - bp(idx));
    if (soc(k) <= bp(1)) || (soc(k) >= bp(end))
        % Outside table domain OCV clamps flat, so slope in active clamp could be tiny;
        % keep table boundary slope bounded > 0 so EKF observability remains well-conditioned.
        d_ocv_dsoc(k) = slope;
    else
        d_ocv_dsoc(k) = slope;
    end
end
end
