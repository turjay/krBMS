% SPDX-License-Identifier: Apache-2.0
% Copyright 2026 Türkay Kurtaran
function jac = krbms_verify_jacobians(params)
%KRBMS_VERIFY_JACOBIANS Compare analytical 1RC & 2RC Jacobians F, H against central FD.

soc_grid = (0.075 : 0.05 : 0.925)'; % Interior of segments (continuous dOCV/dSOC)
dt = 0.1;
eps_s = 1.0e-6;
eps_v = 1.0e-6;
ik = 40.0;

max_err_f1 = 0.0; max_err_h1 = 0.0;
max_err_f2 = 0.0; max_err_h2 = 0.0;

tau1_1rc = params.pack.rc1.r1_ohm * params.pack.rc1.c1_f;
a1_1rc   = exp(-dt / tau1_1rc);
tau1_2rc = params.pack.rc2.r1_ohm * params.pack.rc2.c1_f;
tau2_2rc = params.pack.rc2.r2_ohm * params.pack.rc2.c2_f;
a1_2rc   = exp(-dt / tau1_2rc);
a2_2rc   = exp(-dt / tau2_2rc);

rows = zeros(numel(soc_grid), 5);

for idx = 1:numel(soc_grid)
    s = soc_grid(idx);
    v1 = 1.5; v2 = 0.8;

    % --- 1RC Check ---
    f_1rc = @(x) [x(1) - (ik * dt)/(3600.0 * params.pack.q_nom_ah);
                  a1_1rc * x(2) + params.pack.rc1.r1_ohm * (1.0 - a1_1rc) * ik];
    h_1rc = @(x) krbms_ocv_lookup(x(1), params) - x(2) - params.pack.rc1.r0_ohm * ik;

    F_ana1 = [1.0, 0.0; 0.0, a1_1rc];
    [~, docv] = krbms_ocv_lookup(s, params);
    H_ana1 = [docv, -1.0];

    F_fd1 = zeros(2,2); H_fd1 = zeros(1,2);
    x0_1 = [s; v1];
    d_1 = [eps_s, eps_v];
    for c = 1:2
        dx = zeros(2,1); dx(c) = d_1(c);
        F_fd1(:, c) = (f_1rc(x0_1 + dx) - f_1rc(x0_1 - dx)) / (2.0 * d_1(c));
        H_fd1(c)    = (h_1rc(x0_1 + dx) - h_1rc(x0_1 - dx)) / (2.0 * d_1(c));
    end
    ef1 = max(abs(F_ana1(:) - F_fd1(:)));
    eh1 = max(abs(H_ana1(:) - H_fd1(:)));
    max_err_f1 = max(max_err_f1, ef1);
    max_err_h1 = max(max_err_h1, eh1);

    % --- 2RC Check ---
    f_2rc = @(x) [x(1) - (ik * dt)/(3600.0 * params.pack.q_nom_ah);
                  a1_2rc * x(2) + params.pack.rc2.r1_ohm * (1.0 - a1_2rc) * ik;
                  a2_2rc * x(3) + params.pack.rc2.r2_ohm * (1.0 - a2_2rc) * ik];
    h_2rc = @(x) krbms_ocv_lookup(x(1), params) - x(2) - x(3) - params.pack.rc2.r0_ohm * ik;

    F_ana2 = diag([1.0, a1_2rc, a2_2rc]);
    H_ana2 = [docv, -1.0, -1.0];
    F_fd2 = zeros(3,3); H_fd2 = zeros(1,3);
    x0_2 = [s; v1; v2];
    d_2 = [eps_s, eps_v, eps_v];
    for c = 1:3
        dx = zeros(3,1); dx(c) = d_2(c);
        F_fd2(:, c) = (f_2rc(x0_2 + dx) - f_2rc(x0_2 - dx)) / (2.0 * d_2(c));
        H_fd2(c)    = (h_2rc(x0_2 + dx) - h_2rc(x0_2 - dx)) / (2.0 * d_2(c));
    end
    ef2 = max(abs(F_ana2(:) - F_fd2(:)));
    eh2 = max(abs(H_ana2(:) - H_fd2(:)));
    max_err_f2 = max(max_err_f2, ef2);
    max_err_h2 = max(max_err_h2, eh2);

    rows(idx, :) = [s, ef1, eh1, ef2, eh2];
end

jac.max_err_f_1rc = max_err_f1;
jac.max_err_h_1rc = max_err_h1;
jac.max_err_f_2rc = max_err_f2;
jac.max_err_h_2rc = max_err_h2;
jac.table = rows;
end
