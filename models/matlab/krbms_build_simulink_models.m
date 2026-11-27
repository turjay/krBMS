% SPDX-License-Identifier: Apache-2.0
% Copyright 2026 Türkay Kurtaran
function slx_summary = krbms_build_simulink_models(params, exp4, exp3)
%KRBMS_BUILD_SIMULINK_MODELS Programmatically generate, save & simulate all 6 native .slx models.

slx_dir = fileparts(mfilename('fullpath'));
models_root = fileparts(slx_dir);
out_dir = fullfile(models_root, 'simulink');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

dt_slx = 0.1;
T_end4 = exp4.t_s(end);
T_end3 = exp3.t_s(end);

assignin('base', 'sim_i4',       [exp4.t_s, exp4.i_meas_a]);
assignin('base', 'sim_v4',       [exp4.t_s, exp4.v_meas_v]);
assignin('base', 'sim_soctrue4', [exp4.t_s, exp4.soc_true]);
assignin('base', 'sim_i3',       [exp3.t_s, exp3.i_meas_a]);
assignin('base', 'sim_v3',       [exp3.t_s, exp3.v_meas_v]);

slx_summary = struct();

    function cfg_solver(mdl, stop_time, step_s)
        set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
            'FixedStep', sprintf('%.6f', step_s), 'StopTime', sprintf('%.3f', stop_time), ...
            'SaveOutput', 'on', 'SaveTime', 'on');
    end

    function add_ocv_block(sys_path, name, x, y)
        add_block('simulink/Lookup Tables/1-D Lookup Table', [sys_path '/' name], ...
            'Position', [x, y, x+80, y+50], ...
            'BreakpointsForDimension1', mat2str(params.ocv.soc_bp, 6), ...
            'Table', mat2str(params.ocv.pack_v, 6), ...
            'ExtrapMethod', 'Clip');
    end

    function populate_ecm_block(sys_path, mode, i_src_block, out_v_var, out_soc_var, soc_init)
        add_block('simulink/Math Operations/Gain', [sys_path '/Gain_InvQ'], ...
            'Position', [180, 75, 260, 115], ...
            'Gain', sprintf('%.12e', -1.0 / (3600.0 * params.pack.q_nom_ah)));
        add_block('simulink/Discrete/Discrete-Time Integrator', [sys_path '/SOC_Int'], ...
            'Position', [300, 75, 355, 115], 'SampleTime', num2str(dt_slx), ...
            'InitialCondition', sprintf('%.6f', soc_init), ...
            'LimitOutput', 'on', 'UpperSaturationLimit', '1.0', 'LowerSaturationLimit', '0.0');
        add_ocv_block(sys_path, 'OCV_LUT', 400, 70);
        add_block('simulink/Math Operations/Gain', [sys_path '/Gain_R0'], ...
            'Position', [300, 165, 375, 205]);
        add_block('simulink/Math Operations/Sum', [sys_path '/V_Sum'], ...
            'Position', [640, 95, 670, 155], 'Inputs', '+--');

        add_line(sys_path, [i_src_block '/1'], 'Gain_InvQ/1');
        add_line(sys_path, 'Gain_InvQ/1', 'SOC_Int/1');
        add_line(sys_path, 'SOC_Int/1', 'OCV_LUT/1');
        add_line(sys_path, [i_src_block '/1'], 'Gain_R0/1');
        add_line(sys_path, 'OCV_LUT/1', 'V_Sum/1');
        add_line(sys_path, 'Gain_R0/1', 'V_Sum/2');

        if strcmp(mode, 'rint')
            set_param([sys_path '/Gain_R0'], 'Gain', sprintf('%.8f', params.pack.rint.r0_ohm));
            set_param([sys_path '/V_Sum'], 'Inputs', '+-');
        elseif strcmp(mode, 'rc1')
            set_param([sys_path '/Gain_R0'], 'Gain', sprintf('%.8f', params.pack.rc1.r0_ohm));
            a1 = exp(-dt_slx / (params.pack.rc1.r1_ohm * params.pack.rc1.c1_f));
            b1 = params.pack.rc1.r1_ohm * (1.0 - a1);
            add_block('simulink/Discrete/Discrete State-Space', [sys_path '/RC1_Branch'], ...
                'Position', [380, 240, 480, 290], ...
                'A', sprintf('%.12f', a1), 'B', sprintf('%.12f', b1), ...
                'C', '1', 'D', '0', 'SampleTime', num2str(dt_slx));
            add_line(sys_path, [i_src_block '/1'], 'RC1_Branch/1');
            add_line(sys_path, 'RC1_Branch/1', 'V_Sum/3');
        else
            if strcmp(mode, 'plant')
                r0v = (params.cell.Ns/params.cell.Np) * params.plant.r0_cell_ohm;
                r1v = (params.cell.Ns/params.cell.Np) * params.plant.r1_cell_ohm;
                c1v = (params.cell.Np/params.cell.Ns) * params.plant.c1_cell_f;
                r2v = (params.cell.Ns/params.cell.Np) * params.plant.r2_cell_ohm;
                c2v = (params.cell.Np/params.cell.Ns) * params.plant.c2_cell_f;
            else
                r0v = params.pack.rc2.r0_ohm;
                r1v = params.pack.rc2.r1_ohm; c1v = params.pack.rc2.c1_f;
                r2v = params.pack.rc2.r2_ohm; c2v = params.pack.rc2.c2_f;
            end
            set_param([sys_path '/Gain_R0'], 'Gain', sprintf('%.8f', r0v));
            set_param([sys_path '/V_Sum'], 'Inputs', '+---');
            a1 = exp(-dt_slx / (r1v * c1v)); b1 = r1v * (1.0 - a1);
            a2 = exp(-dt_slx / (r2v * c2v)); b2 = r2v * (1.0 - a2);
            add_block('simulink/Discrete/Discrete State-Space', [sys_path '/RC1_Branch'], ...
                'Position', [380, 230, 480, 275], ...
                'A', sprintf('%.12f', a1), 'B', sprintf('%.12f', b1), ...
                'C', '1', 'D', '0', 'SampleTime', num2str(dt_slx));
            add_block('simulink/Discrete/Discrete State-Space', [sys_path '/RC2_Branch'], ...
                'Position', [380, 300, 480, 345], ...
                'A', sprintf('%.12f', a2), 'B', sprintf('%.12f', b2), ...
                'C', '1', 'D', '0', 'SampleTime', num2str(dt_slx));
            add_line(sys_path, [i_src_block '/1'], 'RC1_Branch/1');
            add_line(sys_path, [i_src_block '/1'], 'RC2_Branch/1');
            add_line(sys_path, 'RC1_Branch/1', 'V_Sum/3');
            add_line(sys_path, 'RC2_Branch/1', 'V_Sum/4');
        end

        if ~isempty(out_v_var)
            add_block('simulink/Sinks/To Workspace', [sys_path '/Out_V'], ...
                'Position', [720, 105, 800, 135], 'VariableName', out_v_var, 'SaveFormat', 'Array');
            add_line(sys_path, 'V_Sum/1', 'Out_V/1');
        end
        if ~isempty(out_soc_var)
            add_block('simulink/Sinks/To Workspace', [sys_path '/Out_SOC'], ...
                'Position', [520, 20, 600, 50], 'VariableName', out_soc_var, 'SaveFormat', 'Array');
            add_line(sys_path, 'SOC_Int/1', 'Out_SOC/1');
        end
    end

    function make_single_model(mdl, field, mode)
        if bdIsLoaded(mdl), close_system(mdl, 0); end
        new_system(mdl);
        cfg_solver(mdl, T_end4, dt_slx);
        add_block('simulink/Sources/From Workspace', [mdl '/I_pack'], ...
            'Position', [30, 80, 110, 110], 'VariableName', 'sim_i4', 'SampleTime', num2str(dt_slx));
        vvar = ['slx_v_' field]; svar = ['slx_soc_' field];
        populate_ecm_block(mdl, mode, 'I_pack', vvar, svar, exp4.soc0_est);
        save_path = fullfile(out_dir, [mdl '.slx']);
        save_system(mdl, save_path);
        simOut = sim(mdl);
        close_system(mdl, 0);
        slx_summary.(field).file = save_path;
        slx_summary.(field).v_final = simOut.(vvar)(end);
        slx_summary.(field).soc_final = simOut.(svar)(end);
        slx_summary.(field).n = numel(simOut.(vvar));
    end

% Models 1..4: Plant, Rint, 1RC, 2RC
make_single_model('krBMS_BatteryPlant', 'm_plant', 'plant');
make_single_model('krBMS_Rint',         'm_rint',  'rint');
make_single_model('krBMS_1RC',          'm_rc1',   'rc1');
make_single_model('krBMS_2RC',          'm_rc2',   'rc2');

% Model 5: krBMS_SOC_Comparison.slx (Side-by-side Rint vs 1RC vs 2RC vs Plant meas)
mdl_c = 'krBMS_SOC_Comparison';
if bdIsLoaded(mdl_c), close_system(mdl_c, 0); end
new_system(mdl_c);
cfg_solver(mdl_c, T_end4, dt_slx);
add_block('simulink/Sources/From Workspace', [mdl_c '/I_pack'], ...
    'Position', [30, 120, 110, 150], 'VariableName', 'sim_i4', 'SampleTime', num2str(dt_slx));
add_block('simulink/Sources/From Workspace', [mdl_c '/V_meas'], ...
    'Position', [30, 220, 110, 250], 'VariableName', 'sim_v4', 'SampleTime', num2str(dt_slx));
models_sub = {'Sub_Rint','rint'; 'Sub_1RC','rc1'; 'Sub_2RC','rc2'};
for jj = 1:3
    sname = models_sub{jj,1}; mmode = models_sub{jj,2};
    spath = [mdl_c '/' sname];
    y0 = 50 + (jj-1)*180;
    add_block('simulink/Ports & Subsystems/Subsystem', spath, 'Position', [200, y0, 320, y0+90]);
    Simulink.SubSystem.deleteContents(spath);
    add_block('simulink/Sources/In1', [spath '/In_I'], 'Position', [30, 80, 60, 100]);
    populate_ecm_block(spath, mmode, 'In_I', '', '', exp4.soc0_est);
    add_block('simulink/Sinks/Out1', [spath '/Out_V'], 'Position', [740, 115, 770, 135]);
    add_line(spath, 'V_Sum/1', 'Out_V/1');
    add_line(mdl_c, 'I_pack/1', [sname '/1']);
    add_block('simulink/Math Operations/Sum', [mdl_c '/Err_' mmode], ...
        'Position', [420, y0+20, 450, y0+60], 'Inputs', '+-');
    add_line(mdl_c, 'V_meas/1', ['Err_' mmode '/1']);
    add_line(mdl_c, [sname '/1'], ['Err_' mmode '/2']);
    add_block('simulink/Sinks/To Workspace', [mdl_c '/Log_' mmode], ...
        'Position', [520, y0+25, 610, y0+55], 'VariableName', ['cmp_err_' mmode], 'SaveFormat', 'Array');
    add_line(mdl_c, ['Err_' mmode '/1'], ['Log_' mmode '/1']);
end
p_comp = fullfile(out_dir, [mdl_c '.slx']);
save_system(mdl_c, p_comp);
simOutC = sim(mdl_c);
close_system(mdl_c, 0);
slx_summary.m_comp.file = p_comp;
slx_summary.m_comp.rmse_rint_v = sqrt(mean(simOutC.cmp_err_rint.^2));
slx_summary.m_comp.rmse_1rc_v  = sqrt(mean(simOutC.cmp_err_rc1.^2));
slx_summary.m_comp.rmse_2rc_v  = sqrt(mean(simOutC.cmp_err_rc2.^2));

% Model 6: krBMS_SOH_Experiments.slx (Discrete Coulomb Throughput & Step dI/dV Monitor)
mdl_s = 'krBMS_SOH_Experiments';
if bdIsLoaded(mdl_s), close_system(mdl_s, 0); end
new_system(mdl_s);
cfg_solver(mdl_s, T_end3, dt_slx);
add_block('simulink/Sources/From Workspace', [mdl_s '/I_pulse'], ...
    'Position', [30, 80, 110, 110], 'VariableName', 'sim_i3', 'SampleTime', num2str(dt_slx));
add_block('simulink/Sources/From Workspace', [mdl_s '/V_pulse'], ...
    'Position', [30, 200, 110, 230], 'VariableName', 'sim_v3', 'SampleTime', num2str(dt_slx));
add_block('simulink/Math Operations/Gain', [mdl_s '/To_Ah'], ...
    'Position', [170, 75, 250, 115], 'Gain', sprintf('%.12e', 1.0 / 3600.0));
add_block('simulink/Discrete/Discrete-Time Integrator', [mdl_s '/Q_Accum'], ...
    'Position', [290, 75, 345, 115], 'SampleTime', num2str(dt_slx), 'InitialCondition', '0');
add_block('simulink/Discrete/Unit Delay', [mdl_s '/Delay_I'], 'Position', [170, 145, 210, 175], 'SampleTime', num2str(dt_slx));
add_block('simulink/Discrete/Unit Delay', [mdl_s '/Delay_V'], 'Position', [170, 265, 210, 295], 'SampleTime', num2str(dt_slx));
add_block('simulink/Math Operations/Sum', [mdl_s '/dI'], 'Position', [260, 125, 290, 165], 'Inputs', '+-');
add_block('simulink/Math Operations/Sum', [mdl_s '/dV'], 'Position', [260, 225, 290, 265], 'Inputs', '+-');
add_block('simulink/Sinks/To Workspace', [mdl_s '/Log_Q'], 'Position', [420, 80, 500, 110], 'VariableName', 'soh_q_ah', 'SaveFormat', 'Array');
add_block('simulink/Sinks/To Workspace', [mdl_s '/Log_dI'], 'Position', [420, 130, 500, 160], 'VariableName', 'soh_di_a', 'SaveFormat', 'Array');
add_block('simulink/Sinks/To Workspace', [mdl_s '/Log_dV'], 'Position', [420, 230, 500, 260], 'VariableName', 'soh_dv_v', 'SaveFormat', 'Array');

add_line(mdl_s, 'I_pulse/1', 'To_Ah/1');
add_line(mdl_s, 'To_Ah/1', 'Q_Accum/1');
add_line(mdl_s, 'Q_Accum/1', 'Log_Q/1');
add_line(mdl_s, 'I_pulse/1', 'dI/1');
add_line(mdl_s, 'I_pulse/1', 'Delay_I/1');
add_line(mdl_s, 'Delay_I/1', 'dI/2');
add_line(mdl_s, 'dI/1', 'Log_dI/1');
add_line(mdl_s, 'V_pulse/1', 'dV/1');
add_line(mdl_s, 'V_pulse/1', 'Delay_V/1');
add_line(mdl_s, 'Delay_V/1', 'dV/2');
add_line(mdl_s, 'dV/1', 'Log_dV/1');

p_soh = fullfile(out_dir, [mdl_s '.slx']);
save_system(mdl_s, p_soh);
simOutS = sim(mdl_s);
close_system(mdl_s, 0);
slx_summary.m_soh.file = p_soh;
slx_summary.m_soh.q_final_ah = simOutS.soh_q_ah(end);
step_idx = abs(simOutS.soh_di_a) >= 30.0;
if any(step_idx)
    slx_summary.m_soh.r0_median_mohm = median(-simOutS.soh_dv_v(step_idx) ./ simOutS.soh_di_a(step_idx)) * 1000.0;
else
    slx_summary.m_soh.r0_median_mohm = NaN;
end

fprintf('SLX Models Verified (6/6) | Comp RMSE: Rint=%.2f V, 1RC=%.2f V, 2RC=%.2f V | SOH Q=%.3f Ah, R0=%.1f mOhm\n', ...
    slx_summary.m_comp.rmse_rint_v, slx_summary.m_comp.rmse_1rc_v, slx_summary.m_comp.rmse_2rc_v, ...
    slx_summary.m_soh.q_final_ah, slx_summary.m_soh.r0_median_mohm);
end
