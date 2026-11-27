// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_app_runtime.c
 * @brief Consolidated 12-stage boot lifecycle & deterministic 6-task execution orchestrator.
 */

#include "kr_app_runtime.h"
#include "kr_balancing.h"
#include "kr_bms_sm.h"
#include "kr_can.h"
#include "kr_cfg_defaults.h"
#include "kr_hr_time.h"
#include "kr_op_limits.h"
#include "kr_state_est.h"
#include "kr_timebase.h"

#include <string.h>

static struct {
    kr_boot_stage_t boot_stage;
    bool initialized;
    kr_app_rt_boot_cfg_t boot_cfg;
    kr_cfg_bundle_t active_cfg;
    kr_op_limits_cfg_t oplim_cfg;
    bool cfg_valid;
    bool allow_physical_outputs;
    bool partial_init_failure;
    bool safety_init_ok;
    bool afe_init_ok;
    bool can_init_ok;
    bool est_init_ok;
    bool bal_init_ok;
    bool oplim_init_ok;
    bool diag_init_ok;
    bool est_eval_ok;
    bool self_test_passed;
    uint32_t tok_gen[KR_TASK_COUNT];
    kr_cell_v_snapshot_t afe_cv;
    kr_temp_snapshot_t afe_tm;
    kr_pack_snapshot_t afe_pk;
    kr_afe_chain_diag_t afe_diag;
    kr_acq_diag_obs_t afe_obs;
    kr_bal_afe_req_t afe_bal_req;
    kr_bal_afe_fb_t afe_bal_fb;
    kr_safety_snapshot_t afe_saf_snap;
    kr_cell_v_snapshot_t sup_cv;
    kr_temp_snapshot_t sup_tm;
    kr_pack_snapshot_t sup_pk;
    kr_bal_afe_fb_t sup_bal_fb;
    kr_bal_safety_obs_t sup_bal_obs;
    kr_safety_snapshot_t sup_snap;
    kr_cell_v_snapshot_t est_cv;
    kr_temp_snapshot_t est_tm;
    kr_pack_snapshot_t est_pk;
    kr_safety_snapshot_t est_saf;
    kr_est_snapshot_t est_snap;
    kr_bal_snapshot_t est_bal_snap;
    kr_bal_afe_req_t est_bal_req;
    kr_bal_afe_fb_t est_bal_fb;
    kr_op_limits_out_t est_lim_out;
    kr_safety_snapshot_t can_saf;
    kr_pack_snapshot_t can_pk;
    kr_cell_v_snapshot_t can_cv;
    kr_temp_snapshot_t can_tm;
    kr_est_snapshot_t can_est;
    kr_bal_snapshot_t can_bal;
    kr_can_service_inputs_t can_in;
    kr_can_diag_t can_diag;
    kr_sys_mon_summary_t sys_mon_sum;
    kr_diag_log_stats_t diag_stats;
    kr_est_ext_cfg_t est_ext;
} g_rt;

static uint32_t next_tok_gen(kr_task_id_t tid) {
    g_rt.tok_gen[tid] = (g_rt.tok_gen[tid] == UINT32_MAX) ? UINT32_C(1) : (g_rt.tok_gen[tid] + UINT32_C(1));
    return g_rt.tok_gen[tid];
}

kr_status_t kr_app_rt_boot_init(const kr_app_rt_boot_cfg_t *boot_cfg) {
    kr_status_t st;
    bool allow_phys = false;

    memset(&g_rt, 0, sizeof(g_rt));
    if (boot_cfg != NULL) {
        g_rt.boot_cfg = *boot_cfg;
    } else {
        g_rt.boot_cfg.is_target_hw = true;
    }

    /* Stage 1-2: Platform clock, reset flags & memory initialization */
    g_rt.boot_stage = KR_BOOT_CLOCK_INIT;
    if (kr_platform_init() != KR_OK) {
        g_rt.boot_stage = KR_BOOT_FAULTED_UNAVAILABLE;
        kr_platform_report_fault(0x00090001UL, 0UL);
        return KR_ERR_HW_FAULT;
    }
    g_rt.boot_stage = KR_BOOT_MEM_INIT;
    (void)kr_platform_hr_time_init();

    /* Stage 3: Static core infrastructure (Data Manager, DiagLog, SysMon, SDC IF) */
    g_rt.boot_stage = KR_BOOT_PLATFORM_CAP_CHECK;
    if (kr_data_mgr_init() != KR_OK) {
        g_rt.boot_stage = KR_BOOT_FAULTED_UNAVAILABLE;
        kr_platform_report_fault(0x00090002UL, 0UL);
        return KR_ERR_HW_FAULT;
    }

    /* Stage 4: Validate single runtime configuration bundle */
    g_rt.boot_stage = KR_BOOT_CFG_VALIDATE;
    if (g_rt.boot_cfg.custom_cfg != NULL) {
        g_rt.active_cfg = *g_rt.boot_cfg.custom_cfg;
    } else if (g_rt.boot_cfg.is_target_hw) {
        kr_cfg_build_target_unverified_default(&g_rt.active_cfg);
    } else {
        kr_cfg_build_simulation_default(&g_rt.active_cfg);
    }

    if (g_rt.boot_cfg.is_target_hw) {
        st = kr_cfg_validate_for_target(&g_rt.active_cfg, true, &allow_phys);
        /* Fail-closed invariant: target outputs MUST remain disabled on unverified target hardware */
        if ((st != KR_OK) || allow_phys) {
            g_rt.cfg_valid = false;
            g_rt.allow_physical_outputs = false;
            g_rt.boot_stage = KR_BOOT_FAULTED_UNAVAILABLE;
            (void)kr_sdc_if_init(false, false);
            kr_platform_report_fault(0x00090003UL, (uint32_t)st);
            return (st == KR_OK) ? KR_ERR_NOT_AUTHORIZED : st;
        }
        g_rt.cfg_valid = true;
        g_rt.allow_physical_outputs = false;
    } else {
        st = kr_cfg_validate_for_target(&g_rt.active_cfg, false, &allow_phys);
        if (st != KR_OK) {
            g_rt.cfg_valid = false;
            g_rt.boot_stage = KR_BOOT_FAULTED_UNAVAILABLE;
            (void)kr_sdc_if_init(false, false);
            return st;
        }
        g_rt.cfg_valid = true;
        g_rt.allow_physical_outputs = false;
    }

    /* Stage 5: Static supervision objects */
    g_rt.boot_stage = KR_BOOT_STATIC_OBJ_INIT;
    if (kr_sdc_if_init(g_rt.cfg_valid, false) != KR_OK) {
        g_rt.boot_stage = KR_BOOT_FAULTED_UNAVAILABLE;
        return KR_ERR_HW_FAULT;
    }
    if (kr_sys_mon_init() != KR_OK) {
        g_rt.boot_stage = KR_BOOT_FAULTED_UNAVAILABLE;
        return KR_ERR_HW_FAULT;
    }
    g_rt.diag_init_ok = (kr_diag_log_init() == KR_OK);
    g_rt.self_test_passed = !g_rt.boot_cfg.self_test_fault_inject;
    g_rt.boot_stage = KR_BOOT_SCHEDULER_READY;
    g_rt.initialized = true;
    return KR_OK;
}

kr_status_t kr_app_rt_init_subsystems(void) {
    kr_status_t overall = KR_OK;
    kr_safety_ext_cfg_t saf_ext;
    kr_status_t st;

    if (!g_rt.initialized) {
        return KR_ERR_NOT_INITIALIZED;
    }
    g_rt.boot_stage = KR_BOOT_SUBSYS_INIT;
    g_rt.partial_init_failure = false;

    /* 1. Safety Supervisor (must initialize even when downstream HW/est fail) */
    memset(&saf_ext, 0, sizeof(saf_ext));
    saf_ext.is_target_hw = g_rt.boot_cfg.is_target_hw;
    saf_ext.hw_outputs_authorized = false;
    saf_ext.sim_allow_logical_auth = (!g_rt.boot_cfg.is_target_hw) && g_rt.boot_cfg.allow_sim_logical_auth;
    st = kr_safety_init_ext(&g_rt.active_cfg, &saf_ext);
    g_rt.safety_init_ok = (st == KR_OK);
    if (!g_rt.safety_init_ok) {
        g_rt.partial_init_failure = true;
        overall = st;
    }
    (void)kr_sys_mon_set_lifecycle(KR_TASK_SAFETY_SUP,
                                   g_rt.safety_init_ok
                                       ? (g_rt.boot_cfg.is_target_hw ? KR_TASK_LC_READY_NON_AUTH : KR_TASK_LC_READY_SIM)
                                       : KR_TASK_LC_INIT_FAILED);

    /* 2. AFE Acquisition */
    if (g_rt.boot_cfg.inject_afe_init_fail) {
        st = KR_ERR_HW_FAULT;
    } else if (!g_rt.boot_cfg.is_target_hw && (g_rt.boot_cfg.custom_chain_cfg != NULL)) {
        kr_acq_ext_cfg_t aext;
        memset(&aext, 0, sizeof(aext));
        aext.chain_cfg = g_rt.boot_cfg.custom_chain_cfg;
        aext.temp_map = g_rt.boot_cfg.custom_temp_map;
        aext.temp_map_count = g_rt.boot_cfg.custom_temp_map_count;
        aext.use_redundant_s_adc = true;
        aext.is_target_hw = false;
        aext.sim_allow_emulated_bal = g_rt.boot_cfg.allow_sim_logical_auth;
        st = kr_afe_acq_init_ext(&g_rt.active_cfg, &aext);
    } else {
        st = kr_afe_acq_init(&g_rt.active_cfg);
    }
    g_rt.afe_init_ok = (st == KR_OK);
    if (!g_rt.afe_init_ok) {
        bool target_hw_unavail = g_rt.boot_cfg.is_target_hw &&
                                 !g_rt.boot_cfg.inject_afe_init_fail &&
                                 ((st == KR_ERR_HW_FAULT) || (st == KR_ERR_NOT_SUPPORTED));
        if (!target_hw_unavail) {
            g_rt.partial_init_failure = true;
            if (overall == KR_OK) { overall = st; }
        }
    }
    (void)kr_sys_mon_set_lifecycle(KR_TASK_AFE_ACQ,
                                   g_rt.afe_init_ok
                                       ? (g_rt.boot_cfg.is_target_hw ? KR_TASK_LC_RUNNING_UNAVAILABLE : KR_TASK_LC_READY_SIM)
                                       : ((g_rt.boot_cfg.is_target_hw && !g_rt.boot_cfg.inject_afe_init_fail)
                                              ? KR_TASK_LC_RUNNING_UNAVAILABLE
                                              : KR_TASK_LC_INIT_FAILED));

    /* 3. CAN Communication Service */
    if (g_rt.boot_cfg.inject_can_init_fail) {
        st = KR_ERR_HW_FAULT;
    } else {
        st = kr_can_init(&g_rt.active_cfg.can);
    }
    g_rt.can_init_ok = (st == KR_OK);
    if (!g_rt.can_init_ok) {
        g_rt.partial_init_failure = true;
        if (overall == KR_OK) { overall = st; }
    } else {
        (void)kr_can_get_diag(&g_rt.can_diag);
    }
    (void)kr_sys_mon_set_lifecycle(KR_TASK_CAN_COMM,
                                   !g_rt.can_init_ok
                                       ? KR_TASK_LC_INIT_FAILED
                                       : (g_rt.can_diag.hw_ready ? KR_TASK_LC_READY_SIM : KR_TASK_LC_RUNNING_UNAVAILABLE));

    /* 4. Estimation, Operating Limits, and Passive Balancing */
    if (g_rt.boot_cfg.inject_est_init_fail) {
        st = KR_ERR_INVALID_CFG;
    } else if (g_rt.boot_cfg.is_target_hw) {
        st = kr_state_est_init(KR_EST_MODEL_PACK_1RC_EKF, &g_rt.active_cfg.calib);
    } else {
        memset(&g_rt.est_ext, 0, sizeof(g_rt.est_ext));
        g_rt.est_ext.model = KR_EST_MODEL_PACK_1RC_EKF;
        kr_est_build_synthetic_p42a_params(&g_rt.est_ext.params);
        g_rt.est_ext.is_target_hw = false;
        g_rt.est_ext.calib_calibrated = g_rt.active_cfg.calib.calibrated;
        g_rt.est_ext.init_soc_frac = 0.72f;
        g_rt.est_ext.max_meas_age_ms = 250U;
        st = kr_state_est_init_ext(&g_rt.est_ext);
    }
    g_rt.est_init_ok = (st == KR_OK);
    if (!g_rt.est_init_ok) {
        g_rt.partial_init_failure = true;
        if (overall == KR_OK) { overall = st; }
    }

    if (g_rt.boot_cfg.is_target_hw) {
        kr_op_limits_build_target_unverified_cfg(&g_rt.oplim_cfg);
    } else {
        kr_op_limits_build_sim_default_cfg(&g_rt.oplim_cfg);
    }
    g_rt.oplim_init_ok = (kr_op_limits_init(&g_rt.oplim_cfg) == KR_OK);
    if (!g_rt.oplim_init_ok) {
        g_rt.partial_init_failure = true;
    }

    if (g_rt.boot_cfg.inject_bal_init_fail) {
        g_rt.bal_init_ok = false;
        g_rt.partial_init_failure = true;
    } else if (g_rt.boot_cfg.is_target_hw) {
        g_rt.bal_init_ok = (kr_bal_init(&g_rt.active_cfg) == KR_OK);
    } else {
        kr_bal_ext_cfg_t bext;
        memset(&bext, 0, sizeof(bext));
        bext.sys_cfg = &g_rt.active_cfg;
        kr_bal_build_sim_default_cfg(&bext.bal_cfg);
        bext.bal_cfg.relax_dwell_ms = 30UL;
        g_rt.bal_init_ok = (kr_bal_init_ext(&bext) == KR_OK);
    }
    if (!g_rt.bal_init_ok) {
        g_rt.partial_init_failure = true;
    }
    (void)kr_sys_mon_set_lifecycle(KR_TASK_APP_EST,
                                   (g_rt.est_init_ok && g_rt.oplim_init_ok && g_rt.bal_init_ok)
                                       ? (g_rt.boot_cfg.is_target_hw ? KR_TASK_LC_RUNNING_UNAVAILABLE : KR_TASK_LC_READY_SIM)
                                       : KR_TASK_LC_DEGRADED);

    (void)kr_sys_mon_set_lifecycle(KR_TASK_SYS_MON, KR_TASK_LC_READY_NON_AUTH);
    (void)kr_sys_mon_set_lifecycle(KR_TASK_DIAG_LOG,
                                   g_rt.diag_init_ok ? KR_TASK_LC_READY_NON_AUTH : KR_TASK_LC_INIT_FAILED);

    /* Stages 8..11: Classify final lifecycle honestly (no physical output auth granted) */
    if (g_rt.partial_init_failure || !g_rt.self_test_passed) {
        g_rt.boot_stage = KR_BOOT_FAULTED_UNAVAILABLE;
    } else if (g_rt.boot_cfg.is_target_hw) {
        g_rt.boot_stage = KR_BOOT_NON_AUTH_OP;
    } else {
        g_rt.boot_stage = KR_BOOT_MONITORING_READY;
    }
    return overall;
}

void kr_app_rt_step_safety_sup(uint32_t nominal_release_ms,
                               uint32_t start_ms,
                               uint32_t missed_activations,
                               uint16_t stack_hwm_words,
                               bool timing_valid) {
    uint32_t dm_elapsed_ms = 0UL;
    kr_health_token_t tok;
    kr_safety_eval_in_t eval_in;
    kr_status_t dm_st;
    kr_sys_mon_summary_t mon_sum;
    kr_can_diag_t cdiag;
    uint32_t end_ms;

    dm_st = kr_data_read_safety_inputs(&g_rt.sup_cv, &g_rt.sup_tm, &g_rt.sup_pk,
                                       4UL, &dm_elapsed_ms);

    memset(&eval_in, 0, sizeof(eval_in));
    eval_in.cell_v = &g_rt.sup_cv;
    eval_in.temp = &g_rt.sup_tm;
    eval_in.pack = &g_rt.sup_pk;
    if (g_rt.afe_init_ok) {
        eval_in.afe_diag = &g_rt.afe_diag;
        eval_in.acq_obs = &g_rt.afe_obs;
    }
    if (kr_data_read_bal_fb(&g_rt.sup_bal_fb, 1UL) == KR_OK) {
        memset(&g_rt.sup_bal_obs, 0, sizeof(g_rt.sup_bal_obs));
        g_rt.sup_bal_obs.unavailable = g_rt.sup_bal_fb.unavailable;
        g_rt.sup_bal_obs.cmd_rejected = g_rt.sup_bal_fb.req_rejected;
        g_rt.sup_bal_obs.not_achieved = g_rt.sup_bal_fb.not_achieved;
        g_rt.sup_bal_obs.unintended_active = g_rt.sup_bal_fb.unintended_active;
        g_rt.sup_bal_obs.state_unverifiable = g_rt.sup_bal_fb.state_unverifiable;
        g_rt.sup_bal_obs.readback_mismatch = g_rt.sup_bal_fb.readback_mismatch;
        eval_in.bal_obs = &g_rt.sup_bal_obs;
    }
    eval_in.data_mgr_read_ok = (dm_st == KR_OK);

    memset(&mon_sum, 0, sizeof(mon_sum));
    eval_in.sys_mon_all_healthy =
        (kr_sys_mon_get_summary(start_ms, &mon_sum) == KR_OK) ? !mon_sum.safety_deadline_missed : true;

    eval_in.self_test_passed = g_rt.self_test_passed && !g_rt.partial_init_failure;

    memset(&cdiag, 0, sizeof(cdiag));
    if (kr_can_get_diag(&cdiag) == KR_OK) {
        eval_in.can_bus_off = cdiag.bus_off_active;
    }
    eval_in.est_diverged = !g_rt.est_init_ok ||
                           (g_rt.est_snap.est_state == (uint8_t)KR_EST_STATE_DIVERGED);

    if (g_rt.safety_init_ok &&
        (kr_safety_eval_ext(start_ms, &eval_in, &g_rt.sup_snap) == KR_OK)) {
        bool controlled_sd = (g_rt.sup_snap.bms_state == (uint8_t)KR_STATE_FAULT_LATCHED) ||
                             (g_rt.sup_snap.bms_state == (uint8_t)KR_STATE_SHUTDOWN);
        (void)kr_data_publish_safety(&g_rt.sup_snap, 2UL);
        (void)kr_sys_mon_set_controlled_shutdown(controlled_sd);
        (void)kr_sys_mon_set_lifecycle(KR_TASK_SAFETY_SUP,
                                       controlled_sd
                                           ? KR_TASK_LC_FAULTED
                                           : (g_rt.boot_cfg.is_target_hw ? KR_TASK_LC_READY_NON_AUTH : KR_TASK_LC_READY_SIM));
    } else {
        (void)kr_sys_mon_set_lifecycle(KR_TASK_SAFETY_SUP, KR_TASK_LC_FAULTED);
    }

    tok.task_id = KR_TASK_SAFETY_SUP;
    tok.timestamp_ms = start_ms;
    tok.generation = next_tok_gen(KR_TASK_SAFETY_SUP);
    tok.subsystem_ready = (g_rt.safety_init_ok && kr_safety_is_initialized());
    (void)kr_sys_mon_report_token(&tok);

    end_ms = kr_platform_get_time_ms();
    (void)kr_sys_mon_record_timing(KR_TASK_SAFETY_SUP, nominal_release_ms, start_ms, end_ms,
                                   10UL, missed_activations, stack_hwm_words, timing_valid);
}

void kr_app_rt_step_afe_acq(uint32_t nominal_release_ms,
                            uint32_t start_ms,
                            uint32_t missed_activations,
                            uint16_t stack_hwm_words,
                            bool timing_valid) {
    kr_health_token_t tok;
    kr_status_t acq_st = KR_ERR_NOT_INITIALIZED;
    bool acq_hw_ready = false;
    uint32_t end_ms;

    if (g_rt.afe_init_ok) {
        acq_st = kr_afe_acq_run_cycle(start_ms, &g_rt.afe_cv, &g_rt.afe_tm, &g_rt.afe_pk, &g_rt.afe_diag);
        (void)kr_afe_acq_get_diag_obs(&g_rt.afe_obs);
        if (acq_st == KR_OK) {
            (void)kr_data_publish_cell_v(&g_rt.afe_cv, 2UL);
            (void)kr_data_publish_temp(&g_rt.afe_tm, 2UL);
            (void)kr_data_publish_pack(&g_rt.afe_pk, 2UL);
        }
        (void)kr_afe_acq_get_state(&acq_hw_ready);
        if (kr_data_read_bal_req(&g_rt.afe_bal_req, 1UL) == KR_OK) {
            bool saf_ok = (kr_data_read_safety(&g_rt.afe_saf_snap, 1UL) == KR_OK) &&
                          g_rt.afe_saf_snap.logical_ams_in_ok_req;
            if (kr_afe_acq_process_bal_req(start_ms, saf_ok, &g_rt.afe_bal_req, &g_rt.afe_bal_fb) == KR_OK) {
                (void)kr_data_publish_bal_fb(&g_rt.afe_bal_fb, 1UL);
            }
        }
    }

    /* Target SPI/PCB pins remain gated; never fabricate HW ready */
    (void)kr_sys_mon_set_lifecycle(KR_TASK_AFE_ACQ,
                                   (!g_rt.afe_init_ok)
                                       ? KR_TASK_LC_INIT_FAILED
                                       : ((acq_st == KR_OK && acq_hw_ready)
                                              ? KR_TASK_LC_READY_SIM
                                              : KR_TASK_LC_RUNNING_UNAVAILABLE));

    tok.task_id = KR_TASK_AFE_ACQ;
    tok.timestamp_ms = start_ms;
    tok.generation = next_tok_gen(KR_TASK_AFE_ACQ);
    tok.subsystem_ready = (!g_rt.boot_cfg.is_target_hw) && g_rt.afe_init_ok && (acq_st == KR_OK) && acq_hw_ready;
    (void)kr_sys_mon_report_token(&tok);

    end_ms = kr_platform_get_time_ms();
    (void)kr_sys_mon_record_timing(KR_TASK_AFE_ACQ, nominal_release_ms, start_ms, end_ms,
                                   10UL, missed_activations, stack_hwm_words, timing_valid);
}

void kr_app_rt_step_sys_mon(uint32_t nominal_release_ms,
                            uint32_t start_ms,
                            uint32_t missed_activations,
                            uint16_t stack_hwm_words,
                            bool timing_valid) {
    bool wdg_serviced = false;
    kr_health_token_t tok;
    uint32_t end_ms;

    tok.task_id = KR_TASK_SYS_MON;
    tok.timestamp_ms = start_ms;
    tok.generation = next_tok_gen(KR_TASK_SYS_MON);
    tok.subsystem_ready = true;
    (void)kr_sys_mon_report_token(&tok);

    (void)kr_sys_mon_get_summary(start_ms, &g_rt.sys_mon_sum);
    (void)kr_sys_mon_service_watchdog_if_permitted(start_ms, &wdg_serviced);
    (void)kr_sys_mon_set_lifecycle(KR_TASK_SYS_MON,
                                   g_rt.sys_mon_sum.all_mandatory_exec_healthy
                                       ? (g_rt.sys_mon_sum.all_mandatory_subsys_ready
                                              ? KR_TASK_LC_READY_NON_AUTH
                                              : KR_TASK_LC_RUNNING_UNAVAILABLE)
                                       : KR_TASK_LC_FAULTED);

    end_ms = kr_platform_get_time_ms();
    (void)kr_sys_mon_record_timing(KR_TASK_SYS_MON, nominal_release_ms, start_ms, end_ms,
                                   20UL, missed_activations, stack_hwm_words, timing_valid);
}

void kr_app_rt_step_can_comm(uint32_t nominal_release_ms,
                             uint32_t start_ms,
                             uint32_t missed_activations,
                             uint16_t stack_hwm_words,
                             bool timing_valid) {
    kr_health_token_t tok;
    uint32_t end_ms;

    if (g_rt.can_init_ok) {
        bool saf_ok = (kr_data_read_safety(&g_rt.can_saf, 1UL) == KR_OK);
        bool pk_ok = (kr_data_read_pack(&g_rt.can_pk, 1UL) == KR_OK);
        bool cv_ok = (kr_data_read_cell_v(&g_rt.can_cv, 1UL) == KR_OK);
        bool tm_ok = (kr_data_read_temp(&g_rt.can_tm, 1UL) == KR_OK);
        bool est_ok = (kr_data_read_est(&g_rt.can_est, 1UL) == KR_OK);
        bool bal_ok = (kr_data_read_bal(&g_rt.can_bal, 1UL) == KR_OK);

        memset(&g_rt.can_in, 0, sizeof(g_rt.can_in));
        g_rt.can_in.sys_cfg = &g_rt.active_cfg;
        g_rt.can_in.safety = saf_ok ? &g_rt.can_saf : NULL;
        g_rt.can_in.pack = pk_ok ? &g_rt.can_pk : NULL;
        g_rt.can_in.cell_v = cv_ok ? &g_rt.can_cv : NULL;
        g_rt.can_in.temp = tm_ok ? &g_rt.can_tm : NULL;
        g_rt.can_in.est = est_ok ? &g_rt.can_est : NULL;
        g_rt.can_in.bal = bal_ok ? &g_rt.can_bal : NULL;
        g_rt.can_in.fw_major = 1U;
        g_rt.can_in.fw_minor = 0U;
        g_rt.can_in.fw_patch = 0U;
        g_rt.can_in.is_target_hw = g_rt.boot_cfg.is_target_hw;
        g_rt.can_in.is_sim_mode = !g_rt.boot_cfg.is_target_hw;
        {
            uint8_t afe_ok_cnt = 0U;
            uint16_t bm = g_rt.afe_diag.active_chain_bitmap;
            while (bm != 0U) {
                afe_ok_cnt += (uint8_t)(bm & 1U);
                bm >>= 1U;
            }
            g_rt.can_in.afe_valid_cnt = afe_ok_cnt;
        }
        g_rt.can_in.reset_cause = (uint8_t)kr_platform_get_reset_cause();
        g_rt.can_in.port_a_ok = g_rt.afe_diag.port_a_ok;
        g_rt.can_in.port_b_ok = g_rt.afe_diag.port_b_ok;
        g_rt.can_in.redundant_ring_intact =
            !g_rt.afe_obs.port_a_fault_latched && !g_rt.afe_obs.port_b_fault_latched;

        (void)kr_can_service_run(start_ms, &g_rt.can_in, &g_rt.can_diag);
    }

    (void)kr_sys_mon_set_lifecycle(KR_TASK_CAN_COMM,
                                   !g_rt.can_init_ok
                                       ? KR_TASK_LC_INIT_FAILED
                                       : (g_rt.can_diag.bus_off_active
                                              ? KR_TASK_LC_DEGRADED
                                              : (g_rt.can_diag.hw_ready ? KR_TASK_LC_READY_SIM : KR_TASK_LC_RUNNING_UNAVAILABLE)));

    tok.task_id = KR_TASK_CAN_COMM;
    tok.timestamp_ms = start_ms;
    tok.generation = next_tok_gen(KR_TASK_CAN_COMM);
    tok.subsystem_ready = (g_rt.can_init_ok && g_rt.can_diag.hw_ready);
    (void)kr_sys_mon_report_token(&tok);

    end_ms = kr_platform_get_time_ms();
    (void)kr_sys_mon_record_timing(KR_TASK_CAN_COMM, nominal_release_ms, start_ms, end_ms,
                                   10UL, missed_activations, stack_hwm_words, timing_valid);
}

void kr_app_rt_step_app_est(uint32_t nominal_release_ms,
                            uint32_t start_ms,
                            uint32_t missed_activations,
                            uint16_t stack_hwm_words,
                            bool timing_valid) {
    uint32_t dm_elapsed_ms = 0UL;
    kr_health_token_t tok;
    kr_status_t dm_st;
    kr_status_t eval_st = KR_ERR_NOT_INITIALIZED;
    kr_status_t saf_st;
    kr_status_t fb_st;
    uint32_t end_ms;

    dm_st = kr_data_read_safety_inputs(&g_rt.est_cv, &g_rt.est_tm, &g_rt.est_pk,
                                       5UL, &dm_elapsed_ms);
    saf_st = kr_data_read_safety(&g_rt.est_saf, 2UL);
    fb_st = kr_data_read_bal_fb(&g_rt.est_bal_fb, 2UL);

    if (g_rt.est_init_ok) {
        eval_st = kr_state_est_eval_snapshots(start_ms, &g_rt.est_cv, &g_rt.est_tm,
                                              &g_rt.est_pk, (dm_st == KR_OK), &g_rt.est_snap);
    }
    g_rt.est_eval_ok = (eval_st == KR_OK);

    if (g_rt.oplim_init_ok &&
        (kr_op_limits_eval(start_ms, &g_rt.est_cv, &g_rt.est_tm, &g_rt.est_pk,
                           (saf_st == KR_OK) ? &g_rt.est_saf : NULL,
                           g_rt.est_eval_ok ? &g_rt.est_snap : NULL,
                           &g_rt.est_lim_out) == KR_OK)) {
        g_rt.est_snap.dcl_mag_ma = g_rt.est_lim_out.dcl_ma;
        g_rt.est_snap.ccl_mag_ma = g_rt.est_lim_out.ccl_ma;
        g_rt.est_snap.dcl_limit_ma = (int32_t)g_rt.est_lim_out.dcl_ma;
        g_rt.est_snap.ccl_limit_ma = -(int32_t)g_rt.est_lim_out.ccl_ma;
        g_rt.est_snap.op_limits_state = (uint8_t)g_rt.est_lim_out.state;
        g_rt.est_snap.op_limits_valid = g_rt.est_lim_out.valid;
        g_rt.est_snap.op_limits_provenance = (uint8_t)g_rt.est_lim_out.provenance;
        g_rt.est_snap.op_limits_eval_ms = g_rt.est_lim_out.eval_timestamp_ms;
        g_rt.est_snap.dcl_reason = (uint8_t)g_rt.est_lim_out.dcl_reason;
        g_rt.est_snap.ccl_reason = (uint8_t)g_rt.est_lim_out.ccl_reason;
        g_rt.est_snap.dcl_limiting_ch = g_rt.est_lim_out.dcl_limiting_ch;
        g_rt.est_snap.ccl_limiting_ch = g_rt.est_lim_out.ccl_limiting_ch;
        g_rt.est_snap.dcl_inhibited = g_rt.est_lim_out.dcl_inhibited;
        g_rt.est_snap.ccl_inhibited = g_rt.est_lim_out.ccl_inhibited;
        g_rt.est_snap.op_limits_inhibit_reason = (uint8_t)g_rt.est_lim_out.inhibit_reason;
    }

    if (g_rt.est_eval_ok) {
        (void)kr_data_publish_est(&g_rt.est_snap, 5UL);
    }

    if (g_rt.bal_init_ok &&
        (kr_bal_eval(start_ms, &g_rt.est_cv, &g_rt.est_tm, &g_rt.est_pk,
                     (saf_st == KR_OK) ? &g_rt.est_saf : NULL,
                     (fb_st == KR_OK) ? &g_rt.est_bal_fb : NULL,
                     &g_rt.est_bal_snap, &g_rt.est_bal_req, NULL) == KR_OK)) {
        (void)kr_data_publish_bal(&g_rt.est_bal_snap, 2UL);
        if (g_rt.est_bal_req.valid) {
            (void)kr_data_publish_bal_req(&g_rt.est_bal_req, 2UL);
        }
    }

    tok.task_id = KR_TASK_APP_EST;
    tok.timestamp_ms = start_ms;
    tok.generation = next_tok_gen(KR_TASK_APP_EST);
    tok.subsystem_ready = (g_rt.est_init_ok && g_rt.oplim_init_ok && g_rt.bal_init_ok && g_rt.est_eval_ok);
    (void)kr_sys_mon_report_token(&tok);

    end_ms = kr_platform_get_time_ms();
    (void)kr_sys_mon_record_timing(KR_TASK_APP_EST, nominal_release_ms, start_ms, end_ms,
                                   100UL, missed_activations, stack_hwm_words, timing_valid);
}

void kr_app_rt_step_diag_log(uint32_t nominal_release_ms,
                             uint32_t start_ms,
                             uint32_t missed_activations,
                             uint16_t stack_hwm_words,
                             bool timing_valid) {
    kr_health_token_t tok;
    uint32_t end_ms;

    if (g_rt.diag_init_ok) {
        (void)kr_diag_log_step(start_ms, g_rt.can_init_ok, &g_rt.diag_stats);
    }

    tok.task_id = KR_TASK_DIAG_LOG;
    tok.timestamp_ms = start_ms;
    tok.generation = next_tok_gen(KR_TASK_DIAG_LOG);
    tok.subsystem_ready = g_rt.diag_init_ok;
    (void)kr_sys_mon_report_token(&tok);

    end_ms = kr_platform_get_time_ms();
    (void)kr_sys_mon_record_timing(KR_TASK_DIAG_LOG, nominal_release_ms, start_ms, end_ms,
                                   200UL, missed_activations, stack_hwm_words, timing_valid);
}

const kr_cfg_bundle_t *kr_app_rt_get_active_cfg(void) {
    if (!g_rt.initialized) {
        return NULL;
    }
    return &g_rt.active_cfg;
}

kr_status_t kr_app_rt_get_state(kr_app_rt_state_t *state_out) {
    uint32_t cs;
    if (state_out == NULL) {
        return KR_ERR_INVALID_ARG;
    }
    cs = kr_platform_enter_critical();
    memset(state_out, 0, sizeof(*state_out));
    state_out->boot_stage = g_rt.boot_stage;
    state_out->initialized = g_rt.initialized;
    state_out->is_target_hw = g_rt.boot_cfg.is_target_hw;
    state_out->cfg_valid = g_rt.cfg_valid;
    state_out->allow_physical_outputs = g_rt.allow_physical_outputs;
    state_out->partial_init_failure = g_rt.partial_init_failure;
    state_out->safety_init_ok = g_rt.safety_init_ok;
    state_out->afe_init_ok = g_rt.afe_init_ok;
    state_out->can_init_ok = g_rt.can_init_ok;
    state_out->est_init_ok = g_rt.est_init_ok;
    state_out->bal_init_ok = g_rt.bal_init_ok;
    state_out->oplim_init_ok = g_rt.oplim_init_ok;
    state_out->diag_init_ok = g_rt.diag_init_ok;
    state_out->self_test_passed = g_rt.self_test_passed;
    state_out->cfg_crc32 = g_rt.active_cfg.crc32;
    state_out->sys_mon_summary = g_rt.sys_mon_sum;
    state_out->diag_stats = g_rt.diag_stats;
    state_out->can_diag = g_rt.can_diag;
    state_out->last_safety = g_rt.sup_snap;
    kr_platform_exit_critical(cs);
    return KR_OK;
}
