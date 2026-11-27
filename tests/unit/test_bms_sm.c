// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file test_bms_sm.c
 * @brief Complete 9-state, permitted, prohibited, timeout & precedence FSM tests.
 */

#include "unity.h"
#include "kr_bms_sm.h"

#include <string.h>

void setUp(void) {
}

void tearDown(void) {
}

void test_bms_sm_full_lifecycle_transitions_and_permissions(void) {
    kr_bms_sm_output_t out;
    kr_bms_sm_input_t in;

    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_bms_sm_init(NULL));
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bms_sm_init(&out));
    TEST_ASSERT_EQUAL_INT(KR_STATE_BOOT, out.state);
    TEST_ASSERT_FALSE(out.logical_ams_in_permitted);
    TEST_ASSERT_FALSE(out.balancing_permitted);

    memset(&in, 0, sizeof(in));
    in.now_ms = 10UL;
    in.cfg_struct_valid = true;
    in.hw_outputs_authorized = true;
    TEST_ASSERT_EQUAL_INT(KR_ERR_INVALID_ARG, kr_bms_sm_step(NULL, &out));

    /* BOOT -> INITIALIZATION -> SELF_TEST */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bms_sm_step(&in, &out));
    TEST_ASSERT_EQUAL_INT(KR_STATE_INITIALIZATION, out.state);
    TEST_ASSERT_FALSE(out.logical_ams_in_permitted);

    in.now_ms = 20UL;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bms_sm_step(&in, &out));
    TEST_ASSERT_EQUAL_INT(KR_STATE_SELF_TEST, out.state);
    TEST_ASSERT_FALSE(out.logical_ams_in_permitted);

    /* SELF_TEST -> READY -> MONITORING -> CHARGING -> READY -> SHUTDOWN */
    in.now_ms = 50UL;
    in.self_test_passed = true;
    in.first_valid_full_scan = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bms_sm_step(&in, &out));
    TEST_ASSERT_EQUAL_INT(KR_STATE_READY, out.state);
    TEST_ASSERT_TRUE(out.logical_ams_in_permitted);
    TEST_ASSERT_FALSE(out.balancing_permitted); /* Inhibited by base safety FSM */

    in.now_ms = 60UL;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bms_sm_step(&in, &out));
    TEST_ASSERT_EQUAL_INT(KR_STATE_MONITORING, out.state);
    TEST_ASSERT_TRUE(out.logical_ams_in_permitted);

    in.now_ms = 70UL;
    in.charger_present = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bms_sm_step(&in, &out));
    TEST_ASSERT_EQUAL_INT(KR_STATE_CHARGING, out.state);
    TEST_ASSERT_TRUE(out.charging_active);

    in.now_ms = 80UL;
    in.charger_present = false;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bms_sm_step(&in, &out));
    TEST_ASSERT_EQUAL_INT(KR_STATE_READY, out.state);
    TEST_ASSERT_FALSE(out.charging_active);

    in.now_ms = 90UL;
    in.shutdown_requested = true;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bms_sm_step(&in, &out));
    TEST_ASSERT_EQUAL_INT(KR_STATE_SHUTDOWN, out.state);
    TEST_ASSERT_FALSE(out.logical_ams_in_permitted);

    /* SHUTDOWN is terminal even if shutdown_requested drops */
    in.now_ms = 100UL;
    in.shutdown_requested = false;
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bms_sm_step(&in, &out));
    TEST_ASSERT_EQUAL_INT(KR_STATE_SHUTDOWN, out.state);
}

void test_bms_sm_unauthorized_timeout_precedence_and_non_clearable_latch(void) {
    kr_bms_sm_output_t out;
    kr_bms_sm_input_t in;

    /* 1. Unverified HW -> MONITORING_NOT_AUTHORIZED cannot promote to READY */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bms_sm_init(&out));
    memset(&in, 0, sizeof(in));
    in.cfg_struct_valid = true;
    in.hw_outputs_authorized = false;
    (void)kr_bms_sm_step(&in, &out); /* INIT */
    (void)kr_bms_sm_step(&in, &out); /* SELF_TEST */
    in.self_test_passed = true;
    in.first_valid_full_scan = true;
    in.now_ms = 50UL;
    (void)kr_bms_sm_step(&in, &out);
    TEST_ASSERT_EQUAL_INT(KR_STATE_MONITORING_NOT_AUTHORIZED, out.state);
    TEST_ASSERT_FALSE(out.logical_ams_in_permitted);

    in.hw_outputs_authorized = true; /* Runtime promotion prohibited */
    (void)kr_bms_sm_step(&in, &out);
    TEST_ASSERT_EQUAL_INT(KR_STATE_MONITORING_NOT_AUTHORIZED, out.state);

    /* Simultaneous fault + shutdown -> FAULT_LATCHED wins */
    in.critical_fault_active = true;
    in.shutdown_requested = true;
    (void)kr_bms_sm_step(&in, &out);
    TEST_ASSERT_EQUAL_INT(KR_STATE_FAULT_LATCHED, out.state);

    /* FAULT_LATCHED cannot recover back to READY even when fault drops */
    in.critical_fault_active = false;
    in.shutdown_requested = false;
    (void)kr_bms_sm_step(&in, &out);
    TEST_ASSERT_EQUAL_INT(KR_STATE_FAULT_LATCHED, out.state);
    TEST_ASSERT_FALSE(out.logical_ams_in_permitted);

    /* Orderly shutdown out of FAULT_LATCHED allowed only on shutdown_requested */
    in.shutdown_requested = true;
    (void)kr_bms_sm_step(&in, &out);
    TEST_ASSERT_EQUAL_INT(KR_STATE_SHUTDOWN, out.state);

    /* 2. SELF_TEST timeout (> 1000 ms across rollover) triggers FAULT_LATCHED */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bms_sm_init(&out));
    memset(&in, 0, sizeof(in));
    in.now_ms = 0xFFFFFF00UL;
    in.cfg_struct_valid = true;
    (void)kr_bms_sm_step(&in, &out); /* INIT */
    in.now_ms = 0xFFFFFF10UL;
    (void)kr_bms_sm_step(&in, &out); /* SELF_TEST entry = 0xFFFFFF10 */
    TEST_ASSERT_EQUAL_INT(KR_STATE_SELF_TEST, out.state);
    in.now_ms = (uint32_t)(UINT32_C(0xFFFFFF10) + UINT32_C(1001));
    (void)kr_bms_sm_step(&in, &out);
    TEST_ASSERT_EQUAL_INT(KR_STATE_FAULT_LATCHED, out.state);

    /* 3. INITIALIZATION with invalid cfg triggers FAULT_LATCHED immediately */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bms_sm_init(&out));
    memset(&in, 0, sizeof(in));
    in.cfg_struct_valid = false;
    (void)kr_bms_sm_step(&in, &out); /* INIT */
    (void)kr_bms_sm_step(&in, &out); /* FAULT_LATCHED */
    TEST_ASSERT_EQUAL_INT(KR_STATE_FAULT_LATCHED, out.state);
}

void test_bms_sm_remaining_shutdown_and_fault_transitions(void) {
    kr_bms_sm_output_t out;
    kr_bms_sm_input_t in;

    /* INITIALIZATION -> SHUTDOWN */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bms_sm_init(&out));
    memset(&in, 0, sizeof(in));
    in.cfg_struct_valid = true;
    (void)kr_bms_sm_step(&in, &out); /* INIT */
    in.shutdown_requested = true;
    (void)kr_bms_sm_step(&in, &out);
    TEST_ASSERT_EQUAL_INT(KR_STATE_SHUTDOWN, out.state);

    /* SELF_TEST -> SHUTDOWN */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bms_sm_init(&out));
    memset(&in, 0, sizeof(in));
    in.cfg_struct_valid = true;
    (void)kr_bms_sm_step(&in, &out); /* INIT */
    (void)kr_bms_sm_step(&in, &out); /* SELF_TEST */
    in.shutdown_requested = true;
    (void)kr_bms_sm_step(&in, &out);
    TEST_ASSERT_EQUAL_INT(KR_STATE_SHUTDOWN, out.state);

    /* MONITORING_NOT_AUTHORIZED -> SHUTDOWN */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bms_sm_init(&out));
    memset(&in, 0, sizeof(in));
    in.cfg_struct_valid = true;
    in.self_test_passed = true;
    in.first_valid_full_scan = true;
    (void)kr_bms_sm_step(&in, &out);
    (void)kr_bms_sm_step(&in, &out);
    (void)kr_bms_sm_step(&in, &out);
    TEST_ASSERT_EQUAL_INT(KR_STATE_MONITORING_NOT_AUTHORIZED, out.state);
    in.shutdown_requested = true;
    (void)kr_bms_sm_step(&in, &out);
    TEST_ASSERT_EQUAL_INT(KR_STATE_SHUTDOWN, out.state);

    /* READY -> CHARGING -> SHUTDOWN, plus READY -> FAULT_LATCHED & MONITORING -> SHUTDOWN */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bms_sm_init(&out));
    memset(&in, 0, sizeof(in));
    in.cfg_struct_valid = true;
    in.hw_outputs_authorized = true;
    in.self_test_passed = true;
    in.first_valid_full_scan = true;
    (void)kr_bms_sm_step(&in, &out);
    (void)kr_bms_sm_step(&in, &out);
    (void)kr_bms_sm_step(&in, &out);
    TEST_ASSERT_EQUAL_INT(KR_STATE_READY, out.state);
    in.charger_present = true;
    (void)kr_bms_sm_step(&in, &out);
    TEST_ASSERT_EQUAL_INT(KR_STATE_CHARGING, out.state);
    in.shutdown_requested = true;
    (void)kr_bms_sm_step(&in, &out);
    TEST_ASSERT_EQUAL_INT(KR_STATE_SHUTDOWN, out.state);

    /* READY -> FAULT_LATCHED and CHARGING -> FAULT_LATCHED */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bms_sm_init(&out));
    memset(&in, 0, sizeof(in));
    in.cfg_struct_valid = true;
    in.hw_outputs_authorized = true;
    in.self_test_passed = true;
    in.first_valid_full_scan = true;
    (void)kr_bms_sm_step(&in, &out);
    (void)kr_bms_sm_step(&in, &out);
    (void)kr_bms_sm_step(&in, &out);
    in.critical_fault_active = true;
    (void)kr_bms_sm_step(&in, &out);
    TEST_ASSERT_EQUAL_INT(KR_STATE_FAULT_LATCHED, out.state);

    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bms_sm_init(&out));
    memset(&in, 0, sizeof(in));
    in.cfg_struct_valid = true;
    in.hw_outputs_authorized = true;
    in.self_test_passed = true;
    in.first_valid_full_scan = true;
    (void)kr_bms_sm_step(&in, &out);
    (void)kr_bms_sm_step(&in, &out);
    (void)kr_bms_sm_step(&in, &out);
    in.charger_present = true;
    (void)kr_bms_sm_step(&in, &out);
    in.critical_fault_active = true;
    (void)kr_bms_sm_step(&in, &out);
    TEST_ASSERT_EQUAL_INT(KR_STATE_FAULT_LATCHED, out.state);

    /* MONITORING -> SHUTDOWN */
    TEST_ASSERT_EQUAL_INT(KR_OK, kr_bms_sm_init(&out));
    memset(&in, 0, sizeof(in));
    in.cfg_struct_valid = true;
    in.hw_outputs_authorized = true;
    in.self_test_passed = true;
    in.first_valid_full_scan = true;
    (void)kr_bms_sm_step(&in, &out);
    (void)kr_bms_sm_step(&in, &out);
    (void)kr_bms_sm_step(&in, &out);
    (void)kr_bms_sm_step(&in, &out);
    TEST_ASSERT_EQUAL_INT(KR_STATE_MONITORING, out.state);
    in.shutdown_requested = true;
    (void)kr_bms_sm_step(&in, &out);
    TEST_ASSERT_EQUAL_INT(KR_STATE_SHUTDOWN, out.state);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_bms_sm_full_lifecycle_transitions_and_permissions);
    RUN_TEST(test_bms_sm_unauthorized_timeout_precedence_and_non_clearable_latch);
    RUN_TEST(test_bms_sm_remaining_shutdown_and_fault_transitions);
    return UNITY_END();
}
