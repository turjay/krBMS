// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Türkay Kurtaran
/**
 * @file kr_adi_emulator.h
 * @brief Deterministic Host-Only Virtual ADI Daisy-Chain Emulator & Fault Injector.
 *
 * STRICTLY EXCLUDED from all ARM STM32G473 builds.
 * Uses an independent clean-room PEC-15/PEC-10 engine (separate from `kr_adi_proto.c`)
 * to eliminate circular self-testing.
 */

#ifndef KR_ADI_EMULATOR_H
#define KR_ADI_EMULATOR_H

#include "kr_adi_chain.h"
#include "kr_platform_host.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Per-virtual-device register, ADC, power, and timing state. */
typedef struct {
    kr_adi_variant_t variant;
    uint8_t cfga[KR_ADI_REG_GROUP_BYTES];
    uint8_t cfgb[KR_ADI_REG_GROUP_BYTES];
    uint8_t sid[KR_ADI_REG_GROUP_BYTES];
    int16_t cell_raw[KR_6830B_CELL_CHANNELS];
    int16_t cell_snap[KR_6830B_CELL_CHANNELS];
    int16_t s_cell_raw[KR_6830B_CELL_CHANNELS];
    int16_t ow_pup_delta_raw[KR_6830B_CELL_CHANNELS];
    uint8_t last_adcv_ow;
    int16_t gpio_raw[KR_6830B_AUX_CHANNELS];
    int16_t vref2_raw;
    int16_t itmp_raw;
    int32_t i1_2950_raw;
    int16_t vb1_2950_raw;
    uint8_t ccnt;
    bool sleeping;
    bool snapped;
    bool muted;
    bool conv_in_progress;
    uint32_t conv_done_us;
    uint32_t last_wake_us;
} kr_adi_emu_dev_t;

/** @brief Comprehensive 23+ fault-injection controls for verification. */
typedef struct {
    bool port_a_broken;              /**< Link broken on Port A (returns all 0xFF). */
    bool port_b_broken;              /**< Link broken on Port B (returns all 0xFF). */
    int8_t partial_break_after_idx;  /**< >=0: break between wire index k and k+1 (-1=disabled). */
    uint16_t missing_dev_mask;       /**< Bit d=1: device d absent / unresponsive tail. */
    uint16_t bad_resp_pec_mask;      /**< Bit d=1: flip bits in device d DPEC10 (one-shot or latched). */
    bool bad_resp_pec_persistent;
    uint16_t bad_ccnt_mask;          /**< Bit d=1: override device d CCNT with `forced_ccnt`. */
    uint8_t forced_ccnt;
    bool force_all_ff_resp;          /**< Force entire MISO buffer = 0xFF (disconnected bus). */
    bool force_all_zero_resp;        /**< Force entire MISO buffer = 0x00 (shorted MISO). */
    bool force_spi_timeout;          /**< Return KR_ERR_TIMEOUT from SPI backend. */
    uint32_t spi_extra_delay_us;     /**< Advance virtual clock during transfer (delayed/timeout). */
    bool force_dma_error;            /**< Set DMA error flags in spi_get_status & return HW_FAULT. */
    uint16_t duplicate_sid_mask;     /**< Devices with bit set share identical SID (stuck echo). */
    uint16_t unexpected_sid_mask;    /**< Corrupt SIDR1[6:1] device code on marked devices. */
    uint16_t cfg_mismatch_mask;      /**< Corrupt CFGA/B byte 0 on readback for marked devices. */
    bool force_sleep_on_next_idle;   /**< Transition devices to sleep state immediately. */
    uint16_t trigger_reset_mask;     /**< Reset marked device(s) on next SPI transaction. */
    uint16_t truncated_slot_mask;    /**< Zero/truncate slots from marked device onward. */
    uint16_t stuck_dcc_mask[KR_ADI_CHAIN_MAX_DEVICES]; /**< Sticky/unintended DCC bits on RDCFGB. */
    uint16_t ignore_wrcfgb_dcc_mask; /**< Ignore DCC bytes 4..5 on WRCFGB (cmd not achieved). */
    uint32_t cmd_rx_bad_pec_count;   /**< Incremented whenever host sends bad CMD PEC-15. */
    uint32_t total_bus_xfers;
    uint32_t abort_count;
} kr_adi_emu_faults_t;

/** @brief Virtual ADI daisy-chain emulator instance. */
typedef struct {
    bool initialized;
    kr_spi_bus_id_t port_a_bus;
    kr_spi_bus_id_t port_b_bus;
    uint8_t dev_count;
    uint32_t conv_duration_us;
    uint32_t t_sleep_idle_us;
    kr_adi_emu_dev_t devs[KR_ADI_CHAIN_MAX_DEVICES];
    kr_adi_emu_faults_t faults;
    kr_spi_bus_status_t bus_status[KR_SPI_BUS_COUNT];
} kr_adi_emu_t;

/** @brief Reset & initialize emulator for a homogeneous `dev_count x ADBMS6830B` chain or mixed. */
void kr_adi_emu_init(kr_adi_emu_t *emu,
                     uint8_t dev_count,
                     const kr_adi_variant_t *variants_opt,
                     kr_spi_bus_id_t port_a_bus,
                     kr_spi_bus_id_t port_b_bus);

/** @brief Attach emulator as active `kr_platform_spi_*` backend on HOST. */
void kr_adi_emu_attach(kr_adi_emu_t *emu);

/** @brief Populate deterministic synthetic 130s4p cell voltages around `base_uv` + linear step. */
void kr_adi_emu_set_synthetic_pack(kr_adi_emu_t *emu, int32_t base_uv, int32_t step_uv);

/** @brief Set one virtual channel's raw 16-bit code directly (e.g., `0x8000` sentinel or OOR). */
void kr_adi_emu_set_cell_raw(kr_adi_emu_t *emu, uint8_t dev_idx, uint8_t ch, int16_t raw_val);

/** @brief Manually force power-on/unexpected reset state on one virtual IC. */
void kr_adi_emu_reset_device(kr_adi_emu_t *emu, uint8_t dev_idx);

/** @brief Clear all injected fault hooks cleanly. */
void kr_adi_emu_clear_faults(kr_adi_emu_t *emu);

#ifdef __cplusplus
}
#endif

#endif /* KR_ADI_EMULATOR_H */
