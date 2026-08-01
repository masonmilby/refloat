// Copyright 2026 Mason Milburn
//
// This file is part of the Refloat VESC package.
//
// Refloat VESC package is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by the
// Free Software Foundation, either version 3 of the License, or (at your
// option) any later version.
//
// Refloat VESC package is distributed in the hope that it will be useful, but
// WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY
// or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
// more details.
//
// You should have received a copy of the GNU General Public License along with
// this program. If not, see <http://www.gnu.org/licenses/>.

#pragma once

#include "agr_cal_core.h"
#include "agr_chord.h"
#include "agr_control.h"
#include "agr_geometry.h"
#include "conf/datatypes.h"
#include "imu.h"
#include "motor_data.h"
#include "time.h"

#include <stdbool.h>
#include <stdint.h>

#define AGR_FRAME_DLC 4
#define AGR_RX_RING 4
#define AGR_STALE_MS 50.0f

typedef struct {
    uint16_t range_mm;
    uint8_t strength;
    uint8_t counter;
    time_t rx_tick;
} AgrRawSample;

typedef struct {
    volatile AgrRawSample rx_f[AGR_RX_RING], rx_r[AGR_RX_RING];
    volatile uint8_t rx_f_head, rx_r_head;
    uint8_t rx_f_tail, rx_r_tail;
    volatile time_t last_rx_f_tick, last_rx_r_tick;
    uint8_t last_counter_f, last_counter_r;
    uint32_t can_loss_count;

    AgrPitchRing pitch_ring;
    AgrChordCal cal;
    AgrTuning tuning;
    AgrPairTrust trust;
    AgrSpatialFilter sfilt;

    float r_f_m, r_r_m;  // newest sane range per side, held between samples
    float lag_ticks;
    uint32_t timeout_ticks;
    float last_distance;
    bool have_distance;
    float range_ceiling_m;

    bool cal_running;
    AgrCalState cal_state;
    AgrCalFit cal_fit;

    // telemetry mirrors
    float q_deg, gamma_f_deg, c_f_m, c_r_m, sum_resid_m;
    float gates_f, setpoint;
    float node_status, node_gate_pct, node_sat, node_temp_c, node_cfg_crc;
} AGR;

void agr_init(AGR *agr);
void agr_reset(AGR *agr);
void agr_configure(AGR *agr, const RefloatConfig *config, float frequency);
void agr_update(
    AGR *agr,
    const MotorData *motor,
    const IMU *imu,
    const Time *time,
    const RefloatConfig *config,
    float dt
);
void agr_winddown(AGR *agr);
bool agr_handle_can_frame(AGR *agr, uint16_t sid_offset, const uint8_t *data, uint8_t len);
void agr_handle_health_frame(AGR *agr, const uint8_t *data, uint8_t len);
