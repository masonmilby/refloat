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
#include "agr_pitch_ring.h"
#include "conf/datatypes.h"
#include "imu.h"
#include "motor_data.h"
#include "time.h"

#include <stdbool.h>
#include <stdint.h>

#define AGR_FRAME_DLC 4
// Four deep against the 500 Hz main loop: 250 Hz is a sample every two ticks and 1 kHz two
// a tick, and drain_ring empties the ring every tick, so consumption is lossless at either.
#define AGR_RX_RING 4
// A constant, not a config param: a property of the pipeline that nobody tunes.
#define AGR_STALE_MS 50.0f

typedef struct {
    uint16_t range_mm;
    uint8_t counter;
    time_t rx_tick;
} AgrRawSample;

typedef struct {
    // One writer, one reader: agr_handle_can_frame appends from the CAN callback, drain_ring
    // reads through its own cursor. A torn read costs one sample the stream replaces within
    // milliseconds, so the ring takes no lock and the callback never blocks.
    volatile AgrRawSample rx_nose[AGR_RX_RING], rx_tail[AGR_RX_RING];
    volatile uint8_t rx_nose_head, rx_tail_head;
    uint8_t rx_nose_rd, rx_tail_rd;
    volatile time_t last_rx_nose_tick, last_rx_tail_tick;
    uint8_t last_counter_nose, last_counter_tail;
    uint32_t can_loss_count;

    AgrPitchRing pitch_ring;
    AgrChordCal cal;
    AgrTuning tuning;
    AgrPairTrust trust;
    AgrSpatialFilter sfilt;

    float r_nose_m, r_tail_m;
    float lag_ticks;
    uint32_t timeout_ticks;
    float last_distance;
    bool have_distance;
    float range_ceiling_m;

    bool cal_running;
    AgrCalState cal_state;
    AgrCalFit cal_fit;

    float q_deg, gamma_f_deg, c_nose_m, c_tail_m, sum_resid_m;
    float gates_f, setpoint;
    float node_nose_status, node_nose_gate_pct, node_nose_sat, node_nose_temp_c, node_nose_cfg_crc;
    float node_tail_status, node_tail_gate_pct, node_tail_sat, node_tail_temp_c, node_tail_cfg_crc;
} AGR;

void agr_init(AGR *agr);
void agr_reset(AGR *agr);
void agr_configure(AGR *agr, const RefloatConfig *config, float frequency);
void agr_update(AGR *agr, const MotorData *motor, const IMU *imu, const Time *time, float dt);
void agr_winddown(AGR *agr);
bool agr_handle_can_frame(AGR *agr, uint16_t sid_offset, const uint8_t *data, uint8_t len);
void agr_handle_health_frame(AGR *agr, bool nose, const uint8_t *data, uint8_t len);
