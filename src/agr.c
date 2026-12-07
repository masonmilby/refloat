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

#include "agr.h"

#include "agr_math.h"
#include "conf/buffer.h"

#include <math.h>

// ------------------------------------------------------------------
// Configure-time derivations
// ------------------------------------------------------------------

static float side_ceiling_m(float theta_rad, float flat_range_m, float angle_limit_toward_deg) {
    float angle = theta_rad - angle_limit_toward_deg * AGR_DEG2RAD;
    if (angle < AGR_MIN_DEPRESSION_RAD) {
        angle = AGR_MIN_DEPRESSION_RAD;
    }
    return flat_range_m * sinf(theta_rad) / sinf(angle);
}

void agr_init(AGR *agr) {
    agr->rx_nose_head = 0;
    agr->rx_nose_rd = 0;
    agr->rx_tail_head = 0;
    agr->rx_tail_rd = 0;
    agr->last_rx_nose_tick = 0;
    agr->last_rx_tail_tick = 0;
    agr->last_counter_nose = 0;
    agr->last_counter_tail = 0;
    agr->can_loss_count = 0;
    agr_pitch_ring_init(&agr->pitch_ring);
    agr->have_distance = false;
    agr->last_distance = 0.0f;
    agr->cal_running = false;
    agr_cal_init(&agr->cal_state);
    agr->cal_fit = (AgrCalFit){0};
    agr->node_nose_status = 0.0f;
    agr->node_nose_gate_pct = 0.0f;
    agr->node_nose_sat = 0.0f;
    agr->node_nose_temp_c = 0.0f;
    agr->node_nose_cfg_crc = 0.0f;
    agr->node_tail_status = 0.0f;
    agr->node_tail_gate_pct = 0.0f;
    agr->node_tail_sat = 0.0f;
    agr->node_tail_temp_c = 0.0f;
    agr->node_tail_cfg_crc = 0.0f;
    agr_reset(agr);
}

void agr_reset(AGR *agr) {
    agr_ptrust_init(&agr->trust);
    agr_sfilt_init(&agr->sfilt);
    agr->r_nose_m = NAN;
    agr->r_tail_m = NAN;
    agr->q_deg = 0.0f;
    agr->gamma_f_deg = 0.0f;
    agr->c_nose_m = 0.0f;
    agr->c_tail_m = 0.0f;
    agr->sum_resid_m = 0.0f;
    agr->gates_f = 0.0f;
    agr->setpoint = 0.0f;
}

void agr_configure(AGR *agr, const RefloatConfig *config, float frequency) {
    // Config written from the firmware side (agr_cal apply, EEPROM) bypasses the package
    // XML's range validation, so every value is clamped here.
    float strength = config->agr_strength;
    agr->tuning.strength = strength > 0.0f ? (strength < 2.0f ? strength : 2.0f) : 0.0f;

    float filter_m = config->agr_filter_m;
    agr->tuning.filter_m = filter_m > 0.0f ? (filter_m < 10.0f ? filter_m : 10.0f) : 0.0f;

    float deadzone = config->agr_deadzone_deg;
    agr->tuning.deadzone_deg = deadzone > 0.0f ? (deadzone < 5.0f ? deadzone : 5.0f) : 0.0f;

    float angle_limit_up = config->agr_angle_limit_up_deg;
    agr->tuning.angle_limit_up_deg =
        angle_limit_up > 0.0f ? (angle_limit_up < 15.0f ? angle_limit_up : 15.0f) : 0.0f;

    float angle_limit_down = config->agr_angle_limit_down_deg;
    agr->tuning.angle_limit_down_deg =
        angle_limit_down > 0.0f ? (angle_limit_down < 15.0f ? angle_limit_down : 15.0f) : 0.0f;

    float slew_max = config->agr_slew_max_deg_s;
    agr->tuning.slew_max_deg_s = slew_max > 1.0f ? (slew_max < 30.0f ? slew_max : 30.0f) : 1.0f;

    float clear_min_nose_cm = config->agr_clear_min_nose_cm;
    clear_min_nose_cm =
        clear_min_nose_cm > 0.0f ? (clear_min_nose_cm < 30.0f ? clear_min_nose_cm : 30.0f) : 0.0f;
    agr->tuning.clear_min_nose_m = clear_min_nose_cm * 0.01f;

    float clear_min_tail_cm = config->agr_clear_min_tail_cm;
    clear_min_tail_cm =
        clear_min_tail_cm > 0.0f ? (clear_min_tail_cm < 30.0f ? clear_min_tail_cm : 30.0f) : 0.0f;
    agr->tuning.clear_min_tail_m = clear_min_tail_cm * 0.01f;

    // zero, gain, sum_ref and the mount angles test isfinite so NaN lands inert (on zero, or on
    // the CAD mount), never on a clamp bound, which is itself an active, wrong value.
    float zero_mm = config->agr_cal_zero_mm;
    float zero_mm_c = isfinite(zero_mm)
        ? (zero_mm > -500.0f ? (zero_mm < 500.0f ? zero_mm : 500.0f) : -500.0f)
        : 0.0f;
    agr->cal.zero_m = zero_mm_c * 0.001f;

    float gain = config->agr_cal_gain_deg_m;
    agr->cal.gain_deg_per_m =
        isfinite(gain) ? (gain > 0.0f ? (gain < 50.0f ? gain : 50.0f) : 0.0f) : 0.0f;

    float sum_ref_mm = config->agr_cal_sum_ref_mm;
    float sum_ref_mm_c = isfinite(sum_ref_mm)
        ? (sum_ref_mm > 0.0f ? (sum_ref_mm < 3000.0f ? sum_ref_mm : 3000.0f) : 0.0f)
        : 0.0f;
    agr->cal.sum_ref_m = sum_ref_mm_c * 0.001f;

    // An uncalibrated board never tracks: with zero gain q is zero and the grade is raw deck
    // pitch. The calibration bit holds trust off; a zero sum_ref beside it also keeps the pair
    // gate refusing, but only while the two ranges sum past its band.
    if (agr->cal.gain_deg_per_m <= 0.0f) {
        agr->cal.sum_ref_m = 0.0f;
    }

    // 20 degrees is the CAD mount: it clears a 25 % descent at the nose-down limit with a
    // tenfold return margin on dark ground and re-acquires from a full fade there, while the
    // ratchet's clearance floor stays readable above the blind zone. Against 13 degrees it
    // costs 37 ms of lead at 15 mph. The 20.0f fallbacks retype settings.xml's
    // agr_mount_angle_*_deg default, which the host suite cannot read.
    float angle_nose = config->agr_mount_angle_nose_deg;
    float angle_nose_c = isfinite(angle_nose)
        ? (angle_nose > 5.0f ? (angle_nose < 45.0f ? angle_nose : 45.0f) : 5.0f)
        : 20.0f;
    agr->cal.theta_nose_rad = angle_nose_c * AGR_DEG2RAD;

    float angle_tail = config->agr_mount_angle_tail_deg;
    float angle_tail_c = isfinite(angle_tail)
        ? (angle_tail > 5.0f ? (angle_tail < 45.0f ? angle_tail : 45.0f) : 5.0f)
        : 20.0f;
    agr->cal.theta_tail_rad = angle_tail_c * AGR_DEG2RAD;

    float lag_ms = config->agr_cal_lag_ms;
    lag_ms = lag_ms > 0.0f ? (lag_ms < 60.0f ? lag_ms : 60.0f) : 0.0f;
    agr->lag_ticks = lag_ms * frequency / 1000.0f;
    agr->timeout_ticks = (uint32_t) (AGR_STALE_MS * 0.001f * (float) SYSTEM_TICK_RATE_HZ);

    float flat_half = agr->cal.sum_ref_m * 0.5f;
    float ceil_nose =
        side_ceiling_m(agr->cal.theta_nose_rad, flat_half, agr->tuning.angle_limit_up_deg);
    float ceil_tail =
        side_ceiling_m(agr->cal.theta_tail_rad, flat_half, agr->tuning.angle_limit_down_deg);
    agr->range_ceiling_m = (ceil_nose > ceil_tail ? ceil_nose : ceil_tail) + 1.0f;
}

// ------------------------------------------------------------------
// CAN ingestion
// ------------------------------------------------------------------

// The byte layout retypes esp_tof's canproto_pack_range; the CAN wire is the two halves' only
// coupling, so a change to it is a flag day for node and board together.
bool agr_handle_can_frame(AGR *agr, uint16_t sid_offset, const uint8_t *data, uint8_t len) {
    if (len < AGR_FRAME_DLC) {
        return false;
    }
    int32_t ind = 0;
    AgrRawSample s;
    s.range_mm = buffer_get_uint16(data, &ind);
    // Byte 2, strength, is never read: dark and wet surfaces drop it globally, and a weak but
    // real return only carries more noise, which the filter absorbs.
    s.counter = data[ind + 1];
    s.rx_tick = vesc_system_time_ticks();

    if (sid_offset == 0) {
        uint8_t next = (uint8_t) ((agr->rx_nose_head + 1) % AGR_RX_RING);
        agr->rx_nose[next] = s;
        agr->rx_nose_head = next;
        agr->last_rx_nose_tick = s.rx_tick;
        return true;
    }
    if (sid_offset == 1) {
        uint8_t next = (uint8_t) ((agr->rx_tail_head + 1) % AGR_RX_RING);
        agr->rx_tail[next] = s;
        agr->rx_tail_head = next;
        agr->last_rx_tail_tick = s.rx_tick;
        return true;
    }
    return false;
}

// The byte layout retypes esp_tof's canproto_pack_health.
// Diagnostics only: the control response is the same whether the node or its sensor is down,
// so nothing in the control path reads these mirrors.
void agr_handle_health_frame(AGR *agr, bool nose, const uint8_t *data, uint8_t len) {
    if (len < 7) {
        return;
    }
    if (nose) {
        agr->node_nose_status = (float) data[0];
        agr->node_nose_gate_pct = (float) data[1];
        agr->node_nose_sat = (float) data[2];
        agr->node_nose_temp_c = (float) data[4] - 64.0f;
        agr->node_nose_cfg_crc = (float) data[6];
    } else {
        agr->node_tail_status = (float) data[0];
        agr->node_tail_gate_pct = (float) data[1];
        agr->node_tail_sat = (float) data[2];
        agr->node_tail_temp_c = (float) data[4] - 64.0f;
        agr->node_tail_cfg_crc = (float) data[6];
    }
}

// ------------------------------------------------------------------
// The tick
// ------------------------------------------------------------------

static float drain_ring(AGR *agr, bool nose, float pitch_lagged_rad) {
    volatile AgrRawSample *rx = nose ? agr->rx_nose : agr->rx_tail;
    volatile uint8_t *head = nose ? &agr->rx_nose_head : &agr->rx_tail_head;
    uint8_t *rd = nose ? &agr->rx_nose_rd : &agr->rx_tail_rd;
    uint8_t *last_counter = nose ? &agr->last_counter_nose : &agr->last_counter_tail;
    float theta = nose ? agr->cal.theta_nose_rad - pitch_lagged_rad
                       : agr->cal.theta_tail_rad + pitch_lagged_rad;

    float newest = NAN;
    while (*rd != *head) {
        *rd = (uint8_t) ((*rd + 1) % AGR_RX_RING);
        AgrRawSample s = rx[*rd];

        bool sane = agr_sample_sane(s.range_mm, theta, agr->range_ceiling_m);
        agr_ptrust_sample(&agr->trust, nose, sane);

        uint8_t expected = (uint8_t) (*last_counter + 1);
        uint8_t n = nose ? agr->trust.bits_nose_n : agr->trust.bits_tail_n;
        if (n > 1 && s.counter != expected) {
            agr->can_loss_count += (uint8_t) (s.counter - expected);
        }
        *last_counter = s.counter;

        if (sane) {
            newest = (float) s.range_mm * 0.001f;
        }
    }
    return newest;
}

static float odometry_delta_m(AGR *agr, const MotorData *motor) {
    float dd = 0.0f;
    if (agr->have_distance) {
        dd = motor->distance - agr->last_distance;
    }
    agr->last_distance = motor->distance;
    agr->have_distance = true;
    // A delta over a metre in one tick is a tachometer glitch.
    if (!isfinite(dd) || fabsf(dd) > 1.0f) {
        dd = 0.0f;
    }
    return fabsf(dd);
}

// Each candidate lag reads through the same ring and interpolation the ride path reads at its
// one configured lag, so the scan validates the live mechanism, not a copy.
static void cal_feed_tick(AGR *agr, float dt) {
    if (dt <= 0.0f) {
        return;
    }
    float ticks_per_ms = 1.0f / (dt * 1000.0f);
    float hist[AGR_CAL_LAGS];
    for (int k = 0; k < AGR_CAL_LAGS; k++) {
        float lag_ticks = (float) k * AGR_CAL_LAG_STEP_MS * ticks_per_ms;
        hist[k] = agr_pitch_ring_at(&agr->pitch_ring, lag_ticks) * AGR_RAD2DEG;
    }
    agr_cal_feed(
        &agr->cal_state, hist, agr->r_nose_m - agr->r_tail_m, agr->r_nose_m + agr->r_tail_m
    );
}

void agr_update(AGR *agr, const MotorData *motor, const IMU *imu, const Time *time, float dt) {
    // Gravity-referenced imu.pitch, never balance_pitch: commanded tilt (nose angle, remote,
    // AGR's own setpoint) enters pitch and q with opposite signs and cancels in the grade, so
    // no loop closes through the balance controller.
    agr_pitch_ring_push(&agr->pitch_ring, imu->pitch * AGR_DEG2RAD);

    float pitch_lagged_rad = agr_pitch_ring_at(&agr->pitch_ring, agr->lag_ticks);

    float r_nose = drain_ring(agr, true, pitch_lagged_rad);
    float r_tail = drain_ring(agr, false, pitch_lagged_rad);
    // Signed: a frame stamped after the tick this loop latched (the CAN callback racing this
    // read) must read as fresh, not wrap into billions of ticks.
    bool link_nose = (int32_t) (time->now - agr->last_rx_nose_tick) < (int32_t) agr->timeout_ticks;
    bool link_tail = (int32_t) (time->now - agr->last_rx_tail_tick) < (int32_t) agr->timeout_ticks;

    // A no-return leaves the held range untouched: absent data routes to trust through the
    // valid bits, never to terrain.
    if (!isnan(r_nose)) {
        agr->r_nose_m = r_nose;
    }
    if (!isnan(r_tail)) {
        agr->r_tail_m = r_tail;
    }

    agr->q_deg = agr_chord_q_deg(&agr->cal, agr->r_nose_m, agr->r_tail_m);
    agr->sum_resid_m = agr_chord_sum_resid_m(&agr->cal, agr->r_nose_m, agr->r_tail_m);
    // Until both sides have a range, geometry takes a deck-parallel q of zero, so each side's
    // clearance goes finite as soon as that side alone has one.
    float geom_q_deg = isnan(agr->q_deg) ? 0.0f : agr->q_deg;
    agr->c_nose_m = agr_clearance_m(agr->r_nose_m, agr->cal.theta_nose_rad, geom_q_deg, true);
    agr->c_tail_m = agr_clearance_m(agr->r_tail_m, agr->cal.theta_tail_rad, geom_q_deg, false);

    float ds_m = odometry_delta_m(agr, motor);
    agr_ptrust_update(
        &agr->trust, link_nose, link_tail, agr->cal.gain_deg_per_m > 0.0f, agr->sum_resid_m, ds_m
    );

    // A side that loses its link or its validity releases its ratchet end: a blind-but-linked
    // beam holds its last sane range forever, and that frozen range must not keep reading as
    // a reason to retreat.
    bool have_nose = isfinite(agr->r_nose_m) && link_nose && agr->trust.valid_nose_ok;
    bool have_tail = isfinite(agr->r_tail_m) && link_tail && agr->trust.valid_tail_ok;
    // A side the ratchet ignores publishes no clearance: its held range is not seeing ground.
    if (!have_nose) {
        agr->c_nose_m = NAN;
    }
    if (!have_tail) {
        agr->c_tail_m = NAN;
    }

    float pitch_deg = pitch_lagged_rad * AGR_RAD2DEG;
    float gamma_deg = pitch_deg - geom_q_deg;
    // Untrusted, the filter fades toward zero over filter_m of travel, so a stopped board
    // holds. There is deliberately no fault latch and no rider alert: ATR at nonzero strength
    // is the fallback.
    agr->gamma_f_deg = agr_sfilt_update(
        &agr->sfilt, gamma_deg, ds_m, agr->trust.trusted ? 1.0f : 0.0f, agr->tuning.filter_m
    );

    float raw = agr->tuning.strength * agr_deadzone_deg(agr->gamma_f_deg, agr->tuning.deadzone_deg);
    // Two static ceilings fixed to the board, never swapped with travel direction: nose-down
    // is the risky direction and ships tighter.
    raw = raw > -agr->tuning.angle_limit_down_deg
        ? (raw < agr->tuning.angle_limit_up_deg ? raw : agr->tuning.angle_limit_up_deg)
        : -agr->tuning.angle_limit_down_deg;

    float sp_prev = agr->setpoint;
    float slew_step_deg = agr->tuning.slew_max_deg_s * dt;
    agr_slewf(&agr->setpoint, raw, slew_step_deg);

    agr->setpoint = agr_ratchet_apply(
        agr->setpoint,
        sp_prev,
        agr->c_nose_m,
        agr->c_tail_m,
        have_nose,
        have_tail,
        &agr->tuning,
        slew_step_deg
    );

    // Every trust drop names its bit: a new cause gets a new bit, never a reused one.
    agr->gates_f =
        (float) ((agr->trust.link_nose_ok ? 1 : 0) | (agr->trust.link_tail_ok ? 2 : 0) |
                 (agr->trust.valid_nose_ok ? 4 : 0) | (agr->trust.valid_tail_ok ? 8 : 0) |
                 (agr->trust.pair_ok ? 16 : 0) | (agr->trust.cal_ok ? 32 : 0));

    // Only ticks that drained a fresh sane pair: the loop runs several ticks per sensor frame,
    // and feeding the held pair would inflate the count and pair moving pitch with a frozen
    // range.
    if (agr->cal_running && !isnan(r_nose) && !isnan(r_tail)) {
        cal_feed_tick(agr, dt);
    }
}

void agr_winddown(AGR *agr) {
    agr->setpoint *= 0.995f;
    agr->sfilt.y_deg *= 0.995f;
    agr->have_distance = false;
}
