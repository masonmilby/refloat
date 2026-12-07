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

#include "agr_control.h"

#include <math.h>

// ------------------------------------------------------------------
// Spatial filter and deadzone
// ------------------------------------------------------------------

void agr_sfilt_init(AgrSpatialFilter *f) {
    f->y_deg = 0.0f;
}

// Advanced by distance, not time, so it is the feel filter at any speed: short texture
// averages away and long grade tracks.
float agr_sfilt_update(
    AgrSpatialFilter *f, float gamma_deg, float ds_m, float trust01, float filter_m
) {
    float target = trust01 * gamma_deg;
    if (filter_m <= 0.0f) {
        f->y_deg = target;
        return f->y_deg;
    }
    float a = ds_m / (ds_m + filter_m);
    f->y_deg += a * (target - f->y_deg);
    return f->y_deg;
}

float agr_deadzone_deg(float x_deg, float dz_deg) {
    float mag = fabsf(x_deg) - dz_deg;
    if (mag <= 0.0f) {
        return 0.0f;
    }
    return x_deg > 0.0f ? mag : -mag;
}

// ------------------------------------------------------------------
// The clearance ratchet
// ------------------------------------------------------------------

static float ratchet_saturate(float v, float angle_limit_up_deg, float angle_limit_down_deg) {
    return v > -angle_limit_down_deg ? (v < angle_limit_up_deg ? v : angle_limit_up_deg)
                                     : -angle_limit_down_deg;
}

static float tail_ceiling_deg(
    float c_tail_m, bool have_tail, float sp_prev, float slew_step_deg, const AgrTuning *t
) {
    if (!have_tail || t->clear_min_tail_m <= 0.0f || c_tail_m > t->clear_min_tail_m) {
        return t->angle_limit_up_deg;
    }
    float bound = c_tail_m < t->clear_min_tail_m ? sp_prev - slew_step_deg : sp_prev;
    return ratchet_saturate(bound, t->angle_limit_up_deg, t->angle_limit_down_deg);
}

static float nose_lower_deg(
    float c_nose_m, bool have_nose, float sp_prev, float slew_step_deg, const AgrTuning *t
) {
    if (!have_nose || t->clear_min_nose_m <= 0.0f || c_nose_m > t->clear_min_nose_m) {
        return -t->angle_limit_down_deg;
    }
    float bound = c_nose_m < t->clear_min_nose_m ? sp_prev + slew_step_deg : sp_prev;
    return ratchet_saturate(bound, t->angle_limit_up_deg, t->angle_limit_down_deg);
}

// A rate-domain rule per end, needing no metres-to-degrees conversion: the ceiling is found by
// feedback, not computed. Noise at the threshold toggles advance and hold rather than moving a
// bound in degrees, so chatter is a slew-step sawtooth, never a yank.
float agr_ratchet_apply(
    float sp_cmd,
    float sp_prev,
    float c_nose_m,
    float c_tail_m,
    bool have_nose,
    bool have_tail,
    const AgrTuning *t,
    float slew_step_deg
) {
    float hi = tail_ceiling_deg(c_tail_m, have_tail, sp_prev, slew_step_deg, t);
    float lo = nose_lower_deg(c_nose_m, have_nose, sp_prev, slew_step_deg, t);
    // Unsatisfiable ends (both below their minimums in a rut, or one holding while the other
    // demands retreat toward it) resolve to hold, always lawful because the previous output
    // already satisfied both.
    if (lo > hi) {
        return sp_prev;
    }
    return sp_cmd > lo ? (sp_cmd < hi ? sp_cmd : hi) : lo;
}

// ------------------------------------------------------------------
// Trust
// ------------------------------------------------------------------

static float window_frac(uint64_t bits, uint8_t n) {
    if (n == 0) {
        return 0.0f;
    }
    return (float) __builtin_popcountll(bits) / (float) n;
}

void agr_ptrust_init(AgrPairTrust *t) {
    *t = (AgrPairTrust){0};
    // Trust is earned: every engage starts at the trip distance, so tracking needs about
    // 0.4 m of clean, agreeing travel, and a heel over a lens at step-on is never trusted for
    // its first metre.
    t->pair_dev_m = AGR_PAIR_TRIP_M;
}

void agr_ptrust_sample(AgrPairTrust *t, bool nose, bool valid) {
    uint64_t *bits = nose ? &t->valid_nose_bits : &t->valid_tail_bits;
    uint8_t *n = nose ? &t->bits_nose_n : &t->bits_tail_n;
    *bits = (*bits << 1) | (valid ? 1u : 0u);
    if (*n < AGR_VALID_WINDOW) {
        (*n)++;
    }
}

static void valid_gate(bool *ok, uint64_t bits, uint8_t n) {
    float f = window_frac(bits, n);
    if (*ok) {
        *ok = f >= AGR_VALID_OFF;
    } else {
        *ok = f >= AGR_VALID_ON;
    }
}

void agr_ptrust_update(
    AgrPairTrust *t, bool link_nose, bool link_tail, bool calibrated, float sum_resid_m, float ds_m
) {
    t->link_nose_ok = link_nose;
    t->link_tail_ok = link_tail;
    t->cal_ok = calibrated;
    valid_gate(&t->valid_nose_ok, t->valid_nose_bits, t->bits_nose_n);
    valid_gate(&t->valid_tail_ok, t->valid_tail_bits, t->bits_tail_n);

    float dev = sum_resid_m > 0.0f ? sum_resid_m : -sum_resid_m;
    // Curvature and glint are the same signal here, which is why this gate runs over
    // distance while the sanity gate is instantaneous.
    if (dev > AGR_PAIR_BAND_M) {
        t->pair_dev_m += ds_m;
    } else {
        t->pair_dev_m -= 2.0f * ds_m;
    }
    if (t->pair_dev_m < 0.0f) {
        t->pair_dev_m = 0.0f;
    } else if (t->pair_dev_m > 2.0f * AGR_PAIR_TRIP_M) {
        // Capped so a long occlusion never demands more clean travel to re-arm than the trip.
        t->pair_dev_m = 2.0f * AGR_PAIR_TRIP_M;
    }
    if (t->pair_ok) {
        t->pair_ok = t->pair_dev_m < AGR_PAIR_TRIP_M;
    } else {
        t->pair_ok = t->pair_dev_m < AGR_PAIR_REARM_M;
    }

    t->trusted = t->cal_ok && t->link_nose_ok && t->link_tail_ok && t->valid_nose_ok &&
        t->valid_tail_ok && t->pair_ok;
}
