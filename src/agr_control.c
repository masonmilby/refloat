#include "agr_control.h"

#include <math.h>

void agr_sfilt_init(AgrSpatialFilter *f) {
    f->y_deg = 0.0f;
}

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

static float ratchet_saturate(float v, float clamp_up_deg, float clamp_down_deg) {
    return v > -clamp_down_deg ? (v < clamp_up_deg ? v : clamp_up_deg) : -clamp_down_deg;
}

// rear/tail end: increasing the setpoint moves toward it. Above clear_min_r_m
// (or the end is disabled, or the side has no usable data) this end imposes
// nothing — the static clamp is the only ceiling. At clear_min_r_m the ceiling
// holds at last tick's output (no further increase). Strictly below it, the
// ceiling forces a one-slew-step decrease — a guaranteed minimum retreat that
// a tracking command already retreating faster is still free to beat.
static float rear_ceiling_deg(
    float c_r_m, bool have_r, float sp_prev, float slew_step_deg, const AgrTuning *t
) {
    if (!have_r || t->clear_min_r_m <= 0.0f || c_r_m > t->clear_min_r_m) {
        return t->clamp_up_deg;
    }
    float bound = c_r_m < t->clear_min_r_m ? sp_prev - slew_step_deg : sp_prev;
    return ratchet_saturate(bound, t->clamp_up_deg, t->clamp_down_deg);
}

// front/nose end: decreasing the setpoint moves toward it. Mirrors
// rear_ceiling_deg with the sense reversed — this bound is a lower bound, and
// a forced retreat increases the setpoint instead of decreasing it.
static float front_lower_deg(
    float c_f_m, bool have_f, float sp_prev, float slew_step_deg, const AgrTuning *t
) {
    if (!have_f || t->clear_min_f_m <= 0.0f || c_f_m > t->clear_min_f_m) {
        return -t->clamp_down_deg;
    }
    float bound = c_f_m < t->clear_min_f_m ? sp_prev + slew_step_deg : sp_prev;
    return ratchet_saturate(bound, t->clamp_up_deg, t->clamp_down_deg);
}

float agr_ratchet_apply(
    float sp_cmd,
    float sp_prev,
    float c_f_m,
    float c_r_m,
    bool have_f,
    bool have_r,
    const AgrTuning *t,
    float slew_step_deg
) {
    float hi = rear_ceiling_deg(c_r_m, have_r, sp_prev, slew_step_deg, t);
    float lo = front_lower_deg(c_f_m, have_f, sp_prev, slew_step_deg, t);
    if (lo > hi) {
        // both ends want to move away from themselves and the directions
        // oppose (or one end's forced retreat crosses the other's hold) —
        // neither can be satisfied without violating the other; hold.
        return sp_prev;
    }
    return sp_cmd > lo ? (sp_cmd < hi ? sp_cmd : hi) : lo;
}

static float window_frac(uint64_t bits, uint8_t n) {
    if (n == 0) {
        return 0.0f;
    }
    return (float) __builtin_popcountll(bits) / (float) n;
}

void agr_ptrust_init(AgrPairTrust *t) {
    *t = (AgrPairTrust){0};
}

void agr_ptrust_sample(AgrPairTrust *t, bool front, bool valid) {
    uint64_t *bits = front ? &t->valid_f_bits : &t->valid_r_bits;
    uint8_t *n = front ? &t->bits_f_n : &t->bits_r_n;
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

void agr_ptrust_update(AgrPairTrust *t, bool link_f, bool link_r, float sum_resid_m, float ds_m) {
    t->link_f_ok = link_f;
    t->link_r_ok = link_r;
    valid_gate(&t->valid_f_ok, t->valid_f_bits, t->bits_f_n);
    valid_gate(&t->valid_r_ok, t->valid_r_bits, t->bits_r_n);

    float dev = sum_resid_m > 0.0f ? sum_resid_m : -sum_resid_m;
    if (dev > AGR_PAIR_BAND_M) {
        t->pair_dev_m += ds_m;
    } else {
        t->pair_dev_m -= 2.0f * ds_m;
    }
    // bounded both ways: 0 is its lower bound (already trusted, no debt to
    // repay), 2×trip caps it — an arbitrarily long deviation must not need
    // proportionally more clean distance than the trip itself to re-arm.
    if (t->pair_dev_m < 0.0f) {
        t->pair_dev_m = 0.0f;
    } else if (t->pair_dev_m > 2.0f * AGR_PAIR_TRIP_M) {
        t->pair_dev_m = 2.0f * AGR_PAIR_TRIP_M;
    }
    if (t->pair_ok) {
        t->pair_ok = t->pair_dev_m < AGR_PAIR_TRIP_M;
    } else {
        t->pair_ok = t->pair_dev_m < AGR_PAIR_REARM_M;
    }

    t->trusted = t->link_f_ok && t->link_r_ok && t->valid_f_ok && t->valid_r_ok && t->pair_ok;
}
