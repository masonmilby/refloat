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

static float floor_saturate(float v, float clamp_up_deg, float clamp_down_deg) {
    return v > -clamp_down_deg ? (v < clamp_up_deg ? v : clamp_up_deg) : -clamp_down_deg;
}

AgrFloorBounds agr_floor_bounds(
    float c_f_m,
    float c_r_m,
    bool have_f,
    bool have_r,
    float floor_m,
    float band_m,
    float clamp_up_deg,
    float clamp_down_deg
) {
    AgrFloorBounds b = {.lo_deg = -clamp_down_deg, .hi_deg = clamp_up_deg};
    if (floor_m <= 0.0f || band_m <= 0.0f) {
        return b;
    }
    // a side with no finite held range or a dead link has no clearance to protect
    // from — its bound releases to the static clamp instead of reading as ground.
    b.hi_deg = have_r
        ? floor_saturate(clamp_up_deg * (c_r_m - floor_m) / band_m, clamp_up_deg, clamp_down_deg)
        : clamp_up_deg;
    b.lo_deg = have_f
        ? floor_saturate(-clamp_down_deg * (c_f_m - floor_m) / band_m, clamp_up_deg, clamp_down_deg)
        : -clamp_down_deg;
    return b;
}

float agr_floor_apply(float sp_deg, AgrFloorBounds b) {
    if (b.lo_deg > b.hi_deg) {
        return (b.lo_deg + b.hi_deg) * 0.5f;
    }
    return sp_deg > b.lo_deg ? (sp_deg < b.hi_deg ? sp_deg : b.hi_deg) : b.lo_deg;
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
    // bounded both ways: 0 floors it (already trusted, no debt to repay), 2×trip
    // caps it — an arbitrarily long deviation must not need proportionally more
    // clean distance than the trip itself to re-arm.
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
