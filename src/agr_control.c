#include "agr_control.h"

#include "agr_math.h"

#include <math.h>

void agr_trust_init(AgrTrust *t) {
    t->valid_bits = 0;
    t->bits_n = 0;
    t->link_ok = false;
    t->sight_ok = false;
    t->fit_ok = false;
    t->policy_ok = true;
    t->trusted = false;
    t->fade = 0.0f;
    t->rev_m = 0.0f;
    t->fwd_m = 0.0f;
    t->dir_forward = true;
    t->valid_fraction = 0.0f;
}

void agr_trust_sample(AgrTrust *t, bool valid) {
    t->valid_bits = (t->valid_bits << 1) | (valid ? 1u : 0u);
    if (t->bits_n < AGR_SIGHT_WINDOW) {
        t->bits_n++;
    }
}

static float valid_fraction(const AgrTrust *t) {
    if (t->bits_n == 0) {
        return 0.0f;
    }
    return (float) __builtin_popcountll(t->valid_bits) / (float) t->bits_n;
}

void agr_trust_update(
    AgrTrust *t, const AgrFit *fit, bool stale, float dist_delta_m, const AgrTuning *cfg, float dt
) {
    t->link_ok = !stale;

    t->valid_fraction = valid_fraction(t);
    if (t->valid_fraction <= cfg->sight_off) {
        t->sight_ok = false;
    } else if (t->valid_fraction >= cfg->sight_on && t->bits_n >= AGR_SIGHT_WINDOW / 2) {
        t->sight_ok = true;
    }

    if (!fit->valid || fit->residual > cfg->residual_max_m) {
        t->fit_ok = false;
    } else if (fit->residual <= cfg->residual_max_m * AGR_RESIDUAL_RECOVER) {
        t->fit_ok = true;
    }

    float cap = cfg->reverse_fade_m + cfg->dir_flip_m;
    t->rev_m = agr_clampf(t->rev_m - dist_delta_m, 0.0f, cap);

    t->fwd_m = agr_clampf(t->fwd_m + dist_delta_m, 0.0f, cfg->rearm_m);

    float flip = fminf(cfg->dir_flip_m, cfg->reverse_fade_m);
    if (t->fwd_m >= cfg->rearm_m) {
        t->dir_forward = true;
    } else if (t->rev_m > flip) {
        t->dir_forward = false;
    }

    if (t->rev_m > cfg->reverse_fade_m) {
        t->policy_ok = false;
    } else if (t->rev_m == 0.0f) {
        t->policy_ok = true;
    }

    t->trusted = t->link_ok && t->sight_ok && t->fit_ok && t->policy_ok;
    agr_slewf(&t->fade, t->trusted ? 1.0f : 0.0f, cfg->fade_rate_per_s * dt);
}

float agr_law(const AgrFit *fit, bool dir_forward, float abs_erpm, const AgrTuning *cfg) {
    float g_cmd_deg = atanf(fit->slope) * AGR_RAD2DEG;
    bool uphill = dir_forward == (g_cmd_deg > 0.0f);
    float strength = uphill ? cfg->strength_up : cfg->strength_down;
    float lim_pos = dir_forward ? cfg->angle_limit_up_deg : cfg->angle_limit_down_deg;
    float lim_neg = dir_forward ? cfg->angle_limit_down_deg : cfg->angle_limit_up_deg;
    float raw = agr_clampf(strength * g_cmd_deg, -lim_neg, lim_pos);
    if (cfg->taper_erpm > 0.0f) {
        float k = abs_erpm / cfg->taper_erpm;
        raw *= k > 1.0f ? 1.0f : k;
    }
    return raw;
}

void agr_cond_init(AgrCond *c) {
    ema_init(&c->ema);
    ema_reset(&c->ema, 0.0f);
    c->setpoint = 0.0f;
}

void agr_cond_reset(AgrCond *c) {
    ema_reset(&c->ema, 0.0f);
    c->setpoint = 0.0f;
}

void agr_cond_configure(AgrCond *c, float cutoff_hz, float frequency) {
    ema_configure(&c->ema, cutoff_hz, frequency);
}

void agr_cond_update(AgrCond *c, float raw_deg, float fade, const AgrTuning *cfg, float dt) {
    ema_update(&c->ema, raw_deg * fade);
    agr_slewf(&c->setpoint, c->ema.value, cfg->rate_limit_deg_s * dt);
}

void agr_cond_winddown(AgrCond *c) {
    c->setpoint *= 0.995f;
    c->ema.value *= 0.995f;
}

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
    float c_f_m, float c_r_m, float floor_m, float band_m,
    float clamp_up_deg, float clamp_down_deg
) {
    AgrFloorBounds b = {.lo_deg = -clamp_down_deg, .hi_deg = clamp_up_deg};
    if (floor_m <= 0.0f || band_m <= 0.0f) {
        return b;
    }
    b.hi_deg = floor_saturate(
        clamp_up_deg * (c_r_m - floor_m) / band_m, clamp_up_deg, clamp_down_deg
    );
    b.lo_deg = floor_saturate(
        -clamp_down_deg * (c_f_m - floor_m) / band_m, clamp_up_deg, clamp_down_deg
    );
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
    uint8_t set = 0;
    for (uint8_t i = 0; i < n; i++) {
        set += (bits >> i) & 1u;
    }
    return (float) set / (float) n;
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

void agr_ptrust_update(
    AgrPairTrust *t, bool link_f, bool link_r, float sum_resid_m, float ds_m
) {
    t->link_f_ok = link_f;
    t->link_r_ok = link_r;
    valid_gate(&t->valid_f_ok, t->valid_f_bits, t->bits_f_n);
    valid_gate(&t->valid_r_ok, t->valid_r_bits, t->bits_r_n);

    float dev = sum_resid_m > 0.0f ? sum_resid_m : -sum_resid_m;
    if (dev > AGR_PAIR_BAND_M) {
        t->pair_dev_m += ds_m;
    } else {
        t->pair_dev_m -= 2.0f * ds_m;
        if (t->pair_dev_m < 0.0f) {
            t->pair_dev_m = 0.0f;
        }
    }
    if (t->pair_ok) {
        t->pair_ok = t->pair_dev_m < AGR_PAIR_TRIP_M;
    } else {
        t->pair_ok = t->pair_dev_m < AGR_PAIR_REARM_M;
    }

    t->trusted =
        t->link_f_ok && t->link_r_ok && t->valid_f_ok && t->valid_r_ok && t->pair_ok;
}
