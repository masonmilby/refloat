#pragma once
#include "agr_profile.h"
#include "filters/ema.h"

#include <stdbool.h>
#include <stdint.h>

#define AGR_SIGHT_WINDOW 64
#define AGR_RESIDUAL_RECOVER 0.8f

typedef struct {
    float strength_up, strength_down;
    float angle_limit_up_deg, angle_limit_down_deg;
    float taper_erpm;
    float sight_on, sight_off;
    float residual_max_m;
    float fade_rate_per_s;
    float reverse_fade_m;
    float dir_flip_m;
    float rearm_m;
    float rate_limit_deg_s;
} AgrTuning;

typedef struct {
    uint64_t valid_bits;
    uint8_t bits_n;
    bool link_ok, sight_ok, fit_ok, policy_ok;
    bool trusted;
    float fade;
    float rev_m;
    float fwd_m;
    bool dir_forward;
    float valid_fraction;
} AgrTrust;

#define AGR_VALID_WINDOW 64
#define AGR_VALID_ON 0.50f
#define AGR_VALID_OFF 0.30f
#define AGR_PAIR_BAND_M 0.50f
#define AGR_PAIR_TRIP_M 1.00f
#define AGR_PAIR_REARM_M 0.25f

typedef struct {
    uint64_t valid_f_bits, valid_r_bits;
    uint8_t bits_f_n, bits_r_n;
    bool link_f_ok, link_r_ok, valid_f_ok, valid_r_ok, pair_ok;
    bool trusted;
    float pair_dev_m;
} AgrPairTrust;

typedef struct {
    EMA ema;
    float setpoint;
} AgrCond;

typedef struct { float y_deg; } AgrSpatialFilter;

void agr_sfilt_init(AgrSpatialFilter *f);
float agr_sfilt_update(
    AgrSpatialFilter *f, float gamma_deg, float ds_m, float trust01, float filter_m);
float agr_deadzone_deg(float x_deg, float dz_deg);

typedef struct { float lo_deg, hi_deg; } AgrFloorBounds;

AgrFloorBounds agr_floor_bounds(
    float c_f_m, float c_r_m, float floor_m, float band_m,
    float clamp_up_deg, float clamp_down_deg);
float agr_floor_apply(float sp_deg, AgrFloorBounds b);

void agr_trust_init(AgrTrust *t);
void agr_trust_sample(AgrTrust *t, bool valid);
void agr_trust_update(
    AgrTrust *t, const AgrFit *fit, bool stale, float dist_delta_m, const AgrTuning *cfg, float dt
);
void agr_ptrust_init(AgrPairTrust *t);
void agr_ptrust_sample(AgrPairTrust *t, bool front, bool valid);
void agr_ptrust_update(
    AgrPairTrust *t, bool link_f, bool link_r, float sum_resid_m, float ds_m);
float agr_law(const AgrFit *fit, bool dir_forward, float abs_erpm, const AgrTuning *cfg);
void agr_cond_init(AgrCond *c);
void agr_cond_reset(AgrCond *c);
void agr_cond_configure(AgrCond *c, float cutoff_hz, float frequency);
void agr_cond_update(AgrCond *c, float raw_deg, float fade, const AgrTuning *cfg, float dt);
void agr_cond_winddown(AgrCond *c);
