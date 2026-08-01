#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float strength;
    float filter_m;
    float deadzone_deg;
    float angle_limit_up_deg, angle_limit_down_deg;
    float slew_max_deg_s;
    float clear_min_nose_m, clear_min_tail_m;
} AgrTuning;

#define AGR_VALID_WINDOW 64
#define AGR_VALID_ON 0.50f
#define AGR_VALID_OFF 0.30f
#define AGR_PAIR_BAND_M 0.50f
#define AGR_PAIR_TRIP_M 1.00f
#define AGR_PAIR_REARM_M 0.25f

typedef struct {
    uint64_t valid_nose_bits, valid_tail_bits;
    uint8_t bits_nose_n, bits_tail_n;
    bool link_nose_ok, link_tail_ok, valid_nose_ok, valid_tail_ok, pair_ok;
    bool trusted;
    float pair_dev_m;
} AgrPairTrust;

typedef struct {
    float y_deg;
} AgrSpatialFilter;

void agr_sfilt_init(AgrSpatialFilter *f);
float agr_sfilt_update(
    AgrSpatialFilter *f, float gamma_deg, float ds_m, float trust01, float filter_m
);
float agr_deadzone_deg(float x_deg, float dz_deg);

float agr_ratchet_apply(
    float sp_cmd,
    float sp_prev,
    float c_nose_m,
    float c_tail_m,
    bool have_nose,
    bool have_tail,
    const AgrTuning *t,
    float slew_step_deg
);

void agr_ptrust_init(AgrPairTrust *t);
void agr_ptrust_sample(AgrPairTrust *t, bool nose, bool valid);
void agr_ptrust_update(
    AgrPairTrust *t, bool link_nose, bool link_tail, float sum_resid_m, float ds_m
);
