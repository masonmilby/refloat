#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float strength;
    float filter_m;
    float deadzone_deg;
    float clamp_up_deg, clamp_down_deg;
    float slew_deg_s;
    float floor_m, band_m;
} AgrTuning;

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
    float y_deg;
} AgrSpatialFilter;

void agr_sfilt_init(AgrSpatialFilter *f);
float agr_sfilt_update(
    AgrSpatialFilter *f, float gamma_deg, float ds_m, float trust01, float filter_m
);
float agr_deadzone_deg(float x_deg, float dz_deg);

typedef struct {
    float lo_deg, hi_deg;
} AgrFloorBounds;

AgrFloorBounds agr_floor_bounds(
    float c_f_m,
    float c_r_m,
    bool have_f,
    bool have_r,
    float floor_m,
    float band_m,
    float clamp_up_deg,
    float clamp_down_deg
);
float agr_floor_apply(float sp_deg, AgrFloorBounds b);

void agr_ptrust_init(AgrPairTrust *t);
void agr_ptrust_sample(AgrPairTrust *t, bool front, bool valid);
void agr_ptrust_update(AgrPairTrust *t, bool link_f, bool link_r, float sum_resid_m, float ds_m);
