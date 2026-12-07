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

// Trust constants, deliberately not config params: none has a tuning story.
#define AGR_VALID_WINDOW 64
#define AGR_VALID_ON 0.50f
#define AGR_VALID_OFF 0.30f
// Sized so the design envelope of real curvature, a 20 % grade change either way across the
// chord's baseline, stays inside it.
#define AGR_PAIR_BAND_M 0.50f
#define AGR_PAIR_TRIP_M 1.00f
#define AGR_PAIR_REARM_M 0.25f

typedef struct {
    uint64_t valid_nose_bits, valid_tail_bits;
    uint8_t bits_nose_n, bits_tail_n;
    bool link_nose_ok, link_tail_ok, valid_nose_ok, valid_tail_ok, pair_ok, cal_ok;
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
    AgrPairTrust *t, bool link_nose, bool link_tail, bool calibrated, float sum_resid_m, float ds_m
);
