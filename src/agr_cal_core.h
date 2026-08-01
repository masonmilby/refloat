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

#define AGR_CAL_LAGS 16
#define AGR_CAL_LAG_STEP_MS 4.0f
#define AGR_CAL_MIN_SPAN_DEG 6.0f
#define AGR_CAL_MIN_R2 0.98f
#define AGR_CAL_MIN_N 200

typedef struct {
    float sx, sy, sxx, sxy, syy;
    uint32_t n;
} AgrCalAccum;

typedef struct {
    AgrCalAccum acc[AGR_CAL_LAGS];   // one per candidate lag
    float sum_acc;                    // running sum of (r_F + r_R)
    uint32_t sum_n;
    float pitch_min_deg, pitch_max_deg;
} AgrCalState;

typedef struct {
    bool accepted;
    float zero_m, gain_deg_per_m, lag_ms, sum_ref_m, r2, span_deg;
} AgrCalFit;

void agr_cal_init(AgrCalState *s);
void agr_cal_feed(
    AgrCalState *s, const float *pitch_hist_deg, float diff_m, float sum_m);
AgrCalFit agr_cal_solve(const AgrCalState *s);
