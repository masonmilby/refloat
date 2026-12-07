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

#include "agr_cal_core.h"

#include <math.h>

void agr_cal_init(AgrCalState *s) {
    *s = (AgrCalState){0};
    s->pitch_min_deg = 1e9f;
    s->pitch_max_deg = -1e9f;
}

void agr_cal_feed(AgrCalState *s, const float *pitch_hist_deg, float diff_m, float sum_m) {
    for (int k = 0; k < AGR_CAL_LAGS; k++) {
        AgrCalAccum *a = &s->acc[k];
        float x = pitch_hist_deg[k];
        a->sx += x;
        a->sy += diff_m;
        a->sxx += x * x;
        a->sxy += x * diff_m;
        a->syy += diff_m * diff_m;
        a->n++;
    }
    s->sum_acc += sum_m;
    s->sum_n++;
    float now = pitch_hist_deg[0];
    if (now < s->pitch_min_deg) {
        s->pitch_min_deg = now;
    }
    if (now > s->pitch_max_deg) {
        s->pitch_max_deg = now;
    }
}

static bool accum_fit(const AgrCalAccum *a, float *slope, float *icept, float *r2) {
    float n = (float) a->n;
    float den = n * a->sxx - a->sx * a->sx;
    float dy = n * a->syy - a->sy * a->sy;
    if (a->n < AGR_CAL_MIN_N || den <= 0.0f || dy <= 0.0f) {
        return false;
    }
    float num = n * a->sxy - a->sx * a->sy;
    *slope = num / den;
    *icept = (a->sy - *slope * a->sx) / n;
    *r2 = (num * num) / (den * dy);
    return true;
}

AgrCalFit agr_cal_solve(const AgrCalState *s) {
    AgrCalFit f = {0};
    int best = -1;
    float best_r2 = 0.0f, best_slope = 0.0f, best_icept = 0.0f;
    for (int k = 0; k < AGR_CAL_LAGS; k++) {
        float slope, icept, r2;
        if (accum_fit(&s->acc[k], &slope, &icept, &r2) && r2 > best_r2) {
            best = k;
            best_r2 = r2;
            best_slope = slope;
            best_icept = icept;
        }
    }
    // a never-fed state leaves the sentinel min/max untouched — report a span of
    // 0, not their raw (and enormous) difference.
    f.span_deg = s->pitch_min_deg <= s->pitch_max_deg ? s->pitch_max_deg - s->pitch_min_deg : 0.0f;
    if (best < 0) {
        return f;
    }
    f.r2 = best_r2;
    f.lag_ms = (float) best * AGR_CAL_LAG_STEP_MS;
    f.sum_ref_m = s->sum_n > 0 ? s->sum_acc / (float) s->sum_n : 0.0f;
    // A non-positive slope means nose and tail are swapped or a wiring sense is inverted;
    // R² and span alone cannot tell that from a real fit.
    if (best_slope <= 0.0f) {
        return f;
    }
    f.gain_deg_per_m = 1.0f / best_slope;
    f.zero_m = best_icept;
    f.accepted = best_r2 >= AGR_CAL_MIN_R2 && f.span_deg >= AGR_CAL_MIN_SPAN_DEG && s->sum_n > 0;
    return f;
}
