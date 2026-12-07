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

#include "agr_chord.h"

#include <math.h>

float agr_chord_q_deg(const AgrChordCal *cal, float r_nose_m, float r_tail_m) {
    return (r_nose_m - r_tail_m - cal->zero_m) * cal->gain_deg_per_m;
}

float agr_chord_sum_resid_m(const AgrChordCal *cal, float r_nose_m, float r_tail_m) {
    return r_nose_m + r_tail_m - cal->sum_ref_m;
}

float agr_clearance_m(float range_m, float theta_rad, float q_deg, bool nose) {
    float a = nose ? theta_rad - q_deg * AGR_DEG2RAD : theta_rad + q_deg * AGR_DEG2RAD;
    return range_m * sinf(a);
}

// Rejects geometric impossibility, not poor quality: quality is trust's job downstream, and a
// quality threshold here would sit where a physics check belongs.
bool agr_sample_sane(uint16_t range_mm, float depression_rad, float ceiling_m) {
    if (range_mm == AGR_NO_RETURN) {
        return false;
    }
    float r = (float) range_mm * 0.001f;
    if (!(r >= AGR_BLIND_ZONE_M) || !(r <= ceiling_m)) {
        return false;
    }
    return depression_rad >= AGR_MIN_DEPRESSION_RAD;
}
