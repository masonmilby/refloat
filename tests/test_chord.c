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
#include "t.h"

#include <math.h>

static AgrChordCal cal(void) {
    AgrChordCal c = {
        .zero_m = 0.020f,
        .gain_deg_per_m = 8.5f,
        .sum_ref_m = 1.081f,
        .theta_nose_rad = 17.0f * 0.017453293f,
        .theta_tail_rad = 17.0f * 0.017453293f,
    };
    return c;
}

int main(void) {
    AgrChordCal c = cal();

    // q̂ arithmetic and sign: r_nose > r_tail ⟹ nose-up positive
    CHECK(fabsf(agr_chord_q_deg(&c, 0.700f, 0.540f) - (0.160f - 0.020f) * 8.5f) < 1e-4f);
    CHECK(agr_chord_q_deg(&c, 0.540f, 0.700f) < 0.0f);

    // sum residual: zero at reference, signed away from it
    CHECK(fabsf(agr_chord_sum_resid_m(&c, 0.560f, 0.521f)) < 1e-4f);
    CHECK(agr_chord_sum_resid_m(&c, 0.800f, 0.800f) > 0.0f);

    // clearance: c = r · sin(θ ∓ q̂), nose subtracts q̂, tail adds
    float q = 2.0f;
    float c_nose = agr_clearance_m(0.600f, c.theta_nose_rad, q, true);
    float c_tail = agr_clearance_m(0.600f, c.theta_tail_rad, q, false);
    CHECK(fabsf(c_nose - 0.600f * sinf(c.theta_nose_rad - q * 0.017453293f)) < 1e-5f);
    CHECK(fabsf(c_tail - 0.600f * sinf(c.theta_tail_rad + q * 0.017453293f)) < 1e-5f);
    CHECK(c_tail > c_nose);

    // sanity gate: sentinel, blind zone, ceiling, grazing depression
    CHECK(!agr_sample_sane(0xFFFF, 0.3f, 3.0f));  // no-return sentinel
    CHECK(!agr_sample_sane(80, 0.3f, 3.0f));  // 0.08 m: inside blind zone
    CHECK(!agr_sample_sane(3500, 0.3f, 3.0f));  // beyond ceiling
    CHECK(!agr_sample_sane(600, 0.02f, 3.0f));  // beam nearly at horizon
    CHECK(agr_sample_sane(600, 0.3f, 3.0f));  // plausible ground
    CHECK(!agr_sample_sane(600, 0.3f, NAN));  // NaN ceiling: must reject
    return t_done("test_chord");
}
