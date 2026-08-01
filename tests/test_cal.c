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
#include "t.h"

#include <math.h>

// synthetic board: true zero 18 mm, true gain 8.0 deg/m, true lag 12 ms (3 steps).
// slope_sign flips the diff/pitch correlation — -1.0f simulates a front/rear
// swap or an inverted wiring sense, still with a clean, wide-span rock.
static void rock(
    AgrCalState *s, int cycles, float noise_amp, unsigned *seed, float amp, float slope_sign
) {
    float hist[AGR_CAL_LAGS + 3] = {0};
    for (int i = 0; i < cycles * 100; i++) {
        float ph = amp * sinf((float) i * 0.0628f);  // ±amp° rock, ~1 Hz at 100 Hz feed
        for (int k = AGR_CAL_LAGS + 2; k > 0; k--) {
            hist[k] = hist[k - 1];
        }
        hist[0] = ph;
        float pitch_lagged = hist[3];  // truth: 12 ms of lag
        float noise = 0.0f;
        if (noise_amp > 0.0f) {
            *seed = *seed * 1103515245u + 12345u;
            noise = noise_amp * ((float) ((*seed >> 16) & 0x7FFF) / 16384.0f - 1.0f);
        }
        float diff = 0.018f + slope_sign * pitch_lagged / 8.0f + noise;
        float sum = 1.081f + noise;
        agr_cal_feed(s, hist, diff, sum);
    }
}

int main(void) {
    unsigned seed = 1;
    AgrCalState s;
    agr_cal_init(&s);
    rock(&s, 10, 0.005f, &seed, 5.0f, 1.0f);  // 0.5 cm repeatability-class noise
    AgrCalFit f = agr_cal_solve(&s);
    CHECK(f.accepted);
    CHECK(fabsf(f.zero_m - 0.018f) < 0.003f);
    CHECK(fabsf(f.gain_deg_per_m - 8.0f) < 0.4f);
    CHECK(fabsf(f.lag_ms - 12.0f) < 4.1f);  // within one lag step
    CHECK(fabsf(f.sum_ref_m - 1.081f) < 0.01f);

    // refusal: specular-class scatter kills r² (0.05 gives r² ≈ 0.996 — still above the
    // 0.98 gate against this rock's ±0.6 m diff swing; 0.20 lands r² ≈ 0.94)
    AgrCalState bad;
    agr_cal_init(&bad);
    rock(&bad, 10, 0.20f, &seed, 5.0f, 1.0f);
    AgrCalFit fb = agr_cal_solve(&bad);
    CHECK(!fb.accepted);

    // refusal: too little pitch span (±2° rock gives span ≈ 4° < 6°)
    // With clean noise, r² and sample count pass, but span gate rejects.
    AgrCalState narrow;
    agr_cal_init(&narrow);
    rock(&narrow, 10, 0.005f, &seed, 2.0f, 1.0f);
    AgrCalFit fs = agr_cal_solve(&narrow);
    CHECK(!fs.accepted);
    CHECK(fs.span_deg < 6.0f && fs.r2 >= 0.98f);  // pins the refusal on the span gate specifically

    // refusal: an inverted diff/pitch correlation (front/rear swapped, or a
    // sign-flipped wiring sense) must refuse even with clean noise and full
    // span — r² and span alone can't tell a real fit from an inverted one.
    AgrCalState inv;
    agr_cal_init(&inv);
    rock(&inv, 10, 0.005f, &seed, 5.0f, -1.0f);
    AgrCalFit fi = agr_cal_solve(&inv);
    CHECK(!fi.accepted);
    CHECK(fi.r2 >= 0.98f && fi.span_deg >= 6.0f);  // pins the refusal on the slope-sign check

    // never-fed state: the sentinel pitch_min/max (1e9/-1e9) must not surface as
    // a raw span of -2e9 — agr_cal status prints span_deg straight from this fit.
    AgrCalState empty;
    agr_cal_init(&empty);
    AgrCalFit fe = agr_cal_solve(&empty);
    CHECK(fe.span_deg == 0.0f);
    CHECK(!fe.accepted);

    return t_done("test_cal");
}
