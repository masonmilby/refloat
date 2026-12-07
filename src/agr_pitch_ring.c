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

#include "agr_pitch_ring.h"

void agr_pitch_ring_init(AgrPitchRing *r) {
    for (int i = 0; i < AGR_PITCH_RING; i++) {
        r->pitch[i] = 0.0f;
    }
    r->head = 0;
    r->count = 0;
}

void agr_pitch_ring_push(AgrPitchRing *r, float pitch_rad) {
    r->head = (uint8_t) ((r->head + 1) % AGR_PITCH_RING);
    r->pitch[r->head] = pitch_rad;
    if (r->count < AGR_PITCH_RING) {
        r->count++;
    }
}

float agr_pitch_ring_at(const AgrPitchRing *r, float lag_ticks) {
    if (r->count == 0) {
        return 0.0f;
    }
    float max_lag = (float) (r->count - 1);
    // History only: the lag clamps into the ring and a negative age floors at the newest
    // sample. Never predictive extrapolation.
    float lag = lag_ticks < 0.0f ? 0.0f : (lag_ticks > max_lag ? max_lag : lag_ticks);
    int i0 = (int) lag;
    float frac = lag - (float) i0;
    int a = (r->head - i0 + AGR_PITCH_RING) % AGR_PITCH_RING;
    int b = (r->head - i0 - 1 + 2 * AGR_PITCH_RING) % AGR_PITCH_RING;
    if (i0 + 1 > (int) r->count - 1) {
        return r->pitch[a];
    }
    return r->pitch[a] * (1.0f - frac) + r->pitch[b] * frac;
}
