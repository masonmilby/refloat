// forks/refloat/tests/test_geometry.c
#include "agr_geometry.h"
#include "t.h"

int main(void) {
    // pitch ring: fill with a ramp, check interpolation
    AgrPitchRing r;
    agr_pitch_ring_init(&r);
    for (int i = 0; i < 10; i++) {
        agr_pitch_ring_push(&r, 0.01f * i);  // newest = 0.09
    }
    CHECK_NEAR(agr_pitch_ring_at(&r, 0.0f), 0.09f, 1e-6f);
    CHECK_NEAR(agr_pitch_ring_at(&r, 1.0f), 0.08f, 1e-6f);
    CHECK_NEAR(agr_pitch_ring_at(&r, 2.5f), 0.065f, 1e-6f);  // interpolated
    CHECK_NEAR(agr_pitch_ring_at(&r, 99.0f), 0.0f, 1e-6f);  // clamps to oldest

    // empty ring returns 0
    AgrPitchRing empty;
    agr_pitch_ring_init(&empty);
    CHECK_NEAR(agr_pitch_ring_at(&empty, 3.0f), 0.0f, 1e-9f);
    T_REPORT();
}
