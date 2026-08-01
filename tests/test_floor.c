// forks/refloat/tests/test_floor.c
#include "agr_control.h"
#include "t.h"

#include <math.h>

int main(void) {
    // floor 0.08 m, band 0.08 m, clamps +8/−8
    // free: both clearances above floor+band
    AgrFloorBounds b = agr_floor_bounds(0.20f, 0.20f, true, true, 0.08f, 0.08f, 8.0f, 8.0f);
    CHECK(b.hi_deg == 8.0f && b.lo_deg == -8.0f);

    // tightening: tail halfway into the band caps nose-up at half clamp
    b = agr_floor_bounds(0.20f, 0.12f, true, true, 0.08f, 0.08f, 8.0f, 8.0f);
    CHECK(fabsf(b.hi_deg - 4.0f) < 1e-4f && b.lo_deg == -8.0f);

    // at the floor: no nose-up allowed at all
    b = agr_floor_bounds(0.20f, 0.08f, true, true, 0.08f, 0.08f, 8.0f, 8.0f);
    CHECK(fabsf(b.hi_deg) < 1e-4f);

    // below the floor: active push (negative ceiling)
    b = agr_floor_bounds(0.20f, 0.06f, true, true, 0.08f, 0.08f, 8.0f, 8.0f);
    CHECK(b.hi_deg < -1.9f && b.hi_deg > -2.1f);

    // front mirrored: low front clearance raises the lower bound
    b = agr_floor_bounds(0.06f, 0.20f, true, true, 0.08f, 0.08f, 8.0f, 8.0f);
    CHECK(b.lo_deg > 1.9f && b.lo_deg < 2.1f);

    // inverted corridor resolves to midpoint
    b = agr_floor_bounds(0.05f, 0.05f, true, true, 0.08f, 0.08f, 8.0f, 8.0f);
    float sp = agr_floor_apply(5.0f, b);
    CHECK(fabsf(sp - (b.lo_deg + b.hi_deg) * 0.5f) < 1e-5f);

    // floor = 0 bypasses entirely
    b = agr_floor_bounds(0.01f, 0.01f, true, true, 0.0f, 0.08f, 8.0f, 8.0f);
    CHECK(b.hi_deg == 8.0f && b.lo_deg == -8.0f);
    CHECK(agr_floor_apply(5.0f, b) == 5.0f);

    // ordinary clamp behavior
    b = agr_floor_bounds(0.20f, 0.12f, true, true, 0.08f, 0.08f, 8.0f, 8.0f);
    CHECK(agr_floor_apply(6.0f, b) == b.hi_deg);
    CHECK(agr_floor_apply(1.0f, b) == 1.0f);

    // absent side releases its own bound to the static clamp, even though its
    // clearance argument (still passed, e.g. carried over from before it went
    // absent) reads as deep-below-floor
    b = agr_floor_bounds(0.20f, 0.02f, true, false, 0.08f, 0.08f, 8.0f, 8.0f);
    CHECK(b.hi_deg == 8.0f && b.lo_deg == -8.0f);
    b = agr_floor_bounds(0.02f, 0.20f, false, true, 0.08f, 0.08f, 8.0f, 8.0f);
    CHECK(b.hi_deg == 8.0f && b.lo_deg == -8.0f);
    return t_done("test_floor");
}
