// forks/refloat/tests/test_ratchet.c
#include "agr_control.h"
#include "t.h"

#include <math.h>

int main(void) {
    AgrTuning t = {
        .clamp_up_deg = 8.0f, .clamp_down_deg = 8.0f, .clear_min_f_m = 0.08f, .clear_min_r_m = 0.08f
    };
    float step = 1.0f;  // slew step per tick, chosen for clean arithmetic

    // free: both clearances comfortably above their minimums — the ratchet
    // imposes nothing, even for a big jump from the previous output
    float sp = agr_ratchet_apply(5.0f, 2.0f, 0.20f, 0.20f, true, true, &t, step);
    CHECK(sp == 5.0f);

    // hold: rear at exactly its minimum — tracking wants more nose-up (toward
    // the rear/tail), but the setpoint may not move further that way
    sp = agr_ratchet_apply(5.0f, 2.0f, 0.20f, 0.08f, true, true, &t, step);
    CHECK(sp == 2.0f);

    // retreat: rear strictly below its minimum moves the setpoint away (down)
    // by exactly one slew step per tick, linearly, even though tracking still
    // wants MORE nose-up every tick
    float p = 2.0f;
    for (int i = 0; i < 5; i++) {
        p = agr_ratchet_apply(5.0f, p, 0.20f, 0.05f, true, true, &t, step);
    }
    CHECK(fabsf(p - (2.0f - 5.0f * step)) < 1e-5f);

    // recovery: once the rear clears its minimum again, the ratchet stops
    // constraining and the tracking command lands directly
    sp = agr_ratchet_apply(5.0f, p, 0.20f, 0.20f, true, true, &t, step);
    CHECK(sp == 5.0f);

    // front mirrors rear: hold at exactly the minimum blocks further nose-down
    sp = agr_ratchet_apply(-5.0f, -2.0f, 0.08f, 0.20f, true, true, &t, step);
    CHECK(sp == -2.0f);

    // front retreat: strictly below its minimum moves away (up) by one step
    sp = agr_ratchet_apply(-5.0f, -2.0f, 0.05f, 0.20f, true, true, &t, step);
    CHECK(fabsf(sp - (-2.0f + step)) < 1e-5f);

    // retreat saturates at the static clamp and pins there, never crosses it:
    // rear retreating (decreasing) starting one step shy of clamp_down
    p = -7.8f;
    for (int i = 0; i < 5; i++) {
        p = agr_ratchet_apply(5.0f, p, 0.20f, 0.05f, true, true, &t, step);
    }
    CHECK(p == -8.0f);

    // per-end disable: front 0 means front never enforces, even at a literal
    // zero clearance reading (which would otherwise land exactly at/below any
    // nonzero minimum); rear still enforces on its own minimum
    AgrTuning front_off = t;
    front_off.clear_min_f_m = 0.0f;
    sp = agr_ratchet_apply(-5.0f, -2.0f, 0.0f, 0.20f, true, true, &front_off, step);
    CHECK(sp == -5.0f);  // front imposes nothing; rear is clear too -> tracking wins
    sp = agr_ratchet_apply(5.0f, 2.0f, 0.0f, 0.05f, true, true, &front_off, step);
    CHECK(fabsf(sp - (2.0f - step)) < 1e-5f);  // rear still retreats

    // mirror: rear 0 disables rear only, front still enforces
    AgrTuning rear_off = t;
    rear_off.clear_min_r_m = 0.0f;
    sp = agr_ratchet_apply(5.0f, 2.0f, 0.20f, 0.0f, true, true, &rear_off, step);
    CHECK(sp == 5.0f);  // rear imposes nothing; front is clear too
    sp = agr_ratchet_apply(-5.0f, -2.0f, 0.05f, 0.0f, true, true, &rear_off, step);
    CHECK(fabsf(sp - (-2.0f + step)) < 1e-5f);  // front still retreats

    // both ends below their minimums simultaneously: hold, no move at all,
    // regardless of which way tracking pulls
    sp = agr_ratchet_apply(5.0f, 2.0f, 0.05f, 0.05f, true, true, &t, step);
    CHECK(sp == 2.0f);
    sp = agr_ratchet_apply(-5.0f, 2.0f, 0.05f, 0.05f, true, true, &t, step);
    CHECK(sp == 2.0f);

    // absent/blind side never enforces: have_f/have_r false releases that end
    // to the static clamp even though its clearance argument reads deep-below
    sp = agr_ratchet_apply(5.0f, 2.0f, 0.20f, 0.02f, true, false, &t, step);
    CHECK(sp == 5.0f);
    sp = agr_ratchet_apply(-5.0f, -2.0f, 0.02f, 0.20f, false, true, &t, step);
    CHECK(sp == -5.0f);

    return t_done("test_ratchet");
}
