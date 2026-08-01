// forks/refloat/tests/test_ratchet.c
#include "agr_control.h"

// blank line pins t.h after agr_control.h: clang-format's main-header
// heuristic otherwise hoists t.h first, its stem being a trivial prefix
// match against this file's own "test_ratchet" stem.
#include "t.h"

#include <math.h>

int main(void) {
    AgrTuning t = {
        .angle_limit_up_deg = 8.0f,
        .angle_limit_down_deg = 8.0f,
        .clear_min_nose_m = 0.08f,
        .clear_min_tail_m = 0.08f
    };
    float step = 1.0f;  // slew step per tick, chosen for clean arithmetic

    // free: both clearances comfortably above their minimums — the ratchet
    // imposes nothing, even for a big jump from the previous output
    float sp = agr_ratchet_apply(5.0f, 2.0f, 0.20f, 0.20f, true, true, &t, step);
    CHECK(sp == 5.0f);

    // hold: tail at exactly its minimum — tracking wants more nose-up (toward
    // the tail), but the setpoint may not move further that way
    sp = agr_ratchet_apply(5.0f, 2.0f, 0.20f, 0.08f, true, true, &t, step);
    CHECK(sp == 2.0f);

    // retreat: tail strictly below its minimum moves the setpoint away (down)
    // by exactly one slew step per tick, linearly, even though tracking still
    // wants MORE nose-up every tick
    float p = 2.0f;
    for (int i = 0; i < 5; i++) {
        p = agr_ratchet_apply(5.0f, p, 0.20f, 0.05f, true, true, &t, step);
    }
    CHECK(fabsf(p - (2.0f - 5.0f * step)) < 1e-5f);

    // recovery: once the tail clears its minimum again, the ratchet stops
    // constraining and the tracking command lands directly
    sp = agr_ratchet_apply(5.0f, p, 0.20f, 0.20f, true, true, &t, step);
    CHECK(sp == 5.0f);

    // nose mirrors tail: hold at exactly the minimum blocks further nose-down
    sp = agr_ratchet_apply(-5.0f, -2.0f, 0.08f, 0.20f, true, true, &t, step);
    CHECK(sp == -2.0f);

    // nose retreat: strictly below its minimum moves away (up) by one step
    sp = agr_ratchet_apply(-5.0f, -2.0f, 0.05f, 0.20f, true, true, &t, step);
    CHECK(fabsf(sp - (-2.0f + step)) < 1e-5f);

    // retreat saturates at the static angle limit and pins there, never crosses
    // it: tail retreating (decreasing) starting one step shy of the down limit
    p = -7.8f;
    for (int i = 0; i < 5; i++) {
        p = agr_ratchet_apply(5.0f, p, 0.20f, 0.05f, true, true, &t, step);
    }
    CHECK(p == -8.0f);

    // per-end disable: nose 0 means nose never enforces, even at a literal
    // zero clearance reading (which would otherwise land exactly at/below any
    // nonzero minimum); tail still enforces on its own minimum
    AgrTuning nose_off = t;
    nose_off.clear_min_nose_m = 0.0f;
    sp = agr_ratchet_apply(-5.0f, -2.0f, 0.0f, 0.20f, true, true, &nose_off, step);
    CHECK(sp == -5.0f);  // nose imposes nothing; tail is clear too -> tracking wins
    sp = agr_ratchet_apply(5.0f, 2.0f, 0.0f, 0.05f, true, true, &nose_off, step);
    CHECK(fabsf(sp - (2.0f - step)) < 1e-5f);  // tail still retreats

    // mirror: tail 0 disables tail only, nose still enforces
    AgrTuning tail_off = t;
    tail_off.clear_min_tail_m = 0.0f;
    sp = agr_ratchet_apply(5.0f, 2.0f, 0.20f, 0.0f, true, true, &tail_off, step);
    CHECK(sp == 5.0f);  // tail imposes nothing; nose is clear too
    sp = agr_ratchet_apply(-5.0f, -2.0f, 0.05f, 0.0f, true, true, &tail_off, step);
    CHECK(fabsf(sp - (-2.0f + step)) < 1e-5f);  // nose still retreats

    // both ends below their minimums simultaneously: hold, no move at all,
    // regardless of which way tracking pulls
    sp = agr_ratchet_apply(5.0f, 2.0f, 0.05f, 0.05f, true, true, &t, step);
    CHECK(sp == 2.0f);
    sp = agr_ratchet_apply(-5.0f, 2.0f, 0.05f, 0.05f, true, true, &t, step);
    CHECK(sp == 2.0f);

    // absent/blind side never enforces: have_nose/have_tail false releases
    // that end to the static angle limit even though its clearance argument
    // reads deep-below
    sp = agr_ratchet_apply(5.0f, 2.0f, 0.20f, 0.02f, true, false, &t, step);
    CHECK(sp == 5.0f);
    sp = agr_ratchet_apply(-5.0f, -2.0f, 0.02f, 0.20f, false, true, &t, step);
    CHECK(sp == -5.0f);

    return t_done("test_ratchet");
}
