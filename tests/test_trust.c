// forks/refloat/tests/test_trust.c
#include "t.h"
#include "agr_control.h"

int main(void) {
    AgrPairTrust t;
    agr_ptrust_init(&t);

    // fill both windows valid; links up; flat sum — still not trusted: the pair
    // gate starts tripped and trust is earned over clean travel
    for (int i = 0; i < 64; i++) {
        agr_ptrust_sample(&t, true, true);
        agr_ptrust_sample(&t, false, true);
    }
    agr_ptrust_update(&t, true, true, true, 0.0f, 0.01f);
    CHECK(t.valid_nose_ok && t.valid_tail_ok && !t.pair_ok && !t.trusted);
    for (int i = 0; i < 60; i++) {  // 1.2 m repaid at 2x: drains 1.0 to 0
        agr_ptrust_update(&t, true, true, true, 0.0f, 0.01f);
    }
    CHECK(t.trusted);

    // tail beam goes blind: valid_tail drops below 0.30 → untrusted, bit names the cause
    for (int i = 0; i < 50; i++) {
        agr_ptrust_sample(&t, false, false);
    }
    agr_ptrust_update(&t, true, true, true, 0.0f, 0.01f);
    CHECK(!t.valid_tail_ok && t.valid_nose_ok && !t.trusted);

    // recovery is hysteretic: needs ≥ 0.50, not > 0.30
    for (int i = 0; i < 20; i++) {
        agr_ptrust_sample(&t, false, true);
    }
    agr_ptrust_update(&t, true, true, true, 0.0f, 0.01f);
    CHECK(!t.valid_tail_ok);
    for (int i = 0; i < 64; i++) {
        agr_ptrust_sample(&t, false, true);
    }
    agr_ptrust_update(&t, true, true, true, 0.0f, 0.01f);
    CHECK(t.valid_tail_ok && t.trusted);

    // uncalibrated never trusts, whatever the other gates say
    agr_ptrust_update(&t, true, true, false, 0.0f, 0.01f);
    CHECK(t.pair_ok && !t.cal_ok && !t.trusted);
    agr_ptrust_update(&t, true, true, true, 0.0f, 0.01f);
    CHECK(t.trusted);

    // pair gate: 0.9 m of sustained deviation does not trip; 1.1 m does
    for (int i = 0; i < 90; i++) {
        agr_ptrust_update(&t, true, true, true, 0.8f, 0.01f);
    }
    CHECK(t.pair_ok);
    for (int i = 0; i < 30; i++) {
        agr_ptrust_update(&t, true, true, true, 0.8f, 0.01f);
    }
    CHECK(!t.pair_ok && !t.trusted);

    // drawdown recovers at 2× and re-arms below 0.25 m
    // intermediate check: after 10 ticks we're still not re-armed (0.20 m left)
    for (int i = 0; i < 10; i++) {
        agr_ptrust_update(&t, true, true, true, 0.0f, 0.01f);
    }
    CHECK(!t.pair_ok);
    for (int i = 0; i < 40; i++) {
        agr_ptrust_update(&t, true, true, true, 0.0f, 0.01f);
    }
    CHECK(t.pair_ok);

    // link loss is immediate
    agr_ptrust_update(&t, true, false, true, 0.0f, 0.01f);
    CHECK(!t.link_tail_ok && !t.trusted);

    // drawdown must not scale with how long the deviation ran: 200 m of
    // sustained deviation caps pair_dev_m at 2x the trip distance, not a debt
    // proportional to the excursion — otherwise a since-cleared occlusion
    // demands an ever-longer clean stretch to re-arm.
    AgrPairTrust u;
    agr_ptrust_init(&u);
    for (int i = 0; i < 60; i++) {  // earn trust first so the cap is what's measured
        agr_ptrust_update(&u, true, true, true, 0.0f, 0.01f);
    }
    CHECK(u.pair_ok);
    for (int i = 0; i < 20000; i++) {  // 200 m at 0.01 m/tick, far past the trip
        agr_ptrust_update(&u, true, true, true, 0.8f, 0.01f);
    }
    CHECK(!u.pair_ok);
    for (int i = 0; i < 100; i++) {  // ~1 m of clean travel
        agr_ptrust_update(&u, true, true, true, 0.0f, 0.01f);
    }
    CHECK(u.pair_ok);

    return t_done("test_trust");
}
