// forks/refloat/tests/test_agr.c
#include "agr.h"
#include "t.h"

#include <string.h>

static RefloatConfig cfg;
static MotorData motor;
static IMU imu;
static Time tm;
static uint32_t sim_ticks;

// zeroes every field, then seeds the AGR block's CAD priors and lag —
// the values every test section relies on but none sets explicitly.
static void test_config_defaults(RefloatConfig *c) {
    memset(c, 0, sizeof(*c));
    c->agr_cal_lag_ms = 10.0f;
    c->agr_mount_angle_nose_deg = 17.0f;
    c->agr_mount_angle_tail_deg = 17.0f;
    c->agr_can_id = 768;
}

static void advance_distance(float m) {
    motor.distance += m;
}

// shared sim clock stays put unless nudged: a stream fed every tick keeps its
// last_rx tick within one nudge of "now" and reads as linked; a stream that stops
// being fed falls behind and crosses timeout_ticks after enough calls.
static void advance_time_past_timeout(void) {
    sim_ticks += (uint32_t) (0.002f * SYSTEM_TICK_RATE_HZ);
    host_now_ticks = sim_ticks;
    tm.now = sim_ticks;
}

static void restore_time(void) {
    sim_ticks = 0;
    host_now_ticks = 0;
    tm.now = 0;
}

// helper: one CAN range frame, big-endian mm, strength, counter
static void feed(AGR *a, uint16_t off, uint16_t mm, uint8_t ctr) {
    uint8_t d[4] = {(uint8_t) (mm >> 8), (uint8_t) (mm & 0xFF), 200, ctr};
    agr_handle_can_frame(a, off, d, 4);
}

int main(void) {
    AGR a;
    test_config_defaults(&cfg);
    cfg.agr_strength = 0.5f;
    cfg.agr_filter_m = 1.0f;
    cfg.agr_deadzone_deg = 0.0f;
    cfg.agr_angle_limit_up_deg = 8.0f;
    cfg.agr_angle_limit_down_deg = 8.0f;
    cfg.agr_slew_max_deg_s = 100.0f;  // wide open so the filter is what's measured
    cfg.agr_clear_min_nose_cm = 0.0f;  // ratchet off for the tracking checks
    cfg.agr_clear_min_tail_cm = 0.0f;
    cfg.agr_cal_zero_mm = 0.0f;
    cfg.agr_cal_gain_deg_m = 8.5f;
    cfg.agr_cal_sum_ref_mm = 1080.0f;
    agr_init(&a);
    agr_configure(&a, &cfg, 500.0f);

    // flat cruise: equal ranges, level pitch → setpoint ~0, all gates up
    for (int i = 0; i < 2000; i++) {
        feed(&a, 0, 540, (uint8_t) i);
        feed(&a, 1, 540, (uint8_t) i);
        advance_distance(0.01f);
        agr_update(&a, &motor, &imu, &tm, 0.002f);
    }
    CHECK(a.gates_f == 63.0f);
    CHECK(fabsf(a.setpoint) < 0.1f);

    // uphill ahead: tail reads longer → γ positive → nose-up setpoint builds over ~filter_m
    // (nose longer would be downhill: q̂ = +, γ = pitch − q̂ = −)
    for (int i = 0; i < 2000; i++) {
        feed(&a, 0, 540, (uint8_t) i);
        feed(&a, 1, 700, (uint8_t) i);
        advance_distance(0.01f);
        agr_update(&a, &motor, &imu, &tm, 0.002f);
    }
    float expect = 0.5f * (0.160f * 8.5f);  // strength · |q̂| (pitch stubbed level)
    CHECK(a.setpoint > expect * 0.8f && a.setpoint <= expect + 0.01f);

    // pitch actually contributes: constant nonzero tilt, equal ranges (q̂ = 0),
    // shifts the settled setpoint by strength · pitch_deg relative to the flat
    // baseline above — this fails if the ring lookup were ever stubbed to 0.
    {
        AGR d;
        agr_init(&d);
        agr_configure(&d, &cfg, 500.0f);
        imu.pitch = 2.0f;
        for (int i = 0; i < 2000; i++) {
            feed(&d, 0, 540, (uint8_t) i);
            feed(&d, 1, 540, (uint8_t) i);
            advance_distance(0.01f);
            agr_update(&d, &motor, &imu, &tm, 0.002f);
        }
        float pitch_expect = 0.5f * 2.0f;  // strength · pitch_deg (q̂ = 0)
        CHECK(d.setpoint > pitch_expect * 0.8f && d.setpoint <= pitch_expect + 0.01f);
        imu.pitch = 0.0f;
    }

    // pitch is lag-selective, not live: with a few ring ticks of lag, a step in
    // pitch must not show up in γ until the lag clears — pins the ring lookup
    // against being replaced by either a live read or a constant stub.
    {
        AGR e;
        RefloatConfig lag_cfg = cfg;
        lag_cfg.agr_cal_lag_ms = 6.0f;  // 3 ticks of lag @ 500 Hz
        agr_init(&e);
        agr_configure(&e, &lag_cfg, 500.0f);
        imu.pitch = 0.0f;
        for (int i = 0; i < 500; i++) {  // settle at pitch = 0
            feed(&e, 0, 540, (uint8_t) i);
            feed(&e, 1, 540, (uint8_t) i);
            advance_distance(0.01f);
            agr_update(&e, &motor, &imu, &tm, 0.002f);
        }
        imu.pitch = 4.0f;  // step
        for (int i = 0; i < 3; i++) {  // still inside the lag window
            feed(&e, 0, 540, (uint8_t) i);
            feed(&e, 1, 540, (uint8_t) i);
            advance_distance(0.01f);
            agr_update(&e, &motor, &imu, &tm, 0.002f);
        }
        CHECK(fabsf(e.gamma_f_deg) < 0.05f);  // lagged read hasn't seen the step yet
        for (int i = 0; i < 2000; i++) {  // well past the lag; the step must land
            feed(&e, 0, 540, (uint8_t) i);
            feed(&e, 1, 540, (uint8_t) i);
            advance_distance(0.01f);
            agr_update(&e, &motor, &imu, &tm, 0.002f);
        }
        CHECK(e.gamma_f_deg > 3.0f);
        imu.pitch = 0.0f;
    }

    // beam-above-ground uses the LAGGED pitch, not the static mount angle: an
    // established nose beam must go insane once an extreme, settled deck pitch
    // pulls its effective depression (theta_nose − pitch) below the 2° minimum,
    // even though the static 17° mount angle alone would still read as sane.
    {
        AGR h;
        agr_init(&h);
        agr_configure(&h, &cfg, 500.0f);
        for (int i = 0; i < 200; i++) {  // establish valid_nose_ok at level pitch
            feed(&h, 0, 540, (uint8_t) i);
            feed(&h, 1, 540, (uint8_t) i);
            advance_distance(0.01f);
            agr_update(&h, &motor, &imu, &tm, 0.002f);
        }
        CHECK(((uint32_t) h.gates_f & 4u) != 0u);  // valid_nose established

        imu.pitch = 20.0f;  // extreme, settled pitch: theta_nose(17°) − pitch(20°) < 2°
        for (int i = 0; i < 200; i++) {  // past the lag; window turns over
            feed(&h, 0, 540, (uint8_t) i);
            feed(&h, 1, 540, (uint8_t) i);
            advance_distance(0.01f);
            agr_update(&h, &motor, &imu, &tm, 0.002f);
        }
        CHECK(((uint32_t) h.gates_f & 4u) == 0u);  // valid_nose collapses
        CHECK(
            ((uint32_t) h.gates_f & 8u) != 0u
        );  // valid_tail unaffected (theta_tail + pitch opens up)
        imu.pitch = 0.0f;
    }

    // tail stream stops: link_tail drops, setpoint unwinds toward 0 with travel
    for (int i = 0; i < 4000; i++) {
        feed(&a, 0, 540, (uint8_t) i);
        advance_time_past_timeout();
        advance_distance(0.01f);
        agr_update(&a, &motor, &imu, &tm, 0.002f);
    }
    CHECK(((uint32_t) a.gates_f & 2u) == 0u);
    CHECK(fabsf(a.setpoint) < 0.2f);

    // the ratchet holds/retreats where tracking cannot: trust down (nose link
    // lost, γ_f unwound to ~0) while the tail beam watches the board close on
    // ground. Last pair (540, 220): q̂ = (0.540−0.220)·8.5 = 2.72°;
    // c_tail = 0.220·sin(17° + 2.72°) ≈ 0.074 m, strictly below the 8 cm minimum —
    // the tail end retreats one slew step every tick regardless of tracking.
    cfg.agr_clear_min_nose_cm = 8.0f;
    cfg.agr_clear_min_tail_cm = 8.0f;
    agr_configure(&a, &cfg, 500.0f);
    restore_time();

    // post-engage, single-sided window: a fresh engage with only the nose frame
    // landed must not have the ratchet read the still-NaN tail range as "beam on
    // the ground" and slam a single-tick step — it must stay near 0.
    {
        AGR b;
        agr_init(&b);
        agr_configure(&b, &cfg, 500.0f);
        feed(&b, 0, 540, 0);
        agr_update(&b, &motor, &imu, &tm, 0.002f);
        CHECK(fabsf(b.setpoint) < 0.1f);
    }

    for (int i = 0; i < 500; i++) {  // re-establish the pair and trust
        feed(&a, 0, 540, (uint8_t) i);
        feed(&a, 1, 220, (uint8_t) i);
        advance_distance(0.01f);
        agr_update(&a, &motor, &imu, &tm, 0.002f);
    }
    for (int i = 0; i < 4000; i++) {  // nose dies; tracking unwinds; tail retreats every tick
        feed(&a, 1, 220, (uint8_t) i);
        advance_time_past_timeout();
        advance_distance(0.01f);
        agr_update(&a, &motor, &imu, &tm, 0.002f);
    }
    CHECK(a.setpoint == -8.0f);  // saturated at the down limit — retreat never stops on its own

    // tail now dies too: a lost beam removes ITS end's ratchet entirely — the
    // forced retreat releases, and tracking (settled near 0, untrusted) takes
    // the setpoint back at the same slew rate.
    for (int i = 0; i < 4000; i++) {
        advance_time_past_timeout();
        advance_distance(0.01f);
        agr_update(&a, &motor, &imu, &tm, 0.002f);
    }
    CHECK(((uint32_t) a.gates_f & 2u) == 0u);
    CHECK(fabsf(a.setpoint) < 0.2f);

    // blind-but-linked beam: a beam that stops validating must release the
    // ratchet even while its link stays up — a frozen-but-still-linked range
    // must not keep reading as an active reason to retreat. Nose is already
    // dead (link down, from above); now tail goes sentinel-only without ever
    // losing link, isolating this from the link-loss case just proved.
    {
        AGR k;
        agr_init(&k);
        agr_configure(&k, &cfg, 500.0f);
        restore_time();
        for (int i = 0; i < 500; i++) {  // establish the pair and trust
            feed(&k, 0, 540, (uint8_t) i);
            feed(&k, 1, 220, (uint8_t) i);
            advance_distance(0.01f);
            agr_update(&k, &motor, &imu, &tm, 0.002f);
        }
        for (int i = 0; i < 4000; i++) {  // nose dies; tracking unwinds; tail retreats alone
            feed(&k, 1, 220, (uint8_t) i);
            advance_time_past_timeout();
            advance_distance(0.01f);
            agr_update(&k, &motor, &imu, &tm, 0.002f);
        }
        CHECK(k.setpoint == -8.0f);  // saturated, purely off c_tail

        for (int i = 0; i < 300; i++) {  // tail now sentinel-only; link stays up throughout
            feed(&k, 1, AGR_NO_RETURN, (uint8_t) i);
            advance_distance(0.01f);
            agr_update(&k, &motor, &imu, &tm, 0.002f);
        }
        CHECK(((uint32_t) k.gates_f & 2u) != 0u);  // link_tail is still up (never timed out)
        CHECK(((uint32_t) k.gates_f & 8u) == 0u);  // valid_tail has collapsed
        CHECK(fabsf(k.setpoint) < 0.2f);  // the ratchet releases; tracking recovers at slew rate
    }

    // signed link-age guard: a frame stamped newer than "now" (rx race between
    // the CAN handler latching the tick and this read) must still read as
    // linked, not wrap an unsigned age into billions of ticks.
    {
        AGR c;
        agr_init(&c);
        agr_configure(&c, &cfg, 500.0f);
        restore_time();
        feed(&c, 0, 540, 0);
        feed(&c, 1, 540, 0);
        c.last_rx_nose_tick = 5;  // race: stamped newer than the "now" below
        tm.now = 0;
        host_now_ticks = 0;
        agr_update(&c, &motor, &imu, &tm, 0.002f);
        CHECK(((uint32_t) c.gates_f & 1u) != 0u);
    }
    restore_time();

    // calibration feed gates on a freshly-drained sane pair this tick, not the
    // held values — else a 500 Hz main loop over ~100 Hz frames inflates n ~5x.
    {
        AGR g;
        agr_init(&g);
        agr_configure(&g, &cfg, 500.0f);
        g.cal_running = true;
        int fed_ticks = 0;
        for (int i = 0; i < 100; i++) {
            if (i % 5 == 0) {  // ~100 Hz real frames over a 500 Hz loop
                feed(&g, 0, 540, (uint8_t) (i / 5));
                feed(&g, 1, 540, (uint8_t) (i / 5));
                fed_ticks++;
            }
            advance_distance(0.01f);
            agr_update(&g, &motor, &imu, &tm, 0.002f);
        }
        CHECK(g.cal_state.acc[0].n == (uint32_t) fed_ticks);
    }

    // NaN-landing config values are inert, not actuating: cal outputs land at
    // {0, 0, 0} (gain 0 keeps q̂ = 0; sum_ref 0 keeps the pair gate refusing
    // trust rather than reading a bogus residual) and mount angles land 20°.
    {
        AGR f;
        RefloatConfig nan_cfg = cfg;
        nan_cfg.agr_cal_zero_mm = NAN;
        nan_cfg.agr_cal_gain_deg_m = NAN;
        nan_cfg.agr_cal_sum_ref_mm = NAN;
        nan_cfg.agr_mount_angle_nose_deg = NAN;
        nan_cfg.agr_mount_angle_tail_deg = NAN;
        agr_init(&f);
        agr_configure(&f, &nan_cfg, 500.0f);
        CHECK(f.cal.zero_m == 0.0f);
        CHECK(f.cal.gain_deg_per_m == 0.0f);
        CHECK(f.cal.sum_ref_m == 0.0f);
        CHECK(fabsf(f.cal.theta_nose_rad - 20.0f * AGR_DEG2RAD) < 1e-6f);
        CHECK(fabsf(f.cal.theta_tail_rad - 20.0f * AGR_DEG2RAD) < 1e-6f);
    }

    // gain <= 0 means uncalibrated: sum_ref must land at 0 alongside it so the
    // pair gate refuses trust even when sum_ref was independently configured to
    // a plausible flat-floor value (PROBE1: gain=0, sum_ref=1080mm, nonzero
    // pitch — the chord path must go dark, not track raw pitch as if q̂ = 0 grade).
    {
        AGR p;
        RefloatConfig probe_cfg = cfg;
        probe_cfg.agr_cal_gain_deg_m = 0.0f;
        probe_cfg.agr_cal_sum_ref_mm = 1080.0f;
        probe_cfg.agr_clear_min_nose_cm = 0.0f;  // isolate the chord/trust path from the ratchet
        probe_cfg.agr_clear_min_tail_cm = 0.0f;
        agr_init(&p);
        agr_configure(&p, &probe_cfg, 500.0f);
        CHECK(p.cal.sum_ref_m == 0.0f);
        imu.pitch = 5.0f;
        for (int i = 0; i < 50; i++) {  // the first half metre after engage
            feed(&p, 0, 540, (uint8_t) i);
            feed(&p, 1, 540, (uint8_t) i);
            advance_distance(0.01f);
            agr_update(&p, &motor, &imu, &tm, 0.002f);
        }
        CHECK(!p.trust.trusted);
        CHECK_NEAR(p.setpoint, 0.0f, 0.01f);
        for (int i = 0; i < 2000; i++) {
            feed(&p, 0, 540, (uint8_t) i);
            feed(&p, 1, 540, (uint8_t) i);
            advance_distance(0.01f);
            agr_update(&p, &motor, &imu, &tm, 0.002f);
        }
        CHECK(!p.trust.trusted);
        CHECK_NEAR(p.setpoint, 0.0f, 0.01f);

        // the gain guard alone, with the pair gate satisfied: force a matching sum
        // reference past configure so the pair gate would re-arm, and the cal bit
        // must still hold trust down
        p.cal.sum_ref_m = 1.08f;
        for (int i = 0; i < 2000; i++) {
            feed(&p, 0, 540, (uint8_t) i);
            feed(&p, 1, 540, (uint8_t) i);
            advance_distance(0.01f);
            agr_update(&p, &motor, &imu, &tm, 0.002f);
        }
        CHECK(p.trust.pair_ok && !p.trust.cal_ok && !p.trust.trusted);
        CHECK(((uint32_t) p.gates_f & 32u) == 0u);
        CHECK_NEAR(p.setpoint, 0.0f, 0.01f);
        imu.pitch = 0.0f;
    }

    // health frames land per-side: the wire dispatch tells nose and tail apart
    // by CAN offset alone, so a mixed-up bool at the call site would silently
    // cross-write the other side's mirrors — this is the only place that bites.
    {
        AGR m;
        agr_init(&m);
        uint8_t nose_frame[7] = {1, 12, 3, 0, 88, 0, 0xAB};
        agr_handle_health_frame(&m, true, nose_frame, 7);
        CHECK(m.node_nose_status == 1.0f);
        CHECK(m.node_nose_gate_pct == 12.0f);
        CHECK(m.node_nose_sat == 3.0f);
        CHECK(m.node_nose_temp_c == 24.0f);  // 88 - 64
        CHECK(m.node_nose_cfg_crc == (float) 0xAB);
        CHECK(m.node_tail_status == 0.0f);
        CHECK(m.node_tail_cfg_crc == 0.0f);

        uint8_t tail_frame[7] = {2, 45, 6, 0, 100, 0, 0xCD};
        agr_handle_health_frame(&m, false, tail_frame, 7);
        CHECK(m.node_tail_status == 2.0f);
        CHECK(m.node_tail_gate_pct == 45.0f);
        CHECK(m.node_tail_sat == 6.0f);
        CHECK(m.node_tail_temp_c == 36.0f);  // 100 - 64
        CHECK(m.node_tail_cfg_crc == (float) 0xCD);
        CHECK(m.node_nose_status == 1.0f);  // unchanged by the tail frame
        CHECK(m.node_nose_cfg_crc == (float) 0xAB);
    }

    return t_done("test_agr");
}
