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
    c->agr_lag_ms = 10.0f;
    c->agr_mount_angle_front = 17.0f;
    c->agr_mount_angle_rear = 17.0f;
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
    cfg.agr_deadzone = 0.0f;
    cfg.agr_clamp_up = 8.0f;
    cfg.agr_clamp_down = 8.0f;
    cfg.agr_slew = 100.0f;             // wide open so the filter is what's measured
    cfg.agr_floor_cm = 0.0f;           // floor off for the tracking checks
    cfg.agr_cal_zero_mm = 0.0f;
    cfg.agr_cal_gain = 8.5f;
    cfg.agr_cal_sum_ref_mm = 1080.0f;
    agr_init(&a);
    agr_configure(&a, &cfg, 500.0f);

    // flat cruise: equal ranges, level pitch → setpoint ~0, all gates up
    for (int i = 0; i < 2000; i++) {
        feed(&a, 0, 540, (uint8_t) i);
        feed(&a, 1, 540, (uint8_t) i);
        advance_distance(0.01f);
        agr_update(&a, &motor, &imu, &tm, &cfg, 0.002f);
    }
    CHECK(a.gates_f == 31.0f);
    CHECK(fabsf(a.setpoint) < 0.1f);

    // uphill ahead: rear reads longer → γ positive → nose-up setpoint builds over ~filter_m
    // (front longer would be downhill: q̂ = +, γ = pitch − q̂ = −)
    for (int i = 0; i < 2000; i++) {
        feed(&a, 0, 540, (uint8_t) i);
        feed(&a, 1, 700, (uint8_t) i);
        advance_distance(0.01f);
        agr_update(&a, &motor, &imu, &tm, &cfg, 0.002f);
    }
    float expect = 0.5f * (0.160f * 8.5f);   // strength · |q̂| (pitch stubbed level)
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
            agr_update(&d, &motor, &imu, &tm, &cfg, 0.002f);
        }
        float pitch_expect = 0.5f * 2.0f;   // strength · pitch_deg (q̂ = 0)
        CHECK(d.setpoint > pitch_expect * 0.8f && d.setpoint <= pitch_expect + 0.01f);
        imu.pitch = 0.0f;
    }

    // pitch is lag-selective, not live: with a few ring ticks of lag, a step in
    // pitch must not show up in γ until the lag clears — pins the ring lookup
    // against being replaced by either a live read or a constant stub.
    {
        AGR e;
        RefloatConfig lag_cfg = cfg;
        lag_cfg.agr_lag_ms = 6.0f;           // 3 ticks of lag @ 500 Hz
        agr_init(&e);
        agr_configure(&e, &lag_cfg, 500.0f);
        imu.pitch = 0.0f;
        for (int i = 0; i < 500; i++) {       // settle at pitch = 0
            feed(&e, 0, 540, (uint8_t) i);
            feed(&e, 1, 540, (uint8_t) i);
            advance_distance(0.01f);
            agr_update(&e, &motor, &imu, &tm, &lag_cfg, 0.002f);
        }
        imu.pitch = 4.0f;                     // step
        for (int i = 0; i < 3; i++) {          // still inside the lag window
            feed(&e, 0, 540, (uint8_t) i);
            feed(&e, 1, 540, (uint8_t) i);
            advance_distance(0.01f);
            agr_update(&e, &motor, &imu, &tm, &lag_cfg, 0.002f);
        }
        CHECK(fabsf(e.gamma_f_deg) < 0.05f);   // lagged read hasn't seen the step yet
        for (int i = 0; i < 2000; i++) {       // well past the lag; the step must land
            feed(&e, 0, 540, (uint8_t) i);
            feed(&e, 1, 540, (uint8_t) i);
            advance_distance(0.01f);
            agr_update(&e, &motor, &imu, &tm, &lag_cfg, 0.002f);
        }
        CHECK(e.gamma_f_deg > 3.0f);
        imu.pitch = 0.0f;
    }

    // rear stream stops: link_r drops, setpoint unwinds toward 0 with travel
    for (int i = 0; i < 4000; i++) {
        feed(&a, 0, 540, (uint8_t) i);
        advance_time_past_timeout();
        advance_distance(0.01f);
        agr_update(&a, &motor, &imu, &tm, &cfg, 0.002f);
    }
    CHECK(((uint32_t) a.gates_f & 2u) == 0u);
    CHECK(fabsf(a.setpoint) < 0.2f);

    // floor bites where tracking cannot: trust down (front link lost, γ_f unwound to ~0)
    // while the rear beam watches the tail close on ground. Last pair (540, 220):
    // q̂ = (0.540−0.220)·8.5 = 2.72°; c_r = 0.220·sin(17° + 2.72°) ≈ 0.074 m < floor 0.08
    // → ceiling = 8·(0.074−0.080)/0.08 ≈ −0.58°: active push with zero tracking demand.
    cfg.agr_floor_cm = 8.0f;
    cfg.agr_band_cm = 8.0f;
    agr_configure(&a, &cfg, 500.0f);
    restore_time();

    // post-engage, single-sided window: a fresh engage with only the front frame
    // landed must not have the floor read the still-NaN rear range as "beam on
    // the ground" and slam a single-tick step — it must stay near 0.
    {
        AGR b;
        agr_init(&b);
        agr_configure(&b, &cfg, 500.0f);
        feed(&b, 0, 540, 0);
        agr_update(&b, &motor, &imu, &tm, &cfg, 0.002f);
        CHECK(fabsf(b.setpoint) < 0.1f);
    }

    for (int i = 0; i < 500; i++) {           // re-establish the pair and trust
        feed(&a, 0, 540, (uint8_t) i);
        feed(&a, 1, 220, (uint8_t) i);
        advance_distance(0.01f);
        agr_update(&a, &motor, &imu, &tm, &cfg, 0.002f);
    }
    for (int i = 0; i < 4000; i++) {           // front dies; tracking unwinds; floor holds
        feed(&a, 1, 220, (uint8_t) i);
        advance_time_past_timeout();
        advance_distance(0.01f);
        agr_update(&a, &motor, &imu, &tm, &cfg, 0.002f);
    }
    CHECK(a.setpoint < -0.4f);                // without the floor stage this ends ≈ 0

    // rear now dies too: a lost beam removes ITS end's floor protection — the
    // held push must release toward the corridor-free value at slew rate,
    // not hold −0.58 forever off a frozen clearance.
    for (int i = 0; i < 4000; i++) {
        advance_time_past_timeout();
        advance_distance(0.01f);
        agr_update(&a, &motor, &imu, &tm, &cfg, 0.002f);
    }
    CHECK(((uint32_t) a.gates_f & 2u) == 0u);
    CHECK(a.setpoint > -0.2f);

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
        c.last_rx_f_tick = 5;              // race: stamped newer than the "now" below
        tm.now = 0;
        host_now_ticks = 0;
        agr_update(&c, &motor, &imu, &tm, &cfg, 0.002f);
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
            if (i % 5 == 0) {               // ~100 Hz real frames over a 500 Hz loop
                feed(&g, 0, 540, (uint8_t) (i / 5));
                feed(&g, 1, 540, (uint8_t) (i / 5));
                fed_ticks++;
            }
            advance_distance(0.01f);
            agr_update(&g, &motor, &imu, &tm, &cfg, 0.002f);
        }
        CHECK(g.cal_state.acc[0].n == (uint32_t) fed_ticks);
    }

    // NaN-landing config values are inert, not actuating: cal outputs land at
    // {0, 0, 0} (gain 0 keeps q̂ = 0; sum_ref 0 keeps the pair gate refusing
    // trust rather than reading a bogus residual) and mount angles land 17°.
    {
        AGR f;
        RefloatConfig nan_cfg = cfg;
        nan_cfg.agr_cal_zero_mm = NAN;
        nan_cfg.agr_cal_gain = NAN;
        nan_cfg.agr_cal_sum_ref_mm = NAN;
        nan_cfg.agr_mount_angle_front = NAN;
        nan_cfg.agr_mount_angle_rear = NAN;
        agr_init(&f);
        agr_configure(&f, &nan_cfg, 500.0f);
        CHECK(f.cal.zero_m == 0.0f);
        CHECK(f.cal.gain_deg_per_m == 0.0f);
        CHECK(f.cal.sum_ref_m == 0.0f);
        CHECK(fabsf(f.cal.theta_f_rad - 17.0f * AGR_DEG2RAD) < 1e-6f);
        CHECK(fabsf(f.cal.theta_r_rad - 17.0f * AGR_DEG2RAD) < 1e-6f);
    }

    return t_done("test_agr");
}
