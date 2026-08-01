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
    return t_done("test_agr");
}
