// forks/refloat/tests/test_sfilt.c
#include "agr_control.h"
#include "t.h"

#include <math.h>

int main(void) {
    AgrSpatialFilter f;
    agr_sfilt_init(&f);

    // step response in distance: ~63% after filter_m of travel (100 steps of 10 mm)
    for (int i = 0; i < 100; i++) {
        agr_sfilt_update(&f, 10.0f, 0.010f, 1.0f, 1.0f);
    }
    CHECK(f.y_deg > 6.0f && f.y_deg < 6.6f);

    // stopped board holds regardless of input
    float held = f.y_deg;
    for (int i = 0; i < 50; i++) {
        agr_sfilt_update(&f, -10.0f, 0.0f, 1.0f, 1.0f);
    }
    CHECK(fabsf(f.y_deg - held) < 1e-6f);

    // trust loss decays toward zero over filter_m of travel
    for (int i = 0; i < 100; i++) {
        agr_sfilt_update(&f, 10.0f, 0.010f, 0.0f, 1.0f);
    }
    CHECK(f.y_deg < held * 0.4f && f.y_deg > 0.0f);

    // deadzone: exact zero inside, continuous at the edge
    CHECK(agr_deadzone_deg(0.4f, 0.5f) == 0.0f);
    CHECK(agr_deadzone_deg(-0.4f, 0.5f) == 0.0f);
    CHECK(fabsf(agr_deadzone_deg(0.6f, 0.5f) - 0.1f) < 1e-6f);
    CHECK(fabsf(agr_deadzone_deg(-0.6f, 0.5f) + 0.1f) < 1e-6f);
    return t_done("test_sfilt");
}
