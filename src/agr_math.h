#pragma once
#include "agr_chord.h"

static inline void agr_slewf(float *value, float target, float step) {
    if (target > *value + step) {
        *value += step;
    } else if (target < *value - step) {
        *value -= step;
    } else {
        *value = target;
    }
}
