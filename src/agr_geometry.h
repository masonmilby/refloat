#pragma once
#include <stdbool.h>
#include <stdint.h>

#define AGR_PITCH_RING 32

typedef struct {
    float pitch[AGR_PITCH_RING];
    uint8_t head;
    uint8_t count;
} AgrPitchRing;

void agr_pitch_ring_init(AgrPitchRing *r);
void agr_pitch_ring_push(AgrPitchRing *r, float pitch_rad);
float agr_pitch_ring_at(const AgrPitchRing *r, float lag_ticks);
