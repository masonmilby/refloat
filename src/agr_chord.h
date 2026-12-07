// Copyright 2026 Mason Milburn
//
// This file is part of the Refloat VESC package.
//
// Refloat VESC package is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by the
// Free Software Foundation, either version 3 of the License, or (at your
// option) any later version.
//
// Refloat VESC package is distributed in the hope that it will be useful, but
// WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY
// or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
// more details.
//
// You should have received a copy of the GNU General Public License along with
// this program. If not, see <http://www.gnu.org/licenses/>.

#pragma once
#include <stdbool.h>
#include <stdint.h>

// The node's wire sentinel, retyped from esp_tof's lib/pipeline PIPE_NO_RETURN.
#define AGR_NO_RETURN 0xFFFF
#define AGR_BLIND_ZONE_M 0.10f
#define AGR_DEG2RAD 0.017453293f
#define AGR_RAD2DEG 57.29578f
// Below 2 degrees against gravity a beam cannot be measuring near-field ground.
#define AGR_MIN_DEPRESSION_RAD (2.0f * AGR_DEG2RAD)

typedef struct {
    float zero_m;
    float gain_deg_per_m;
    float sum_ref_m;
    float theta_nose_rad;
    float theta_tail_rad;
} AgrChordCal;

float agr_chord_q_deg(const AgrChordCal *cal, float r_nose_m, float r_tail_m);
float agr_chord_sum_resid_m(const AgrChordCal *cal, float r_nose_m, float r_tail_m);
float agr_clearance_m(float range_m, float theta_rad, float q_deg, bool nose);
bool agr_sample_sane(uint16_t range_mm, float depression_rad, float ceiling_m);
