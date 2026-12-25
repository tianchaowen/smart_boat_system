#pragma once
#include <stdint.h>

// Closeout: 0 = J_WATER ADC, 1 = independent J_EC11. Legacy shared header: ADC only.
#ifndef V31_SPLIT_EC11
#define V31_SPLIT_EC11 0
#endif
#if V31_SPLIT_EC11 != 0 && V31_SPLIT_EC11 != 1
#error "V31_SPLIT_EC11 must be 0 or 1"
#endif
constexpr int PIN_EC11_A = 10;
constexpr int PIN_EC11_B = 11;
constexpr float WATER_FULL_MV = 3100.0f;  // Initial estimate, calibrate at full travel.
constexpr float DRIVE_MIN_V = 6.8f;
constexpr float DRIVE_MAX_V = 8.6f;
constexpr float VOLT_R1_KOHM = 10.0f;
constexpr float VOLT_R2_KOHM = 2.2f;

constexpr float protectedRailVolts(float mv) {
  return mv * (VOLT_R1_KOHM + VOLT_R2_KOHM) / (1000.0f * VOLT_R2_KOHM);
}
constexpr bool driveVoltageOK(float v) {
  return v >= DRIVE_MIN_V && v < DRIVE_MAX_V;
}

// 00 -> 01 -> 11 -> 10 -> 00. Reject simultaneous changes on both inputs.
constexpr int quadratureDelta(uint8_t oldAB, uint8_t newAB) {
  return ((oldAB ^ newAB) == 1 || (oldAB ^ newAB) == 2)
      ? (((oldAB >> 1) ^ (newAB & 1)) ? 1 : -1) : 0;
}

static_assert(protectedRailVolts(1100) > 6.099f && protectedRailVolts(1100) < 6.101f, "Divider");
static_assert(!driveVoltageOK(0) && !driveVoltageOK(6.79f) && driveVoltageOK(7.4f)
              && driveVoltageOK(8.4f) && !driveVoltageOK(8.6f), "Motor voltage interlock");
static_assert(quadratureDelta(0,1) + quadratureDelta(1,3) + quadratureDelta(3,2)
              + quadratureDelta(2,0) == 4 && quadratureDelta(1,0) == -1
              && quadratureDelta(0,3) == 0, "Quadrature");
