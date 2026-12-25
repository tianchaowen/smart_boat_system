#include "commands.h"
#include "v31.h"
#include <cassert>
#include <string>
using String = std::string;
bool estopActive, servoTestMode, motorArmed, motorEnabled, mpuOnline, mpuFault,
    linkLost, hostLinkSeen;
bool buzzerMuted, localAlarm, remoteAlarm, finEnabled;
unsigned long lastHostLinkMs, tick, udpHeartbeats;
unsigned long millis() { return tick; }
float motorPwm, targetRpm, targetHeading, targetRoll, rudderAngle, finAngle,
    rudderBladeAngle, rawBatteryV, servoTestRudder, servoTestFin;
int lcdRowPhase, rudderPulseUs, finPulseUs, duty, awake;
String remoteFaultMsg, estopReason;
enum {
  LOW,
  HIGH,
  PIN_DRV_SLEEP,
  PIN_DRV_IN2,
  PIN_SERVO_PWM,
  PIN_FIN_PWM,
  PIN_BUZZER,
  MOTOR_PWM_MAX_DUTY = 1023,
  LINK_WATCHDOG_MS = 3000,
  RUDDER_MECH_MAX_DEG = 34,
  FIN_MECH_MAX_DEG = 30
};
struct Pid {
  float kp, ki, kd;
  void reset() {}
} rpmPID, headingPID, rollPID;
struct Cal {
  float centerUs, trimDeg, minDeg, maxDeg;
  bool reversed;
} rudderCal, finCal;
void digitalWrite(int p, int v) {
  if (p == PIN_DRV_SLEEP)
    awake = v;
}
void writeMotorDuty(unsigned v) { duty = v; }
void saveConfigToNvs() {}
void resetConfigToDefaults() {}
void sanitizeServoCal(Cal &, float) {}
void applyServoOutput(int, float, Cal, float, int *) {}
float computeRudderBladeDeg(float v) { return v; }
float constrainFloat(float v, float lo, float hi) {
  return v < lo ? lo : v > hi ? hi : v;
}
#include "extracted.h"
int main() {
  String arm = R"({"cmd":"motor_arm","armed":true})";
  tick = 1;
  rawBatteryV = 7.5;
  handleCommand(arm, false);
  assert(!motorArmed);
  mpuOnline = true;
  rawBatteryV = 6.7;
  handleCommand(arm, false);
  assert(!motorArmed);
  rawBatteryV = 7.5;
  handleCommand(arm, false);
  assert(motorArmed);
  handleCommand(R"({"cmd":"set_targets","rpm":300})", false);
  setMotorOutput(50);
  assert(awake && duty > 0);
  mpuFault = true;
  setMotorOutput(50);
  assert(!awake && !duty);
  mpuFault = false;
  tick = 100;
  handleCommand(R"({"cmd":"heartbeat"})", true);
  assert(udpHeartbeats == 1);
  tick = 3099;
  handleCommand(R"({"cmd":"set_buzzer","muted":true})", false);
  handleCommand(R"({"cmd":"motor_arm","armed":"true"})", true);
  assert(buzzerMuted && lastHostLinkMs == 100);
  checkLinkWatchdog(3100);
  assert(motorArmed);
  checkLinkWatchdog(3101);
  assert(!awake && !motorArmed && linkLost && estopActive && targetRpm == 0);
  handleCommand(arm, false);
  assert(!motorArmed);
  handleCommand(R"({"cmd":"estop","active":false})", false);
  assert(!motorArmed && !estopActive);
  handleCommand(arm, false);
  assert(motorArmed);
  handleCommand(R"({"cmd":"servo_test","active":true})", false);
  assert(!motorArmed && servoTestMode);
  handleCommand(arm, false);
  assert(!motorArmed);
  handleCommand(R"({"cmd":"estop","active":true})", false);
  assert(estopActive && !servoTestMode);
}
