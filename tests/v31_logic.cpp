#include "commands.h"
#include "v31.h"
#include <cassert>

int main() {
  JsonDocument doc;
  auto valid = [&](const char *frame) {
    return decodeCommand(frame, strlen(frame), doc);
  };
  auto live = [&](const char *frame) {
    return valid(frame) && refreshesLink(doc["cmd"]);
  };
  assert(live(R"({"cmd":"heartbeat"})"));
  assert(live(R"({"cmd":"motor_arm","armed":true})"));
  assert(live(R"({"cmd":"estop","active":true})"));
  assert(live(R"({"cmd":"servo_test","active":true,"rudder":12,"fin":0})"));
  assert(live(R"({"cmd":"set_targets","rpm":123,"fin_enabled":false})"));
  assert(!live(R"({"cmd":"motor_arm","armed":"true"})"));
  assert(!live(R"({"cmd":"estop"})"));
  assert(!live(R"({cmd:"heartbeat"})"));
  assert(!live(R"({"cmd":"set_targets","rpm":+1})"));
  assert(!live(R"({"cmd":"set_targets","rpm":01})"));
  assert(live(R"({"cmd":"set_targets","roll":-2.1e-2})"));
  assert(!live(R"({"cmd":"set_targets","rpm":1e100})"));
  assert(!live(R"({"cmd":"set_targets","rpm":false})"));
  assert(!live(R"({"cmd":"heartbeat"}{})"));
  assert(!live(R"({"cmd":"heartbeat","cmd":"heartbeat"})"));
  assert(!live(R"({"cmd":"unknown","msg":"heartbeat"})"));
  assert(!live(R"({"cmd":"set_alarm","active":true,"msg":"heartbeat"})"));
  assert(!live(R"({"cmd":"set_buzzer","muted":true})"));
  assert(valid(R"({"cmd":"set_buzzer","muted":true})"));
  assert(valid(
      R"({"cmd":"set_pid","loop":"rpm","kp":1,"ki":0,"kd":0,"save":true})"));
  assert(valid(
      R"({"cmd":"servo_cal","channel":"fin","center_us":1500,"trim_deg":0,"min_deg":-30,"max_deg":30,"reversed":false,"save":false})"));
  assert(!driveVoltageOK(6.79f) && driveVoltageOK(6.8f) &&
         !driveVoltageOK(8.6f));
  assert(quadratureDelta(0, 1) + quadratureDelta(1, 3) + quadratureDelta(3, 2) +
             quadratureDelta(2, 0) ==
         4);
  assert(quadratureDelta(0, 3) == 0 && quadratureDelta(1, 0) == -1);
}
