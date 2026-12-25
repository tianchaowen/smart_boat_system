// Smart Boat V3.1-DIP, ESP32-S3 N16R8. Derived from ship_mcu_controller.
// See README.md for the two mutually exclusive EC11 wiring configurations.
#include "v31.h"
struct ServoCal;

#include <Wire.h>
#include <math.h>
#if defined(ESP32)
  #include <Preferences.h>
#endif

// ================= 板级版本与用户可调配置 =================
#define PCB_REVISION "V3.1-DIP"

// 1 = 启用 Wi-Fi UDP 无线回传（ADC 全部位于 ADC1 GPIO4/5，与 Wi-Fi 完全无冲突！）；0 = 仅 USB 串口调试
#ifndef USE_WIFI
#define USE_WIFI 0
#endif

// Motor Hall A is counted on rising edges. EC11 never shares this interrupt.
#define ENCODER_MODE 1
// JGA25-370 编码器输出轴每转脉冲数 = 磁环基础脉冲(11) × 减速比（请按所购减速比微调，例如 1:30 约为 330）
const float ENCODER_PPR_OUTPUT_SHAFT = 330.0f;

// J_TEMP, GPIO15, R12 4.7k
#define USE_DS18B20        1

// J_LCD, 5V via U_LVL, PSB grounded
#define USE_LCD12864       1

// V3.1 分压与水位输入见 v31.h
// 沿用参考机构的舵机限位，上船前必须校准。
const float RUDDER_MECH_MAX_DEG = 34.0f;
const float FIN_MECH_MAX_DEG    = 30.0f;

// 通信看门狗超时（电机解锁或独立舵机调试期间超过 3.0s 未收到上位机帧/心跳即自动急停）
const unsigned long LINK_WATCHDOG_MS = 3000UL;

// 舵机与电机硬件 LEDC PWM 参数
const uint32_t SERVO_PWM_FREQ_HZ  = 50;    // 标准舵机 50Hz (20ms 周期)
const uint8_t  SERVO_PWM_RES_BITS = 14;    // 14-bit (1.22us/step 精度)
const uint32_t SERVO_PWM_MAX_DUTY = (1UL << SERVO_PWM_RES_BITS) - 1UL;
const uint32_t MOTOR_PWM_FREQ_HZ  = 1000;  // DRV8833 1kHz 硬件 PWM
const uint8_t  MOTOR_PWM_RES_BITS = 10;    // 10-bit (0..1023)
const uint32_t MOTOR_PWM_MAX_DUTY = (1UL << MOTOR_PWM_RES_BITS) - 1UL;

#if defined(ESP32) && (!defined(ESP_ARDUINO_VERSION_MAJOR) || ESP_ARDUINO_VERSION_MAJOR < 3)
  // Arduino-ESP32 2.x 通道分配：CH0/CH1 共用 Timer0 (50Hz)，CH2 使用 Timer1 (1kHz)
  const uint8_t LEDC_CH_RUDDER = 0;
  const uint8_t LEDC_CH_FIN    = 1;
  const uint8_t LEDC_CH_MOTOR  = 2;
#endif

#if defined(ESP32) && USE_WIFI
  #include <WiFi.h>
  #include <WiFiUdp.h>

  const char* WIFI_SSID     = "YOUR_WIFI_SSID";      // 修改为你的路由器或手机热点名称
  const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";  // 修改为 Wi-Fi 密码
  const char* PC_HOST_IP    = "192.168.1.100";       // 修改为电脑上位机所在局域网 IP
  const uint16_t PC_UDP_PORT    = 8888;              // 上位机 UDP 监听端口
  const uint16_t LOCAL_UDP_PORT = 8889;              // 单片机本地接收端口

  WiFiUDP udp;
  bool wifiConnected = false;
#endif

#if defined(ESP32)
  Preferences prefs;
#endif

// hardware/esp32_carrier_pcb_v31_dip/Pinout.csv
const int PIN_DRV_IN1    = 6;
const int PIN_DRV_IN2    = 7;
const int PIN_DRV_SLEEP  = 16;
const int PIN_ENCODER_A  = 42;
const int PIN_ENCODER_B  = 41;
const int PIN_SERVO_PWM  = 17;
const int PIN_FIN_PWM    = 18;
const int PIN_I2C_SDA    = 8;
const int PIN_I2C_SCL    = 9;
const int PIN_DS18B20    = 15;
const int PIN_WATER_ADC  = 4;
const int PIN_VOLT_ADC   = 5;
const int PIN_BUZZER     = 14;
const int PIN_LED_OK     = 1;
const int PIN_LED_ALARM  = 2;


const int PIN_LCD_CS     = 40;
const int PIN_LCD_SID    = 39;
const int PIN_LCD_SCLK   = 38;
const int PIN_LCD_RST    = 21;

#if V31_SPLIT_EC11
volatile int waterPercent = 0;
volatile uint8_t lastAB = 0;
volatile int partialSteps = 0;

uint8_t IRAM_ATTR readAB() {
  return (digitalRead(PIN_EC11_A) << 1) | digitalRead(PIN_EC11_B);
}

void IRAM_ATTR onWaterEdge() {
  const uint8_t ab = readAB();
  if (ab == lastAB) return;
  const int delta = quadratureDelta(lastAB, ab);
  lastAB = ab;
  partialSteps = delta ? partialSteps + delta : 0;
  if (partialSteps >= 4 || partialSteps <= -4) {
    int next = waterPercent + (partialSteps > 0 ? 1 : -1);
    waterPercent = next < 0 ? 0 : next > 100 ? 100 : next;
    partialSteps = 0;
  }
}
#endif
const unsigned long CONTROL_INTERVAL_MS = 50;   // 20Hz 控制周期
const unsigned long REPORT_INTERVAL_MS  = 100;  // 10Hz 遥测上报周期

volatile unsigned long encoderPulses = 0;
unsigned long lastDs18b20Ms = 0;
bool ds18b20Waiting = false;
bool ds18b20Seen    = false;
bool ds18b20Online  = false;
uint8_t ds18b20FailCount = 0;

// ================= 辅助工具 =================
float constrainFloat(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

// 船艉 10:16 转向连杆运动学：由舵机臂偏角 (±34°) 计算真实舵片偏角 (+20.22°..-20.70°)
float computeRudderBladeDeg(float servoDeg) {
  float a = constrainFloat(servoDeg, -RUDDER_MECH_MAX_DEG, RUDDER_MECH_MAX_DEG) * 0.0174532925f;
  float x = 27.0f + 10.0f * sinf(a);
  float y = 26.0f - 10.0f * cosf(a);
  float D = sqrtf((x + 32.0f) * (x + 32.0f) + y * y);
  if (D < 1e-3f) return 0.0f;
  float arg = (D * D + 256.0f - 3481.0f) / (32.0f * D);
  arg = constrainFloat(arg, -1.0f, 1.0f);
  float b = atan2f(y, x + 32.0f) - asinf(arg);
  return b * 57.2957795f;
}

// ================= PID 与舵机校准结构体 =================
struct PIDController {
  float kp, ki, kd;
  float integral;
  float prevError;
  float outMin, outMax;

  float compute(float setpoint, float measured, float dt) {
    if (dt <= 1e-4f) return 0.0f;
    float error = setpoint - measured;
    integral += error * dt;
    float maxI = (outMax - outMin) * 0.5f / (ki > 1e-5f ? ki : 1.0f);
    if (integral > maxI) integral = maxI;
    if (integral < -maxI) integral = -maxI;

    float derivative = (error - prevError) / dt;
    prevError = error;

    float output = kp * error + ki * integral + kd * derivative;
    if (output > outMax) output = outMax;
    if (output < outMin) output = outMin;
    return output;
  }

  void reset() {
    integral = 0.0f;
    prevError = 0.0f;
  }
};

struct ServoCal {
  float centerUs;
  float trimDeg;
  float minDeg;
  float maxDeg;
  bool  reversed;
};

void sanitizeServoCal(ServoCal& cal, float mechHardMax) {
  cal.centerUs = constrainFloat(cal.centerUs, 1200.0f, 1800.0f);
  cal.trimDeg  = constrainFloat(cal.trimDeg, -15.0f, 15.0f);
  cal.minDeg   = constrainFloat(cal.minDeg, -mechHardMax, 0.0f);
  cal.maxDeg   = constrainFloat(cal.maxDeg, 0.0f, mechHardMax);
  if (cal.minDeg > cal.maxDeg) {
    cal.minDeg = -mechHardMax;
    cal.maxDeg = mechHardMax;
  }
}

PIDController headingPID = {1.6f, 0.14f, 0.45f, 0.0f, 0.0f, -RUDDER_MECH_MAX_DEG, RUDDER_MECH_MAX_DEG};
PIDController rpmPID     = {0.045f, 0.025f, 0.002f, 0.0f, 0.0f, 0.0f, 100.0f};
PIDController rollPID    = {2.0f, 0.60f, 0.35f, 0.0f, 0.0f, -FIN_MECH_MAX_DEG, FIN_MECH_MAX_DEG};

ServoCal rudderCal = {1500.0f, 0.0f, -RUDDER_MECH_MAX_DEG, RUDDER_MECH_MAX_DEG, false};
ServoCal finCal    = {1500.0f, 0.0f, -FIN_MECH_MAX_DEG, FIN_MECH_MAX_DEG, false};
bool configSavedFlag = false;

// ================= 安全状态、舵机独立调试与系统变量 =================
bool  motorArmed      = false;   // 上电默认锁定，须显式 motor_arm 解锁
bool  estopActive     = false;   // 急停锁存标志（触发后需显式解除并重新解锁电机）
bool  linkLost        = false;   // 通信超时标志
bool  hostLinkSeen    = false;   // 是否已收到过上位机指令/心跳
unsigned long lastHostLinkMs = 0;
String estopReason    = "NONE";

bool  servoTestMode   = false;   // 舵机独立调试模式（开启时强制锁定推进电机）
float servoTestRudder = 0.0f;
float servoTestFin    = 0.0f;

// MPU6050 故障保护状态
bool    mpuOnline        = false;
bool    mpuFault         = false;
String  mpuFaultReason   = "NONE";
uint8_t mpuFailCount     = 0;
uint8_t mpuAccelBadCount = 0;
uint8_t mpuStuckCount    = 0;
int16_t prevMpuRaw[6]    = {0, 0, 0, 0, 0, 0};
bool    hasPrevMpuRaw    = false;
unsigned long lastMpuRecoverMs = 0;

float targetHeading = 90.0f;
float targetRpm     = 0.0f;
float targetRoll    = 0.0f;
bool  finEnabled    = true;
bool  motorEnabled  = false;

float curHeading    = 90.0f;
float curRoll       = 0.0f;
float curPitch      = 0.0f;
float curRpm        = 0.0f;
float curTemp       = 28.0f;
float curWaterLevel = 0.0f;
float curVoltage    = 0.0f;
float rawBatteryV   = 0.0f;
float gyroZBias     = 0.0f;
bool  batteryPresent = false;

float rudderAngle      = 0.0f;
float rudderBladeAngle = 0.0f;
float finAngle         = 0.0f;
uint16_t rudderPulseUs = 1500;
uint16_t finPulseUs    = 1500;
float motorPwm         = 0.0f;

bool  remoteAlarm   = false;
bool  localAlarm    = false;
String localFaultMsg  = "NONE";
String remoteFaultMsg = "NONE";

unsigned long lastControlMs = 0;
unsigned long lastReportMs  = 0;
uint8_t lcdRowPhase = 0;
String rxBuffer = "";

// ================= 前置声明 =================
void setMotorOutput(float pwmPercent);
void applyServoOutput(int pin, float angleDeg, const ServoCal& cal, float mechHardMax, uint16_t* outUs);

// ================= NVS (Preferences) 校准与 PID 参数持久化 =================
void loadConfigFromNvs() {
#if defined(ESP32)
  if (!prefs.begin("smartboat_v31", true)) return;
  if (prefs.getUInt("magic", 0) == 0x3101UL) {
    rudderCal.centerUs = prefs.getFloat("r_ctr", 1500.0f);
    rudderCal.trimDeg  = prefs.getFloat("r_trm", 0.0f);
    rudderCal.minDeg   = prefs.getFloat("r_min", -RUDDER_MECH_MAX_DEG);
    rudderCal.maxDeg   = prefs.getFloat("r_max", RUDDER_MECH_MAX_DEG);
    rudderCal.reversed = prefs.getBool("r_rev", false);

    finCal.centerUs    = prefs.getFloat("f_ctr", 1500.0f);
    finCal.trimDeg     = prefs.getFloat("f_trm", 0.0f);
    finCal.minDeg      = prefs.getFloat("f_min", -FIN_MECH_MAX_DEG);
    finCal.maxDeg      = prefs.getFloat("f_max", FIN_MECH_MAX_DEG);
    finCal.reversed    = prefs.getBool("f_rev", false);

    headingPID.kp = prefs.getFloat("h_kp", headingPID.kp);
    headingPID.ki = prefs.getFloat("h_ki", headingPID.ki);
    headingPID.kd = prefs.getFloat("h_kd", headingPID.kd);
    rollPID.kp    = prefs.getFloat("rl_kp", rollPID.kp);
    rollPID.ki    = prefs.getFloat("rl_ki", rollPID.ki);
    rollPID.kd    = prefs.getFloat("rl_kd", rollPID.kd);
    rpmPID.kp     = prefs.getFloat("m_kp", rpmPID.kp);
    rpmPID.ki     = prefs.getFloat("m_ki", rpmPID.ki);
    rpmPID.kd     = prefs.getFloat("m_kd", rpmPID.kd);
    configSavedFlag = true;
  }
  prefs.end();
#endif
  sanitizeServoCal(rudderCal, RUDDER_MECH_MAX_DEG);
  sanitizeServoCal(finCal, FIN_MECH_MAX_DEG);
}

void saveConfigToNvs() {
  sanitizeServoCal(rudderCal, RUDDER_MECH_MAX_DEG);
  sanitizeServoCal(finCal, FIN_MECH_MAX_DEG);
#if defined(ESP32)
  if (!prefs.begin("smartboat_v31", false)) return;
  prefs.putUInt("magic", 0x3101UL);
  prefs.putFloat("r_ctr", rudderCal.centerUs);
  prefs.putFloat("r_trm", rudderCal.trimDeg);
  prefs.putFloat("r_min", rudderCal.minDeg);
  prefs.putFloat("r_max", rudderCal.maxDeg);
  prefs.putBool("r_rev", rudderCal.reversed);

  prefs.putFloat("f_ctr", finCal.centerUs);
  prefs.putFloat("f_trm", finCal.trimDeg);
  prefs.putFloat("f_min", finCal.minDeg);
  prefs.putFloat("f_max", finCal.maxDeg);
  prefs.putBool("f_rev", finCal.reversed);

  prefs.putFloat("h_kp", headingPID.kp);
  prefs.putFloat("h_ki", headingPID.ki);
  prefs.putFloat("h_kd", headingPID.kd);
  prefs.putFloat("rl_kp", rollPID.kp);
  prefs.putFloat("rl_ki", rollPID.ki);
  prefs.putFloat("rl_kd", rollPID.kd);
  prefs.putFloat("m_kp", rpmPID.kp);
  prefs.putFloat("m_ki", rpmPID.ki);
  prefs.putFloat("m_kd", rpmPID.kd);
  prefs.end();
#endif
  configSavedFlag = true;
}

void resetConfigToDefaults() {
  rudderCal = {1500.0f, 0.0f, -RUDDER_MECH_MAX_DEG, RUDDER_MECH_MAX_DEG, false};
  finCal    = {1500.0f, 0.0f, -FIN_MECH_MAX_DEG, FIN_MECH_MAX_DEG, false};
  headingPID = {1.6f, 0.14f, 0.45f, 0.0f, 0.0f, -RUDDER_MECH_MAX_DEG, RUDDER_MECH_MAX_DEG};
  rpmPID     = {0.045f, 0.025f, 0.002f, 0.0f, 0.0f, 0.0f, 100.0f};
  rollPID    = {2.0f, 0.60f, 0.35f, 0.0f, 0.0f, -FIN_MECH_MAX_DEG, FIN_MECH_MAX_DEG};
  saveConfigToNvs();
}

// ================= 安全互锁：急停与电机锁定 =================
void disarmMotor() {
  motorArmed   = false;
  motorEnabled = false;
  targetRpm    = 0.0f;
  motorPwm     = 0.0f;
  rpmPID.reset();
  setMotorOutput(0.0f);
}

void triggerEstop(const char* reason) {
  estopActive   = true;
  estopReason   = reason;
  servoTestMode = false;
  disarmMotor();
  headingPID.reset();
  rollPID.reset();
  rudderAngle = 0.0f;
  finAngle    = 0.0f;
  rudderBladeAngle = computeRudderBladeDeg(0.0f);
  applyServoOutput(PIN_SERVO_PWM, 0.0f, rudderCal, RUDDER_MECH_MAX_DEG, &rudderPulseUs);
  applyServoOutput(PIN_FIN_PWM, 0.0f, finCal, FIN_MECH_MAX_DEG, &finPulseUs);
  lcdRowPhase = 0;
}

void checkLinkWatchdog(unsigned long now) {
  if (!hostLinkSeen) return;
  if ((motorArmed || servoTestMode) && (now - lastHostLinkMs > LINK_WATCHDOG_MS)) {
    linkLost = true;
    triggerEstop("LINK LOST ESTOP");
  }
}

// ================= 编码器中断 =================
#if defined(ESP32)
void IRAM_ATTR onEncoderPulse() {
#else
void onEncoderPulse() {
#endif
  encoderPulses++;
}

// ================= ESP32-S3 校准 ADC 均值读取 =================
float readAdcMilliVoltsAvg(int pin, int samples = 8) {
  long sum = 0;
  for (int i = 0; i < samples; i++) {
#if defined(ESP32)
    sum += analogReadMilliVolts(pin);
#else
    sum += (long)((analogRead(pin) / 4095.0f) * 3300.0f);
#endif
  }
  return (float)sum / (float)samples;
}

// ================= MPU6050 驱动与故障保护 (J_MPU, SDA=GPIO8, SCL=GPIO9, 0x68) =================
void recoverI2cBus() {
#if defined(ESP32)
  Wire.end();
#endif
  pinMode(PIN_I2C_SDA, INPUT_PULLUP);
  pinMode(PIN_I2C_SCL, OUTPUT);
  for (int i = 0; i < 9; i++) {
    digitalWrite(PIN_I2C_SCL, LOW);
    delayMicroseconds(5);
    digitalWrite(PIN_I2C_SCL, HIGH);
    delayMicroseconds(5);
  }
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000);
#if defined(ESP32)
  Wire.setTimeOut(20);
#endif
}

bool mpu6050WriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(0x68);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission(true) == 0);
}

bool mpu6050ReadReg(uint8_t reg, uint8_t* val) {
  Wire.beginTransmission(0x68);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)0x68, (uint8_t)1, (uint8_t)true) != 1) return false;
  *val = (uint8_t)Wire.read();
  return true;
}

bool mpu6050Read14(uint8_t* buf) {
  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)0x68, (uint8_t)14, (uint8_t)true) != 14) return false;
  for (int i = 0; i < 14; i++) {
    buf[i] = (uint8_t)Wire.read();
  }
  return true;
}

bool mpu6050Init() {
  uint8_t who = 0;
  if (!mpu6050ReadReg(0x75, &who)) return false;
  if (who == 0x00 || who == 0xFF) return false;
  if (!mpu6050WriteReg(0x6B, 0x00)) return false; // 解除休眠
  mpu6050WriteReg(0x1A, 0x03);                    // DLPF ~44Hz，抑制推进电机振动
  mpu6050WriteReg(0x1B, 0x00);                    // 陀螺仪 ±250°/s (131 LSB/°/s)
  mpu6050WriteReg(0x1C, 0x00);                    // 加速度 ±2g
  return true;
}

void mpu6050CalibrateGyroZ() {
  uint8_t raw[14];
  float sum = 0.0f;
  int valid = 0;
  for (int i = 0; i < 40; i++) {
    if (mpu6050Read14(raw)) {
      int16_t gz = (int16_t)((raw[12] << 8) | raw[13]);
      sum += (float)gz / 131.0f;
      valid++;
    }
    delay(3);
  }
  if (valid > 10) {
    gyroZBias = sum / (float)valid;
  }
}

void enterMpuFaultProtection(const char* reason) {
  mpuOnline      = false;
  mpuFault       = true;
  mpuFaultReason = reason;
  rollPID.reset();
  headingPID.reset();
  // IMU 故障时若处于自动推进状态，立即锁电机防盲航失控（独立舵机调试模式除外）
  if (motorArmed && !servoTestMode) {
    disarmMotor();
  }
}

// ================= DS18B20 零依赖 1-Wire 驱动 (J_TEMP, GPIO15, CRC-8 校验) =================
#if USE_DS18B20
bool owReset(int pin) {
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
  delayMicroseconds(480);
  pinMode(pin, INPUT);
  delayMicroseconds(70);
  bool present = (digitalRead(pin) == LOW);
  delayMicroseconds(410);
  return present;
}

void owWriteByte(int pin, uint8_t b) {
  for (int i = 0; i < 8; i++) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
    if (b & 0x01) {
      delayMicroseconds(6);
      pinMode(pin, INPUT);
      delayMicroseconds(64);
    } else {
      delayMicroseconds(60);
      pinMode(pin, INPUT);
      delayMicroseconds(10);
    }
    b >>= 1;
  }
}

uint8_t owReadByte(int pin) {
  uint8_t val = 0;
  for (int i = 0; i < 8; i++) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
    delayMicroseconds(3);
    pinMode(pin, INPUT);
    delayMicroseconds(10);
    if (digitalRead(pin)) val |= (1 << i);
    delayMicroseconds(53);
  }
  return val;
}

uint8_t ds18b20Crc8(const uint8_t* data, uint8_t len) {
  uint8_t crc = 0;
  for (uint8_t i = 0; i < len; i++) {
    uint8_t inbyte = data[i];
    for (uint8_t j = 0; j < 8; j++) {
      uint8_t mix = (crc ^ inbyte) & 0x01;
      crc >>= 1;
      if (mix) crc ^= 0x8C;
      inbyte >>= 1;
    }
  }
  return crc;
}

void ds18b20StartConvert(unsigned long now) {
  if (owReset(PIN_DS18B20)) {
    owWriteByte(PIN_DS18B20, 0xCC);
    owWriteByte(PIN_DS18B20, 0x44);
    ds18b20Waiting = true;
    ds18b20Seen = true;

  } else {
    ds18b20Waiting = false;
    if (ds18b20Seen) {
      if (ds18b20FailCount < 3) ds18b20FailCount++;
      if (ds18b20FailCount >= 3) ds18b20Online = false;
    }
  }
  lastDs18b20Ms = now;
}

void ds18b20PollNonBlocking() {
  unsigned long now = millis();
  if (!ds18b20Waiting) {
    if (now - lastDs18b20Ms >= 500) {
      ds18b20StartConvert(now);
    }
  } else if (now - lastDs18b20Ms >= 760) {
    if (owReset(PIN_DS18B20)) {
      owWriteByte(PIN_DS18B20, 0xCC);
      owWriteByte(PIN_DS18B20, 0xBE);
      uint8_t sp[9];
      for (int i = 0; i < 9; i++) sp[i] = owReadByte(PIN_DS18B20);
      bool valid = false;
      if (ds18b20Crc8(sp, 8) == sp[8]) {
        int16_t raw = (int16_t)((sp[1] << 8) | sp[0]);
        float t = raw / 16.0f;
        if (raw != 0x0550 && t > -20.0f && t < 125.0f) {
          valid = true;
          curTemp = t;
          ds18b20Online = true;
          ds18b20FailCount = 0;
        }
      }
      if (!valid && ds18b20FailCount < 3) ++ds18b20FailCount;
      if (ds18b20FailCount >= 3) ds18b20Online = false;
      ds18b20StartConvert(now);
    } else {
      ds18b20Waiting = false;
      if (ds18b20Seen) {
        if (ds18b20FailCount < 3) ds18b20FailCount++;
        if (ds18b20FailCount >= 3) ds18b20Online = false;
      }
      lastDs18b20Ms = now;
    }
  }
}
#endif

// ================= ST7920 12864 (J_LCD  5V, 3 线 SPI 模式) 轻量驱动 =================
#if USE_LCD12864
void st7920SendByte(uint8_t b) {
  for (int i = 7; i >= 0; i--) {
    digitalWrite(PIN_LCD_SID, (b & (1 << i)) ? HIGH : LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_LCD_SCLK, HIGH);
    delayMicroseconds(2);
    digitalWrite(PIN_LCD_SCLK, LOW);
  }
}

void st7920Write(bool isData, uint8_t val) {
  digitalWrite(PIN_LCD_CS, HIGH);
  st7920SendByte(isData ? 0xFA : 0xF8);
  st7920SendByte(val & 0xF0);
  st7920SendByte((val << 4) & 0xF0);
  digitalWrite(PIN_LCD_CS, LOW);
  delayMicroseconds(72);
}

void st7920Init() {
  pinMode(PIN_LCD_CS, OUTPUT);
  pinMode(PIN_LCD_SID, OUTPUT);
  pinMode(PIN_LCD_SCLK, OUTPUT);
  pinMode(PIN_LCD_RST, OUTPUT);
  digitalWrite(PIN_LCD_CS, LOW);
  digitalWrite(PIN_LCD_SCLK, LOW);
  digitalWrite(PIN_LCD_RST, LOW);
  delay(20);
  digitalWrite(PIN_LCD_RST, HIGH);
  delay(50);

  st7920Write(false, 0x30);
  delay(2);
  st7920Write(false, 0x0C);
  delay(2);
  st7920Write(false, 0x01);
  delay(5);
  st7920Write(false, 0x06);
}

void st7920PrintRow(uint8_t row, const char* text) {
  static const uint8_t rowAddr[4] = {0x80, 0x90, 0x88, 0x98};
  if (row > 3) return;
  st7920Write(false, rowAddr[row]);
  bool ended = false;
  for (uint8_t i = 0; i < 16; i++) {
    char c = ' ';
    if (!ended) {
      if (text[i] == '\0') ended = true;
      else c = text[i];
    }
    st7920Write(true, (uint8_t)c);
  }
}

void lcdRefreshStep() {
  char buf[20];
  const String& flt = (localFaultMsg != "NONE") ? localFaultMsg : remoteFaultMsg;
  switch (lcdRowPhase) {
    case 0:
      if (estopActive) {
        snprintf(buf, sizeof(buf), "!! E-STOP ON !!");
      } else if (localAlarm) {
        snprintf(buf, sizeof(buf), "!! ALARM !!");
      } else if (servoTestMode) {
        snprintf(buf, sizeof(buf), "V31 SERVO CAL   ");
      } else {
        snprintf(buf, sizeof(buf), "%s", motorArmed ? "V31 ARMED   OK  " : "V31 LOCKED  OK  ");
      }
      st7920PrintRow(0, buf);
      break;
    case 1:
      snprintf(buf, sizeof(buf), "F:%-14.14s", localAlarm ? flt.c_str() : (batteryPresent ? "2S BAT READY" : "USB BENCH"));
      st7920PrintRow(1, buf);
      break;
    case 2:
      snprintf(buf, sizeof(buf), "R:%+5.1f H:%5.1f", curRoll, curHeading);
      st7920PrintRow(2, buf);
      break;
    default:
      snprintf(buf, sizeof(buf), "RPM:%4.0f V:%4.1fV", curRpm, curVoltage);
      st7920PrintRow(3, buf);
      break;
  }
  lcdRowPhase = (lcdRowPhase + 1) & 3;
}
#endif

// ================= 硬件 PWM 执行器与传感器函数 =================
void initHardwarePwm() {
#if defined(ESP32) && defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(PIN_SERVO_PWM, SERVO_PWM_FREQ_HZ, SERVO_PWM_RES_BITS);
  ledcAttach(PIN_FIN_PWM,   SERVO_PWM_FREQ_HZ, SERVO_PWM_RES_BITS);
  ledcAttach(PIN_DRV_IN1,   MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
  ledcWrite(PIN_DRV_IN1, 0);
#elif defined(ESP32)
  ledcSetup(LEDC_CH_RUDDER, SERVO_PWM_FREQ_HZ, SERVO_PWM_RES_BITS);
  ledcAttachPin(PIN_SERVO_PWM, LEDC_CH_RUDDER);
  ledcSetup(LEDC_CH_FIN,    SERVO_PWM_FREQ_HZ, SERVO_PWM_RES_BITS);
  ledcAttachPin(PIN_FIN_PWM, LEDC_CH_FIN);
  ledcSetup(LEDC_CH_MOTOR,  MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
  ledcAttachPin(PIN_DRV_IN1, LEDC_CH_MOTOR);
  ledcWrite(LEDC_CH_MOTOR, 0);
#else
  pinMode(PIN_SERVO_PWM, OUTPUT);
  pinMode(PIN_FIN_PWM, OUTPUT);
  pinMode(PIN_DRV_IN1, OUTPUT);
  digitalWrite(PIN_DRV_IN1, LOW);
#endif
}

float normalizeAngleError(float target, float current) {
  float diff = target - current;
  while (diff > 180.0f)  diff -= 360.0f;
  while (diff < -180.0f) diff += 360.0f;
  return diff;
}

void applyServoOutput(int pin, float angleDeg, const ServoCal& cal, float mechHardMax, uint16_t* outUs) {
  float clamped = constrainFloat(angleDeg, cal.minDeg, cal.maxDeg);
  clamped = constrainFloat(clamped, -mechHardMax, mechHardMax);
  float effectiveDeg = (cal.reversed ? -clamped : clamped) + cal.trimDeg;
  effectiveDeg = constrainFloat(effectiveDeg, -mechHardMax, mechHardMax);
  float pulseUs = cal.centerUs + effectiveDeg * (2000.0f / 180.0f);
  pulseUs = constrainFloat(pulseUs, 500.0f, 2500.0f);
  if (outUs != nullptr) {
    *outUs = (uint16_t)(pulseUs + 0.5f);
  }
#if defined(ESP32)
  uint32_t duty = (uint32_t)((pulseUs / 20000.0f) * (float)SERVO_PWM_MAX_DUTY + 0.5f);
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(pin, duty);
  #else
  ledcWrite((pin == PIN_SERVO_PWM) ? LEDC_CH_RUDDER : LEDC_CH_FIN, duty);
  #endif
#else
  digitalWrite(pin, HIGH);
  delayMicroseconds((int)pulseUs);
  digitalWrite(pin, LOW);
#endif
}

void writeMotorDuty(uint32_t duty) {
  if (duty > MOTOR_PWM_MAX_DUTY) duty = MOTOR_PWM_MAX_DUTY;
#if defined(ESP32) && defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(PIN_DRV_IN1, duty);
#elif defined(ESP32)
  ledcWrite(LEDC_CH_MOTOR, duty);
#else
  analogWrite(PIN_DRV_IN1, (int)(duty >> 2));
#endif
}

void setMotorOutput(float pwmPercent) {
  // 多重硬件级互锁：未解锁 / 急停 / 舵机独立调试 / IMU故障 / 供电超出运行范围 均硬拉低 DRV_SLP
  if (!motorArmed || estopActive || servoTestMode || !mpuOnline || mpuFault || !motorEnabled ||
      pwmPercent <= 0.5f || !driveVoltageOK(rawBatteryV)) {
    digitalWrite(PIN_DRV_SLEEP, LOW);
    writeMotorDuty(0);
    digitalWrite(PIN_DRV_IN2, LOW);
    return;
  }
  if (pwmPercent > 100.0f) pwmPercent = 100.0f;
  digitalWrite(PIN_DRV_SLEEP, HIGH);
  digitalWrite(PIN_DRV_IN2, LOW);
  uint32_t duty = (uint32_t)((pwmPercent / 100.0f) * (float)MOTOR_PWM_MAX_DUTY + 0.5f);
  writeMotorDuty(duty);
}

void readSensors(float dt) {
  unsigned long now = millis();


  // 1. 电机转速测速（J_MENC 六线 JGA25-370 霍尔编码器或开环观测）
#if (ENCODER_MODE == 1)
  noInterrupts();
  unsigned long pulses = encoderPulses;
  encoderPulses = 0;
  interrupts();
  curRpm = (dt > 1e-4f) ? ((pulses / ENCODER_PPR_OUTPUT_SHAFT) * (60.0f / dt)) : 0.0f;
#else
  float vFactor = batteryPresent ? (rawBatteryV / 7.4f) : 1.0f;
  vFactor = constrainFloat(vFactor, 0.6f, 1.15f);
  float steadyRpm = (motorArmed && motorEnabled && !estopActive) ? (motorPwm * 30.0f * vFactor) : 0.0f;
  curRpm += (steadyRpm - curRpm) * (dt / 0.65f);
  if (curRpm < 0.0f) curRpm = 0.0f;
#endif

  // 2. MPU6050 姿态读取与多维故障检测（J_MPU, 含全零/全FF、模长越界、数据卡死与 I2C 总线自恢复）
  uint8_t mpuRaw[14];
  if (mpu6050Read14(mpuRaw)) {
    int16_t ax = (int16_t)((mpuRaw[0] << 8) | mpuRaw[1]);
    int16_t ay = (int16_t)((mpuRaw[2] << 8) | mpuRaw[3]);
    int16_t az = (int16_t)((mpuRaw[4] << 8) | mpuRaw[5]);
    int16_t gx = (int16_t)((mpuRaw[8] << 8) | mpuRaw[9]);
    int16_t gy = (int16_t)((mpuRaw[10] << 8) | mpuRaw[11]);
    int16_t gz = (int16_t)((mpuRaw[12] << 8) | mpuRaw[13]);

    bool allZero = (ax == 0 && ay == 0 && az == 0 && gx == 0 && gy == 0 && gz == 0);
    bool allOnes = (ax == -1 && ay == -1 && az == -1 && gx == -1 && gy == -1 && gz == -1);
    float accNormG = sqrtf((float)ax * ax + (float)ay * ay + (float)az * az) / 16384.0f;
    bool accelRangeBad = (accNormG < 0.25f || accNormG > 3.5f);

    bool identicalRaw = hasPrevMpuRaw &&
                        (ax == prevMpuRaw[0] && ay == prevMpuRaw[1] && az == prevMpuRaw[2] &&
                         gx == prevMpuRaw[3] && gy == prevMpuRaw[4] && gz == prevMpuRaw[5]);
    prevMpuRaw[0] = ax; prevMpuRaw[1] = ay; prevMpuRaw[2] = az;
    prevMpuRaw[3] = gx; prevMpuRaw[4] = gy; prevMpuRaw[5] = gz;
    hasPrevMpuRaw = true;

    if (allZero || allOnes) {
      if (mpuFailCount < 3) mpuFailCount++;
      if (mpuFailCount >= 3) enterMpuFaultProtection("MPU6050 BUS ERR");
    } else if (accelRangeBad) {
      if (mpuAccelBadCount < 10) mpuAccelBadCount++;
      if (mpuAccelBadCount >= 10) enterMpuFaultProtection("MPU6050 BAD ACC");
    } else if (identicalRaw) {
      if (mpuStuckCount < 20) mpuStuckCount++;
      if (mpuStuckCount >= 20) enterMpuFaultProtection("MPU6050 STUCK");
    } else {
      mpuFailCount = 0;
      mpuAccelBadCount = 0;
      mpuStuckCount = 0;

      float accRoll  = atan2f((float)ay, (float)az) * 57.29578f;
      float accPitch = atan2f(-(float)ax, sqrtf((float)ay * (float)ay + (float)az * (float)az)) * 57.29578f;
      float gxDps    = (float)gx / 131.0f;
      float gyDps    = (float)gy / 131.0f;
      float gzDps    = ((float)gz / 131.0f) - gyroZBias;

      if (isnan(accRoll) || isnan(accPitch) || isinf(accRoll) || isinf(accPitch)) {
        enterMpuFaultProtection("MPU6050 NAN");
      } else {
        if (!mpuOnline || mpuFault) {
          curRoll  = accRoll;
          curPitch = accPitch;
          mpuOnline = true;
          mpuFault = false;
          mpuFaultReason = "NONE";
        } else {
          curRoll  = 0.93f * (curRoll + gxDps * dt) + 0.07f * accRoll;
          curPitch = 0.93f * (curPitch + gyDps * dt) + 0.07f * accPitch;
        }
        if (fabsf(gzDps) > 0.15f) {
          curHeading += gzDps * dt;
        }
        while (curHeading >= 360.0f) curHeading -= 360.0f;
        while (curHeading < 0.0f)    curHeading += 360.0f;
      }
    }
  } else {
    if (mpuFailCount < 3) mpuFailCount++;
    if (mpuFailCount >= 3) {
      enterMpuFaultProtection("MPU6050 LOST");
    }
  }

  // MPU 故障期间每秒尝试一次 I2C 总线释放与重初始化，热插拔后可自动恢复
  if (mpuFault && (now - lastMpuRecoverMs >= 1000UL)) {
    lastMpuRecoverMs = now;
    recoverI2cBus();
    if (mpu6050Init()) {
      mpuFailCount = 0;
      mpuAccelBadCount = 0;
      mpuStuckCount = 0;
      hasPrevMpuRaw = false;
    }
  }

  // 3. DS18B20 温度采样（J_TEMP, GPIO15 + R12 4.7k 上拉）
#if USE_DS18B20
  ds18b20PollNonBlocking();

#endif

#if V31_SPLIT_EC11
  curWaterLevel = waterPercent;
#else
  // J_WATER directly spans 3V3 and GND. Calibrate the ADC saturation point.
  float waterMv = readAdcMilliVoltsAvg(PIN_WATER_ADC, 8);
  curWaterLevel = constrainFloat(100.0f * waterMv / WATER_FULL_MV, 0.0f, 100.0f);
#endif
  // TP1 (VBAT_PROT) after D1, not open-circuit battery terminal voltage.
  float voltMv = readAdcMilliVoltsAvg(PIN_VOLT_ADC, 8);
  rawBatteryV = protectedRailVolts(voltMv);
  batteryPresent = rawBatteryV >= 2.0f;
  curVoltage = rawBatteryV;
  if (motorArmed && !driveVoltageOK(rawBatteryV)) disarmMotor();
}

void checkLocalAlarms() {
  bool fault = false;
  const float lowVLimit = DRIVE_MIN_V;
  const char* reason = "NONE";

  if (estopActive) {
    fault = true;
    reason = estopReason.c_str();
  } else if (mpuFault || !mpuOnline) {
    fault = true;
    reason = (mpuFaultReason != "NONE") ? mpuFaultReason.c_str() : "MPU6050 LOST";
  } else if (ds18b20Seen && !ds18b20Online && ds18b20FailCount >= 3) {
    fault = true;
    reason = "DS18B20 LOST";
  } else if (batteryPresent && rawBatteryV >= DRIVE_MAX_V) {
    fault = true;
    reason = "2S OVER VOLT";
  } else if (fabsf(curRoll) > 25.0f) {
    fault = true;
    reason = "ROLL OVER >25";
  } else if (curWaterLevel > 50.0f) {
    fault = true;
    reason = "BILGE HIGH";
  } else if (ds18b20Online && curTemp > 75.0f) {
    fault = true;
    reason = "TEMP HIGH";
  } else if (batteryPresent && rawBatteryV < lowVLimit) {
    fault = true;
    reason = "2S LOW VOLT";
  }
  localFaultMsg = reason;

  localAlarm = fault || remoteAlarm;
  digitalWrite(PIN_BUZZER, localAlarm ? HIGH : LOW);
  digitalWrite(PIN_LED_ALARM, localAlarm ? HIGH : LOW);
  digitalWrite(PIN_LED_OK, localAlarm ? LOW : HIGH);
}

float extractJsonFloat(const String& json, const String& key, float fallback) {
  String pattern = "\"" + key + "\":";
  int idx = json.indexOf(pattern);
  if (idx < 0) return fallback;
  return json.substring(idx + pattern.length()).toFloat();
}

String extractJsonString(const String& json, const String& key, const String& fallback) {
  String pattern = "\"" + key + "\":\"";
  int idx = json.indexOf(pattern);
  if (idx < 0) return fallback;
  int start = idx + pattern.length();
  int end = json.indexOf('\"', start);
  if (end < 0) return fallback;
  return json.substring(start, end);
}

bool extractJsonBool(const String& json, const String& key, bool fallback) {
  String patTrue  = "\"" + key + "\":true";
  String patFalse = "\"" + key + "\":false";
  if (json.indexOf(patTrue) >= 0)  return true;
  if (json.indexOf(patFalse) >= 0) return false;
  return fallback;
}

void handleCommand(const String& line) {
  // 任何合法指令均刷新通信看门狗
  lastHostLinkMs = millis();
  hostLinkSeen   = true;
  linkLost       = false;

  if (line.indexOf("\"heartbeat\"") >= 0) {
    return;
  } else if (line.indexOf("\"estop\"") >= 0) {
    bool active = extractJsonBool(line, "active", true);
    if (active) {
      triggerEstop("REMOTE ESTOP");
    } else {
      estopActive = false;
      estopReason = "NONE";
      linkLost    = false;
      // 解除急停后仍保持 motorArmed=false，须操作员显式再次解锁电机
      motorArmed  = false;
      lcdRowPhase = 0;
    }
  } else if (line.indexOf("\"motor_arm\"") >= 0) {
    bool reqArm = extractJsonBool(line, "armed", false);
    if (!reqArm) {
      disarmMotor();
    } else if (!estopActive && mpuOnline && !mpuFault && !servoTestMode && driveVoltageOK(rawBatteryV)) {
      motorArmed = true;
    }
    lcdRowPhase = 0;
  } else if (line.indexOf("\"servo_test\"") >= 0) {
    bool active = extractJsonBool(line, "active", false);
    if (active && !estopActive) {
      if (!servoTestMode) {
        disarmMotor();  // 进入舵机独立调试自动锁电机
      }
      servoTestMode   = true;
      servoTestRudder = constrainFloat(extractJsonFloat(line, "rudder", servoTestRudder), -RUDDER_MECH_MAX_DEG, RUDDER_MECH_MAX_DEG);
      servoTestFin    = constrainFloat(extractJsonFloat(line, "fin", servoTestFin), -FIN_MECH_MAX_DEG, FIN_MECH_MAX_DEG);
    } else {
      servoTestMode = false;
      headingPID.reset();
      rollPID.reset();
    }
    lcdRowPhase = 0;
  } else if (line.indexOf("\"servo_cal\"") >= 0) {
    String ch = extractJsonString(line, "channel", "");
    if (ch == "rudder") {
      rudderCal.centerUs = extractJsonFloat(line, "center_us", rudderCal.centerUs);
      rudderCal.trimDeg  = extractJsonFloat(line, "trim_deg", rudderCal.trimDeg);
      rudderCal.minDeg   = extractJsonFloat(line, "min_deg", rudderCal.minDeg);
      rudderCal.maxDeg   = extractJsonFloat(line, "max_deg", rudderCal.maxDeg);
      rudderCal.reversed = extractJsonBool(line, "reversed", rudderCal.reversed);
      sanitizeServoCal(rudderCal, RUDDER_MECH_MAX_DEG);
      if (extractJsonBool(line, "save", false)) saveConfigToNvs();
    } else if (ch == "fin") {
      finCal.centerUs = extractJsonFloat(line, "center_us", finCal.centerUs);
      finCal.trimDeg  = extractJsonFloat(line, "trim_deg", finCal.trimDeg);
      finCal.minDeg   = extractJsonFloat(line, "min_deg", finCal.minDeg);
      finCal.maxDeg   = extractJsonFloat(line, "max_deg", finCal.maxDeg);
      finCal.reversed = extractJsonBool(line, "reversed", finCal.reversed);
      sanitizeServoCal(finCal, FIN_MECH_MAX_DEG);
      if (extractJsonBool(line, "save", false)) saveConfigToNvs();
    }
  } else if (line.indexOf("\"save_config\"") >= 0) {
    saveConfigToNvs();
  } else if (line.indexOf("\"reset_config\"") >= 0) {
    resetConfigToDefaults();
  } else if (line.indexOf("\"set_targets\"") >= 0) {
    float h = extractJsonFloat(line, "heading", targetHeading);
    while (h >= 360.0f) h -= 360.0f;
    while (h < 0.0f)    h += 360.0f;
    targetHeading = h;

    float r = constrainFloat(extractJsonFloat(line, "rpm", targetRpm), 0.0f, 3200.0f);
    targetRpm = (estopActive || !motorArmed) ? 0.0f : r;

    targetRoll = constrainFloat(extractJsonFloat(line, "roll", targetRoll), -25.0f, 25.0f);

    if (targetRpm <= 50.0f || !motorArmed || estopActive) {
      motorEnabled = false;
      rpmPID.reset();
    } else {
      motorEnabled = true;
    }
    if (line.indexOf("\"fin_enabled\":false") >= 0) {
      finEnabled = false;
      rollPID.reset();
    } else if (line.indexOf("\"fin_enabled\":true") >= 0) {
      finEnabled = true;
    }
  } else if (line.indexOf("\"set_pid\"") >= 0) {
    if (line.indexOf("\"loop\":\"heading\"") >= 0 || line.indexOf("\"heading\"") >= 0) {
      headingPID.kp = extractJsonFloat(line, "kp", headingPID.kp);
      headingPID.ki = extractJsonFloat(line, "ki", headingPID.ki);
      headingPID.kd = extractJsonFloat(line, "kd", headingPID.kd);
    } else if (line.indexOf("\"loop\":\"rpm\"") >= 0 || line.indexOf("\"rpm\"") >= 0) {
      rpmPID.kp = extractJsonFloat(line, "kp", rpmPID.kp);
      rpmPID.ki = extractJsonFloat(line, "ki", rpmPID.ki);
      rpmPID.kd = extractJsonFloat(line, "kd", rpmPID.kd);
    } else if (line.indexOf("\"loop\":\"roll\"") >= 0 || line.indexOf("\"roll\"") >= 0) {
      rollPID.kp = extractJsonFloat(line, "kp", rollPID.kp);
      rollPID.ki = extractJsonFloat(line, "ki", rollPID.ki);
      rollPID.kd = extractJsonFloat(line, "kd", rollPID.kd);
    }
    if (extractJsonBool(line, "save", false)) saveConfigToNvs();
  } else if (line.indexOf("\"set_alarm\"") >= 0) {
    if (line.indexOf("\"active\":true") >= 0) {
      remoteAlarm = true;
    } else if (line.indexOf("\"active\":false") >= 0) {
      remoteAlarm = false;
    } else {
      remoteAlarm = (line.indexOf("true") >= 0);
    }
    remoteFaultMsg = remoteAlarm ? extractJsonString(line, "msg", "REMOTE ALARM") : "NONE";
    lcdRowPhase = 0;
  }
}

String buildTelemetryJson() {
  String rollStr  = (mpuOnline && !mpuFault) ? String(curRoll, 2)  : "null";
  String pitchStr = (mpuOnline && !mpuFault) ? String(curPitch, 2) : "null";
  String tempStr  = !ds18b20Online ? "null" : String(curTemp, 2);
  String json = "{\"type\":\"telemetry\",\"ts\":";
  json += String(millis());
  json += ",\"board_rev\":\"" PCB_REVISION "\"";
  json += V31_SPLIT_EC11 ? ",\"water_source\":\"ec11\"" : ",\"water_source\":\"adc\"";
  json += ",\"sensors\":{\"heading\":" + String(curHeading, 2);
  json += ",\"roll\":" + rollStr;
  json += ",\"pitch\":" + pitchStr;
  json += ",\"rpm\":" + String(curRpm, 1);
  json += ",\"temp\":" + tempStr;
  json += ",\"water_level\":" + String(curWaterLevel, 1);
  json += ",\"voltage\":" + String(curVoltage, 2);
  json += "},\"actuators\":{\"rudder_angle\":" + String(rudderAngle, 2);
  json += ",\"rudder_blade_angle\":" + String(rudderBladeAngle, 2);
  json += ",\"rudder_us\":" + String((unsigned long)rudderPulseUs);
  json += ",\"fin_angle\":" + String(finAngle, 2);
  json += ",\"fin_us\":" + String((unsigned long)finPulseUs);
  json += ",\"fin_enabled\":" + String(finEnabled ? "true" : "false");
  json += ",\"motor_pwm\":" + String(motorPwm, 1);
  json += "},\"targets\":{\"heading\":" + String(targetHeading, 1);
  json += ",\"rpm\":" + String(targetRpm, 1);
  json += ",\"roll\":" + String(targetRoll, 1);
  json += "},\"safety\":{\"motor_armed\":" + String(motorArmed ? "true" : "false");
  json += ",\"estop_active\":" + String(estopActive ? "true" : "false");
  json += ",\"link_lost\":" + String(linkLost ? "true" : "false");
  json += ",\"mpu_fault\":" + String(mpuFault ? "true" : "false");
  json += ",\"mpu_reason\":\"" + mpuFaultReason + "\"";
  json += ",\"servo_test_mode\":" + String(servoTestMode ? "true" : "false");
  json += "},\"servo_cal\":{\"rudder\":{\"center_us\":" + String(rudderCal.centerUs, 0);
  json += ",\"trim_deg\":" + String(rudderCal.trimDeg, 1);
  json += ",\"min_deg\":" + String(rudderCal.minDeg, 1);
  json += ",\"max_deg\":" + String(rudderCal.maxDeg, 1);
  json += ",\"reversed\":" + String(rudderCal.reversed ? "true" : "false");
  json += "},\"fin\":{\"center_us\":" + String(finCal.centerUs, 0);
  json += ",\"trim_deg\":" + String(finCal.trimDeg, 1);
  json += ",\"min_deg\":" + String(finCal.minDeg, 1);
  json += ",\"max_deg\":" + String(finCal.maxDeg, 1);
  json += ",\"reversed\":" + String(finCal.reversed ? "true" : "false");
  json += "},\"saved\":" + String(configSavedFlag ? "true" : "false");
  json += "},\"battery_cells\":2,\"battery_present\":" + String(batteryPresent ? "true" : "false");
  json += ",\"alarm_active\":" + String(localAlarm ? "true" : "false") + "}";
  return json;
}

void sendTelemetry() {
  String payload = buildTelemetryJson();
  Serial.println(payload);

#if defined(ESP32) && USE_WIFI
  if (WiFi.status() == WL_CONNECTED) {
    udp.beginPacket(PC_HOST_IP, PC_UDP_PORT);
    udp.print(payload);
    udp.print("\n");
    udp.endPacket();
  }
#endif
}

// ================= 初始化与主循环 =================
void setup() {
  // JP_SLP connects GPIO16 to DRV_SLP with R9 pull-down.
  pinMode(PIN_DRV_SLEEP, OUTPUT);
  digitalWrite(PIN_DRV_SLEEP, LOW);
  pinMode(PIN_DRV_IN1, OUTPUT);
  pinMode(PIN_DRV_IN2, OUTPUT);
  digitalWrite(PIN_DRV_IN1, LOW);
  digitalWrite(PIN_DRV_IN2, LOW);

  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED_ALARM, OUTPUT);
  pinMode(PIN_LED_OK, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  digitalWrite(PIN_LED_ALARM, LOW);
  digitalWrite(PIN_LED_OK, LOW);

  loadConfigFromNvs();
  initHardwarePwm();
  applyServoOutput(PIN_SERVO_PWM, 0.0f, rudderCal, RUDDER_MECH_MAX_DEG, &rudderPulseUs);
  applyServoOutput(PIN_FIN_PWM, 0.0f, finCal, FIN_MECH_MAX_DEG, &finPulseUs);

#if defined(ESP32)
  analogReadResolution(12);
#if !V31_SPLIT_EC11
  analogSetPinAttenuation(PIN_WATER_ADC, ADC_11db);
#endif
  analogSetPinAttenuation(PIN_VOLT_ADC, ADC_11db);
#endif

  Serial.begin(115200);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000);
#if defined(ESP32)
  Wire.setTimeOut(20);
#endif

  mpuOnline = mpu6050Init();
  if (mpuOnline) {
    mpuFault = false;
    mpuFaultReason = "NONE";
    delay(30);
    mpu6050CalibrateGyroZ();
  } else {
    enterMpuFaultProtection("MPU6050 LOST");
  }

#if (ENCODER_MODE == 1)
  pinMode(PIN_ENCODER_A, INPUT_PULLUP);
  pinMode(PIN_ENCODER_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENCODER_A), onEncoderPulse, RISING);
#endif
#if V31_SPLIT_EC11
  pinMode(PIN_EC11_A, INPUT_PULLUP);
  pinMode(PIN_EC11_B, INPUT_PULLUP);
  lastAB = readAB();
  attachInterrupt(digitalPinToInterrupt(PIN_EC11_A), onWaterEdge, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_EC11_B), onWaterEdge, CHANGE);
#endif
#if USE_DS18B20
  pinMode(PIN_DS18B20, INPUT);
  ds18b20StartConvert(millis());
#endif

#if USE_LCD12864
  st7920Init();
  st7920PrintRow(0, "ESP32-S3  V31    ");
  st7920PrintRow(1, "MOTOR LOCKED    ");
#endif

#if defined(ESP32) && USE_WIFI
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  unsigned long wifiStart = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < 8000) {
    delay(250);
  }
  if (WiFi.status() == WL_CONNECTED) {
    wifiConnected = true;
    udp.begin(LOCAL_UDP_PORT);
  }
#endif

  lastControlMs = millis();
  lastReportMs  = millis();
  digitalWrite(PIN_LED_OK, HIGH);
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n') {
      rxBuffer.trim();
      if (rxBuffer.length() > 0) handleCommand(rxBuffer);
      rxBuffer = "";
    } else if (rxBuffer.length() < 384) {
      rxBuffer += c;
    }
  }

#if defined(ESP32) && USE_WIFI
  int pktSize = udp.parsePacket();
  if (pktSize > 0) {
    String udpCmd = udp.readStringUntil('\n');
    udpCmd.trim();
    if (udpCmd.length() > 0) handleCommand(udpCmd);
  }
#endif

  unsigned long now = millis();
  checkLinkWatchdog(now);

  if (now - lastControlMs >= CONTROL_INTERVAL_MS) {
    float dt = (now - lastControlMs) / 1000.0f;
    lastControlMs = now;

    readSensors(dt);

    if (estopActive) {
      rudderAngle = 0.0f;
      finAngle    = 0.0f;
      motorPwm    = 0.0f;
    } else if (servoTestMode) {
      // 舵机独立调试模式：直接输出校准限幅后的舵角，强制锁电机
      rudderAngle = constrainFloat(servoTestRudder, rudderCal.minDeg, rudderCal.maxDeg);
      finAngle    = constrainFloat(servoTestFin, finCal.minDeg, finCal.maxDeg);
      motorPwm    = 0.0f;
    } else {
      // 闭环控制模式：MPU6050 故障时舵机与减摇鳍立即回中保护
      if (mpuFault || !mpuOnline) {
        rudderAngle = 0.0f;
        finAngle    = 0.0f;
        headingPID.reset();
        rollPID.reset();
      } else {
        float headingErr = normalizeAngleError(targetHeading, curHeading);
        rudderAngle = headingPID.compute(curHeading + headingErr, curHeading, dt);
        rudderAngle = constrainFloat(rudderAngle, rudderCal.minDeg, rudderCal.maxDeg);
        finAngle    = finEnabled ? rollPID.compute(targetRoll, curRoll, dt) : 0.0f;
        finAngle    = constrainFloat(finAngle, finCal.minDeg, finCal.maxDeg);
      }
      motorPwm = (motorArmed && motorEnabled && !mpuFault)
                   ? rpmPID.compute(targetRpm, curRpm, dt)
                   : 0.0f;
    }

    rudderBladeAngle = computeRudderBladeDeg(rudderAngle);
    applyServoOutput(PIN_SERVO_PWM, rudderAngle, rudderCal, RUDDER_MECH_MAX_DEG, &rudderPulseUs);
    applyServoOutput(PIN_FIN_PWM, finAngle, finCal, FIN_MECH_MAX_DEG, &finPulseUs);
    setMotorOutput(motorPwm);
    checkLocalAlarms();
  }

  if (now - lastReportMs >= REPORT_INTERVAL_MS) {
    lastReportMs = now;
    sendTelemetry();
#if USE_LCD12864
    lcdRefreshStep();
#endif
  }
}
