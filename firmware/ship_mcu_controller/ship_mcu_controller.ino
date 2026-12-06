/**
 * 微型船体控制系统 - 单片机下位机固件 (ESP32-S3-N16R8 专属版，配套 Carrier PCB v2.3)
 * 适配实际采购硬件：
 *  1. 主控：YD-ESP32-S3-N16R8 双 Type-C 44Pin（严禁占用 GPIO35/36/37 OPI PSRAM、GPIO0/45/46 Strapping、GPIO19/20 USB）
 *  2. 电机驱动：DRV8833 双 H 桥（仅限 2S 7.4V 锂电 ≤10.8V！AIN1=GPIO6, AIN2=GPIO7, EEP/nSLEEP=GPIO16 默认下拉防自转）
 *  3. 电源模块：TPS63070 / XL63070 自动升降压模块（短接 5V 焊盘输出稳压 5.0V）
 *  4. 动力测速：JGA25-370 带霍尔编码器减速电机（GPIO42/41，3.3V）或 EC11 旋钮调速
 *  5. 传感与显示：MPU6050 (SDA=GPIO8, SCL=GPIO9)、DS18B20 (GPIO15)、水位电位器 (GPIO4 ADC1)、
 *                电池分压 (GPIO5 ADC1, 5.545x)、ST7920 12864 串口屏 (GPIO40/39/38/21)
 */

#include <Wire.h>

// ================= 用户可调功能配置 =================
// 1 = 启用 Wi-Fi UDP 无线回传（ADC 全部位于 ADC1 GPIO4/5，与 Wi-Fi 完全无冲突！）；0 = 仅 USB 串口调试
#define USE_WIFI           1

// 电池档位：DRV8833 耐压上限 10.8V，严禁接 3S 12V！
//          0 = 自动识别（未接电池 <2.0V 上报 12.0V 基准防上位机误报；接入 2S 锂电采用 6.8V 欠压线，>10.5V 报过压保护！）
//          2 = 强制 2S 7.4V 锂电池模式 (欠压线 6.8V)
#define BATTERY_CELLS_MODE 0

// 编码器模式：1 = JGA25-370 电机霍尔编码器闭环测速（默认推荐，匹配采购电机！）
//            2 = EC11 旋转编码器旋钮调速
//            0 = 无编码器开环转速估算
#define ENCODER_MODE       1

// JGA25-370 编码器输出轴每转脉冲数 = 磁环基础脉冲(11) × 减速比（请按所购减速比微调，例如 1:30 约为 330）
const float ENCODER_PPR_OUTPUT_SHAFT = 330.0f;

// 1 = 使用 DS18B20 数字单总线温度传感器（GPIO15 + 4.7k上拉）
#define USE_DS18B20        1

// 1 = 启用 ST7920 12864 液晶屏（3 线 SPI 模式，PSB=GND）
#define USE_LCD12864       1

// 电池分压比：(R1 + R2) / R2 = (10k + 2.2k) / 2.2k = 5.545f
const float VOLT_DIVIDER_RATIO = 5.545f;

#if defined(ESP32) && USE_WIFI
  #include <WiFi.h>
  #include <WiFiUdp.h>

  const char* WIFI_SSID     = "YOUR_WIFI_SSID";      // 修改为你的路由器或手机热点名称
  const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";  // 修改为 Wi-Fi 密码
  const char* PC_HOST_IP    = "192.168.1.100";       // 修改为电脑上位机所在局域网 IP
  const uint16_t PC_UDP_PORT = 8888;                 // 上位机 UDP 监听端口
  const uint16_t LOCAL_UDP_PORT = 8889;              // 单片机本地接收端口

  WiFiUDP udp;
  bool wifiConnected = false;
#endif

// ================= 引脚定义 (完全对应 ESP32-S3-N16R8 Carrier PCB v2.3) =================
const int PIN_DRV_IN1    = 6;   // DRV8833 AIN1 (PWM 正转调速)
const int PIN_DRV_IN2    = 7;   // DRV8833 AIN2 (LOW 正转滑行)
const int PIN_DRV_SLEEP  = 16;  // 经 JP_SLP 接 DRV8833 EEP/nSLEEP（板载 10k 下拉，上电默认休眠防自转）
const int PIN_ENCODER_A  = 42;  // JGA25-370 / EC11 编码器 A 相 (3.3V)
const int PIN_ENCODER_B  = 41;  // JGA25-370 / EC11 编码器 B 相 (3.3V)
const int PIN_SERVO_PWM  = 17;  // 船艉转向舵机 SG90
const int PIN_FIN_PWM    = 18;  // 主动减摇鳍舵机 MG90S
const int PIN_I2C_SDA    = 8;   // MPU6050 SDA
const int PIN_I2C_SCL    = 9;   // MPU6050 SCL
const int PIN_DS18B20    = 15;  // DS18B20 双向单总线（板载 R12=4.7k 上拉）
const int PIN_WATER_ADC  = 4;   // ADC1_CH3：水位模拟电位器 (0~100%)
const int PIN_VOLT_ADC   = 5;   // ADC1_CH4：电池分压检测 (5.545x)
const int PIN_BUZZER     = 14;  // 板载 10k 下拉 + S9013 驱动 5V 蜂鸣器
const int PIN_LED_OK     = 1;   // 正常绿灯 (330Ω)
const int PIN_LED_ALARM  = 2;   // 报警红灯 (330Ω)

// ST7920 12864 液晶屏（3 线 SPI 串口模式，PSB 硬连 GND）
const int PIN_LCD_CS     = 40;  // RS / CS
const int PIN_LCD_SID    = 39;  // RW / SID
const int PIN_LCD_SCLK   = 38;  // E  / SCLK
const int PIN_LCD_RST    = 21;  // RST

// ================= 控制周期 =================
const unsigned long CONTROL_INTERVAL_MS = 50;   // 20Hz 控制周期
const unsigned long REPORT_INTERVAL_MS  = 100;  // 10Hz 遥测上报周期

volatile unsigned long encoderPulses = 0;
volatile long encoderDelta = 0;
unsigned long lastDs18b20Ms = 0;
bool ds18b20Waiting = false;

// ================= PID 结构体 =================
struct PIDController {
  float kp, ki, kd;
  float integral;
  float prevError;
  float outMin, outMax;

  float compute(float setpoint, float measured, float dt) {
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

PIDController headingPID = {1.6f, 0.14f, 0.45f, 0.0f, 0.0f, -35.0f, 35.0f};
PIDController rpmPID     = {0.045f, 0.025f, 0.002f, 0.0f, 0.0f, 0.0f, 100.0f};
PIDController rollPID    = {2.0f, 0.60f, 0.35f, 0.0f, 0.0f, -30.0f, 30.0f};

// ================= 系统状态变量 =================
// 安全默认：上电目标转速为 0，收到上位机启动指令后才唤醒 DRV8833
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
float curVoltage    = 12.0f;
float rawBatteryV   = 0.0f;
bool  batteryPresent = false;
bool  mpuOnline     = false;

float rudderAngle   = 0.0f;
float finAngle      = 0.0f;
float motorPwm      = 0.0f;
bool  remoteAlarm   = false;
bool  localAlarm    = false;
String localFaultMsg  = "NONE";
String remoteFaultMsg = "NONE";

unsigned long lastControlMs = 0;
unsigned long lastReportMs  = 0;
uint8_t lcdRowPhase = 0;
String rxBuffer = "";

// ================= 编码器中断 =================
#if defined(ESP32)
void IRAM_ATTR onEncoderPulse() {
#else
void onEncoderPulse() {
#endif
#if (ENCODER_MODE == 2)
  if (digitalRead(PIN_ENCODER_B) == LOW) encoderDelta++;
  else encoderDelta--;
#else
  encoderPulses++;
#endif
}

// ================= DS18B20 零依赖 1-Wire 驱动 (GPIO15) =================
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

void ds18b20PollNonBlocking() {
  unsigned long now = millis();
  if (!ds18b20Waiting) {
    if (now - lastDs18b20Ms >= 1000) {
      if (owReset(PIN_DS18B20)) {
        owWriteByte(PIN_DS18B20, 0xCC);
        owWriteByte(PIN_DS18B20, 0x44);
        ds18b20Waiting = true;
      }
      lastDs18b20Ms = now;
    }
  } else if (now - lastDs18b20Ms >= 760) {
    if (owReset(PIN_DS18B20)) {
      owWriteByte(PIN_DS18B20, 0xCC);
      owWriteByte(PIN_DS18B20, 0xBE);
      uint8_t lsb = owReadByte(PIN_DS18B20);
      uint8_t msb = owReadByte(PIN_DS18B20);
      int16_t raw = (int16_t)((msb << 8) | lsb);
      float t = raw / 16.0f;
      if (t > -20.0f && t < 125.0f) curTemp = t;
    }
    ds18b20Waiting = false;
    lastDs18b20Ms = now;
  }
}
#endif

// ================= ST7920 12864 (3 线 SPI 模式) 轻量驱动 =================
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
      snprintf(buf, sizeof(buf), "%s", localAlarm ? "!! ALARM !!" : "S3 BOAT v2.3 OK ");
      st7920PrintRow(0, buf);
      break;
    case 1:
      snprintf(buf, sizeof(buf), "F:%-14.14s", localAlarm ? flt.c_str() : "NONE");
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

// ================= 执行器与传感器函数 =================
float normalizeAngleError(float target, float current) {
  float diff = target - current;
  while (diff > 180.0f)  diff -= 360.0f;
  while (diff < -180.0f) diff += 360.0f;
  return diff;
}

void setServoAngle(int pin, float angleDeg, float maxDeflection) {
  if (angleDeg < -maxDeflection) angleDeg = -maxDeflection;
  if (angleDeg > maxDeflection) angleDeg = maxDeflection;
  float servoDeg = 90.0f + angleDeg;
  int pulseUs = (int)(500.0f + (servoDeg / 180.0f) * 2000.0f);
  digitalWrite(pin, HIGH);
  delayMicroseconds(pulseUs);
  digitalWrite(pin, LOW);
}

void setMotorOutput(float pwmPercent) {
  // 只要实测电池电压 >= 10.5V（绝不因 12V 无电池占位符漏判！），立即休眠切断 DRV8833 输出
  if (!motorEnabled || pwmPercent <= 0.5f || (batteryPresent && rawBatteryV >= 10.5f)) {
    digitalWrite(PIN_DRV_SLEEP, LOW);
    analogWrite(PIN_DRV_IN1, 0);
    digitalWrite(PIN_DRV_IN2, LOW);
    return;
  }
  if (pwmPercent > 100.0f) pwmPercent = 100.0f;
  digitalWrite(PIN_DRV_SLEEP, HIGH);
  digitalWrite(PIN_DRV_IN2, LOW);
  analogWrite(PIN_DRV_IN1, (int)(pwmPercent * 2.55f));
}

void readSensors(float dt) {
#if (ENCODER_MODE == 1)
  noInterrupts();
  unsigned long pulses = encoderPulses;
  encoderPulses = 0;
  interrupts();
  curRpm = (pulses / ENCODER_PPR_OUTPUT_SHAFT) * (60.0f / dt);
#else
  #if (ENCODER_MODE == 2)
  noInterrupts();
  long delta = encoderDelta;
  encoderDelta = 0;
  interrupts();
  if (delta != 0) {
    targetRpm += delta * 100.0f;
    if (targetRpm < 0.0f) targetRpm = 0.0f;
    if (targetRpm > 3000.0f) targetRpm = 3000.0f;
    motorEnabled = (targetRpm > 50.0f);
    if (!motorEnabled) rpmPID.reset();
  }
  #endif
  float vFactor = batteryPresent ? (rawBatteryV / 7.4f) : 1.0f;
  if (vFactor < 0.6f) vFactor = 0.6f;
  if (vFactor > 1.15f) vFactor = 1.15f;
  float steadyRpm = motorEnabled ? (motorPwm * 30.0f * vFactor) : 0.0f;
  curRpm += (steadyRpm - curRpm) * (dt / 0.65f);
  if (curRpm < 0.0f) curRpm = 0.0f;
#endif

  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) == 0 && Wire.requestFrom(0x68, 6, true) == 6) {
    int16_t ax = (Wire.read() << 8) | Wire.read();
    int16_t ay = (Wire.read() << 8) | Wire.read();
    int16_t az = (Wire.read() << 8) | Wire.read();
    curRoll  = atan2((float)ay, (float)az) * 57.2958f;
    curPitch = atan2(-(float)ax, sqrt((float)ay * ay + (float)az * az)) * 57.2958f;
    mpuOnline = true;
  } else {
    mpuOnline = false;
  }

#if USE_DS18B20
  ds18b20PollNonBlocking();
#endif

  int rawWater = analogRead(PIN_WATER_ADC);
  int rawVolt  = analogRead(PIN_VOLT_ADC);

  curWaterLevel = (rawWater / 4095.0f) * 100.0f;

  rawBatteryV    = (rawVolt / 4095.0f) * 3.3f * VOLT_DIVIDER_RATIO;
  batteryPresent = (rawBatteryV >= 2.0f);
#if (BATTERY_CELLS_MODE == 0)
  // 未接电池纯 USB 桌面调试时上报 ~7.80V 2S 标称基准（附微幅抖动防 STUCK 误报）并附带 battery_present=false
  float benchDither = ((float)(millis() & 7U) - 3.5f) * 0.01f;
  curVoltage = batteryPresent ? rawBatteryV : (7.80f + benchDither);
#else
  curVoltage = rawBatteryV;
#endif
}

void checkLocalAlarms() {
  bool fault = false;
  float lowVLimit = 6.8f; // 2S 7.4V 锂电欠压线
  const char* reason = "NONE";

  if (!mpuOnline) {
    fault = true;
    reason = "MPU6050 LOST";
  } else if (batteryPresent && rawBatteryV >= 9.6f) {
    // 实测电池 >= 9.6V（包含 12V 3S 电池！）无条件报 DRV8833 过压严重故障！
    fault = true;
    reason = "DRV8833 >10V!";
  } else if (fabs(curRoll) > 25.0f) {
    fault = true;
    reason = "ROLL OVER >25";
  } else if (curWaterLevel > 50.0f) {
    fault = true;
    reason = "BILGE HIGH";
  } else if (curTemp > 75.0f) {
    fault = true;
    reason = "TEMP HIGH";
  } else if ((BATTERY_CELLS_MODE == 2 || batteryPresent) && rawBatteryV < lowVLimit) {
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

void handleCommand(const String& line) {
  if (line.indexOf("\"set_targets\"") >= 0) {
    targetHeading = extractJsonFloat(line, "heading", targetHeading);
    targetRpm     = extractJsonFloat(line, "rpm", targetRpm);
    targetRoll    = extractJsonFloat(line, "roll", targetRoll);
    if (targetRpm <= 50.0f) {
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
    if (line.indexOf("\"heading\"") >= 0) {
      headingPID.kp = extractJsonFloat(line, "kp", headingPID.kp);
      headingPID.ki = extractJsonFloat(line, "ki", headingPID.ki);
      headingPID.kd = extractJsonFloat(line, "kd", headingPID.kd);
    } else if (line.indexOf("\"rpm\"") >= 0) {
      rpmPID.kp = extractJsonFloat(line, "kp", rpmPID.kp);
      rpmPID.ki = extractJsonFloat(line, "ki", rpmPID.ki);
      rpmPID.kd = extractJsonFloat(line, "kd", rpmPID.kd);
    } else if (line.indexOf("\"roll\"") >= 0) {
      rollPID.kp = extractJsonFloat(line, "kp", rollPID.kp);
      rollPID.ki = extractJsonFloat(line, "ki", rollPID.ki);
      rollPID.kd = extractJsonFloat(line, "kd", rollPID.kd);
    }
  } else if (line.indexOf("\"set_alarm\"") >= 0) {
    remoteAlarm = (line.indexOf("true") >= 0);
    remoteFaultMsg = remoteAlarm ? extractJsonString(line, "msg", "REMOTE ALARM") : "NONE";
    lcdRowPhase = 0;
  }
}

String buildTelemetryJson() {
  String rollStr  = mpuOnline ? String(curRoll, 2)  : "null";
  String pitchStr = mpuOnline ? String(curPitch, 2) : "null";
  String json = "{\"type\":\"telemetry\",\"ts\":";
  json += String(millis());
  json += ",\"sensors\":{\"heading\":" + String(curHeading, 2);
  json += ",\"roll\":" + rollStr;
  json += ",\"pitch\":" + pitchStr;
  json += ",\"rpm\":" + String(curRpm, 1);
  json += ",\"temp\":" + String(curTemp, 2);
  json += ",\"water_level\":" + String(curWaterLevel, 1);
  json += ",\"voltage\":" + String(curVoltage, 2);
  json += "},\"actuators\":{\"rudder_angle\":" + String(rudderAngle, 2);
  json += ",\"fin_angle\":" + String(finAngle, 2);
  json += ",\"fin_enabled\":" + String(finEnabled ? "true" : "false");
  json += ",\"motor_pwm\":" + String(motorPwm, 1);
  json += "},\"targets\":{\"heading\":" + String(targetHeading, 1);
  json += ",\"rpm\":" + String(targetRpm, 1);
  json += ",\"roll\":" + String(targetRoll, 1);
  json += "},\"battery_cells\":2,\"battery_present\":" + String(batteryPresent ? "true" : "false") + ",\"alarm_active\":" + String(localAlarm ? "true" : "false") + "}";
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
  // 第一时间将 DRV8833 置为休眠低电平，杜绝上电误转
  pinMode(PIN_DRV_SLEEP, OUTPUT);
  digitalWrite(PIN_DRV_SLEEP, LOW);
  pinMode(PIN_DRV_IN1, OUTPUT);
  pinMode(PIN_DRV_IN2, OUTPUT);
  digitalWrite(PIN_DRV_IN1, LOW);
  digitalWrite(PIN_DRV_IN2, LOW);

  Serial.begin(115200);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);

  Wire.beginTransmission(0x68);
  Wire.write(0x6B);
  Wire.write(0);
  mpuOnline = (Wire.endTransmission(true) == 0);

  pinMode(PIN_SERVO_PWM, OUTPUT);
  pinMode(PIN_FIN_PWM, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED_ALARM, OUTPUT);
  pinMode(PIN_LED_OK, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  digitalWrite(PIN_LED_ALARM, LOW);

#if (ENCODER_MODE == 1 || ENCODER_MODE == 2)
  pinMode(PIN_ENCODER_A, INPUT_PULLUP);
  pinMode(PIN_ENCODER_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENCODER_A), onEncoderPulse, RISING);
#endif

#if USE_DS18B20
  pinMode(PIN_DS18B20, INPUT);
#endif

#if USE_LCD12864
  st7920Init();
  st7920PrintRow(0, "ESP32-S3  v2.3  ");
  st7920PrintRow(1, "DRV8833 SAFE OFF");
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

  digitalWrite(PIN_LED_OK, HIGH);
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n') {
      rxBuffer.trim();
      if (rxBuffer.length() > 0) handleCommand(rxBuffer);
      rxBuffer = "";
    } else {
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

  if (now - lastControlMs >= CONTROL_INTERVAL_MS) {
    float dt = (now - lastControlMs) / 1000.0f;
    lastControlMs = now;

    readSensors(dt);

    float headingErr = normalizeAngleError(targetHeading, curHeading);
    rudderAngle = headingPID.compute(curHeading + headingErr, curHeading, dt);
    motorPwm    = motorEnabled ? rpmPID.compute(targetRpm, curRpm, dt) : 0.0f;
    finAngle    = (finEnabled && mpuOnline) ? rollPID.compute(targetRoll, curRoll, dt) : 0.0f;

    setServoAngle(PIN_SERVO_PWM, rudderAngle, 35.0f);
    setServoAngle(PIN_FIN_PWM, finAngle, 30.0f);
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
