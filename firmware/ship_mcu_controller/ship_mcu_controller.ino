/**
 * 微型船体控制系统 - 单片机下位机固件 (ESP32 / Arduino 兼容，配套 Carrier PCB v1.1)
 * 功能：
 *  1. 多路传感器采集（MPU6050 姿态、霍尔编码器或无编码器转速观测、温度、舱底水位、电池电压）
 *  2. 三路 PID 闭环控制（航向角 -> 舵机；主机转速 -> 推进电机 PWM；横摇角 -> 减摇鳍舵机）
 *  3. 安全启动保护：TB6612 STBY (GPIO4) 上电默认拉低失能，默认 targetRpm=0，收到启动指令后才使能
 *  4. 电压分压精准适配 10k+2.2k (5.545x)，支持无电池 / 2S(7.4V) / 3S(12V) 自动识别防误报
 *  5. 支持 USB 串口 (115200 bps) 与 Wi-Fi UDP 无线双通道 JSON 通信
 *  6. 本地声光报警 + 内置零依赖 ST7920 12864 液晶屏（3 线 SPI 模式，PSB=GND）实时故障显示
 */

#include <Wire.h>

// ================= 用户可调功能配置 =================
// 1 = 启用 Wi-Fi UDP 无线回传（下水航行）；0 = 仅 USB 串口调试
#define USE_WIFI           1

// 电池档位：0 = 自动识别（未接电池<2.0V上报12.0V基准防误报；2.0~9.5V按2S 7.4V 欠压6.8V；>=9.5V按3S 12V 欠压10.2V）
//          2 = 固定 2S 7.4V 锂电池 (欠压阈值 6.8V)
//          3 = 固定 3S 12V 锂电池  (欠压阈值 10.2V)
#define BATTERY_CELLS_MODE 0

// 编码器模式：0 = 无编码器马达（一阶观测器估算转速）
//            1 = 电机霍尔单相测速（GPIO34）
//            2 = EC11 A/B 相正交编码器（GPIO34/35，3.3V，旋钮调节目标转速）
#define ENCODER_MODE       2

// 1 = 使用 DS18B20 数字单总线温度传感器（GPIO15 + 4.7k上拉）；0 = 使用模拟温度传感器
#define USE_DS18B20        1

// 1 = 启用 ST7920 12864 液晶屏（3 线 SPI 模式，PSB=GND）；0 = 禁用
#define USE_LCD12864       1

// 电池分压比：(R1 + R2) / R2 = (10k + 2.2k) / 2.2k = 5.545f（请用万用表实测微调）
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

// ================= 引脚定义 (完全对应 ESP32-30Pin Carrier PCB v1.2) =================
const int PIN_MOTOR_PWM  = 25;
const int PIN_MOTOR_IN1  = 26;
const int PIN_MOTOR_IN2  = 27;
const int PIN_MOTOR_STBY = 4;   // 经 JP_STBY 接 TB6612 STBY（板载 10k 下拉，上电默认失能）
const int PIN_ENCODER_A  = 34;  // EC11 A相 / 霍尔编码器（3.3V 仅输入）
const int PIN_ENCODER_B  = 35;  // EC11 B相（3.3V 仅输入）
const int PIN_SERVO_PWM  = 18;
const int PIN_FIN_PWM    = 19;  // 减摇鳍舵机 PWM 引脚
const int PIN_DS18B20    = 15;  // DS18B20 双向单总线（板载 R12=4.7k 上拉至 3.3V）
const int PIN_WATER_ADC  = 32;  // 舱底水位模拟电位器 (0~100%)
const int PIN_VOLT_ADC   = 33;  // 电池电压分压 (10k+2.2k = 5.545x)
const int PIN_BUZZER     = 12;  // 板载 10k 下拉 + S9013 驱动 5V 蜂鸣器
const int PIN_LED_ALARM  = 13;
const int PIN_LED_OK     = 14;

// ST7920 12864 液晶屏（3 线 SPI 串口模式，PSB 硬连 GND）
const int PIN_LCD_CS     = 5;   // RS / CS
const int PIN_LCD_SID    = 23;  // RW / SID (MOSI)
const int PIN_LCD_SCLK   = 16;  // E  / SCLK
const int PIN_LCD_RST    = 17;  // RST

// ================= 控制周期与编码器参数 =================
const unsigned long CONTROL_INTERVAL_MS = 50;   // 20Hz 控制周期
const unsigned long REPORT_INTERVAL_MS  = 100;  // 10Hz 遥测上报周期
const int ENCODER_PPR = 20;                     // 编码器每转脉冲数

volatile unsigned long encoderPulses = 0;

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
// 安全默认：上电目标转速为 0，收到上位机启动指令后才使能 TB6612 STBY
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

volatile long encoderDelta = 0;
unsigned long lastDs18b20Ms = 0;
bool ds18b20Waiting = false;

// ================= 编码器中断 (霍尔单相 / EC11 A/B 双相) =================
#if defined(ESP32)
void IRAM_ATTR onEncoderPulse() {
#else
void onEncoderPulse() {
#endif
#if (ENCODER_MODE == 2)
  // EC11 正交方向判断：A 上升沿时读取 B 相电平
  if (digitalRead(PIN_ENCODER_B) == LOW) encoderDelta++;
  else encoderDelta--;
#else
  encoderPulses++;
#endif
}

// ================= DS18B20 零依赖 1-Wire 单总线驱动 (GPIO15) =================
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
        owWriteByte(PIN_DS18B20, 0xCC); // Skip ROM
        owWriteByte(PIN_DS18B20, 0x44); // Convert T
        ds18b20Waiting = true;
      }
      lastDs18b20Ms = now;
    }
  } else if (now - lastDs18b20Ms >= 760) {
    if (owReset(PIN_DS18B20)) {
      owWriteByte(PIN_DS18B20, 0xCC);
      owWriteByte(PIN_DS18B20, 0xBE); // Read Scratchpad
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

  st7920Write(false, 0x30); // 基本指令集 (8-bit)
  delay(2);
  st7920Write(false, 0x0C); // 开显示、关游标
  delay(2);
  st7920Write(false, 0x01); // 清屏
  delay(5);
  st7920Write(false, 0x06); // 地址递增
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
      snprintf(buf, sizeof(buf), "%s", localAlarm ? "!! ALARM !!" : "SMART BOAT  [OK]");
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

// ================= 工具函数 =================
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
  if (!motorEnabled || pwmPercent <= 0.5f) {
    digitalWrite(PIN_MOTOR_STBY, LOW);
    digitalWrite(PIN_MOTOR_IN1, LOW);
    digitalWrite(PIN_MOTOR_IN2, LOW);
    analogWrite(PIN_MOTOR_PWM, 0);
    return;
  }
  if (pwmPercent > 100.0f) pwmPercent = 100.0f;
  digitalWrite(PIN_MOTOR_STBY, HIGH);
  digitalWrite(PIN_MOTOR_IN1, HIGH);
  digitalWrite(PIN_MOTOR_IN2, LOW);
  analogWrite(PIN_MOTOR_PWM, (int)(pwmPercent * 2.55f));
}

void readSensors(float dt) {
#if (ENCODER_MODE == 1)
  noInterrupts();
  unsigned long pulses = encoderPulses;
  encoderPulses = 0;
  interrupts();
  curRpm = (pulses / (float)ENCODER_PPR) * (60.0f / dt);
#else
  #if (ENCODER_MODE == 2)
  // EC11 旋钮实时增减目标转速（每格 ±100 RPM，旋转 >0 自动使能，归 0 自动安全停机）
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
  // 无霍尔编码器马达：一阶动力学转速估算
  float vFactor = (curVoltage > 9.5f) ? (curVoltage / 12.0f) : (curVoltage / 7.4f);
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

  float measuredV = (rawVolt / 4095.0f) * 3.3f * VOLT_DIVIDER_RATIO;
#if (BATTERY_CELLS_MODE == 0)
  // 未接电池（ADC < 2.0V）时输出 12.0V 桌面调试基准防误报
  curVoltage = (measuredV < 2.0f) ? 12.0f : measuredV;
#else
  curVoltage = measuredV;
#endif
}

void checkLocalAlarms() {
  bool fault = false;
  float lowVLimit = 10.2f;
  const char* reason = "NONE";

#if (BATTERY_CELLS_MODE == 2)
  lowVLimit = 6.8f;
#elif (BATTERY_CELLS_MODE == 0)
  if (curVoltage >= 2.0f && curVoltage < 9.5f) {
    lowVLimit = 6.8f; // 自动识别 2S 7.4V 锂电池
  }
#endif

  if (!mpuOnline) {
    fault = true;
    reason = "MPU6050 LOST";
  } else if (fabs(curRoll) > 25.0f) {
    fault = true;
    reason = "ROLL OVER >25";
  } else if (curWaterLevel > 50.0f) {
    fault = true;
    reason = "BILGE HIGH";
  } else if (curTemp > 75.0f) {
    fault = true;
    reason = "TEMP HIGH";
  } else if (curVoltage < lowVLimit) {
    fault = true;
    reason = "LOW VOLTAGE";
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
  json += "},\"alarm_active\":" + String(localAlarm ? "true" : "false") + "}";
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
  // 第一时间拉低 TB6612 STBY 与方向脚，确保上电瞬间电机绝对不会误转
  pinMode(PIN_MOTOR_STBY, OUTPUT);
  digitalWrite(PIN_MOTOR_STBY, LOW);
  pinMode(PIN_MOTOR_PWM, OUTPUT);
  pinMode(PIN_MOTOR_IN1, OUTPUT);
  pinMode(PIN_MOTOR_IN2, OUTPUT);
  digitalWrite(PIN_MOTOR_IN1, LOW);
  digitalWrite(PIN_MOTOR_IN2, LOW);
  analogWrite(PIN_MOTOR_PWM, 0);

  Serial.begin(115200);
  Wire.begin();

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
  pinMode(PIN_ENCODER_A, INPUT);
  pinMode(PIN_ENCODER_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ENCODER_A), onEncoderPulse, RISING);
#endif

#if USE_DS18B20
  pinMode(PIN_DS18B20, INPUT);
#endif

#if USE_LCD12864
  st7920Init();
  st7920PrintRow(0, "SMART BOAT v1.2 ");
  st7920PrintRow(1, "MOTOR: SAFE STOP");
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
