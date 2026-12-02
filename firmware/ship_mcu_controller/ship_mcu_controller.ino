/**
 * 微型船体控制系统 - 单片机下位机固件 (ESP32 / Arduino 兼容)
 * 功能：
 *  1. 多路传感器采集（MPU6050 姿态、编码器转速、温度、舱底水位、电池电压）
 *  2. 三路 PID 闭环控制（航向角 -> 舵机；主机转速 -> 推进电机 PWM；横摇角 -> 减摇鳍舵机）
 *  3. 支持 USB 串口 (115200 bps) 与 Wi-Fi UDP 无线双通道 JSON 通信
 *  4. 本地蜂鸣器与 LED 声光报警
 */

#include <Wire.h>

// ================= 无线网络配置 (ESP32) =================
// 将 USE_WIFI 设为 1 即可启用 Wi-Fi UDP 无线回传（适合下水航行）
// 设为 0 则仅使用 USB 串口（适合桌面有线调试）
#define USE_WIFI 1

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

// ================= 引脚定义 (ESP32 默认，可按需修改) =================
const int PIN_MOTOR_PWM  = 25;
const int PIN_MOTOR_IN1  = 26;
const int PIN_MOTOR_IN2  = 27;
const int PIN_ENCODER_A  = 34;
const int PIN_SERVO_PWM  = 18;
const int PIN_FIN_PWM    = 19;  // 减摇鳍舵机 PWM 引脚
const int PIN_TEMP_ADC   = 35;
const int PIN_WATER_ADC  = 32;
const int PIN_VOLT_ADC   = 33;
const int PIN_BUZZER     = 12;
const int PIN_LED_ALARM  = 13;
const int PIN_LED_OK     = 14;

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
};

PIDController headingPID = {1.6f, 0.14f, 0.45f, 0.0f, 0.0f, -35.0f, 35.0f};
PIDController rpmPID     = {0.045f, 0.025f, 0.002f, 0.0f, 0.0f, 0.0f, 100.0f};
PIDController rollPID    = {2.0f, 0.60f, 0.35f, 0.0f, 0.0f, -30.0f, 30.0f};

// ================= 系统状态变量 =================
float targetHeading = 90.0f;
float targetRpm     = 1200.0f;
float targetRoll    = 0.0f;
bool  finEnabled    = true;

float curHeading    = 90.0f;
float curRoll       = 0.0f;
float curPitch      = 0.0f;
float curRpm        = 0.0f;
float curTemp       = 28.0f;
float curWaterLevel = 0.0f;
float curVoltage    = 12.0f;

float rudderAngle   = 0.0f;
float finAngle      = 0.0f;
float motorPwm      = 0.0f;
bool  remoteAlarm   = false;
bool  localAlarm    = false;

unsigned long lastControlMs = 0;
unsigned long lastReportMs  = 0;
String rxBuffer = "";

// ================= 编码器中断 =================
#if defined(ESP32)
void IRAM_ATTR onEncoderPulse() {
#else
void onEncoderPulse() {
#endif
  encoderPulses++;
}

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
  if (pwmPercent < 0.0f) pwmPercent = 0.0f;
  if (pwmPercent > 100.0f) pwmPercent = 100.0f;
  digitalWrite(PIN_MOTOR_IN1, HIGH);
  digitalWrite(PIN_MOTOR_IN2, LOW);
  analogWrite(PIN_MOTOR_PWM, (int)(pwmPercent * 2.55f));
}

void readSensors(float dt) {
  noInterrupts();
  unsigned long pulses = encoderPulses;
  encoderPulses = 0;
  interrupts();
  curRpm = (pulses / (float)ENCODER_PPR) * (60.0f / dt);

  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) == 0 && Wire.requestFrom(0x68, 6, true) == 6) {
    int16_t ax = (Wire.read() << 8) | Wire.read();
    int16_t ay = (Wire.read() << 8) | Wire.read();
    int16_t az = (Wire.read() << 8) | Wire.read();
    curRoll  = atan2((float)ay, (float)az) * 57.2958f;
    curPitch = atan2(-(float)ax, sqrt((float)ay * ay + (float)az * az)) * 57.2958f;
  }

  int rawTemp  = analogRead(PIN_TEMP_ADC);
  int rawWater = analogRead(PIN_WATER_ADC);
  int rawVolt  = analogRead(PIN_VOLT_ADC);

  curTemp       = (rawTemp / 4095.0f) * 100.0f;
  curWaterLevel = (rawWater / 4095.0f) * 100.0f;
  curVoltage    = (rawVolt / 4095.0f) * 3.3f * 5.0f;
}

void checkLocalAlarms() {
  bool fault = false;
  if (fabs(curRoll) > 25.0f)   fault = true;
  if (curTemp > 75.0f)         fault = true;
  if (curWaterLevel > 50.0f)   fault = true;
  if (curVoltage < 10.2f)      fault = true;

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

void handleCommand(const String& line) {
  if (line.indexOf("\"set_targets\"") >= 0) {
    targetHeading = extractJsonFloat(line, "heading", targetHeading);
    targetRpm     = extractJsonFloat(line, "rpm", targetRpm);
    targetRoll    = extractJsonFloat(line, "roll", targetRoll);
    if (line.indexOf("\"fin_enabled\":false") >= 0) {
      finEnabled = false;
      rollPID.integral = 0.0f;
      rollPID.prevError = 0.0f;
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
  }
}

String buildTelemetryJson() {
  String json = "{\"type\":\"telemetry\",\"ts\":";
  json += String(millis());
  json += ",\"sensors\":{\"heading\":" + String(curHeading, 2);
  json += ",\"roll\":" + String(curRoll, 2);
  json += ",\"pitch\":" + String(curPitch, 2);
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
  // 1. 始终输出至串口方便本地调试
  Serial.println(payload);

  // 2. 若启用 Wi-Fi，则通过 UDP 无线发送至电脑上位机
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
  Serial.begin(115200);
  Wire.begin();

  Wire.beginTransmission(0x68);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);

  pinMode(PIN_MOTOR_PWM, OUTPUT);
  pinMode(PIN_MOTOR_IN1, OUTPUT);
  pinMode(PIN_MOTOR_IN2, OUTPUT);
  pinMode(PIN_SERVO_PWM, OUTPUT);
  pinMode(PIN_FIN_PWM, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED_ALARM, OUTPUT);
  pinMode(PIN_LED_OK, OUTPUT);

  pinMode(PIN_ENCODER_A, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENCODER_A), onEncoderPulse, RISING);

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
  // 1. 接收串口指令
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

  // 2. 接收 Wi-Fi UDP 无线指令
#if defined(ESP32) && USE_WIFI
  int pktSize = udp.parsePacket();
  if (pktSize > 0) {
    String udpCmd = udp.readStringUntil('\n');
    udpCmd.trim();
    if (udpCmd.length() > 0) handleCommand(udpCmd);
  }
#endif

  unsigned long now = millis();

  // 3. 定时采样与三路 PID 闭环控制
  if (now - lastControlMs >= CONTROL_INTERVAL_MS) {
    float dt = (now - lastControlMs) / 1000.0f;
    lastControlMs = now;

    readSensors(dt);

    float headingErr = normalizeAngleError(targetHeading, curHeading);
    rudderAngle = headingPID.compute(curHeading + headingErr, curHeading, dt);
    motorPwm    = rpmPID.compute(targetRpm, curRpm, dt);
    finAngle    = finEnabled ? rollPID.compute(targetRoll, curRoll, dt) : 0.0f;

    setServoAngle(PIN_SERVO_PWM, rudderAngle, 35.0f);
    setServoAngle(PIN_FIN_PWM, finAngle, 30.0f);
    setMotorOutput(motorPwm);
    checkLocalAlarms();
  }

  // 4. 定时上报遥测数据
  if (now - lastReportMs >= REPORT_INTERVAL_MS) {
    lastReportMs = now;
    sendTelemetry();
  }
}
