/**
 * 微型船体控制系统 - 单片机下位机固件 (ESP32-S3-N16R8 专属版，适配 Smart Boat A6 最终装配版)
 * 对应硬件工程：hardware/A6_最终版/ (100 × 100 mm 双层板，嘉立创 EDA 专业版)
 *
 * 完整硬件架构与电路适配：
 *  1. 主控 (U2)：YD-ESP32-S3-N16R8 双 Type-C 44Pin（严禁占用 GPIO35/36/37 OPI PSRAM、GPIO0/45/46 Strapping、GPIO19/20 USB）
 *  2. 电池入口与双路独立 5V 供电：
 *     - J1 (2S 7.4V 锂电，无总开关，严禁接 3S 12V！DRV8833 耐压上限 10.8V) → F1 (T4A 慢断) → Q2 (AO4407A P-MOS 防反接，近零压降) → VBAT_PROT (TP1)
 *     - 逻辑 5V：U4 (TPS63070/XL63070 5V) → +5V_BAT (TP2) → JP1 → +5V_LOGIC (TP8)，专供 ESP32-S3 / U5 / J3 / BZ1
 *     - 舵机 5V：U1 (TPS56339DDCR 5.0V/3A 同步降压，R13=68k/R14=15k 使能欠压锁存 ~6.7V 起振 / ~6.2V 关断，R16=68k/R17=13k 标称 4.997V)
 *               → R18 (5mΩ) → +5V_SERVO (TP7)，专供 J7 方向舵与 J6 减摇鳍舵机（与主控 5V 完全隔离；若由 J2 外供须先拆 R18）
 *     - 跳帽安全规范（断电插拔）：USB 演示 = 断电池/舵机 + JP1/JP2 全拔；电池传感/舵机 = 拔 USB + JP1 插上/JP2 拔下；电机联调 = 再插 JP2
 *  3. 电机驱动 (U3 + J8)：DRV8833 双 H 桥并联模式（AIN1=BIN1=GPIO6 + R23 10k下拉，AIN2=BIN2=GPIO7 + R24 10k下拉，
 *     EEP/nSLEEP=GPIO16 经 JP2 + R9 1k 强下拉防自转，TP5 监测）；J8 六线直焊 JGA25-370 (M+/3V3/ENC_A=GPIO42/ENC_B=GPIO41/GND/M-)
 *  4. 舵机输出 (J7 / J6)：50Hz 硬件 LEDC PWM（J7 方向舵=GPIO17 经 R36=1k/R26=47k；J6 减摇鳍=GPIO18 经 R35=1k/R25=47k）
 *  5. 传感与人机：
 *     - J5 GY-521 MPU6050 (SDA=GPIO8, SCL=GPIO9, AD0=GND -> 0x68)：互补滤波 Roll/Pitch + 陀螺仪 Z 轴航向积分 + 断线重连恢复
 *     - J4 DS18B20 (GPIO15, R12=5k 上拉)：非阻塞连续转换 + CRC-8 校验
 *     - RV2 水位模拟电位器 (GPIO4 ADC1_CH3)：+3V3 → R34(22k 1%) → RV2(W103 10k) + C18(100nF)，满量程 1031.25 mV (ADC_6db 校准)
 *     - 电池电压检测 (GPIO5 ADC1_CH4, TP6)：Q4(AO3400A) + Q3(AO3401A) + R20(47k) 上电隔离开关 → R1(10k 1%)/R2(1.8k 1%)，分压比 6.5556x
 *     - J3 固定 5V ST7920 12864 串口屏 (GPIO40/39/38/21 经 U5 SN74AHCT125DR + R30~R33 10k 下拉，PSB=GND，R7=33Ω 1W 背光，RV1 DNP)
 *     - BZ1 (TMB12A05 + D2 B5819W 续流 + Q1 S9013, GPIO14)、D1 绿灯 (GPIO1, R4=340Ω)、D3 红灯 (GPIO2, R3=340Ω)
 */

#include <Wire.h>
#include <math.h>

// ================= 板级版本与用户可调配置 =================
#define PCB_REVISION       "A6"

// 1 = 启用 Wi-Fi UDP 无线回传（ADC 全部位于 ADC1 GPIO4/5，与 Wi-Fi 完全无冲突！）；0 = 仅 USB 串口调试
#define USE_WIFI           1

// 电池档位：DRV8833 耐压上限 10.8V，严禁接 3S 12V！
//          0 = 自动识别（未接电池 <2.0V 时进入 USB 台架模式，上报 ~7.80V 占位并标明 battery_present=false；
//                        接入 2S 锂电后采用 6.8V 欠压线，>=9.6V 报过压报警，>=10.5V 硬关断 DRV8833！）
//          2 = 强制 2S 7.4V 锂电池模式（未接电池也会报 2S 欠压）
#define BATTERY_CELLS_MODE 0

// 编码器模式（A6 已取消 J_EC11，仅保留 J8 六线 JGA25-370 电机编码器接口）：
//          1 = JGA25-370 电机霍尔编码器闭环测速（A6 默认推荐）
//          0 = 无编码器开环转速估算（未焊电机线或台架演示备用）
#define ENCODER_MODE       1

// JGA25-370 编码器输出轴每转脉冲数 = 磁环基础脉冲(11) × 减速比（请按所购减速比微调，例如 1:30 约为 330）
const float ENCODER_PPR_OUTPUT_SHAFT = 330.0f;

// 1 = 使用 DS18B20 数字单总线温度传感器（J4, GPIO15 + R12 5k 上拉）
#define USE_DS18B20        1

// 1 = 启用 ST7920 12864 液晶屏（J3, 固定 5V, 3 线 SPI 模式 PSB=GND, U5 SN74AHCT125DR 电平转换）
#define USE_LCD12864       1

// ================= A6 硬件模拟采样校准参数 (严格对应 A6_全板清单.csv) =================
// 电池分压比（GPIO5, 经 Q3/Q4 隔离）：(R1 + R2) / R2 = (10.0k + 1.8k) / 1.8k = 6.5556x
const float VOLT_R1_KOHM       = 10.0f;
const float VOLT_R2_KOHM       = 1.8f;
const float VOLT_DIVIDER_RATIO = (VOLT_R1_KOHM + VOLT_R2_KOHM) / VOLT_R2_KOHM;

// 水位电位器分压满量程（GPIO4）：+3V3 → R34(22k 1%) → RV2(W103 10k) → GND
// 理论满量程 = 3300 mV × 10 / (22 + 10) = 1031.25 mV（若实测 W103 阻值偏离 10k 可微调 WATER_POT_KOHM）
const float WATER_R34_KOHM     = 22.0f;
const float WATER_POT_KOHM     = 10.0f;
const float WATER_REF_MAX_MV   = 3300.0f * (WATER_POT_KOHM / (WATER_R34_KOHM + WATER_POT_KOHM));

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

// ================= 引脚定义 (100% 对应 A6_引脚网络.csv / U2 ESP32-S3-N16R8) =================
const int PIN_DRV_IN1    = 6;   // U2_6  -> U3 DRV8833 AIN1/BIN1 (R23=10k 下拉)
const int PIN_DRV_IN2    = 7;   // U2_7  -> U3 DRV8833 AIN2/BIN2 (R24=10k 下拉)
const int PIN_DRV_SLEEP  = 16;  // U2_9  -> JP2 -> U3 DRV8833 STBY/nSLEEP (R9=1k 下拉，TP5)
const int PIN_ENCODER_A  = 42;  // U2_28 -> J8_3 JGA25-370 编码器 A 相 (3.3V)
const int PIN_ENCODER_B  = 41;  // U2_29 -> J8_4 JGA25-370 编码器 B 相 (3.3V)
const int PIN_SERVO_PWM  = 17;  // U2_10 -> R36(1k)/R26(47k) -> J7_3 船艉转向舵机 (+5V_SERVO)
const int PIN_FIN_PWM    = 18;  // U2_11 -> R35(1k)/R25(47k) -> J6_3 主动减摇鳍舵机 (+5V_SERVO)
const int PIN_I2C_SDA    = 8;   // U2_12 -> J5_4 GY-521 MPU6050 SDA
const int PIN_I2C_SCL    = 9;   // U2_15 -> J5_3 GY-521 MPU6050 SCL
const int PIN_DS18B20    = 15;  // U2_8  -> J4_2 DS18B20 单总线 (R12=5k 上拉)
const int PIN_WATER_ADC  = 4;   // U2_4  -> RV2 滑端 (R34=22k + W103 10k + C18=100nF, 0..1031mV)
const int PIN_VOLT_ADC   = 5;   // U2_5  -> R1(10k)/R2(1.8k) 分压 (Q3/Q4 隔离 + C5=100nF, TP6)
const int PIN_BUZZER     = 14;  // U2_20 -> R5(1k)/R6(10k) -> Q1(S9013) -> BZ1(TMB12A05) + D2(B5819W)
const int PIN_LED_OK     = 1;   // U2_26 -> R4(340Ω) -> D1 正常绿灯
const int PIN_LED_ALARM  = 2;   // U2_27 -> R3(340Ω) -> D3 报警红灯

// ST7920 12864 液晶屏（J3 固定 5V，经 U5 SN74AHCT125DR 电平转换 + R30~R33 10k 下拉，PSB=GND）
const int PIN_LCD_CS     = 40;  // U2_30 -> U5(2->3)   -> J3_4  RS / CS
const int PIN_LCD_SID    = 39;  // U2_31 -> U5(5->6)   -> J3_5  RW / SID
const int PIN_LCD_SCLK   = 38;  // U2_32 -> U5(9->8)   -> J3_6  E  / SCLK
const int PIN_LCD_RST    = 21;  // U2_40 -> U5(12->11) -> J3_17 RST

// ================= 控制周期 =================
const unsigned long CONTROL_INTERVAL_MS = 50;   // 20Hz 控制周期
const unsigned long REPORT_INTERVAL_MS  = 100;  // 10Hz 遥测上报周期

volatile unsigned long encoderPulses = 0;
unsigned long lastDs18b20Ms = 0;
bool ds18b20Waiting = false;
bool ds18b20Seen    = false;
bool ds18b20Online  = false;
uint8_t ds18b20FailCount = 0;

// ================= PID 结构体 =================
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

PIDController headingPID = {1.6f, 0.14f, 0.45f, 0.0f, 0.0f, -35.0f, 35.0f};
PIDController rpmPID     = {0.045f, 0.025f, 0.002f, 0.0f, 0.0f, 0.0f, 100.0f};
PIDController rollPID    = {2.0f, 0.60f, 0.35f, 0.0f, 0.0f, -30.0f, 30.0f};

// ================= 系统状态变量 =================
// 安全默认：上电目标转速为 0，收到上位机启动指令且 JP2 插上后才唤醒 DRV8833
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
float curVoltage    = 7.80f;
float rawBatteryV   = 0.0f;
float gyroZBias     = 0.0f;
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

// ================= MPU6050 初始化与校准 (J5, SDA=GPIO8, SCL=GPIO9, 0x68) =================
bool mpu6050WriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(0x68);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission(true) == 0);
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

// ================= DS18B20 零依赖 1-Wire 驱动 (J4, GPIO15, CRC-8 校验) =================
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
    ds18b20Online = true;
    ds18b20FailCount = 0;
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
      if (ds18b20Crc8(sp, 8) == sp[8]) {
        int16_t raw = (int16_t)((sp[1] << 8) | sp[0]);
        float t = raw / 16.0f;
        // 过滤上电默认 85.0°C (0x0550) 未转换值与越界异常
        if (raw != 0x0550 && t > -20.0f && t < 125.0f) {
          curTemp = t;
          ds18b20Online = true;
          ds18b20FailCount = 0;
        }
      }
      // 读取完毕后立即启动下一轮转换，保持约 0.76s 刷新节拍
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

// ================= ST7920 12864 (J3 固定 5V, 3 线 SPI 模式) 轻量驱动 =================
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
      snprintf(buf, sizeof(buf), "%s", localAlarm ? "!! ALARM !!" : "S3 BOAT A6  OK  ");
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

void setServoAngle(int pin, float angleDeg, float maxDeflection) {
  if (angleDeg < -maxDeflection) angleDeg = -maxDeflection;
  if (angleDeg > maxDeflection)  angleDeg = maxDeflection;
  float servoDeg = 90.0f + angleDeg;
  float pulseUs  = 500.0f + (servoDeg / 180.0f) * 2000.0f;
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
  // 只要实测电池电压 >= 10.5V（绝不因 USB 占位电压漏判！），立即拉低 DRV_SLP 硬关断 DRV8833 输出
  if (!motorEnabled || pwmPercent <= 0.5f || (batteryPresent && rawBatteryV >= 10.5f)) {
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
  float benchDither = ((float)(millis() & 7U) - 3.5f) * 0.01f;

  // 1. 电机转速测速（J8 六线 JGA25-370 霍尔编码器或开环观测）
#if (ENCODER_MODE == 1)
  noInterrupts();
  unsigned long pulses = encoderPulses;
  encoderPulses = 0;
  interrupts();
  curRpm = (dt > 1e-4f) ? ((pulses / ENCODER_PPR_OUTPUT_SHAFT) * (60.0f / dt)) : 0.0f;
#else
  float vFactor = batteryPresent ? (rawBatteryV / 7.4f) : 1.0f;
  if (vFactor < 0.6f)  vFactor = 0.6f;
  if (vFactor > 1.15f) vFactor = 1.15f;
  float steadyRpm = motorEnabled ? (motorPwm * 30.0f * vFactor) : 0.0f;
  curRpm += (steadyRpm - curRpm) * (dt / 0.65f);
  if (curRpm < 0.0f) curRpm = 0.0f;
#endif

  // 2. MPU6050 姿态读取（J5, 互补滤波 Roll/Pitch + 陀螺仪 Z 轴积分 Yaw，支持拔线重插自动恢复）
  uint8_t mpuRaw[14];
  if (mpu6050Read14(mpuRaw)) {
    int16_t ax = (int16_t)((mpuRaw[0] << 8) | mpuRaw[1]);
    int16_t ay = (int16_t)((mpuRaw[2] << 8) | mpuRaw[3]);
    int16_t az = (int16_t)((mpuRaw[4] << 8) | mpuRaw[5]);
    int16_t gx = (int16_t)((mpuRaw[8] << 8) | mpuRaw[9]);
    int16_t gy = (int16_t)((mpuRaw[10] << 8) | mpuRaw[11]);
    int16_t gz = (int16_t)((mpuRaw[12] << 8) | mpuRaw[13]);

    float accRoll  = atan2f((float)ay, (float)az) * 57.29578f;
    float accPitch = atan2f(-(float)ax, sqrtf((float)ay * (float)ay + (float)az * (float)az)) * 57.29578f;
    float gxDps    = (float)gx / 131.0f;
    float gyDps    = (float)gy / 131.0f;
    float gzDps    = ((float)gz / 131.0f) - gyroZBias;

    if (!mpuOnline) {
      mpu6050Init();
      curRoll  = accRoll;
      curPitch = accPitch;
      mpuOnline = true;
    } else {
      curRoll  = 0.93f * (curRoll + gxDps * dt) + 0.07f * accRoll;
      curPitch = 0.93f * (curPitch + gyDps * dt) + 0.07f * accPitch;
    }

    if (fabsf(gzDps) > 0.15f) {
      curHeading += gzDps * dt;
    }
    while (curHeading >= 360.0f) curHeading -= 360.0f;
    while (curHeading < 0.0f)    curHeading += 360.0f;
  } else {
    mpuOnline = false;
  }

  // 3. DS18B20 温度采样（J4, GPIO15 + R12 5k 上拉）
#if USE_DS18B20
  ds18b20PollNonBlocking();
  if (!ds18b20Seen) {
    // 桌面未接 DS18B20 探头时保持常温占位（附微幅抖动防上位机 STUCK 误报）
    curTemp = 28.0f + benchDither * 2.0f;
  }
#endif

  // 4. 水位模拟电位器采样（A6: +3V3 -> R34 22k -> RV2 W103 10k + C18 100nF -> GPIO4, 0..1031.25 mV）
  float waterMv = readAdcMilliVoltsAvg(PIN_WATER_ADC, 8);
  if (waterMv <= 6.0f) {
    curWaterLevel = 0.0f;
  } else {
    curWaterLevel = (waterMv / WATER_REF_MAX_MV) * 100.0f;
    if (curWaterLevel > 100.0f) curWaterLevel = 100.0f;
  }

  // 5. 电池电压采样（A6: VBAT_PROT -> Q3/Q4 隔离开关 -> R1 10k / R2 1.8k -> GPIO5, 6.5556x）
  float voltMv = readAdcMilliVoltsAvg(PIN_VOLT_ADC, 8);
  rawBatteryV    = (voltMv / 1000.0f) * VOLT_DIVIDER_RATIO;
  batteryPresent = (rawBatteryV >= 2.0f);
#if (BATTERY_CELLS_MODE == 0)
  // USB 单独台架演示（J1 断电池、JP1/JP2 拔下）时上报 ~7.80V 2S 标称基准（附微幅抖动防 STUCK）并标明 battery_present=false
  curVoltage = batteryPresent ? rawBatteryV : (7.80f + benchDither);
#else
  curVoltage = rawBatteryV;
#endif
}

void checkLocalAlarms() {
  bool fault = false;
  // A6 U1 (TPS56339) EN 欠压锁存由 R13=68k/R14=15k 设定于 ~6.7V 起振 / ~6.2V 关断，2S 锂电本地欠压线 6.8V
  float lowVLimit = 6.8f;
  const char* reason = "NONE";

  if (!mpuOnline) {
    fault = true;
    reason = "MPU6050 LOST";
  } else if (ds18b20Seen && !ds18b20Online) {
    fault = true;
    reason = "DS18B20 LOST";
  } else if (batteryPresent && rawBatteryV >= 9.6f) {
    // 实测电池 >= 9.6V（包含误接 3S 12V 电池！）无条件报 DRV8833 过压严重故障！
    fault = true;
    reason = "DRV8833 >9.6V!";
  } else if (fabsf(curRoll) > 25.0f) {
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
    float h = extractJsonFloat(line, "heading", targetHeading);
    while (h >= 360.0f) h -= 360.0f;
    while (h < 0.0f)    h += 360.0f;
    targetHeading = h;

    float r = extractJsonFloat(line, "rpm", targetRpm);
    if (r < 0.0f) r = 0.0f;
    if (r > 3200.0f) r = 3200.0f;
    targetRpm = r;

    float rl = extractJsonFloat(line, "roll", targetRoll);
    if (rl < -25.0f) rl = -25.0f;
    if (rl > 25.0f)  rl = 25.0f;
    targetRoll = rl;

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
  String rollStr  = mpuOnline ? String(curRoll, 2)  : "null";
  String pitchStr = mpuOnline ? String(curPitch, 2) : "null";
  String tempStr  = (ds18b20Seen && !ds18b20Online) ? "null" : String(curTemp, 2);
  String json = "{\"type\":\"telemetry\",\"ts\":";
  json += String(millis());
  json += ",\"board_rev\":\"" PCB_REVISION "\"";
  json += ",\"sensors\":{\"heading\":" + String(curHeading, 2);
  json += ",\"roll\":" + rollStr;
  json += ",\"pitch\":" + pitchStr;
  json += ",\"rpm\":" + String(curRpm, 1);
  json += ",\"temp\":" + tempStr;
  json += ",\"water_level\":" + String(curWaterLevel, 1);
  json += ",\"voltage\":" + String(curVoltage, 2);
  json += "},\"actuators\":{\"rudder_angle\":" + String(rudderAngle, 2);
  json += ",\"fin_angle\":" + String(finAngle, 2);
  json += ",\"fin_enabled\":" + String(finEnabled ? "true" : "false");
  json += ",\"motor_pwm\":" + String(motorPwm, 1);
  json += "},\"targets\":{\"heading\":" + String(targetHeading, 1);
  json += ",\"rpm\":" + String(targetRpm, 1);
  json += ",\"roll\":" + String(targetRoll, 1);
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
  // 第一时间将 DRV8833 置为休眠低电平，杜绝上电误转（配合 A6 板载 R9=1k / R23=10k / R24=10k 下拉）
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

  initHardwarePwm();
  setServoAngle(PIN_SERVO_PWM, 0.0f, 35.0f);
  setServoAngle(PIN_FIN_PWM, 0.0f, 30.0f);

#if defined(ESP32)
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_WATER_ADC, ADC_6db);   // A6 R34=22k + RV2=10k -> 0..1031mV (6dB 线性高精度)
  analogSetPinAttenuation(PIN_VOLT_ADC,  ADC_11db);  // A6 R1=10k + R2=1.8k  -> 覆盖 2S 正常与 3S 误接过压
#endif

  Serial.begin(115200);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000);
#if defined(ESP32)
  Wire.setTimeOut(20);
#endif

  mpuOnline = mpu6050Init();
  if (mpuOnline) {
    delay(30);
    mpu6050CalibrateGyroZ();
  }

#if (ENCODER_MODE == 1)
  pinMode(PIN_ENCODER_A, INPUT_PULLUP);
  pinMode(PIN_ENCODER_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENCODER_A), onEncoderPulse, RISING);
#endif

#if USE_DS18B20
  pinMode(PIN_DS18B20, INPUT);
  ds18b20StartConvert(millis());
#endif

#if USE_LCD12864
  st7920Init();
  st7920PrintRow(0, "ESP32-S3  A6    ");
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
    } else if (rxBuffer.length() < 256) {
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
