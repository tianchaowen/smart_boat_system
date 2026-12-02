/**
 * ============================================================================
 * 微型智能船体控制与多路故障监测平台 —— STM32F103C8T6 (蓝板) Keil5 下位机固件
 * ============================================================================
 * 适配硬件（桌面半物理实物台架）：
 *   - 主控：STM32F103C8T6 最小系统板 (72MHz, ST-Link 烧录)
 *   - 通信：USB 转 TTL 模块接 USART1 (PA9=TX, PA10=RX, 115200 8N1) 直连上位机网页
 *   - 姿态：MPU6050 (PB6=SCL, PB7=SDA，互补滤波解算 Roll/Pitch + 陀螺仪积分 Yaw；支持拔线断线检测)
 *   - 减摇鳍舵机：单个 SG90 舵机接 PA8 (TIM1_CH1 硬件 50Hz PWM，执行 Roll 横摇闭环纠偏)
 *   - 推进马达：无编码器直流电机 + TB6612FNG (PA0=PWMA, PB0=AIN1, PB1=AIN2) + 一阶转速观测闭环
 *   - 模拟量通道：PA1=电池分压检测 (自动兼容无电池/7.4V/12V)，PA2=舱底水位模拟，PA3=机舱温度模拟
 *   - 本地声光报警：PB12=报警红灯，PB13=正常绿灯（低电平触发蜂鸣器可并接），PB14=高电平蜂鸣器，PC13=心跳灯
 *   - OLED 故障屏：0.96寸 4针 I2C OLED (SSD1306 128x64, 地址 0x3C) 接独立软 I2C (PB8=SCL, PB9=SDA)
 *
 * 工程依赖说明：
 *   本文件仅依赖 Keil5 自带的 CMSIS 标准头文件 "stm32f10x.h" 与标准 C 库，
 *   无需额外添加外设驱动 .c 文件，可直接放入江协科技/正点原子标准库模板或 Keil Pack 新建工程编译！
 * ============================================================================
 */

#include "stm32f10x.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ================= 用户可调配置宏 ================= */
/* 电池档位：0 = 自动识别(无电池桌面测试自动防误报，接 7.4V 或 12V 自动匹配欠压线)
 *          2 = 固定 2S 7.4V 锂电池 (本地欠压线 6.8V)
 *          3 = 固定 3S 12V 锂电池  (本地欠压线 10.2V) */
#define BATTERY_CELLS_MODE   0

/* 单个 SG90 舵机角色：1 = 模拟主动减摇鳍 (随横摇角 Roll 反向纠偏，默认推荐)
 *                    0 = 模拟船艉方向舵 (随航向角 Yaw 转向纠偏) */
#define SERVO_ROLE_FIN       1

/* 电压分压比：(R_up + R_down) / R_down，若用 10kΩ + 2.2kΩ 则约为 5.55f */
#define VOLT_DIVIDER_RATIO   5.55f

/* 控制周期 50ms (20Hz)，遥测上报周期 100ms (10Hz) */
#define CONTROL_INTERVAL_MS  50U
#define REPORT_INTERVAL_MS   100U

/* ================= 全局时基与串口接收缓存 ================= */
static volatile uint32_t g_ms = 0;

#define RX_BUF_SIZE 256
static char rx_buf[RX_BUF_SIZE];
static volatile uint16_t rx_idx = 0;
static char cmd_line[RX_BUF_SIZE];
static volatile uint8_t cmd_ready = 0;

void SysTick_Handler(void) {
    g_ms++;
}

static void delay_ms(uint32_t ms) {
    uint32_t start = g_ms;
    while ((g_ms - start) < ms) {
        __NOP();
    }
}

static void delay_us(uint32_t us) {
    /* 72MHz 下约 9 次循环为 1us，满足软件 I2C 时序 */
    volatile uint32_t count = us * 9U;
    while (count--) {
        __NOP();
    }
}

/* ================= PID 控制器结构体 ================= */
typedef struct {
    float kp;
    float ki;
    float kd;
    float integral;
    float prev_error;
    float out_min;
    float out_max;
} PIDController;

static float pid_compute(PIDController *pid, float setpoint, float measured, float dt) {
    float error = setpoint - measured;
    float max_i, deriv, out;
    if (dt <= 0.0001f) return 0.0f;

    pid->integral += error * dt;
    max_i = (pid->out_max - pid->out_min) * 0.5f / (pid->ki > 1e-5f ? pid->ki : 1.0f);
    if (pid->integral > max_i) pid->integral = max_i;
    if (pid->integral < -max_i) pid->integral = -max_i;

    deriv = (error - pid->prev_error) / dt;
    pid->prev_error = error;

    out = pid->kp * error + pid->ki * pid->integral + pid->kd * deriv;
    if (out > pid->out_max) out = pid->out_max;
    if (out < pid->out_min) out = pid->out_min;
    return out;
}

static void pid_reset(PIDController *pid) {
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
}

static PIDController heading_pid = {1.6f, 0.14f, 0.45f, 0.0f, 0.0f, -35.0f, 35.0f};
static PIDController rpm_pid     = {0.045f, 0.025f, 0.002f, 0.0f, 0.0f, 0.0f, 100.0f};
static PIDController roll_pid    = {2.0f, 0.60f, 0.35f, 0.0f, 0.0f, -30.0f, 30.0f};

/* ================= 系统状态变量 ================= */
static float target_heading = 90.0f;
static float target_rpm     = 1400.0f;
static float target_roll    = 0.0f;
static uint8_t fin_enabled  = 1;

static float cur_heading     = 90.0f;
static float cur_roll        = 0.0f;
static float cur_pitch       = 0.0f;
static float cur_rpm         = 0.0f;
static float cur_temp        = 34.0f;
static float cur_water_level = 2.5f;
static float cur_voltage     = 12.0f;

static float rudder_angle    = 0.0f;
static float fin_angle       = 0.0f;
static float motor_pwm       = 0.0f;

static uint8_t mpu_online      = 0;
static uint8_t oled_online     = 0;
static uint8_t oled_page_phase = 0;
static float gyro_z_bias       = 0.0f;
static uint8_t remote_alarm    = 0;
static uint8_t local_alarm     = 0;
static char local_fault_msg[22]  = "NONE";
static char remote_fault_msg[22] = "NONE";

/* ================= 1. 串口 USART1 (PA9/PA10, 115200) ================= */
static void usart1_init(uint32_t baud) {
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_USART1EN | RCC_APB2ENR_AFIOEN;

    /* PA9: 复用推挽输出 50MHz (0xB), PA10: 上拉输入 (0x8) */
    GPIOA->CRH &= ~(0xFFU << 4);
    GPIOA->CRH |=  (0x8BU << 4);
    GPIOA->ODR |=  (1U << 10);

    USART1->BRR = (SystemCoreClock + (baud / 2U)) / baud;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_EnableIRQ(USART1_IRQn);
}

static void usart1_send_str(const char *s) {
    while (*s) {
        while (!(USART1->SR & USART_SR_TXE)) {}
        USART1->DR = (uint8_t)(*s++);
    }
}

void USART1_IRQHandler(void) {
    if (USART1->SR & USART_SR_RXNE) {
        char c = (char)(USART1->DR & 0xFFU);
        if (c == '\n' || c == '\r') {
            if (rx_idx > 0 && !cmd_ready) {
                rx_buf[rx_idx] = '\0';
                memcpy(cmd_line, rx_buf, rx_idx + 1U);
                cmd_ready = 1;
            }
            rx_idx = 0;
        } else if (rx_idx < (RX_BUF_SIZE - 1U)) {
            rx_buf[rx_idx++] = c;
        } else {
            rx_idx = 0;
        }
    }
}

/* ================= 2. 软件开漏 I2C (PB6=SCL, PB7=SDA) & MPU6050 ================= */
#define SCL_H()  (GPIOB->BSRR = (1U << 6))
#define SCL_L()  (GPIOB->BRR  = (1U << 6))
#define SDA_H()  (GPIOB->BSRR = (1U << 7))
#define SDA_L()  (GPIOB->BRR  = (1U << 7))
#define SDA_RD() ((GPIOB->IDR & (1U << 7)) != 0U)

static void soft_i2c_init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;
    /* PB6, PB7: 通用开漏输出 50MHz (0x7) */
    GPIOB->CRL &= ~(0xFFU << 24);
    GPIOB->CRL |=  (0x77U << 24);
    SCL_H();
    SDA_H();
}

static void i2c_start(void) {
    SDA_H(); SCL_H(); delay_us(4);
    SDA_L(); delay_us(4);
    SCL_L();
}

static void i2c_stop(void) {
    SCL_L(); SDA_L(); delay_us(4);
    SCL_H(); delay_us(4);
    SDA_H(); delay_us(4);
}

static uint8_t i2c_write_byte(uint8_t data) {
    uint8_t i, ack;
    for (i = 0; i < 8; i++) {
        if (data & 0x80U) SDA_H(); else SDA_L();
        data <<= 1;
        delay_us(3);
        SCL_H(); delay_us(4);
        SCL_L(); delay_us(2);
    }
    SDA_H(); delay_us(3);
    SCL_H(); delay_us(3);
    ack = !SDA_RD();
    SCL_L();
    return ack;
}

static uint8_t i2c_read_byte(uint8_t send_ack) {
    uint8_t i, val = 0;
    SDA_H();
    for (i = 0; i < 8; i++) {
        val <<= 1;
        SCL_H(); delay_us(4);
        if (SDA_RD()) val |= 1U;
        SCL_L(); delay_us(3);
    }
    if (send_ack) SDA_L(); else SDA_H();
    delay_us(3);
    SCL_H(); delay_us(4);
    SCL_L();
    SDA_H();
    return val;
}

static uint8_t mpu6050_write_reg(uint8_t reg, uint8_t val) {
    uint8_t ok;
    i2c_start();
    ok = i2c_write_byte(0x68U << 1) && i2c_write_byte(reg) && i2c_write_byte(val);
    i2c_stop();
    return ok;
}

static uint8_t mpu6050_read_regs(uint8_t reg, uint8_t *buf, uint8_t len) {
    uint8_t i;
    i2c_start();
    if (!i2c_write_byte(0x68U << 1) || !i2c_write_byte(reg)) {
        i2c_stop();
        return 0;
    }
    i2c_start();
    if (!i2c_write_byte((0x68U << 1) | 1U)) {
        i2c_stop();
        return 0;
    }
    for (i = 0; i < len; i++) {
        buf[i] = i2c_read_byte(i < (len - 1U));
    }
    i2c_stop();
    return 1;
}

static void mpu6050_init_and_calib(void) {
    uint8_t raw[14];
    int i, valid = 0;
    float sum_gz = 0.0f;

    soft_i2c_init();
    delay_ms(30);
    if (!mpu6050_write_reg(0x6BU, 0x00U)) {
        mpu_online = 0;
        return;
    }
    mpu6050_write_reg(0x1AU, 0x03U); /* DLPF ~44Hz 抑制马达振动高频噪声 */
    mpu6050_write_reg(0x1BU, 0x00U); /* Gyro ±250 deg/s */
    mpu6050_write_reg(0x1CU, 0x00U); /* Accel ±2g */
    delay_ms(20);

    for (i = 0; i < 80; i++) {
        if (mpu6050_read_regs(0x3BU, raw, 14)) {
            int16_t gz = (int16_t)((raw[12] << 8) | raw[13]);
            sum_gz += (float)gz / 131.0f;
            valid++;
        }
        delay_ms(4);
    }
    if (valid > 20) {
        gyro_z_bias = sum_gz / (float)valid;
        mpu_online = 1;
    }
}

/* ================= 3. PWM 执行器 (PA8=SG90 舵机, PA0/PB0/PB1=TB6612 马达) ================= */
static void actuators_init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN | RCC_APB2ENR_TIM1EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;

    /* PA8 (TIM1_CH1): 50Hz 舵机硬件 PWM */
    GPIOA->CRH &= ~(0xFU << 0);
    GPIOA->CRH |=  (0xBU << 0);
    TIM1->PSC   = (uint16_t)((SystemCoreClock / 1000000U) - 1U); /* 1us 计数精度 */
    TIM1->ARR   = 20000U - 1U;                                   /* 20ms = 50Hz */
    TIM1->CCR1  = 1500U;                                         /* 中位 1.5ms */
    TIM1->CCMR1 = (6U << 4) | (1U << 3);
    TIM1->CCER  = TIM_CCER_CC1E;
    TIM1->BDTR  = TIM_BDTR_MOE;                                  /* 高级定时器主输出使能 */
    TIM1->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;

    /* PA0 (TIM2_CH1): 1kHz TB6612 PWMA 电机调速 */
    GPIOA->CRL &= ~(0xFU << 0);
    GPIOA->CRL |=  (0xBU << 0);
    TIM2->PSC   = (uint16_t)((SystemCoreClock / 1000000U) - 1U);
    TIM2->ARR   = 1000U - 1U;
    TIM2->CCR1  = 0U;
    TIM2->CCMR1 = (6U << 4) | (1U << 3);
    TIM2->CCER  = TIM_CCER_CC1E;
    TIM2->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;

    /* PB0 (AIN1), PB1 (AIN2): 推挽输出 */
    GPIOB->CRL &= ~(0xFFU << 0);
    GPIOB->CRL |=  (0x33U << 0);
    GPIOB->BRR  = (1U << 0) | (1U << 1);

    /* PB12 (报警红灯), PB13 (正常绿灯), PB14 (蜂鸣器): 推挽输出 */
    GPIOB->CRH &= ~(0xFFFU << 16);
    GPIOB->CRH |=  (0x333U << 16);
    GPIOB->BRR  = (1U << 12) | (1U << 14);
    GPIOB->BSRR = (1U << 13);

    /* PC13 板载指示灯: 推挽输出 */
    GPIOC->CRH &= ~(0xFU << 20);
    GPIOC->CRH |=  (0x3U << 20);
}

static void set_sg90_angle(float deg, float max_deg) {
    float clamped = deg;
    uint16_t pulse_us;
    if (clamped < -max_deg) clamped = -max_deg;
    if (clamped > max_deg)  clamped = max_deg;
    pulse_us = (uint16_t)(1500.0f + (clamped / 90.0f) * 1000.0f);
    TIM1->CCR1 = pulse_us;
}

static void set_motor_pwm(float pwm_pct) {
    if (pwm_pct <= 0.5f) {
        GPIOB->BRR = (1U << 0) | (1U << 1);
        TIM2->CCR1 = 0U;
    } else {
        if (pwm_pct > 100.0f) pwm_pct = 100.0f;
        GPIOB->BSRR = (1U << 0); /* AIN1 = HIGH */
        GPIOB->BRR  = (1U << 1); /* AIN2 = LOW  */
        TIM2->CCR1  = (uint16_t)(pwm_pct * 10.0f);
    }
}

/* ================= 4. ADC1 多通道采样 (PA1=电压, PA2=水位, PA3=温度) ================= */
static void adc1_init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_ADC1EN;
    RCC->CFGR    |= (2U << 14); /* ADCPRE = PCLK2 / 6 = 12MHz */

    /* PA1, PA2, PA3: 模拟输入 (0x0) */
    GPIOA->CRL &= ~(0xFFFU << 4);

    ADC1->CR2 = ADC_CR2_ADON;
    delay_ms(2);
    ADC1->CR2 |= ADC_CR2_RSTCAL;
    while (ADC1->CR2 & ADC_CR2_RSTCAL) {}
    ADC1->CR2 |= ADC_CR2_CAL;
    while (ADC1->CR2 & ADC_CR2_CAL) {}
}

static float adc1_read_avg(uint8_t ch) {
    uint32_t sum = 0;
    uint8_t i;
    ADC1->SMPR2 = (5U << (ch * 3U)); /* 55.5 周期采样时间，稳定高阻分压信号 */
    ADC1->SQR3  = ch;
    for (i = 0; i < 8U; i++) {
        ADC1->CR2 |= ADC_CR2_ADON;
        while (!(ADC1->SR & ADC_SR_EOC)) {}
        sum += (ADC1->DR & 0x0FFFU);
    }
    return (float)sum / 8.0f;
}

/* ================= 5. 传感器采样、无编码器转速估计与本地报警 ================= */
static float normalize_angle_error(float target, float current) {
    float diff = fmodf(target - current, 360.0f);
    if (diff > 180.0f)  diff -= 360.0f;
    if (diff < -180.0f) diff += 360.0f;
    return diff;
}

static void read_sensors(float dt) {
    uint8_t raw[14];
    float raw_v_adc, raw_w_adc, raw_t_adc, measured_v, v_factor, steady_rpm, dither;

    /* 1. 读取 MPU6050（若中途断线可实时检出，重插后自动恢复） */
    if (mpu6050_read_regs(0x3BU, raw, 14)) {
        int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
        int16_t ay = (int16_t)((raw[2] << 8) | raw[3]);
        int16_t az = (int16_t)((raw[4] << 8) | raw[5]);
        int16_t gx = (int16_t)((raw[8] << 8) | raw[9]);
        int16_t gy = (int16_t)((raw[10] << 8) | raw[11]);
        int16_t gz = (int16_t)((raw[12] << 8) | raw[13]);

        float acc_roll  = atan2f((float)ay, (float)az) * 57.29578f;
        float acc_pitch = atan2f(-(float)ax, sqrtf((float)ay * (float)ay + (float)az * (float)az)) * 57.29578f;
        float gx_dps    = (float)gx / 131.0f;
        float gy_dps    = (float)gy / 131.0f;
        float gz_dps    = ((float)gz / 131.0f) - gyro_z_bias;

        if (!mpu_online) {
            mpu6050_write_reg(0x6BU, 0x00U);
            cur_roll  = acc_roll;
            cur_pitch = acc_pitch;
            mpu_online = 1;
        } else {
            /* 一阶互补滤波：兼顾静态倾角精度与抗马达振动平顺性 */
            cur_roll  = 0.93f * (cur_roll + gx_dps * dt) + 0.07f * acc_roll;
            cur_pitch = 0.93f * (cur_pitch + gy_dps * dt) + 0.07f * acc_pitch;
        }

        if (fabsf(gz_dps) > 0.12f) {
            cur_heading += gz_dps * dt;
        } else {
            cur_heading += gz_dps * dt * 0.25f;
        }
        while (cur_heading >= 360.0f) cur_heading -= 360.0f;
        while (cur_heading < 0.0f)    cur_heading += 360.0f;
    } else {
        mpu_online = 0;
    }

    /* 2. 读取模拟通道 (PA1=电压, PA2=水位, PA3=温度) */
    raw_v_adc = adc1_read_avg(1U);
    raw_w_adc = adc1_read_avg(2U);
    raw_t_adc = adc1_read_avg(3U);

    dither = ((float)(g_ms & 7U) - 3.5f) * 0.015f;
    measured_v = (raw_v_adc / 4095.0f) * 3.3f * VOLT_DIVIDER_RATIO;

#if (BATTERY_CELLS_MODE == 0)
    /* 未接分压电池（PA1 接地 < 2.0V）时输出桌面基准电压 12.0V 避免误报警 */
    cur_voltage = (measured_v < 2.0f) ? (12.0f + dither) : measured_v;
#else
    cur_voltage = measured_v;
#endif

    cur_water_level = (raw_w_adc / 4095.0f) * 100.0f;
    /* PA3 接地(<50)时默认显示常温 ~32°C + 微幅热噪声；接电位器/NTC 时随电压 0~100°C 连续变化 */
    cur_temp = (raw_t_adc < 50.0f) ? (32.0f + dither * 2.0f) : ((raw_t_adc / 4095.0f) * 100.0f);

    /* 3. 无编码器马达转速一阶动力学观测器 */
    v_factor = (cur_voltage > 9.5f) ? (cur_voltage / 12.0f) : (cur_voltage / 7.4f);
    if (v_factor < 0.6f) v_factor = 0.6f;
    if (v_factor > 1.15f) v_factor = 1.15f;
    steady_rpm = motor_pwm * 30.0f * v_factor;
    cur_rpm += (steady_rpm - cur_rpm) * (dt / 0.65f) + dither * 18.0f;
    if (cur_rpm < 0.0f) cur_rpm = 0.0f;
}

/* ================= 5.5. 0.96寸 I2C OLED (SSD1306 128x64, PB8=SCL, PB9=SDA) ================= */
#define OLED_SCL_H()  (GPIOB->BSRR = (1U << 8))
#define OLED_SCL_L()  (GPIOB->BRR  = (1U << 8))
#define OLED_SDA_H()  (GPIOB->BSRR = (1U << 9))
#define OLED_SDA_L()  (GPIOB->BRR  = (1U << 9))
#define OLED_SDA_RD() ((GPIOB->IDR & (1U << 9)) != 0U)

/* 5x7 精简 ASCII 字库 (0x20 ' ' ~ 0x5F '_')，小写字母自动映射为大写，仅占 320 字节 Flash */
static const uint8_t OLED_FONT5X7[64][5] = {
    {0x00,0x00,0x00,0x00,0x00}, /* ' ' */ {0x00,0x00,0x5F,0x00,0x00}, /* '!' */
    {0x00,0x07,0x00,0x07,0x00}, /* '"' */ {0x14,0x7F,0x14,0x7F,0x14}, /* '#' */
    {0x24,0x2A,0x7F,0x2A,0x12}, /* '$' */ {0x23,0x13,0x08,0x64,0x62}, /* '%' */
    {0x36,0x49,0x55,0x22,0x50}, /* '&' */ {0x00,0x05,0x03,0x00,0x00}, /* ''' */
    {0x00,0x1C,0x22,0x41,0x00}, /* '(' */ {0x00,0x41,0x22,0x1C,0x00}, /* ')' */
    {0x14,0x08,0x3E,0x08,0x14}, /* '*' */ {0x08,0x08,0x3E,0x08,0x08}, /* '+' */
    {0x00,0x50,0x30,0x00,0x00}, /* ',' */ {0x08,0x08,0x08,0x08,0x08}, /* '-' */
    {0x00,0x60,0x60,0x00,0x00}, /* '.' */ {0x20,0x10,0x08,0x04,0x02}, /* '/' */
    {0x3E,0x51,0x49,0x45,0x3E}, /* '0' */ {0x00,0x42,0x7F,0x40,0x00}, /* '1' */
    {0x42,0x61,0x51,0x49,0x46}, /* '2' */ {0x21,0x41,0x45,0x4B,0x31}, /* '3' */
    {0x18,0x14,0x12,0x7F,0x10}, /* '4' */ {0x27,0x45,0x45,0x45,0x39}, /* '5' */
    {0x3C,0x4A,0x49,0x49,0x30}, /* '6' */ {0x01,0x71,0x09,0x05,0x03}, /* '7' */
    {0x36,0x49,0x49,0x49,0x36}, /* '8' */ {0x06,0x49,0x49,0x29,0x1E}, /* '9' */
    {0x00,0x36,0x36,0x00,0x00}, /* ':' */ {0x00,0x56,0x36,0x00,0x00}, /* ';' */
    {0x08,0x14,0x22,0x41,0x00}, /* '<' */ {0x14,0x14,0x14,0x14,0x14}, /* '=' */
    {0x00,0x41,0x22,0x14,0x08}, /* '>' */ {0x02,0x01,0x51,0x09,0x06}, /* '?' */
    {0x32,0x49,0x79,0x41,0x3E}, /* '@' */ {0x7E,0x11,0x11,0x11,0x7E}, /* 'A' */
    {0x7F,0x49,0x49,0x49,0x36}, /* 'B' */ {0x3E,0x41,0x41,0x41,0x22}, /* 'C' */
    {0x7F,0x41,0x41,0x22,0x1C}, /* 'D' */ {0x7F,0x49,0x49,0x49,0x41}, /* 'E' */
    {0x7F,0x09,0x09,0x09,0x01}, /* 'F' */ {0x3E,0x41,0x49,0x49,0x7A}, /* 'G' */
    {0x7F,0x08,0x08,0x08,0x7F}, /* 'H' */ {0x00,0x41,0x7F,0x41,0x00}, /* 'I' */
    {0x20,0x40,0x41,0x3F,0x01}, /* 'J' */ {0x7F,0x08,0x14,0x22,0x41}, /* 'K' */
    {0x7F,0x40,0x40,0x40,0x40}, /* 'L' */ {0x7F,0x02,0x0C,0x02,0x7F}, /* 'M' */
    {0x7F,0x04,0x08,0x10,0x7F}, /* 'N' */ {0x3E,0x41,0x41,0x41,0x3E}, /* 'O' */
    {0x7F,0x09,0x09,0x09,0x06}, /* 'P' */ {0x3E,0x41,0x51,0x21,0x5E}, /* 'Q' */
    {0x7F,0x09,0x19,0x29,0x46}, /* 'R' */ {0x46,0x49,0x49,0x49,0x31}, /* 'S' */
    {0x01,0x01,0x7F,0x01,0x01}, /* 'T' */ {0x3F,0x40,0x40,0x40,0x3F}, /* 'U' */
    {0x1F,0x20,0x40,0x20,0x1F}, /* 'V' */ {0x3F,0x40,0x38,0x40,0x3F}, /* 'W' */
    {0x63,0x14,0x08,0x14,0x63}, /* 'X' */ {0x07,0x08,0x70,0x08,0x07}, /* 'Y' */
    {0x61,0x51,0x49,0x45,0x43}, /* 'Z' */ {0x00,0x7F,0x41,0x41,0x00}, /* '[' */
    {0x02,0x04,0x08,0x10,0x20}, /* '\' */ {0x00,0x41,0x41,0x7F,0x00}, /* ']' */
    {0x04,0x02,0x01,0x02,0x04}, /* '^' */ {0x40,0x40,0x40,0x40,0x40}  /* '_' */
};

static void oled_i2c_delay(void) {
    volatile uint32_t n = 12U;
    while (n--) { __NOP(); }
}

static void oled_i2c_start(void) {
    OLED_SDA_H(); OLED_SCL_H(); oled_i2c_delay();
    OLED_SDA_L(); oled_i2c_delay();
    OLED_SCL_L();
}

static void oled_i2c_stop(void) {
    OLED_SCL_L(); OLED_SDA_L(); oled_i2c_delay();
    OLED_SCL_H(); oled_i2c_delay();
    OLED_SDA_H(); oled_i2c_delay();
}

static uint8_t oled_i2c_write(uint8_t data) {
    uint8_t i, ack;
    for (i = 0; i < 8U; i++) {
        if (data & 0x80U) OLED_SDA_H(); else OLED_SDA_L();
        data <<= 1;
        oled_i2c_delay();
        OLED_SCL_H(); oled_i2c_delay();
        OLED_SCL_L();
    }
    OLED_SDA_H(); oled_i2c_delay();
    OLED_SCL_H(); oled_i2c_delay();
    ack = !OLED_SDA_RD();
    OLED_SCL_L();
    return ack;
}

static uint8_t oled_write_cmd(uint8_t cmd) {
    uint8_t ok;
    oled_i2c_start();
    ok = oled_i2c_write(0x78U) && oled_i2c_write(0x00U) && oled_i2c_write(cmd);
    oled_i2c_stop();
    return ok;
}

static void oled_draw_line(uint8_t page, const char *text) {
    uint8_t col_char, k;
    uint8_t ended = 0;
    if (!oled_online || page > 7U) return;

    oled_write_cmd((uint8_t)(0xB0U | page));
    oled_write_cmd(0x00U);
    oled_write_cmd(0x10U);

    oled_i2c_start();
    if (!oled_i2c_write(0x78U) || !oled_i2c_write(0x40U)) {
        oled_i2c_stop();
        return;
    }
    for (col_char = 0; col_char < 21U; col_char++) {
        char c = ' ';
        uint8_t idx = 0;
        if (!ended) {
            c = text[col_char];
            if (c == '\0') {
                ended = 1;
                c = ' ';
            }
        }
        if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
        if (c >= 0x20 && c <= 0x5F) idx = (uint8_t)(c - 0x20);
        for (k = 0; k < 5U; k++) {
            oled_i2c_write(OLED_FONT5X7[idx][k]);
        }
        oled_i2c_write(0x00U); /* 字符间距 1px */
    }
    oled_i2c_write(0x00U);
    oled_i2c_write(0x00U);
    oled_i2c_stop();
}

static void oled_init(void) {
    static const uint8_t init_seq[] = {
        0xAEU, 0xD5U, 0x80U, 0xA8U, 0x3FU, 0xD3U, 0x00U, 0x40U,
        0x8DU, 0x14U, 0x20U, 0x02U, 0xA1U, 0xC8U, 0xDAU, 0x12U,
        0x81U, 0xCFU, 0xD9U, 0xF1U, 0xDBU, 0x40U, 0xA4U, 0xA6U, 0xAFU
    };
    uint8_t i;

    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;
    /* PB8 (SCL), PB9 (SDA): 通用开漏输出 50MHz (0x7) */
    GPIOB->CRH &= ~0xFFU;
    GPIOB->CRH |=  0x77U;
    OLED_SCL_H();
    OLED_SDA_H();
    delay_ms(20);

    if (!oled_write_cmd(0xAEU)) {
        oled_online = 0;
        return;
    }
    for (i = 0; i < (uint8_t)sizeof(init_seq); i++) {
        oled_write_cmd(init_seq[i]);
    }
    oled_online = 1;
    for (i = 0; i < 8U; i++) {
        oled_draw_line(i, "");
    }
    oled_draw_line(0, "SMART BOAT   [BOOT]");
    oled_draw_line(1, "OLED PB8/PB9 READY");
}

static void oled_refresh_step(void) {
    char line[24];
    const char *fault_txt;
    if (!oled_online) return;

    fault_txt = (strcmp(local_fault_msg, "NONE") != 0) ? local_fault_msg : remote_fault_msg;

    switch (oled_page_phase) {
        case 0U:
            snprintf(line, sizeof(line), "%s", local_alarm ? "!! ALARM ACTIVE !!" : "SMART BOAT   [OK]");
            oled_draw_line(0, line);
            snprintf(line, sizeof(line), "FLT:%-17.17s", local_alarm ? fault_txt : "NONE");
            oled_draw_line(1, line);
            break;
        case 1U:
            oled_draw_line(2, "---------------------");
            if (mpu_online) {
                snprintf(line, sizeof(line), "R:%+5.1f  P:%+5.1f", cur_roll, cur_pitch);
            } else {
                snprintf(line, sizeof(line), "MPU6050: DISCONNECT!");
            }
            oled_draw_line(3, line);
            break;
        case 2U:
            snprintf(line, sizeof(line), "HDG:%5.1f FIN:%+5.1f", cur_heading, fin_angle);
            oled_draw_line(4, line);
            snprintf(line, sizeof(line), "RPM:%4.0f  PWM:%3.0f%%", cur_rpm, motor_pwm);
            oled_draw_line(5, line);
            break;
        default:
            snprintf(line, sizeof(line), "TMP:%4.1fC WAT:%3.0f%%", cur_temp, cur_water_level);
            oled_draw_line(6, line);
            snprintf(line, sizeof(line), "VOL:%4.1fV %s", cur_voltage, fin_enabled ? "FIN:ON" : "FIN:OFF");
            oled_draw_line(7, line);
            break;
    }
    oled_page_phase = (uint8_t)((oled_page_phase + 1U) & 3U);
}

static void check_local_alarms(void) {
    uint8_t fault = 0;
    float low_v_limit = 10.2f;
    const char *reason = "NONE";

#if (BATTERY_CELLS_MODE == 2)
    low_v_limit = 6.8f;
#elif (BATTERY_CELLS_MODE == 0)
    if (cur_voltage >= 2.0f && cur_voltage < 9.5f) {
        low_v_limit = 6.8f; /* 自动识别为 2S 7.4V 锂电池 */
    }
#endif

    if (!mpu_online) {
        fault = 1;
        reason = "MPU6050 LOST";
    } else if (fabsf(cur_roll) > 25.0f) {
        fault = 1;
        reason = "ROLL OVER >25";
    } else if (cur_water_level > 50.0f) {
        fault = 1;
        reason = "BILGE WATER HI";
    } else if (cur_temp > 75.0f) {
        fault = 1;
        reason = "TEMP HIGH >75C";
    } else if (cur_voltage < low_v_limit) {
        fault = 1;
        reason = "LOW VOLTAGE";
    }
    snprintf(local_fault_msg, sizeof(local_fault_msg), "%s", reason);

    local_alarm = (fault || remote_alarm) ? 1U : 0U;
    if (local_alarm) {
        GPIOB->BSRR = (1U << 12) | (1U << 14); /* 红灯亮 + 高电平蜂鸣器响 */
        GPIOB->BRR  = (1U << 13);              /* 绿灯灭（低电平蜂鸣器并接 PB13 时同步响） */
    } else {
        GPIOB->BRR  = (1U << 12) | (1U << 14);
        GPIOB->BSRR = (1U << 13);
    }

    /* PC13 板载 LED 心跳（正常慢闪，报警快闪） */
    if ((g_ms / (local_alarm ? 100U : 500U)) & 1U) {
        GPIOC->BSRR = (1U << 13);
    } else {
        GPIOC->BRR  = (1U << 13);
    }
}

/* ================= 6. 上位机 JSON 指令解析与遥测帧上报 ================= */
static float json_get_float(const char *json, const char *key, float fallback) {
    char pat[32];
    const char *p;
    snprintf(pat, sizeof(pat), "\"%s\":", key);
    p = strstr(json, pat);
    if (!p) return fallback;
    p += strlen(pat);
    return (float)strtod(p, NULL);
}

static void json_get_str(const char *json, const char *key, char *out, uint16_t out_len) {
    char pat[32];
    const char *p;
    uint16_t i = 0;
    snprintf(pat, sizeof(pat), "\"%s\":\"", key);
    p = strstr(json, pat);
    if (!p || out_len == 0U) return;
    p += strlen(pat);
    while (*p && *p != '\"' && i < (out_len - 1U)) {
        out[i++] = *p++;
    }
    out[i] = '\0';
}

static void handle_command(const char *line) {
    if (strstr(line, "\"set_targets\"")) {
        target_heading = fmodf(json_get_float(line, "heading", target_heading) + 360.0f, 360.0f);
        target_rpm     = json_get_float(line, "rpm", target_rpm);
        target_roll    = json_get_float(line, "roll", target_roll);
        if (strstr(line, "\"fin_enabled\":false")) {
            fin_enabled = 0;
            pid_reset(&roll_pid);
        } else if (strstr(line, "\"fin_enabled\":true")) {
            fin_enabled = 1;
        }
    } else if (strstr(line, "\"set_pid\"")) {
        PIDController *pid = &rpm_pid;
        if (strstr(line, "\"heading\""))   pid = &heading_pid;
        else if (strstr(line, "\"roll\"")) pid = &roll_pid;
        pid->kp = json_get_float(line, "kp", pid->kp);
        pid->ki = json_get_float(line, "ki", pid->ki);
        pid->kd = json_get_float(line, "kd", pid->kd);
    } else if (strstr(line, "\"set_alarm\"")) {
        remote_alarm = (strstr(line, "true") != NULL) ? 1U : 0U;
        if (remote_alarm) {
            snprintf(remote_fault_msg, sizeof(remote_fault_msg), "REMOTE ALARM");
            json_get_str(line, "msg", remote_fault_msg, (uint16_t)sizeof(remote_fault_msg));
        } else {
            snprintf(remote_fault_msg, sizeof(remote_fault_msg), "NONE");
        }
        oled_page_phase = 0U; /* 下次刷新优先更新顶部故障栏 */
    }
}

static void send_telemetry(void) {
    char out[384];
    char roll_str[16], pitch_str[16];

    if (mpu_online) {
        snprintf(roll_str, sizeof(roll_str), "%.2f", cur_roll);
        snprintf(pitch_str, sizeof(pitch_str), "%.2f", cur_pitch);
    } else {
        /* MPU6050 拔线断连时发送 null，触发上位机 DISCONNECT 断线报警 */
        strcpy(roll_str, "null");
        strcpy(pitch_str, "null");
    }

    snprintf(
        out, sizeof(out),
        "{\"type\":\"telemetry\",\"ts\":%lu,"
        "\"sensors\":{\"heading\":%.2f,\"roll\":%s,\"pitch\":%s,\"rpm\":%.1f,"
        "\"temp\":%.2f,\"water_level\":%.1f,\"voltage\":%.2f},"
        "\"actuators\":{\"rudder_angle\":%.2f,\"fin_angle\":%.2f,\"fin_enabled\":%s,\"motor_pwm\":%.1f},"
        "\"targets\":{\"heading\":%.1f,\"rpm\":%.1f,\"roll\":%.1f},"
        "\"alarm_active\":%s}\n",
        (unsigned long)g_ms,
        cur_heading, roll_str, pitch_str, cur_rpm,
        cur_temp, cur_water_level, cur_voltage,
        rudder_angle, fin_angle, fin_enabled ? "true" : "false", motor_pwm,
        target_heading, target_rpm, target_roll,
        local_alarm ? "true" : "false"
    );
    usart1_send_str(out);
}

/* ================= 7. 主程序入口 ================= */
int main(void) {
    uint32_t last_ctrl_ms = 0;
    uint32_t last_rep_ms  = 0;

    SystemCoreClockUpdate();
    SysTick_Config(SystemCoreClock / 1000U);

    usart1_init(115200U);
    actuators_init();
    adc1_init();
    oled_init();
    mpu6050_init_and_calib();

    last_ctrl_ms = g_ms;
    last_rep_ms  = g_ms;

    while (1) {
        uint32_t now = g_ms;

        if (cmd_ready) {
            char local_copy[RX_BUF_SIZE];
            __disable_irq();
            memcpy(local_copy, cmd_line, sizeof(local_copy));
            cmd_ready = 0;
            __enable_irq();
            handle_command(local_copy);
        }

        if ((now - last_ctrl_ms) >= CONTROL_INTERVAL_MS) {
            float dt = (float)(now - last_ctrl_ms) / 1000.0f;
            float h_err;
            last_ctrl_ms = now;

            read_sensors(dt);

            h_err        = normalize_angle_error(target_heading, cur_heading);
            rudder_angle = pid_compute(&heading_pid, cur_heading + h_err, cur_heading, dt);
            motor_pwm    = pid_compute(&rpm_pid, target_rpm, cur_rpm, dt);
            fin_angle    = (fin_enabled && mpu_online) ? pid_compute(&roll_pid, target_roll, cur_roll, dt) : 0.0f;

#if SERVO_ROLE_FIN
            set_sg90_angle(fin_angle, 30.0f);
#else
            set_sg90_angle(rudder_angle, 35.0f);
#endif
            set_motor_pwm(motor_pwm);
            check_local_alarms();
        }

        if ((now - last_rep_ms) >= REPORT_INTERVAL_MS) {
            last_rep_ms = now;
            send_telemetry();
            oled_refresh_step();
        }
    }
}
