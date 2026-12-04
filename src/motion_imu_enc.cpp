#include <Arduino.h>
#include <Wire.h>
#include <algorithm>
#include <cstdlib>
#include "config_hw.h"

namespace motion_imu_enc {

static volatile int32_t s_enc_left_total  = 0;
static volatile int32_t s_enc_right_total = 0;
static int32_t s_last_left_read  = 0;
static int32_t s_last_right_read = 0;
static bool s_imu_ok = false;

static void IRAM_ATTR isr_enc_left() {
    s_enc_left_total++;
}

static void IRAM_ATTR isr_enc_right() {
    s_enc_right_total++;
}

static bool write_mpu_reg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(hw::MPU6050_ADDR);
    Wire.write(reg);
    Wire.write(val);
    return (Wire.endTransmission(true) == 0);
}

static void apply_single_motor(
    uint8_t pwm_pin,
    uint8_t in1_pin,
    uint8_t in2_pin,
    int16_t cmd
) {
    cmd = static_cast<int16_t>(std::clamp<int32_t>(cmd, -255, 255));
    uint8_t duty = static_cast<uint8_t>(std::abs(cmd));

    if (cmd > 0) {
        digitalWrite(in1_pin, HIGH);
        digitalWrite(in2_pin, LOW);
    } else if (cmd < 0) {
        digitalWrite(in1_pin, LOW);
        digitalWrite(in2_pin, HIGH);
    } else {
        // Freno corto (short brake en TB6612FNG: IN1=HIGH, IN2=HIGH)
        digitalWrite(in1_pin, HIGH);
        digitalWrite(in2_pin, HIGH);
        duty = 0;
    }
    ledcWrite(pwm_pin, duty);
}

void begin() {
    // 1. Encoders Hall (16 PPR por rueda)
    pinMode(hw::PIN_ENC_LEFT, INPUT_PULLUP);
    pinMode(hw::PIN_ENC_RIGHT, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(hw::PIN_ENC_LEFT), isr_enc_left, RISING);
    attachInterrupt(digitalPinToInterrupt(hw::PIN_ENC_RIGHT), isr_enc_right, RISING);

    // 2. Driver TB6612FNG + LEDC PWM (20 kHz)
    pinMode(hw::PIN_MOT_AIN1, OUTPUT);
    pinMode(hw::PIN_MOT_AIN2, OUTPUT);
    pinMode(hw::PIN_MOT_BIN1, OUTPUT);
    pinMode(hw::PIN_MOT_BIN2, OUTPUT);

    if (hw::PIN_MOT_STBY >= 0) {
        pinMode(static_cast<uint8_t>(hw::PIN_MOT_STBY), OUTPUT);
        digitalWrite(static_cast<uint8_t>(hw::PIN_MOT_STBY), HIGH);
    }

    // API LEDC de Arduino-ESP32 v3.x: se asocia directamente al pin GPIO
    ledcAttach(hw::PIN_MOT_PWMA, hw::PWM_FREQ_HZ, hw::PWM_RES_BITS);
    ledcAttach(hw::PIN_MOT_PWMB, hw::PWM_FREQ_HZ, hw::PWM_RES_BITS);

    apply_single_motor(hw::PIN_MOT_PWMA, hw::PIN_MOT_AIN1, hw::PIN_MOT_AIN2, 0);
    apply_single_motor(hw::PIN_MOT_PWMB, hw::PIN_MOT_BIN1, hw::PIN_MOT_BIN2, 0);

    // 3. IMU MPU6050
    Wire.begin(hw::PIN_I2C_SDA, hw::PIN_I2C_SCL, hw::I2C_FREQ_HZ);
    s_imu_ok = write_mpu_reg(0x6B, 0x01); // Salir de sleep y usar PLL eje X como reloj
    if (s_imu_ok) {
        write_mpu_reg(0x1A, 0x03); // DLPF ~44 Hz para reducir ruido de vibración de motores N20
        write_mpu_reg(0x1B, 0x08); // Gyro ±500 dps
        write_mpu_reg(0x1C, 0x08); // Accel ±4g
    }
}

void set_motors_pwm(int16_t pwm_left, int16_t pwm_right) {
    apply_single_motor(hw::PIN_MOT_PWMA, hw::PIN_MOT_AIN1, hw::PIN_MOT_AIN2, pwm_left);
    apply_single_motor(hw::PIN_MOT_PWMB, hw::PIN_MOT_BIN1, hw::PIN_MOT_BIN2, pwm_right);
}

void stop_motors() {
    set_motors_pwm(0, 0);
}

void read_encoder_deltas(int16_t &delta_left, int16_t &delta_right) {
    noInterrupts();
    int32_t cur_l = s_enc_left_total;
    int32_t cur_r = s_enc_right_total;
    interrupts();

    delta_left  = static_cast<int16_t>(std::clamp<int32_t>(cur_l - s_last_left_read, -32767, 32767));
    delta_right = static_cast<int16_t>(std::clamp<int32_t>(cur_r - s_last_right_read, -32767, 32767));

    s_last_left_read  = cur_l;
    s_last_right_read = cur_r;
}

void read_imu_raw(int16_t &accel_x, int16_t &accel_y, int16_t &gyro_z) {
    accel_x = 0;
    accel_y = 0;
    gyro_z  = 0;
    if (!s_imu_ok) return;

    // Lectura en ráfaga de 14 bytes desde ACCEL_XOUT_H (0x3B) hasta GYRO_ZOUT_L (0x48)
    Wire.beginTransmission(hw::MPU6050_ADDR);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0) return;

    uint8_t n = Wire.requestFrom(static_cast<uint8_t>(hw::MPU6050_ADDR), static_cast<uint8_t>(14), static_cast<uint8_t>(true));
    if (n < 14) return;

    uint8_t buf[14];
    for (uint8_t i = 0; i < 14; ++i) {
        buf[i] = Wire.read();
    }

    accel_x = static_cast<int16_t>((buf[0] << 8) | buf[1]);
    accel_y = static_cast<int16_t>((buf[2] << 8) | buf[3]);
    // buf[4..5] = accel_z, buf[6..7] = temp, buf[8..11] = gyro_x/y
    gyro_z  = static_cast<int16_t>((buf[12] << 8) | buf[13]);
}

} // namespace motion_imu_enc