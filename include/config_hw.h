#pragma once
#include <cstdint>

namespace hw {

// ============================================================================
// 1. MULTIPLEXOR ANALÓGICO CD74HC4067 (16 canales: 0..7 Front, 8..15 Rear)
// ============================================================================
// Usar siempre ADC1 (GPIO 1..10) para evitar conflictos con radio/ruido ADC2
constexpr uint8_t PIN_MUX_SIG = 2;    // ADC1_CH0 (AJUSTAR SEGÚN KICAD)
constexpr uint8_t PIN_MUX_S0  = 39;    // AJUSTAR SEGÚN KICAD
constexpr uint8_t PIN_MUX_S1  = 40;    // AJUSTAR SEGÚN KICAD
constexpr uint8_t PIN_MUX_S2  = 41;    // AJUSTAR SEGÚN KICAD
constexpr uint8_t PIN_MUX_S3  = 42;    // AJUSTAR SEGÚN KICAD
constexpr int8_t  PIN_MUX_EN  = -1;   // -1 si EN está cableado fijo a GND en PCB

// Mapeo de canales dentro del CD74HC4067
constexpr uint8_t MUX_CH_FRONT_BASE = 0; // Canales 0..7  -> QTR-8A Delantero
constexpr uint8_t MUX_CH_REAR_BASE  = 8; // Canales 8..15 -> QTR-8A Trasero (-35 mm)

// ============================================================================
// 2. IMU MPU6050 (Bus I2C a 400 kHz)
// ============================================================================
constexpr uint8_t  PIN_I2C_SDA   = 5;        // AJUSTAR SEGÚN KICAD
constexpr uint8_t  PIN_I2C_SCL   = 4;        // AJUSTAR SEGÚN KICAD
constexpr uint32_t I2C_FREQ_HZ   = 400000;
constexpr uint8_t  MPU6050_ADDR  = 0x68;     // 0x69 si AD0 está en HIGH

// ============================================================================
// 3. ENCODERS HALL KY-003 / A3141 (16 PPR en rueda de 35 mm -> ~6.87 mm/pulso)
// ============================================================================
constexpr uint8_t PIN_ENC_LEFT   = 15;       // Interrupción por flanco (AJUSTAR SEGÚN KICAD)
constexpr uint8_t PIN_ENC_RIGHT  = 16;       // Interrupción por flanco (AJUSTAR SEGÚN KICAD)

// ============================================================================
// 4. DRIVER DE MOTORES TB6612FNG (Motores N20 600 RPM 12V)
// ============================================================================
constexpr uint8_t PIN_MOT_PWMA   = 14;       // Canal PWM Motor Izquierdo (AJUSTAR SEGÚN KICAD)
constexpr uint8_t PIN_MOT_AIN1   = 12;       // AJUSTAR SEGÚN KICAD
constexpr uint8_t PIN_MOT_AIN2   = 13;       // AJUSTAR SEGÚN KICAD

constexpr uint8_t PIN_MOT_PWMB   = 8;        // Canal PWM Motor Derecho (AJUSTAR SEGÚN KICAD)
constexpr uint8_t PIN_MOT_BIN1   = 10;       // AJUSTAR SEGÚN KICAD
constexpr uint8_t PIN_MOT_BIN2   = 9;        // AJUSTAR SEGÚN KICAD

constexpr int8_t  PIN_MOT_STBY   = 11;       // -1 si STBY está puenteado fijo a 3.3V

// Configuración LEDC PWM
constexpr uint8_t  LEDC_CH_LEFT     = 0;
constexpr uint8_t  LEDC_CH_RIGHT    = 1;
constexpr uint32_t PWM_FREQ_HZ      = 20000; // 20 kHz ultrasónico
constexpr uint8_t  PWM_RES_BITS     = 8;     // Resolución 0..255

// ============================================================================
// 5. INTERFAZ LOCAL (Pulsadores y LEDs de estado en cartucho/placa)
// ============================================================================
constexpr uint8_t PIN_BTN_START  = 21;       // Inicio/Parada de captura (AJUSTAR SEGÚN KICAD)
constexpr uint8_t PIN_BTN_MODE   = 47;       // Selección de perfil/calibración (AJUSTAR SEGÚN KICAD)
constexpr uint8_t PIN_LED_STATUS = 48;       // LED de estado (o RGB integrado en YD-ESP32-S3)

// Constantes físicas de referencia (Clipper 3.0)
constexpr float WHEEL_DIAMETER_MM    = 35.0f;
constexpr uint8_t ENCODER_PPR        = 16;
constexpr float TANDEM_SPACING_MM    = 35.0f;
constexpr float TILE_SIDE_MM         = 350.0f;

} // namespace hw