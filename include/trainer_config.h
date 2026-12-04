#pragma once
#include <cstdint>
#include <cstddef>

struct TrainerParams {
    // Temporización FreeRTOS Core 1
    uint32_t loop_period_us          = 4000;   // 250 Hz (4 ms)
    uint8_t  mux_settle_us           = 5;      // Tiempo de estabilización tras cambiar S0..S3

    // Normalización y disparo de huella (centrales QTR delantero: índices 3 y 4)
    uint16_t qtr_noise_floor         = 150;    // Ignora reflectancia bajo este valor
    uint16_t line_present_min_sum    = 400;    // Suma mínima en barra para considerar línea válida
    uint16_t center_mark_threshold   = 650;    // Umbral en qtr_front[3] y qtr_front[4]
    uint8_t  center_debounce_samples = 2;      // Muestras seguidas para confirmar cruce central
    uint32_t mark_refractory_ms      = 120;    // Bloqueo antirrebote tras disparar marca inicio/fin

    // Perfil de movimiento controlado
    int16_t  base_pwm                = 110;    // Velocidad base de captura (0..255)
    float    brake_gain              = 0.015f; // Frenado proporcional al error lateral |e_front|
    int16_t  min_forward_pwm         = 45;     // PWM mínimo de avance en curva cerrada

    // Controlador PD + acoplamiento de rumbo entre barras (35 mm)
    float    kp                      = 0.045f;
    float    kd                      = 0.0018f;
    float    k_theta                 = 0.012f; // Corrección angular con (e_front - e_rear)
    float    ki                      = 0.0f;

    // Almacenamiento en PSRAM (4 MB -> ~77,672 muestras -> ~5.1 min a 250 Hz)
    size_t   psram_buffer_bytes      = 4U * 1024U * 1024U;
};