#include <Arduino.h>
#include <algorithm>
#include "config_hw.h"
#include "telemetry_types.h"
#include "trainer_config.h"

namespace sensors_mux {

static uint16_t s_front_min[8];
static uint16_t s_front_max[8];
static uint16_t s_rear_min[8];
static uint16_t s_rear_max[8];
static bool s_calibrated = false;

static void select_mux_channel(uint8_t ch, uint8_t settle_us) {
    ch &= 0x0F;
    digitalWrite(hw::PIN_MUX_S0, (ch >> 0) & 0x01);
    digitalWrite(hw::PIN_MUX_S1, (ch >> 1) & 0x01);
    digitalWrite(hw::PIN_MUX_S2, (ch >> 2) & 0x01);
    digitalWrite(hw::PIN_MUX_S3, (ch >> 3) & 0x01);
    if (settle_us > 0) {
        delayMicroseconds(settle_us);
    }
}

static uint16_t read_raw_channel(uint8_t ch, uint8_t settle_us) {
    select_mux_channel(ch, settle_us);
    // Promedio de 2 lecturas rápidas para reducir ruido de conmutación
    uint16_t a = static_cast<uint16_t>(analogRead(hw::PIN_MUX_SIG));
    uint16_t b = static_cast<uint16_t>(analogRead(hw::PIN_MUX_SIG));
    return static_cast<uint16_t>((static_cast<uint32_t>(a) + b) >> 1);
}

static uint16_t normalize_channel(uint16_t raw, uint16_t min_v, uint16_t max_v, uint16_t noise_floor) {
    if (max_v <= min_v) {
        return 0;
    }
    int32_t num = (static_cast<int32_t>(raw) - static_cast<int32_t>(min_v)) * 1000;
    int32_t den = static_cast<int32_t>(max_v) - static_cast<int32_t>(min_v);
    int32_t norm = num / den;
    norm = std::clamp<int32_t>(norm, 0, 1000);
    if (norm < static_cast<int32_t>(noise_floor)) {
        return 0;
    }
    return static_cast<uint16_t>(norm);
}

void begin() {
    pinMode(hw::PIN_MUX_S0, OUTPUT);
    pinMode(hw::PIN_MUX_S1, OUTPUT);
    pinMode(hw::PIN_MUX_S2, OUTPUT);
    pinMode(hw::PIN_MUX_S3, OUTPUT);

    if (hw::PIN_MUX_EN >= 0) {
        pinMode(static_cast<uint8_t>(hw::PIN_MUX_EN), OUTPUT);
        digitalWrite(static_cast<uint8_t>(hw::PIN_MUX_EN), LOW); // Activo en bajo en CD74HC4067
    }

    analogReadResolution(12);
    analogSetPinAttenuation(hw::PIN_MUX_SIG, ADC_11db);

    for (int i = 0; i < 8; ++i) {
        s_front_min[i] = 4095;
        s_front_max[i] = 0;
        s_rear_min[i]  = 4095;
        s_rear_max[i]  = 0;
    }
    s_calibrated = false;
}

void reset_calibration() {
    for (int i = 0; i < 8; ++i) {
        s_front_min[i] = 4095;
        s_front_max[i] = 0;
        s_rear_min[i]  = 4095;
        s_rear_max[i]  = 0;
    }
    s_calibrated = false;
}

void update_calibration_step(uint8_t settle_us) {
    for (int i = 0; i < 8; ++i) {
        uint16_t rf = read_raw_channel(hw::MUX_CH_FRONT_BASE + i, settle_us);
        if (rf < s_front_min[i]) s_front_min[i] = rf;
        if (rf > s_front_max[i]) s_front_max[i] = rf;

        uint16_t rr = read_raw_channel(hw::MUX_CH_REAR_BASE + i, settle_us);
        if (rr < s_rear_min[i]) s_rear_min[i] = rr;
        if (rr > s_rear_max[i]) s_rear_max[i] = rr;
    }
    s_calibrated = true;
}

bool is_calibrated() {
    return s_calibrated;
}

bool read_normalized_bars(uint16_t front_out[8], uint16_t rear_out[8], const TrainerParams &cfg) {
    for (int i = 0; i < 8; ++i) {
        uint16_t rf = read_raw_channel(hw::MUX_CH_FRONT_BASE + i, cfg.mux_settle_us);
        uint16_t rr = read_raw_channel(hw::MUX_CH_REAR_BASE + i, cfg.mux_settle_us);

        front_out[i] = normalize_channel(rf, s_front_min[i], s_front_max[i], cfg.qtr_noise_floor);
        rear_out[i]  = normalize_channel(rr, s_rear_min[i],  s_rear_max[i],  cfg.qtr_noise_floor);
    }

    // Detección simple de línea blanca sobre fondo negro (extremos altos y centros bajos)
    uint32_t front_outer = front_out[0] + front_out[7];
    uint32_t front_inner = front_out[3] + front_out[4];
    if (front_outer > 1200 && front_inner < 300) {
        for (int i = 0; i < 8; ++i) {
            front_out[i] = static_cast<uint16_t>(1000 - front_out[i]);
            rear_out[i]  = static_cast<uint16_t>(1000 - rear_out[i]);
        }
        return true; // Línea invertida (blanca sobre negro)
    }
    return false; // Línea normal (negra sobre blanco)
}

void fill_calibration_header(SessionHeader_t &hdr) {
    for (int i = 0; i < 8; ++i) {
        hdr.cal_front_min[i] = s_front_min[i];
        hdr.cal_front_max[i] = s_front_max[i];
        hdr.cal_rear_min[i]  = s_rear_min[i];
        hdr.cal_rear_max[i]  = s_rear_max[i];
    }
}

void set_calibration_tables(
    const uint16_t front_min[8],
    const uint16_t front_max[8],
    const uint16_t rear_min[8],
    const uint16_t rear_max[8],
    bool calibrated
) {
    for (int i = 0; i < 8; ++i) {
        s_front_min[i] = front_min[i];
        s_front_max[i] = front_max[i];
        s_rear_min[i]  = rear_min[i];
        s_rear_max[i]  = rear_max[i];
    }
    s_calibrated = calibrated;
}

void get_calibration_tables(
    uint16_t front_min[8],
    uint16_t front_max[8],
    uint16_t rear_min[8],
    uint16_t rear_max[8]
) {
    for (int i = 0; i < 8; ++i) {
        front_min[i] = s_front_min[i];
        front_max[i] = s_front_max[i];
        rear_min[i]  = s_rear_min[i];
        rear_max[i]  = s_rear_max[i];
    }
}

} // namespace sensors_mux