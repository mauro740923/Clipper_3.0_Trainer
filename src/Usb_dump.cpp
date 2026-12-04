#include <Arduino.h>
#include "telemetry_types.h"
#include "trainer_config.h"

namespace sensors_mux {
void fill_calibration_header(SessionHeader_t &hdr);
}

namespace capture_psram {
size_t sample_count();
const SensorSample_t* get_sample_linear(size_t index);
}

namespace usb_dump {

static uint16_t crc16_ccitt_update(uint16_t crc, uint8_t data) {
    crc ^= static_cast<uint16_t>(data) << 8;
    for (int i = 0; i < 8; ++i) {
        if (crc & 0x8000U) {
            crc = static_cast<uint16_t>((crc << 1) ^ 0x1021U);
        } else {
            crc = static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

static uint16_t calc_crc16_bytes(uint16_t crc, const uint8_t* ptr, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        crc = crc16_ccitt_update(crc, ptr[i]);
    }
    return crc;
}

void send_session_dump(const TrainerParams &cfg, uint8_t tile_grade_hint) {
    size_t count = capture_psram::sample_count();
    uint32_t total_bytes = static_cast<uint32_t>(count * sizeof(SensorSample_t));

    SessionHeader_t hdr{};
    hdr.magic = 0x434C5033UL; // "CLP3"
    hdr.version = 1;
    hdr.sample_size = sizeof(SensorSample_t);
    hdr.sample_count = static_cast<uint32_t>(count);
    hdr.sample_rate_hz = 1000000UL / cfg.loop_period_us;
    hdr.base_pwm = cfg.base_pwm;
    hdr.tile_grade_hint = tile_grade_hint;
    sensors_mux::fill_calibration_header(hdr);

    uint16_t crc = 0xFFFFU;
    crc = calc_crc16_bytes(crc, reinterpret_cast<const uint8_t*>(&hdr), sizeof(SessionHeader_t));

    Serial.printf("BEGIN_DUMP %lu %lu\n",
                  static_cast<unsigned long>(count),
                  static_cast<unsigned long>(total_bytes));

    Serial.write(reinterpret_cast<const uint8_t*>(&hdr), sizeof(SessionHeader_t));

    for (size_t i = 0; i < count; ++i) {
        const SensorSample_t* s = capture_psram::get_sample_linear(i);
        if (s != nullptr) {
            const uint8_t* p = reinterpret_cast<const uint8_t*>(s);
            Serial.write(p, sizeof(SensorSample_t));
            crc = calc_crc16_bytes(crc, p, sizeof(SensorSample_t));
        }
        if ((i & 0xFFU) == 0xFFU) {
            vTaskDelay(1); // Cede CPU brevemente cada 256 muestras (~13.8 KB)
        }
    }

    Serial.printf("\nEND_DUMP %04X\n", static_cast<unsigned int>(crc));
}

} // namespace usb_dump