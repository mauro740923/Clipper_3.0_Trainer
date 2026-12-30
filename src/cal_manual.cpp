#include "cal_manual.h"
#include <Arduino.h>
#include <Preferences.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "config_hw.h"

namespace sensors_mux {
void reset_calibration();
void update_calibration_step(uint8_t settle_us);
bool is_calibrated();
void set_calibration_tables(
    const uint16_t front_min[8],
    const uint16_t front_max[8],
    const uint16_t rear_min[8],
    const uint16_t rear_max[8],
    bool calibrated
);
void get_calibration_tables(
    uint16_t front_min[8],
    uint16_t front_max[8],
    uint16_t rear_min[8],
    uint16_t rear_max[8]
);
}

namespace motion_imu_enc {
void stop_motors();
}

namespace cal_manual {

namespace {
constexpr uint32_t CAL_MAGIC = 0x434C5033UL; // "CLP3"
constexpr const char* NVS_NAMESPACE = "clipper_cal";
constexpr const char* NVS_KEY_BLOB = "qtr_cal";
} // namespace

bool load_from_nvs() {
    Preferences prefs;
    if (!prefs.begin(NVS_NAMESPACE, true)) {
        return false;
    }

    CalData data{};
    size_t read_bytes = prefs.getBytes(NVS_KEY_BLOB, &data, sizeof(CalData));
    prefs.end();

    if (read_bytes != sizeof(CalData) || data.magic != CAL_MAGIC) {
        return false;
    }

    bool plausible = true;
    for (int i = 0; i < 8; ++i) {
        if (data.front_max[i] <= data.front_min[i] || data.rear_max[i] <= data.rear_min[i]) {
            plausible = false;
            break;
        }
    }
    if (!plausible) {
        return false;
    }

    sensors_mux::set_calibration_tables(
        data.front_min, data.front_max,
        data.rear_min, data.rear_max,
        true
    );
    return true;
}

bool save_current_to_nvs() {
    if (!sensors_mux::is_calibrated()) {
        return false;
    }

    CalData data{};
    data.magic = CAL_MAGIC;
    sensors_mux::get_calibration_tables(
        data.front_min, data.front_max,
        data.rear_min, data.rear_max
    );

    Preferences prefs;
    if (!prefs.begin(NVS_NAMESPACE, false)) {
        return false;
    }
    size_t written = prefs.putBytes(NVS_KEY_BLOB, &data, sizeof(CalData));
    prefs.end();
    return (written == sizeof(CalData));
}

void clear_nvs() {
    Preferences prefs;
    if (prefs.begin(NVS_NAMESPACE, false)) {
        prefs.remove(NVS_KEY_BLOB);
        prefs.end();
    }
}

bool run_manual_calibration(uint32_t duration_ms, uint8_t settle_us) {
    motion_imu_enc::stop_motors();
    sensors_mux::reset_calibration();

    const uint32_t start_ms = millis();
    while ((millis() - start_ms) < duration_ms) {
        motion_imu_enc::stop_motors();
        sensors_mux::update_calibration_step(settle_us);
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    motion_imu_enc::stop_motors();
    if (!sensors_mux::is_calibrated()) {
        return false;
    }
    return save_current_to_nvs();
}

void fill_header(SessionHeader_t &hdr) {
    sensors_mux::get_calibration_tables(
        hdr.cal_front_min, hdr.cal_front_max,
        hdr.cal_rear_min, hdr.cal_rear_max
    );
}

} // namespace cal_manual