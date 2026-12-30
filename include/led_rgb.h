#pragma once
#include <cstdint>
#include "telemetry_types.h"

namespace led_rgb {

struct RgbColor {
    uint8_t r;
    uint8_t g;
    uint8_t b;
};

enum class VisualMode : uint8_t {
    UNCALIBRATED_IDLE,
    READY_IDLE,
    CALIBRATING,
    RUNNING_CAPTURE,
    DUMPING_USB,
    FAULT_ERROR
};

void begin(uint8_t pin = 48, uint8_t num_leds = 3, uint8_t brightness = 45);
void set_brightness(uint8_t brightness);

void update(
    uint32_t now_ms,
    TrainerState state,
    bool run_active,
    bool calibrated,
    bool inverted_line,
    uint8_t active_window_id,
    uint8_t led_status_pin
);

void off(uint8_t led_status_pin);

} // namespace led_rgb