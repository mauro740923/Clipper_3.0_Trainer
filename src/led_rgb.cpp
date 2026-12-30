#include "led_rgb.h"
#include <Arduino.h>
#include <algorithm>

namespace led_rgb {

namespace {

constexpr uint8_t MAX_LEDS = 8;
constexpr uint32_t RMT_FREQ_HZ = 10000000UL; // 10 MHz -> 100 ns por tick

// Tiempos WS2812 en ticks de 100 ns
constexpr uint16_t T0H = 4;   // ~0.4 us
constexpr uint16_t T0L = 8;   // ~0.8 us
constexpr uint16_t T1H = 8;   // ~0.8 us
constexpr uint16_t T1L = 4;   // ~0.4 us

uint8_t s_pin = 48;
uint8_t s_num_leds = 3;
uint8_t s_brightness = 45; // ~18% para proteger QTR y riel 3.3V/5V
bool s_rmt_ready = false;
RgbColor s_pixels[MAX_LEDS]{};

uint8_t scale8(uint8_t v, uint8_t scale) {
    return static_cast<uint8_t>((static_cast<uint16_t>(v) * scale) / 255U);
}

void write_ws2812_rbg() {
    if (!s_rmt_ready || s_num_leds == 0) return;

    const size_t total_bits = static_cast<size_t>(s_num_leds) * 24U;
    rmt_data_t symbols[MAX_LEDS * 24U]{};
    size_t idx = 0;

    for (uint8_t i = 0; i < s_num_leds; ++i) {
        const uint8_t r = scale8(s_pixels[i].r, s_brightness);
        const uint8_t g = scale8(s_pixels[i].g, s_brightness);
        const uint8_t b = scale8(s_pixels[i].b, s_brightness);

        // Orden RBG (coincide con rgb_order: RBG de tu configuración)
        const uint8_t wire[3] = {r, b, g};

        for (uint8_t c = 0; c < 3; ++c) {
            uint8_t byte_val = wire[c];
            for (int bit = 7; bit >= 0; --bit) {
                const bool is_one = ((byte_val >> bit) & 0x01U) != 0U;
                symbols[idx].level0 = 1;
                symbols[idx].duration0 = is_one ? T1H : T0H;
                symbols[idx].level1 = 0;
                symbols[idx].duration1 = is_one ? T1L : T0L;
                ++idx;
            }
        }
    }

    rmtWrite(s_pin, symbols, total_bits, 1000U);
}

void fill_all(RgbColor c) {
    for (uint8_t i = 0; i < s_num_leds; ++i) {
        s_pixels[i] = c;
    }
}

} // namespace

void begin(uint8_t pin, uint8_t num_leds, uint8_t brightness) {
    s_pin = pin;
    s_num_leds = std::min<uint8_t>(num_leds, MAX_LEDS);
    s_brightness = brightness;

    pinMode(s_pin, OUTPUT);
    s_rmt_ready = rmtInit(s_pin, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, RMT_FREQ_HZ);
    fill_all({0, 0, 0});
    write_ws2812_rbg();
}

void set_brightness(uint8_t brightness) {
    s_brightness = brightness;
}

void update(
    uint32_t now_ms,
    TrainerState state,
    bool run_active,
    bool calibrated,
    bool inverted_line,
    uint8_t active_window_id,
    uint8_t led_status_pin
) {
    bool ext_led_on = false;
    fill_all({0, 0, 0});

    if (state == TrainerState::FAULT_ERROR) {
        ext_led_on = ((now_ms / 100U) % 2U) == 0U;
        RgbColor red = ext_led_on ? RgbColor{255, 0, 0} : RgbColor{40, 0, 0};
        fill_all(red);
    } else if (state == TrainerState::DUMPING_USB) {
        ext_led_on = ((now_ms / 80U) % 2U) == 0U;
        RgbColor blue = ext_led_on ? RgbColor{0, 90, 255} : RgbColor{0, 0, 0};
        fill_all(blue);
    } else if (state == TrainerState::CALIBRATING_QTR) {
        ext_led_on = ((now_ms / 120U) % 2U) == 0U;
        const uint8_t step = static_cast<uint8_t>((now_ms / 120U) % s_num_leds);
        fill_all({0, 40, 90});
        s_pixels[step] = {0, 220, 255};
    } else if (run_active && state == TrainerState::RUNNING_CAPTURE) {
        ext_led_on = true; // Fijo al rodar
        s_pixels[0] = {0, 255, 0}; // Verde fijo: marcha activa

        if (active_window_id != 0U) {
            s_pixels[1] = {0, 220, 255}; // Cian: ventana de huella abierta
        } else {
            s_pixels[1] = {0, 40, 0};
        }

        if (inverted_line) {
            s_pixels[2] = {255, 0, 180}; // Magenta: línea invertida
        } else {
            s_pixels[2] = {0, 40, 0};
        }
    } else {
        // Espera sin movimiento (sincronizado con GPIO18)
        ext_led_on = ((now_ms / 250U) % 2U) == 0U;
        const RgbColor base = calibrated ? RgbColor{0, 220, 40} : RgbColor{255, 140, 0};
        fill_all(ext_led_on ? base : RgbColor{0, 0, 0});
    }

    digitalWrite(led_status_pin, ext_led_on ? HIGH : LOW);
    write_ws2812_rbg();
}

void off(uint8_t led_status_pin) {
    digitalWrite(led_status_pin, LOW);
    fill_all({0, 0, 0});
    write_ws2812_rbg();
}

} // namespace led_rgb