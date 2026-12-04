#include <Arduino.h>
#include <esp_heap_caps.h>
#include <cstring>
#include "telemetry_types.h"
#include "trainer_config.h"

namespace capture_psram {

static SensorSample_t* s_ring = nullptr;
static size_t s_capacity = 0;
static size_t s_head = 0;
static size_t s_count = 0;

static bool s_win_active = false;
static uint16_t s_window_id = 0;
static uint8_t s_debounce_cnt = 0;
static bool s_prev_center_state = false;
static uint32_t s_last_mark_ms = 0;

bool init(size_t buffer_bytes) {
    if (s_ring != nullptr) {
        heap_caps_free(s_ring);
        s_ring = nullptr;
    }
    s_capacity = buffer_bytes / sizeof(SensorSample_t);
    if (s_capacity == 0) {
        return false;
    }
    s_ring = static_cast<SensorSample_t*>(
        heap_caps_malloc(s_capacity * sizeof(SensorSample_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
    );
    s_head = 0;
    s_count = 0;
    s_win_active = false;
    s_window_id = 0;
    s_debounce_cnt = 0;
    s_prev_center_state = false;
    s_last_mark_ms = 0;
    return (s_ring != nullptr);
}

void clear_buffer() {
    s_head = 0;
    s_count = 0;
    s_win_active = false;
    s_window_id = 0;
    s_debounce_cnt = 0;
    s_prev_center_state = false;
}

static void append_sample(const SensorSample_t &sample) {
    if (s_ring == nullptr || s_capacity == 0) return;
    s_ring[s_head] = sample;
    s_head = (s_head + 1) % s_capacity;
    if (s_count < s_capacity) {
        s_count++;
    }
}

void process_and_store(SensorSample_t &sample, const TrainerParams &cfg) {
    // Referencia exclusiva: los dos sensores centrales del QTR delantero (índices 3 y 4)
    bool center_hit = (sample.qtr_front[3] >= cfg.center_mark_threshold) &&
                      (sample.qtr_front[4] >= cfg.center_mark_threshold);

    if (center_hit == s_prev_center_state) {
        if (s_debounce_cnt < cfg.center_debounce_samples) {
            s_debounce_cnt++;
        }
    } else {
        s_debounce_cnt = 1;
        s_prev_center_state = center_hit;
    }

    uint32_t now_ms = sample.timestamp_us / 1000U;
    bool refractory_ok = (now_ms - s_last_mark_ms) >= cfg.mark_refractory_ms;

    if (s_debounce_cnt == cfg.center_debounce_samples && center_hit && refractory_ok) {
        s_last_mark_ms = now_ms;
        if (!s_win_active) {
            s_win_active = true;
            s_window_id++;
            sample.flags |= FLAG_WIN_START;
        } else {
            sample.flags |= FLAG_WIN_END;
            append_sample(sample);
            s_win_active = false;
            return;
        }
    }

    if (s_win_active) {
        sample.flags |= FLAG_WIN_ACTIVE;
        sample.window_id = s_window_id;
        append_sample(sample);
    }
}

size_t sample_count() {
    return s_count;
}

size_t sample_capacity() {
    return s_capacity;
}

const SensorSample_t* get_sample_linear(size_t index) {
    if (s_ring == nullptr || index >= s_count) return nullptr;
    size_t start = (s_count < s_capacity) ? 0 : s_head;
    size_t real_idx = (start + index) % s_capacity;
    return &s_ring[real_idx];
}

} // namespace capture_psram