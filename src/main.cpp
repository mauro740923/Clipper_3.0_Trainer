#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "config_hw.h"
#include "telemetry_types.h"
#include "trainer_config.h"
#include "led_rgb.h"
#include "cal_manual.h"

namespace sensors_mux {
void begin();
void reset_calibration();
void update_calibration_step(uint8_t settle_us);
bool is_calibrated();
bool read_normalized_bars(uint16_t front_out[8], uint16_t rear_out[8], const TrainerParams &cfg);
}

namespace motion_imu_enc {
void begin();
void set_motors_pwm(int16_t pwm_left, int16_t pwm_right);
void stop_motors();
void read_encoder_deltas(int16_t &delta_left, int16_t &delta_right);
void read_imu_raw(int16_t &accel_x, int16_t &accel_y, int16_t &gyro_z);
}

namespace line_pid {
struct ControlResult {
    float   e_front;
    float   e_rear;
    int16_t pwm_left;
    int16_t pwm_right;
    uint8_t extra_flags;
};
ControlResult step(
    const uint16_t qtr_front[8],
    const uint16_t qtr_rear[8],
    int16_t gyro_z_raw,
    const TrainerParams &cfg,
    float &prev_e_front,
    float &integral_err,
    bool &has_prev
);
}

namespace capture_psram {
bool init(size_t buffer_bytes);
void clear_buffer();
void process_and_store(SensorSample_t &sample, const TrainerParams &cfg);
size_t sample_count();
size_t sample_capacity();
}

namespace usb_dump {
void send_session_dump(const TrainerParams &cfg, uint8_t tile_grade_hint);
}

namespace {

constexpr uint8_t  RGB_PIN                   = 48;
constexpr uint8_t  RGB_NUM_LEDS              = 3;
constexpr uint8_t  TRAINER_RGB_BRIGHTNESS    = 45;
constexpr uint32_t LONG_PRESS_MS             = 3000U;
constexpr uint32_t DEBOUNCE_MS               = 35U;
constexpr uint32_t MANUAL_CAL_MS             = 5000U;

TrainerParams g_cfg;
volatile TrainerState g_state = TrainerState::BOOT_INIT;
volatile bool g_run_active = false;
volatile bool g_dump_requested = false;
volatile bool g_manual_cal_requested = false;
volatile bool g_last_inverted_line = false;
volatile uint8_t g_last_window_id = 0;
uint8_t g_grade_hint = 0;

void run_qtr_calibration_routine() {
    g_state = TrainerState::CALIBRATING_QTR;
    g_run_active = false;
    motion_imu_enc::stop_motors();
    sensors_mux::reset_calibration();

    // Oscilación suave sobre el eje para barrer blanco y negro en todos los canales
    const uint32_t start_ms = millis();
    while ((millis() - start_ms) < 2500U) {
        int16_t turn = (((millis() / 250U) % 2U) == 0U) ? 85 : -85;
        motion_imu_enc::set_motors_pwm(turn, -turn);
        sensors_mux::update_calibration_step(g_cfg.mux_settle_us);
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    motion_imu_enc::stop_motors();
    const bool saved = cal_manual::save_current_to_nvs();
    g_state = TrainerState::READY_IDLE;
    Serial.println(saved ? "CAL_DONE_SAVED" : "CAL_DONE_NO_SAVE");
}

void run_manual_calibration_flow() {
    g_state = TrainerState::CALIBRATING_QTR;
    g_run_active = false;
    g_last_window_id = 0;
    motion_imu_enc::stop_motors();

    Serial.println("CAL_MANUAL_START_5S");
    const bool ok = cal_manual::run_manual_calibration(MANUAL_CAL_MS, g_cfg.mux_settle_us);
    motion_imu_enc::stop_motors();
    g_state = TrainerState::READY_IDLE;
    Serial.println(ok ? "CAL_MANUAL_SAVED" : "CAL_MANUAL_FAIL");
}

void poll_start_button(uint32_t now_ms) {
    static int last_raw = HIGH;
    static int stable_state = HIGH;
    static uint32_t last_change_ms = 0;
    static uint32_t press_start_ms = 0;
    static bool long_press_triggered = false;

    const int raw = digitalRead(hw::PIN_BTN_START);
    if (raw != last_raw) {
        last_raw = raw;
        last_change_ms = now_ms;
    }

    if ((now_ms - last_change_ms) >= DEBOUNCE_MS && raw != stable_state) {
        stable_state = raw;
        if (stable_state == LOW) {
            press_start_ms = now_ms;
            long_press_triggered = false;
        } else {
            if (!long_press_triggered &&
                g_state != TrainerState::DUMPING_USB &&
                g_state != TrainerState::CALIBRATING_QTR) {
                if (!g_run_active) {
                    if (!sensors_mux::is_calibrated()) {
                        Serial.println("ERR_NOT_CALIBRATED");
                    } else {
                        g_run_active = true;
                        g_state = TrainerState::RUNNING_CAPTURE;
                        Serial.println("RUN_START_BTN");
                    }
                } else {
                    g_run_active = false;
                    motion_imu_enc::stop_motors();
                    g_state = TrainerState::READY_IDLE;
                    Serial.printf("RUN_STOP_BTN SAMPLES=%lu\n",
                                  static_cast<unsigned long>(capture_psram::sample_count()));
                }
            }
            long_press_triggered = false;
        }
    }

    if (stable_state == LOW && !long_press_triggered &&
        (now_ms - press_start_ms) > LONG_PRESS_MS) {
        long_press_triggered = true;
        if (g_state != TrainerState::DUMPING_USB &&
            g_state != TrainerState::CALIBRATING_QTR) {
            g_run_active = false;
            motion_imu_enc::stop_motors();
            g_manual_cal_requested = true;
        }
    }
}

void task_control_250hz(void *pvParameters) {
    (void)pvParameters;
    TickType_t last_wake = xTaskGetTickCount();
    const uint32_t period_ms = std::max<uint32_t>(1U, g_cfg.loop_period_us / 1000U);
    const TickType_t period_ticks = pdMS_TO_TICKS(period_ms);

    float prev_e_front = 0.0f;
    float integral_err = 0.0f;
    bool has_prev = false;

    for (;;) {
        vTaskDelayUntil(&last_wake, period_ticks);

        if (g_state == TrainerState::DUMPING_USB || g_state == TrainerState::CALIBRATING_QTR) {
            motion_imu_enc::stop_motors();
            g_last_window_id = 0;
            continue;
        }

        if (!g_run_active) {
            motion_imu_enc::stop_motors();
            has_prev = false;
            integral_err = 0.0f;
            g_last_window_id = 0;
            continue;
        }

        uint16_t q_front[8] = {0};
        uint16_t q_rear[8]  = {0};
        const bool inverted = sensors_mux::read_normalized_bars(q_front, q_rear, g_cfg);

        int16_t enc_l = 0, enc_r = 0;
        motion_imu_enc::read_encoder_deltas(enc_l, enc_r);

        int16_t ax = 0, ay = 0, gz = 0;
        motion_imu_enc::read_imu_raw(ax, ay, gz);

        line_pid::ControlResult ctrl = line_pid::step(
            q_front, q_rear, gz, g_cfg, prev_e_front, integral_err, has_prev
        );

        motion_imu_enc::set_motors_pwm(ctrl.pwm_left, ctrl.pwm_right);

        SensorSample_t sample{};
        sample.timestamp_us = micros();
        sample.window_id = 0;
        for (int i = 0; i < 8; ++i) {
            sample.qtr_front[i] = q_front[i];
            sample.qtr_rear[i]  = q_rear[i];
        }
        sample.enc_left_ticks  = enc_l;
        sample.enc_right_ticks = enc_r;
        sample.gyro_z_raw      = gz;
        sample.accel_x_raw     = ax;
        sample.accel_y_raw     = ay;
        sample.pwm_left        = ctrl.pwm_left;
        sample.pwm_right       = ctrl.pwm_right;
        sample.flags           = static_cast<uint8_t>(ctrl.extra_flags | (inverted ? FLAG_INVERTED_LINE : 0));
        sample.reserved        = 0;

        capture_psram::process_and_store(sample, g_cfg);

        g_last_inverted_line = inverted;
        g_last_window_id = sample.window_id;
    }
}

void handle_serial_command(String line) {
    line.trim();
    if (line.length() == 0) return;

    if (line.equalsIgnoreCase("CAL")) {
        run_qtr_calibration_routine();
    } else if (line.equalsIgnoreCase("CAL_MANUAL")) {
        run_manual_calibration_flow();
    } else if (line.equalsIgnoreCase("CAL_CLEAR")) {
        cal_manual::clear_nvs();
        sensors_mux::reset_calibration();
        Serial.println("CAL_NVS_CLEARED");
    } else if (line.equalsIgnoreCase("START")) {
        if (!sensors_mux::is_calibrated()) {
            Serial.println("ERR_NOT_CALIBRATED");
            return;
        }
        g_run_active = true;
        g_state = TrainerState::RUNNING_CAPTURE;
        Serial.println("RUN_START");
    } else if (line.equalsIgnoreCase("STOP")) {
        g_run_active = false;
        motion_imu_enc::stop_motors();
        g_state = TrainerState::READY_IDLE;
        Serial.printf("RUN_STOP SAMPLES=%lu\n", static_cast<unsigned long>(capture_psram::sample_count()));
    } else if (line.equalsIgnoreCase("CLEAR")) {
        g_run_active = false;
        motion_imu_enc::stop_motors();
        capture_psram::clear_buffer();
        g_state = TrainerState::READY_IDLE;
        Serial.println("BUF_CLEARED");
    } else if (line.equalsIgnoreCase("DUMP")) {
        g_run_active = false;
        motion_imu_enc::stop_motors();
        g_dump_requested = true;
    } else if (line.equalsIgnoreCase("STATUS")) {
        Serial.printf("STATE=%d RUN=%d CAL=%d SAMPLES=%lu/%lu PWM=%d KP=%.4f KD=%.4f KTH=%.4f\n",
                      static_cast<int>(g_state),
                      g_run_active ? 1 : 0,
                      sensors_mux::is_calibrated() ? 1 : 0,
                      static_cast<unsigned long>(capture_psram::sample_count()),
                      static_cast<unsigned long>(capture_psram::sample_capacity()),
                      g_cfg.base_pwm, g_cfg.kp, g_cfg.kd, g_cfg.k_theta);
    } else if (line.startsWith("PWM ")) {
        int val = line.substring(4).toInt();
        g_cfg.base_pwm = static_cast<int16_t>(constrain(val, 0, 255));
        Serial.printf("PWM_SET %d\n", g_cfg.base_pwm);
    } else if (line.startsWith("GRADE ")) {
        int g = line.substring(6).toInt();
        g_grade_hint = static_cast<uint8_t>(constrain(g, 0, 3));
        Serial.printf("GRADE_SET %u\n", g_grade_hint);
    } else {
        Serial.println("ERR_UNKNOWN_CMD");
    }
}

void task_comms_ui(void *pvParameters) {
    (void)pvParameters;
    String rx_buf;

    for (;;) {
        const uint32_t now_ms = millis();
        poll_start_button(now_ms);

        while (Serial.available() > 0) {
            char c = static_cast<char>(Serial.read());
            if (c == '\n') {
                handle_serial_command(rx_buf);
                rx_buf = "";
            } else if (c != '\r') {
                rx_buf += c;
            }
        }

        if (g_manual_cal_requested) {
            g_manual_cal_requested = false;
            run_manual_calibration_flow();
        }

        if (g_dump_requested) {
            g_dump_requested = false;
            g_state = TrainerState::DUMPING_USB;
            motion_imu_enc::stop_motors();
            usb_dump::send_session_dump(g_cfg, g_grade_hint);
            g_state = TrainerState::READY_IDLE;
        }

        led_rgb::update(
            now_ms,
            g_state,
            g_run_active,
            sensors_mux::is_calibrated(),
            g_last_inverted_line,
            g_last_window_id,
            hw::PIN_LED_STATUS
        );

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

} // namespace

void setup() {
    Serial.begin(921600);
    delay(300);

    pinMode(hw::PIN_LED_STATUS, OUTPUT);
    pinMode(hw::PIN_BTN_START, INPUT_PULLUP);
    digitalWrite(hw::PIN_LED_STATUS, LOW);

    led_rgb::begin(RGB_PIN, RGB_NUM_LEDS, TRAINER_RGB_BRIGHTNESS);
    sensors_mux::begin();
    motion_imu_enc::begin();

    const bool cal_loaded = cal_manual::load_from_nvs();
    Serial.println(cal_loaded ? "CAL_NVS_LOADED" : "CAL_NVS_EMPTY");

    if (!capture_psram::init(g_cfg.psram_buffer_bytes)) {
        g_state = TrainerState::FAULT_ERROR;
        Serial.println("ERR_PSRAM_ALLOC");
        for (;;) {
            led_rgb::update(millis(), g_state, false, false, false, 0, hw::PIN_LED_STATUS);
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }

    g_state = TrainerState::READY_IDLE;
    Serial.printf("READY CAP=%lu SAMPLES\n", static_cast<unsigned long>(capture_psram::sample_capacity()));

    // Core 1: lazo de control y captura en tiempo real (sin Navigation_Planner)
    xTaskCreatePinnedToCore(
        task_control_250hz,
        "ctrl_250hz",
        8192,
        nullptr,
        4,
        nullptr,
        1
    );

    // Core 0: comandos serie, botón, LEDs y volcado binario a PC
    xTaskCreatePinnedToCore(
        task_comms_ui,
        "comms_ui",
        6144,
        nullptr,
        2,
        nullptr,
        0
    );
}

void loop() {
    vTaskDelay(pdMS_TO_TICKS(1000));
}