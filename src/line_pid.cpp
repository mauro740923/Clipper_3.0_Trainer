#include <cmath>
#include <algorithm>
#include "telemetry_types.h"
#include "trainer_config.h"

namespace line_pid {

struct ControlResult {
    float   e_front;
    float   e_rear;
    int16_t pwm_left;
    int16_t pwm_right;
    uint8_t extra_flags;
};

static constexpr float WEIGHTS[8] = {
    -3500.0f, -2500.0f, -1500.0f, -500.0f,
     +500.0f, +1500.0f, +2500.0f, +3500.0f
};

static float calc_bar_centroid(const uint16_t bar[8], uint16_t min_sum, bool &line_ok, uint32_t &sum_out) {
    float num = 0.0f;
    uint32_t sum = 0;
    for (int i = 0; i < 8; ++i) {
        sum += bar[i];
        num += WEIGHTS[i] * static_cast<float>(bar[i]);
    }
    sum_out = sum;
    if (sum < min_sum) {
        line_ok = false;
        return 0.0f;
    }
    line_ok = true;
    return num / static_cast<float>(sum);
}

static bool has_multiple_peaks(const uint16_t bar[8], uint16_t thresh) {
    int peaks = 0;
    bool active = false;
    for (int i = 0; i < 8; ++i) {
        bool on = (bar[i] >= thresh);
        if (on && !active) {
            peaks++;
            active = true;
        } else if (!on && active) {
            active = false;
        }
    }
    return peaks >= 2;
}

ControlResult step(
    const uint16_t qtr_front[8],
    const uint16_t qtr_rear[8],
    int16_t gyro_z_raw,
    const TrainerParams &cfg,
    float &prev_e_front,
    float &integral_err,
    bool &has_prev
) {
    bool ok_front = false;
    bool ok_rear  = false;
    uint32_t sum_front = 0;
    uint32_t sum_rear  = 0;

    float e_f = calc_bar_centroid(qtr_front, cfg.line_present_min_sum, ok_front, sum_front);
    float e_r = calc_bar_centroid(qtr_rear,  cfg.line_present_min_sum, ok_rear,  sum_rear);

    if (!has_prev) {
        prev_e_front = e_f;
        has_prev = true;
    }

    const float dt = static_cast<float>(cfg.loop_period_us) * 1e-6f;
    float d_term = cfg.kd * ((e_f - prev_e_front) / dt);
    prev_e_front = e_f;

    bool multi_f = has_multiple_peaks(qtr_front, cfg.center_mark_threshold);
    bool multi_r = has_multiple_peaks(qtr_rear,  cfg.center_mark_threshold);
    bool multi_branch = multi_f || multi_r;

    uint8_t flags = 0;
    if (multi_branch) {
        flags |= FLAG_MULTI_BRANCH;
    }
    if (!ok_front && !ok_rear) {
        flags |= FLAG_LINE_LOST;
    }

    // Acoplamiento de orientación entre QTR delantero y trasero (35 mm de separación)
    // Solo se activa cuando ambas barras ven una única línea válida
    float theta_term = 0.0f;
    if (ok_front && ok_rear && !multi_branch) {
        theta_term = cfg.k_theta * (e_f - e_r);
    }

    if (ok_front && cfg.ki != 0.0f) {
        integral_err = std::clamp(integral_err + (e_f * dt), -2000.0f, 2000.0f);
    } else if (cfg.ki == 0.0f) {
        integral_err = 0.0f;
    }

    float p_term = ok_front ? (cfg.kp * e_f) : 0.0f;
    float i_term = cfg.ki * integral_err;
    float u_pid  = p_term + d_term + theta_term + i_term;

    float v_eff = static_cast<float>(cfg.base_pwm) - (cfg.brake_gain * std::fabs(e_f));
    if (!ok_front && !ok_rear) {
        // En tramo discontinuo/sin línea, mantener avance moderado sin giro brusco
        v_eff = std::min<float>(v_eff, static_cast<float>(cfg.min_forward_pwm) + 15.0f);
        u_pid = 0.0f;
        (void)gyro_z_raw; // Reservado para estabilización de rumbo en vacío si se desea añadir
    } else if (v_eff < static_cast<float>(cfg.min_forward_pwm)) {
        v_eff = static_cast<float>(cfg.min_forward_pwm);
    }

    int16_t pwm_l = static_cast<int16_t>(std::clamp(v_eff + u_pid, -255.0f, 255.0f));
    int16_t pwm_r = static_cast<int16_t>(std::clamp(v_eff - u_pid, -255.0f, 255.0f));

    return {e_f, e_r, pwm_l, pwm_r, flags};
}

} // namespace line_pid