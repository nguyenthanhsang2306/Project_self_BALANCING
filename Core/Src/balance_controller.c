#include "balance_controller.h"
#include "board_config.h"
#include <math.h>
#include <string.h>

#define TWO_PI     6.28318531f
#define DEG_TO_RAD 0.01745329252f
#define GRAVITY_G  9.80665f

static float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static int32_t abs_i32(int32_t v) {
    return (v < 0) ? -v : v;
}

/* Đặt lại gốc vị trí khối tâm, khóa hướng yaw và bộ giám sát encoder */
static void reset_position(BalanceController_t *c) {
    Motor_ResetEncoders(c->motor);
    c->x = c->x_wheel = c->x_prev = 0.0f;
    c->v = c->v_wheel = c->v_wheel_prev = 0.0f;
    c->x_wheel_fast_prev = 0.0f;
    c->v_wheel_fast = 0.0f;
    c->emf_ff_pwm = 0.0f;
    c->a_wheel_filt = 0.0f;
    c->x_ref = 0.0f;
    c->x_target = 0.0f;
    c->v_ref = 0.0f;
    c->theta_ref = 0.0f;
    c->theta_ref_filt = 0.0f;
    c->vel_integral = 0.0f;
    c->pos_dt_accum = 0.0f;
    c->pos_rate_accum = 0.0f;
    c->yaw_rate_ref = 0.0f;
    c->yaw_heading_err = 0.0f;
    c->yaw_step_rem_deg = 0.0f;
    c->was_moving = false;
    c->brake_ticks = 0U;
    c->pos_counter = 0;
    c->enc_left_active = false;
    c->enc_right_active = false;
    /* Cho phép vòng ngoài hoạt động ngay lập tức khi phần cứng encoder sẵn sàng
     * (bỏ chốt chặn mù 24 xung lúc mới ARM làm lỡ lệnh W/S đầu tiên). */
    c->enc_signal_active = (c->encoder_enabled && c->motor != NULL && c->motor->enc_ready);
    c->enc_fault_left = false;
    c->enc_fault_right = false;
    c->enc_no_signal = false;
    c->motor_stalled = false;
    c->enc_loss_l_ticks = 0U;
    c->enc_loss_r_ticks = 0U;
    c->motor_stall_ticks = 0U;
    c->sat_ticks = 0U;
    c->stall_break = true;
    c->stall_sign_l = 0;
    c->stall_sign_r = 0;
    c->enc_prev_l_total = 0;
    c->enc_prev_r_total = 0;
    if (c->imu != NULL) {
        ICM20602_SetLinearAccel(c->imu, 0.0f);
    }
    PID_Reset(&c->pid_pos);
    PID_SetTarget(&c->pid_pos, 0.0f);
}

/* Xóa triệt để mọi lệnh di chuyển và trạng thái lệnh gần nhất (dùng khi ngã / ARM / dừng khẩn) */
static void clear_motion(BalanceController_t *c) {
    c->v_cmd = 0.0f;
    c->v_ref = 0.0f;
    c->x_target = c->x;
    c->x_ref = c->x;
    c->vel_integral = 0.0f;
    c->was_moving = false;
    c->brake_ticks = 0U;
    c->cmd_turn_pwm = 0.0f;
    c->filtered_turn_pwm = 0.0f;
    c->yaw_rate_ref = 0.0f;
    c->yaw_heading_err = 0.0f;
    c->yaw_step_rem_deg = 0.0f;
    c->last_speed_cmd_ms = 0U;
    c->last_turn_cmd_ms = 0U;
    c->last_fb_tap_ms = 0U;
    c->last_turn_tap_ms = 0U;
    c->yaw_step_start_ms = 0U;
    c->fb_btn_held = false;
    c->turn_btn_held = false;
    c->last_pwm_left = 0;
    c->last_pwm_right = 0;
    c->last_cmd = 'X';
}

void BalanceController_Init(BalanceController_t *c, ICM20602_t *imu, Motor_System_t *motor) {
    memset(c, 0, sizeof(*c));
    c->imu = imu;
    c->motor = motor;
    c->nominal_balance_angle = DEFAULT_ZERO_DEG;
    c->control_sign = DEFAULT_CONTROL_SIGN;
    c->reason = "DISARMED";
    c->armed = false;
    c->fault_latched = false;
    c->encoder_enabled = (DEFAULT_ENC_ENABLE != 0 && motor != NULL && motor->enc_ready);
    c->enc_signal_active = c->encoder_enabled;
    c->enc_cpr = DEFAULT_ENC_CPR;
    c->speed_target_mag = MOTION_SPEED_MED;
    c->step_dist_m = MOTION_STEP_DIST_MED_M;
    c->step_ramp_mps = MOTION_STEP_RAMP_MED_MPS;
    c->step_yaw_deg = MOTION_STEP_YAW_MED_DEG;
    c->last_cmd = 'X';

    /* Vòng trong (200 Hz): PD góc thuần (DEFAULT_KI = 0.0f để tránh tích phân kép gây gằn bánh) */
    PID_Init(&c->pid_angle, DEFAULT_KP, DEFAULT_KI, DEFAULT_KD,
             -(float)motor->limit, (float)motor->limit, ANGLE_INTEGRAL_LIMIT);

    /* Vòng ngoài (50 Hz): bám x_ref của khối tâm, bão hòa ±5° */
    PID_Init(&c->pid_pos, DEFAULT_KP_POS, DEFAULT_KI_POS, DEFAULT_KD_POS,
             -MAX_TARGET_ANGLE_DEG, MAX_TARGET_ANGLE_DEG, POS_INTEGRAL_LIMIT);
}

void BalanceController_SetZeroAngle(BalanceController_t *c, float zero_angle) {
    c->nominal_balance_angle = zero_angle;
}

void BalanceController_ClearFault(BalanceController_t *c) {
    c->fault_latched = false;
    c->enc_fault_left = false;
    c->enc_fault_right = false;
    c->enc_no_signal = false;
    c->motor_stalled = false;
}

void BalanceController_SetMotion(BalanceController_t *c, float speed_mps, float turn_pwm) {
    if (!c->armed || c->fault_latched) {
        clear_motion(c);
        return;
    }
    c->v_cmd = clampf(speed_mps, -MOTION_SPEED_MAX, MOTION_SPEED_MAX);
    c->cmd_turn_pwm = clampf(turn_pwm, -MOTION_TURN_PWM, MOTION_TURN_PWM);
    uint32_t now = HAL_GetTick();
    if (fabsf(speed_mps) > 0.001f) c->last_speed_cmd_ms = now;
    if (fabsf(turn_pwm) > 1.0f) c->last_turn_cmd_ms = now;
}

void BalanceController_ProcessCommandChar(BalanceController_t *c, char cmd) {
    uint32_t now = HAL_GetTick();
    if (cmd == '1') {
        c->speed_target_mag = MOTION_SPEED_SLOW;
        c->step_dist_m = MOTION_STEP_DIST_SLOW_M;
        c->step_ramp_mps = MOTION_STEP_RAMP_SLOW_MPS;
        c->step_yaw_deg = MOTION_STEP_YAW_SLOW_DEG;
        return;
    } else if (cmd == '2') {
        c->speed_target_mag = MOTION_SPEED_MED;
        c->step_dist_m = MOTION_STEP_DIST_MED_M;
        c->step_ramp_mps = MOTION_STEP_RAMP_MED_MPS;
        c->step_yaw_deg = MOTION_STEP_YAW_MED_DEG;
        return;
    } else if (cmd == '3') {
        c->speed_target_mag = MOTION_SPEED_FAST;
        c->step_dist_m = MOTION_STEP_DIST_FAST_M;
        c->step_ramp_mps = MOTION_STEP_RAMP_FAST_MPS;
        c->step_yaw_deg = MOTION_STEP_YAW_FAST_DEG;
        return;
    } else if (cmd == 'x' || cmd == 'X' || cmd == ' ') {
        if (c->armed && !c->fault_latched) {
            /* Phanh mượt hình thang khi bấm X: không cắt giật x_ref/v_ref ngược quán tính */
            if (fabsf(c->v_ref) > 0.015f) {
                float stop_dist = (c->v_ref * fabsf(c->v_ref)) / (2.0f * MOTION_STEP_DECEL_MPS2);
                c->x_target = clampf(c->x_ref + stop_dist,
                                     c->x - MOTION_STEP_MAX_LEAD_M,
                                     c->x + MOTION_STEP_MAX_LEAD_M);
            } else if (fabsf(c->v) <= MOTION_BRAKE_VEL_MPS) {
                c->x_target = c->x;
                c->x_ref = c->x;
                c->v_ref = 0.0f;
            } else {
                c->x_target = c->x_ref;
                c->v_ref = 0.0f;
            }
            c->v_cmd = 0.0f;
            c->yaw_step_rem_deg = 0.0f;
            c->yaw_heading_err = 0.0f;
            c->cmd_turn_pwm = 0.0f;
            c->fb_btn_held = false;
            c->turn_btn_held = false;
            c->last_speed_cmd_ms = 0U;
            c->last_turn_cmd_ms = 0U;
            c->last_cmd = 'X';
        } else {
            clear_motion(c);
        }
        return;
    }

    /* Tuyệt đối bỏ qua lệnh di chuyển khi chưa ARM hoặc đang chốt lỗi an toàn */
    if (!c->armed || c->fault_latched) {
        return;
    }

    if (cmd == 'w' || cmd == 'W' || cmd == 's' || cmd == 'S') {
        c->last_speed_cmd_ms = now;
        /* Chống giữ lì nút: bỏ qua gói lặp 150 ms từ Web cho tới khi nhả ('v') hoặc timeout */
        if (c->fb_btn_held) {
            return;
        }
        c->fb_btn_held = true;
        if (c->last_fb_tap_ms != 0U && (now - c->last_fb_tap_ms) < MOTION_STEP_COOLDOWN_MS) {
            return;
        }
        c->last_fb_tap_ms = now;
        float dir = (cmd == 'w' || cmd == 'W') ? 1.0f : -1.0f;
        /* Nếu đang có bước ngược chiều còn dư, cắt về x hiện tại trước khi cộng bước mới */
        float base = ((c->x_target - c->x) * dir < -0.02f) ? c->x : c->x_target;
        c->x_target = clampf(base + dir * c->step_dist_m,
                             c->x - MOTION_STEP_MAX_LEAD_M,
                             c->x + MOTION_STEP_MAX_LEAD_M);
        c->last_cmd = (dir > 0.0f) ? 'W' : 'S';
    } else if (cmd == 'k' || cmd == 'K') {
        if (c->fb_btn_held) c->last_speed_cmd_ms = now;
        if (c->turn_btn_held) c->last_turn_cmd_ms = now;
    } else if (cmd == 'v' || cmd == 'V') {
        /* Chỉ mở chốt giữ để nhận lần nhấp kế tiếp, giữ nguyên x_target đang đi dở */
        c->fb_btn_held = false;
        c->last_speed_cmd_ms = 0U;
    } else if (cmd == 'a' || cmd == 'A' || cmd == 'd' || cmd == 'D') {
        c->last_turn_cmd_ms = now;
        /* Chống giữ lì nút rẽ: giữ A/D không xoay thêm */
        if (c->turn_btn_held) {
            return;
        }
        c->turn_btn_held = true;
        if (c->last_turn_tap_ms != 0U && (now - c->last_turn_tap_ms) < MOTION_STEP_COOLDOWN_MS) {
            return;
        }
        c->last_turn_tap_ms = now;
        c->yaw_step_start_ms = now;
        float tdir = (cmd == 'd' || cmd == 'D') ? 1.0f : -1.0f;
        if (c->yaw_step_rem_deg * tdir < -1.0f) {
            c->yaw_step_rem_deg = 0.0f;
        }
        c->yaw_step_rem_deg = clampf(c->yaw_step_rem_deg + tdir * c->step_yaw_deg,
                                     -MOTION_STEP_YAW_MAX_DEG, MOTION_STEP_YAW_MAX_DEG);
        c->last_cmd = (tdir > 0.0f) ? 'D' : 'A';
    } else if (cmd == 'c' || cmd == 'C') {
        /* Chỉ mở chốt giữ nút rẽ, giữ nguyên góc bước xoay còn lại */
        c->turn_btn_held = false;
        c->last_turn_cmd_ms = 0U;
    }
}

void BalanceController_EmergencyStop(BalanceController_t *c, const char *reason) {
    bool fl = c->enc_fault_left;
    bool fr = c->enc_fault_right;
    bool ns = c->enc_no_signal;
    bool ms = c->motor_stalled;
    Motor_Stop(c->motor);
    c->armed = false;
    c->arm_waiting = false;
    c->engage_ticks = 0U;
    c->fault_latched = true;    /* Chốt an toàn: yêu cầu lệnh ARM tường minh & đủ điều kiện mới mở lại */
    c->output = 0.0f;
    c->sat_flags = 0U;
    c->reason = reason;
    clear_motion(c);
    PID_Reset(&c->pid_angle);
    reset_position(c);
    /* Giữ nguyên cờ chẩn đoán lỗi encoder/kẹt bánh cho Telemetry STAT hiển thị đúng LOSS_L/R, NO_SIG, STALL */
    c->enc_fault_left = fl;
    c->enc_fault_right = fr;
    c->enc_no_signal = ns;
    c->motor_stalled = ms;
    if (fl || fr || ns) {
        c->enc_signal_active = false;
    }
}

/* Chỉ cho phép ARM khi có yêu cầu tường minh VÀ thỏa đầy đủ điều kiện cảm biến, encoder và góc dựng thẳng */
bool BalanceController_Arm(BalanceController_t *c) {
    if (c->fault_latched) {
        Motor_Stop(c->motor);
        return false;
    }
    uint32_t now = HAL_GetTick();
    if (!c->imu->ready || !c->imu->last_read_fresh ||
        c->imu->sample_age_ms > IMU_MAX_AGE_MS ||
        (now - c->imu->last_sample_ms) > IMU_MAX_AGE_MS ||
        !isfinite(c->imu->pitch_kalman) || !isfinite(c->imu->gyro_rate_pitch)) {
        Motor_Stop(c->motor);
        c->reason = "ARM_IMU";
        return false;
    }
    if (c->pid_angle.Kp <= 0.0f || !c->motor->ready) {
        Motor_Stop(c->motor);
        c->reason = "ARM_MOTOR";
        return false;
    }
    if (DEFAULT_ENC_ENABLE != 0 && !c->motor->enc_ready) {
        Motor_Stop(c->motor);
        c->reason = "ARM_ENC";
        return false;
    }

    float tilt_err = fabsf(c->imu->pitch_kalman - c->nominal_balance_angle);
    if (tilt_err > ARM_MAX_ANGLE_DEG) {
        Motor_Stop(c->motor);
        c->reason = "ARM_TILT";
        return false;
    }
    /* Vào thẳng BALANCE cấp 100% lực ngay chu kỳ đầu tiên (không chờ ARM_WAIT) */
    c->encoder_enabled = (DEFAULT_ENC_ENABLE != 0 && c->motor->enc_ready);
    PID_Reset(&c->pid_angle);
    reset_position(c);
    clear_motion(c);
    c->sat_flags = 0U;
    c->output = 0.0f;
    c->arm_waiting = false;
    c->engage_ticks = 0U;
    c->softstart_ticks = SOFTSTART_TICKS;
    c->stall_grace = MOTOR_STALL_GRACE_TICKS;
    c->armed = Motor_Enable(c->motor);
    c->reason = c->armed ? "BALANCE" : "PWM_ERROR";
    return c->armed;
}

void BalanceController_SetPositionLoop(BalanceController_t *c, bool enable) {
    c->encoder_enabled = enable && c->motor->enc_ready;
    reset_position(c);
}

/* Vòng ngoài (~50 Hz, dùng tổng dt thực tế dtp):
 * - Hoạt động ngay từ chu kỳ đầu tiên sau khi ARM (không khóa mù 24 xung, giữ W/S ăn ngay tức thì).
 * - Vẫn giám sát độc lập lỗi mất xung 1 bánh (ENC_LOSS_L/R) và kẹt/đứt dây cả 2 bánh (ENC_NO_SIG / MOTOR_STALL).
 * - Bù vị trí & vận tốc khối tâm (x_com, v_com) khử hiện tượng pha không cực tiểu khi bắt đầu tiến/lùi.
 * - Gửi gia tốc ngang ước lượng của bánh sang bộ lọc Kalman để chống nghiêng giả khi tăng tốc / phanh.
 * - Khi phanh dừng hẳn: chốt x_ref = x_com và RESET sạch pid_pos.integral (không nạp góc phanh gây trôi ngược). */
static bool position_and_motion_loop(BalanceController_t *c, float dtp) {
    int32_t l_tot_i = c->motor->enc_left_total;
    int32_t r_tot_i = c->motor->enc_right_total;
    int32_t dl = abs_i32(l_tot_i - c->enc_prev_l_total);
    int32_t dr = abs_i32(r_tot_i - c->enc_prev_r_total);
    c->enc_prev_l_total = l_tot_i;
    c->enc_prev_r_total = r_tot_i;

    /* 1. Ghi nhận bánh xe đã từng phát xung (chỉ dùng phân loại NO_SIG vs STALL, KHÔNG chặn điều khiển) */
    if (!c->enc_left_active && (dl >= 2 || fabsf((float)l_tot_i) >= ENC_ACTIVE_MIN_PULSES)) {
        c->enc_left_active = true;
    }
    if (!c->enc_right_active && (dr >= 2 || fabsf((float)r_tot_i) >= ENC_ACTIVE_MIN_PULSES)) {
        c->enc_right_active = true;
    }

    /* 2. Giám sát lỗi mất xung bất đối xứng 1 kênh và kẹt/đứt dây đối xứng cả 2 kênh */
    int32_t abs_pwm_l = abs_i32((int32_t)c->last_pwm_left);
    int32_t abs_pwm_r = abs_i32((int32_t)c->last_pwm_right);

    if (abs_pwm_l >= ENC_LOSS_PWM_THRESH && dl < 2 && dr >= ENC_LOSS_OTHER_MIN_D) {
        if (++c->enc_loss_l_ticks >= ENC_LOSS_TICKS) {
            c->enc_fault_left = true;
        }
    } else {
        c->enc_loss_l_ticks = 0U;
    }

    if (abs_pwm_r >= ENC_LOSS_PWM_THRESH && dr < 2 && dl >= ENC_LOSS_OTHER_MIN_D) {
        if (++c->enc_loss_r_ticks >= ENC_LOSS_TICKS) {
            c->enc_fault_right = true;
        }
    } else {
        c->enc_loss_r_ticks = 0U;
    }

    /* Kẹt cả 2 bánh: PWM >= ngưỡng liên tục + cùng chiều ở mọi chu kỳ 200 Hz (stall_break = false)
     * và cả 2 encoder không nhích; bỏ qua 0.5 s đầu sau khi bắt cân bằng. */
    bool stall_cond = !c->stall_break && abs_pwm_l >= MOTOR_STALL_PWM_THRESH &&
                      abs_pwm_r >= MOTOR_STALL_PWM_THRESH && dl < 2 && dr < 2;
    c->stall_break = false;
    if (c->stall_grace > 0U) {
        c->stall_grace--;
        c->motor_stall_ticks = 0U;
    } else if (stall_cond) {
        if (++c->motor_stall_ticks >= MOTOR_STALL_TICKS) {
            if (!c->enc_left_active && !c->enc_right_active) {
                c->enc_no_signal = true;
            } else {
                c->motor_stalled = true;
            }
        }
    } else {
        c->motor_stall_ticks = 0U;
    }

    if (c->enc_fault_left || c->enc_fault_right) {
        c->enc_signal_active = false;
        const char *reason = c->enc_fault_left ? "ENC_LOSS_L" : "ENC_LOSS_R";
        BalanceController_EmergencyStop(c, reason);
        return false;
    }
    if (c->enc_no_signal) {
        c->enc_signal_active = false;
        BalanceController_EmergencyStop(c, "ENC_NO_SIG");
        return false;
    }
    if (c->motor_stalled) {
        BalanceController_EmergencyStop(c, "MOTOR_STALL");
        return false;
    }
    c->enc_signal_active = true;

    /* 3. Bù vị trí & vận tốc khối tâm (x_com, v_com) đồng bộ pha với vận tốc bánh xe */
    float counts = 0.5f * ((float)l_tot_i + (float)r_tot_i);
    float cpr = (c->enc_cpr > 1.0f) ? c->enc_cpr : DEFAULT_ENC_CPR;
    float x_wheel = counts / cpr * TWO_PI * WHEEL_RADIUS_M;
    float raw_v_wheel = (x_wheel - c->x_prev) / dtp;
    c->x_prev = x_wheel;
    c->x_wheel = x_wheel;

    float tilt_deg = -(float)c->control_sign * (c->imu->pitch_kalman - c->nominal_balance_angle);
    float tilt_rad = tilt_deg * DEG_TO_RAD;
    float avg_tilt_rate_dps = c->pos_rate_accum / dtp;
    c->pos_rate_accum = 0.0f;
    float tilt_rate_rad = avg_tilt_rate_dps * DEG_TO_RAD;

    c->x = x_wheel + COM_HEIGHT_M * sinf(tilt_rad);
    float raw_v_com = raw_v_wheel + COM_HEIGHT_M * tilt_rate_rad * cosf(tilt_rad);

    float alpha = dtp / (dtp + 1.0f / VEL_FILTER_N);
    c->v_wheel += alpha * (raw_v_wheel - c->v_wheel);
    c->v += alpha * (raw_v_com - c->v);

    /* 5. Ước lượng gia tốc tịnh tiến bánh xe (lọc thông thấp tau = 60 ms độc lập dtp) cấp sang Kalman IMU */
    float raw_a_wheel = (c->v_wheel - c->v_wheel_prev) / dtp;
    c->v_wheel_prev = c->v_wheel;
    float alpha_acc = dtp / (dtp + 0.060f);
    c->a_wheel_filt += alpha_acc * (raw_a_wheel - c->a_wheel_filt);
    float a_imu_g = -(float)c->control_sign * (c->a_wheel_filt / GRAVITY_G);
    ICM20602_SetLinearAccel(c->imu, a_imu_g);

    /* 5. Tap-to-Step Anti-Overflow: kéo x_ref mượt về x_target trên nền Position-Hold PID thống nhất */
    if (fabsf(c->x - c->x_ref) > POS_RUNAWAY_M) {
        c->x_ref = c->x;
        c->x_target = c->x;
        c->v_ref = 0.0f;
        c->v_cmd = 0.0f;
        c->pid_pos.prev_error = 0.0f;
    }
    c->x_target = clampf(c->x_target, c->x - MOTION_STEP_MAX_LEAD_M, c->x + MOTION_STEP_MAX_LEAD_M);

    float prev_xr = c->x_ref;
    float ramp_v = (c->step_ramp_mps > 0.05f) ? c->step_ramp_mps : MOTION_STEP_RAMP_MED_MPS;
    float dist = c->x_target - c->x_ref;
    float abs_dist = fabsf(dist);
    float dv_dec_tick = MOTION_STEP_DECEL_MPS2 * dtp;

    if (abs_dist <= 0.002f && fabsf(c->v_ref) <= dv_dec_tick) {
        c->x_ref = c->x_target;
        c->v_ref = 0.0f;
    } else {
        float v_cap = sqrtf(2.0f * MOTION_STEP_DECEL_MPS2 * abs_dist);
        float v_step_cap = abs_dist / dtp;
        if (v_cap > ramp_v) v_cap = ramp_v;
        if (v_cap > v_step_cap) v_cap = v_step_cap;
        float v_des = (dist >= 0.0f) ? v_cap : -v_cap;

        bool accelerating = (fabsf(v_des) > fabsf(c->v_ref)) && ((v_des * c->v_ref) >= 0.0f);
        float a_lim = accelerating ? MOTION_STEP_ACCEL_MPS2 : MOTION_STEP_DECEL_MPS2;
        float dv_max = a_lim * dtp;
        c->v_ref += clampf(v_des - c->v_ref, -dv_max, dv_max);

        float next_xr = c->x_ref + c->v_ref * dtp;
        if (((c->x_target - c->x_ref) * (c->x_target - next_xr) < 0.0f) &&
            (fabsf(c->v_ref) <= dv_dec_tick * 1.5f)) {
            next_xr = c->x_target;
            c->v_ref = 0.0f;
        }
        float clamped_xr = clampf(next_xr, c->x - MOTION_TRACK_ERR_MAX, c->x + MOTION_TRACK_ERR_MAX);
        c->x_ref = clamped_xr;
        if (fabsf(clamped_xr - next_xr) > 1e-6f) {
            c->v_ref = (c->x_ref - prev_xr) / dtp;
        }
    }
    c->v_cmd = c->v_ref;
    bool step_moving = (fabsf(c->x_target - c->x_ref) > 0.004f) || (fabsf(c->v_ref) > 0.005f);
    c->was_moving = step_moving;
    c->vel_integral = 0.0f;
    if (step_moving) {
        c->brake_ticks = 40U; /* Giữ biên góc êm tối đa 0.8s sau khi kết thúc ramp để phanh không giật -5° */
    } else if (c->brake_ticks > 0U) {
        if (fabsf(c->v) <= MOTION_BRAKE_VEL_MPS) {
            c->brake_ticks = 0U;
        } else {
            c->brake_ticks--;
        }
    }

    /* PID giữ vị trí khối tâm bám x_ref (đóng băng Ki_pos khi |tilt| > POS_I_FREEZE_TILT_DEG).
     * Kẹp biên ±MOTION_STEP_TILT_MAX_DEG đối xứng quanh góc bù tĩnh i_bias để không bị kẹt biên
     * mất phanh khi sàn nghiêng hoặc lệch nhẹ ZERO, và không nhảy bậc thRef khi hết brake_ticks. */
    float th_min = -MAX_TARGET_ANGLE_DEG;
    float th_max = MAX_TARGET_ANGLE_DEG;
    if (step_moving || c->brake_ticks > 0U) {
        float i_bias = clampf(c->pid_pos.Ki * c->pid_pos.integral,
                              -MAX_TARGET_ANGLE_DEG, MAX_TARGET_ANGLE_DEG);
        th_min = clampf(i_bias - MOTION_STEP_TILT_MAX_DEG, -MAX_TARGET_ANGLE_DEG, MAX_TARGET_ANGLE_DEG);
        th_max = clampf(i_bias + MOTION_STEP_TILT_MAX_DEG, -MAX_TARGET_ANGLE_DEG, MAX_TARGET_ANGLE_DEG);
    }
    c->pid_pos.out_min = th_min;
    c->pid_pos.out_max = th_max;
    PID_SetTarget(&c->pid_pos, c->x_ref);
    float saved_pos_int = c->pid_pos.integral;
    float v_deriv = MOTION_STEP_VFF_RATIO * c->v_ref - c->v;
    float th = PID_ComputeWithDerivative(&c->pid_pos, c->x, v_deriv, dtp);
    if (fabsf(tilt_deg) > POS_I_FREEZE_TILT_DEG) {
        c->pid_pos.integral = saved_pos_int;
        th = clampf(c->pid_pos.Kp * (c->x_ref - c->x) + c->pid_pos.Ki * c->pid_pos.integral +
                    c->pid_pos.Kd * v_deriv, th_min, th_max);
    }
    c->theta_ref = clampf(th, th_min, th_max);
    if (th <= (th_min + 1e-4f) || th >= (th_max - 1e-4f)) {
        c->sat_flags |= CTRL_SAT_THETA_REF;
    }
    return true;
}

bool BalanceController_Update(BalanceController_t *c, float dt) {
    if (!c->armed || c->fault_latched) return false;

    uint32_t now_ms = HAL_GetTick();
    if (!c->imu->ready || c->imu->sample_age_ms > IMU_MAX_AGE_MS ||
        (now_ms - c->imu->last_sample_ms) > IMU_MAX_AGE_MS) {
        BalanceController_EmergencyStop(c, "IMU_FAULT");
        return false;
    }
    float angle = c->imu->pitch_kalman;
    float rate  = c->imu->gyro_rate_pitch;
    if (!isfinite(angle) || !isfinite(rate)) {
        BalanceController_EmergencyStop(c, "CONTROL_DATA");
        return false;
    }

    c->sat_flags = c->imu->last_read_fresh ? 0U : CTRL_SAT_IMU_PRED;

    /* Quy ước: θ > 0 = nghiêng về phía PWM dương (tiến) */
    float tilt      = -(float)c->control_sign * (angle - c->nominal_balance_angle);
    float tilt_rate = -(float)c->control_sign * rate;
    float tilt_err  = fabsf(tilt);

    /* === 1. AN TOÀN KHI NGÃ (> 35°): PWM = 0, STBY = LOW, CHỐT LỖI FALL_LATCH === */
    if (tilt_err > FALL_ANGLE_DEG) {
        BalanceController_EmergencyStop(c, "FALL_LATCH");
        return false;
    }

    /* === 1b. ARM_WAIT: đã ARM nhưng chỉ cấp lực khi xe dựng gần ZERO & đứng yên 100 ms === */
    if (c->arm_waiting) {
        if (tilt_err <= ARM_ENGAGE_DEG && fabsf(tilt_rate) <= ARM_ENGAGE_RATE_DPS) {
            if (c->engage_ticks < 255U) c->engage_ticks++;
        } else {
            c->engage_ticks = 0U;
        }
        if (c->engage_ticks >= ARM_ENGAGE_HOLD_TICKS) {
            c->arm_waiting = false;
            c->engage_ticks = 0U;
            c->softstart_ticks = 0U;
            PID_Reset(&c->pid_angle);
            reset_position(c);
            clear_motion(c);
            c->stall_grace = MOTOR_STALL_GRACE_TICKS;
            ICM20602_SetLinearAccel(c->imu, 0.0f);
            /* rơi xuống chạy cân bằng ngay trong chu kỳ này */
        } else {
            PID_Reset(&c->pid_angle);
            reset_position(c);
            clear_motion(c);
            c->output = 0.0f;
            c->reason = "ARM_WAIT";
            if (!Motor_SetSpeed(c->motor, 0, 0)) {
                BalanceController_EmergencyStop(c, "MOTOR_CUT");
                return false;
            }
            return true;
        }
    }

    /* Tự mở chốt giữ nút phòng khi mất byte nhả phím ('v'/'c') */
    if (c->fb_btn_held && (now_ms - c->last_speed_cmd_ms > MOTION_BTN_RELEASE_MS)) {
        c->fb_btn_held = false;
    }
    if (c->turn_btn_held && (now_ms - c->last_turn_cmd_ms > MOTION_BTN_RELEASE_MS)) {
        c->turn_btn_held = false;
    }

    /* === 2. VÒNG NGOÀI: VỊ TRÍ KHỐI TÂM & DI CHUYỂN (~50 Hz, cộng dồn dt & tilt_rate thực tế) === */
    if (c->encoder_enabled) {
        /* Làm mượt vận tốc trục bánh từ vòng 50 Hz lên 200 Hz (tau ~25 ms) cho bù Back-EMF */
        if (c->motor != NULL && c->motor->enc_ready) {
            c->v_wheel_fast += MOTION_EMF_FF_ALPHA * (c->v_wheel - c->v_wheel_fast);
        } else {
            c->v_wheel_fast = 0.0f;
        }
        c->pos_dt_accum += dt;
        c->pos_rate_accum += tilt_rate * dt;
        if (++c->pos_counter >= POS_LOOP_DIVIDER) {
            float dtp = c->pos_dt_accum;
            c->pos_counter = 0;
            c->pos_dt_accum = 0.0f;
            if (dtp >= 0.004f) {
                if (!position_and_motion_loop(c, dtp)) {
                    return false;
                }
            } else {
                c->pos_rate_accum = 0.0f;
            }
        }
    } else {
        /* Không có encoder hợp lệ -> chỉ giữ cân bằng góc (theta_ref = 0), không chạy hở */
        c->v_cmd = 0.0f;
        c->v_ref = 0.0f;
        c->theta_ref = 0.0f;
        c->x_wheel_fast_prev = 0.0f;
        c->v_wheel_fast = 0.0f;
        c->emf_ff_pwm = 0.0f;
        c->pos_rate_accum = 0.0f;
        ICM20602_SetLinearAccel(c->imu, 0.0f);
    }

    /* === 3. VÒNG TRONG: CÂN BẰNG GÓC PD (200 Hz / 5 ms) + BÙ BACK-EMF SAU DEADBAND === */
    c->theta_ref_filt += MOTION_THETA_LPF_ALPHA * (c->theta_ref - c->theta_ref_filt);
    c->reason = "BALANCE";
    int effective = c->motor->limit - c->motor->deadband;
    if (effective < 1) effective = 1;
    c->pid_angle.out_min = (float)-effective;
    c->pid_angle.out_max = (float)effective;
    if (c->pid_angle.Ki <= 1e-6f) {
        c->pid_angle.integral = 0.0f;
    }
    float angle_err = tilt - c->theta_ref_filt;
    float extra_p = 0.0f;
    if (DEFAULT_KP2_THRESH_DEG > 1e-4f && DEFAULT_KP2_MULT > 1.0f && fabsf(angle_err) > DEFAULT_KP2_THRESH_DEG) {
        float excess = fabsf(angle_err) - DEFAULT_KP2_THRESH_DEG;
        extra_p = (angle_err > 0.0f ? excess : -excess) * c->pid_angle.Kp * (DEFAULT_KP2_MULT - 1.0f);
    }
    PID_SetTarget(&c->pid_angle, 0.0f);
    float raw_pid = PID_ComputeWithDerivative(&c->pid_angle, -angle_err, tilt_rate, dt);
    if (extra_p != 0.0f) {
        float unclamped = c->pid_angle.Kp * angle_err + c->pid_angle.Ki * c->pid_angle.integral +
                          c->pid_angle.Kd * tilt_rate + extra_p;
        c->output = clampf(unclamped, (float)-effective, (float)effective);
    } else {
        c->output = raw_pid;
    }
#if SOFTSTART_TICKS > 0U
    /* Khởi động mềm sau khi bắt cân bằng: giới hạn PWM tăng dần */
    if (c->softstart_ticks < SOFTSTART_TICKS) {
        float s = SOFTSTART_MIN_SCALE +
                  (1.0f - SOFTSTART_MIN_SCALE) * ((float)c->softstart_ticks / (float)SOFTSTART_TICKS);
        float lim = s * (float)effective;
        c->output = clampf(c->output, -lim, lim);
        c->softstart_ticks++;
    }
#endif
    /* Bù Back-EMF theo vận tốc bánh thực đã lọc + vùng chết 3 cm/s:
     * - Đứng yên (|v_wheel| <= 3 cm/s) -> 0 tuyệt đối (không gây rung nền).
     * - Bắt đầu bấm W/S (v_wheel = 0) -> 0 (không đánh nhau với lực nghiêng mũi -> hết delay).
     * - Chạy nhanh & phanh dừng (|v_wheel| > 3 cm/s) -> giữ đủ lực bù Back-EMF chống bão hòa ngã ngửa. */
    float v_ff_excess = 0.0f;
    if (c->v_wheel_fast > MOTION_EMF_FF_DEADZONE_MPS) {
        v_ff_excess = c->v_wheel_fast - MOTION_EMF_FF_DEADZONE_MPS;
    } else if (c->v_wheel_fast < -MOTION_EMF_FF_DEADZONE_MPS) {
        v_ff_excess = c->v_wheel_fast + MOTION_EMF_FF_DEADZONE_MPS;
    }
    c->emf_ff_pwm = c->encoder_enabled
        ? clampf(MOTION_EMF_FF_PWM_PER_MPS * v_ff_excess,
                 -MOTION_EMF_FF_MAX_PWM, MOTION_EMF_FF_MAX_PWM)
        : 0.0f;

    if (fabsf(c->output) >= (float)(effective - 1)) {
        c->sat_flags |= CTRL_SAT_ANGLE_OUT;
        if (++c->sat_ticks >= SAT_RUNAWAY_TICKS) {
            BalanceController_EmergencyStop(c, "RUNAWAY_SAT");
            return false;
        }
    } else {
        c->sat_ticks = 0U;
    }
    if (c->pid_angle.Ki > 1e-6f && fabsf(c->pid_angle.integral) >= (ANGLE_INTEGRAL_LIMIT - 0.1f)) {
        c->sat_flags |= CTRL_SAT_ANGLE_INT;
    }

    /* === 4. KHÓA HƯỚNG ĐI THẲNG & RẼ TỪNG BƯỚC THEO GÓC GYRO Z (Balance-Priority Yaw Mixer) === */
    float yaw_rate_dps = isfinite(c->imu->gyro_rate_yaw)
        ? ((float)DEFAULT_YAW_SIGN * c->imu->gyro_rate_yaw)
        : 0.0f;

    if (fabsf(c->yaw_step_rem_deg) > 0.5f && (now_ms - c->yaw_step_start_ms > MOTION_STEP_YAW_TIMEOUT_MS)) {
        c->yaw_step_rem_deg = 0.0f;
        c->yaw_heading_err = 0.0f;
    }

    float yaw_cmd_dps = 0.0f;
    if (fabsf(c->yaw_step_rem_deg) > 1.5f) {
        float prev_rem = c->yaw_step_rem_deg;
        c->yaw_step_rem_deg -= yaw_rate_dps * dt;
        if ((prev_rem * c->yaw_step_rem_deg <= 0.0f) || (fabsf(c->yaw_step_rem_deg) <= 1.5f)) {
            c->yaw_step_rem_deg = 0.0f;
            c->yaw_heading_err = 0.0f;
        } else {
            float mag_dps = clampf(fabsf(c->yaw_step_rem_deg) * 3.0f, 45.0f, MOTION_TURN_RATE_DPS);
            yaw_cmd_dps = (c->yaw_step_rem_deg > 0.0f) ? mag_dps : -mag_dps;
        }
    }

    c->yaw_rate_ref += MOTION_TURN_LPF_ALPHA * (yaw_cmd_dps - c->yaw_rate_ref);
    if (fabsf(yaw_cmd_dps) < 0.5f && fabsf(c->yaw_rate_ref) < 0.5f) {
        c->yaw_rate_ref = 0.0f;
    }

    if (!c->was_moving && fabsf(c->yaw_step_rem_deg) <= 1.5f && !c->fb_btn_held && !c->turn_btn_held) {
        c->last_cmd = 'X';
    }

    float used_pwm = fabsf(c->output);
    float combined_pwm = fabsf(c->output + c->emf_ff_pwm);
    if (combined_pwm > used_pwm) used_pwm = combined_pwm;
    float headroom = (float)effective - used_pwm;
    if (headroom < 0.0f) headroom = 0.0f;

    float turn_req = 0.0f;
    float turn_eff = 0.0f;
    if (tilt_err <= MOTION_TURN_MAX_TILT_DEG) {
        bool turning = (fabsf(yaw_cmd_dps) > 0.5f) || (fabsf(c->yaw_rate_ref) > 1.5f);
        if (turning) {
            /* Đang bẻ lái A/D: bám tốc độ góc đặt yaw_rate_ref và làm mới mốc hướng đứng thẳng */
            c->yaw_heading_err = 0.0f;
            float yaw_err = c->yaw_rate_ref - yaw_rate_dps;
            turn_req = MOTION_YAW_FF * c->yaw_rate_ref + MOTION_KP_YAW_RATE * yaw_err;
            turn_req = clampf(turn_req, -MOTION_TURN_PWM, MOTION_TURN_PWM);
            turn_eff = clampf(turn_req, -headroom, headroom);
        } else {
            /* Đi thẳng W/S hoặc đứng yên: tích phân -yaw_rate_dps để khóa góc hướng & bù lệch 2 motor N20 */
            bool driving_straight = c->was_moving || (fabsf(c->v_cmd) > 0.001f);
            float deadzone = driving_straight ? 0.10f : MOTION_YAW_DEADZONE_DPS;
            float rate_for_int = (fabsf(yaw_rate_dps) > deadzone) ? yaw_rate_dps : 0.0f;
            float next_heading = clampf(c->yaw_heading_err - rate_for_int * dt,
                                        -MOTION_YAW_HEADING_LIM, MOTION_YAW_HEADING_LIM);
            float cand_turn = MOTION_KI_YAW_HEADING * next_heading - MOTION_KP_YAW_RATE * yaw_rate_dps;
            float max_turn = (headroom < MOTION_TURN_PWM) ? headroom : MOTION_TURN_PWM;
            if (!((cand_turn > max_turn && (-rate_for_int) > 0.0f) ||
                  (cand_turn < -max_turn && (-rate_for_int) < 0.0f))) {
                c->yaw_heading_err = next_heading;
            }
            turn_req = clampf(MOTION_KI_YAW_HEADING * c->yaw_heading_err - MOTION_KP_YAW_RATE * yaw_rate_dps,
                              -MOTION_TURN_PWM, MOTION_TURN_PWM);
            turn_eff = clampf(turn_req, -headroom, headroom);
        }
    } else if (fabsf(c->cmd_turn_pwm) > 1.0f) {
        c->sat_flags |= CTRL_SAT_TURN_CLIP;
    }

    if (fabsf(turn_req) > 1.0f && fabsf(turn_eff - turn_req) > 1.0f) {
        c->sat_flags |= CTRL_SAT_TURN_CLIP;
    }
    c->filtered_turn_pwm = turn_eff;

    int16_t pwm_left  = (int16_t)lroundf(c->output + turn_eff);
    int16_t pwm_right = (int16_t)lroundf(c->output - turn_eff);
    int16_t ff_pwm    = (int16_t)lroundf(c->emf_ff_pwm);
    c->last_pwm_left = pwm_left;
    c->last_pwm_right = pwm_right;
    {
        /* Theo dõi 200 Hz: chỉ coi là "đẩy liên tục" nếu PWM luôn >= ngưỡng và không đảo chiều */
        int8_t sl = (int8_t)((pwm_left > 0) - (pwm_left < 0));
        int8_t sr = (int8_t)((pwm_right > 0) - (pwm_right < 0));
        if (abs_i32(pwm_left) < MOTOR_STALL_PWM_THRESH || abs_i32(pwm_right) < MOTOR_STALL_PWM_THRESH ||
            sl != c->stall_sign_l || sr != c->stall_sign_r) {
            c->stall_break = true;
        }
        c->stall_sign_l = sl;
        c->stall_sign_r = sr;
    }
    if (!Motor_SetSpeedWithFeedforward(c->motor, pwm_left, pwm_right, ff_pwm)) {
        BalanceController_EmergencyStop(c, "MOTOR_CUT");
        return false;
    }
    return true;
}
