#include "balance_controller.h"
#include "board_config.h"
#include <math.h>
#include <string.h>

#define TWO_PI    6.28318531f
#define GRAVITY_G 9.80665f

/* Đặt lại gốc vị trí đứng yên (x = 0 tại chỗ hiện tại) */
static void reset_position(BalanceController_t *c) {
    Motor_ResetEncoders(c->motor);
    c->x = c->x_prev = 0.0f;
    c->v = c->v_prev = 0.0f;
    c->a_wheel_filt = 0.0f;
    c->theta_ref = 0.0f;
    c->pos_counter = 0;
    c->enc_corr_left = 0;
    c->enc_corr_right = 0;
    c->rl_sb3.pos_int = 0.0f;
    if (c->imu != NULL) {
        ICM20602_SetLinearAccel(c->imu, 0.0f);
    }
    PID_Reset(&c->pid_pos);
    PID_SetTarget(&c->pid_pos, 0.0f);
}

void BalanceController_Init(BalanceController_t *c, ICM20602_t *imu, Motor_System_t *motor) {
    memset(c, 0, sizeof(*c));
    c->imu = imu;
    c->motor = motor;
    c->nominal_balance_angle = DEFAULT_ZERO_DEG;
    c->control_sign = DEFAULT_CONTROL_SIGN;
    c->reason = "STOP";
    c->encoder_enabled = (DEFAULT_ENC_ENABLE != 0 && motor != NULL && motor->enc_ready);
    c->enc_cpr = DEFAULT_ENC_CPR;
    c->ctrl_mode = DEFAULT_CTRL_MODE;
    c->ppo_boost = DEFAULT_PPO_BOOST;
    c->ppo_lpf_alpha = DEFAULT_PPO_LPF_ALPHA;
    ADRC_Init(&c->adrc, 0.0f);
    RL_SB3_Init(&c->rl_sb3);

    /* Vòng trong (PID Controller1 trong Simulink): điều khiển góc nghiêng */
    PID_Init(&c->pid_angle, DEFAULT_KP, DEFAULT_KI, DEFAULT_KD,
             -(float)motor->limit, (float)motor->limit, ANGLE_INTEGRAL_LIMIT);

    /* Vòng ngoài (PID Controller trong Simulink): giữ vị trí đứng yên x_ref = 0, bão hòa ±8° */
    PID_Init(&c->pid_pos, DEFAULT_KP_POS, DEFAULT_KI_POS, DEFAULT_KD_POS,
             -MAX_TARGET_ANGLE_DEG, MAX_TARGET_ANGLE_DEG, POS_INTEGRAL_LIMIT);
}

void BalanceController_EmergencyStop(BalanceController_t *c, const char *reason) {
    Motor_Stop(c->motor);
    c->armed = false;
    c->fall_waiting = false;
    c->output = 0.0f;
    c->u_prev1 = 0.0f;
    c->u_prev2 = 0.0f;
    c->reason = reason;
    PID_Reset(&c->pid_angle);
    reset_position(c);
    RL_SB3_Init(&c->rl_sb3);
}

bool BalanceController_Arm(BalanceController_t *c) {
    uint32_t now_ms = HAL_GetTick();
    if (!c->imu->ready || !c->imu->last_read_fresh ||
        c->imu->sample_age_ms > IMU_MAX_AGE_MS ||
        (now_ms - c->imu->last_sample_ms) > IMU_MAX_AGE_MS ||
        !isfinite(c->imu->pitch_kalman) || !isfinite(c->imu->gyro_rate_pitch) ||
        !c->motor->ready) {
        return false;
    }

    PID_Reset(&c->pid_angle);
    reset_position(c);

    /* Khởi tạo lại trạng thái ADRC và RL History Buffer */
    float init_tilt = -(float)c->control_sign * (c->imu->pitch_kalman - c->nominal_balance_angle);
    ADRC_Init(&c->adrc, init_tilt);
    RL_SB3_Init(&c->rl_sb3);
    c->u_prev1 = 0.0f;
    c->u_prev2 = 0.0f;
    c->prev_tilt = init_tilt;
    c->prev_tilt_rate = 0.0f;
    c->prev_x = 0.0f;
    c->prev_v = 0.0f;
    c->delta_u_rl = 0.0f;
    c->z3_disturbance = 0.0f;
    c->last_rl_step_us = 0.0f;
    c->max_rl_step_us = 0.0f;
    c->output = 0.0f;

    float tilt_err = fabsf(c->imu->pitch_kalman - c->nominal_balance_angle);
    /* Nếu lúc ARM xe đang nằm nghiêng (> FALL_RESUME_DEG), kéo STBY=LOW chờ dựng thẳng (FALL_WAIT) */
    c->fall_waiting = (tilt_err > FALL_RESUME_DEG || fabsf(c->imu->gyro_rate_pitch) > ARM_MAX_RATE_DPS);
    if (c->fall_waiting) {
        Motor_Stop(c->motor);
        c->armed = true;
        c->reason = "FALL_WAIT";
        return true;
    }
    c->armed = Motor_Enable(c->motor);
    c->reason = !c->armed ? "PWM_ERROR" : "BALANCE";
    return c->armed;
}

void BalanceController_SetPositionLoop(BalanceController_t *c, bool enable) {
    reset_position(c);
    c->encoder_enabled = enable && c->motor->enc_ready;
}

/* Vòng ngoài giữ vị trí đứng yên (x_ref = 0), chạy 50 Hz (mỗi 20 ms) */
static void position_hold_loop(BalanceController_t *c, float dtp) {
    /* 1. Đổi xung encoder sang mét: x = (số vòng trung bình) * 2πr
     *    Luôn lấy trung bình 2 bánh để tránh nhảy vọt x gấp đôi và vọt V khi một bánh đi qua điểm 0 lúc xe xoay nhẹ. */
    float l_tot = (float)c->motor->enc_left_total;
    float r_tot = (float)c->motor->enc_right_total;
    float counts = 0.5f * (l_tot + r_tot);
    float cpr = (c->enc_cpr > 1.0f) ? c->enc_cpr : DEFAULT_ENC_CPR;
    c->x = counts / cpr * TWO_PI * WHEEL_RADIUS_M;

    /* 2. Vận tốc qua bộ lọc đạo hàm bậc 1 (N = 24 như cấu hình ICM-20602 / Sim-to-Real) */
    float raw_v = (c->x - c->x_prev) / dtp;
    c->x_prev = c->x;
    float alpha = dtp / (dtp + 1.0f / VEL_FILTER_N);
    c->v += alpha * (raw_v - c->v);

    /* Bù gia tốc ngang bánh xe (lọc thông thấp tau = 60 ms) cho Kalman ICM-20602 */
    float raw_a = (c->v - c->v_prev) / dtp;
    c->v_prev = c->v;
    float alpha_acc = dtp / (dtp + 0.060f);
    c->a_wheel_filt += alpha_acc * (raw_a - c->a_wheel_filt);
    if (c->imu != NULL) {
        float a_imu_g = -(float)c->control_sign * (c->a_wheel_filt / GRAVITY_G);
        ICM20602_SetLinearAccel(c->imu, a_imu_g);
    }

    /* 3. Nếu người dùng nhấc/đẩy xe đi xa quá POS_RUNAWAY_M -> lấy vị trí mới làm điểm đứng yên */
    if (fabsf(c->x) > POS_RUNAWAY_M) {
        reset_position(c);
        return;
    }

    /* 4. PID giữ vị trí tại x_ref = 0:
     *    θ_ref = Kp_pos*(0 - x) + Ki_pos*∫(0 - x)dt + Kd_pos*(0 - v), bão hòa ±8° */
    PID_SetTarget(&c->pid_pos, 0.0f);
    c->theta_ref = PID_ComputeWithDerivative(&c->pid_pos, c->x, -c->v, dtp);
}

bool BalanceController_Update(BalanceController_t *c, float dt) {
    if (!c->armed) return false;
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

    /* Quy về quy ước của mô hình di chuyển: θ > 0 = nghiêng về phía PWM dương. */
    float tilt      = -(float)c->control_sign * (angle - c->nominal_balance_angle);
    float tilt_rate = -(float)c->control_sign * rate;
    float tilt_err  = fabsf(tilt);

    /* === 1. NGÃ (> 35°) -> kéo STBY=LOW; dựng thẳng lại (<= 18°) -> bật lại và cân bằng tiếp === */
    if (!c->fall_waiting && tilt_err > FALL_ANGLE_DEG) {
        c->fall_waiting = true;
        Motor_Stop(c->motor);
    }
    if (c->fall_waiting) {
        if (tilt_err <= FALL_RESUME_DEG && fabsf(rate) <= ARM_MAX_RATE_DPS) {
            c->fall_waiting = false;
            PID_Reset(&c->pid_angle);
            reset_position(c);
            ADRC_Init(&c->adrc, tilt);
            RL_SB3_Init(&c->rl_sb3);
            c->u_prev1 = 0.0f;
            c->u_prev2 = 0.0f;
            c->prev_tilt = tilt;
            c->prev_tilt_rate = tilt_rate;
            c->prev_x = 0.0f;
            c->prev_v = 0.0f;
            c->delta_u_rl = 0.0f;
            c->z3_disturbance = 0.0f;
            c->output = 0.0f;
            if (!Motor_Enable(c->motor)) {
                BalanceController_EmergencyStop(c, "PWM_ERROR");
                return false;
            }
        } else {
            Motor_Stop(c->motor);
            PID_Reset(&c->pid_angle);
            reset_position(c);
            ADRC_Init(&c->adrc, tilt);
            RL_SB3_Init(&c->rl_sb3);
            c->u_prev1 = 0.0f;
            c->u_prev2 = 0.0f;
            c->output = 0.0f;
            c->last_rl_step_us = 0.0f;
            c->reason = "FALL_WAIT";
            return true;
        }
    }

    /* === 2. VÒNG NGOÀI: GIỮ ĐỨNG YÊN TẠI CHỖ (x_ref = 0, chỉ khi ENC 1) === */
    if (c->encoder_enabled) {
        /* Tự động đồng bộ chiều đếm Encoder (EDIR) theo chiều lực kéo PWM thực tế
         * nếu người dùng cắm ngược thứ tự 2 dây pha A/B (C1/C2) của Encoder */
        if (fabsf(c->output) > 200.0f) {
            int32_t dir = (c->output > 0.0f) ? 1 : -1;
            c->enc_corr_left += dir * (int32_t)c->motor->enc_left_delta;
            c->enc_corr_right += dir * (int32_t)c->motor->enc_right_delta;
            if (c->enc_corr_left > 200) c->enc_corr_left = 200;
            else if (c->enc_corr_left < -200) {
                c->motor->enc_left_sign = (int8_t)(-c->motor->enc_left_sign);
                c->motor->enc_left_total = -c->motor->enc_left_total;
                c->enc_corr_left = 0;
            }
            if (c->enc_corr_right > 200) c->enc_corr_right = 200;
            else if (c->enc_corr_right < -200) {
                c->motor->enc_right_sign = (int8_t)(-c->motor->enc_right_sign);
                c->motor->enc_right_total = -c->motor->enc_right_total;
                c->enc_corr_right = 0;
            }
        } else {
            c->enc_corr_left = (c->enc_corr_left * 15) / 16;
            c->enc_corr_right = (c->enc_corr_right * 15) / 16;
        }

        if (++c->pos_counter >= POS_LOOP_DIVIDER) {
            c->pos_counter = 0;
            position_hold_loop(c, dt * (float)POS_LOOP_DIVIDER);
        }
    } else {
        c->theta_ref = 0.0f;
    }

    /* === 3. VÒNG TRONG: ĐIỀU KHIỂN CÂN BẰNG GÓC (200 Hz / 5 ms) === */
    c->reason = "BALANCE";

    if (c->ctrl_mode == CTRL_MODE_HYBRID_ADRC_RL || c->ctrl_mode == CTRL_MODE_ADRC) {
        /* BỘ ĐIỀU KHIỂN ADRC + 3RD-ORDER LESO SIÊU CỨNG */
        float pos_in = c->encoder_enabled ? c->x : 0.0f;
        float vel_in = c->encoder_enabled ? c->v : 0.0f;
        float u_adrc = ADRC_Step(&c->adrc, tilt, pos_in, vel_in);
        c->z3_disturbance = c->adrc.z3;

        float u_final = u_adrc;

        /* MẠNG DEEP RESIDUAL RL BÙ TRỄ PHA & DEAD-BAND (NẾU BẬT CHẾ ĐỘ HYBRID) */
        if (c->ctrl_mode == CTRL_MODE_HYBRID_ADRC_RL) {
            float obs[RL_INPUT_DIM];
            obs[0] = tilt / 30.0f;
            obs[1] = tilt_rate / 150.0f;
            obs[2] = c->x / 0.5f;
            obs[3] = c->v / 1.5f;
            obs[4] = c->u_prev1 / 999.0f;
            obs[5] = (tilt - c->prev_tilt) / 5.0f;
            obs[6] = (tilt_rate - c->prev_tilt_rate) / 20.0f;
            obs[7] = (c->x - c->prev_x) / 0.05f;
            obs[8] = (c->v - c->prev_v) / 0.1f;
            obs[9] = c->u_prev2 / 999.0f;

            c->prev_tilt = tilt;
            c->prev_tilt_rate = tilt_rate;
            c->prev_x = c->x;
            c->prev_v = c->v;
            c->u_prev2 = c->u_prev1;

            c->delta_u_rl = RL_Predict_Residual(obs);
            u_final += c->delta_u_rl;
        }

        /* Giới hạn an toàn PWM */
        if (u_final > (float)c->motor->limit)  u_final = (float)c->motor->limit;
        if (u_final < -(float)c->motor->limit) u_final = -(float)c->motor->limit;

        c->u_prev1 = u_final;
        c->output = u_final;
    } else if (c->ctrl_mode == CTRL_MODE_PPO_DIRECT) {
        /* BỘ ĐIỀU KHIỂN RL PPO v3 TRỰC TIẾP (7D_INT OBSERVATION, 200 Hz) */
        /* Quy đổi góc và vận tốc góc sang SI chuẩn: Radian và Rad/s */
        float theta_rad = tilt * 0.0174532925f;
        float dtheta_rad = tilt_rate * 0.0174532925f;
        float pos_in = c->encoder_enabled ? c->x : 0.0f;
        float vel_in = c->encoder_enabled ? c->v : 0.0f;

#ifndef UNIT_TEST
        uint32_t t_rl_start = DWT->CYCCNT;
        float rl_out = RL_SB3_Step(&c->rl_sb3, theta_rad, dtheta_rad, pos_in, vel_in);
        uint32_t t_rl_end = DWT->CYCCNT;
        float rl_us = (float)(t_rl_end - t_rl_start) / ((float)SystemCoreClock / 1000000.0f);
        c->last_rl_step_us = rl_us;
        if (rl_us > c->max_rl_step_us) c->max_rl_step_us = rl_us;
#else
        float rl_out = RL_SB3_Step(&c->rl_sb3, theta_rad, dtheta_rad, pos_in, vel_in);
        c->last_rl_step_us = 0.0f;
#endif
        float u_raw = rl_out * c->ppo_boost;

        /* Bộ lọc thông thấp LPF đồng bộ configs/real_6v_cad_v3.yaml (mặc định 0.50) */
        float u_ppo = c->ppo_lpf_alpha * u_raw + (1.0f - c->ppo_lpf_alpha) * c->u_prev1;

        /* Giới hạn an toàn PWM */
        if (u_ppo > (float)c->motor->limit)  u_ppo = (float)c->motor->limit;
        if (u_ppo < -(float)c->motor->limit) u_ppo = -(float)c->motor->limit;

        c->u_prev1 = u_ppo;
        c->output = u_ppo;
    } else {
        /* BẢN CASCADE PID CỔ ĐIỂN DỰ PHÒNG */
        int effective = c->motor->limit - c->motor->deadband;
        if (effective < 1) effective = 1;
        c->pid_angle.out_min = (float)-effective;
        c->pid_angle.out_max = (float)effective;
        PID_SetTarget(&c->pid_angle, 0.0f);
        c->output = PID_ComputeWithDerivative(&c->pid_angle, c->theta_ref - tilt, tilt_rate, dt);
    }

    int16_t pwm = (int16_t)lroundf(c->output);
    bool ok = Motor_SetSpeed(c->motor, pwm, pwm);
    if (!ok) {
        BalanceController_EmergencyStop(c, "MOTOR_CUT");
        return false;
    }
    return true;
}

void BalanceController_SetMode(BalanceController_t *c, uint8_t mode) {
    c->ctrl_mode = mode;
    RL_SB3_Init(&c->rl_sb3);
    c->u_prev1 = 0.0f;
    c->u_prev2 = 0.0f;
}
