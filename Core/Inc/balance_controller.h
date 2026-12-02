#ifndef BALANCE_CONTROLLER_H_
#define BALANCE_CONTROLLER_H_
#include "icm20602.h"
#include "motor.h"
#include "pid.h"
#include "adrc_controller_stm32.h"
#include "rl_controller_stm32.h"
#include "rl_sb3_stm32.h"

/* Cấu trúc Cascade PID cân bằng đứng yên tại chỗ (x_ref = 0):
 *
 *  x_ref=0 ─►(+)─► PID vị trí ─► θ_ref (±8°) ─►(+)─► PID góc ─► PWM ─► 2 Bánh
 *            (-)                                (-)
 *             ▲ x (encoder)                      ▲ θ (ICM-20602)
 */
typedef struct {
    ICM20602_t *imu;
    Motor_System_t *motor;
    PID_t pid_angle;            /* Vòng trong: góc (PWM/độ) */
    PID_t pid_pos;              /* Vòng ngoài: giữ vị trí đứng yên x = 0 (độ/m) */
    float nominal_balance_angle, output;
    int8_t control_sign;
    bool armed;
    bool fall_waiting;
    bool encoder_enabled;       /* ENC 0: chỉ cân bằng góc; ENC 1: giữ đứng yên tại x = 0 */
    const char *reason;

    /* Biến trạng thái giữ vị trí (x_ref = 0) */
    float enc_cpr;              /* Số xung / vòng bánh (đã x4) */
    float x;                    /* Độ lệch vị trí so với điểm đứng yên [m] */
    float v;                    /* Vận tốc đã lọc [m/s] */
    float x_prev;
    float v_prev;               /* Vận tốc vòng ngoài chu kỳ trước [m/s] */
    float a_wheel_filt;         /* Gia tốc ngang lọc mượt [m/s^2] gửi sang Kalman ICM-20602 */
    float theta_ref;            /* Góc nghiêng bù giữ vị trí [độ] */
    uint8_t pos_counter;
    int32_t enc_corr_left;      /* Bộ đếm tự đồng bộ chiều encoder trái */
    int32_t enc_corr_right;     /* Bộ đếm tự đồng bộ chiều encoder phải */

    /* Thuật toán điều khiển cao cấp (ADRC + Residual RL + PPO Direct RL) */
    uint8_t ctrl_mode;          /* 0: PID, 1: ADRC, 2: Hybrid ADRC+RL, 3: PPO Direct RL */
    ADRC_State_t adrc;          /* Trạng thái bộ quan sát 3rd LESO */
    RL_SB3_Controller_t rl_sb3; /* Trạng thái mạng nơ-ron PPO v3 (7d_int) trực tiếp */
    float ppo_boost;            /* Hệ số nhân lực kéo RL (mặc định 1.00) */
    float ppo_lpf_alpha;        /* Hệ số lọc LPF đầu ra RL (mặc định 0.50) */
    float u_prev1;              /* Lệnh PWM chu kỳ t-1 */
    float u_prev2;              /* Lệnh PWM chu kỳ t-2 */
    float prev_tilt;            /* Góc nghiêng chu kỳ trước */
    float prev_tilt_rate;       /* Vận tốc góc chu kỳ trước */
    float prev_x;               /* Vị trí chu kỳ trước */
    float prev_v;               /* Vận tốc chu kỳ trước */
    float delta_u_rl;           /* Bù vi sai từ mạng RL */
    float z3_disturbance;      /* Ngoại lực ước lượng thời gian thực từ LESO */
    float last_rl_step_us;     /* Thời gian thực thi riêng RL_SB3_Step() [us] */
    float max_rl_step_us;      /* Thời gian cực đại của RL_SB3_Step() [us] */
} BalanceController_t;

void BalanceController_Init(BalanceController_t *, ICM20602_t *, Motor_System_t *);
void BalanceController_EmergencyStop(BalanceController_t *, const char *reason);
bool BalanceController_Arm(BalanceController_t *);
bool BalanceController_Update(BalanceController_t *, float dt);
void BalanceController_SetPositionLoop(BalanceController_t *, bool enable);
void BalanceController_SetMode(BalanceController_t *, uint8_t mode);

#endif
