#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

/* Clock Tree & Peripheral Reference (STM32L476RG Nucleo-64):
 * - Clock Tree: HSI 16 MHz -> PLL (/1 *10 /2) => SYSCLK = HCLK = PCLK1 = PCLK2 = 80 MHz
 * - Timers:     TIM1 (APB2 = 80 MHz, PSC=7, ARR=999 -> 10 kHz PWM),
 *               TIM6 (APB1 = 80 MHz, PSC=7999, ARR=49 -> 200 Hz / 5 ms tick),
 *               TIM2 / TIM3 (Encoder mode TI12, 16-bit 0..65535)
 * - NVIC Priority (PriorityGroup 4, 0 = highest):
 *     SysTick: 0 | USART2_IRQn: 1 | LPUART1_IRQn: 1 | TIM6_DAC_IRQn: 2
 *
 * Pinout STM32L476RG Nucleo-64 + TB6612FNG + ICM-20602 (I2C1 @ 100 kHz, 0x68, CS->3V3, SA0->GND):
 * - IMU I2C1:       PB8 (SCL / D15), PB9 (SDA / D14)
 * - Motor PWM:      PA8 (TIM1_CH1 / Motor A), PA9 (TIM1_CH2 / Motor B)
 * - Motor Dir Left: PB4 (AIN1 / D5), PB5 (AIN2 / D4)
 * - Motor Dir Right:PB6 (BIN1 / D10), PA10 (BIN2 / D2)
 * - Motor Standby:  PC0 (STBY / A5)
 * - PB7:            Reserved LOW
 * - Encoder Left:   PA0 (TIM2_CH1 / A0), PA1 (TIM2_CH2 / A1)
 * - Encoder Right:  PA6 (TIM3_CH1 / D12), PA7 (TIM3_CH2 / D11)
 * - UART Debug:     PA2 (USART2_TX), PA3 (USART2_RX) @ 115200
 * - UART Aux/ESP32: PC1 (LPUART1_TX), PB10 (LPUART1_RX) @ 115200
 * - UI:             PC13 (B1 Blue Button), PA5 (LD2 Green LED) */

#define CONTROL_PERIOD_MS       5U     /* Ts = 0.005 s (200 Hz) - giống parameters.m */
#define CONTROL_WATCHDOG_MS   500U
#define MANUAL_TIMEOUT_MS    2000U
#define IWDG_TIMEOUT_MS      2000U     /* Independent Watchdog timeout (~2s, LSI 32kHz) */
#define B1_RELEASE_TIMEOUT_MS 5000U    /* Bounded wait for B1 button release */
#define IMU_RETRY_INTERVAL_MS 2000U    /* Rate-limit IMU auto-recovery attempts */

/* ======================================================================
 * CHỌN THUẬT TOÁN ĐIỀU KHIỂN:
 *   - CTRL_MODE_PID            (0): Cascade PID cổ điển
 *   - CTRL_MODE_ADRC           (1): ADRC + 3rd-order LESO siêu cứng
 *   - CTRL_MODE_HYBRID_ADRC_RL (2): Hybrid ADRC + Residual RL bù trễ & Deadband
 *   - CTRL_MODE_PPO_DIRECT     (3): Deep RL PPO trực tiếp (9D Temporal, 200 Hz)
 * ====================================================================== */
#define CTRL_MODE_PID             0
#define CTRL_MODE_ADRC            1
#define CTRL_MODE_HYBRID_ADRC_RL  2
#define CTRL_MODE_PPO_DIRECT      3

/* Mặc định chạy mạng nơ-ron PPO v3 7d_int trực tiếp (đã train trên Colab, step_60960) */
#define DEFAULT_CTRL_MODE         CTRL_MODE_PPO_DIRECT

/* Hệ số khuếch đại lực kéo & LPF chốt từ chạy thực nghiệm 185 s trên xe thật (02/12/2026):
 * DEAD = 85, RAMP = 90, BOOST = 1.00, LPF = 0.70, ZERO = 5.15° */
#define DEFAULT_PPO_BOOST         1.00f
#define DEFAULT_PPO_LPF_ALPHA     0.70f

/* ======================================================================
 * THÔNG SỐ CÂN BẰNG ĐỨNG YÊN TẠI CHỖ (x_ref = 0)
 * Quy đổi từ "di chuyển/parameters.m" + "robot_cascade_pid.slx"
 * (1 rad = 57.2958 độ)
 * ====================================================================== */

/* Góc an toàn & tự chờ dựng xe giống Project_Motion / Project_self_tuning:
 * - FALL_ANGLE_DEG = 35 độ (FALL_ANGLE = deg2rad(35) trong parameters.m)
 * - Dựng xe lại <= 18 độ thì tự động xóa trạng thái cũ và cân bằng tiếp. */
#define ARM_MAX_ANGLE_DEG      30.0f   /* Cho phép ARM ngay cả khi cầm tay hơi nghiêng */
#define ARM_MAX_RATE_DPS      120.0f   /* Cho phép ARM khi tay đang giữ xe */
#define FALL_ANGLE_DEG         35.0f   /* Ngưỡng ngắt khi xe đổ hẳn (> 35 độ) */
#define FALL_RESUME_DEG        18.0f   /* Tự động cân bằng lại ngay khi dựng xe <= 18 độ */

/* Công suất & Bù vùng chết động cơ (PWM_MAX = 1000, TIM1 ARR = 999) */
#define DEFAULT_PWM_LIMIT     999
#define ABSOLUTE_PWM_LIMIT    999
#define MANUAL_MAX_PWM        999
#define DEFAULT_DEADBAND        85     /* Chỉnh trực tiếp bằng lệnh DEAD (0..250); chốt 85 từ run 185 s */
#define MOTOR_DEADBAND_RAMP    90      /* Chỉnh trực tiếp bằng lệnh RAMP (1..100) */

/* ---------------- VÒNG TRONG: PID GÓC (PID Controller1) ----------------
 * Simulink: Kp = 3200, Ki = 400, Kd = 220 (PWM/rad)
 *   Kp = 3200 / 57.2958 = 55.85 PWM/độ
 *   Ki =  400 / 57.2958 =  6.98 PWM/(độ.s)
 *   Kd =  220 / 57.2958 =  3.84 PWM/(độ/s) */
#define DEFAULT_KP             55.85f
#define DEFAULT_KI              6.98f
#define DEFAULT_KD              3.84f
#define ANGLE_INTEGRAL_LIMIT   40.0f   /* Chống bão hòa tích phân (Anti-windup) */
#define DEFAULT_ZERO_DEG        5.15f
#define DEFAULT_CONTROL_SIGN   -1
#define DEFAULT_LEFT_SIGN      -1
#define DEFAULT_RIGHT_SIGN     -1

/* ---------------- VÒNG NGOÀI: PID GIỮ VỊ TRÍ ĐỨNG YÊN (x_ref = 0) ----------------
 * Simulink: Kp_pos = 0.035 rad/m, Ki_pos = 0.0002 rad/(m.s), Kd_pos = 0.055 rad/(m/s)
 *   Kp_pos = 0.035  * 57.2958 = 2.005  độ/m
 *   Ki_pos = 0.0002 * 57.2958 = 0.0115 độ/(m.s)
 *   Kd_pos = 0.055  * 57.2958 = 3.151  độ/(m/s)
 * Đầu ra = góc nghiêng tham chiếu θ_ref, bão hòa ±8 độ (MAX_TARGET_ANGLE). */
#define DEFAULT_KP_POS          2.005f
#define DEFAULT_KI_POS          0.0115f
#define DEFAULT_KD_POS          3.151f
#define MAX_TARGET_ANGLE_DEG    8.0f
#define POS_INTEGRAL_LIMIT     50.0f
#define POS_LOOP_DIVIDER        4U     /* Vòng vị trí chạy 50 Hz (20 ms) */
#define VEL_FILTER_N           24.0f   /* Đồng bộ vel_filter_n = 24 trong configs/real_6v_cad_v3.yaml */
#define POS_RUNAWAY_M           0.60f  /* Nếu xe bị nhấc đi xa > 0.6m thì lấy chỗ mới làm gốc 0 */

/* ---------------- ENCODER & BÁNH XE ----------------
 * r = 0.022 m (bánh D = 44 mm) theo đo đạc thực tế.
 * DEFAULT_ENC_CPR = số xung (đã x4) trên 1 vòng bánh xe (1:50 -> 7*4*50 = 1400). */
#define WHEEL_RADIUS_M          0.022f
#define DEFAULT_ENC_CPR      1400.0f
/* Mặc định bật ENC = 1 (Cascade PID giữ xe đứng yên tại chỗ x_ref = 0).
 * Nếu chưa cắm dây xung Encoder (xung = 0), vòng ngoài tự động bằng 0 và chạy cân bằng góc bình thường. */
#define DEFAULT_ENC_ENABLE      1
#define DEFAULT_ENC_LEFT_SIGN   1
#define DEFAULT_ENC_RIGHT_SIGN -1

/* ---------------- CẤU HÌNH ICM-20602 & KALMAN CHỐNG LỆCH GIA TỐC ----------------
 *   1 = Trục Y: atan2(-ax, az); 0 = Trục X: atan2(ay, az)
 *   - ICM-20602 DLPF Gyro = 2 (92 Hz / 3.9 ms) & DLPF Accel = 3 (44.8 Hz)
 *   - I2C1 @ 100 kHz (0x30955763) + bộ lọc số DNF = 10 (125 ns) chống xung nhiễu EMI dây Dupont. */
#define IMU_TILT_AXIS            1
#define ICM20602_GYRO_DLPF_CFG   2U     /* Thanh ghi 0x1A: 2 = 92 Hz / 3.9 ms */
#define ICM20602_ACCEL_DLPF_CFG  3U     /* Thanh ghi 0x1D: 3 = 44.8 Hz */
#define GYRO_LPF_ALPHA          0.55f   /* Đồng bộ gyro_lpf_alpha = 0.55 trong configs/real_6v_cad_v3.yaml */
/* Offset gyro cố định (LSB @ +-500 dps, 65.5 LSB/(deg/s)) đo tĩnh 12000 mẫu [90,150)s @ 29.39°C.
 * Chỉ trừ 1 lần trong ICM20602_ReadData(); kalman.bias = 0 sẽ tự hấp thụ trôi nhiệt dư. */
#define IMU_USE_FIXED_GYRO_BIAS  1
#define IMU_GYRO_X_OFFSET_LSB  (-8.784917f)
#define IMU_GYRO_Y_OFFSET_LSB   (21.700750f)
#define IMU_GYRO_Z_OFFSET_LSB  (-14.417417f)
#define IMU_I2C_TIMING          0x30955763U /* 100 kHz @ PCLK1=80MHz, DNF=10 */
#define IMU_I2C_DNF             10U         /* Bộ lọc số chống xung nhiễu EMI 125 ns */
#define IMU_IO_TIMEOUT_MS       10U         /* Timeout I2C lúc Init/Calib */
#define IMU_RUNTIME_TIMEOUT_US 2200U        /* Giới hạn cứng 2.2 ms (DWT) khi đọc IMU ở vòng 200 Hz */
#define IMU_RETRY_BUDGET_US    1800U        /* Chỉ thử đọc lại nếu lần 1 lỗi nhanh + recover < 1.8 ms */
#define IMU_MAX_CONSEC_MISS     6U          /* Tối đa 6 chu kỳ (30 ms) dự đoán liên tiếp khi mất mẫu mới */
#define IMU_MAX_AGE_MS         35U          /* Tuổi mẫu IMU tươi tối đa 35 ms -> quá hạn cắt motor ngay */
#define IMU_CALIB_SAMPLES     300U          /* Calib ~0.6 giây (300 mẫu) kèm kiểm tra đứng yên (IMU_MOVING) */
#define IMU_CALIB_MAX_GYRO_SPREAD_DPS 6.0f  /* Chặn calib nếu gyro dao động > 6 dps */
#define IMU_CALIB_MAX_ACC_SPREAD_G    0.15f /* Chặn calib nếu gia tốc dao động > 0.15g */
#define IMU_CALIB_MAX_BIAS_DPS        8.0f  /* Sai lệch tĩnh gyro hợp lệ tối đa +-8 dps */
#define IMU_MAX_LIN_ACC_G       0.25f       /* Giới hạn bù gia tốc ngang bánh xe đưa vào Kalman [g] */
#define IMU_KALMAN_R_BASE       0.03f       /* Hiệp phương sai nhiễu đo góc gia tốc kế khi đứng yên */
#define IMU_KALMAN_R_LIN_SCALE 40.0f        /* Hệ số tăng R thích nghi khi xe tăng tốc / phanh */
#define IMU_KALMAN_R_NORM_SCALE 20.0f       /* Hệ số tăng R thích nghi khi |norm - 1g| lệch 0 */
#define IMU_BIAS_FREEZE_ACC_G   0.065f      /* Khóa cập nhật bias gyro khi |a_lin| > 0.065g */
#define IMU_BIAS_FREEZE_NORM_G  0.10f       /* Khóa cập nhật bias gyro khi |norm - 1g| > 0.10g */

#endif
