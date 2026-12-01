#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include <stdint.h>
#include <stdbool.h>

/* ======================================================================
 * SƠ ĐỒ ĐẤU DÂY PHẦN CỨNG: STM32L476RG Nucleo-64 + TB6612FNG + ICM-20602 + ESP32-C6
 *
 * 1. IMU ICM-20602 (I2C1 @ 100 kHz, Timing = 0x30955763, DNF = 10, địa chỉ 0x68):
 *    - VCC: 3V3 (hoặc 5V qua ổn áp trên module)
 *    - GND: GND
 *    - CS:  3V3 (khóa cứng chế độ I2C)
 *    - SA0: GND (cố định địa chỉ 0x68)
 *    - SCL: PB8 (D15) - AF4 Open-Drain + Pull-up
 *    - SDA: PB9 (D14) - AF4 Open-Drain + Pull-up
 *
 * 2. ĐỘNG CƠ TB6612FNG (PWM TIM1 @ 10 kHz, ARR = 999):
 *    - STBY: PC0 (A5)
 *    - PWMA (Bánh Trái): PA8 (D7)  - TIM1_CH1
 *    - PWMB (Bánh Phải): PA9 (D8)  - TIM1_CH2
 *    - AIN1 (Trái):      PB4 (D5)
 *    - AIN2 (Trái):      PB5 (D4)
 *    - BIN1 (Phải):      PB6 (D10)
 *    - BIN2 (Phải):      PA10 (D2)
 *    - PB7:              Reserved LOW (không dùng cho motor)
 *
 * 3. ENCODER GA12-N20 (Quadrature x4, tỉ số truyền 1:50 -> 1400 CPR):
 *    - Bánh Trái (TIM2): PA0 (A0 / CH1), PA1 (A1 / CH2) - Pull-up
 *    - Bánh Phải (TIM3): PA6 (D12 / CH1), PA7 (D11 / CH2) - Pull-up
 *
 * 4. UART GIAO TIẾP ESP32-C6 (Song song 115200 8N1, RX Interrupt Ring Buffer, Pull-up):
 *    - USART2:  PA3 (D0 / RX <- ESP32 GPIO18 TX), PA2 (D1 / TX -> ESP32 GPIO17 RX)
 *    - LPUART1: PB10 (D6 / RX <- ESP32 GPIO18 TX), PC1 (A4 / TX -> ESP32 GPIO17 RX)
 *      (Dùng D6/A4 mặc định trên Nucleo-L476RG vì D0/D1 có thể hở cầu chì SB62/SB63)
 *
 * 5. GIAO DIỆN BOARD:
 *    - Nút nhấn B1: PC13 (Nhấn giữ > 50 ms -> cắt motor ngay, calib IMU & xóa chốt lỗi)
 *    - Đèn LED LD2: PA5  (Sáng = BALANCE, Nháy 200ms = FALL_WAIT, Tắt = Lỗi/Chốt an toàn)
 * ====================================================================== */

#define CONTROL_PERIOD_MS       5U     /* Chu kỳ vòng trong 200 Hz (TIM6 5 ms) */
#define CONTROL_WATCHDOG_MS   500U
#define CONTROL_ISR_WATCHDOG_TICKS 6U  /* Ngắt TIM6 tự cắt STBY/PWM nếu vòng chính trễ >= 30 ms */
#define CONTROL_MAX_MISSED_TICKS   3U  /* Chốt lỗi DEADLINE_ERR nếu bỏ lỡ >= 3 chu kỳ 5 ms */
#define CONTROL_MAX_DT_S       0.020f  /* Không cho tiếp tục điều khiển nếu dt > 20 ms */
#define IWDG_TIMEOUT_MS       500U     /* Hardware Watchdog IWDG tự reset MCU nếu treo > 500 ms */
#define MANUAL_TIMEOUT_MS    2000U

/* ======================================================================
 * THÔNG SỐ CÂN BẰNG & DI CHUYỂN CASCADE PID
 * ====================================================================== */

/* Góc an toàn (Fail-Safe nghiêm ngặt — KHÔNG tự ARM sau reset/ngã):
 * - Khởi động / Calib / bấm B1 -> luôn giữ DISARMED (PWM=0, STBY=LOW)
 * - Lệnh 'r' tường minh + IMU mới + |tilt| <= 30° -> ARMED nhưng vào ARM_WAIT (PWM = 0)
 * - ARM_WAIT: chỉ cấp lực khi xe dựng gần ZERO (|tilt| <= ARM_ENGAGE_DEG, |rate| <= ARM_ENGAGE_RATE_DPS)
 *   liên tục ARM_ENGAGE_HOLD_TICKS -> BALANCE (tránh cấp PWM bão hòa khi tay còn giữ xe lệch)
 * - Nghiêng > 35° (FALL_ANGLE_DEG) -> PWM=0, STBY=LOW, chốt lỗi FALL_LATCH (không tự chạy lại) */
#define ARM_MAX_ANGLE_DEG      30.0f
#define ARM_MAX_RATE_DPS       80.0f
#define FALL_ANGLE_DEG         35.0f
#define ARM_ENGAGE_DEG          2.0f   /* Lệch ZERO tối đa để bắt đầu cấp lực */
#define ARM_ENGAGE_RATE_DPS    40.0f   /* Tốc độ nghiêng tối đa để bắt đầu cấp lực */
#define ARM_ENGAGE_HOLD_TICKS  20U     /* 20 x 5 ms = 100 ms ổn định trong vùng bắt */
#define SOFTSTART_TICKS        60U     /* 60 x 5 ms = 0.30 s nới dần giới hạn PWM sau khi bắt */
#define SOFTSTART_MIN_SCALE     0.5f   /* Giới hạn PWM ban đầu = 50% effective */

/* Công suất & Bù vùng chết động cơ (TIM1 ARR = 999 -> 10 kHz, VM ổn áp 6.0V)
 * - DEFAULT_DEADBAND = 105, MOTOR_DEADBAND_RAMP = 90: đã kiểm chứng trên Project_self_tuning,
 *   cân bằng tốt giữa đứng yên êm và phản xạ chống đẩy. */
#define DEFAULT_PWM_LIMIT     999
#define ABSOLUTE_PWM_LIMIT    999
#define MANUAL_MAX_PWM        999
#define DEFAULT_DEADBAND      105
#define MOTOR_DEADBAND_RAMP    90

/* ---------------- VÒNG TRONG: PD GÓC THUẦN (200 Hz, VM = 6.0V) ----------------
 * Tắt tích phân vòng trong (DEFAULT_KI = 0.00f) để khử tích phân kép gây dao động
 * chu kỳ giới hạn (hunting) qua độ rơ hộp số N20; bù lệch tĩnh do vòng ngoài đảm nhiệm.
 * Kết quả thực nghiệm Project_self_tuning (30/11/2026):
 *   Kp = 115.00, Ki = 0.00, Kd = 6.00 + KP2 (ngưỡng 2.0°, nhân 2.0×) */
#define DEFAULT_KP            115.00f
#define DEFAULT_KI              0.00f
#define DEFAULT_KD              6.00f
#define ANGLE_INTEGRAL_LIMIT   25.0f   /* Dự phòng nếu bật Ki thủ công */
#define DEFAULT_KP2_THRESH_DEG  2.0f   /* Tang Kp vung 2 khi |angle_err| > 2.0 deg (muot tai nguong) */
#define DEFAULT_KP2_MULT        2.0f   /* He so nhan rieng phan P vuot nguong */

/* Góc cân bằng cơ học mục tiêu (cập nhật 4.90° khớp đúng góc đứng yên thực tế từ log ~4.9°, giúp thRef quanh 0°).
 * Khóa giữ DEFAULT_ZERO_DEG khi bấm B1 để tránh ghi đè nhầm khi cầm nghiêng nhấn nút.
 * Quy ước chiều dương (+x, +enc, +theta_ref, phím W) = chiều TIẾN thực tế của xe
 * (đồng nhất dấu cả 5 hệ số để bảo toàn 100% chiều vòng cân bằng đã ổn định). */
#define DEFAULT_ZERO_DEG        4.90f
#define B1_CAPTURE_ZERO_ENABLE  0
#define B1_ZERO_CAPTURE_DEG     8.0f
#define DEFAULT_CONTROL_SIGN   -1
#define DEFAULT_LEFT_SIGN      -1
#define DEFAULT_RIGHT_SIGN     -1

/* Chiều đếm Encoder tĩnh đã xác nhận từ đo thực tế T2 (lăn tiến -> cả 2 bánh đếm dương) */
#define DEFAULT_ENC_LEFT_SIGN   1
#define DEFAULT_ENC_RIGHT_SIGN -1

/* ---------------- VÒNG NGOÀI: PID VỊ TRÍ ĐỨNG YÊN (50 Hz) ----------------
 * Đã kiểm chứng thực tế trên Project_self_tuning / Project_self_BALANCING (01/12/2026):
 *   Kp_pos = 14.00 độ/m, Ki_pos = 0.50 độ/(m.s) (đóng băng khi |tilt| > 3.5°),
 *   Kd_pos = 30.00 độ/(m/s), trần ±5.0° (không bóp góc khi chạy nhanh). */
#define DEFAULT_KP_POS         14.00f
#define DEFAULT_KI_POS          0.50f
#define DEFAULT_KD_POS         30.00f
#define MAX_TARGET_ANGLE_DEG    5.0f
#define POS_I_FREEZE_TILT_DEG   3.5f   /* Dong bang Ki_pos khi |tilt| > 3.5 deg */
#define POS_INTEGRAL_LIMIT      3.20f
#define POS_LOOP_DIVIDER        4U     /* 50 Hz (20 ms) */
#define VEL_FILTER_N           24.0f   /* Bộ lọc đạo hàm bậc 1 (N = 24 -> tau ~42 ms) */
#define POS_RUNAWAY_M           0.60f

/* ---------------- THÔNG SỐ ĐIỀU KHIỂN DI CHUYỂN TỪ ESP32-C6 ----------------
 *   - '1'/'2'/'3': chọn mức tốc độ mục tiêu (0.09 / 0.13 / 0.16 m/s — dưới trần ~0.32 m/s của N20 @ 6.0V)
 *   - 'w'/'s'/'a'/'d': đặt mục tiêu tiến/lùi/rẽ (không cộng dồn; ESP32 gửi lại mỗi 150ms)
 *   - 'k': vẫn hỗ trợ làm mới timeout để tương thích ngược
 *   - 'v'/'c': nhả tiến-lùi / nhả rẽ -> trả về 0 ngay lập tức */
#define MOTION_SPEED_SLOW       0.09f  /* Mức 1: Chậm an toàn để thử trên sàn */
#define MOTION_SPEED_MED        0.13f  /* Mức 2: Vừa (mặc định, còn >30% headroom PWM) */
#define MOTION_SPEED_FAST       0.16f  /* Mức 3: Nhanh tối đa an toàn cho GA12-N20 @ 6.0V */
#define MOTION_SPEED_MAX        0.16f
#define MOTION_STEP_MODE_ENABLE    1      /* 1 = Nhấp từng bước chống tràn (giữ nút không chạy thêm) */
#define MOTION_STEP_DIST_SLOW_M    0.08f  /* Mức 1: mỗi lần nhấp W/S đi 8 cm */
#define MOTION_STEP_DIST_MED_M     0.12f  /* Mức 2 (mặc định): mỗi lần nhấp W/S đi 12 cm */
#define MOTION_STEP_DIST_FAST_M    0.16f  /* Mức 3: mỗi lần nhấp W/S đi 16 cm */
#define MOTION_STEP_RAMP_SLOW_MPS  0.08f  /* Tốc độ kéo x_ref mức 1 [m/s] (<60% trần motor 6V) */
#define MOTION_STEP_RAMP_MED_MPS   0.11f  /* Tốc độ kéo x_ref mức 2 [m/s] */
#define MOTION_STEP_RAMP_FAST_MPS  0.14f  /* Tốc độ kéo x_ref mức 3 [m/s] */
#define MOTION_STEP_MAX_LEAD_M     0.20f  /* Chống tràn hàng đợi: |x_target - x_com| <= 20 cm */
#define MOTION_STEP_VFF_RATIO      0.15f  /* Tỉ lệ feedforward v_ref nhẹ trong Kd_pos (giảm hất mũi) */
#define MOTION_STEP_TILT_MAX_DEG   2.5f   /* Biên theta_ref khi thực hiện & phanh bước vị trí [độ] */
#define MOTION_STEP_COOLDOWN_MS    300U   /* Chống dội/spam phím giữa 2 lần nhấp [ms] */
#define MOTION_BTN_RELEASE_MS      320U   /* Tự mở chốt giữ nếu mất gói nhả nút 'v'/'c' [ms] */
#define MOTION_STEP_YAW_SLOW_DEG   30.0f  /* Mức 1: mỗi lần nhấp A/D xoay 30° */
#define MOTION_STEP_YAW_MED_DEG    45.0f  /* Mức 2: mỗi lần nhấp A/D xoay 45° */
#define MOTION_STEP_YAW_FAST_DEG   60.0f  /* Mức 3: mỗi lần nhấp A/D xoay 60° */
#define MOTION_STEP_YAW_MAX_DEG    75.0f  /* Chống tràn góc xoay tích lũy tối đa [độ] */
#define MOTION_STEP_YAW_TIMEOUT_MS 1800U  /* Timeout an toàn nếu bánh bị cản lúc xoay [ms] */
#define MOTION_ACCEL            0.65f  /* Gia tốc ramp v_ref (m/s^2) khởi động nhanh, phản hồi gọn */
#define MOTION_DECEL            0.80f  /* Gia tốc giảm tốc (m/s^2) phanh gọn về 0 và đảo chiều */
#define MOTION_KP_VEL          26.0f   /* Vòng PI vận tốc: hệ số P [độ/(m/s)] */
#define MOTION_KI_VEL           5.5f   /* Vòng PI vận tốc: hệ số I [độ/m] */
#define MOTION_VEL_INT_LIMIT    2.0f   /* Giới hạn anti-windup tích phân vận tốc [độ] */
#define MOTION_THETA_LPF_ALPHA  0.50f  /* Làm mượt nhẹ theta_ref ở 200Hz (phản xạ nhanh khi giữ tốc) */
#define MOTION_BRAKE_VEL_MPS    0.04f  /* Ngưỡng tốc độ thực để chuyển mượt về giữ vị trí đứng yên [m/s] */
#define MOTION_BRAKE_MAX_TICKS  75U    /* Tối đa 1.5s (75 tick @ 50Hz) phanh trước khi khóa vị trí */
#define MOTION_TRACK_ERR_MAX    0.25f  /* Giới hạn |x_ref - x| khi khóa vị trí đứng yên (m) */
#define MOTION_TILT_MAX_DEG     3.2f   /* Biên góc nghiêng mục tiêu khi chạy có encoder [độ] (chừa headroom phanh) */
#define MOTION_NOENC_TILT_DEG   4.5f   /* Góc nghiêng mục tiêu dự phòng khi chưa có xung encoder [độ] */
#define MOTION_EMF_FF_PWM_PER_MPS 2500.0f /* Bù Back-EMF theo v_wheel lọc mượt sau vùng chết 3 cm/s [PWM/(m/s)] */
#define MOTION_EMF_FF_MAX_PWM    350.0f   /* Trần bù back-EMF [PWM] để luôn giữ headroom cho vòng góc */
#define MOTION_EMF_FF_ALPHA        0.18f  /* Hệ số lọc thông thấp vận tốc bánh 200 Hz cho feedforward (tau ~25 ms) */
#define MOTION_EMF_FF_DEADZONE_MPS 0.03f  /* Vùng chết 3 cm/s: =0 tuyệt đối khi đứng yên, bù mượt khi chạy/phanh */
#define MOTION_CMD_TIMEOUT_MS   500U   /* Tự trả tốc độ về 0 nếu mất lệnh > 500ms */
#define MOTION_TURN_PWM       210.0f   /* Xung PWM vi sai tối đa khi rẽ Trái/Phải */
#define MOTION_TURN_LPF_ALPHA   0.28f  /* Làm mượt tốc độ góc rẽ mục tiêu ở 200Hz (tau ~15ms, hết trễ rẽ) */
#define MOTION_TURN_TIMEOUT_MS  500U   /* Tự trả thẳng lái sau 500ms nếu mất lệnh */
#define MOTION_TURN_MAX_TILT_DEG 12.0f /* Cắt rẽ nếu thân xe đang nghiêng > 12° để ưu tiên giữ thăng bằng */

/* ---------------- KHÓA HƯỚNG & RẼ BẰNG GYRO Z (imu.gz @ 200 Hz) ----------------
 * Trục +Z của ICM-20602 hướng LÊN (az > 0), nên quay TRÁI (CCW) cho gz > 0, quay PHẢI (CW) cho gz < 0.
 * DEFAULT_YAW_SIGN = -1 quy đổi yaw_rate_dps > 0 = quay PHẢI (cùng dấu cmd_turn_pwm > 0 khi bấm 'D'). */
#define DEFAULT_YAW_SIGN         (-1)
#define MOTION_TURN_RATE_DPS    115.0f /* Tốc độ góc rẽ mục tiêu khi giữ A/D [độ/s] */
#define MOTION_YAW_FF            1.15f /* Feedforward vi sai theo tốc độ góc đặt [PWM/(độ/s)] */
#define MOTION_KP_YAW_RATE       0.70f /* Hệ số P khóa tốc độ góc yaw [PWM/(độ/s)] (khớp YPID 0.25 0.70) */
#define MOTION_KI_YAW_HEADING    5.00f /* Hệ số giữ góc hướng đi thẳng (tự bù lệch 2 motor N20) [PWM/độ] */
#define MOTION_YAW_HEADING_LIM  12.0f  /* Biên tích lũy sai số góc hướng [độ] (tối đa ±96 PWM bù lệch) */
#define MOTION_YAW_DEADZONE_DPS  0.35f /* Ngưỡng bỏ qua trôi tĩnh gyro Z khi đứng yên [độ/s] */

/* ---------------- BÙ VẬN TỐC KHỐI TÂM (CoM) & ENCODER ĐO THỰC TẾ ---------------- */
#define COM_HEIGHT_M             0.033f /* Chiều cao khối tâm từ CAD Khung_Frame.step: 32.9 mm */
#define WHEEL_RADIUS_M           0.022f /* Bánh xe đo thực tế D = 44 mm -> r = 0.022 m */
#define DEFAULT_ENC_CPR       1400.0f   /* 1:50 -> 7*4*50 = 1400 xung/vòng */
#define DEFAULT_ENC_ENABLE       1
#define ENC_ACTIVE_MIN_PULSES    4.0f   /* Ngưỡng ghi nhận bánh đã từng phát xung (chỉ để phân loại NO_SIG vs STALL) */
#define ENC_LOSS_PWM_THRESH    320      /* Ngưỡng PWM phát hiện mất xung bất đối xứng 1 kênh */
#define ENC_LOSS_OTHER_MIN_D     4      /* Kênh còn lại phải đang quay >= 4 xung/tick mới kết luận mất encoder */
#define ENC_LOSS_TICKS          20U     /* 20 tick @ 50Hz = 0.40s mất xung 1 kênh khi bánh kia vẫn quay -> ENC_LOSS */
#define MOTOR_STALL_PWM_THRESH 420      /* Ngưỡng PWM cao (~550 sau deadband) giám sát kẹt cả 2 bánh */
#define MOTOR_STALL_TICKS       50U     /* 50 tick @ 50Hz = 1.00s cả 2 bánh đứng khựng -> MOTOR_STALL / ENC_NO_SIG */
#define MOTOR_STALL_GRACE_TICKS 25U     /* 25 tick @ 50Hz = 0.50s bỏ qua giám sát kẹt ngay sau khi bắt cân bằng */
/* Điều kiện kẹt chỉ tính khi PWM >= ngưỡng LIÊN TỤC và CÙNG CHIỀU ở mọi chu kỳ 200 Hz
 * (rung gằn đảo chiều ± quanh điểm cân bằng làm xung encoder triệt tiêu -> không còn báo STALL giả). */
#define SAT_RUNAWAY_TICKS      300U     /* 300 tick @ 200Hz = 1.50s bão hòa PWM liên tục -> RUNAWAY_SAT */

/* Cấu hình trục cảm biến ICM-20602 & Kalman chống lệch gia tốc:
 *   1 = Trục Y: atan2(-ax, az); 0 = Trục X: atan2(ay, az)
 *   - ICM-20602 DLPF Gyro = 2 (92 Hz / 3.9 ms) & DLPF Accel = 3 (44.8 Hz), đồng bộ phép đo 20261127_141016.
 *   - I2C1 @ 100 kHz (0x30955763) + bộ lọc số DNF = 10 (125 ns) chống xung nhiễu EMI dây Dupont. */
#define IMU_TILT_AXIS            1
#define ICM20602_GYRO_DLPF_CFG   2U     /* Thanh ghi 0x1A: 2 = 92 Hz / 3.9 ms (đồng bộ phép đo 20261127_141016) */
#define ICM20602_ACCEL_DLPF_CFG  3U     /* Thanh ghi 0x1D: 3 = 44.8 Hz (đồng bộ phép đo 20261127_141016) */
#define GYRO_LPF_ALPHA          0.55f
/* Offset gyro cố định (LSB @ +-500 dps, 65.5 LSB/(deg/s)) đo tĩnh 12000 mẫu [90,150)s @ 29.39°C
 * (log 20261127_141016, kiểm chứng chéo [30,60)s dư < 0.009 dps). Chỉ trừ 1 lần trong ReadData(). */
#define IMU_USE_FIXED_GYRO_BIAS  1
#define IMU_GYRO_X_OFFSET_LSB  (-8.784917f)
#define IMU_GYRO_Y_OFFSET_LSB   (21.700750f)
#define IMU_GYRO_Z_OFFSET_LSB  (-14.417417f)
#define IMU_I2C_TIMING          0x30955763U /* 100 kHz @ PCLK1=80MHz, DNF=10 (PRESC=3, SCLDEL=9, SDADEL=5, SCLH=0x57, SCLL=0x63) */
#define IMU_I2C_DNF             10U         /* Bộ lọc số chống xung nhiễu EMI 125 ns (10 * 12.5 ns) */
#define IMU_MAX_LIN_ACC_G       0.25f   /* Giới hạn bù gia tốc ngang bánh xe đưa vào Kalman [g] */
#define IMU_KALMAN_R_BASE       0.03f   /* Hiệp phương sai nhiễu đo góc gia tốc kế khi đứng yên */
#define IMU_KALMAN_R_LIN_SCALE 40.0f    /* Hệ số tăng R thích nghi khi xe tăng tốc / phanh */
#define IMU_KALMAN_R_NORM_SCALE 20.0f   /* Hệ số tăng R thích nghi khi rung động làm |norm - 1g| lệch 0 */
#define IMU_BIAS_FREEZE_ACC_G   0.065f  /* Khóa cập nhật bias gyro khi |a_lin| > 0.065g */
#define IMU_BIAS_FREEZE_NORM_G  0.10f   /* Khóa cập nhật bias gyro khi |norm - 1g| > 0.10g */
#define IMU_IO_TIMEOUT_MS      10U     /* Timeout I2C lúc Init/Calib (khi motor đang tắt) */
#define IMU_RUNTIME_TIMEOUT_US 2200U   /* Giới hạn cứng 2.2 ms (đo bằng DWT) khi đọc IMU ở vòng 200 Hz */
#define IMU_RETRY_BUDGET_US    1800U   /* Chỉ thử đọc lại ngay trong cùng chu kỳ 5 ms nếu lần 1 lỗi nhanh + recover < 1.8 ms */
#define IMU_MAX_CONSEC_MISS     6U     /* Tối đa 6 chu kỳ (30 ms) dự đoán liên tiếp khi mất mẫu mới */
#define IMU_MAX_AGE_MS         35U     /* Tuổi mẫu IMU tươi tối đa 35 ms -> quá hạn cắt motor ngay */
#define IMU_CALIB_SAMPLES     300U     /* Calib ~0.6 giây (300 mẫu) giảm nhiễu bias gyro kèm kiểm tra xe đứng yên */
#define IMU_CALIB_MAX_GYRO_SPREAD_DPS 6.0f  /* Chặn calib nếu gyro dao động > 6 dps */
#define IMU_CALIB_MAX_ACC_SPREAD_G    0.15f /* Chặn calib nếu gia tốc dao động > 0.15g */
#define IMU_CALIB_MAX_BIAS_DPS        8.0f  /* Sai lệch tĩnh gyro hợp lệ tối đa ±8 dps */

/* Chu kỳ Telemetry (40 ms = 25 Hz) */
#define TELEMETRY_PERIOD_MS    40U

#endif /* BOARD_CONFIG_H */
