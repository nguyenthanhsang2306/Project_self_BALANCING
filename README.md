# Project_Self_PID — Tự Cân Bằng Đứng Yên (Cascade PID Nền, STM32L476RG)

Nhánh **`Project_self_PID`** chứa firmware **tự cân bằng đứng yên tại chỗ (station-keeping)** thuần túy theo mô hình Cascade PID 2 vòng trên vi điều khiển **STM32 NUCLEO-L476RG**, tính từ mô hình cơ khí CAD (`Khung_Frame.step`) và bộ truyền động `6.0 V`.

> * Nếu bạn cần **tinh chỉnh tham số trực tiếp (live tuning)** hoặc bộ tham số tinh chỉnh mới nhất, hãy chuyển sang nhánh **`Project_self_tuning`**.
> * Nếu bạn cần **vừa cân bằng vừa điều khiển di chuyển `W/A/S/D` qua WiFi**, hãy chuyển sang nhánh **`Project_motion`**.

---

## 1. Kiến trúc điều khiển & Thông số mặc định (`Core/Inc/board_config.h`)

* **Vòng trong — PD cân bằng góc (`200 Hz`, `TIM6`, $T_s = 5\text{ ms}$):**
  * `DEFAULT_KP = 92.00f`, `DEFAULT_KI = 0.00f` (tắt tích phân vòng trong để tránh tích phân kép), `DEFAULT_KD = 5.50f` (dùng vận tốc góc từ Gyro ICM-20602).
  * Góc cân bằng cơ học tham chiếu: `DEFAULT_ZERO_DEG = 1.50f` (`°`), bộ dấu `DEFAULT_CONTROL_SIGN = -1`, `DEFAULT_LEFT_SIGN = -1`, `DEFAULT_RIGHT_SIGN = -1`.
  * Bù vùng chết mềm hộp số N20: `DEFAULT_DEADBAND = 110`, `MOTOR_DEADBAND_RAMP = 48`, giới hạn xung `DEFAULT_PWM_LIMIT = 999` (`TIM1 ARR = 999`, `10 kHz`).
* **Vòng ngoài — PID giữ vị trí khối tâm $x_{\text{ref}} = 0$ (`50 Hz`, $T_{\text{pos}} = 20\text{ ms}$):**
  * `DEFAULT_KP_POS = 9.00f`, `DEFAULT_KI_POS = 1.80f` (`POS_INTEGRAL_LIMIT = 3.20f`), `DEFAULT_KD_POS = 12.50f`.
  * Giới hạn góc nghiêng đặt: `MAX_TARGET_ANGLE_DEG = ±8.0f` (`°`), bộ lọc đạo hàm vận tốc `VEL_FILTER_N = 16.0f`, bù tọa độ khối tâm `COM_HEIGHT_M = 0.033f` (`32.9 mm`), đặt lại gốc khi trôi quá `POS_RUNAWAY_M = 0.60f` nhưng vẫn giữ phần tích phân bù lệch tĩnh.
* **Khóa hướng Yaw tại chỗ (`200 Hz`):**
  * `YAW_HOLD_KP_PULSE = 0.30f`, `YAW_HOLD_KD_RATE = 1.20f`, giới hạn `YAW_HOLD_MAX_PWM = 120.0f`, tự cắt khóa hướng khi nghiêng vượt `YAW_HOLD_MAX_TILT_DEG = 12.0f` (`°`) để ưu tiên giữ thăng bằng.
* **Cảm biến & Bảo vệ thời gian thực:**
  * `ICM-20602` trên `I2C1 @ 100 kHz` (`Timing = 0x30955763`, `DNF = 10`, địa chỉ `0x68`), DLPF Gyro `92 Hz` / Accel `44.8 Hz`, fixed gyro bias tĩnh, timeout DWT `2.2 ms` (retry `1.8 ms`), `IMU_MAX_AGE_MS = 35 ms`.
  * Bảo vệ ngã & khôi phục: nghiêng quá `FALL_ANGLE_DEG = 35.0°` $\rightarrow$ vào trạng thái `FALL_WAIT` (`STBY = LOW`, `PWM = 0`); dựng thẳng lại $\le$`15.0°` (`FALL_RESUME_DEG`) và $|rate| \le 80\text{ dps}$ $\rightarrow$ tự bật lại `BALANCE`.
  * Giám sát treo cứng & encoder: `TIM6` ISR watchdog (`6 ticks = 30 ms`), `IWDG = 500 ms`, phát hiện mất encoder 1 kênh (`ENC_LOSS_L/R`) hoặc kẹt motor (`MOTOR_STALL`), chốt `fault_latched` tới khi bấm nút `B1` (`PC13`) hoặc gửi lệnh `'r'`.
  * Telemetry `25 Hz` (`40 ms`) phát song song qua `USART2` (ST-LINK VCP) và `LPUART1` (`D6`/`A4`, `115200 8N1`).

---

## 2. Sơ đồ cấp nguồn & Đấu nối phần cứng đã kiểm chứng

### Cấp nguồn 2 mạch hạ áp (`LM2596`)
Pin **2S 18650** (`7.4 V` / `8.4 V` đầy) $\rightarrow$ công tắc tổng $\rightarrow$ 2 module `LM2596`:

* **Buck `U5` (`+5.00 V`):** Cấp vào `Nucleo E5V` (`CN7.6`, `JP5 = 2–3`, tháo `JP1`, bỏ trống `VIN`), `ICM-20602 VCC` (qua LDO `3.3 V` trên module IMU), và `ESP32-C6` (`5V` nếu gắn để xem log không dây).
* **Buck `U6` (`+6.00 V`, `VM_6V`):** Cấp vào `TB6612FNG VM` (2 motor `GA12-N20`) và `GA12-N20 ENC VCC`. *(Lưu ý kỹ thuật: trên nguyên mẫu hiện tại `ENC VCC` nối rail `+6V`; ở bản nâng cấp phần cứng nên tách `ENC VCC` sang `3.3 V` hoặc `5 V` để tăng biên độ an toàn GPIO).*
* **Nguồn `+3.3 V` từ Nucleo (`CN6.4`):** Cấp `TB6612FNG VCC` (logic) và `ICM-20602 CS` (khóa I2C). Tất cả các khối dùng chung `GND`.

### Bảng chân kết nối trên `STM32 NUCLEO-L476RG`
| Khối / Ngoại vi | Chân trên thiết bị | Chân Nucleo-L476RG | Ghi chú |
| :--- | :--- | :--- | :--- |
| **ICM-20602 (I2C1)** | `VCC` / `GND` / `CS` / `SA0` | `+5V (U5)` / `GND` / `3V3` / `GND` | Địa chỉ I2C `0x68`, `WHO_AM_I = 0x12` |
| **ICM-20602 (I2C1)** | `SCL` / `SDA` | `D15` (`PB8`) / `D14` (`PB9`) | `100 kHz`, `DNF = 10`, `3.3 V` logic |
| **TB6612FNG (TIM1)** | `VM` / `VCC` / `GND` / `STBY` | `+6V (U6)` / `3V3` / `GND` / `A5` (`PC0`) | `10 kHz` PWM, `STBY = LOW` khi ngắt |
| **TB6612FNG (Trái)** | `PWMA` / `AIN1` / `AIN2` | `D7` (`PA8`) / `D5` (`PB4`) / `D4` (`PB5`) | Ngõ ra `AO1/AO2` $\rightarrow$ motor trái |
| **TB6612FNG (Phải)** | `PWMB` / `BIN1` / `BIN2` | `D8` (`PA9`) / `D10` (`PB6`) / `D2` (`PA10`) | Ngõ ra `BO1/BO2` $\rightarrow$ motor phải |
| **Encoder Trái (`TIM2`)** | `C1 (A)` / `C2 (B)` | `A0` (`PA0`) / `A1` (`PA1`) | Quadrature x4 (`1400 CPR`) |
| **Encoder Phải (`TIM3`)** | `C1 (A)` / `C2 (B)` | `D12` (`PA6`) / `D11` (`PA7`) | Quadrature x4 (`1400 CPR`) |
| **UART Telemetry** | `USART2` / `LPUART1` | `PA2/PA3` (ST-LINK) & `A4/D6` (`PC1/PB10`) | `115200 8N1`, `25 Hz` |
| **Giao diện board** | `B1` / `LD2` | `PC13` / `PA5` | `LD2`: sáng = `BALANCE`, nháy `200 ms` = `FALL_WAIT` |

---

## 3. Cấu trúc thư mục nhánh `Project_self_PID`

* `Project_Self_PID.ioc` — File cấu hình STM32CubeMX.
* `Core/Inc/board_config.h` — Toàn bộ cấu hình chân, hằng số PID/PPID/YPID, Kalman và ngưỡng bảo vệ.
* `Core/Src/balance_controller.c` & `Core/Inc/balance_controller.h` — Thuật toán Cascade PID 2 vòng, khóa hướng Yaw, state machine `BALANCE / FALL_WAIT / FAULT`.
* `Core/Src/icm20602.c` & `Core/Inc/icm20602.h` — Giao tiếp `ICM-20602` (`I2C1`), bù fixed gyro bias và Kalman thích nghi.
* `Core/Src/motor.c` & `Core/Inc/motor.h` — PWM `TIM1`, bù deadband mềm và đọc Encoder `TIM2/TIM3`.
* `Core/Src/pid.c` & `Core/Inc/pid.h` — Bộ tính PID với anti-windup.
* `Core/Src/main.c` — Vòng điều khiển thời gian thực, giám sát deadline/encoder và gửi telemetry UART.

---

## 4. Biên dịch, nạp firmware & kiểm tra nguội

1. Chuyển sang nhánh `Project_self_PID`:
   ```bash
   git checkout Project_self_PID
   ```
2. Mở **STM32CubeIDE** $\rightarrow$ `File` $\rightarrow$ `Import...` $\rightarrow$ `General` $\rightarrow$ `Existing Projects into Workspace`.
3. Thực hiện `Project` $\rightarrow$ `Clean...`, sau đó bấm `Ctrl + B` (Build) đảm bảo `0 Errors` rồi bấm `Run / Debug` nạp vào STM32L476RG.
4. Khi cấp nguồn, đặt xe nằm yên khoảng `0.7–1.0 s` để IMU hoàn tất kiểm tra tĩnh. Sau đó mở serial terminal (`115200 8N1`) để kiểm tra dấu góc nghiêng (+ khi chúi về trước) và xung encoder (+ ở cả hai bánh khi đẩy tiến) trước khi dựng xe đứng thẳng cho phép tự cân bằng.
