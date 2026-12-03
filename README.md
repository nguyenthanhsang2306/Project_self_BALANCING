# Project_self_tuning — Tinh Chỉnh Trực Tiếp Cascade PID & Đo Kiểm (STM32L476RG)

Nhánh **`Project_self_tuning`** chứa firmware **tự cân bằng đứng yên Cascade PID hỗ trợ tinh chỉnh tham số trực tiếp (live tuning)** qua UART/WiFi, đi kèm hai công cụ giao diện là **`ESP32_PID_Panel/`** (Web Panel không dây trên ESP32-C6) và **`Motor_PID_Panel/`** (Windows GUI qua USB ST-LINK), cùng bộ kiểm thử tự động **`tests/`**.

---

## 1. Kiến trúc điều khiển & Thông số mặc định (`Core/Inc/board_config.h`)

* **Vòng trong — PD cân bằng góc (`200 Hz`, `TIM6`, $T_s = 5\text{ ms}$):**
  * `DEFAULT_KP = 115.00f`, `DEFAULT_KI = 0.00f`, `DEFAULT_KD = 6.00f`.
  * Tăng độ cứng vùng 2 (`KP2`): khi `|angle_err| > DEFAULT_KP2_THRESH_DEG` (`2.0°`), nhân thành phần tỉ lệ $P$ với `DEFAULT_KP2_MULT = 2.0f`.
  * Bù vùng chết & giới hạn xung (`TIM1 ARR = 999`, `10 kHz`): `DEFAULT_DEADBAND = 105`, `MOTOR_DEADBAND_RAMP = 90`, `DEFAULT_PWM_LIMIT = 999`.
  * Góc cân bằng cơ học: `DEFAULT_ZERO_DEG = 5.60f` (`°`), `DEFAULT_CONTROL_SIGN = -1`, `DEFAULT_LEFT_SIGN = -1`, `DEFAULT_RIGHT_SIGN = -1`.
* **Vòng ngoài — PID vị trí khối tâm $x_{\text{ref}} = 0$ (`50 Hz`, $T_{\text{pos}} = 20\text{ ms}$):**
  * `DEFAULT_KP_POS = 14.00f`, `DEFAULT_KI_POS = 0.50f` (`POS_INTEGRAL_LIMIT = 3.20f`), `DEFAULT_KD_POS = 30.00f`.
  * `VEL_FILTER_N = 24.0f`, lọc tham chiếu `THETA_REF_LPF_ALPHA = 0.50f`, giới hạn góc đặt `MAX_TARGET_ANGLE_DEG = ±5.0f` (`°`), đóng băng `Ki_pos` khi `|tilt| > 3.5°` (`POS_I_FREEZE_TILT_DEG`).
* **Khóa hướng Yaw tại chỗ (`200 Hz`):**
  * `YAW_HOLD_KP_PULSE = 0.25f`, `YAW_HOLD_KD_RATE = 0.70f`, giới hạn `120 PWM`, tự cắt khi nghiêng vượt `12.0°`.
* **Cảm biến & Bảo vệ an toàn:**
  * `ICM-20602` qua `I2C1 @ 100 kHz + DNF = 10` (`Timing = 0x30955763`, DLPF Gyro `92 Hz` / Accel `44.8 Hz`, DWT `2.2 ms` / retry `1.8 ms`, fixed gyro bias + Adaptive Kalman).
  * Khởi động giữ motor **TẮT (`STOPPED`, `STBY = LOW`)**, chỉ chạy khi nhận `ARM` hoặc `M <L> <R>`; gửi `X` (hoặc `x`) để ngắt cứng ngay trong ngắt RX UART.
  * Cascade PID đứng yên đạt đoạn cân bằng dài nhất `S6 = 301.0 s` (`X_rms = 0.56 cm`; gộp `S6 + S7` đạt `340.2 s`, `X_rms = 0.54 cm`).

---

## 2. Giao thức lệnh UART CLI (`USART2` & `LPUART1`, `115200 8N1`)

Cả cổng USB ST-LINK (`USART2`) và cầu WiFi ESP32-C6 (`LPUART1`) đều nhận chung bộ lệnh sau:

| Nhóm lệnh | Cú pháp | Chức năng |
| :--- | :--- | :--- |
| **Vận hành & An toàn** | `ARM` / `X` / `C` | Mở khóa cân bằng / ngắt khẩn cấp ngay lập tức / hiệu chuẩn lại IMU |
| **Góc chuẩn** | `ZERO <deg>` / `SETZERO` | Đặt góc cân bằng (`-15..+15°`) hoặc lấy góc hiện tại làm mốc zero |
| **Vòng trong & KP2** | `PID <kp> <ki> <kd>` / `KP2 <deg> <mult>` / `BEMF <k>` | Chỉnh hệ số PD/PID vòng trong, tăng cường vùng 2 (`KP2 0` để tắt) và bù Back-EMF |
| **Vòng ngoài & Hướng** | `PPID <kp> [ki] <kd>` *(hoặc `SPID`)* / `YPID <kp> <kd>` / `TLIM <deg>` | Chỉnh PID vị trí, PD khóa hướng Yaw và trần góc nghiêng đặt |
| **Động cơ & Vùng chết** | `DEAD <0..250>` / `RAMP <1..100>` / `LIMIT <pwm>` | Chỉnh bù vùng chết, độ dốc chuyển tiếp và giới hạn xung PWM |
| **Encoder & Dấu** | `ENC <0|1>` / `CPR <val>` / `DIR <L> <R>` / `SIGN <s>` / `EDIR <L> <R>` / `YSIGN <s>` / `AXIS <X|Y|0|1>` | Bật/tắt vòng vị trí, chỉnh xung/vòng, đảo chiều motor/gyro/encoder/yaw/trục nghiêng |
| **Kiểm tra & Nhật ký** | `M <L> <R>` / `LOG <0..3>` / `STATUS` / `DIAG` / `?` | Chạy thử xung hai bánh thủ công, chọn mức log, xem trạng thái/chẩn đoán/trợ giúp |

---

## 3. Sơ đồ cấp nguồn & Đấu nối phần cứng đã kiểm chứng

### Cấp nguồn 2 mạch hạ áp (`LM2596`)
Pin **2S 18650** (`7.4 V` / `8.4 V` đầy) $\rightarrow$ công tắc tổng $\rightarrow$ 2 module `LM2596`:

* **Buck `U5` (`+5.00 V`):** Cấp `Nucleo E5V` (`CN7.6`, `JP5 = 2–3`, tháo `JP1`, bỏ trống `VIN`), `ESP32-C6 SuperMini` (`5V`), và `ICM-20602 VCC` (qua LDO `3.3 V` trên module IMU).
* **Buck `U6` (`+6.00 V`, `VM_6V`):** Cấp `TB6612FNG VM` (2 motor `GA12-N20`) và `GA12-N20 ENC VCC`. *(Lưu ý kỹ thuật: trên nguyên mẫu hiện tại `ENC VCC` nối rail `+6V`; ở bản nâng cấp phần cứng nên tách `ENC VCC` sang `3.3 V` hoặc `5 V` để tăng biên độ an toàn GPIO).*
* **Nguồn `+3.3 V` từ Nucleo (`CN6.4`):** Cấp `TB6612FNG VCC` và `ICM-20602 CS`. Tất cả khối nối chung `GND`.

### Bảng chân kết nối trên `STM32 NUCLEO-L476RG`
| Khối / Ngoại vi | Chân trên module | Chân Nucleo-L476RG | Ghi chú |
| :--- | :--- | :--- | :--- |
| **ICM-20602 (`I2C1`)** | `VCC` / `GND` / `CS` / `SA0` | `+5V (U5)` / `GND` / `3V3` / `GND` | Địa chỉ `0x68`, `WHO_AM_I = 0x12` |
| **ICM-20602 (`I2C1`)** | `SCL` / `SDA` | `D15` (`PB8`) / `D14` (`PB9`) | `100 kHz`, `DNF = 10` |
| **TB6612FNG (`TIM1`)** | `VM` / `VCC` / `GND` / `STBY` | `+6V (U6)` / `3V3` / `GND` / `A5` (`PC0`) | `10 kHz` PWM |
| **Motor Trái / Phải** | `PWMA/AIN1/AIN2` & `PWMB/BIN1/BIN2` | `D7/D5/D4` & `D8/D10/D2` | `PA8/PB4/PB5` & `PA9/PB6/PA10` |
| **Encoder Trái / Phải** | `C1/C2` (`TIM2`) & `C1/C2` (`TIM3`) | `A0/A1` (`PA0/PA1`) & `D12/D11` (`PA6/PA7`) | `1400 CPR` (`r = 22 mm`, `l_com = 32.9 mm`) |
| **ESP32-C6 (`LPUART1`)** | `5V` / `GND` / `GPIO18` (hoặc `TX/16`) / `GPIO17` | `+5V (U5)` / `GND` / `D6` (`PB10` RX) / `A4` (`PC1` TX) | `115200 8N1` (`3.3 V` logic) |
| **USB ST-LINK (`USART2`)** | `PA2 / PA3` | Cáp USB ST-LINK | Dùng cho `Motor_PID_Panel` |

---

## 4. Hướng dẫn nạp firmware & sử dụng hai bảng điều khiển

### 4.1. Firmware STM32 (`Project_self_tuning.ioc`)
1. Chuyển nhánh `git checkout Project_self_tuning`.
2. Mở dự án trong **STM32CubeIDE**, chạy `Project` $\rightarrow$ `Clean...` $\rightarrow$ Build (`0 Errors`) và nạp vào `NUCLEO-L476RG`.

### 4.2. Tuning không dây qua WiFi (`ESP32_PID_Panel/`)
1. Nạp [`ESP32_PID_Panel/ESP32_PID_Panel.ino`](ESP32_PID_Panel/ESP32_PID_Panel.ino) lên **ESP32-C6 SuperMini** (`ESP32C6 Dev Module`).
2. Kết nối WiFi **`XE_CAN_BANG_WIFI`** (mật khẩu **`12345678`**) và truy cập **`http://192.168.4.1`** để tinh chỉnh thông số trực tiếp, xem biểu đồ và xuất file log `.txt`.

### 4.3. Tuning có dây trên Windows (`Motor_PID_Panel/`)
* Đóng mọi phần mềm chiếm cổng Serial (Serial Monitor / PuTTY), chạy `Motor_PID_Panel/Motor_PID_Panel.exe`, chọn cổng COM của ST-LINK (`115200 8N1`) và bấm **Kết nối** (xem thêm [`Motor_PID_Panel/README.md`](Motor_PID_Panel/README.md)).

### 4.4. Kiểm thử tự động (Host Unit Tests & ARM Build Check)
```powershell
.\tests\run_tests.ps1
.\build_check.ps1
```
