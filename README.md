# Project_Motion — Cân Bằng & Điều Khiển Di Chuyển Qua WiFi (Cascade PID, STM32L476RG + ESP32-C6/S3)

Nhánh **`Project_motion`** chứa firmware hoàn chỉnh cho bài toán **tự cân bằng đứng yên kết hợp điều khiển di chuyển từ xa bằng điện thoại** qua WebSocket trên **ESP32-C6 SuperMini** (hoặc **ESP32-S3 SuperMini**), sử dụng **Cascade PID** trên **STM32 NUCLEO-L476RG**.

---

## 1. Kiến trúc điều khiển & Thông số trong `Core/Inc/board_config.h`

### 1.1. Vòng điều khiển cân bằng Cascade PID (`200 Hz` / `50 Hz`)
* **Vòng trong — PD góc (`200 Hz`, `TIM6`, $T_s = 5\text{ ms}$):**
  * `DEFAULT_KP = 120.00f`, `DEFAULT_KI = 0.00f`, `DEFAULT_KD = 5.00f`.
  * Tăng độ cứng vùng 2 (`KP2`): vượt ngưỡng `DEFAULT_KP2_THRESH_DEG = 2.0f` (`°`) nhân hệ số `DEFAULT_KP2_MULT = 1.8f` cho thành phần tỉ lệ $P$.
  * Góc cân bằng cơ học: `DEFAULT_ZERO_DEG = 5.00f` (`°`), `DEFAULT_CONTROL_SIGN = -1`, `DEFAULT_LEFT_SIGN = -1`, `DEFAULT_RIGHT_SIGN = -1`.
  * Bù vùng chết & giới hạn xung (`TIM1 ARR = 999`, `10 kHz`): `DEFAULT_DEADBAND = 105`, `MOTOR_DEADBAND_RAMP = 90`, `DEFAULT_PWM_LIMIT = 999`.
  * Bù Back-EMF trước vùng chết: `MOTION_EMF_FF_PWM_PER_MPS = 2000.0f` (`PWM/(m/s)`), vùng chết `3 cm/s` (`MOTION_EMF_FF_DEADZONE_MPS = 0.03f`), lọc `alpha = 0.18f`, trần `350 PWM`.
* **Vòng ngoài — PID vị trí (`50 Hz`, $T_{\text{pos}} = 20\text{ ms}$):**
  * `DEFAULT_KP_POS = 14.00f`, `DEFAULT_KI_POS = 0.50f`, `DEFAULT_KD_POS = 24.00f`, bộ lọc đạo hàm vận tốc `VEL_FILTER_N = 22.0f`.
  * Biên góc nghiêng đặt đối xứng quanh `i_bias`: `MAX_TARGET_ANGLE_DEG = ±5.0f` (`°`); tự đóng băng tích phân `Ki_pos` khi `|tilt| > POS_I_FREEZE_TILT_DEG` (`3.5°`).

### 1.2. Điều khiển di chuyển `Tap-to-Step` (`W/S` & `A/D`)
* **3 mức tốc độ (`1 / 2 / 3`):**
  * Mức `1` (Chậm): bước `8 cm` (`0.08 m`), tốc độ `6 cm/s` (`0.06 m/s`), xoay `20°`.
  * Mức `2` (Vừa — mặc định): bước `10 cm` (`0.10 m`), tốc độ `8 cm/s` (`0.08 m/s`), xoay `30°`.
  * Mức `3` (Nhanh): bước `15 cm` (`0.15 m`), tốc độ `10 cm/s` (`0.10 m/s`), xoay `45°`.
* **Giới hạn quỹ đạo hình thang & chống tràn lệnh:**
  * Gia tốc / giảm tốc: `0.35 m/s²` / `0.40 m/s²`, giới hạn dẫn trước tối đa `|x_target - x_com| <= 25 cm` (`MOTION_STEP_MAX_LEAD_M = 0.25f`), biên `theta_ref` khi bước `±2.5°` quanh `i_bias`.
  * Góc xoay tích lũy tối đa `75°` (`MOTION_STEP_YAW_MAX_DEG = 75.0f`), khóa hướng `DEFAULT_YAW_SIGN = -1`, `YAW_FF = 1.15f`, `KP_YAW_RATE = 0.70f`, `KI_YAW_HEADING = 5.00f`, tự cắt rẽ khi thân xe nghiêng quá `12.0°` (`MOTION_TURN_MAX_TILT_DEG`).

### 1.3. Cơ chế an toàn nghiêm ngặt (`Fail-Safe`)
* **Khởi động giữ `DISARMED` (`STBY = LOW`, `PWM = 0`):** Xe không tự chạy ngay khi bật nguồn hay sau khi bấm `B1`.
* **Mở khóa trực tiếp (`'r'`):** Chỉ `ARM` vào trạng thái `BALANCE` khi nhận lệnh `'r'` tường minh, `|tilt| <= ARM_MAX_ANGLE_DEG` (`15.0°`), `|rate| <= 80.0 dps` và IMU còn tươi (`SOFTSTART_TICKS = 0`, cấp 100% lực điều khiển ngay).
* **Chốt ngã & Watchdog:** Nghiêng vượt `FALL_ANGLE_DEG = 35.0°` $\rightarrow$ cắt `STBY = LOW`, chốt `FALL_LATCH`; `TIM6` ISR watchdog (`30 ms`), `IWDG = 500 ms`, ESP32 command watchdog `450 ms` gửi `'x'`.

---

## 2. Sơ đồ cấp nguồn & Đấu nối phần cứng đã kiểm chứng

### Cấp nguồn 2 mạch hạ áp (`LM2596`)
Pin **2S 18650** (`7.4 V` / `8.4 V` đầy) $\rightarrow$ công tắc tổng $\rightarrow$ 2 module `LM2596`:

* **Buck `U5` (`+5.00 V`):** Cấp vào `Nucleo E5V` (`CN7.6`, `JP5 = 2–3`, tháo `JP1`, bỏ trống `VIN`), `ESP32-C6/S3` (`5V`), và `ICM-20602 VCC` (qua LDO `3.3 V` trên module IMU).
* **Buck `U6` (`+6.00 V`, `VM_6V`):** Cấp vào `TB6612FNG VM` (2 motor `GA12-N20`) và `GA12-N20 ENC VCC`. *(Lưu ý kỹ thuật: trên nguyên mẫu hiện tại `ENC VCC` nối rail `+6V`; ở bản nâng cấp phần cứng nên tách `ENC VCC` sang `3.3 V` hoặc `5 V` để tăng biên độ an toàn GPIO).*
* **Nguồn `+3.3 V` từ Nucleo (`CN6.4`):** Cấp `TB6612FNG VCC` và `ICM-20602 CS`. Tất cả khối dùng chung `GND`.

### Đấu nối STM32 NUCLEO-L476RG & Cầu nối `ESP32-C6` / `ESP32-S3`
| Khối / Ngoại vi | Chân trên module | Chân STM32 Nucleo-L476RG | Ghi chú |
| :--- | :--- | :--- | :--- |
| **ICM-20602 (`I2C1`)** | `VCC` / `GND` / `CS` / `SA0` | `+5V (U5)` / `GND` / `3V3` / `GND` | Địa chỉ `0x68`, `WHO_AM_I = 0x12` |
| **ICM-20602 (`I2C1`)** | `SCL` / `SDA` | `D15` (`PB8`) / `D14` (`PB9`) | `100 kHz`, `DNF = 10` |
| **TB6612FNG (`TIM1`)** | `VM` / `VCC` / `GND` / `STBY` | `+6V (U6)` / `3V3` / `GND` / `A5` (`PC0`) | `10 kHz` PWM |
| **Motor Trái / Phải** | `PWMA/AIN1/AIN2` & `PWMB/BIN1/BIN2` | `D7/D5/D4` & `D8/D10/D2` | `PA8/PB4/PB5` & `PA9/PB6/PA10` |
| **Encoder Trái (`TIM2`)** | `C1` / `C2` | `A0` (`PA0`) / `A1` (`PA1`) | `1400 CPR` (`r = 22 mm`) |
| **Encoder Phải (`TIM3`)** | `C1` / `C2` | `D12` (`PA6`) / `D11` (`PA7`) | `1400 CPR` (`r = 22 mm`) |
| **ESP32-C6 SuperMini** | `5V` / `GND` / `GPIO18` (hoặc `TX/GPIO16`) / `GPIO17` | `+5V (U5)` / `GND` / `D6` (`PB10` RX) / `A4` (`PC1` TX) | `LPUART1 115200 8N1` (`3.3 V` logic) |
| **ESP32-S3 SuperMini** | `5V` / `GND` / `GPIO7` (TX) / `GPIO6` (RX) | `+5V (U5)` / `GND` / `D6` (`PB10` RX) / `A4` (`PC1` TX) | Tự chọn chân khi build target S3 |

> Xem thêm hướng dẫn chi tiết cho ESP32 tại [`HUONG_DAN_ESP32_WIFI.md`](HUONG_DAN_ESP32_WIFI.md).

---

## 3. Nạp firmware & Điều khiển qua điện thoại

### Bước 1: Nạp ESP32 (`ESP32_WiFi_Controller/ESP32_WiFi_Controller.ino`)
1. Mở [`ESP32_WiFi_Controller/ESP32_WiFi_Controller.ino`](ESP32_WiFi_Controller/ESP32_WiFi_Controller.ino) bằng **Arduino IDE** (dùng `<esp_http_server.h>` tích hợp sẵn trong ESP32 Arduino Core 3.x).
2. Chọn Board **`ESP32C6 Dev Module`** (hoặc `ESP32S3 Dev Module`), chọn đúng cổng COM rồi bấm **Upload**.

### Bước 2: Nạp STM32 (`Project_Motion.ioc`)
1. Chuyển nhánh `git checkout Project_motion`.
2. Mở dự án trong **STM32CubeIDE**, chạy `Project` $\rightarrow$ `Clean...` $\rightarrow$ Build (`0 Errors`) và nạp vào `NUCLEO-L476RG`.
3. Có thể kiểm tra nhanh biên dịch ARM trên Windows bằng PowerShell:
   ```powershell
   .\build_check.ps1
   ```

### Bước 3: Kết nối WiFi & Vận hành trên trình duyệt
1. Trên điện thoại kết nối WiFi **`XE_CAN_BANG_WIFI`**, mật khẩu **`12345678`**.
2. Truy cập **`http://192.168.4.1`** (tự mở WebSocket `ws://192.168.4.1/ws`, nhận Telemetry `25 Hz`).
3. Các phím / nút điều khiển chính:
   * **`ARM (r)`**: Mở khóa cho xe vào `BALANCE` (khi thân xe dựng thẳng `|tilt| <= 15°`).
   * **`1 / 2 / 3`**: Chọn mức tốc độ Chậm (`8 cm` / `20°`), Vừa (`10 cm` / `30°`), Nhanh (`15 cm` / `45°`).
   * **`W / S / A / D`**: Tiến / Lùi / Rẽ trái / Rẽ phải theo chế độ Tap-to-Step.
   * **`X`** (hoặc `Space`): Dừng di chuyển và giữ thăng bằng tại chỗ.
   * **`!`**: Ngắt khẩn cấp (`ESTOP`), cắt `STBY = LOW` ngay lập tức.
   * **`i` / `z`**: Calib IMU (`Calib IMU`) hoặc đặt mốc góc cân bằng (`Set Zero`) khi xe đang tắt motor.
