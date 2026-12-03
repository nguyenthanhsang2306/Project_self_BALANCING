# Project_self — Tự Cân Bằng Đứng Yên Với PPO v3 (`7D_int`), ADRC & Cascade PID (STM32L476RG)

Nhánh **`Project_self`** là firmware triển khai các bộ điều khiển **cân bằng đứng yên tại chỗ (stationary balancing)** trên **STM32 NUCLEO-L476RG**, mặc định chạy mạng nơ-ron **PPO v3 (`7D_int`)** được huấn luyện từ repo [`self_blancing`](https://github.com/nguyenthanhsang2306/self_blancing), đồng thời cho phép chuyển đổi qua UART sang **Cascade PID**, **ADRC** và **Hybrid ADRC-RL**.

> * Phạm vi của **PPO v3** trên nhánh này là **cân bằng đứng yên tại chỗ**. Để điều khiển xe di chuyển tiến/lùi/rẽ từ điện thoại, hãy dùng nhánh **`Project_motion`** (Cascade PID).

---

## 1. Các chế độ điều khiển (`MODE 0..3`)

| Chế độ | Tên chế độ | Mô tả & thông số mặc định trong firmware | Header / Nguồn trọng số |
| :--- | :--- | :--- | :--- |
| **`MODE 3`** *(Mặc định)* | **PPO v3 (`7D_int`)** | Mạng MLP `[7 → 32 → 32 → 1]` (`bias-free`, suy luận 1 lượt đối xứng lẻ + Padé-7 `tanh`), `1280 MACs`, `64 tanh`, chạy trực tiếp ở `200 Hz` (`5 ms`). Thông số thực nghiệm: `DEAD = 85`, `RAMP = 90`, `BOOST = 1.00`, `LPF = 0.70`, `ZERO = 5.15°`. | `Core/Inc/rl_sb3_stm32.h` |
| **`MODE 0`** | **Cascade PID** | Vòng trong `55.85 / 6.98 / 3.84`; vòng ngoài `50 Hz` `PPID = 2.005 / 0.0115 / 3.151`, biên `±8.0°`, `VEL_FILTER_N = 24`. | `Core/Src/balance_controller.c` |
| **`MODE 1`** | **ADRC** | Bộ điều khiển kháng nhiễu chủ động (Active Disturbance Rejection Control) với bộ quan sát trạng thái mở rộng bậc 3 (`3rd-order LESO`). | `Core/Inc/adrc_controller_stm32.h` |
| **`MODE 2`** | **Hybrid ADRC-RL** | Kết hợp ADRC và phần dư học tăng cường bù trễ & vùng chết. | `Core/Inc/rl_controller_stm32.h` |

### An toàn & Đo hiệu năng thời gian thực (`DWT`)
* **Khôi phục góc ngã:** `FALL_RESUME_DEG = 18.0°` (dựng xe $\le 18^\circ$ tự cân bằng lại khi đang `ARM` trừ khi bị ngắt bằng `DISARM`/`STOP`/`X`).
* **Watchdog & Profiling:** `IWDG = 2000 ms`, `TIM6` ngắt `200 Hz`; đếm chu kỳ phần cứng bằng thanh ghi `DWT->CYCCNT` để đo thời gian suy luận `RLUS`, `MAXUS`, tổng thời gian thực thi vòng lặp và số lần quá hạn `5 ms` / `5.5 ms`.

---

## 2. Kết quả thực nghiệm trên xe thật (`PPO v3`, `MODE 3`)

* **Thời gian giữ thăng bằng:** Trong phiên tinh chỉnh tham số trực tuyến (`ZERO`, `DEAD`, `BOOST`, `LPF`), xe giữ thăng bằng liên tục **`185 s`** không bị đổ (`37.000` chu kỳ điều khiển); đoạn dài nhất chạy với bộ tham số cố định đạt khoảng **`45 s`** (`X_rms = 1.40 cm`).
* **Hiệu năng nhúng đo bằng `DWT` trên STM32L476RG (`80 MHz`):**
  * Thời gian suy luận PPO v3 tại mẫu đo cuối phiên: **`~230 µs`** (dải trong phiên `229–239 µs`).
  * Tổng thời gian thực thi toàn chu kỳ (đọc IMU `I2C1 100 kHz` + Kalman + PPO + xuất PWM): **`~1929 µs`** (dải `1923–1942 µs`).
  * Thống kê quá hạn trong `37.000` chu kỳ: `Exec > 5 ms = 0 / 37.000`, `Per > 5.5 ms = 12 / 37.000` (`~0.032%`).

---

## 3. Giao thức lệnh UART (`USART2` & `LPUART1`, `115200 8N1`)

Có thể gửi lệnh qua **ST-LINK VCP (`USART2`)** hoặc không dây qua **`ESP32_PID_Panel`** nối **`LPUART1`**:

| Lệnh | Chức năng |
| :--- | :--- |
| `ARM` / `DISARM` / `STOP` (hoặc `S`) / `X` | Mở khóa cân bằng / ngắt động cơ (`X` ngắt cứng tức thì ngay trong ngắt RX) |
| `C` / `CALIB` | Hiệu chuẩn tĩnh `ICM-20602` (`300` mẫu, yêu cầu giữ xe đứng yên) |
| `MODE <0..3>` / `PPO` | Chuyển chế độ (`0`: PID, `1`: ADRC, `2`: Hybrid, `3`: PPO) / đặt lại cấu hình chuẩn `PPO v3` |
| `BOOST <0.50..1.50>` | Chỉnh hệ số khuếch đại đầu ra PPO (`mặc định 1.00`) |
| `LPF <0.10..1.00>` | Chỉnh hệ số lọc thông thấp đầu ra PPO (`mặc định 0.70`) |
| `DEAD <0..250>` / `RAMP <1..100>` | Chỉnh bù vùng chết & độ dốc vùng chuyển tiếp (`mặc định 85 / 90`) |
| `ZERO [deg]` / `SETZERO` | Đặt góc cân bằng cơ học (`±15°`) hoặc lấy góc hiện tại (`mặc định 5.15°`) |
| `ENC <0|1>` | Bật/tắt vòng giữ vị trí |
| `LOG <0..3>` | Tốc độ telemetry (`0`: tắt, `1`: `5 Hz MODE=`, `2`: `50 Hz`, `3`: `100 Hz`) |
| `CAP` / `DUMP` | Ghi `200` mẫu tốc độ cao `200 Hz` vào RAM rồi xuất CSV chẩn đoán rung |
| `M <L> <R>` / `PWM <L> <R>` | Chạy xung PWM thủ công kiểm tra hai bánh (nhập `M 0 0` để dừng) |
| `STATUS` / `RSTSTAT` / `HELP` (`?`) | Xem trạng thái + thông số `DWT`, reset thống kê timing, hoặc in danh sách lệnh |

---

## 4. Sơ đồ cấp nguồn & Đấu nối phần cứng đã kiểm chứng

### Cấp nguồn 2 mạch hạ áp (`LM2596`)
Pin **2S 18650** (`7.4 V` / `8.4 V` đầy) $\rightarrow$ công tắc tổng $\rightarrow$ 2 module `LM2596`:

* **Buck `U5` (`+5.00 V`):** Cấp `Nucleo E5V` (`CN7.6`, `JP5 = 2–3`, tháo `JP1`, bỏ trống `VIN`), `ESP32-C6 SuperMini` (`5V`), và `ICM-20602 VCC` (qua LDO `3.3 V` trên module IMU).
* **Buck `U6` (`+6.00 V`, `VM_6V`):** Cấp `TB6612FNG VM` (2 motor `GA12-N20`) và `GA12-N20 ENC VCC`. *(Lưu ý kỹ thuật: trên nguyên mẫu hiện tại `ENC VCC` nối rail `+6V`; ở bản nâng cấp phần cứng nên tách `ENC VCC` sang `3.3 V` hoặc `5 V` để tăng biên độ an toàn GPIO).*
* **Nguồn `+3.3 V` từ Nucleo (`CN6.4`):** Cấp `TB6612FNG VCC` và `ICM-20602 CS`. Tất cả khối nối chung `GND`.

### Đấu nối ngoại vi trên `STM32 NUCLEO-L476RG`
| Khối / Ngoại vi | Chân trên module | Chân Nucleo-L476RG | Ghi chú |
| :--- | :--- | :--- | :--- |
| **ICM-20602 (`I2C1`)** | `VCC` / `GND` / `CS` / `SA0` | `+5V (U5)` / `GND` / `3V3` / `GND` | Địa chỉ `0x68`, `WHO_AM_I = 0x12` |
| **ICM-20602 (`I2C1`)** | `SCL` / `SDA` | `D15` (`PB8`) / `D14` (`PB9`) | `100 kHz`, `DNF = 10` |
| **TB6612FNG (`TIM1`)** | `VM` / `VCC` / `GND` / `STBY` | `+6V (U6)` / `3V3` / `GND` / `A5` (`PC0`) | `10 kHz` PWM |
| **Motor Trái / Phải** | `PWMA/AIN1/AIN2` & `PWMB/BIN1/BIN2` | `D7/D5/D4` & `D8/D10/D2` | `PA8/PB4/PB5` & `PA9/PB6/PA10` |
| **Encoder Trái / Phải** | `C1/C2` (`TIM2`) & `C1/C2` (`TIM3`) | `A0/A1` (`PA0/PA1`) & `D12/D11` (`PA6/PA7`) | `1400 CPR` (`r = 22 mm`) |
| **ESP32-C6 (`LPUART1`)** | `5V` / `GND` / `GPIO18` (hoặc `TX/16`) / `GPIO17` | `+5V (U5)` / `GND` / `D6` (`PB10` RX) / `A4` (`PC1` TX) | `115200 8N1` (`3.3 V` logic) |

---

## 5. Nạp firmware, Panel WiFi & Kiểm thử

1. **Firmware STM32 (`Project_self.ioc`):**
   * Chuyển nhánh `git checkout Project_self`, mở dự án trong **STM32CubeIDE**, chạy `Clean` $\rightarrow$ `Build` $\rightarrow$ `Run / Debug`.
2. **ESP32 WiFi Panel (`ESP32_PID_Panel/ESP32_PID_Panel.ino`):**
   * Nạp bằng Arduino IDE cho **`ESP32C6 Dev Module`**.
   * Kết nối WiFi **`XE_CAN_BANG_WIFI`** (mật khẩu **`12345678`**), mở **`http://192.168.4.1`** để chỉnh trực tiếp `MODE`, `BOOST`, `LPF`, `DEAD`, `RAMP`, `ZERO` và tải file log `.txt`.
3. **Kiểm thử tự động trên Windows (PowerShell):**
   ```powershell
   .\tests\run_tests.ps1
   .\build_check.ps1
   ```
