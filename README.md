# Xe Tự Cân Bằng Hai Bánh (STM32L476RG + ICM-20602 + TB6612FNG + ESP32-C6)

Repository chứa toàn bộ mã nguồn firmware nhúng cho robot tự cân bằng hai bánh trên nền tảng vi điều khiển **STM32 NUCLEO-L476RG** (`STM32L476RGT6`, ARM Cortex-M4F @ `80 MHz` có FPU), cảm biến IMU 6 trục **ICM-20602**, mạch cầu H **TB6612FNG**, 2 động cơ giảm tốc **GA12-N20** tích hợp Encoder (`1400 CPR`) và module **ESP32-C6 SuperMini** giao tiếp WiFi.

---

## 1. Phạm vi hai hướng điều khiển

Dự án tách bạch rõ ràng vai trò của hai hướng điều khiển:

* **Cascade PID (`Project_self_PID`, `Project_self_tuning`, `Project_motion`):** Thực hiện cả **cân bằng đứng yên tại chỗ** lẫn **điều khiển di chuyển từ xa qua điện thoại** (tiến, lùi, rẽ trái/phải qua WiFi WebSocket trên ESP32-C6/S3).
* **Học tăng cường sâu PPO v3 (`Project_self`):** Triển khai suy luận mạng nơ-ron `7D_int` trực tiếp trên STM32 cho bài toán **tự cân bằng đứng yên tại chỗ** (mô hình được huấn luyện trong repo đồng hành [`self_blancing`](https://github.com/nguyenthanhsang2306/self_blancing)). Bài toán điều khiển di chuyển từ xa tiếp tục sử dụng Cascade PID.

---

## 2. Cấu trúc các nhánh (Git Branches)

Repository tổ chức theo mô hình **1 nhánh khung phần cứng nền (`main`) + 4 nhánh firmware chức năng**:

| Nhánh | Vai trò & nội dung chính | Lệnh chuyển nhánh |
| :--- | :--- | :--- |
| **`main`** | **Khung phần cứng & driver nền STM32L476RG:** Clock `80 MHz`, `TIM1` PWM `10 kHz` (`ARR = 999`), `TIM2`/`TIM3` Encoder x4, `TIM6` `200 Hz`, `I2C1` `100 kHz` + `DNF = 10` cho ICM-20602 (Adaptive Kalman + fixed gyro bias), `icm20602.c`, `motor.c`, `pid.c`, `USART2` | `git checkout main` |
| **`Project_self_PID`** | Firmware nền **Cascade PID đứng yên tại chỗ** theo thông số CAD `6.0 V`: PD góc `92.00 / 0.00 / 5.50`, PID vị trí `9.00 / 1.80 / 12.50` (`VEL_FILTER_N = 16`), khóa hướng Yaw `0.30 / 1.20`, `DEAD = 110`, `RAMP = 48`, `ZERO = 1.50°`, tự phục hồi khi dựng `<= 15°` | `git checkout Project_self_PID` |
| **`Project_motion`** | Firmware **cân bằng + điều khiển di chuyển Tap-to-Step qua WiFi** (`ESP32_WiFi_Controller/`): PD `120.00 / 0.00 / 5.00` + `KP2 (2.0°, 1.8×)`, PPID `14.00 / 0.50 / 24.00`, `DEAD = 105`, `RAMP = 90`, `ZERO = 5.00°`, bước đi `8 / 10 / 15 cm`, rẽ `20° / 30° / 45°`, chốt an toàn khởi động `DISARMED` (`'r'` để `ARM`) | `git checkout Project_motion` |
| **`Project_self_tuning`** | Firmware **tinh chỉnh Cascade PID trực tiếp qua UART/WiFi**: PD `115.00 / 0.00 / 6.00` + `KP2 (2.0°, 2.0×)`, PPID `14.00 / 0.50 / 30.00`, `DEAD = 105`, `RAMP = 90`, `ZERO = 5.60°`, kèm `ESP32_PID_Panel/`, `Motor_PID_Panel/` (Windows GUI), `tests/` và `build_check.ps1` | `git checkout Project_self_tuning` |
| **`Project_self`** | Firmware **cân bằng đứng yên đa bộ điều khiển**, mặc định **PPO v3 (`7D_int`)** (`MODE 3`: `DEAD = 85`, `RAMP = 90`, `BOOST = 1.00`, `LPF = 0.70`, `ZERO = 5.15°`), kèm `MODE 0` (Cascade PID), `MODE 1` (ADRC), `MODE 2` (Hybrid ADRC-RL), `ESP32_PID_Panel/`, `tests/` và `build_check.ps1` | `git checkout Project_self` |

---

## 3. Phần cứng & Sơ đồ đấu nối đã kiểm chứng

### 3.1. Kiến trúc cấp nguồn 2 mạch hạ áp (`LM2596`)

Nguồn chính từ pin **2S 18650** (`7.4 V` danh định / `8.4 V` đầy) đi qua công tắc nguồn tổng chia làm hai nhánh hạ áp độc lập để cô lập nhiễu động cơ khỏi khối xử lý:

| Khối cấp nguồn | Đầu ra | Tải được cấp nguồn | Ghi chú phần cứng |
| :--- | :--- | :--- | :--- |
| **Buck `U5` (`LM2596`)** | **`+5.00 V`** | `Nucleo E5V` (`CN7.6`), `ESP32-C6 SuperMini` (`5V`), `ICM-20602` breakout (`VCC`) | Trên Nucleo đặt jumper `JP5 = 2–3` (`E5V`), tháo `JP1`, bỏ trống `VIN`. Module `ICM-20602` dùng LDO `3.3 V` tích hợp từ chân `VCC = 5V`. |
| **Buck `U6` (`LM2596`)** | **`+6.00 V` (`VM_6V`)** | `TB6612FNG VM` (2 motor `GA12-N20`), `GA12-N20` `ENC VCC` | Cấp riêng công suất cho 2 động cơ `6.0 V`. *(Lưu ý kỹ thuật: trên nguyên mẫu hiện tại `ENC VCC` đang lấy từ rail `+6V`; ở bản phần cứng nâng cấp nên tách `ENC VCC` sang `3.3 V` hoặc `5 V` để tăng biên độ an toàn điện áp cho chân GPIO STM32).* |
| **Ổn áp trên Nucleo** | **`+3.3 V` (`CN6.4`)** | `TB6612FNG VCC` (logic), `ICM-20602 CS` | Khóa cứng chế độ I2C cho `ICM-20602` (`CS = 3.3 V`) và cấp logic `3.3 V` cho driver động cơ. |
| **Mass chung (`GND`)** | `0 V` | Pin 2S, `U5`, `U6`, Nucleo, `TB6612FNG`, `ICM-20602`, Encoder, `ESP32-C6` | Tất cả khối phải nối chung `GND`. |

---

### 3.2. Sơ đồ chân kết nối ngoại vi STM32 NUCLEO-L476RG

#### A. Cảm biến IMU `ICM-20602` (`I2C1 @ 100 kHz`, `Timing = 0x30955763`, `DNF = 10`, địa chỉ `0x68`, `WHO_AM_I = 0x12`)
| Chân ICM-20602 | Nối tới | Chức năng |
| :--- | :--- | :--- |
| `VCC` | Rail `+5.00 V` (`U5`) | Nguồn cấp module (qua LDO `3.3 V` trên board IMU) |
| `GND` | `GND` | Mass chung |
| `CS` | `3V3` trên Nucleo | Khóa chế độ giao tiếp I2C |
| `SA0` | `GND` | Cố định địa chỉ I2C `0x68` |
| `SCL` | `D15` (`PB8` — `I2C1_SCL`) | Xung clock I2C (`3.3 V` logic) |
| `SDA` | `D14` (`PB9` — `I2C1_SDA`) | Dữ liệu I2C (`3.3 V` logic) |

#### B. Driver động cơ `TB6612FNG` (`TIM1` PWM `10 kHz`, `ARR = 999`)
| Chân TB6612FNG | Nối tới STM32 / Nguồn | Chức năng |
| :--- | :--- | :--- |
| `VM` | Rail `+6.00 V` (`U6`) | Nguồn công suất 2 động cơ |
| `VCC` | `3V3` trên Nucleo | Nguồn logic `3.3 V` |
| `GND` | `GND` | Mass chung |
| `STBY` | `A5` (`PC0`) | Cho phép / ngắt cứng driver (`LOW` = ngắt an toàn) |
| `PWMA` | `D7` (`PA8` — `TIM1_CH1`) | PWM bánh trái |
| `AIN1` / `AIN2` | `D5` (`PB4`) / `D4` (`PB5`) | Đảo chiều bánh trái |
| `PWMB` | `D8` (`PA9` — `TIM1_CH2`) | PWM bánh phải |
| `BIN1` / `BIN2` | `D10` (`PB6`) / `D2` (`PA10`) | Đảo chiều bánh phải |
| `AO1 / AO2` | `M1 / M2` bánh trái `GA12-N20` | Ngõ ra công suất động cơ trái |
| `BO1 / BO2` | `M1 / M2` bánh phải `GA12-N20` | Ngõ ra công suất động cơ phải |

> Lưu ý: Chân `PB7` được giữ ở mức `LOW` dự phòng, không sử dụng cho điều khiển động cơ.

#### C. Encoder `GA12-N20` (Quadrature x4, tỉ số `1:50` $\rightarrow$ `1400 CPR`, bánh `D = 44 mm`, `r = 22 mm`, `l_com = 32.9 mm`)
| Tín hiệu | Bánh trái (`TIM2`) | Bánh phải (`TIM3`) | Chức năng |
| :--- | :--- | :--- | :--- |
| `ENC VCC` | `+6.00 V` (nguyên mẫu) | `+6.00 V` (nguyên mẫu) | Nguồn nuôi Hall Encoder *(khuyến nghị tách `3.3 V`/`5 V` ở bản nâng cấp)* |
| `GND` | `GND` | `GND` | Mass chung |
| `C1 / Pha A` | `A0` (`PA0` — `TIM2_CH1`) | `D12` (`PA6` — `TIM3_CH1`) | Xung kênh A |
| `C2 / Pha B` | `A1` (`PA1` — `TIM2_CH2`) | `D11` (`PA7` — `TIM3_CH2`) | Xung kênh B |

#### D. Giao tiếp UART & `ESP32-C6 SuperMini` (`115200 8N1`, logic `3.3 V`)
| Cổng UART | Chân STM32 | Kết nối | Ghi chú |
| :--- | :--- | :--- | :--- |
| **`LPUART1`** | `D6` (`PB10` — RX), `A4` (`PC1` — TX) | `ESP32 GPIO18` (TX, nhân bản sang `TX/GPIO16`) $\rightarrow$ `D6`, `A4` $\rightarrow$ `ESP32 GPIO17` (RX) | Dùng làm cầu nối UART chính với ESP32 (không phụ thuộc cầu hàn `SB62/SB63` của Nucleo) |
| **`USART2`** | `PA2` (TX), `PA3` (RX) | ST-LINK Virtual COM Port (USB) | Nạp/theo dõi telemetry & gửi lệnh CLI từ máy tính |

#### E. Giao diện trên board Nucleo & Chu kỳ thời gian thực
* **`TIM6`:** Ngắt `200 Hz` (`Ts = 5 ms`) cho vòng điều khiển trong; vòng ngoài vị trí chạy tại `50 Hz` (`20 ms`).
* **Nút nhấn `B1` (`PC13`):** Cắt động cơ / hiệu chuẩn lại IMU tùy theo cấu hình nhánh.
* **Đèn `LD2` (`PA5`):** Báo trạng thái hoạt động (`BALANCE`, `FALL_WAIT` hoặc lỗi/ngắt an toàn).

---

## 4. Cấu trúc mã nguồn trên nhánh `main`

Nhánh `main` chỉ giữ **bộ khung phần cứng & driver nền** để làm gốc đồng bộ cho các nhánh chức năng:

* `Core/Inc/board_config.h` — Ánh xạ chân, tham số `TIM1/TIM2/TIM3/TIM6`, cấu hình `I2C1 @ 100 kHz + DNF=10`, timeout DWT `2.2 ms` (retry `1.8 ms`), ngưỡng Kalman & thông số cơ khí (`r = 0.022 m`, `1400 CPR`).
* `Core/Src/icm20602.c` & `Core/Inc/icm20602.h` — Driver `ICM-20602` qua `I2C1`, đọc DLPF Gyro `92 Hz` / Accel `44.8 Hz`, bù fixed gyro bias tĩnh, bộ lọc Kalman thích nghi chống lệch gia tốc ngang.
* `Core/Src/motor.c` & `Core/Inc/motor.h` — Điều khiển `TB6612FNG` qua `TIM1` `10 kHz`, soft deadband chống khựng hộp số N20, đọc quadrature encoder `TIM2`/`TIM3`.
* `Core/Src/pid.c` & `Core/Inc/pid.h` — Khối tính PID cơ sở và chống bão hòa tích phân.
* `Core/Src/main.c`, `stm32l4xx_it.c`, `stm32l4xx_hal_msp.c` — Khởi tạo ngoại vi HAL/CMSIS và vòng nền.

---

## 5. Quy trình biên dịch, nạp firmware & kiểm tra nguội

### Biên dịch và nạp bằng STM32CubeIDE
1. Chuyển sang nhánh chức năng bạn muốn sử dụng (ví dụ `git checkout Project_self_tuning`, `Project_motion`, `Project_self_PID` hoặc `Project_self`).
2. Mở STM32CubeIDE $\rightarrow$ `File` $\rightarrow$ `Import...` $\rightarrow$ `General` $\rightarrow$ `Existing Projects into Workspace`, chọn thư mục repo.
3. Chạy `Project` $\rightarrow$ `Clean...`, sau đó nhấn `Ctrl + B` để biên dịch và kiểm tra `0 Errors` trước khi `Run / Debug`.

### Kiểm tra nguội trước khi cho xe tự cân bằng
> Giữ xe đứng yên khoảng `0.7–1.0 s` ngay sau khi cấp nguồn để IMU kiểm tra trạng thái tĩnh (`IMU_MOVING`) và khởi tạo góc ban đầu.

1. Khi motor đang tắt (`STOPPED` / `DISARMED`), dựng xe thẳng đứng và quan sát góc Pitch đo được (gần $0^\circ$ quanh `DEFAULT_ZERO_DEG`).
2. Nghiêng xe về phía **tiến** $\rightarrow$ góc Pitch phải tăng dương đúng quy ước (`IMU_TILT_AXIS = 1`, `DEFAULT_CONTROL_SIGN = -1`).
3. Đẩy xe lăn **tiến** bằng tay $\rightarrow$ xung Encoder cả hai bánh trái/phải phải cùng tăng dương (`DEFAULT_ENC_LEFT_SIGN = 1`, `DEFAULT_ENC_RIGHT_SIGN = -1`).

---

## 6. Tóm tắt kết quả thực nghiệm đã kiểm chứng

* **Cascade PID đứng yên tại chỗ:** Đạt đoạn cân bằng dài nhất `S6 = 301.0 s` với sai số vị trí `X_rms = 0.56 cm` (tính gộp `S6 + S7` đạt `340.2 s`, `X_rms = 0.54 cm`).
* **PPO v3 (`7D_int`) đứng yên tại chỗ (`Project_self`):** Giữ thăng bằng liên tục `185 s` không đổ trong phiên tinh chỉnh tham số trực tuyến (đoạn giữ nguyên cấu hình dài nhất khoảng `45 s`, `X_rms = 1.40 cm`). Bộ đếm DWT ghi nhận thời gian suy luận mạng `~230 µs` (`229–239 µs`), tổng thời gian thực thi vòng lặp `~1929 µs` (`1923–1942 µs`), vượt hạn thực thi `Exec > 5 ms = 0 / 37.000` chu kỳ và `Per > 5.5 ms = 12 / 37.000` chu kỳ.
* **Cascade PID điều khiển di chuyển (`Project_motion`):** Hỗ trợ ra lệnh tiến/lùi từng bước (`8 / 10 / 15 cm`) và rẽ góc (`20° / 30° / 45°`) qua điện thoại kết nối WiFi SoftAP `XE_CAN_BANG_WIFI`.
