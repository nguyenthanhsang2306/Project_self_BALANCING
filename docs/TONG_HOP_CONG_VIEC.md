# TỔNG HỢP NHỮNG CÔNG VIỆC ĐÃ THỰC HIỆN — DỰ ÁN XE 2 BÁNH TỰ CÂN BẰNG (STM32L476RG)

Tài liệu này tóm tắt toàn bộ các nội dung, mã nguồn, cấu hình phần cứng và định hướng mở rộng đã thực hiện cho hệ thống xe 2 bánh tự cân bằng sử dụng **STM32 Nucleo-L476RG**, mạch cầu H **TB6612FNG**, động cơ **GA12-N20**, cảm biến **MPU6050** và module **ESP32**.

---

## 1. Kiến thức nền tảng về PID & Các thông số cân bằng

* **Vị trí cấu hình PID trong mã nguồn:** Hàm `BalanceController_Init()` trong file `Core/Src/balance_controller.c` (khởi tạo `pid_angle` và `pid_speed`).
* **3 phương pháp xác định hệ số PID:**
  1. **Manual Tuning (Thực nghiệm — khuyên dùng):** Tắt vòng tốc độ, đặt `Ki = 0`, tăng dần `Kp` đến khi xe có lực phản kháng và lắc nhẹ $\rightarrow$ tăng dần `Kd` để dập tắt dao động.
  2. **Ziegler-Nichols:** Tìm độ lợi tới hạn $K_u$ và chu kỳ dao động $T_u$ để suy ra thông số ban đầu.
  3. **Mô hình hóa toán học / MATLAB Simulink:** Xây dựng phương trình con lắc ngược, tuyến tính hóa quanh $\theta \approx 0$ và dùng PID Tuner / LQR.
* **4 yếu tố vật lý bắt buộc phải kiểm tra ngoài PID:**
  1. **Điểm cân bằng cơ khí tĩnh (`nominal_balance_angle`):** Cài đặt qua `BalanceController_SetZeroAngle()` trong `main.c`.
  2. **Vùng chết động cơ (`deadband`):** Bù ma sát tĩnh hộp số (mặc định `120` trong `Motor_Init()`).
  3. **Chiều quay phản hồi âm:** Nghiêng xe về trước thì bánh phải quay tới để đỡ; nếu ngược cần đảo 2 dây động cơ.
  4. **Hướng gắn cảm biến MPU6050:** Trục đo `pitch_acc` và `gyro_rate_pitch` trong `mpu6050.c` phải trùng với trục nghiêng của xe.

---

## 2. Hoàn thiện dự án `Project_self` (Tự cân bằng đứng yên tại chỗ)

Toàn bộ thư viện điều khiển đã được tích hợp vào dự án STM32CubeIDE `Project_self` và đồng bộ khớp 100% với sơ đồ cắm dây thực tế.

### 2.1. Các file đã đưa vào & chỉnh sửa
* **Header (`Project_self/Core/Inc/`):** `mpu6050.h`, `pid.h`, `motor.h`, `balance_controller.h`, dọn sạch include thừa trong `main.h`.
* **Source (`Project_self/Core/Src/`):** `mpu6050.c`, `pid.c`, `motor.c`, `balance_controller.c`, `main.c`.
* **Cấu hình CubeMX:** Cập nhật `Project_self/Project_self.ioc` theo đúng ngoại vi thực tế.

### 2.2. Sơ đồ phần cứng đã ánh xạ vào code
| Bộ phận | Chân thiết bị | Chân STM32 Nucleo-L476RG | Chức năng / Cấu hình |
| :--- | :--- | :--- | :--- |
| **TB6612FNG** | `STBY` | `PC0` (Lỗ **A5**) | GPIO Output, tự động kéo mức `HIGH` |
| **Bánh Trái (A)** | `PWMA` | `PA8` (Lỗ **D7**) | `TIM1_CH1` (PWM 10 kHz, PSC=7, ARR=999, bật `MOE`) |
| **Bánh Trái (A)** | `AIN1` / `AIN2` | `PB4` (**D5**) / `PB5` (**D4**) | GPIO Output điều khiển chiều quay |
| **Bánh Phải (B)** | `PWMB` | `PA9` (Lỗ **D8**) | `TIM1_CH2` (PWM 10 kHz, bật `MOE`) |
| **Bánh Phải (B)** | `BIN1` / `BIN2` | `PB6` (**D10**) / `PA10` (**D2**) | GPIO Output (`motor.c` đồng bộ song song cả `PA10` và `PB7`) |
| **MPU6050** | `SCL` / `SDA` | `PB8` (**D15**) / `PB9` (**D14**) | `I2C1` đọc Accel/Gyro + lọc Kalman 1D |
| **Ngắt điều khiển** | Nội bộ | `TIM6` | Ngắt định thời 5 ms (200 Hz, PSC=7999, ARR=49) |
| **Debug / UART** | TX / RX | `PA2` (**D1**) / `PA3` (**D0**) | `USART2` (115200 baud) truyền telemetry Serial Plotter |

### 2.3. Tối ưu cho phần cứng không gắn Encoder
* Động cơ GA12-N20 chỉ nối 2 dây nguồn ngoài (`M1`, `M2`) vào `AO1/AO2` và `BO1/BO2`.
* Trong `balance_controller.c`, đã thêm điều kiện kiểm tra: khi `htim_enc_left == NULL && htim_enc_right == NULL`, hệ thống tự động bỏ qua vòng PID vận tốc để tránh tích phân sai số và chạy thuần **PD vòng góc**.
* Trong `motor.c`, đã bổ sung `__HAL_TIM_MOE_ENABLE(htim_pwm)` bắt buộc cho Advanced Timer `TIM1`.

---

## 3. Tạo dự án `Project_Motion` (Vừa cân bằng vừa di chuyển)

Tách riêng dự án thứ 2 độc lập với `Project_self` để vừa dễ tune PID vừa dễ demo điều khiển từ xa.

* **Nguyên lý di chuyển:**
  * **Tiến / Lùi:** Dời góc đặt mục tiêu (`target_angle = nominal_balance_angle + target_speed`) nghiêng một góc nhỏ (tối đa $\pm 3.5^\circ$) để xe vừa chạy theo trọng tâm vừa giữ thăng bằng.
  * **Rẽ trái / phải:** Điều khiển vi sai (`left_pwm = balance_pwm + turn`, `right_pwm = balance_pwm - turn`).
* **Các cập nhật trong `Project_Motion`:**
  * Đổi tên dự án trong `.project` và `Project_Motion.ioc` để có thể Import song song với `Project_self` trong STM32CubeIDE.
  * Cập nhật `Project_Motion/Core/Src/balance_controller.c` cho phép nhận góc nghiêng mục tiêu trực tiếp từ `target_speed` khi không gắn encoder.
  * Bổ sung ngắt nhận UART (`HAL_UART_RxCpltCallback`, `HAL_UART_ErrorCallback`) trong `Project_Motion/Core/Src/main.c` nhận lệnh điều khiển (115200 baud):
    * `W`: Tăng góc nghiêng tiến ($+1^\circ$/lần, tối đa $+3.5^\circ$).
    * `S`: Giảm góc nghiêng / chạy lùi ($-1^\circ$/lần, tối đa $-3.5^\circ$).
    * `A` / `D`: Rẽ trái / phải vi sai ($\pm 150$ PWM).
    * `Space` / `X`: Dừng xe và tự đứng yên cân bằng ở góc $0^\circ$.

---

## 4. Xây dựng cầu nối WiFi bằng ESP32 & Nâng cấp hỗ trợ ESP32-S3

Thay vì chỉ điều khiển qua cáp USB (PuTTY) hoặc Bluetooth HC-05, đã xây dựng giải pháp dùng **ESP32** / **ESP32-S3** làm Web Server WiFi trung gian cho STM32 (dùng được trên cả iPhone lẫn Android thông qua trình duyệt web mà không cần cài thêm app).

### 4.1. Mã nguồn Arduino đa năng (`ESP32_WiFi_Controller/ESP32_WiFi_Controller.ino`)
* **Phát WiFi riêng biệt (Access Point):** Tên mạng `XE_CAN_BANG_WIFI`, mật khẩu `12345678`.
* **Giao diện Web cảm ứng Dark Mode (HTML5/CSS3):** Truy cập tại địa chỉ `http://192.168.4.1`, tích hợp các nút bấm cảm ứng không độ trễ: **TIẾN (`w`) / LÙI (`s`) / TRÁI (`a`) / PHẢI (`d`) / DỪNG (`x`)**.
* **Cơ chế tự động tương thích cả 2 dòng chip:**
  * Sử dụng macro tiền xử lý `#if defined(CONFIG_IDF_TARGET_ESP32S3)` để code tự động chuyển đổi cấu hình UART theo loại bo mạch được chọn trong Arduino IDE mà không cần sửa code thủ công.

### 4.2. Sơ đồ ánh xạ chân UART giữa ESP32 / ESP32-S3 và STM32 Nucleo
| Dòng vi điều khiển | Chân TX (Truyền lệnh) | Chân RX (Nhận dữ liệu) | Chân trên STM32 Nucleo-L476RG | Cổng UART sử dụng |
| :--- | :--- | :--- | :--- | :--- |
| **ESP32-S3** *(Mới)* | **GPIO 18** | **GPIO 17** | **D0** (`PA3`/RX) & **D1** (`PA2`/TX) | `UART1` (tránh xung đột Octal PSRAM) |
| **ESP32 thường** | **GPIO 17** (`TX2`) | **GPIO 16** (`RX2`) | **D0** (`PA3`/RX) & **D1** (`PA2`/TX) | `UART2` |
| **Chân nguồn & Mass** | **5V / VIN / VBUS** | **GND** | **Lỗ 5V (CN6)** & **Lỗ GND** | Cấp nguồn nuôi bo WiFi |

### 4.3. Thiết lập nạp code và xử lý lỗi trên Arduino IDE cho ESP32-S3
1. **Cấu hình Menu Tools chuẩn:**
   * **Board:** `ESP32S3 Dev Module`
   * **USB CDC On Boot:** `Enabled` *(Bắt buộc bật để log `Serial.print` hiển thị được qua cổng Type-C)*
   * **Upload Mode:** `UART0 / Hardware CDC`
2. **Khắc phục lỗi nạp code thực tế:**
   * **Lỗi `Upload error: Failed uploading: no upload port provided`:** Do chưa tích chọn cổng COM trong menu **Tools $\rightarrow$ Port**.
   * **Phân biệt 2 cổng Type-C trên mạch ESP32-S3:** Ưu tiên cắm vào cổng ghi **`COM`** hoặc **`UART`** (qua chip nạp ngoài CH340/CP2102) để máy tính dễ nhận diện driver.
   * **Chế độ Bootloader bằng tay:** Nếu cắm cổng **`USB`** mà máy tính không nhận cổng COM, thao tác: **Giữ nút `BOOT` $\rightarrow$ Bấm nhả nút `RST` (Reset) $\rightarrow$ Thả nút `BOOT`** để ép chip vào chế độ nạp firmware.

* **File hướng dẫn chi tiết riêng:** [`HUONG_DAN_ESP32_WIFI.md`](file:///c:/Users/Nguyen%20Thanh%20Sang/OneDrive/Tài%20liệu/nhập%20môn%20lập%20trình%20nhúng/xe%20cân%20bằng/HUONG_DAN_ESP32_WIFI.md) (đã cập nhật đầy đủ bảng đấu dây và hướng dẫn cấu hình cho cả 2 dòng chip).

---

## 5. Hệ thống hóa tài liệu hướng dẫn (`README_HUONG_DAN.md`)

Đã viết lại toàn bộ `README_HUONG_DAN.md` bao gồm:
1. Sơ đồ đấu nối chi tiết từng lỗ cắm trên board Nucleo-L476RG (TB6612FNG, GA12-N20, MPU6050, ESP32).
2. Thông số cấu hình STM32CubeMX (`TIM1`, `TIM6`, `I2C1`, `USART2`, `GPIO`).
3. Giải thích đầy đủ **4 nhóm file trong dự án STM32CubeIDE** (Application Code, System/Interrupts CubeMX, Drivers ST/ARM, và file cấu hình gốc `.ioc`/`.ld`/`.project`).
4. So sánh và hướng dẫn Import song song 2 dự án `Project_self` & `Project_Motion`.
5. Quy trình hiệu chỉnh (Tune) $K_p, K_d$ thực tế và phần mở rộng điều khiển WiFi bằng ESP32.

---

## 6. Định hướng mở rộng: Huấn luyện AI thay thế / kết hợp PID (TinyML)

Đã trao đổi và phác thảo lộ trình 3 bước để ứng dụng AI lên STM32L476RG (lõi Cortex-M4F có FPU):
1. **Giai đoạn 1:** Cho xe đứng vững bằng PID trước, sau đó thu thập dữ liệu log thực tế qua UART: $[\theta, \dot{\theta}] \rightarrow \text{PWM}$.
2. **Giai đoạn 2:** Huấn luyện mô hình trên máy tính (Python) theo 1 trong 2 hướng:
   * **Imitation Learning:** Train mạng MLP nhỏ gọn (2 input $\rightarrow$ 2 tầng ẩn 8 nơ-ron $\rightarrow$ 1 output) học bắt chước bộ điều khiển PID.
   * **Reinforcement Learning (PPO / SAC):** Train trong môi trường mô phỏng vật lý (Gymnasium / PyBullet / MATLAB Simulink).
3. **Giai đoạn 3:** Xuất mô hình (`.onnx` / `.tflite`) sang mã C thông qua **STM32Cube.AI (X-CUBE-AI)** hoặc **TFLite for Microcontrollers** để chạy suy luận thời gian thực trong vòng lặp 5 ms trên STM32.

---

## 7. Cập nhật phần cứng & Ước lượng vật lý từ CAD (ICM-20602, nguồn 6.0V, Encoder 5V)

Giai đoạn tiếp theo đã nâng cấp phần cứng thực tế (bổ sung Encoder, chuyển sang IMU **TDK ICM-20602**, cấp nguồn motor qua mạch ổn áp `6.0V`) và mô hình hóa thông số từ bản vẽ CAD [`Khung_Frame.step`](file:///C:/Users/Nguyen%20Thanh%20Sang/.gemini/antigravity/brain/d7b985a7-78f6-4519-bd21-8d6f15daf57d/.user_uploaded/media_1795728240045_dc6f7c37.step):

* **Vi điều khiển & Định thời:** STM32L476RG Nucleo-64 (`80 MHz`, `IWDG = 500 ms`), `TIM1` PWM 10 kHz (`ARR = 999`), `TIM6` ngắt vòng lặp cứng `200 Hz` (`5 ms`).
* **Cảm biến IMU mới:** **TDK ICM-20602** (`WHO_AM_I = 0x12`, I2C1 `0x68`, `CS -> 3V3`, `SA0 -> GND`).
* **Động cơ, Encoder & Nguồn:**
  * Nguồn motor ổn áp **`VM = 6.0V`** qua driver TB6612FNG; nguồn Hall Encoder **`5V`** nối vào `TIM2` (`PA0/PA1`) và `TIM3` (`PA6/PA7`) — các chân `FT` (5V-tolerant) của STM32L476RG, `1400 CPR` (hộp số `1:50`).
* **Thông số cơ khí & CAD (`Khung_Frame.step`):**
  * Khung 2 tầng (`120 × 86.5 × 2.5 mm`) + 4 trụ nhựa trong suốt (`Ø8 × 90 mm`), khay pin 2×18650 tầng dưới (`Z = 0..20 mm`), Nucleo + breadboard tầng trên (`Z = 80..101.5 mm`), trục bánh ở `Z = 10 mm`.
  * Bánh xe `D = 44 mm` (`WHEEL_RADIUS_M = 0.022f`), vệt bánh `W = 150 mm` (`~26.5 xung/độ` quay yaw).
  * Ước lượng động lực học từ CAD: khối lượng `M ≈ 0.35 kg`, độ cao khối tâm `l_com = 32.9 mm` (`COM_HEIGHT_M = 0.033f`), mô-men quán tính nghiêng `J_com ≈ 0.00070 kg·m²`, mô-men quán tính yaw `I_yaw ≈ 0.00045 kg·m²`.

### Bảng sơ đồ đấu nối cập nhật đầy đủ (Encoder + ICM-20602 + ESP32-C6)

| Bộ phận | Chân thiết bị | Chân STM32 Nucleo-L476RG | Ghi chú cấu hình |
| :--- | :--- | :--- | :--- |
| **ICM-20602** | `VCC` / `GND` / `CS` / `SA0` | `3V3` / `GND` / `3V3` / `GND` | `CS -> 3V3` (I2C), `SA0 -> GND` (`0x68`), ưu tiên nối `GND` trực tiếp vào Nucleo |
| **ICM-20602** | `SCL` / `SDA` | `PB8` (**D15**) / `PB9` (**D14**) | `I2C1` Open-Drain + Pull-up |
| **TB6612FNG** | `STBY` | `PC0` (**A5**) | Kéo `LOW` khi `STOP` / `FAULT` / `FALL_WAIT` |
| **Motor Trái (A)** | `PWMA` / `AIN1` / `AIN2` | `PA8` (**D7**) / `PB4` (**D5**) / `PB5` (**D4**) | `TIM1_CH1`, `DEFAULT_LEFT_SIGN = -1` |
| **Motor Phải (B)** | `PWMB` / `BIN1` / `BIN2` | `PA9` (**D8**) / `PB6` (**D10**) / `PA10` (**D2**) | `TIM1_CH2`, `PB7` giữ `LOW`, `DEFAULT_RIGHT_SIGN = -1` |
| **Encoder Trái** | `CH1` / `CH2` | `PA0` (**A0**) / `PA1` (**A1**) | `TIM2` x4 (`1400 CPR`), `DEFAULT_ENC_LEFT_SIGN = 1` |
| **Encoder Phải** | `CH1` / `CH2` | `PA6` (**D12**) / `PA7` (**D11**) | `TIM3` x4 (`1400 CPR`), `DEFAULT_ENC_RIGHT_SIGN = -1` |
| **ESP32-C6 / USB** | `LPUART1` / `USART2` | `PB10` (**D6**)/`PC1` (**A4**) & `PA3`/`PA2` | Song song `115200 8N1` |

---

## 8. Di chuyển hoàn toàn từ MPU6050 sang TDK ICM-20602

* **Đổi tên file & đồng bộ API trên cả 3 dự án (`Project_self_tuning`, `Project_Self_PID`, `Project_Motion` + cập nhật `Project_self_BALANCING`):**
  * Thay `mpu6050.h/.c` thành [`icm20602.h`](file:///c:/Users/Nguyen%20Thanh%20Sang/OneDrive/T%C3%A0i%20li%E1%BB%87u/nh%E1%BA%ADp%20m%C3%B4n%20l%E1%BA%ADp%20tr%C3%ACnh%20nh%C3%BAng/xe%20c%C3%A2n%20b%E1%BA%B1ng/Project_self_tuning/Core/Inc/icm20602.h) (`ICM20602_H_`) và [`icm20602.c`](file:///c:/Users/Nguyen%20Thanh%20Sang/OneDrive/T%C3%A0i%20li%E1%BB%87u/nh%E1%BA%ADp%20m%C3%B4n%20l%E1%BA%ADp%20tr%C3%ACnh%20nh%C3%BAng/xe%20c%C3%A2n%20b%E1%BA%B1ng/Project_self_tuning/Core/Src/icm20602.c); xóa sạch file cũ trong `Core/` tránh lỗi trùng hàm khi STM32CubeIDE biên dịch.
  * Đổi đồng bộ `MPU6050_t` → `ICM20602_t` và các hàm `ICM20602_Init`, `ICM20602_Calibrate`, `ICM20602_ReadData`, `ICM20602_UpdateAngle`, `ICM20602_SetAxis`, `ICM20602_SetLinearAccel`.
* **Chuỗi khởi tạo chuẩn Datasheet TDK ICM-20602:**
  * Chỉ nhận `WHO_AM_I` (`0x75`) là `0x12` (ICM-20602) hoặc `0x11` (ICM-20600), bỏ `0x68/0x69` của MPU6050.
  * Thực hiện đúng trình tự: `0x6B = 0x80` (`DEVICE_RESET`, chờ `100 ms`) → `0x68 = 0x03` (`SIGNAL_PATH_RESET` xóa đường lọc Accel + Temp, chờ `15 ms`) → `0x6B = 0x01` (thoát Sleep, Auto-PLL, chờ `15 ms`) → cấu hình thanh ghi cố định (`0x70 = 0x00` bật I2C, `0x6C = 0x00`, `0x1A` Gyro DLPF, `0x1D` Accel DLPF, `0x19 = 0x00` ODR 1 kHz, `0x1B = 0x08` ±500 dps, `0x1C = 0x00` ±2g, `0x38 = 0x01` `DATA_RDY_INT_EN`).
* **Bảo toàn & gia cố Kalman 1D:**
  * Đọc burst 15 byte từ `0x3A` (`INT_STATUS` + 14 byte cảm biến) để kiểm tra cờ `DATA_RDY_INT`.
  * Giữ Kalman 1D + bù gia tốc ngang bánh xe (`a_wheel_filt`) + `R` thích nghi + đóng băng `kalman.bias` khi xe tăng tốc/rung.
  * Thêm kiểm tra đứng yên khi calib (`IMU_CALIB_SAMPLES = 300U`, phát hiện rung `IMU_MOVING`) và đọc I2C có giới hạn cứng bằng bộ đếm chu kỳ DWT (tránh treo vòng 200 Hz bởi timeout `25 ms` của HAL).

---

## 9. Tối ưu vòng điều khiển Cascade PID cho khung CAD & nguồn 6.0V

Đã đồng bộ các cải tiến trong [`balance_controller.c`](file:///c:/Users/Nguyen%20Thanh%20Sang/OneDrive/T%C3%A0i%20li%E1%BB%87u/nh%E1%BA%ADp%20m%C3%B4n%20l%E1%BA%ADp%20tr%C3%ACnh%20nh%C3%BAng/xe%20c%C3%A2n%20b%E1%BA%B1ng/Project_self_tuning/Core/Src/balance_controller.c) và [`motor.c`](file:///c:/Users/Nguyen%20Thanh%20Sang/OneDrive/T%C3%A0i%20li%E1%BB%87u/nh%E1%BA%ADp%20m%C3%B4n%20l%E1%BA%ADp%20tr%C3%ACnh%20nh%C3%BAng/xe%20c%C3%A2n%20b%E1%BA%B1ng/Project_self_tuning/Core/Src/motor.c):

1. **Vòng trong (200 Hz):** PD góc thuần (`DEFAULT_KI = 0.00f`, có nhánh short-circuit trong [`pid.c`](file:///c:/Users/Nguyen%20Thanh%20Sang/OneDrive/T%C3%A0i%20li%E1%BB%87u/nh%E1%BA%ADp%20m%C3%B4n%20l%E1%BA%ADp%20tr%C3%ACnh%20nh%C3%BAng/xe%20c%C3%A2n%20b%E1%BA%B1ng/Project_self_tuning/Core/Src/pid.c) nhằm loại bỏ tích phân kép gây dao động qua độ rơ hộp số N20).
2. **Vòng ngoài (50 Hz):** PID giữ vị trí **khối tâm** (`x_com = x_wheel + COM_HEIGHT_M * sin(theta)`, `v_com` lọc thông thấp `VEL_FILTER_N = 16.0f`); khi trượt quá `0.60 m`, `rebase_position_origin()` đưa gốc `x = 0` nhưng giữ `pid_pos.integral`.
3. **Khóa hướng Yaw tại chỗ (200 Hz):** PD kết hợp hiệu xung encoder 2 bánh và `imu.gyro_rate_yaw`, nhường headroom cho cân bằng góc và tự cắt khi nghiêng `> 12°`.
4. **Bù vùng chết mềm & an toàn driver:** Tham số `DEAD` + `RAMP` (`deadband_ramp`) chỉnh live, giữ micro-deadzone `±2`, bỏ `TIM_EGR_UG` khi đảo chiều PWM, và kéo `STBY = LOW` khi vào trạng thái chờ dựng xe `FALL_WAIT` (`> 35°` tắt motor, `<= 15°` tự bật lại).

---

## 10. Nâng cấp `Project_self_tuning` v4.0 & `Motor_PID_Panel` v4.2

* **Firmware [`app.c`](file:///c:/Users/Nguyen%20Thanh%20Sang/OneDrive/T%C3%A0i%20li%E1%BB%87u/nh%E1%BA%ADp%20m%C3%B4n%20l%E1%BA%ADp%20tr%C3%ACnh%20nh%C3%BAng/xe%20c%C3%A2n%20b%E1%BA%B1ng/Project_self_tuning/Core/Src/app.c) (`PID_PANEL PROTO=3 FW=Project_self_tuning-v4.0`):**
  * Cho phép chỉnh live trong RAM: `PID`, `PPID`, `YPID`, `ZERO`, `SETZERO`, `DEAD`, `RAMP`, `LIMIT`, `ENC 0/1`, `CPR`, kèm test motor `M a b`, `C` (calib), `ARM`, `X` (dừng khẩn), `STATUS`, `DIAG`.
* **Công cụ PC [`Motor_PID_Panel`](file:///c:/Users/Nguyen%20Thanh%20Sang/OneDrive/T%C3%A0i%20li%E1%BB%87u/nh%E1%BA%ADp%20m%C3%B4n%20l%E1%BA%ADp%20tr%C3%ACnh%20nh%C3%BAng/xe%20c%C3%A2n%20b%E1%BA%B1ng/Motor_PID_Panel/Program.cs) v4.2:**
  * Đồ thị thời gian thực (`ANG - ZERO`, `TREF`, `PWM / 50`), poll 150 ms, hỗ trợ đầy đủ `PPID` / `YPID` / `RAMP` / `EDIR` / `YSIGN` / `SETZERO`, nút nhích `-`/`+`, 3 preset `6.0V` (`Êm / Chuẩn / Cứng`), copy khối macro `board_config.h`, và xuất log (`PID_log_*.txt`).
  * Đã build sạch (`csc.exe /warn:4 /warnaserror+`) và chạy đạt cả `--self-test`, `--ui-test`, `--render-preview`.

---

## 11. Hiệu chuẩn tĩnh 12.000 mẫu ICM-20602 & Cứng hóa I2C 100 kHz (`Project_self_tuning`)

### 11.1. Tích hợp dữ liệu đo tĩnh 180 giây (`20261127_141016`, 36.107 mẫu @ 200 Hz)
Từ đoạn tĩnh 12.000 mẫu `[90, 150)s` ở `29.39 °C` (kiểm chứng chéo đoạn `[30, 60)s` sai số dư `< 0.009 °/s`):
* Khóa cố định 3 offset gyro theo **LSB** (`65.5 LSB/(°/s)`, thang `±500 °/s`) trong [`board_config.h`](file:///c:/Users/Nguyen%20Thanh%20Sang/OneDrive/T%C3%A0i%20li%E1%BB%87u/nh%E1%BA%ADp%20m%C3%B4n%20l%E1%BA%ADp%20tr%C3%ACnh%20nh%C3%BAng/xe%20c%C3%A2n%20b%E1%BA%B1ng/Project_self_tuning/Core/Inc/board_config.h#L76-L85):
  * `IMU_USE_FIXED_GYRO_BIAS = 1`
  * `IMU_GYRO_X_OFFSET_LSB = -8.784917f`
  * `IMU_GYRO_Y_OFFSET_LSB = 21.700750f`
  * `IMU_GYRO_Z_OFFSET_LSB = -14.417417f`
* Trong [`icm20602.c`](file:///c:/Users/Nguyen%20Thanh%20Sang/OneDrive/T%C3%A0i%20li%E1%BB%87u/nh%E1%BA%ADp%20m%C3%B4n%20l%E1%BA%ADp%20tr%C3%ACnh%20nh%C3%BAng/xe%20c%C3%A2n%20b%E1%BA%B1ng/Project_self_tuning/Core/Src/icm20602.c#L302-L400): nạp sẵn 3 offset LSB khi `Init`, giữ cố định khi bấm `C` (chỉ kiểm tra đứng yên, lấy góc ban đầu từ Accel và reset `kalman.bias = 0`), chỉ trừ **1 lần duy nhất** tại `ICM20602_ReadData()`.
* Đồng bộ phần cứng DLPF đúng điều kiện lúc đo: `ICM20602_GYRO_DLPF_CFG = 2U` (`92 Hz / 3.9 ms`), `ICM20602_ACCEL_DLPF_CFG = 3U` (`44.8 Hz`), giữ `GYRO_LPF_ALPHA = 0.55f`.

### 11.2. Xử lý triệt để lỗi rớt `I2C_READ` khi motor kéo dòng cao
Khi chạy nặng (`A = B = 999` hoặc đảo chiều mạnh), gai nhiễu EMI trên dây jumper từng gây rớt bus I2C và ngắt `FAULT I2C_READ`. Đã khắc phục trong `Project_self_tuning` qua [`main.c`](file:///c:/Users/Nguyen%20Thanh%20Sang/OneDrive/T%C3%A0i%20li%E1%BB%87u/nh%E1%BA%ADp%20m%C3%B4n%20l%E1%BA%ADp%20tr%C3%ACnh%20nh%C3%BAng/xe%20c%C3%A2n%20b%E1%BA%B1ng/Project_self_tuning/Core/Src/main.c#L190-L216), [`board_config.h`](file:///c:/Users/Nguyen%20Thanh%20Sang/OneDrive/T%C3%A0i%20li%E1%BB%87u/nh%E1%BA%ADp%20m%C3%B4n%20l%E1%BA%ADp%20tr%C3%ACnh%20nh%C3%BAng/xe%20c%C3%A2n%20b%E1%BA%B1ng/Project_self_tuning/Core/Inc/board_config.h#L86-L93) và [`icm20602.c`](file:///c:/Users/Nguyen%20Thanh%20Sang/OneDrive/T%C3%A0i%20li%E1%BB%87u/nh%E1%BA%ADp%20m%C3%B4n%20l%E1%BA%ADp%20tr%C3%ACnh%20nh%C3%BAng/xe%20c%C3%A2n%20b%E1%BA%B1ng/Project_self_tuning/Core/Src/icm20602.c#L58-L212):
* Hạ tốc độ `I2C1` từ `200 kHz` xuống **`100 kHz`** (`IMU_I2C_TIMING = 0x30955763U`) và tăng bộ lọc nhiễu số **`IMU_I2C_DNF = 10U`** (`125 ns`).
* Nâng cấp `i2c_bus_recover()` (xung `10 µs`, tối đa 16 xung, thoát sớm khi `PB9/SDA = HIGH`) và thêm `i2c_abort_transfer()` xóa sạch cờ lỗi `ICR/CR2`.
* Trong `read_regs()`, nếu lần đọc đầu dính gai nhiễu, tự recover và thử đọc lại 1 lần ngay khi tổng thời gian còn trong `IMU_RETRY_BUDGET_US = 1800U` (`IMU_RUNTIME_TIMEOUT_US = 2200U`, đảm bảo tổng `< 4 ms < 5 ms`).
* Nới `IMU_MAX_CONSEC_MISS = 6U` (`30 ms`) và `IMU_MAX_AGE_MS = 35U`.
* **Kiểm chứng thực tế trên xe:** 2 lượt chạy nặng `15:33:37–15:34:20` (35 giây) và `15:39:02–15:40:25` (83 giây) kéo kịch trần `A = B = ±999`, `RATE` lên tới `348 °/s` — **0 lần lỗi `I2C_READ` hay `IMU_STALE`**.

---

## 12. Kết quả tune PID thực tế & 3 phát hiện quan trọng

### 12.1. So sánh các bộ thông số đã chạy log trên xe thật

| Bộ thông số | Kết quả thực nghiệm |
| :--- | :--- |
| `PID 92/0/5.5`, `PPID 9.0/1.8/12.5`, `DEAD 110`, `RAMP 48` | Cân bằng liên tục 55 giây, tự cứu cú nghiêng `-22.42°`; hơi thiếu phanh `Kd` khi mở `DLPF = 92 Hz`. |
| `PID 102/0/6.0`, `PPID 10/2.0/13.5`, `DEAD 118`, `RAMP 45` | Khỏe nhưng `DEAD` cao + `Kd/Kp` nhỏ tạo độ khuếch đại gắt quanh 0 gây lắc tới-lui (`ENC 0` vẫn tự lắc). |
| `PID 72/0/6.0`, `PPID 6.5/1.2/9.0`, `DEAD 85`, `RAMP 60` | Đứng yên rất êm nhưng lực đỡ yếu (`Kp` nhỏ), đẩy tay dễ đổ. |
| **`PID 100/0/8.0`, `PPID 8.5/1.6/11.5`, `YPID 0.30/1.20`, `DEAD 90`, `RAMP 60`** | **Tối ưu nhất (`14:01:34–14:02:21`):** giữ `Kd/Kp = 0.08` + vùng chết mềm → đứng im tại `X = -0.01 cm` (`PWM ≈ 0..12`), chặn gọn cú đẩy `RATE = -42 °/s` và hồi gốc sau `1.5–1.8 s`. |

### 12.2. 3 phát hiện thực tế
1. **Dây cáp USB ST-Link kéo nghiêng xe về phía dây:** Xe nhẹ `~350 g` (`l_com = 3.3 cm`) còn cổng USB nằm trên đỉnh (`~10 cm`). Chỉ `~10 g` lực kéo ngang của dây cáp đã gây mô-men tương đương **`~5°`** về phía dây và làm điểm `ZERO` thay đổi theo vị trí `X`.
2. **Windup tích phân vòng ngoài (`Ki_pos`):** Khi bị đẩy hoặc ghì nhiều giây, `pid_pos.integral` tích lên tối đa `±5.12°` (`POS_INTEGRAL_LIMIT = 3.20`), cộng lệch `ZERO` làm `TREF` khóa trần `±8.00°`. Khuyến nghị giảm `Ki_pos` xuống `0.4–0.6` và hạ trần tích phân về quanh `±2.0°–2.5°`.
3. **Cách chốt `ZERO` chuẩn bằng số liệu:** Để dây rủ thẳng đứng từ trên cao, cho xe đứng cân bằng rồi đọc `TREF` → `ZERO_mới = ZERO_cũ + TREF` để `TREF` về `0.0°`.

---

## 13. Trạng thái hiện tại & Lộ trình tiếp theo

| Thành phần | Trạng thái hiện tại | Kiểm tra đã xác minh |
| :--- | :--- | :--- |
| **`Project_self_tuning`** | Đã tích hợp ICM-20602, CAD 6V, calib 12.000 mẫu + DLPF 2/3, I2C `100 kHz / DNF=10 / retry` | ARM build PASS (`text=57372, data=472, bss=9688` → [`Project_self_tuning.bin`](file:///c:/Users/Nguyen%20Thanh%20Sang/OneDrive/T%C3%A0i%20li%E1%BB%87u/nh%E1%BA%ADp%20m%C3%B4n%20l%E1%BA%ADp%20tr%C3%ACnh%20nh%C3%BAng/xe%20c%C3%A2n%20b%E1%BA%B1ng/Project_self_tuning/Firmware/Project_self_tuning.bin)); `tests/run_tests.ps1` **PASS** (giả lập HAL); test thật 118s nặng không lỗi I2C. |
| **`Project_Self_PID`** | Đã có ICM-20602 & CAD 6V (`92/0/5.5`), chưa đồng bộ calib 12.000 mẫu, I2C 100 kHz và PID `100/0/8.0` | Build/test sạch ở bản trước đợt vá I2C & calib 12.000 mẫu. |
| **`Project_Motion`** | Đã có ICM-20602 & CAD 6V (`92/0/5.5`), chưa đồng bộ calib 12.000 mẫu, I2C 100 kHz và PID `100/0/8.0` | Build/test sạch ở bản trước đợt vá I2C & calib 12.000 mẫu. |
| **`Motor_PID_Panel` v4.2** | Hỗ trợ đầy đủ tune v4.0; các Preset 6V vẫn đang giữ bộ cũ (`92/0/5.5`, `102/0/6.0`) | `csc.exe` build PASS; `--self-test`, `--ui-test`, `--render-preview` PASS. |

### Việc cần làm tiếp theo
1. Test 1 lần giữ dây USB rủ lỏng từ trên cao (hoặc `PPID 8.5 0.5 11.5`) để chốt chính xác `ZERO` cơ khí thật.
2. Đồng bộ calib 12.000 mẫu + I2C `100 kHz / DNF=10 / retry` + bộ PID chốt (`100/0/8.0`, `PPID 8.5/0.5/11.5`, `DEAD 90`, `RAMP 60`, giảm trần tích phân) vào cả 3 dự án STM32 và `Motor_PID_Panel`.
3. Nạp `Project_Self_PID` (rút cáp USB chạy pin độc lập) và `Project_Motion` (chạy WiFi qua ESP32-C6) để hoàn tất kiểm thử làm báo cáo.

---

## 14. Nâng cấp cầu nối WiFi sang ESP32-S3 — Khó khăn gặp phải & Cách giải quyết (Báo cáo)

Trong quá trình mở rộng cầu nối điều khiển WiFi từ **ESP32 thường** sang **ESP32-S3** (tại [`ESP32_WiFi_Controller.ino`](file:///c:/Users/Nguyen%20Thanh%20Sang/OneDrive/T%C3%A0i%20li%E1%BB%87u/nh%E1%BA%ADp%20m%C3%B4n%20l%E1%BA%ADp%20tr%C3%ACnh%20nh%C3%BAng/xe%20c%C3%A2n%20b%E1%BA%B1ng/ESP32_WiFi_Controller/ESP32_WiFi_Controller.ino) và [`HUONG_DAN_ESP32_WIFI.md`](file:///c:/Users/Nguyen%20Thanh%20Sang/OneDrive/T%C3%A0i%20li%E1%BB%87u/nh%E1%BA%ADp%20m%C3%B4n%20l%E1%BA%ADp%20tr%C3%ACnh%20nh%C3%BAng/xe%20c%C3%A2n%20b%E1%BA%B1ng/HUONG_DAN_ESP32_WIFI.md)), nhóm đã gặp và xử lý các khó khăn thực tế sau:

| STT | Khó khăn gặp phải | Nguyên nhân | Cách giải quyết |
| :---: | :--- | :--- | :--- |
| **1** | **Xung đột chân UART mặc định (`GPIO 16/17`) khi chuyển từ ESP32 thường sang ESP32-S3** | Mã nguồn ban đầu dùng `UART2` trên `GPIO 16/17` của ESP32 thường. Trên nhiều bản ESP32-S3 (đặc biệt bản có Octal PSRAM/Flash như N8R8/N16R8), các chân này dễ trùng bus bộ nhớ ngoài gây treo hoặc reset liên tục. | Tận dụng GPIO Matrix của ESP32-S3, chuyển sang `UART1` trên cặp chân an toàn **`GPIO 18 (TX)` → `D0 (PA3)`** và **`GPIO 17 (RX)` → `D1 (PA2)`**; dùng macro `#if defined(CONFIG_IDF_TARGET_ESP32S3)` để cùng một mã nguồn tự nhận diện và ánh xạ chân đúng cho cả 2 dòng chip. |
| **2** | **Không xuất được log Serial debug qua cổng USB Type-C trên ESP32-S3** | Khác với ESP32 thường dùng chip cầu USB-UART rời, ESP32-S3 có giao tiếp USB Native (CDC) tích hợp trong chip; nếu để cấu hình mặc định, dữ liệu `Serial.print` không hiển thị trên Serial Monitor. | Cấu hình chuẩn trên Arduino IDE: chọn Board **`ESP32S3 Dev Module`**, bật **`USB CDC On Boot: Enabled`** và **`Upload Mode: UART0 / Hardware CDC`**. |
| **3** | **Biên dịch thành công nhưng nạp firmware báo lỗi `Upload error: Failed uploading: no upload port provided`** | Chưa chọn cổng COM trong **Tools → Port**, cắm nhầm cổng Type-C (`USB` thay vì `COM/UART` trên mạch ESP32-S3 có 2 cổng), dùng dây cáp chỉ sạc không có đường dữ liệu, hoặc chip chưa vào chế độ Bootloader. | Sử dụng cáp truyền dữ liệu cắm vào cổng **`COM/UART`** và tích chọn đúng cổng COM trong **Tools → Port**. Trường hợp dùng cổng **`USB`** native mà máy tính chưa nhận, thực hiện tổ hợp phím cứng **giữ `BOOT` → nhấn nhả `RST` → thả `BOOT`** để đưa chip vào chế độ Bootloader rồi nạp lại. |

---

## 15. Khó khăn gặp phải và Cách giải quyết (Phục vụ viết báo cáo)

| STT | Khó khăn / Vấn đề thực tế | Nguyên nhân gốc | Cách giải quyết đã triển khai | Kết quả đạt được |
| :---: | :--- | :--- | :--- | :--- |
| **1** | **Lệch chiều giữa IMU, động cơ và Encoder** (xe chạy ngược lệnh `W`/`S` hoặc đếm encoder trái dấu) | Cách lắp cơ khí cảm biến và hai động cơ đối xứng ngược trục nhau. | Đo thực nghiệm phản hồi từng bánh và đồng nhất cả 5 hệ số dấu (`DEFAULT_CONTROL_SIGN`, `LEFT/RIGHT_SIGN`, `ENC_LEFT/RIGHT_SIGN`) trong `board_config.h`. | Bảo toàn phản hồi âm của vòng cân bằng, đồng thời thống nhất `+x`, `+enc`, `+theta_ref`, phím `W` đều là chiều tiến. |
| **2** | **Ma sát tĩnh hộp số GA12-N20 lớn & xe bị giật khi chuyển Đứng yên ↔ Di chuyển** | Vùng chết động cơ cao và bộ điều khiển cũ reset trạng thái khi đổi chế độ khiến góc đặt `theta_ref` nhảy đột ngột. | Tăng độ cứng PID góc 200 Hz (`Kp=62, Ki=4, Kd=6.6`), bù vùng chết nhanh (`deadband=145`, soft ramp `<10`) và thay bằng vòng ngoài **Velocity PI chuyển chế độ Bumpless 2 chiều**. | Xe bám cân bằng chắc hơn, khởi động và phanh dừng êm, không bị hất thân khi nhả phím. |
| **3** | **Nguy cơ mất an toàn khi cấp nguồn và khi xe bị ngã** | Firmware cũ tự động ARM ngay sau reset/calib; khi ngã > 35° chỉ chờ dựng lên tự chạy lại và vẫn cho quay thử bánh bằng `W`/`A`/`S`/`D`. | Bỏ hoàn toàn tự ARM (luôn giữ `DISARMED`, `STBY=LOW`, `PWM=0`), bắt buộc ARM tường minh bằng lệnh `'r'` kèm kiểm tra góc/tốc độ góc/IMU/encoder; khi ngã > 35° chốt cứng `FALL_LATCH` và xóa sạch lệnh cũ (`clear_motion()`). | Loại bỏ nguy cơ xe tự quay bánh bất ngờ lúc khởi động hoặc khi đang ngã dưới sàn. |
| **4** | **Vòng điều khiển 5 ms thiếu cơ chế phát hiện trễ/treo và dễ tranh chấp ISR–main** | Polling cờ timer không đếm được số chu kỳ bị bỏ lỡ; thiếu `IWDG` và thiếu cơ chế cắt motor độc lập khi vòng chính bị chặn. | Dùng ngắt cứng `TIM6_DAC_IRQn` (priority 0, 200 Hz) đếm tick và cắt motor độc lập qua `Motor_EmergencyCut()` (có `__DMB()`) nếu trễ `>= 30 ms` (`LOOP_WDT`); khóa ngắt chống tranh chấp khi bật `STBY`; bật `IWDG` (`~500 ms`) chỉ feed trên nhịp `TIM6` khỏe. | Đảm bảo motor được ngắt ngay ở mức phần cứng/ngắt nếu vòng chính treo, không bị vòng lặp reset khi `DISARMED`/`FAULT_LATCHED`. |
| **5** | **Xe chạy vài giây lại nhảy lỗi `LOOP_WDT` trên mạch thật** | Thư viện ST HAL (`stm32l4xx_hal_i2c.c`) gắn cứng 2 mốc chờ **`25 ms`** (`I2C_TIMEOUT_BUSY` và `I2C_TIMEOUT_STOPF`), bỏ qua timeout ngắn của ứng dụng. Nhiễu PWM/EMI từ động cơ gây 1 lỗi `NACK`/`BUSY` trên dây I2C làm hàm đọc bị treo `25–28 ms`, vượt ngưỡng `30 ms` của watchdog `TIM6`. | Thay `HAL_I2C_Mem_Read()` ở vòng 200 Hz bằng hàm đọc thanh ghi trực tiếp `i2c_mem_read_bounded_us()` đo bằng **`DWT->CYCCNT`** với giới hạn cứng **`2.5 ms`** (`IMU_RUNTIME_TIMEOUT_US`), kết hợp tối ưu `i2c_bus_recover()` xuống `~0.15 ms`. | Thời gian xấu nhất của 1 lần đọc IMU kể cả phục hồi bus chỉ còn **`<= 2.7 ms`** (`< 5 ms`), loại bỏ hoàn toàn bẫy `25 ms` của HAL (build sạch `RC = 0`, chờ kiểm chứng thêm trên xe thật). |
| **6** | **Rủi ro dùng dữ liệu IMU cũ quá lâu (tới 80 ms) & sai số `dt` vòng ngoài khi có jitter** | Khi lỗi I2C, bộ lọc dự đoán quá dài (`16` chu kỳ); vòng ngoài lấy `dt * 4` thay vì tổng thời gian thực của 4 chu kỳ; calib gyro không kiểm tra xe đứng yên. | Đọc gộp 15 byte từ `0x3A` kiểm tra `DATA_RDY_INT` đồng nhất; giảm giới hạn dự đoán xuống `3` chu kỳ (`15 ms`) / tuổi mẫu `<= 20 ms`; kiểm tra đứng yên khi calib (`IMU_MOVING`); cộng dồn `pos_dt_accum += dt` cho vòng 50 Hz. | Phát hiện sớm lỗi cảm biến, tránh dùng dữ liệu trôi góc, tăng độ chính xác ước lượng vận tốc và tích phân vòng ngoài. |
| **7** | **Khó phân biệt đứt dây Encoder với kẹt cơ khí / giữ bánh** | Trước đây chỉ kiểm tra 1 ngưỡng PWM chung và chỉ cần 1 bánh có xung đã coi như encoder hoạt động. | Kiểm tra kết quả `HAL_TIM_Encoder_Start()` từng kênh; yêu cầu cả 2 bánh `>= 24` xung mới chạy kín; tách rõ 3 mã lỗi `ENC_LOSS_L`/`ENC_LOSS_R` (bất đối xứng 1 bánh), `ENC_NO_SIG` (không có xung cả 2 bánh) và `MOTOR_STALL` (kẹt cơ khí cả 2 bánh). | Giảm báo lỗi giả khi tải nặng nhưng vẫn cắt an toàn kịp thời nếu tuột dây encoder 1 bên. |
| **8** | **Telemetry chậm (8.3 Hz) che mất sự kiện lỗi thoáng qua** | Chu kỳ gửi 120 ms quá thưa và chỉ in giá trị tức thời của 1 chu kỳ cuối. | Nâng Telemetry lên **25 Hz (`40 ms`)** truyền non-blocking song song `USART2`/`LPUART1`, giữ giá trị đỉnh (`loop_max_us`, `imu_max_age_ms`) và chốt OR cờ `sat_latch` trên toàn bộ 8 chu kỳ giữa 2 gói tin; hiển thị trực tiếp trên Web UI ESP32-C6 (`#healthBar`). | Dễ dàng quan sát dao động nhanh, độ trễ vòng lặp và lỗi I2C/bão hòa thoáng qua khi tinh chỉnh. |
| **9** | **Lỗi cấu hình build/clean trên STM32CubeIDE sau khi nhân bản dự án** | File `Project_Motion/.cproject` còn sót 3 đường dẫn/tên cũ của `Project_self` (dòng 29, 109, 163), dễ gây lệch đường dẫn khi Clean/Build. | Sửa đồng bộ 3 vị trí trong `.cproject` về đúng `Project_Motion` và kiểm tra trực tiếp lệnh linker `arm-none-eabi-gcc` (GNU Tools 13.3). | Linker chạy sạch `RC = 0`, 0 errors, 0 warnings. |

---

## 16. Tổng hợp Khó khăn thực tế & Cách giải quyết (Dùng làm báo cáo)

| STT | Khó khăn / Sự cố gặp phải | Nguyên nhân gốc rễ | Cách giải quyết & Kết quả kiểm chứng |
| :--- | :--- | :--- | :--- |
| **1** | **Chuyển đổi MPU6050 sang TDK ICM-20602 & lỗi build CubeIDE** | `WHO_AM_I` khác (`0x68` → `0x12`), cần thêm thanh ghi lọc Accel `0x1D` và chuỗi reset `0x68 = 0x03` (`SIGNAL_PATH_RESET`); giữ file backup `.c` hoặc không Clean làm `Debug/.../subdir.mk` lỗi trùng hàm / `No rule to make target`. | Đổi chuẩn hóa sang `icm20602.h/.c`, xóa sạch file `mpu6050.*`, chạy `Project -> Clean`, viết lại `ICM20602_Init()` đúng Datasheet TDK ICM-20602 trên cả 3 dự án STM32. |
| **2** | **Treo chu kỳ 200 Hz & lỗi `I2C_READ` cắt motor khi chạy dòng cao** | Timeout mặc định `25 ms` của STM32 HAL làm trễ vòng `5 ms` (`DEADLINE_MISS`); khi motor kéo `600..999 PWM`, nhiễu EMI/sụt áp trên dây jumper ở `200 kHz` làm mất mẫu quá 3 nhịp liên tiếp (`FAULT I2C_READ`). | Đọc thanh ghi I2C có giới hạn cứng bằng `DWT->CYCCNT`; hạ `I2C1` xuống **`100 kHz`** (`0x30955763U`), tăng lọc số **`DNF = 10`** (`125 ns`); nâng cấp `i2c_bus_recover()` (`10 µs`, thoát sớm khi SDA `HIGH`), thêm `i2c_abort_transfer()`, tự recover + retry 1 lần trong ngân sách `< 1.8 ms`, nới `IMU_MAX_CONSEC_MISS = 6` (`30 ms`), tách `GND` IMU về thẳng Nucleo. **Kiểm chứng:** 118 giây test nặng `±999` **không rớt 1 lần nào**. |
| **3** | **Sai lệch bias gyro khi calib nhanh cầm tay (300 mẫu / 0.6 s)** | Giữ tay không thể đứng im tuyệt đối dễ báo `IMU_MOVING`, và mẫu ngắn vẫn còn trôi tĩnh `~-0.35 °/s`. | Đo tĩnh 180 s (`36.107` mẫu @ `200 Hz`), lấy cửa sổ `12.000` mẫu ổn định tại `29.39 °C`, khóa 3 offset **LSB** (`-8.784917`, `+21.700750`, `-14.417417`), trừ **1 lần duy nhất** trong `ICM20602_ReadData()` (kiểm chứng chéo dư `< 0.009 °/s`), giữ `kalman.bias = 0` tự bù trôi nhiệt dư. |
| **4** | **Đánh đổi giữa "đứng êm" và "chống đẩy khỏe" ở nguồn ổn áp `6.0V`** | `Kp = 72` đứng rất êm nhưng yếu lực đỡ khi đẩy tay; `Preset Cứng` (`Kp = 102, Kd = 6.0, DEAD = 118, RAMP = 45`) thiếu phanh `Kd` và hệ số khuếch đại quanh 0 tới `3.62×` gây tự lắc mạnh ngay cả khi tắt vòng ngoài (`ENC 0`). | Tăng đồng bộ giữ tỷ lệ giảm chấn `Kd/Kp = 0.08` (`PID 100/0/8.0`) kết hợp vùng chết mềm (`DEAD 90, RAMP 60`, độ dốc `2.5×`) + `PPID 8.5/1.6/11.5`. **Kết quả:** vừa đứng im tại `X = -0.01 cm` (`PWM = 0..12`), vừa chặn gọn cú đẩy `RATE = -42 °/s`, hồi gốc sau `1.5–1.8 s`. |
| **5** | **Lệch góc `ZERO` cơ khí & windup tích phân vòng ngoài (`Ki_pos`)** | Canh thẳng bằng mắt dễ lệch `2–5°`; khi xe bị đẩy/ghì lâu, tích phân vòng ngoài tích lên `±5.12°` (`POS_INTEGRAL_LIMIT = 3.20`) làm xe tự nghiêng về 1 phía hoặc khóa trần `TREF = ±8.00°`. | Dùng lệnh `ENC 0/1` cô lập riêng từng vòng để bắt bệnh; tính `ZERO` chuẩn bằng số liệu (`ZERO_mới = ZERO_cũ + TREF`); giảm `Ki_pos` về `0.4–0.6` và lên kế hoạch hạ `POS_INTEGRAL_LIMIT` xuống `±2.0°–2.5°`. |
| **6** | **Trọng lượng & lực căng dây cáp USB ST-Link kéo nghiêng xe** | Thân xe nhẹ (`~350 g`, `l_com = 3.3 cm`) trong khi cổng USB nằm trên đỉnh Nucleo (`~10 cm`) → chỉ `~10 g` lực kéo ngang của dây đã tạo mô-men tương đương **`~5°`**, làm xe nghiêng về phía dây và `ZERO` đổi theo `X`. | Khi tune có dây, cầm/treo dây USB rủ thẳng lỏng từ trên cao xuống; khi chạy chính thức, nạp `Project_Self_PID` / `Project_Motion` (+ ESP32-C6) để rút hẳn cáp USB chạy pin độc lập. |
| **7** | **Rung hộp số N20, ma sát tĩnh & an toàn khi xe ngã** | Độ rơ hộp số N20 + `Ki` vòng trong + `TIM_EGR_UG` khi đảo dấu PWM gây rung gằn/giật xung; xe ngã không ngắt `STBY` dễ nóng/kẹt motor. | Đặt `Ki` vòng trong `= 0` (chống tích phân kép), bù vùng chết mềm `DEAD`/`RAMP` + micro-deadzone `±2`, bỏ `TIM_EGR_UG` khi đảo chiều, kéo `STBY = LOW` trong `FALL_WAIT` (`> 35°`), bảo vệ bằng `IWDG = 500 ms` và nút dừng khẩn `X` trên `Motor_PID_Panel`. |

* **Bài học rút ra:** Trong hệ robot tự cân bằng nhỏ gọn (`M ≈ 0.35 kg`, nguồn `6.0V`), việc **tách biệt từng vòng điều khiển qua telemetry thời gian thực (`Motor_PID_Panel`)**, **giải quyết dứt điểm phần cứng/I2C trước khi chỉnh PID**, và **loại bỏ nhiễu cơ học ngoài (dây cáp USB, độ rơ khay pin/IMU)** quyết định trực tiếp độ ổn định của bộ điều khiển.


---

## 17. Cập nhật tinh chỉnh không dây (E5V + ESP32-C6), Tổng hợp 18 Log thực nghiệm & Nghiệm thu mới nhất (28–29/11/2026)

### 17.1. Các thay đổi mã nguồn đã tích hợp ổn định (`Project_self_BALANCING`)
1. **Bổ sung kênh UART phụ `LPUART1` cho ESP32-C6 WiFi Tuning (`Core/Src/app.c`, `Core/Src/main.c`, `Core/Src/stm32l4xx_hal_msp.c`, `Core/Src/stm32l4xx_it.c`, `Core/Inc/app.h`):**
   * Thêm `App_AttachAuxUart(&hlpuart1)` chạy song song với `USART2` (`PB10/D6` RX, `PC1/A4` TX), cho phép tinh chỉnh PID và ghi log trực tiếp qua WiFi (`ESP32_PID_Panel`) khi rút cáp USB và cấp nguồn pin độc lập (`JP5 -> E5V`), loại bỏ hoàn toàn mô-men kéo lệch của dây cáp USB.
   * Tự động tái kích hoạt nhận ngắt `HAL_UART_Receive_IT` trên cả `USART2` và `LPUART1` nếu cờ trạng thái rơi về `READY` khi nhiễu EMI/chổi than.
2. **Tự động đánh thức & khôi phục cảm biến `ICM-20602` (`Core/Src/icm20602.c`, `Core/Inc/icm20602.h`, `Core/Src/app.c`):**
   * Bổ sung `icm20602_fast_wakeup_if_asleep()` đánh thức nóng thanh ghi `0x6B/0x38` ngay trong chu kỳ `5 ms` nếu sụt áp thoáng qua làm IMU rơi về `SLEEP`.
   * Bổ sung `ICM20602_Recover()` tự phục hồi bus I2C và khôi phục trạng thái `IMU=OK` mỗi `1000 ms` (`IMU_RECOVER_INTERVAL_MS`) khi xe đang `STOP/FAULT` mà không cần gửi lệnh `C`, đồng thời phát sự kiện `EVENT IMU_RECOVERED`.
3. **Chuẩn hóa lọc gia tốc ngang Kalman & chốt kiến trúc điều khiển 50 Hz LPF tuyến tính (`Core/Src/balance_controller.c`, `Core/Inc/balance_controller.h`, `Core/Src/motor.c`, `Core/Inc/board_config.h`):**
   * Chuẩn hóa hệ số lọc thông thấp gia tốc ngang bánh xe theo `dtp` thực tế (`alpha_acc = dtp / (dtp + 0.060f)`) độc lập với chu kỳ vòng ngoài.
   * Giữ kiến trúc **Cascade PD góc `200 Hz` + PID vị trí khối tâm `50 Hz` (`POS_LOOP_DIVIDER = 4U`, `VEL_FILTER_N = 16.0f`, `THETA_REF_LPF_ALPHA = 0.35f`) + bù vùng chết mềm tuyến tính (`motor.c`, micro-deadzone `±2`)** — là kiến trúc ổn định và êm nhất trên toàn bộ thực nghiệm.

### 17.2. Tổng hợp các phương án đã thử nghiệm thực tế & lý do loại bỏ (18 Log E5V)
Trong quá trình tối ưu giảm trôi vị trí trên cấu hình chạy pin không dây `E5V` (18 file log `PID_log_20261128_*` – `PID_log_20261129_*`), nhóm đã thử nghiệm và đối chiếu định lượng 3 nhánh cải tiến trước khi chốt quay về bản 50 Hz tuyến tính:

| Phương án đã thử | Kết quả thực nghiệm trên xe thật | Kết luận |
| :--- | :--- | :--- |
| **Ramp deadband phi tuyến `sqrtf` + vòng ngoài `100 Hz` + `GYRO_LPF = 0.40`** *(Log 6–10)* | Đạt `X_sd = 0.67 cm` (Log 7), có đoạn đứng im `0` xung encoder `7.4 s` (Log 8), nhưng độ dốc lớn quanh `0` làm tăng cú giật `|RATE| >= 15 °/s` và kích cộng hưởng `2.28 Hz` (`±68..96 °/s`) khi đẩy mạnh. | **Loại bỏ**, quay về ramp tuyến tính thuần trong `motor.c`. |
| **Tăng `Ki_pos = 1.8`, `VEL_FILTER_N = 24`, `THETA_REF_LPF = 0.60`** *(Log 11–12)* | Tỉ số tắt dần $\zeta = 0.89 < 1$ gây dao động tích phân chu kỳ dài `33 s` (`±2.5 cm`); băng thông rộng cho tần số `2.20 Hz` lọt qua gây rung dội `±121 °/s`. Hạ `Ki_pos` về `0.9` triệt tiêu ngay lắc chậm. | **Loại bỏ**, giữ `VEL_FILTER_N = 16`, `THETA_REF_LPF = 0.35`, `Ki_pos <= 1.0`. |
| **Bộ quan sát vận tốc Luenberger `200 Hz` (`u_prev` ở Log 18 & bản thuần trọng trường + Stribeck)** | Do encoder Hall của GA12-N20 gắn trên trục rotor trước khe rơ `~3.5°` của hộp số `1:50` và độ trễ vòng thực `~20–25 ms`, bản có `u_prev` gây hồi tiếp dương nội bộ (`RATE_sd` tăng gấp đôi lên `13.5–14.8 °/s`, bùng `2.24 Hz` lúc `00:56:00`); bản thuần trọng trường không cải thiện rõ rệt so với lọc bậc 1 `50 Hz`. | **Đã hoàn tác sạch** toàn bộ Luenberger & Stribeck trong 6 file (`board_config.h`, `balance_controller.h/.c`, `motor.h/.c`, `test_firmware.c`), giữ nguyên `LPUART1` và tự phục hồi `ICM-20602`. |

### 17.3. Cấu hình chốt hiện tại & Kết quả nghiệm thu gần nhất (`29/11/2026`)
* **Thông số mặc định chốt trong [`board_config.h`](Core/Inc/board_config.h):**
  * Vòng trong góc (`200 Hz`): `PID = 115.0 / 0.0 / 5.50`, `DEFAULT_ZERO_DEG = 6.42f`, `GYRO_LPF_ALPHA = 0.55f`.
  * Vòng ngoài vị trí CoM (`50 Hz`): `PPID = 12.0 / 0.90 / 24.0` *(khi cần độ êm tối đa có thể hạ live `PPID 10 1.0 24`)*, `POS_LOOP_DIVIDER = 4U`, `VEL_FILTER_N = 16.0f`, `THETA_REF_LPF_ALPHA = 0.35f`, `POS_INTEGRAL_LIMIT = 3.20f`, `POS_RUNAWAY_M = 0.60f`.
  * Động cơ & Khóa hướng Yaw: `DEAD = 125`, `RAMP = 80` (tuyến tính), `YPID = 0.25 / 0.70`, `DEFAULT_YAW_SIGN = -1`.

* **Kết quả nghiệm thu thực nghiệm trên bản 50 Hz LPF tuyến tính (chạy pin `E5V` không dây):**

| Lượt chạy thực tế | Thông số áp dụng | Thời lượng | Độ lệch chuẩn `X_sd` | Biên độ `X_pp` | Tỉ lệ `|X| <= 1 cm` | Độ ổn định góc `ANG_sd` / `RATE_sd` |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| **Log 4 — Đoạn #1** | `115/0/5.8`, `PPID 10/1.0/24`, `D125 R80` | `92 s` | **`0.65 cm`** | `4.35 cm` | **`89%`** (`98% <= 1.5 cm`) | `0.35°` / `8.61 °/s` |
| **Log 4 — Đoạn #3** | `115/0/5.5`, `PPID 10/1.0/24`, `D125 R80` | `57 s` | **`0.69 cm`** | **`4.01 cm`** | **`86%`** (`100% <= 2.0 cm`) | `0.38°` / **`7.82 °/s`** |
| **Log 14** | `115/0/5.5`, `PPID 12/0.9/24`, `D125 R80` | `65 s` | `0.96 cm` | `5.21 cm` | `72%` (`95% <= 2.0 cm`) | `0.46°` / `8.83 °/s` (`0% |RATE|>=20`) |
| **Log 17** *(test ramp hẹp)* | `115/0/5.5`, `PPID 13/1.0/25`, `D130 R48` | `56 s` | `0.91 cm` | `4.67 cm` | `66%` (`96% <= 2.0 cm`) | `0.48°` / `11.30 °/s` |

* **Kết quả nghiệm thu Build & Unit Test tự động (`29/11/2026` — sau khi hoàn tác về bản 50 Hz LPF tuyến tính):**
  * **Host Unit Tests (`.\tests\run_tests.ps1`, MinGW GCC `-std=c11 -Wall -Wextra -Werror`):** **PASS** (`ALL FIRMWARE TESTS PASS`: ICM-20602 fixed bias/stale fault, Motor soft ramp/EGR/FALL_WAIT/Yaw Hold/CoM rebase, End-to-end v4.0 tuning + LPUART1 + IMU auto-recovery + Watchdog/Deadline).
  * **ARM Cross-Compile & Link (`.\build_check.ps1`, `arm-none-eabi-gcc -Wall -Wextra -Werror`):** **PASS** (`0` errors, `0` warnings; `text = 59684`, `data = 472`, `bss = 11888`, `dec = 72044` bytes).
  * **Firmware đầu ra sẵn sàng nạp:** `Firmware/Project_self_tuning.bin`, `Firmware/Project_self_tuning.hex`, `Firmware/Project_self_tuning.elf`.


---

## 18. Tinh chỉnh hoàn thiện (Log 19–25), Chốt thông số mặc định mới & Bàn giao trạng thái (29/11/2026 — 13:30)

### 18.1. Các thay đổi mã nguồn vừa thực hiện (`Project_self_BALANCING`)
1. **Cập nhật bộ thông số điều khiển mặc định tối ưu — biên an toàn cao trong [`Core/Inc/board_config.h`](Project_self_BALANCING/Core/Inc/board_config.h):**
   * `DEFAULT_KD`: `5.50f` → **`6.00f`** (`PID = 115.0 / 0.0 / 6.0`)
   * `DEFAULT_ZERO_DEG`: `6.42f` → **`6.40f`** (theo yêu cầu chốt góc zero mặc định `6.4°`)
   * `MOTOR_DEADBAND_RAMP`: `80` → **`68`** (`DEAD = 125`, `RAMP = 68` tuyến tính)
   * `DEFAULT_KP_POS`: `12.00f` → **`13.00f`**
   * `DEFAULT_KI_POS`: `0.90f` → **`1.00f`**
   * `DEFAULT_KD_POS`: `24.00f` → **`30.00f`** (`PPID = 13.0 / 1.0 / 30.0`)
   * **Giữ nguyên toàn bộ kiến trúc nền tảng ổn định:** Cascade PD góc `200 Hz` + PID vị trí khối tâm `50 Hz` (`POS_LOOP_DIVIDER = 4U`, `VEL_FILTER_N = 16.0f`, `THETA_REF_LPF_ALPHA = 0.35f`, `GYRO_LPF_ALPHA = 0.55f`, `YPID = 0.25 / 0.70`, `LPUART1` ESP32-C6 WiFi, tự động đánh thức & khôi phục `ICM-20602`, fixed gyro bias, I2C1 `100 kHz + DNF=10`).
2. **Đồng bộ kiểm thử đơn vị trong [`tests/test_firmware.c`](Project_self_BALANCING/tests/test_firmware.c):**
   * Cập nhật 3 dòng kiểm tra giá trị mặc định của lệnh `STATUS`: `ZERO=6.4000`, `DEAD=125 RAMP=68`, `PPID=13.0000,1.0000,30.0000`.

### 18.2. Tổng hợp kết quả thực nghiệm tinh chỉnh mới nhất (Log 19 – Log 25, ngày `29/11/2026`)

| Log (tệp trong `Downloads`) | Thông số thử nghiệm | Thời lượng | Kết quả định lượng (đoạn ổn định) | Nhận xét & Bài học rút ra |
| :--- | :--- | :---: | :--- | :--- |
| **Log 19** (`PID_log_20261129_113647.txt`) | `115/0/7.5`, `PPID 12/0.9/35`, `D125 R65` | ~45 s | `X = -0.11 ± 0.95 cm`, `R2Hz = 6.63 °/s` | Chạm trần khuếch đại nhiễu đạo hàm (`Kd >= 7.5`, `PKd >= 35`). |
| **Log 20** (`PID_log_20261129_114724.txt`) | `115/0/6.5`, `PPID 13/1.0/30`, `D122 R70` | 45 s | `X = -0.26 ± 0.90 cm` (`99% <= 2 cm`), `R2Hz = 5.35` | Ổn định tốt, 15s cuối `X_sd = 0.65 cm`. |
| **Log 21** (`PID_log_20261129_115520.txt`) | Seg #2: `115/0/6.0`, `PPID 13/1.0/28`, `D125 R74` | — | Đoạn 10s tốt nhất `X_sd = 0.52 cm` (`X_pp = 1.75 cm`), chịu đẩy `84.4 °/s` | Khẳng định `ZERO` phải là góc cân bằng trọng tâm (~`6.4°`), không dùng góc thẳng hình học (`3.56°`). |
| **Log 22** (`PID_log_20261129_123352.txt`) | `115/0/6.0`, `PPID 13/1.0/32`, `D125 R65` | 40 s cuối | **`X_sd = 0.45–0.69 cm`**, `X_pp = 2.05–2.66 cm`, **`R2Hz = 4.44 °/s`**, `R_sd = 8.08–8.82 °/s` | Khóa điểm cực êm; đầu phiên lệch `-12 cm` chỉ do `ZERO` lệch `-1.07°` so với `ANG_mean = 7.72°`. |
| **Log 23** (`PID_log_20261129_124242.txt`) | `115/0/6.2`, `PPID 13/1.0/32`, `D125 R65` | 35 s cuối (`63.7 s` tổng) | **`X_sd = 0.51–0.70 cm`**, `X_pp = 2.02–2.83 cm`, **`R2Hz = 4.39 °/s`** (thấp nhất), `R_sd = 7.87–8.53 °/s` | Độ êm kỷ lục; đầu phiên vọt `+13.37 cm` chỉ do đặt `ZERO = 7.72°` trong khi `ANG_mean` quay lại `6.47°`. |
| **Log 24** (`PID_log_20261129_131155.txt`) | Seg #3: `115/0/6.2`, **`PPID 13/1.0/33`**, **`D125 R63`** | 53.8 s | **`R2Hz = 10.81–12.22 °/s`**, bùng tự kích 2 Hz `Rmax = 104.7 °/s`, `PWM = 999`, `flp = 49%` | **Xác định giới hạn trên cứng:** không đẩy `PKd > 32` và không hạ `RAMP < 65`. Ngoài ra Seg #1 phát hiện **mất tín hiệu Encoder phải thoáng qua** (`ENC = -1487, -1`). |
| **Log 25** (`PID_log_20261129_132449.txt`) | **`115/0/6.0`, `PPID 13/1.0/30`, `D125 R68`**, `ZERO = 6.42` | **66.2 s** | Đoạn MID 46s: **`R2Hz = 4.90 °/s`**, **`RATE_sd = 9.95 °/s`**, `PWM_sd = 152`, `X_sd = 2.23 cm` (10s cuối `X_sd = 0.61 cm`, 10s êm nhất `R_sd = 5.89 °/s`) | **Triệt tiêu hoàn toàn tự kích 2 Hz**, biên dự trữ pha rộng, cả 2 encoder hoạt động bình thường (`GZ_sd = 6.6 °/s`). Vọt đầu `+7.3 cm` do `ANG_mean = 5.83°` lệch `-0.6°` so với `ZERO = 6.42°`. |

### 18.3. Kết quả nghiệm thu Build & Unit Test (`29/11/2026 — 13:30`)
* **Host Unit Tests (`.\tests\run_tests.ps1`, MinGW GCC `-std=c11 -Wall -Wextra -Werror`):** **PASS** (`ALL FIRMWARE TESTS PASS`).
* **ARM Cross-Compile & Link (`.\build_check.ps1`, `arm-none-eabi-gcc -Wall -Wextra -Werror`):** **PASS** (`0` errors, `0` warnings; `text = 59676`, `data = 472`, `bss = 11888`, `dec = 72036` bytes).
* **Firmware đã build sẵn sàng nạp:** `Project_self_BALANCING/Firmware/Project_self_tuning.bin` (kèm `.hex`, `.elf`).

### 18.4. Ghi chú bàn giao để tiếp tục chính xác ở phiên làm việc tiếp theo
1. **Phần cứng cần kiểm tra/cố định ngay:**
   * Kiểm tra & cố định chắc **giắc dây Encoder bánh phải** (đã từng rớt tín hiệu `ENC_R = -1` ở Log 24 Seg #1).
   * Cố định cứng **board ICM-20602** và **khối pin 2S** chống xê dịch; chú ý độ dốc sàn nhà (xoay đầu xe 180° trên nền nghiêng `0.6°` sẽ làm góc cân bằng đổi `1.2°`).
   * Khi `ARM`, dựng xe gần góc cân bằng (~`5.8°–6.5°`) để tránh cú giật khởi động.
2. **Biên giới tinh chỉnh đã xác định rõ:**
   * **Mặc định an toàn trong Flash hiện tại:** `PID 115 / 0 / 6.0`, `PPID 13.0 / 1.0 / 30.0`, `DEAD 125`, `RAMP 68`, `ZERO 6.40` (biên pha 2 Hz rộng, không tự kích).
   * **Ngưỡng khóa điểm chặt nhất (chỉnh live nếu cần sau khi cơ khí đã cứng):** `PID 115 / 0 / 6.0–6.2`, `PPID 13.0 / 1.0 / 32.0`, `DEAD 125`, `RAMP 65` (`X_sd ~ 0.5–0.7 cm`, `R2Hz ~ 4.4 °/s`). **Tuyệt đối không vượt quá** `PKd = 32` hoặc hạ `RAMP < 65` (sẽ nổ tự kích 2 Hz như Log 24).
3. **Danh sách hướng đã thử nghiệm & loại bỏ (không lặp lại):** `sqrtf` deadband ramp, `Ki_pos = 1.8`, `VEL_FILTER_N = 24`, `THETA_REF_LPF = 0.60`, Luenberger Observer `200 Hz` (cả bản `u_prev` và thuần trọng trường), Stribeck deadband, notch filter `2.2 Hz`, `Ki_angle > 0`, `Kd >= 7.5`.


---

## 19. Khắc phục lag Web UI ESP32-C6, Safe Rebase `ENC 1`, Phá kỷ lục đứng yên 5.7 phút (`23:03–23:12`) & Đưa báo cáo lên `main` (29/11/2026)

### 19.1. Các thay đổi mã nguồn đã hoàn thiện (`Project_self_BALANCING`)
1. **Khắc phục giật lag Web UI & nâng cấp bảng điều khiển không dây ([`ESP32_PID_Panel/ESP32_PID_Panel.ino`](ESP32_PID_Panel/ESP32_PID_Panel.ino)):**
   * **Giảm lag hiển thị từ `+48.4 s` xuống `< 0.5 s`:** thay vì nối và vẽ lại toàn bộ `<textarea>` lên tới 2.500 dòng sau mỗi dòng telemetry, chỉ render **200 dòng cuối mỗi 250 ms** (`DISPLAY_LOG_LINES = 200`, `LOG_RENDER_MS = 250`) trong khi vẫn lưu đủ 2.500 dòng trong RAM cho nút **Tải `.txt`** và **Copy** (kèm `fallbackCopy()` hoạt động cả trên HTTP `192.168.4.1` không có HTTPS).
   * **Chống kẹt socket & chồng lệnh:** thêm cờ `batchBusy` cho các nút Preset, giảm `recv_wait_timeout = 2 s` / `send_wait_timeout = 1 s`, tự đóng session WebSocket lỗi qua `httpd_sess_trigger_close()`.
   * **Cập nhật Preset & giá trị mặc định khớp bộ kỷ lục mới:**
     * `1. Tìm ZERO (ENC=0)`: `X`, `ENC 0`, `YPID 0 0`, `PID 115 0 6`, `DEAD 125`, `RAMP 80`.
     * `2. Chuẩn kỷ lục (Khuyên dùng)`: `PID 115 0 6`, `PPID 14 1.8 30`, `YPID 0.25 0.70`, `DEAD 125`, `RAMP 80` *(không gửi `ENC 1` để chuyển live an toàn)*.
     * `3. Êm / Mềm (09:29)`: `PID 115 0 5.5`, `PPID 10 1.0 24`, `YPID 0.25 0.75`, `DEAD 125`, `RAMP 80`.
2. **Bảo toàn tích phân khi bấm `ENC 1` lúc đang đứng ([`Core/Src/balance_controller.c`](Core/Src/balance_controller.c)):**
   * Trong `BalanceController_SetPositionLoop()`: khi đang `armed && !fall_waiting && next_enable && c->encoder_enabled`, gọi `rebase_position_origin(c)` thay cho `reset_position(c)` để đưa gốc `ENC/X` về `0` mà vẫn giữ nguyên `pid_pos.integral` và `theta_ref`, tránh sụt `TREF -> 0` gây ngã khi thao tác live.
3. **Chốt mặc định bộ thông số kỷ lục mới vào Flash ([`Core/Inc/board_config.h`](Core/Inc/board_config.h)) & kiểm thử ([`tests/test_firmware.c`](tests/test_firmware.c)):**
   * Vòng trong (`200 Hz`): `PID = 115.0 / 0.0 / 6.0` (`DEFAULT_KD` `5.50f -> 6.00f`), **`DEFAULT_ZERO_DEG = 5.20f`**.
   * Vòng ngoài (`50 Hz`): `PPID = 14.0 / 1.8 / 30.0`, giữ `POS_LOOP_DIVIDER = 4U`, `VEL_FILTER_N = 16.0f`, `THETA_REF_LPF_ALPHA = 0.35f`.
   * Động cơ & Yaw: `DEAD = 125`, `RAMP = 80` (tuyến tính), `YPID = 0.25 / 0.70` (`YAW_HOLD_KD_RATE` `0.75f -> 0.70f`).
   * Cập nhật `test_firmware.c` kiểm tra các giá trị `STATUS` mới và ca kiểm thử `BalanceController_SetPositionLoop(&c, true)` bảo toàn `pid_pos.integral` và `theta_ref` khi đang cân bằng.

### 19.2. Kết quả thực nghiệm không dây (`23:03:43–23:12:27`, `2,445` mẫu) — Phá kỷ lục `09:29`
Đo bằng `ESP32_PID_Panel` với cấu hình `PID 115 0 6` + `PPID 14 1.8 30` + `YPID 0.25 0.70` + `DEAD 125` + `RAMP 80` (`0` lần ngã, `sat = 0`, `AGE_max = 4 ms`):

| Đoạn chạy thực tế | Thông số | Thời lượng | `X` TB / `X_rms` | Biên độ `X` | `\|X\| ≤ 0.5 / 1.0 / 1.5 / 2.0 cm` | `V_rms` / `RATE_rms` / `PWM_rms` | `ANG_mean` / `TREF_mean` |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **S7 cuối (`23:11:57–23:12:27`)** | `115/0/6`, `14/1.8/30`, `Z=5.00` | **`30.4 s`** | `+0.08` / **`0.36 cm`** | **`[-0.85, +0.82] cm`** | **`84.6% / 100.0% / 100.0% / 100.0%`** | `1.80` / `8.76` / `152.1` | `5.22°` / `+0.25°` |
| **S6 dài (`23:06:06–23:11:06`)** | `115/0/6`, `14/1.8/30`, `Z=4.90` | **`301.0 s` (5 phút)** | **`-0.01`** / **`0.56 cm`** | `[-1.62, +2.50] cm` | **`67.0% / 91.4% / 99.1% / 99.9%`** | `1.82` / `8.79` / `147.1` | `5.16°` / `+0.29°` |
| **Gộp S6+S7 (`23:06–23:12`)** | `115/0/6`, `14/1.8/30`, `Z=4.9–5.0` | **`340.2 s`** *(5.7 phút)* | **`+0.00`** / **`0.54 cm`** | `[-1.62, +2.50] cm` | **`69.0% / 92.3% / 99.1% / 99.9%`** | `1.82` / `8.76` / `147.6` | `5.17°` / `+0.29°` |
| **S5 đối chứng A/B (`23:05:50`)** | **`115/0/8`**, `14/1.8/30`, `Z=4.90` | `6.8 s` | `+1.58` / **`2.34 cm`** | `[-0.99, +5.30] cm` | `27.0% / 40.5% / 54.1% / 59.5%` | **`3.47`** / **`14.67`** / **`264.0`** | `4.95°` / `-0.08°` |
| Kỷ lục cũ `09:29` Run 3 | `115/0/5.8`, `10/1/24`, `Z=6.62` | `35.4 s` | `-0.08` / `0.69 cm` | `[-1.72, +2.13] cm` | `55.6% / 85.4% / 96.1% / 99.4%` | `1.78` / `7.74` / `140.7` | `6.82°` / `+0.07°` |

* **Kết luận kỹ thuật:**
  * **Phá sâu kỷ lục `09:29`:** `X_rms` suốt **5.7 phút** giảm còn **`0.54 cm`** (giảm 22–28% so với `0.69–0.75 cm`), giữ trong `±1.0 cm` tới **`92.3%`** thời gian (`99.9%` trong `±2.0 cm`), riêng đoạn cuối `S7` đạt **`0.36 cm`** (`100% ≤ 1.0 cm`).
  * **Xác định chính xác `ZERO = 5.20°`:** trên suốt `340.2 s`, `ANG_mean = 5.17°–5.22°`; khi `ZERO = 5.20°` (đoạn S2), `TREF_mean = -0.02°`.
  * **Giải thích vì sao `PPID 14/1.8/30` ổn định tốt lần này:** khi giữ nguyên `VEL_FILTER_N = 16`, `THETA_REF_LPF_ALPHA = 0.35` và `RAMP = 80` (thay vì tổ hợp `N = 24`, `LPF = 0.60`, `RAMP = 63` gây tự kích ở các log trước), bộ thông số `115/0/6` + `14/1.8/30` cho độ cứng vị trí cao mà vẫn êm (`GZ_rms = 6.63 °/s`, `TURN_rms = 5.5`), thậm chí vẫn tự cân bằng liên tục qua 42 giây điện thoại tắt màn hình (`23:11:06–23:11:48`, `N` tăng đều `103069 -> 111425`) và rebase `ENC 1` lúc đang đứng không ngã.
  * **Chốt loại bỏ `Kd = 8`:** thử A/B ngay trên cùng phiên chạy ở đoạn `S5` làm `X_rms` vọt `0.67 -> 2.34 cm` và `PWM_rms` nhảy `145.7 -> 264.0`.

### 19.3. Kết quả nghiệm thu Build, Unit Test & Trạng thái nhánh Git (`29/11/2026 — 23:31`)
* **Host Unit Tests (`.\tests\run_tests.ps1`, MinGW GCC `-std=c11 -Wall -Wextra -Werror`):** **PASS** (`ALL FIRMWARE TESTS PASS`, simulated HAL).
* **ARM Cross-Compile & Link (`.\build_check.ps1`, `arm-none-eabi-gcc -Wall -Wextra -Werror`):** **PASS** (`0` errors, `0` warnings; **`text = 59732`**, **`data = 472`**, **`bss = 11888`**, **`dec = 72092`** bytes / `0x1199c`).
* **Kiểm tra Web UI (`ESP32_PID_Panel.ino`):** `node --check` `rc = 0`; `16` hàm `onclick` và `30` `id` DOM khớp `100%` (`0` thiếu).
* **Trạng thái Git:** hoàn tác file metadata IDE `.settings/language.settings.xml`, giữ nguyên toàn bộ code tinh chỉnh trên nhánh `Project_self_tuning` (`origin/Project_self_tuning`); nhánh chính **`main`** (`origin/main`) giữ nguyên bộ khung phần cứng & driver nền (`0fb769e`) và chỉ bổ sung riêng file tài liệu `docs/TONG_HOP_CONG_VIEC.md`.
