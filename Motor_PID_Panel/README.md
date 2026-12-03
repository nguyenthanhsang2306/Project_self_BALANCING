# Motor PID Panel v4.2 — Giao Diện Tinh Chỉnh Windows (`Project_self_tuning`)

Ứng dụng Windows WinForms (`Program.cs`) dùng để kết nối trực tiếp tới firmware STM32L476RG qua cổng **USB ST-LINK Virtual COM Port (`USART2`, `115200 8N1`)**, hỗ trợ chỉnh tham số trực tuyến, vẽ đồ thị telemetry và xuất macro cấu hình cho `board_config.h`.

---

## 1. Cách sử dụng nhanh

1. Đóng các công cụ đang mở cổng Serial (Arduino Serial Monitor, PuTTY, Tera Term) trước khi chạy.
2. Mở `Motor_PID_Panel.exe`, chọn cổng `COM` của ST-LINK VCP rồi bấm **Kết nối**.
3. Dùng các nút **`-` / `+`** hoặc nhập trực tiếp rồi nhấn **`Enter`** để gửi lệnh thay đổi `PID`, `PPID`, `YPID`, `DEAD`, `RAMP`, `ZERO`, `LIMIT`, `ARM`, `X`, `C`.

---

## 2. Phân biệt Preset có sẵn trên Panel và Thông số mặc định hiện tại của Firmware

* **3 Preset nhanh tích hợp trên thanh công cụ Panel (`Program.cs`, bộ nền CAD `6.0 V`):**
  * **Preset Êm (`6V`):** `PID = 82.00 / 0.00 / 5.00` | `PPID = 7.50 / 1.40 / 11.00` | `DEAD = 100`, `RAMP = 50`.
  * **Preset Chuẩn (`6V`):** `PID = 92.00 / 0.00 / 5.50` | `PPID = 9.00 / 1.80 / 12.50` | `DEAD = 110`, `RAMP = 48` (kèm `YPID = 0.30 / 1.20`).
  * **Preset Cứng (`6V`):** `PID = 102.00 / 0.00 / 6.00` | `PPID = 10.00 / 2.00 / 13.50` | `DEAD = 118`, `RAMP = 45`.
* **Thông số mặc định thực tế đang nạp trong firmware nhánh `Project_self_tuning` (`Core/Inc/board_config.h`):**
  * Vòng trong: `PID = 115.00 / 0.00 / 6.00` + `KP2` (`ngưỡng 2.0°`, `hệ số 2.0×`).
  * Vòng ngoài: `PPID = 14.00 / 0.50 / 30.00` (`VEL_FILTER_N = 24`, `THETA_REF_LPF_ALPHA = 0.50`, trần `±5.0°`).
  * Khóa hướng & Deadband: `YPID = 0.25 / 0.70`, `DEAD = 105`, `RAMP = 90`, `ZERO = 5.60°`.

> Khi kết nối thành công với STM32, Panel tự đồng bộ giá trị đang chạy trên bo mạch từ phản hồi `STATUS`. Tránh bấm các nút Preset nếu bạn muốn giữ nguyên bộ tham số mặc định `115/0/6.0` mới của firmware.

---

## 3. Lưu ý phần cứng 6.0 V & Encoder

* Trên robot nguyên mẫu dùng nguồn `6.0 V` từ buck `U6` cấp cho `TB6612FNG VM` và cả `GA12-N20 ENC VCC`, tín hiệu Encoder đưa về chân `TIM2` (`PA0/PA1`) & `TIM3` (`PA6/PA7`) vốn là chân `FT` trên `STM32L476RG`.
* Tuy nhiên, ở các phiên bản mạch cải tiến tiếp theo, khuyến nghị tách riêng nguồn `ENC VCC` về `3.3 V` hoặc `5 V` để giữ biên độ an toàn điện áp tốt nhất cho GPIO vi điều khiển.

---

## 4. Biên dịch lại & Kiểm thử tự động

Chạy trong PowerShell từ thư mục `Motor_PID_Panel/`:

```powershell
.\build.ps1
.\Motor_PID_Panel.exe --self-test .\SELF_TEST.txt
.\Motor_PID_Panel.exe --ui-test .\UI_TEST.txt
.\Motor_PID_Panel.exe --render-preview .\preview.png
```
