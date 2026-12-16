# Thiết kế cơ khí robot tự cân bằng hai bánh

Thư mục này lưu bản thiết kế CAD khung xe của dự án `Project_self_BALANCING`, tách biệt với firmware và mã điều khiển.

## Cấu trúc thư mục

```text
mechanical/
├── README.md
├── DESIGN_NOTES.md
├── CHANGELOG.md
└── cad/
    └── chassis.step
```

## Mô hình CAD

| File | Mô tả |
| --- | --- |
| [cad/chassis.step](cad/chassis.step) | Mô hình khung xe, định dạng STEP (ISO 10303-21). |
| [DESIGN_NOTES.md](DESIGN_NOTES.md) | Ghi chú tích hợp và kiểm tra trước khi chế tạo. |
| [CHANGELOG.md](CHANGELOG.md) | Lịch sử cập nhật tài liệu và CAD. |

File STEP được sao chép nguyên vẹn từ bản `khung demo (2).step`, chỉ đổi tên để thuận tiện quản lý phiên bản. File nguồn được xuất bởi Autodesk Translation Framework.

## Mở và sử dụng

- Tải riêng file `cad/chassis.step`.
- Mở/import bằng phần mềm CAD hỗ trợ STEP, ví dụ Autodesk Fusion hoặc FreeCAD.
- Kiểm tra hình học, đơn vị đo, kích thước thực tế và vị trí lắp linh kiện.
- Lưu bản CAD chỉnh sửa trong dự án riêng. Khi xuất bản STEP mới, ghi lại thay đổi trong `CHANGELOG.md`.

STEP là định dạng trao đổi mô hình 3D; không thay thế file thiết kế Fusion gốc có lịch sử dựng hình.

## Phạm vi thiết kế

Khung phục vụ robot hai bánh, cần bố trí và cố định các bộ phận như động cơ, mạch điều khiển STM32, cảm biến IMU, pin và mạch nguồn. Xem ghi chú lắp ráp để đối chiếu với phần cứng thực tế.

**Trạng thái:** Bản CAD hiện có được đưa vào quản lý phiên bản; chưa xác nhận kích thước, dung sai, khả năng in hoặc độ bền của mô hình này. Không coi đây là hồ sơ chế tạo đã được nghiệm thu.

## Kiểm tra toàn vẹn

- Dung lượng: 33.702 byte.
- SHA-256: `4c723bf34715924a8e1d4f8821bf309e4cd9fd7d7356a58f510f245cf9850c64`

Trên Windows, dùng PowerShell:

```powershell
Get-FileHash .\cad\chassis.step -Algorithm SHA256
```

## Quản lý phiên bản

Bản cơ khí được chuẩn bị cho branch `mechanical-design`. Không thay đổi firmware hoặc README ở thư mục gốc của repository.
