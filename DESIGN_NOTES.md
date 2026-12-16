# Ghi chú thiết kế và lắp ráp

## Mục tiêu

- Bố trí linh kiện gọn, cân đối theo phương ngang của trục bánh.
- Giữ các bộ phận cố định để hạn chế rung và thay đổi phân bố khối lượng.
- Chừa không gian đi dây, tiếp cận cổng nạp và bảo trì.

## Các bộ phận cần đối chiếu với phần cứng

| Bộ phận | Kiểm tra cần thực hiện |
| --- | --- |
| Khung xe | Kích thước tổng thể, độ phẳng, khoảng hở và vị trí liên kết. |
| Động cơ và bánh xe | Khoảng hở khi quay, độ đồng trục, kích thước gá. |
| STM32 NUCLEO-G071RB | Kích thước bo mạch, vị trí lỗ bắt, khoảng hở đầu nối. |
| IMU ICM-20602 | Mặt phẳng lắp, hướng trục cảm biến so với hệ trục xe. |
| Pin, mạch nguồn và driver | Vị trí giữ cố định, khoảng hở, đường đi dây và khả năng tháo lắp. |

Danh sách trên là các hạng mục tích hợp của dự án, không phải xác nhận rằng tất cả đều đã được mô hình hóa trong file STEP.

## Checklist trước khi chế tạo

- [ ] Mở CAD và kiểm tra đơn vị đo.
- [ ] So sánh kích thước lắp ghép với linh kiện thực tế.
- [ ] Kiểm tra lỗ bắt và khoảng hở bánh xe.
- [ ] Kiểm tra độ dày, dung sai, vật liệu và phương pháp chế tạo phù hợp.
- [ ] Kiểm tra vị trí IMU và khả năng cố định dây.
- [ ] Lắp thử, ghi nhận sai lệch, chỉnh sửa và cập nhật phiên bản.

## Thông số chưa xác nhận

Kích thước, dung sai, vật liệu, thông số in 3D và khối lượng chưa được đo hoặc đối chiếu trong lần đóng gói này. Cần cập nhật theo mô hình CAD và mẫu thực tế trước khi chế tạo.
