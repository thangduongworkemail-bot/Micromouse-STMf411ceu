# Báo Cáo & Dữ Liệu Đo `Wall_Scan_4Cells_Test` (12–13/12/2026)

Thư mục này lưu toàn bộ các đợt đo `Wall_Scan_4Cells_Test` (`720 mm`, `v = 300 mm/s`, `MPROF_RUN`, `dt = 2 ms`) phục vụ hiệu chuẩn đường kính bánh `WHEEL_DIAMETER`, thuật toán đồng bộ cột `PostEdge_Update()`, bảng quy đổi IR bên/trước (`adc.c`) và kiểm tra ảnh hưởng của cột đơn & tường ngang.

Mỗi đợt đo gồm đủ 3 file:
- **`*_report.md`:** báo cáo phân tích định lượng chi tiết & kết luận.
- **`*.png`:** đồ thị 4 tầng quan hệ giữa quãng đường đi được `s_mm` và 4 kênh IR (`IRL`, `IRR`, `IRFL`, `IRFR`), khoảng cách quy đổi (`dL_mm`, `dR_mm`, `dF_mm`), độ lệch tâm / `in_center` / `yaw_deg` và vận tốc `v_mms`.
- **`*.log`:** dữ liệu gốc thu qua UART/USB (`#WALL_SCAN_BEGIN … #WALL_SCAN_END`).

| Đợt đo | Ngày | Điều kiện đo | Kết quả & Phát hiện chính | Báo cáo / Đồ thị / Log |
| :---: | :---: | :--- | :--- | :--- |
| **Lần 1** | 12/12/2026 | Hành lang 4 ô xen kẽ (Tường → Mở → Tường → Mở → Tường) | Bề rộng khoảng mở `168–179 mm`, chu kỳ cạnh trái `362,2 mm`; phát hiện **lệch pha sườn trái–phải `6–19 mm`** khi xe lệch sát tường phải (`dR = 32 → 19 mm`) | [Báo cáo](2026-12-12_lan1_4o-xen-ke_report.md) · [Đồ thị](2026-12-12_lan1_4o-xen-ke.png) · [Log](2026-12-12_lan1_4o-xen-ke.log) |
| **Lần 2** | 12/12/2026 | Hành lang 4 ô xen kẽ | **Phát hiện mắt trái `IRL` suy giảm mạnh (`400–540 ADC`, `dL = 99–115 mm` > `80 mm` 100 % mẫu)** dù dạng sóng vẫn đồng bộ tường phải (`dR = 44–51 mm`, `yaw` cuối `-0,21°`) → dẫn tới hiệu chỉnh lại bảng `ir_side_l[]` | [Báo cáo](2026-12-12_lan2_irl-yeu_report.md) · [Đồ thị](2026-12-12_lan2_irl-yeu.png) · [Log](2026-12-12_lan2_irl-yeu.log) |
| **Lần 3** | 12/12/2026 | 2 lượt liên tiếp (`WHEEL_DIAMETER = 30,0 mm`) | Độ lặp lại 2 lượt cực cao (`< 0,7 mm`); **phát hiện sai số hệ thống `+6,0 %` (8/8 cặp cạnh cho chu kỳ 2 ô = `381,6 mm` thay vì `360,0 mm` → đổi `WHEEL_DIAMETER = 28,30 mm`)**; chứng minh ngưỡng cứng `80 mm` làm sườn `FALL` lệch `22–25 mm` → nâng cấp `PostEdge_Update` về **sườn xuống `50 % ir_base`** (commit `b207ef2`) | [Báo cáo](2026-12-12_lan3_2luot-hieu-chuan_report.md) · [Đồ thị](2026-12-12_lan3_2luot-hieu-chuan.png) · [Log](2026-12-12_lan3_2luot-hieu-chuan.log) |
| **Lần 4** | 13/12/2026 | Sau `WHEEL_DIAMETER = 28,30 mm` + `ir_side_l/r` mới: **Lượt 1 chỉ có cột**, **Lượt 2 thêm tường ngang** | **Xác nhận chu kỳ cột TB `177,1 mm / ô` (`-1,6 %`, tối ưu `~28,75 mm`)**; xung cột đơn rộng `0–25 mm` (`< 30 mm`) an toàn với `SideWallHold`/`PostEdge`; tường ngang làm đỉnh `IRL` mạnh & trễ hơn `16–28 mm`, kích `Wall_Avoid` (`yaw = -1,9°` / `-4,59°`) khi xe dạt sát cột | [Báo cáo](2026-12-13_lan4_cot-vs-tuong-ngang_report.md) · [Đồ thị](2026-12-13_lan4_cot-vs-tuong-ngang.png) · [Log](2026-12-13_lan4_cot-vs-tuong-ngang.log) |
