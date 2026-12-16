# Báo cáo Phân tích `Wall_Scan` — Lần 9 (16/12/2026 — Kiểm chứng sau sửa `PostEdge 11,5/16,5` & Khóa `PostCenter`, 8 Ô `1440 mm`)

- **Dữ liệu gốc:** [2026-12-16_lan9_sau-sua-postedge-postcenter.log](2026-12-16_lan9_sau-sua-postedge-postcenter.log) (`2.529` mẫu, `dt = 2 ms`, `run_ms = 4956 ms`, `result = OK`).
- **Đồ thị:** [2026-12-16_lan9_sau-sua-postedge-postcenter.png](2026-12-16_lan9_sau-sua-postedge-postcenter.png).
- **Thông số chạy:** `MPROF_RUN`, `dist_cmd_mm = 1440,0 mm`, `dist_meas_mm = 1439,0 mm` (`-1,0 mm`), `v_cmd = 300 mm/s`, `WHEEL_DIAMETER = 29,15 mm`, **`POST_EDGE_OFFSET_L/R = 11,5 / 16,5 mm`**, **`PostCenter` khóa khi thoát tường dọc**.
- **Bố trí sân 8 ô (khó hơn Lần 8, có cả vách đơn xen kẽ 2 bên):**
  - **Ô 0:** 2 tường (`45 / 44 mm`, tổng `89 mm`)
  - **Ô 1:** Vách đơn **Trái** (`46 mm`), phải mở (`124 mm`)
  - **Ô 2:** Vách đơn **Phải** (`43 mm`), trái mở (`184 mm`)
  - **Ô 3:** 2 tường (`42 / 42 mm`, tổng `84 mm`)
  - **Ô 4, 5, 6:** Mở hoàn toàn 2 bên (`540 mm` liên tục, có 2 cột đơn `k = 4, 5`)
  - **Ô 7:** 2 tường (`45 / 45 mm`, tổng `90 mm`)
  - **Ô 8:** Mở 2 bên (`166 / 123 mm`)

![Đồ thị phân tích 4 tầng Wall_Scan Lần 9](2026-12-16_lan9_sau-sua-postedge-postcenter.png)

---

## 1. Xác nhận Cả 3 Sửa đổi đều Đạt Hiệu quả Rõ rệt

| Hạng mục kiểm chứng | Lần 8 (Trước sửa) | Lần 9 (Sau sửa) | Đánh giá |
|---|---:|---:|---|
| Sai số `PostEdge` Trái (`WALL → OPEN`, TB) | `-7,59 mm` (lệch `-5,4..-9,8`) | **`-1,48 mm`** (`+2,12 / -4,26 / -2,31`) | **Cải thiện gấp 5×** |
| Sai số `PostEdge` Phải (`WALL → OPEN`, các cạnh `yaw ≈ 0°`) | `-11,72 mm` (lệch `-8,4..-14,7`) | **`-1,31 mm`** (`-1,85 / -0,77 mm`) | **Cải thiện gấp 9×** |
| Giữ hướng qua 3 ô mở (`540 mm`, `s = 610..1130 mm`) | Có lệch thoát tường ở Ô 1 (`-1,95°`) | **`yaw` phẳng lì trong `±0,15°` suốt `520 mm`!** | **Triệt tiêu hoàn toàn lỗi `PostCenter` bám sườn tường** |
| Độ lệch tâm khi vào lại Ô 7 sau `540 mm` không tường | `dL = 36`, `dR = 47 mm` | **`dL = 44,8 mm`, `dR = 44,0 mm` (tổng `88,8 mm`)** | **Chính giữa ô tới `0,4 mm`!** |
| Chu kỳ lưới trung bình (6 chuỗi trên 8 ô = `1440 mm`) | `179,78 mm/ô` (`-0,12 %`) | **`179,47 mm/ô` (`-0,29 %`)** | **`WHEEL_DIAMETER = 29,15 mm` cực ổn định** |
| `SideWallHold` (`WALL_HOLD_WIN [125..115 mm]`) | `7/7` ô đúng | **`7/7` ô đúng (gồm cả 2 ô vách đơn Trái/Phải)** | **100 % chính xác** |

---

## 2. Chi tiết các Cạnh `WALL → OPEN` và Cột đơn

| Kênh | Cạnh `k` | `pre_d` (mm) | `f50` (mm) | `yaw` (°) | `off@44` đo được (mm) | Sai số vs mốc mới (`11,5 / 16,5`) |
|---|---:|---:|---:|---:|---:|---:|
| **Trái** | `k = 1` *(vách đơn trái)* | `46,0` | `247,33` | `+1,58` | `+13,62` | **`+2,12 mm`** |
| **Trái** | `k = 3` *(2 vách)* | `42,0` | `602,70` | `+0,31` | `+7,24` | **`-4,26 mm`** |
| **Trái** | `k = 7` *(2 vách)* | `45,0` | `1323,32` | `+0,14` | `+9,19` | **`-2,31 mm`** |
| **Phải** | `k = 0` *(rời vách phải)* | `44,0` | `78,00` | `-1,38` | `+23,37` | `+6,87 mm` *(đang nghiêng `-1,38°`)* |
| **Phải** | `k = 3` *(2 vách)* | `43,0` | `609,38` | `+0,29` | `+14,65` | **`-1,85 mm`** |
| **Phải** | `k = 7` *(2 vách)* | `45,0` | `1330,20` | `-0,15` | `+15,73` | **`-0,77 mm`** |

- **2 cột đơn đối xứng (`k = 4, 5`):**
  - Trái (`IRL`): tâm cột `rel_c = -1,15 mm` (`look_L = 91,2 mm`), bề rộng `d ≤ 68 mm` tối đa `12,1 mm` (`<< 30 mm`).
  - Phải (`IRR`): tâm cột `rel_c = +8,46 mm` (`look_R = 81,5 mm`), bề rộng `d ≤ 68 mm` tối đa `12,7 mm` (`<< 30 mm`).
  - Hiệu `look_L − look_R = +9,6 mm` (khớp sát Lần 5 `+8,8 mm` và Lần 8 `+6,7 mm`).

---

## 3. Một quan sát phụ đáng lưu ý (Xung kéo ngắn ~15 ms lúc tường đang tụt)

- Trên Đồ thị 3 tại 4 điểm kết thúc tường (`k = 0`: `-1,58°`, `k = 1`: `+1,64°`, `k = 3`: `+0,5°`, `k = 7`: `-0,8°`), có một xung kéo ngắn (~`5 mm` quãng đi) về phía **bức tường vừa kết thúc**.
- **Nguyên nhân:** Trong khoảng `~15 ms` khi tường vừa tụt từ `44 mm → 68 mm` (`WALL_CENTER_SOLID_MM`), `Wall_CenterOffset()` vẫn đang giữ khóa bên đó nên tạm thời hiểu là xe bị lệch xa tường và kéo ngược về phía tường sắp mất, trước khi nhả ở `> 68 mm`. Ở `300 mm/s` xung này tắt ngay trong `~25 mm` và không gây lệch đáng kể, nhưng ở **`2000 mm/s` (MODE 2)** có thể cải thiện thêm sau này bằng cách tự mở khóa `wc_locked[side] = 0` khi thấy sườn tăng khoảng cách nhanh (`d - d_prev > 2,5 mm` liên tiếp 2 chu kỳ).

---

## 4. Kết luận
- Bộ thông số **`WHEEL_DIAMETER = 29,15 mm`**, **`POST_EDGE_OFFSET_L/R = 11,5 / 16,5 mm`**, **`POST_CENTER_PEAK_L/R = 3,5 / 8,5 mm`** và khóa **`PostCenter` khi thoát tường** đã được kiểm chứng hoạt động cực kỳ ổn định và đồng nhất trên toàn bộ 8 ô (`1440 mm`) kể cả vách đơn xen kẽ lẫn `540 mm` hành lang mở.
- Sẵn sàng chuyển sang bước kiểm chứng thực tế trên **hành lang chéo 45°** (`DIAG_POST_LOOK_L/R = 83,4 / 73,9 mm`, `DETECT/RELEASE = 44 / 60 mm`) và chạy lại **MODE 2 trên mê cung `16×16`**.
