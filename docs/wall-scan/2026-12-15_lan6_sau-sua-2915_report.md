# Báo cáo Phân tích `Wall_Scan_4Cells_Test` — Lần 6 (15/12/2026 — Sau sửa `WHEEL_DIAMETER = 29,15 mm`)

- **Dữ liệu gốc:** [2026-12-15_lan6_sau-sua-2915.log](2026-12-15_lan6_sau-sua-2915.log) (`1` lượt đo, `1.326` mẫu, `dt = 2 ms`).
- **Đồ thị:** [2026-12-15_lan6_sau-sua-2915.png](2026-12-15_lan6_sau-sua-2915.png).
- **Mục đích:** Kiểm chứng trực tiếp sau khi cập nhật `WHEEL_DIAMETER_L/R = 29,15f`, `POST_CENTER_PEAK_L/R_MM = 3,5 / 8,5f`, và `POST_CENTER_DETECT_MM = 85,0f` trong [pid.h](../../Core/Inc/pid.h).
- **Bố trí sân:** Hành lang xen kẽ **Ô 0 tường 2 bên → Ô 1 mở → Ô 2 tường 2 bên → Ô 3 mở → Cột đơn 3**, không tường trước (`dF ≈ 400 mm`).

![Đồ thị phân tích 4 tầng Wall_Scan Lần 6](2026-12-15_lan6_sau-sua-2915.png)

---

## 1. Kết quả Kiểm chứng Encoder & Nhận diện Vách (Đạt chuẩn)

| Hạng mục | Trước sửa (`Lần 5`, `28,30 mm`) | Sau sửa (`Lần 6`, `29,15 mm`) | Đánh giá |
|---|---:|---:|---|
| Chu kỳ 2 ô (Post 0 → Post 2, chuẩn `360,00 mm`) | `349,20 mm` (`-10,80 mm`) | **Trái `358,72 mm` / Phải `357,91 mm`** | **Cải thiện gấp 6,4 lần** |
| Chu kỳ trung bình / ô (chuẩn `180,00 mm`) | `174,60 mm/ô` (`-3,00 %`) | **`179,16 mm/ô` (`-0,47 %`, `-0,84 mm/ô`)** | **Đạt chuẩn** *(tuyệt đối ~`29,28 mm`)* |
| `SideWallHold` (`WALL_HOLD_WIN [125..115]`) | 0 % tường ảo | Ô 1 `OPEN` (`172/128`), Ô 2 `WALL` (`32/51`), Ô 3 `OPEN` (`174/129`) | **Chính xác 100 % cả 3 ô** |
| Quãng dừng (`dist_cmd = 720,0 mm`) | `718,9 / 719,2 mm` | **`718,9 mm`** (`-1,1 mm`) | Ổn định |
| Cột đơn cuối (Post 3, `s ≈ 608 mm`) | Không kích tường giả | `in_center = 1` (không kích `Wall_Center` giả) | Đạt |

---

## 2. Hai hiện tượng quan trọng ghi nhận từ lượt đo có tường

### 2.1. Lệch số đọc mắt bên trong lòng tường (`dL = 31 mm`, `dR = 49–50 mm`, tổng `81 mm < 88 mm`)
- Ngay tại `s = 0 mm` (đứng yên), `IRL = 1272` (`dL = 30 mm`) và `IRR = 1130` (`dR = 51 mm`), tổng `dL + dR = 81,0 mm` (thiếu `7 mm` so với `88,0 mm` chuẩn giữa ô), và giữ nguyên trong Ô 2 (`dL = 31–32 mm`, `dR = 48–50 mm`).
- Vì `Wall_Scan_4Cells_Test` dùng mốc cứng `44 / 44 mm`, cả `Wall_CenterOffset` lẫn `Wall_Avoid` (kích từ `< 32 mm`) cùng bẻ xe sang phải mạnh (`yaw` tới **`-2,24°`** ở Ô 0 và **`-3,13°`** ở Ô 2).
- Khi rời tường Ô 2 (`s = 428 mm`), khâu tích phân `Straight_HeadI` làm `yaw` vượt lố lên **`+0,92°`** ở Ô 3 (`s = 532 mm`), kéo xe lệch lại sang trái ở Cột 3 (`dL_min = 41 mm`, `dR_min = 93 mm`).

### 2.2. Sườn xuống `50 %` tại Post 0 & Post 2 đến sớm hơn `POST_EDGE_OFFSET_L/R` `5–8 mm`

| Cạnh `FALL 50 %` | Đo được `s` (mm) | Dự đoán hiện tại (`18,7 / 26,4`) | Sai lệch `err` | Mốc quy đổi về `d = 44 mm` |
|---|---:|---:|---:|---:|
| Trái — Post 0 (`d0 = 31`, `yaw = -2,28°`) | `71,89` | `79,09` | `-7,20 mm` | `+11,50 mm` |
| Trái — Post 2 (`d2 = 32`, `yaw = -2,93°`) | `430,60` | `438,62` | `-8,02 mm` | `+10,68 mm` |
| Phải — Post 0 (`d0 = 50`, `yaw = -2,04°`) | `76,04` | `80,22` | `-4,17 mm` | `+22,23 mm` |
| Phải — Post 2 (`d2 = 48`, `yaw = -2,61°`) | `433,95` | `440,44` | `-6,49 mm` | `+19,91 mm` |

**3 nguyên nhân cộng dồn:**
1. Thân xe đang nghiêng phải `-2,0°..-2,9°` đúng lúc cắt qua mép cột (`Δs ≈ 3,5–4 mm`).
2. Nếu bảng `ir_side_l[]` ([adc.c](../../Core/Src/adc.c)) đọc non ~`7 mm` ở vùng `30–45 mm`, khâu `-0,445 × (31 - 44)` cộng dư `+3,1 mm` vào `s_pred`.
3. Cần đo thước kiểm tra lại `BACK_AXLE_TO_TAIL_MM = 30,0 mm` ([pid.h](../../Core/Inc/pid.h#L739)) và kiểm tra lại số đọc `IRL / IRR` khi xe đặt đúng tâm `44 / 44 mm`.
