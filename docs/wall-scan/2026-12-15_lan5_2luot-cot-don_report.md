# Báo cáo Phân tích `Wall_Scan_4Cells_Test` — Lần 5 (15/12/2026 — 2 Lượt Cột Đơn)

- **Dữ liệu gốc:** [2026-12-15_lan5_2luot-cot-don.log](2026-12-15_lan5_2luot-cot-don.log) (`2.696` dòng, `2` lượt đo liên tiếp).
- **Đồ thị:** [2026-12-15_lan5_2luot-cot-don.png](2026-12-15_lan5_2luot-cot-don.png).
- **Đối chiếu firmware:** [pid.h](../../Core/Inc/pid.h) (phiên bản trước khi cập nhật `WHEEL_DIAMETER = 29,15 mm` và tâm cửa sổ `POST_CENTER_PEAK_L/R_MM`).

---

## 1. Tổng quan Phiên đo & Điều kiện sân

| Hạng mục | Lượt 1 | Lượt 2 |
|---|---:|---:|
| Hồ sơ / lệnh đo | `MPROF_RUN`, `720,0 mm`, `v = 300 mm/s`, `dt = 2 ms` | `MPROF_RUN`, `720,0 mm`, `v = 300 mm/s`, `dt = 2 ms` |
| Quãng đường đo được (`dist_meas_mm`) | `718,9 mm` (`-1,1 mm`) | `719,2 mm` (`-0,8 mm`) |
| Thời gian chạy / số mẫu | `2575 ms` (`1338` mẫu) | `2578 ms` (`1340` mẫu) |
| Bố trí sân nhận diện được | **4 cặp cột đơn đối xứng**, không tường dọc, không tường trước (`dF = 400 mm`) | Giống Lượt 1 (xe ban đầu lệch sang trái ~5–7 mm) |
| Tốc độ hành trình (`80..640 mm`) | `307,7 ± 9,2 mm/s` (đỉnh `335 mm/s`) | `310,0 ± 9,5 mm/s` (đỉnh `341 mm/s`) |
| Góc hướng `yaw_deg` (min / max / cuối) | `-0,38° / +0,40° / +0,19°` | **`-1,16°`** `/ +0,37° / +0,13°` *(do `PostCenter` lái mượt)* |
| Cờ `in_center == 0` (khóa tường dọc giả) | **`0`** (`0 %`) | **`0`** (`0 %`) |

![Đồ thị phân tích 4 tầng Wall_Scan Lần 5](2026-12-15_lan5_2luot-cot-don.png)

---

## 2. Phát hiện Số 1: Chu kỳ cột = `174,60 mm/ô` → Encoder đếm thiếu `-3,00 %`

Hồi quy tuyến tính vị trí 4 cột liên tiếp $s(k) = s_0 + \text{pitch}\cdot k$ ($k = 0, 1, 2, 3$) trên cả 4 chuỗi dữ liệu đều cho độ tuyến tính cực cao (`RMSE = 0,41–0,90 mm`) và đồng loạt ngắn hơn `180,0 mm`:

| Chuỗi dữ liệu | Chu kỳ tâm xung `centroid` (mm/ô) | RMSE (mm) | Chu kỳ đỉnh `peak` (mm/ô) | Chu kỳ sườn lên `r50` (mm/ô) | Chu kỳ sườn xuống `f50` (mm/ô) | Đường kính bánh quy đổi $D_{\text{eff}}$ (mm) |
|---|---:|---:|---:|---:|---:|---:|
| Lượt 1 — Trái (`IRL`) | **174,33** | 0,41 | 174,55 | 174,44 | 174,25 | **29,22** |
| Lượt 1 — Phải (`IRR`) | **174,74** | 0,90 | 174,82 | 174,52 | 174,84 | **29,15** |
| Lượt 2 — Trái (`IRL`) | **174,78** | 0,64 | 173,64 | 174,89 | 174,41 | **29,15** |
| Lượt 2 — Phải (`IRR`) | **174,56** | 0,85 | 173,80 | 173,89 | 174,96 | **29,18** |
| **Trung bình toàn phiên** | **`174,60 ± 0,20`** | — | `174,20` | `174,44` | `174,61` | **`29,17 mm`** |

$$
D_{\text{thực}} = 28,30 \times \frac{180,0}{174,60} = \mathbf{29,17\text{ mm}} \implies \text{cập nhật } \texttt{WHEEL\_DIAMETER\_L/R = 29.15f}
$$

---

## 3. Phân tích Từng cột & Hình học Quang học 2 Mắt bên (`IRL` vs `IRR`)

| Lượt | Cột $k$ | $d_{L,\min}$ (mm) | $d_{R,\min}$ (mm) | $d_R - d_L$ (mm) | `s_cent_L` (mm) | `s_cent_R` (mm) | $\Delta(R - L)$ (mm) | Bề rộng `d ≤ 68` L/R (mm) | Bề rộng `d ≤ 80` L/R (mm) | FWHM L/R (mm) |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | 0 | 60 | 56 | −4 | 54,44 | 62,50 | +8,05 | 12,0 / 15,9 | 20,3 / 22,9 | 27,6 / 22,8 |
| 1 | 1 | 62 | 67 | +5 | 229,40 | 235,05 | +5,65 | 9,5 / 5,0 | 18,5 / 17,2 | 26,8 / 24,0 |
| 1 | 2 | 58 | 59 | +1 | 403,99 | 410,47 | +6,48 | 12,4 / 14,6 | 20,4 / 22,0 | 26,0 / 22,8 |
| 1 | 3 | 70 | 68 | −2 | 577,36 | 586,49 | +9,14 | 0,0 / 0,0 | 14,6 / 16,5 | 27,2 / 24,3 |
| 2 | 0 | 56 | 62 | +6 | 56,89 | 61,67 | +4,78 | 13,9 / 12,0 | 20,9 / 21,0 | 25,6 / 24,1 |
| 2 | 1 | 56 | 73 | **+17** | 232,50 | 234,06 | +1,56 | 13,6 / 0,0 | 20,6 / 12,4 | 25,4 / 26,4 |
| 2 | 2 | **50** | 68 | **+18** | 407,85 | 409,55 | +1,70 | 16,8 / 0,0 | 21,3 / 18,1 | 23,1 / 26,5 |
| 2 | 3 | 60 | **75** | +15 | 581,03 | 585,05 | +4,02 | 11,1 / 0,0 | 17,8 / 9,6 | 24,8 / 27,6 |

**Tọa độ vật lý chuẩn hóa (sau khi quy về `180,0 mm/ô` và trừ trễ `v × 2,0 ms`):**
- **Mắt Trái (`IRL`):** tâm đỉnh cột `+3,15 ± 1,91 mm` (tầm nhìn `86,85 mm`), sườn xuống 50 % `+16,27 ± 1,33 mm` (ngoại suy về `d = 44 mm` cho `+19,1 mm`, khớp `POST_EDGE_OFFSET_L_MM = 18,7 mm`).
- **Mắt Phải (`IRR`):** tâm đỉnh cột `+8,47 ± 1,14 mm` (tầm nhìn `81,53 mm`), sườn xuống 50 % `+21,26 ± 0,94 mm`, độ dốc góc chiếu `-0,090` (khớp `POST_EDGE_TAN_R = 0,130`).

---

## 4. Kiểm chứng Thực tế & Kết luận chỉnh sửa đã áp dụng

1. **`PostCenter_Update()` hoạt động mượt ngay trong Lượt 2:** Tại Cột 2 (`dL = 50`, `dR = 68`, `dR - dL = +18 mm > 16 mm`), xe bẻ nhẹ `-1,16°` trong đúng `110 mm` (`s = 420 → 530 mm`), đẩy `dL` tại Cột 3 về `60 mm` và trả hướng về `+0,13°`.
2. **`SideWallHold` & `PostEdge` miễn nhiễm 100 % với cột đơn:** Trong `WALL_HOLD_WIN [125..115 mm]`, `min(dL) = 151 mm`, `min(dR) = 122 mm` (`0 %` tường ảo); bề rộng cột ở `d ≤ 68 mm` tối đa `16,8 mm << 30 mm`.
3. **3 sửa đổi chốt áp dụng vào [pid.h](../../Core/Inc/pid.h) và [pid.c](../../Core/Src/pid.c):**
   - Cập nhật `WHEEL_DIAMETER_L = WHEEL_DIAMETER_R = 29,15f`.
   - Thêm tâm đỉnh cột riêng `POST_CENTER_PEAK_L_MM = 3,5f`, `POST_CENTER_PEAK_R_MM = 8,5f` (dùng cho `PostCenter_Update()` và cửa sổ loại trừ cột `Wall_CenterSideStable()`).
   - Nâng `POST_CENTER_DETECT_MM` từ `78,0f` → **`85,0f` mm** (tạo đệm `+10 mm` so với `dR_min = 75 mm`, vẫn cách xa nền mở `> 122 mm`).
