# Báo cáo Phân tích `Wall_Scan` — Lần 7 (16/12/2026 — Hành lang Chéo 45° @ `2000 mm/s`, `1440 mm`)

- **Dữ liệu gốc:** [2026-12-16_lan7_cheo-2000mms.log](2026-12-16_lan7_cheo-2000mms.log) (`731` mẫu, `dt = 2 ms`, `run_ms = 1361 ms`, `result = OK`).
- **Đồ thị:** [2026-12-16_lan7_cheo-2000mms.png](2026-12-16_lan7_cheo-2000mms.png).
- **Thông số chạy:** `MPROF_RUN`, `dist_cmd_mm = 1440,0 mm`, `dist_meas_mm = 1440,4 mm`, `v_cmd = 2000 mm/s`, `ramp = 5000 mm/s²`, `decel = 4500 mm/s²`, `WHEEL_DIAMETER = 29,15 mm`.
- **Dạng sân:** Hành lang chạy chéo 45° dài ~11 bước chéo (`6` đỉnh phải `R#0..R#5` xen kẽ `6` đỉnh trái `L#0..L#5`, bước chuẩn $180/\sqrt{2} = 127,28\text{ mm}$, chu kỳ cùng bên `254,56 mm`).

![Đồ thị phân tích 4 tầng Wall_Scan Lần 7](2026-12-16_lan7_cheo-2000mms.png)

---

## 1. Tổng quan Động lực học ở `2,0 m/s`

| Thông số | Lệnh (`MPROF_RUN`) | Đo thực tế | Nhận xét |
|---|---:|---:|---|
| Vận tốc tối đa `v_max` | `2000 mm/s` | **`2053 mm/s`** (`@ t=768 ms, s=986 mm`) | Đạt đủ `2,0 m/s` (vọt nhẹ `+2,6 %`) |
| Gia tốc tăng tốc TB (`200→1600 mm/s`) | `5000 mm/s²` | **`3425 mm/s²`** | Quá bám lốp, bánh quay trơn lúc đề-pa |
| Gia tốc phanh TB (`1600→300 mm/s`) | `-4500 mm/s²` | **`-4847 mm/s²`** | Bó bánh / trượt lết phanh nặng cuối đoạn |
| Quãng dừng (`dist_meas_mm`) | `1440,0 mm` | `1440,4 mm` | Encoder khớp lệnh nhưng vị trí thật lệch do trượt |
| Biên độ `yaw_deg` | `0,00°` | **`-8,80° .. +6,72°`** | `Wall_Center`/`Wall_Avoid` vuông góc (`in_center=0` 108 mẫu) bị kích trên mũi chéo + bó phanh |

---

## 2. Phát hiện Số 1: Lỗi đảo dấu & sai cỡ `DIAG_POST_LOOK_L / R` (lệch **`24 mm`** tương đối, `-30 mm` tuyệt đối bên trái)

| Cặp cột $i$ | `L#i − R#i` (mm) | `R#(i+1) − L#i` (mm) | Suy ra `look_R − look_L` (mm) | Vận tốc (mm/s) |
|---:|---:|---:|---:|---:|
| 0 | `124,0` | `151,4` | **`-13,7`** | `1013` |
| 1 | `118,1` | `146,2` | **`-14,0`** | `1574` |
| 2 | `115,7` | `139,7` | **`-12,0`** | `2008` |
| 3 | `117,7` | `140,7` | **`-11,5`** | `2023` |
| 4 | `104,3` | `126,3` | **`-11,0`** | `1576` |
| **Trung bình** | — | — | **`-12,4 mm` (`look_L > look_R` đúng `12,4 mm`)** | — |

- **Nguyên nhân đã truy ra khi đối chiếu Lần 4 / Lần 5 / hình học [pid.h](../../Core/Inc/pid.h#L366-L367):** `DIAG_POST_LOOK_L_MM = 53,6f` và `DIAG_POST_LOOK_R_MM = 65,1f` ngày 13/12 bị nhiễm bẩn bởi **Lần 4 Lượt 2 (tường ngang bên trái kéo trễ đỉnh `IRL` 16–28 mm và `yaw = -4,6°`)**, sau đó lại bị ngoại suy trừ `0,445 × 28,8` xuống thấp hơn cả vị trí gắn LED `70 mm`.
- **Giá trị chuẩn theo hình học `70 + (15 + d)·tan(α)` khớp đồng thời Lần 4 Lượt 1, Lần 5, Lần 7 và Lần 8:**
  - Tại `d = 15,2 mm`: **`DIAG_POST_LOOK_L_MM = 83,4f`**, **`DIAG_POST_LOOK_R_MM = 73,9f`** (hiệu `+9,5 mm`; tại `d = 25 mm` ra `+12,6 mm` khớp sát `+12,4 mm` đo được!).

---

## 3. Phát hiện Số 2: Ngưỡng `DIAG_POST_DETECT_MM = 28 mm` bỏ sót 50 % cột trái

- **Trái (`IRL`) `d_min`:** `[23, 27, 37, 30, 32, 19]` mm (TB `28,0 mm`) → **`3/6` cột `> 28 mm`** bị bỏ sót.
- **Phải (`IRR`) `d_min`:** `[21, 25, 31, 22, 18, 13]` mm (TB `21,7 mm`) → **`1/6` cột `> 28 mm`** bị bỏ sót.
- Nền trống giữa 2 cột đạt `110 – 192 mm` → đề xuất nâng **`DIAG_POST_DETECT_MM = 44,0f`**, **`DIAG_POST_RELEASE_MM = 60,0f`** (bắt đủ `12/12`).

---

## 4. Phát hiện Số 3: Định lượng Trượt đề-pa (`+8,2 %`) và Bó phanh (`-11,6 %`) theo chu kỳ `254,56 mm`

| Khoảng cột | `ds` đo được (mm) | Sai số vs `254,56 mm` | Tỉ lệ trượt | Vận tốc (mm/s) | Gia tốc TB ($\text{mm/s}^2$) |
|---|---:|---:|---:|---|---:|
| `R#0 → R#1` | `275,4` | **`+20,8 mm`** | **`+8,2 %`** | `349 → 1438` | `+3755` |
| `L#0 → L#1` | `269,5` | `+14,9 mm` | `+5,9 %` | `1013 → 1574` | `+2833` |
| `R#1 → R#2` | `264,3` | `+9,7 mm` | `+3,8 %` | `1438 → 1831` | `+2426` |
| `L#1 → L#2` | `261,9` | `+7,3 mm` | `+2,9 %` | `1574 → 2008` | `+3014` |
| `R#2 → R#3` | `255,4` | **`+0,8 mm`** | **`+0,3 %`** | `1831 → 2020` | `+1454` |
| `L#2 → L#3` | `257,4` | **`+2,8 mm`** | `+1,1 %` | `2008 → 2023` | `+117` |
| `R#3 → R#4` | `258,4` | `+3,8 mm` | `+1,5 %` | `2020 → 1884` | `-1046` |
| `L#3 → L#4` | `245,0` | `-9,6 mm` | `-3,8 %` | `2023 → 1576` | `-3336` |
| `R#4 → R#5` | `230,6` | **`-24,0 mm`** | **`-9,4 %`** | `1884 → 1144` | `-4684` |
| `L#4 → L#5` | `225,0` | **`-29,6 mm`** | **`-11,6 %`** | `1576 → 463` | `-4969` |

- **Kết luận động lực học:** Ở tốc độ đều `2,02 m/s`, `WHEEL_DIAMETER = 29,15 mm` vẫn cực chuẩn (`+0,3..+1,1 %`). Tuy nhiên `ramp = 5000` gây quay trơn `+30..+35 mm` và `decel = 4500` gây bó phanh `-35..-50 mm` → nên hạ **`MP_RUN_RAMP_MMS2` về `3800–4000`** và **`MP_RUN_DECEL_MMS2` về `3500–3800 mm/s²`**.
