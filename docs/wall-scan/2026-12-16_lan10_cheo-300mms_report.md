# Báo Cáo Phân Tích `Wall_Scan` Lần 10 (16/12/2026) — Hành Lang Chéo 45° @ `300 mm/s` (`1440 mm`)

- **Dữ liệu gốc:** [2026-12-16_lan10_cheo-300mms.log](2026-12-16_lan10_cheo-300mms.log)
- **Đồ thị tổng hợp:** [2026-12-16_lan10_cheo-300mms.png](2026-12-16_lan10_cheo-300mms.png)
- **Cấu hình đo:** `Wall_Scan_4Cells_Test` (`MPROF_RUN`, `dist_cmd_mm = 1440,0 mm`, `dist_meas_mm = 1438,4 mm`, `v_cmd = 300 mm/s`, `ramp = 5000`, `decel = 4500`, `dt = 2 ms`, `samples = 2572`, `run_ms = 5042 ms`, `result = OK`, sau bản cập nhật `WHEEL_DIAMETER = 29,15 mm`, `DIAG_POST_LOOK_L/R = 83,4 / 73,9 mm`, `DIAG_POST_DETECT/RELEASE = 44 / 60 mm`).
  - *Ghi chú dữ liệu gốc:* File `.log` có 1 block chính hoàn chỉnh (`2572` mẫu, `0 → 1438,4 mm`, kết thúc `#WALL_SCAN_END`) và 1 block thứ 2 bị ngắt sớm ở cuối file (`51` mẫu, `s = 0..16,7 mm`, không có `#WALL_SCAN_END`). Báo cáo này tách riêng và phân tích toàn bộ block chính `2572` mẫu.

---

## 1. Mục tiêu thí nghiệm (hoàn thiện ma trận 2×2)

Lần 10 chạy trên **cùng hành lang chéo 45° dài `1440 mm`** như [Lần 7 (`2000 mm/s`)](2026-12-16_lan7_cheo-2000mms_report.md) nhưng hạ tốc độ xuống **`300 mm/s` (không trượt bánh)** để:
1. Tách rạch ròi **hình học mắt bên & chu kỳ bước chéo thật** (`254,56 mm / 2 bước`) khỏi hiệu ứng trượt bánh tốc độ cao.
2. Kiểm chứng ngưỡng mới `DIAG_POST_DETECT_MM = 44 mm` / `DIAG_POST_RELEASE_MM = 60 mm` và thứ tự tầm nhìn `look_L > look_R`.
3. Lấy hiệu trực tiếp `s_Lan7(2000) − s_Lan10(300)` trên từng đỉnh cột để **đo chính xác độ trượt encoder tích lũy** lúc đề-pa (`5000 mm/s²`) và lúc phanh (`4500 mm/s²`).

---

## 2. Kết quả đo hình học chéo ở `300 mm/s` (không trượt)

### 2.1. Danh sách 12 đỉnh trụ góc (6 Trái + 6 Phải)

| Chỉ số | Trái `s_L` (mm) | `Δs_L` (mm) | `dL_min` (mm) | `yaw` (°) | Phải `s_R` (mm) | `Δs_R` (mm) | `dR_min` (mm) | `yaw` (°) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `#0` | `137,4` | — | `24` | `-2,56` | `18,6` | — | `17` | `+2,00` |
| `#1` | `392,8` | `255,4` (`+0,8`) | `24` | `-2,23` | `275,0` | `256,4` (`+1,8`) | `29` | `+0,50` |
| `#2` | `649,5` | `256,7` (`+2,1`) | `23` | `-1,19` | `532,1` | `257,1` (`+2,5`) | `38` | `+0,40` |
| `#3` | `897,4` | `247,9` (`-6,7`) | `21` | `-4,37` | `774,7` | `242,6` (`-12,0`) | `37` | `+0,90` |
| `#4` | `1153,2` | `255,8` (`+1,2`) | `22` | `-3,77` | `1036,7` | `262,0` (`+7,4`) | `29` | `+0,18` |
| `#5` | `1407,7` | `254,5` (`-0,1`) | `17` | `-6,10` | `1286,3` | `249,6` (`-5,0`) | `28` | `+1,92` |

### 2.2. Chu kỳ chéo, tầm nhìn 2 mắt & kiểm chứng ngưỡng `DiagPost`

- **Hồi quy chu kỳ 2 bước chéo (chuẩn hình học = `180√2 = 254,56 mm`):**
  - Mắt Trái (`6` đỉnh): **`253,73 mm / 2 bước`** (`RMSE = 1,80 mm`, sai số **`-0,32 %`**).
  - Mắt Phải (`6` đỉnh): **`253,32 mm / 2 bước`** (`RMSE = 3,46 mm`, sai số **`-0,49 %`**).
  - Khớp hoàn toàn với độ chính xác `WHEEL_DIAMETER = 29,15 mm` đã đo ở Lần 8–9 (`-0,12 %..-0,30 %`); phần lệch nhẹ `-0,3..-0,5 %` chủ yếu do xe bị lắc `yaw` mạnh (`-13,71° .. +7,84°`, `in_center == 0` tới `465` mẫu) vì `Wall_Scan` đang chạy ở chế độ thẳng vuông góc (`straight_diag_mode == 0`) nên `Wall_CenterOffset` / `Wall_Avoid` vẫn giật lái theo các mặt tường 45°.
- **Khoảng cách xen kẽ (`L#i − R#i` vs `R#(i+1) − L#i`, chuẩn 1 bước = `127,28 mm`):**
  - `L#i − R#i`: `116,5 – 122,7 mm` (ngắn hơn `127,28 mm` đều đặn `5–11 mm`).
  - `R#(i+1) − L#i`: `125,2 – 139,3 mm` (dài hơn `127,28 mm`).
  - Hiệu tầm nhìn dọc hai mắt: **`look_L − look_R = +8,13 ± 2,57 mm`** (nhất quán 100 % với Lần 7 `+9,5 mm` và công thức đã nạp `DIAG_POST_LOOK_L/R = 83,4 / 73,9 mm`).
- **Kiểm chứng ngưỡng mới `DIAG_POST_DETECT_MM = 44 mm`:**
  - `dL_min = 17..24 mm` (TB `21,8 mm`), `dR_min = 17..38 mm` (TB `29,7 mm`).
  - Ngưỡng cũ `28 mm` bỏ sót **`5/6` đỉnh Phải** (`29, 38, 37, 29, 28 mm`); ngưỡng mới **`44 mm` bắt trọn `6/6` Trái + `6/6` Phải (`12/12 = 100 %`)**, biên an toàn còn tới `6–20 mm`!

---

## 3. Đối chiếu trực tiếp Lần 7 (`2000 mm/s`) − Lần 10 (`300 mm/s`): Định lượng trượt bánh

Do hai lượt chạy trên **cùng hành lang chéo 45°**, phép trừ từng đỉnh `Δs_ròng = (s_2000 − s_300) − (v_2000 − v_300) × 2,0 ms` triệt tiêu hoàn toàn sai số vị trí đặt cột và phơi bày **trực tiếp độ trượt encoder tích lũy**:

| Đỉnh | `s_300` (mm) | `s_2000` (mm) | `v_2000` (mm/s) | `s_2000 − s_300` | Bù trễ `2 ms` | **Trượt ròng (mm)** | Pha chuyển động |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| `R#0` | `18,6` | `20,6` | `349` | `+2,0` | `+0,2` | **`+1,8`** | Bắt đầu đề-pa |
| `L#0` | `137,4` | `144,6` | `1013` | `+7,2` | `+1,4` | **`+5,8`** | Đề-pa `5000 mm/s²` |
| `R#1` | `275,0` | `296,0` | `1438` | `+21,0` | `+2,3` | **`+18,7`** | Đề-pa `5000 mm/s²` |
| `L#1` | `392,8` | `414,1` | `1574` | `+21,3` | `+2,6` | **`+18,7`** | Đề-pa `5000 mm/s²` |
| `R#2` | `532,1` | `560,3` | `1831` | `+28,2` | `+3,0` | **`+25,2`** | Cuối đề-pa |
| `L#2` | `649,5` | `676,0` | `2008` | `+26,5` | `+3,4` | **`+23,1`** | Vào cruise `2000` |
| `R#3` | `774,7` | `815,7` | `2020` | `+41,0` | `+3,5` | **`+37,5`** | Đỉnh trượt tích lũy |
| `L#3` | `897,4` | `933,4` | `2023` | `+36,0` | `+3,5` | **`+32,5`** | Cruise `2000` |
| `R#4` | `1036,7` | `1074,1` | `1884` | `+37,4` | `+3,2` | **`+34,2`** | Bắt đầu phanh |
| `L#4` | `1153,2` | `1178,4` | `1576` | `+25,2` | `+2,6` | **`+22,6`** | Đang phanh `-4500` |
| `R#5` | `1286,3` | `1304,7` | `1144` | `+18,4` | `+1,7` | **`+16,7`** | Đang phanh `-4500` |
| `L#5` | `1407,7` | `1403,4` | `463` | `-4,3` | `+0,3` | **`-4,6`** | Bó phanh (tụt **`-37,1 mm`** từ `L#3`) |

---

## 4. Kết luận Lần 10

1. **Xác nhận thông số tĩnh `DiagPost` đã sửa là chuẩn xác:** `WHEEL_DIAMETER = 29,15 mm` đạt `-0,32 % / -0,49 %` trên đường chéo `1440 mm`; `look_L − look_R = +8,13 mm` khớp `83,4 / 73,9 mm`; `DIAG_POST_DETECT = 44 mm` bắt trọn **`12/12` đỉnh** (so với ngưỡng cũ `28 mm` sót 5/6 đỉnh phải).
2. **Định lượng chính xác trượt lốp ở `2000 mm/s`:** Pha đề-pa `MP_RUN_RAMP_MMS2 = 5000 mm/s²` làm bánh quay trượt **`+32,5 .. +37,5 mm`** (encoder đếm dư so với quãng đường thật trên sàn), còn pha phanh `MP_RUN_DECEL_MMS2 = 4500 mm/s²` làm lốp trượt lê ngược **`-37,1 mm`** (từ `+32,5` tụt về `-4,6 mm`). Vì **vượt cửa sổ sửa dọc `±20 mm`**, `DiagPost_Update()` không thể bù nếu không giảm trượt cơ học ngay từ gốc bằng cách hạ `MP_RUN_RAMP_MMS2` / `MP_RUN_DECEL_MMS2`.
3. **Lưu ý thiết kế bài đo:** Khi cần kiểm chứng `DiagPost_Update()` và độ thẳng chéo không nhiễu lái, cần bật `straight_diag_mode = 1` (vì ở chế độ vuông góc của `Wall_Scan`, `Wall_CenterOffset` / `Wall_Avoid` bẻ `yaw` tới `-13,7°` khi đi sát vách 45°).
