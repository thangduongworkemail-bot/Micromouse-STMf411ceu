# Báo Cáo Phân Tích Chi Tiết `Wall_Scan_4Cells_Test` (`[2026-12-12_lan1_4o-xen-ke.log](2026-12-12_lan1_4o-xen-ke.log)`)

- **Bài đo:** `Wall_Scan_4Cells_Test` (`#WALL_SCAN_BEGIN … #WALL_SCAN_END`), cấu hình `MPROF_RUN` (`MODE 2`).
- **Thông số chạy:** `dist_cmd_mm = 720,0 mm`, `dist_meas_mm = 719,2 mm` (sai số `-0,8 mm` / `-0,11 %`), `v_cmd_mms = 300 mm/s`, `ramp_mms2 = 5000 mm/s²`, `decel_mms2 = 4500 mm/s²`, `run_ms = 2560 ms`, `samples = 1331` (`dt = 2 ms`, `500 Hz`), kết quả `OK`.
- **Mốc hình học tham chiếu (`#REF`):** `tail_to_axle_mm = 30,0 mm`, `wall_ctr_l_mm = wall_ctr_r_mm = 44,0 mm` (lòng hành lang `168 mm` − thân xe `80 mm` = `88 mm`).

---

## 1. Đồ Thị Quan Hệ Giữa Quãng Đường Đi Được (`s_mm`) Và Giá Trị IR

![Đồ thị quan hệ giữa quãng đường đi được s_mm và 4 kênh IR, khoảng cách quy đổi dL/dR/dF, độ lệch tâm, yaw và vận tốc](2026-12-12_lan1_4o-xen-ke.png)

> [!NOTE]
> Trên đồ thị: **đường đứt xám** đánh dấu bội số `180 mm` (`180, 360, 540, 720 mm`); **đường chấm cam** đánh dấu vị trí tâm các trụ góc ô (`144, 324, 504, 684 mm`, tính từ mốc đuôi xe áp tường sau `30 + 6 = 36 mm` cách đường tâm tường sau ô 1).

---

## 2. Cấu Trúc Hành Lang 4 Ô Đọc Được Từ Tín Hiệu IR

Dữ liệu `IRL` / `IRR` (ngưỡng có tường `<= 80 mm`) cho thấy hành lang thử nghiệm có cấu trúc **xen kẽ 2 bên đối xứng: CÓ TƯỜNG → MỞ → CÓ TƯỜNG → MỞ → CÓ TƯỜNG**:

| Phân đoạn theo `s_mm` | Trạng thái 2 bên | `IRL` / `dL_mm` | `IRR` / `dR_mm` | Tổng `dL + dR` | Lệch tâm `(dL−dR)/2` | Nhận xét |
| :--- | :--- | :--- | :--- | :---: | :---: | :--- |
| `0,0 .. 61,5 mm` | **Có tường 2 bên** | `1150–1263` (`52–57 mm`) | `2270–2399` (`31–34 mm`) | `87 mm` | `+11,5 mm` *(gần phải)* | Khớp lòng hành lang chuẩn `88 mm`; xe đặt lệch phải ngay từ vạch xuất phát |
| `61,5 .. 230,5 mm` *(L)*<br>`67,3 .. 240,3 mm` *(R)* | **Mở cả 2 bên (1 ô)** | Nền `141–187` (`172–194 mm`) | Nền `274–288` (`191–196 mm`) | — | — | Bề rộng khoảng mở đo được: trái **`168,3 mm`**, phải **`172,0 mm`** (khớp rất sát lòng ô `168 mm`) |
| `230,5 .. 423,7 mm` *(L)*<br>`240,3 .. 440,3 mm` *(R)* | **Có tường 2 bên (1 ô)** | `804–902` (`69–76 mm`) | `1962–2206` (`35–43 mm`) | **`~110 mm`** | `+18 mm` *(gần phải)* | `dL + dR` rộng hơn `88 mm` khoảng `22 mm` do góc nghiêng `yaw` (+3,8°) và/hoặc tường trái phản xạ yếu hơn ở cự ly > 65 mm |
| `423,7 .. 600,8 mm` *(L)*<br>`440,3 .. 619,8 mm` *(R)* | **Mở cả 2 bên (1 ô)** | Nền `119–167` (`178–212 mm`) | Nền `275–304` (`186–196 mm`) | — | — | Bề rộng khoảng mở đo được: trái **`176,5 mm`**, phải **`178,8 mm`** |
| `600,8 .. 719,2 mm` *(L)*<br>`619,8 .. 719,2 mm` *(R)* | **Có tường 2 bên** | `1018–1123` (`61–64 mm`) | `2978–3120` (`18–20 mm`) | `81 mm` | **`+21,5 mm`** *(sát phải)* | Xe tiến sát tường phải (`dR = 19 mm`, chỉ còn cách vùng nguy hiểm `Wall_Avoid < 15 mm` đúng `4 mm`) |

---

## 3. Phân Tích Các Mốc Cạnh Cột (`PostEdge`) & Lệch Pha Trái–Phải

Bảng các thời điểm `dL_mm` và `dR_mm` cắt ngưỡng `80 mm`:

| Sự kiện cạnh | Bên trái (`dL`) | Bên phải (`dR`) | Độ lệch `s_R − s_L` | `s mod 180` (Trái / Phải) |
| :--- | :---: | :---: | :---: | :---: |
| **Mất tường 1** (`<=80 → >80 mm`) | `61,5 mm` (`t = 244 ms`) | `67,3 mm` (`t = 264 ms`) | **`+5,8 mm`** | `61,5` / `67,3 mm` |
| **Có tường 1** (`>80 → <=80 mm`) | `230,5 mm` (`t = 778 ms`) | `240,3 mm` (`t = 808 ms`) | **`+9,8 mm`** | `50,5` / `60,3 mm` |
| **Mất tường 2** (`<=80 → >80 mm`) | `423,7 mm` (`t = 1396 ms`) | `440,3 mm` (`t = 1452 ms`) | **`+16,6 mm`** | `63,7` / `80,3 mm` |
| **Có tường 2** (`>80 → <=80 mm`) | `600,8 mm` (`t = 1980 ms`) | `619,8 mm` (`t = 2042 ms`) | **`+19,0 mm`** | `60,8` / `79,8 mm` |

### Nhận xét quan trọng về hình học cảm biến bên:
1. **Chu kỳ lưới 2 ô cực chuẩn trên mắt trái:** Khoảng cách giữa 2 lần mất tường bên trái là `423,7 − 61,5 =` **`362,2 mm`** (sai số chỉ `+2,2 mm` so với `2 × 180 = 360 mm`, tức **`0,6 %`**).
2. **Tại sao mắt trái luôn bắt cạnh sớm hơn mắt phải `6–19 mm` (và độ lệch tăng dần theo quãng đường)?**
   - Hai mắt bên hướng chéo về phía trước (`SIDE_EYE_LOOK_MM ≈ 91,5 mm` ở khoảng cách chuẩn `44 mm`).
   - Khi xe chạy **lệch sát tường phải** (`dR = 19–35 mm` trong khi `dL = 55–75 mm`), tia bên phải chạm tường ở vị trí **gần trục bánh hơn**, còn tia bên trái đi xa hơn tới tường trái nên chiếu **xa về phía trước hơn**. Độ dịch điểm chiếu dọc tỉ lệ trực tiếp với độ lệch ngang: $\Delta s \approx (d_L - d_R)\cdot\tan\theta_{\text{eye}}$.
   - Khi xe dịch từ lệch `+11,5 mm` (ô 1) sang `+21,5 mm` (ô 4), độ lệch pha sườn tăng đúng tỷ lệ từ `+5,8 mm` lên `+19,0 mm`, đồng thời kéo vị trí mất tường bên phải dịch từ `67,3 mm` sang `80,3 mm (mod 180)` (dịch `+13 mm`).
   - **Hệ quả cho `PostEdge_Update()`:** Vì độ lệch ngang làm dịch vị trí cạnh `PostEdge` lên tới `10–19 mm` (sát giới hạn cửa sổ kẹp `±20 mm`), việc giữ xe gần tâm hành lang — hoặc bù điểm chiếu cạnh theo `dL` / `dR` hiện tại — sẽ giúp đồng bộ dọc chính xác hơn đáng kể ở tốc độ cao.

---

## 4. Phân Tích Giữ Tâm (`Wall_CenterOffset`), `in_center` Và Góc Hướng (`yaw_deg`)

- **Cơ chế vùng chết (`in_center`) hoạt động đúng thiết kế:**
  - `in_center = 1` chiếm `62,7 %` tổng thời gian (`834 / 1331` mẫu).
  - Mỗi khi vào đoạn có tường mà xe lệch quá vùng chết `10 mm` (`dR < 34 mm` hoặc `|dL − dR|/2 > 10 mm`), `in_center` lập tức chuyển `1 → 0` tại `s = 32,4 mm`, `278,5 mm`, `429,5 mm`, và `650,8 mm`, đẩy góc lái `yaw` lên **`+3,0° … +3,93°`** để kéo xe về phía bên trái.
- **Lý do xe vẫn bị lệch dần sang phải (`+11,5 mm → +21,5 mm`):**
  1. Xe bị đặt lệch phải `+11,5 mm` ngay tại `s = 0`.
  2. Hai khoảng hở liên tiếp dài `~170 mm` cắt ngắn thời gian kéo tâm: ngay khi `yaw` vừa nghiêng sang trái (`+3,0°` ở `s = 61 mm` và `+3,85°` ở `s = 415 mm`), tường 2 bên biến mất nên `Wall_CenterOffset` tắt và bộ giữ hướng kéo `yaw` về `0°`.
  3. Riêng tại đoạn `s = 650..719 mm`, xe cách tường phải chỉ **`19–20 mm`** (rất sát ngưỡng né khẩn `Wall_Avoid < 15 mm`). Cần kiểm tra thêm nguyên nhân xe bị dạt dần sang phải trong đoạn không tường (ví dụ hướng chuẩn lúc áp tường sau `s = 0` hơi lệch phải ~`1–1,5°`, hoặc chênh đường kính bánh `WHEEL_DIAMETER_L/R`).

---

## 5. Phân Tích Cảm Biến Trước (`IRFL`, `IRFR`, `dF_mm`) & Bám Vận Tốc

- **Cảm biến trước (`IRFL`, `IRFR`, `dF_mm`):**
  - Đoạn `s = 0 .. 500 mm`: tín hiệu ở mức nền `IRFL = 114–145`, `IRFR = 83–128`, `dF_mm = 346–400 mm` (ngoài tầm tường gần, dưới xa ngưỡng `MAZE_FRONT_FAR_IR = 400`).
  - Đoạn `s = 540 .. 719 mm`: cả hai mắt trước tăng đều (`IRFL: 148 → 224`, `IRFR: 133 → 252`), `dF_mm` giảm đều từ `~338 mm` xuống **`212–217 mm`** tại điểm dừng (`s = 719,2 mm`), tương ứng có tường/vật cản ở phía trước cách điểm dừng ~`1` ô.
  - Khớp tuyến tính trên `[540..719 mm]` cho `dF = -0,730·s + 726,2 mm` (`RMSE = 17,4 mm`). Độ dốc `-0,73` (nhỏ hơn `-1,0`) là bình thường vì ở `dF > 150 mm` tín hiệu `< 250 ADC` nằm trong vùng ngoại suy mũ của bảng `IR_F_RawToMM`.
- **Biên dạng vận tốc & quãng đường:**
  - Tổng quãng đường: **`719,2 / 720,0 mm`** (sai số `-0,8 mm`), dừng êm không lố đích.
  - Vận tốc hành trình `[100..650 mm]`: trung bình **`310,0 ± 11,6 mm/s`** (cao hơn `v_cmd = 300 mm/s` khoảng `+10 mm/s`, hoàn toàn khớp với kết luận Lần 12 rằng feedforward `Ks/Kf` đang hơi dư nhẹ trên mặt sàn này).

---

## 6. Khuyến Nghị Hành Động

1. **Cân chỉnh vị trí đặt xe & hướng áp tường sau:** Kiểm tra xem đuôi xe khi áp tường sau có vuông góc tuyệt đối không (lệch ban đầu `+11,5 mm` cộng với góc lệch nhỏ ~`1°` làm xe dạt tới `dR = 19 mm` sau 4 ô có nhiều khoảng mở).
2. **Xem xét bù góc chiếu mắt bên cho `PostEdge_Update()`:** Vì độ lệch ngang `15–20 mm` làm dịch điểm bắt cạnh tới `10–19 mm`, nếu muốn chạy `MPROF_RUN` (`1500–2000 mm/s`) ổn định qua hành lang nhiều khoảng hở, có thể cộng lượng bù $\Delta s_{\text{eye}} \approx k_{\text{eye}} \cdot (d_{\text{side}} - 44\text{ mm})$ vào mốc cạnh cột trước khi cập nhật `move_start_mm`.
3. **Kiểm tra lại độ cân đối `IRL` ở khoảng cách 65–75 mm:** Ở đoạn tường giữa (`s = 240..420 mm`), `dL + dR ≈ 110 mm` (lớn hơn `88 mm` chuẩn `22 mm`) trong khi ở ô 1 và ô 4 là `81–87 mm` — nên kiểm tra xem tường trái ô 2–3 có bị lệch/mờ phản xạ hay bảng `IR_L_RawToMM` ở dải `800–900 ADC` hơi báo xa hơn thực tế.
