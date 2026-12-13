# Báo Cáo Phân Tích Chi Tiết `Wall_Scan_4Cells_Test` — Lần 2 (`[2026-12-12_lan2_irl-yeu.log](2026-12-12_lan2_irl-yeu.log)`)

- **Bài đo:** `Wall_Scan_4Cells_Test` (`#WALL_SCAN_BEGIN … #WALL_SCAN_END`), cấu hình `MPROF_RUN` (`MODE 2`).
- **Thông số chạy:** `dist_cmd_mm = 720,0 mm`, `dist_meas_mm = 718,8 mm` (sai số `-1,2 mm` / `-0,17 %`), `v_cmd_mms = 300 mm/s`, `ramp_mms2 = 5000 mm/s²`, `decel_mms2 = 4500 mm/s²`, `run_ms = 2560 ms`, `samples = 1331` (`dt = 2 ms`, `500 Hz`), kết quả `OK`.
- **Mốc hình học tham chiếu (`#REF`):** `tail_to_axle_mm = 30,0 mm`, `wall_ctr_l_mm = wall_ctr_r_mm = 44,0 mm`.

---

## 1. Đồ Thị Quan Hệ Giữa Quãng Đường Đi Được (`s_mm`) Và Giá Trị IR

![Đồ thị quan hệ giữa quãng đường đi được s_mm và 4 kênh IR, khoảng cách quy đổi dL/dR/dF, lệch theo tường phải, yaw và vận tốc — Lần 2](2026-12-12_lan2_irl-yeu.png)

> [!WARNING]
> **Phát hiện quan trọng nhất của lần đo này:** Kênh mắt trái **`IRL` chỉ đạt tối đa `540 ADC` (`dL_mm = 99–184 mm`)** — **lớn hơn ngưỡng có tường `80 mm` ở 100 % mẫu (`1331 / 1331` mẫu)** mặc dù dạng sóng `IRL` vẫn lên xuống **đồng bộ hoàn toàn** với tường bên phải (`IRR`).

---

## 2. Cấu Trúc Hành Lang 4 Ô Đọc Được Từ Tín Hiệu IR

So với Lần 1, pha xuất phát của lần đo này dịch sớm hơn khoảng `~45 mm` (ngay `s = 19,0 mm` bên phải đã gặp khoảng mở 1):

| Phân đoạn theo `s_mm` | Trạng thái tường phải (`dR <= 80`) | `IRR` / `dR_mm` | `IRL` / `dL_mm` *(luôn > 80 mm)* | `dF_mm` | `yaw_deg` |
| :--- | :--- | :--- | :--- | :---: | :---: |
| `0,0 .. 19,0 mm` | **Có tường phải** | `1814–1843` (`46–47 mm`) | `481–492` (`104–105 mm`) | `350–365 mm` | `+0,00° … +0,17°` |
| `19,0 .. 187,0 mm` | **Mở bên phải** (`width = 167,3 mm`) | Nền `169–242` (`210–249 mm`) | Nền `156–202` (`162–184 mm`) | `369–400 mm` | `+0,10° … +0,41°` |
| `187,0 .. 398,5 mm` | **Có tường phải** (`width = 211,5 mm`) | `1471–1890` (`45–61 mm`) | `407–534` (`100–114 mm`) | `316–359 mm` | `-3,68° … +0,00°` |
| `398,5 .. 550,8 mm` | **Mở bên phải** (`width = 151,7 mm`) | Nền `174–204` (`227–246 mm`) | Nền `201–248` (`146–163 mm`) | `348–365 mm` | `-0,88° … -0,10°` |
| `550,8 .. 718,8 mm` | **Có tường phải** | `1611–1997` (`41–55 mm`) | `400–540` (`99–115 mm`) | `307–329 mm` | `-2,44° … -0,05°` |

---

## 3. Phân Tích Chuyên Sâu: Hiện Tượng `IRL` Yếu Bất Thường & So Sánh Với Lần 1

| Chỉ số so sánh | Lần 1 (`media_…336a86f5.log`) | Lần 2 (`media_…86ee2f52.log`) | Ý nghĩa kỹ thuật |
| :--- | :---: | :---: | :--- |
| `dR_mm` khi có tường | `19–43 mm` *(lệch sát tường phải)* | **`44–51 mm`** *(rất gần tâm `44 mm`)* | Lần 2 xe đi **đúng giữa lòng ô** theo tường phải |
| `IRL` đỉnh khi có tường | **`804–1263 ADC`** (`dL = 52–76 mm`) | **`400–540 ADC`** (`dL = 99–115 mm`) | **Suy giảm ~2,3×** trên kênh `IRL` → **mù tường trái 100 %** |
| Cạnh mất tường phải (`dR > 80`) | `67,3` → `440,3 mm` (chu kỳ `373,0 mm`) | `19,0` → `398,5 mm` (chu kỳ `379,5 mm`) | Bề rộng khoảng mở phải `167,3` / `151,7 mm` |
| Cạnh có tường phải (`dR <= 80`) | `240,3` → `619,8 mm` (chu kỳ `379,5 mm`) | **`187,0` → `550,8 mm`** (chu kỳ **`363,8 mm`**) | Khớp rất sát `2 × 180 = 360 mm` (`+1,0 %`) |
| `in_center = 1` | `62,7 %` (`yaw`: `-0,10° … +3,93°`) | **`86,2 %`** (`yaw`: **`-3,68° … +0,41°`**) | Lần 2 chạy ổn định hơn nhiều, cuối bài `yaw = -0,21°` |
| Cảm biến trước `dF_mm` cuối bài | Giảm mạnh về `212–217 mm` (`IRFL/FR ≈ 224/252`) | Giữ ổn định `307–320 mm` (`IRFL/FR ≈ 158/149`) | Lần 2 **không có tường chắn gần** phía trước |
| Quãng đường / Vận tốc hành trình | `719,2 mm` / `310,0 ± 11,6 mm/s` | `718,8 mm` / **`309,4 ± 10,4 mm/s`** | Độ lặp lại cơ khí & PID vận tốc cực cao |

### Phân tích 2 nguyên nhân khả dĩ khiến `IRL` chỉ đạt `470–540 ADC` (`dL ≈ 100–115 mm`):
1. **Nếu lần 2 chạy trong cùng hành lang mê cung chuẩn rộng `168 mm` (`dL + dR = 88 mm`):**
   - Khi `dR = 45 mm`, khoảng cách thật từ mép trái thân xe tới tường trái phải là `dL_thật ≈ 43 mm` (tương ứng `IRL ≈ 1500–1600 ADC`).
   - Việc `IRL` chỉ đọc `470–540 ADC` (`dL = 100–114 mm`, lệch gần `60 mm`!) đồng thời vẫn lên xuống theo đúng vị trí các bức tường chứng tỏ **mắt trái đang bị suy giảm quang học/điện nghiêm trọng** (bị xoay/cụp góc LED phát hoặc photo-transistor bên trái, chạm lỏng chân, hoặc tường trái có vật liệu hấp thụ hồng ngoại mạnh).
2. **Nếu lần 2 chạy ở hành lang rộng hơn (~`230 mm`) hoặc chỉ gắn tường xa hơn ở bên trái:**
   - Khi đó `dL ≈ 100–115 mm` là khoảng cách thật và việc `dL > 80 mm` là đúng vật lý.

---

## 4. Hành Vi Cân Tâm (`in_center`) & Ổn Định Hướng (`yaw_deg`)

- **Hiệu quả bám 1 tường phải rất tốt:**
  - Vì `dL > 80 mm` xuyên suốt bài chạy, `Wall_CenterOffset()` hoạt động ở chế độ **bám 1 vách phải**.
  - Tại `s = 233,4 mm` (`dR = 58 mm > 44 + 10`) và `s = 592,3 mm` (`dR = 55 mm > 44 + 10`), `in_center` chuyển `1 → 0`, bẻ `yaw` sang **âm** (`-3,68°` ở ô 2 và `-2,44°` ở ô 4) để kéo xe sát về đúng **`dR = 44–45 mm`**, sau đó trả `in_center = 1` (`s = 299,8 mm` và `622,7 mm`).
  - Tổng thời gian xe chạy trong vùng chết (`in_center = 1`) đạt **`86,2 %`**, góc hướng cuối bài chỉ còn **`-0,21°`** và `dR = 51 mm` — ổn định hơn hẳn Lần 1 (`dR = 19 mm`, `yaw = +2,54°`).
- **Tín hiệu trước (`IRFL`, `IRFR`, `dF_mm`):**
  - Duy trì ở mức nền `IRFL ≈ 140–159`, `IRFR ≈ 100–152` (`dF ≈ 307–387 mm`), có vài xung nhiễu ngắn 1 mẫu (`dF` tụt thoáng về `199–219 mm` tại `s = 184, 651 mm`) nhưng không ảnh hưởng vì nằm xa dưới ngưỡng `MAZE_FRONT_FAR_IR = 400`.

---

## 5. Khuyến Nghị Kiểm Tra Ngay

1. **Xác minh ngay phần cứng mắt trái `IRL`:** Đặt xe đứng yên giữa 1 ô có đủ 2 tường chuẩn `168 mm` (`dL ≈ dR ≈ 44 mm`) và đọc `print_LED()`:
   - Nếu `IRR ≈ 1800–1900` còn `IRL` vẫn chỉ `~500` (thay vì `~1400–1600`), cần kiểm tra lại **góc nghiêng LED phát/thu bên trái, mối hàn điện trở hạn dòng LED, hoặc hiệu chỉnh lại bảng `ir_side_l` trong `adc.c`**.
   - Nếu không khắc phục, khi chạy mê cung thật (`MODE 1/3`), xe sẽ **không bao giờ nhận diện được tường bên trái** (`HW_LeftWall()` luôn trả `false` vì `dL > 80 mm`).
2. **Vận tốc hành trình (`309,4 ± 10,4 mm/s` vs `300 mm/s`):** Lặp lại y hệt Lần 1 (`310,0 mm/s`), xác nhận ổn định phần thừa `+9…10 mm/s` của feedforward ở tốc độ thấp.
