# Số liệu đo động cơ mới (6 V, 70 → 140 đếm / vòng ở TI12)

Mỗi lần đo có 2 file:
- **`.txt`:** bản CSV gốc xe gửi qua USB CDC, gồm `#CH_ALL` … `#CH_ALL_END` và tóm tắt firmware in kèm (từ 01/12/2026 có thêm `#CH_PARAM,KSR_L/R`).
- **`.html`:** báo cáo do `tools/motor_char_report.py` tạo (mở bằng trình duyệt, không cần mạng).

Tạo lại báo cáo từ file gốc: `python tools/motor_char_report.py docs/motor-data/<file>.txt`. Quy trình đo:
[../motor-characterization.md](../motor-characterization.md). Các log ngày 30/11–01/12/2026 bổ sung lưu trong `tools/logs/` (bị git bỏ qua).

| File | Ngày | Bài | Điều kiện | Ghi chú |
| :--- | :--- | :--- | :--- | :--- |
| `2026-11-29_lan1_ke-banh_banh-trai-khong-dem` | 29/11/2026 23:15 | 1–3 (`CHAR_RUN_STAND`) | Kê bánh, pin 2S, hệ số `pid.c` cũ (không dùng ở bài 1–3) | **Bánh trái 0 đếm ở cả 3 bài** dù PWM trái −2168…+2168: không dùng được cho bánh trái. Bánh phải: đứng yên thì chiều tới kẹt tới duty 650, chiều lùi quay từ 216; quay tay 617 đếm |
| `2026-11-29_lan2_ke-banh` | 29/11/2026 23:28 | 1–3 (`CHAR_RUN_STAND`) | Kê bánh, pin 2S | Cả 2 bánh có đếm ở bài 2–3. Dùng để đặt hệ số PID ngày 29/11 (dưới đây). Bài 1: trái 0 đếm, phải 781 đếm |
| `2026-11-30_lan4_san` | 30/11/2026 00:24 | 4–5 (`CHAR_RUN_FLOOR`) | Trên sàn, pin 2S, bài 5 chạy với bộ kê bánh (220 / 91 …) | Bước 1 (duty 458 / 312) bánh không quay; bước 2 chưa ổn định sau 800 ms. Bài 5 RMS 100 / 100 mm/s. Dùng để đặt hệ số sàn (dưới đây) |
| `2026-11-29_lan3_ke-banh` | 29/11/2026 23:50 | 1–3 (`CHAR_RUN_STAND`) | Kê bánh, firmware đã có hệ số PID mới (bài 1–3 hở vòng nên không dùng tới) | Lặp lại lần 2: trái tới 173 + 0,598·v, lùi 281 + 0,588·v; phải 93 + 0,550·v / 87 + 0,555·v; tau trái 59 / 56 ms, phải 66 / 66 ms (cả 2 bước đã ổn định). Từ đứng yên trái lùi kẹt tới −433. Bài 1: trái 0 đếm, phải 560 đếm |
| `tools/logs/char_20261201_093054` & `_094105` | 01/12/2026 09:30 / 09:41 | 1–3 (`CHAR_RUN_STAND`) | Kê bánh, pin 2S, firmware còn `TI1` (`ENCODER_CPR` 70) | Phục vụ chỉnh bộ PID 01/12 (quy về CPR 140: bánh trái chiều lùi cần thêm ~350 PWM so với chiều tới; bài 2 khớp `152 + 0,602·v` / `504 + 0,485·v`) |
| `tools/logs/char_20261201_095921` | 01/12/2026 09:59 | 1–3 (`CHAR_RUN_STAND`) | Kê bánh, pin 2S, đã đổi `TI12` (`ENCODER_CPR` 140, lúc đo đặt `KSR_L = 660`) | **Xác nhận CPR 140**: bài 1 trái `1307` đếm (9,34 vòng), phải `1193` đếm (8,52 vòng); tốc độ đỉnh không tải trùng khớp lần cũ. Bài 2 bánh phải chiều tới khựng tạm thời ở bước 1517–1951 PWM; trái lùi chỉ cao hơn tới ~145 PWM |
| `2026-12-04_lan5_ke-banh_full-8v3` | 04/12/2026 23:41 | 1–3 (`CHAR_RUN_STAND`) | Kê bánh, pin 2S, **bỏ giới hạn 6 V (`PWM_MAX = 3000`, 8,30 V)**, motor mới, `TI12` (`ENCODER_CPR` 140) | **Full áp 8,3 V:** đỉnh không tải đạt **5266 / 5391 mm/s** (tiến) và **−5192 / −5133 mm/s** (lùi), lệch 2 bánh chỉ 1–3 % từ 1200..3000 PWM; `tau` kê bánh **63 / 59 ms**. Lưu ý: bánh phải chiều tiến kẹt ở 300/600 PWM (`0 / 3 mm/s`), từ 900 PWM chạy mượt |
| `2026-12-05_lan6_ke-banh_full-8v3` | 05/12/2026 00:07 | 1–3 (`CHAR_RUN_STAND`) | Kê bánh, pin 2S đầy, full áp `PWM_MAX = 3000` (8,30 V), giữ nguyên hệ số `pid.c` cũ (bài 1–3 hở vòng) | **Bánh phải hết kẹt hoàn toàn** (`300 PWM = 429 mm/s`, khớp 10/10 mức, lệch max chỉ 15 PWM); đỉnh không tải **5648 / 5678 mm/s** (tiến, lệch 0,5 %) và **−5405 / −5882 mm/s** (lùi); `Kf ≈ 0,509 / 0,505` cực cân; cả 2 bước bài 3 đều ổn định (`tau = 56 / 61 ms` ở 1500 PWM, `67 / 61 ms` ở 3000 PWM) |
| `2026-12-05_lan7_ke-banh_full-8v3` | 05/12/2026 00:51 | 1–3 (`CHAR_RUN_STAND`) | Kê bánh, pin 2S, full áp `PWM_MAX = 3000` (8,30 V), đã nạp hệ số `pid.c` mới (`0,509 / 0,505`), kiểm lại sau khi xử lý cọ bánh trái | **Hết hẳn kẹt chiều lùi bánh trái** (khớp 10/10 mức, lệch max 47 PWM); bước `3000 PWM` 2 bánh gần như giống hệt nhau: `5483 / 5491 mm/s` (lệch 0,15 %), **`tau = 63 / 63 ms`**, `a_max = 48327 / 48139 mm/s²`. Lưu ý nhẹ: trái `300 PWM` mới `3 mm/s` và bước `1500` hơi chậm (`t90 = 188 ms`) |
| `2026-12-05_lan8_san_full-8v3` | 05/12/2026 01:00 | 4–5 (`CHAR_RUN_FLOOR`) | **Trên sàn 1 m**, pin 2S, full áp `PWM_MAX = 3000`, bộ PID tạm (`Kf 0,509/0,505`, `Ka 0,292/0,223`) | **Đo thành công cả 2 bài, không trượt bánh (`enc/acc = 1,00`), lệch hướng hở vòng chỉ `5,2°`:** Bài 4 bước 1 ổn định hoàn toàn → **`tau` sàn = `274 / 277 ms`** (nhanh gấp ~2,5 lần motor cũ!). Bài 5 **RMS = `18,6 / 18,0 mm/s`**, `|dPWM| = 21,9 / 19,0`; khớp sàn **`300 + 0,5877·v`** (trái) / **`259 + 0,5455·v`** (phải); vọt lố 15–19 % do `Ka` tạm còn dư ~1,8 lần |
| `2026-12-05_lan9_san_pid-moi` | 05/12/2026 01:15 | 4–5 (`CHAR_RUN_FLOOR`) | **Trên sàn 1 m**, full áp `PWM_MAX = 3000`, bộ PID theo `tau = 274 ms` (`Ka 0,137/0,128`, `Kp 3,53/3,28`, `Ki 12,88/11,84`) | **Xấu hơn Lần 8 rõ rệt (RMS tăng `18 → 45–48 mm/s`, vọt lố tăng `28 %`, `Bam_max 127 mm/s`):** chứng minh `tau` quán tính thật trên sàn vẫn ~550–700 ms (bước 1 bài 4 chỉ là vùng ma sát thấp); giảm `Ka` 1 nửa + tăng `Ki` gấp đôi làm hụt tốc lúc tăng/giảm và tích phân bắn vọt lố → **quay về nền bộ Lần 8** |
| `2026-12-05_lan10_san` | 05/12/2026 10:42 | 5 *(Bài 4 mất header đầu qua USB)* | **Trên sàn 1 m**, full áp `PWM_MAX = 3000`, bộ PID Lần 8 (`Ks 350/270`, `Ks_rev 425/0`, `Kf 0,509/0,505`, `Ka 0,292/0,223`, `Kp 5,09/5,05`, `Ki 6,21/8,02`) | **Lặp lại ổn định cao:** **14/14 bước** đều vào ngưỡng ổn định (`96–190 ms`), **RMS `19,3 / 21,1 mm/s`**, `|dPWM| = 21,8 / 19,3`, vọt lố lùi chỉ `3,3 / 2,5 %`, dừng về `0` sai số `0,0 mm/s`; khớp sàn **`357 + 0,5482·v`** (trái) / **`278 + 0,5447·v`** (phải) khớp rất sát `Ks 350 / 270` đang dùng |
| [`2026-12-05_max_perf_4x2_report.md`](2026-12-05_max_perf_4x2_report.md) | 05/12/2026 | `Max_Accel_Brake_Test` (4 ô `+3000` + 2 ô `-3000`) | **Trên sàn 1,6 m**, full áp `PWM_MAX = 3000`, `TI12` (`ENCODER_CPR = 140`) | **Đo hiệu năng đỉnh & độ bám phanh lốp:** tốc độ đỉnh `~2,20 m/s` trong `556 ms` (trượt bánh lúc xuất phát `7–8 %`), độ bám phanh tối đa **`4430–4560 mm/s²` (`0,45–0,46 g`)**, khóa bánh dưới `-3000` PWM sau `44 ms` gây văng đuôi `10–22°`; **xác nhận `MP_RUN_DECEL_MMS2 = 3500 mm/s²` là an toàn** |
| `2026-12-11_lan11_ke-banh_full-8v3` ([báo cáo](2026-12-11_lan11_ke-banh_report.md)) | 11/12/2026 | 1–3 (`CHAR_RUN_STAND`) | Kê bánh, pin 2S đầy, full áp `PWM_MAX = 3000`, `TI12` (`ENCODER_CPR = 140`), sau tách `hw_tests` | **Động cơ khỏe hơn và bánh trái cân 2 chiều:** đỉnh không tải **5780 / 5980 mm/s** (tiến) và **−5690 / −6005 mm/s** (lùi), `tau = 65 / 66 ms`, `Kf ≈ 0,498 / 0,481`. **Bánh trái lùi `94 + 0,4962·v` gần trùng tới `89 + 0,5007·v`** (chênh chỉ +5 PWM so với +92 ở Lần 7) → thử hạ `pid_speed_left.Ks_rev = 0,0` (chờ kiểm trên sàn). **Quan sát mới:** gyro Z dao động `±17 °/s` (~62 Hz, trùng tần số quay bánh) và gia tốc ngang đạt đỉnh `±1 g` quanh 5 m/s |

## Hệ số PID hiện tại trong `pid.c` (cập nhật 11/12/2026, `TI12` 140 đếm/vòng, full 8,3 V `PWM_MAX = 3000`)

Nền hệ số xác nhận trên sàn 1 m qua Lần 8 (`2026-12-05_lan8_san_full-8v3`) và Lần 10 (`2026-12-05_lan10_san`), cộng cập nhật `pid_speed_left.Ks_rev = 0,0` ngày 11/12/2026 sau Lần 11 kê bánh (chưa kiểm lại trên sàn bằng `CHAR_RUN_FLOOR`):

| Bánh | `Ks` | `Ks_rev` | `Kf` | `Ka` | `Kp` | `Ki` | `Kd` |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| Trái (`pid_speed_left`) | **350,0** | **0,0** (= `Ks`, đổi từ `425,0` ngày 11/12/2026) | **0,509** | **0,292** | **5,09** | **6,21** | 0,0 |
| Phải (`pid_speed_right`) | **270,0** | **0,0** (= `Ks`) | **0,505** | **0,223** | **5,05** | **8,02** | 0,0 |

- Kết quả đo thực tế trên sàn 1 m (với bộ nền Lần 8/10): **14/14 bước** ổn định (`96–190 ms`), RMS **`18,6 / 18,0 mm/s`** (Lần 8) và **`19,3 / 21,1 mm/s`** (Lần 10), `|dPWM|` trung bình `21,8 / 19,3`, lùi `-300 mm/s` sai số `-1,7 / +4,2 mm/s`, dừng về `0` không vọt lố (`0 %`). Thử hạ `Ka` theo `tau = 274 ms` ở Lần 9 làm RMS tăng lên `45–48 mm/s` và vọt lố `28 %` nên giữ bộ nền Lần 8.
- **Lưu ý sau Lần 11 (`11/12/2026`):** `pid_speed_left.Ks_rev` đã đặt về `0,0` vì bánh trái chiều lùi trên giá kê không còn nặng hơn chiều tới (`94` vs `89 PWM`); **cần chạy lại `CHAR_RUN_FLOOR`** để xác nhận chiều lùi `-300 mm/s` trên sàn thật (nếu vẫn hụt tốc thì tăng lại `Ks_rev`). Chi tiết: [`2026-12-11_lan11_ke-banh_report.md`](2026-12-11_lan11_ke-banh_report.md).

## Lần 8: trên sàn 1 m — Bài 4 & Bài 5 full áp 8,3 V (`PWM_MAX = 3000`, 05/12/2026 01:00)

File gốc & báo cáo HTML: [`2026-12-05_lan8_san_full-8v3.txt`](2026-12-05_lan8_san_full-8v3.txt), [`2026-12-05_lan8_san_full-8v3.html`](2026-12-05_lan8_san_full-8v3.html).

| Thông số (trên sàn có tải, `ENCODER_CPR = 140`, `PWM_MAX = 3000`) | Bánh trái | Bánh phải |
| :--- | :--- | :--- |
| Bài 4 bước 1 (`528 / 446 PWM`, 900 ms): `v_cuối` / **`tau` sàn** / quãng đường | `236 mm/s` / **`274 ms`** / `142 mm` | `241 mm/s` / **`277 ms`** / `143 mm` |
| Bài 4 bước 2 (`731 / 648 PWM`, 900 ms): `v_cuối` / quãng đường / phanh | `499 mm/s` / `278 mm` / `378 ms` (`1398 mm/s²`) | `508 mm/s` / `277 mm` / `400 ms` (`1314 mm/s²`) |
| Bài 4 độ bám & cân bằng hở vòng | `encoder / gia tốc kế = 1,00` (không trượt) | Hướng xe cả bài chỉ lệch **`5,2°`** |
| Bài 5 độ bám PID (bộ tạm `Ka = 0,292 / 0,223`) | **RMS `18,6 mm/s`**, `TB |dPWM| = 21,9` | **RMS `18,0 mm/s`**, `TB |dPWM| = 19,0` |
| Bài 5 khớp PWM xác lập có tải (`4 mức tiến`) | **`duty = 300 + 0,5877·v`** (lệch max 36) | **`duty = 259 + 0,5455·v`** (lệch max 33) |
| Bài 5 chiều lùi `-300 mm/s` (`PWM_TB` → `Ks_rev` sàn ước lượng) | `-651` → **`Ks_rev ≈ 475`** (sai số `-1,7 mm/s`) | `-516` → **`Ks_rev ≈ 352`** (sai số `+4,2 mm/s`) |

- **Phát hiện quan trọng:** `tau` có tải trên sàn của motor mới chỉ là **`274 / 277 ms`** (nhanh gấp ~2,5–3 lần motor cũ `820 / 630 ms`!). Do bộ PID tạm vẫn giữ `Ka = 0,292 / 0,223` (dư ~1,8 lần so với `Kf·tau = 0,161 / 0,151`), khâu `Ka` đẩy `PWM_max` lên `1332–1647` và gây vọt lố `15–19 %`. Hạ `Ka` về `0,85·Kf·tau` (`0,137 / 0,128`) và dùng đúng `Ks/Ks_rev/Kf` sàn mới sẽ giảm vọt lố xuống rất thấp.

## Lần 7: kê bánh full áp 8,3 V — kiểm lại sau xử lý bánh trái (`PWM_MAX = 3000`, 05/12/2026 00:51)

File gốc & báo cáo HTML: [`2026-12-05_lan7_ke-banh_full-8v3.txt`](2026-12-05_lan7_ke-banh_full-8v3.txt), [`2026-12-05_lan7_ke-banh_full-8v3.html`](2026-12-05_lan7_ke-banh_full-8v3.html).

| Thông số (không tải, `ENCODER_CPR = 140`, `PWM_MAX = 3000`) | Bánh trái | Bánh phải |
| :--- | :--- | :--- |
| Vận tốc ở `PWM_MAX = 3000` (8,30 V), tới / lùi | **5558 / −5380 mm/s** | **5483 / −5697 mm/s** |
| Khớp tới `duty = Ks + Kf·v` (firmware / `motor_char_report.py`) | `131 + 0,5114·v` (`142 + 0,5068·v`, lệch max 45) | `78 + 0,5304·v` (`82 + 0,5284·v`, lệch max 23) |
| Khớp lùi `duty = Ks + Kf·v` (firmware / `motor_char_report.py`) | `223 + 0,5126·v` (`228 + 0,5099·v`, lệch max 47) | `100 + 0,5130·v` (`93 + 0,5162·v`, lệch max **12**) |
| Bắt đầu quay khi tăng dần duty (dốc tiến) | `200` (0,55 V), giữ tới `180` | `260` (0,72 V), giữ tới `60` |
| Bước `3000 PWM`: `v_cuối` / `t10–t50–t63–t90` / **`tau`** | `5483 mm/s` / `8–46–66–150 ms` / **`63 ms`** | `5491 mm/s` / `8–48–66–146 ms` / **`63 ms`** |
| Gia tốc cực đại 80 ms / phanh từ ~5500 mm/s | `48327 mm/s²` / `154 ms` (`57432 mm/s²`) | `48139 mm/s²` / `182 ms` (`50937 mm/s²`) |
| Hệ số đề xuất kê bánh (KHÔNG dùng trực tiếp trên sàn) | `Ks 177, Kf 0,5120, Ka 0,03202, Kp 1,536, Ki 8,19` | `Ks 89, Kf 0,5217, Ka 0,03293, Kp 1,565, Ki 8,26` |

- **Đánh giá:** Đã hết hoàn toàn lỗi kẹt chiều lùi bánh trái (không còn đứng im ở `-600 PWM`, khớp đủ 10/10 mức). Ở `1200–3000 PWM`, hai bánh cân bằng gần như tuyệt đối (`97,8–102,0 %`, `tau = 63 / 63 ms`). Bộ hệ số tạm `Kf = 0,509 / 0,505` vừa nạp trong `pid.c` rất sát số đo thực tế (`0,512 / 0,522`) — sẵn sàng chạy **`CHAR_RUN_FLOOR`** (Bài 4–5 trên sàn 1 m).

## Lần 6: kê bánh full áp 8,3 V — lặp lại sau kiểm tra cơ khí (`PWM_MAX = 3000`, 05/12/2026)

File gốc & báo cáo HTML: [`2026-12-05_lan6_ke-banh_full-8v3.txt`](2026-12-05_lan6_ke-banh_full-8v3.txt), [`2026-12-05_lan6_ke-banh_full-8v3.html`](2026-12-05_lan6_ke-banh_full-8v3.html) *(hệ số `pid.c` chưa đổi, bài 1–3 hở vòng nên không dùng PID)*.

| Thông số (không tải, `ENCODER_CPR = 140`, `PWM_MAX = 3000`) | Bánh trái | Bánh phải |
| :--- | :--- | :--- |
| Vận tốc ở `PWM_MAX = 3000` (8,30 V), tới / lùi | **5648 / −5405 mm/s** | **5678 / −5882 mm/s** |
| Khớp tới `duty = Ks + Kf·v` (firmware / `motor_char_report.py`) | `142 + 0,5058·v` (`142 + 0,5057·v`, lệch max 26) | `58 + 0,5127·v` (`66 + 0,5086·v`, lệch max **15**) |
| Khớp lùi `duty = Ks + Kf·v` (firmware / `motor_char_report.py`) | `215 + 0,5128·v` (`220 + 0,5105·v`, lệch max 23) | `96 + 0,4971·v` (`90 + 0,4999·v`, lệch max 38) |
| Bắt đầu quay khi tăng dần duty (dốc tiến) | `180` (0,50 V), giữ tới `100` | `200` (0,55 V), giữ tới `60` |
| Bước `1500 PWM`: `v_cuối` / `t10–t50–t63–t90` / **`tau`** | `2538 mm/s` / `8–40–58–128 ms` / **`56 ms`** | `2812 mm/s` / `8–46–66–150 ms` / **`61 ms`** |
| Bước `3000 PWM`: `v_cuối` / `t10–t50–t63–t90` / **`tau`** | `5577 mm/s` / `8–48–70–156 ms` / **`67 ms`** | `5663 mm/s` / `8–46–66–142 ms` / **`61 ms`** |
| Gia tốc cực đại 80 ms / phanh từ ~5650 mm/s | `47886 mm/s²` / `152 ms` (`58428 mm/s²`) | `49966 mm/s²` / `176 ms` (`54580 mm/s²`) |
| Hệ số đề xuất kê bánh (KHÔNG dùng trực tiếp trên sàn) | `Ks 179, Kf 0,5093, Ka 0,02875, Kp 1,528, Ki 9,02` | `Ks 77, Kf 0,5049, Ka 0,03086, Kp 1,515, Ki 8,26` |

- **So với Lần 5:** Bánh phải đã **hết kẹt hoàn toàn ở chiều tiến** (quay ngay từ `300 PWM = 429 mm/s`, khớp đủ 10/10 mức, lệch tuyến tính chỉ `15 PWM`). Vận tốc đỉnh tăng lên **~5,66 m/s** (lệch 2 bánh chiều tiến chỉ **0,5 %**), `Kf` 2 bánh gần như trùng nhau (`0,5093` vs `0,5049`), cả 2 bước bài 3 đều đạt ổn định.
- **Lưu ý nhỏ:** Bánh trái chiều lùi đứng yên ở `-300 PWM` (`0 mm/s`, `Ks_lùi = 215` chỉ cao hơn tiến `+73 PWM`, hoàn toàn bình thường). Bước tiếp theo là chạy **`CHAR_RUN_FLOOR`** (Bài 4–5 trên sàn trống `>= 1,5 m`) để đo `tau` và `Ks/Kf` có tải rồi cập nhật `pid.c`.

## Lần 5: kê bánh full áp 8,3 V — motor mới (`PWM_MAX = 3000`, 04/12/2026)

File gốc & báo cáo HTML: [`2026-12-04_lan5_ke-banh_full-8v3.txt`](2026-12-04_lan5_ke-banh_full-8v3.txt), [`2026-12-04_lan5_ke-banh_full-8v3.html`](2026-12-04_lan5_ke-banh_full-8v3.html).

| Thông số (không tải, `ENCODER_CPR = 140`, `PWM_MAX = 3000`) | Bánh trái | Bánh phải |
| :--- | :--- | :--- |
| Vận tốc ở `PWM_MAX = 3000` (8,30 V), tới / lùi | 5266 / −5192 mm/s | 5391 / −5133 mm/s |
| Khớp tới `duty = Ks + Kf·v` (firmware / `motor_char_report.py`) | `106 + 0,5439·v` (`114 + 0,5396·v`) | `157 + 0,5296·v` (`149 + 0,5327·v`) |
| Khớp lùi `duty = Ks + Kf·v` (firmware / `motor_char_report.py`) | `221 + 0,5401·v` (`211 + 0,5452·v`) | `25 + 0,5737·v` (`33 + 0,5690·v`) |
| Bắt đầu quay khi tăng dần duty (dốc tiến) | `140` (0,39 V), giữ tới `80` | **`260`** (0,72 V), giữ tới `60` |
| Bước `3000 PWM`: `v_cuối` / `t10–t50–t63–t90` / **`tau`** | `5329 mm/s` / `8–46–66–150 ms` / **`63 ms`** | `5158 mm/s` / `8–46–64–138 ms` / **`59 ms`** |
| Gia tốc cực đại 80 ms / phanh từ ~5300 mm/s | `46893 mm/s²` / `150 ms` (`59137 mm/s²`) | `45232 mm/s²` / `172 ms` (`50809 mm/s²`) |
| Hệ số đề xuất kê bánh (KHÔNG dùng trực tiếp trên sàn) | `Ks 163, Kf 0,5420, Ka 0,03431, Kp 1,626, Ki 8,56` | `Ks 91, Kf 0,5517, Ka 0,03270, Kp 1,655, Ki 9,31` |

- **Điểm tốt:** Hai bánh rất khỏe (~5,3 m/s ở 8,3 V) và cân nhau (`phải/trái = 97,0–102,4 %` trên toàn dải `1200–3000 PWM`); chiều lùi bánh trái chỉ còn nặng hơn chiều tới `+115 PWM` (giảm mạnh so với mức `+350 PWM` trước đây); rung gia tốc kế thấp (`< 0,1 g`).
- **Cần kiểm tra cơ khí:** Ở bài 2 chiều tiến, bánh phải đứng yên tại `300 PWM` (`0 mm/s`) và `600 PWM` (`3 mm/s`) trước khi bứt lên `1360 mm/s` ở `900 PWM` (bước `1500 PWM` ở bài 3 cũng tăng chậm hơn trái `t50 = 60` vs `44 ms`) → cần kiểm tra cọ/kẹt nhẹ trên trục/bánh răng bên phải, sau đó chạy **`CHAR_RUN_FLOOR`** (bài 4–5) để đo `tau` và `Ks/Kf` có tải trên sàn.

## Lần 2: số liệu chính (không tải, theo `ENCODER_CPR` 70)

| Thông số | Bánh trái | Bánh phải |
| :--- | :--- | :--- |
| Vận tốc ở `PWM_MAX` 2168 (6 V), tới / lùi | 3314 / −3297 mm/s | 3740 / −3833 mm/s |
| Khớp tới duty = Ks + Kf·v (lệch tối đa) | 191 + 0,610·v (35) | 81 + 0,560·v (28) |
| Khớp lùi (bỏ mức −650 còn kẹt ở 38 mm/s) | 339 + 0,568·v (23) | 97 + 0,554·v (23) |
| Bắt đầu quay khi tăng dần duty | 216 | 216 |
| Từ đứng yên, mức cố định | Lùi kẹt tới −650, quay ở −867 | Quay từ 216 |
| tau (bước 50 %, khớp quãng đường) | 57 ms | 67 ms |
| Phanh từ ~3400 / ~3900 mm/s | 128,6 mm trong 110 ms | 183,7 mm trong 142 ms |

Cùng duty, bánh phải nhanh hơn bánh trái 13–25 %.

## Lần 4: trên sàn (30/11/2026)

**Bài 4 (bước PWM hở vòng, duty feedforward của bộ kê bánh):**
- **Bước 1:** duty 458 / 312 (nhắm 400 mm/s) trong 800 ms, **cả 2 bánh không quay**. Trên giá kê, bánh quay từ ~216.
- **Bước 2:** duty 757 / 589 (nhắm 900 mm/s). Sau 800 ms mới tới 367 / 365 mm/s và vẫn đang tăng, nên firmware không tính
  được tau (cần bước đã ổn định).
- **Khớp bậc 1 + trễ lên quãng đường của bước 2** (khớp tay, script trong scratchpad, chưa có trong `motor_char_report.py`):

  | Bánh | duty | v_ss | tau | Trễ | Lệch quãng đường RMS |
  | :--- | :--- | :--- | :--- | :--- | :--- |
  | Trái | 757 | ~621 mm/s | ~820 ms | 24 ms | 1,0 mm |
  | Phải | 589 | ~537 mm/s | ~630 ms | 44 ms | 0,8 mm |

  - tau trên sàn gấp 10–14 lần trên giá kê (57 / 66 ms): quán tính xe quy về động cơ lớn, có thể vì hộp số tỉ số thấp
    (không tải tới 3,3–3,7 m/s ở 6 V).
  - Ks sàn = duty − Kf·v_ss ≈ 384 / 292 (giá kê 178 / 88), khớp việc bước 1 không quay.
  - Chỉ có 1 bước chưa ổn định, nên tau và Ks có thể sai khoảng ±30 %.
- **Phanh:** trung bình 1332 / 1197 mm/s². Gia tốc kế: đỉnh 628 lúc tăng tốc, 2505 lúc phanh. Xe lệch hướng 3,8°.

**Bài 5 (PID, bộ kê bánh):**
- Sai số RMS 100 / 100 mm/s, vọt lố 44–46 % ở 400 → 600, nhiều mức không ổn định, bánh trái không tới −300.
- Cuối mỗi mức 350 ms xe vẫn đang tăng / giảm tốc (ví dụ mức 300 sau 600: PWM 256 / 140 mà vẫn 328–407 mm/s), tức là
  quán tính chiếm phần lớn PWM.
- Khớp duty theo v trên sàn: 430 + 0,747·v / 311 + 0,580·v, lệch tối đa 524 / 443, không tin được vì chưa xác lập.
- PID tái tạo trong script khớp PWM firmware (lệch max 0).

## Hệ số PID trước đó trong `pid.c` (01/12/2026, `TI12` 140 đếm / vòng, giới hạn 6 V `PWM_MAX = 2168` — đã thay ngày 05/12/2026)

Dựa trên kết quả 2 lần đo giá kê sáng 01/12/2026 (`tools/logs/char_20261201_093054` và `094105`), kết hợp thông số sàn từ lần 4 ngày 30/11 (`tau` 820 / 630 ms, `Ks` 384 / 292) và việc chuyển encoder sang `TI12` (`ENCODER_CPR` = 140), `pid.c` nạp bộ mới với trường **`Ks_rev`** cho chiều lùi:

| Bánh | `Ks` | `Ks_rev` | `Kf` | `Ka` = 0,7·`Kf`·`tau` | `Kp` = 10·`Kf` | `Ki` = `Kp` / `tau` |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| Trái | 384 | **600** | 0,607 | 0,349 | 6,07 | 7,40 |
| Phải | 292 | **0** (= `Ks`) | 0,554 | 0,244 | 5,54 | 8,79 |

- **Vì sao đặt `Ks_rev = 600`:** ở 2 lần đo sáng `09:30` / `09:41`, bánh trái chiều lùi cần thêm ~350 PWM so với chiều tới (quy sang 140 đếm/vòng: `504 + 0,485·v` so với `152 + 0,602·v`, đứng yên kẹt tới −650), còn ở lần `09:59` chỉ cao hơn ~145 PWM (`302 + 0,587·v` so với `158 + 0,610·v`, giống 29/11). Mô phỏng `charsim` với hai mức ma sát cho `Ks_rev = 530 / 600 / 660` ra RMS trái `11,1–12,5 / 12,6–10,6 / 14,5–9,9 mm/s` → chọn **600** làm giá trị giữa (bù phần kẹt cơ khí chiều lùi; bánh phải đặt `0` để dùng `Ks`).
- **Vì sao tăng lên `Kp = 10·Kf` (nhờ 140 đếm/vòng):** ở 70 đếm/vòng bộ `10·Kf` bị rung PWM 32–41/chu kỳ nên bị loại; ở 140 đếm/vòng nhiễu lượng tử giảm một nửa nên `|ΔPWM|` giảm về 21–25/chu kỳ (tương đương bộ `6·Kf` ở 70 đếm/vòng). Phương án dự phòng ghi chú trong `pid.c` nếu xe rít/rung trên sàn là hạ về `Kp = 6·Kf` (`3,64 / 3,32`, `Ki 4,44 / 5,27`, `Ka 0,423 / 0,297`, vẫn giữ `Ks_rev`).
- **Kết quả kiểm tra trên giá kê với firmware `TI12` (01/12/2026 09:59, `tools/logs/char_20261201_095921`):**
  - Chạy `CHAR_RUN_STAND` (hở vòng, chưa chạy bài 5 trên xe thật): bài 1 quay tay đếm `1307 / 1193` (`9,34 / 8,52` vòng ở 140 đếm/vòng), vận tốc đỉnh không tải bài 2–3 đạt `3301 / 3676 mm/s` khớp với lần đo cũ → xác nhận `ENCODER_CPR = 140`. `Kf` (`0,610 / 0,587`) và `tau` giá kê (`60 / 71 ms`) không đổi đáng kể; `Ks` bánh phải chiều tới dao động 80 vs 158 giữa 2 lần đo cách 10 phút.
  - **Sự cố ghi nhận ở lần `09:59`:** bánh phải chiều tới trong bài 2 bị khựng gần như đứng yên ở mức `1517–1951 PWM` trong `0,1–0,5 s` (tốc độ tụt còn `270–900 mm/s` thay vì ~2500 mm/s), sau đó vọt lại; chiều lùi và bước `2168 PWM` ở bài 3 vẫn chạy bình thường → nghi cọ/kẹt cơ khí (giá kê, dây, lốp), chưa xử lý dứt điểm.
- **Dự đoán vòng kín bằng mô phỏng (CHƯA chạy trên xe thật — `charsim/tune3.py`, `margins.py`, `sim_yawf`):**
  - **Trên sàn** (`tau 820/630 ms`, `Ks 384/292`, lùi trái `736`): bài 5 mô phỏng cho RMS danh định `9,9 / 8,2 mm/s`, xấu nhất (`tau ×1,4`) `30 / 26 mm/s` (cải thiện rõ so với bộ 30/11 từng có lỗi bước 0 → −300 ở bánh trái sai 51 mm/s), vọt lố danh định **8–10 %** (xấu nhất `tau ×0,6`: **15–19 %**), thời gian lên 90 % là `86–96 ms` (bị ramp 2000 giới hạn), ổn định trong `78–88 ms` (tăng) / `132–140 ms` (giảm). Dự trữ ổn định tuyến tính trên sàn: **PM 69–80°, GM 15–24 dB** (tần số cắt 1,4–4 Hz). Hồi quy trong `sim_yawf` cho `Straight_Test` 3×2 m và `Curve_Test` tương đương bộ cũ.
  - **Trên giá kê (`tau 60/71 ms`):** dự trữ pha chỉ còn **PM 0–8°, GM 0,1–1,3 dB** (bài 5 mô phỏng vọt lố **53–82 %** và không ổn định, sát dao động) → **chống chỉ định chạy bài 5 trên giá kê** với bộ `10·Kf` này (phương án dự phòng `6·Kf` cho PM 30–37° trên giá kê).
- Công cụ báo cáo [tools/motor_char_report.py](../../tools/motor_char_report.py) đã đọc thêm `#CH_PARAM,KSR_L/R` (khớp 0 PWM lệch khi tái tạo trên log mô phỏng).

## Hệ số PID đặt trong `pid.c` (30/11/2026, cho xe trên sàn, từ lần 4 — đã thay ngày 01/12/2026)

Mô phỏng (`scratchpad/charsim`, `pid.c` + `motor_char.c` thật):
- **Mô hình sàn:** tau 820 / 630 ms, Ks 384 / 292, Kf như giá kê, ma sát tĩnh 1,25·Ks. Chiều lùi bánh trái = Ks lùi giá kê
  + phần tăng trên sàn.
- **Kiểm mô hình:** bài 5 chạy bộ kê bánh trên mô hình này cho RMS 115 / 98 mm/s; xe thật cho 100 / 100.
- **Độ bền:** thử thêm tau ×0,6 / ×1,4 và Ks −20 / +20 %.

| Bánh | Ks | Kf | Ka = 0,85·Kf·tau | Kp = 6·Kf | Ki = Kp / tau |
| :--- | :--- | :--- | :--- | :--- | :--- |
| Trái | 384 | 0,607 | 0,423 | 3,64 | 4,44 |
| Phải | 292 | 0,554 | 0,297 | 3,32 | 5,27 |

| Bộ (bài 5, mô phỏng sàn) | RMS trái / phải danh định | Xấu nhất trong 5 mô hình | PWM rung TB / chu kỳ |
| :--- | :--- | :--- | :--- |
| Bộ kê bánh (220 / 91, Kp 3·Kf, Ki Kf / tau kê bánh) | 115 / 98 | 143 (tau ×1,4) | 9–12 |
| Ks, Ka sàn, Kp 3·Kf, Ki Kf / tau | 20 / 9 | 67 (tau ×0,6) | 15–21 |
| Ks, Ka sàn, Kp 3·Kf, Ki Kp / tau | 18 / 11 | 69 (tau ×0,6) | 15–21 |
| Ks, Ka sàn, Kp 6·Kf, Ki Kp / tau | 15 / 14 | 56 (tau ×0,6) | 22–32 |
| **Như trên, Ka × 0,85 (đang dùng)** | **13 / 8** | **40 (tau ×0,6)** | **21–30** |
| Như trên, Ka × 0,7 | 23 / 16 | 52 (tau ×1,4) | 21–26 |
| Kp 10·Kf, Ki Kp / tau, Ka × 0,7 | 13 / 9 | 35 (tau ×1,4) | 32–41 |

- **Vì sao Ka × 0,85:** Ka = Kf·tau đủ 100 % thì vọt lố mạnh khi tau thật nhỏ hơn số đo; 0,7 thì chậm khi tau thật lớn hơn.
  0,85 cho trường hợp xấu nhất nhỏ nhất ở Kp 6·Kf.
- **Vì sao không Kp 10·Kf:** xấu nhất tốt hơn một chút nhưng PWM rung 32–41 / chu kỳ.
- **Không dùng trên giá kê:** Ka gấp ~12 lần không tải, nên bài 5 trên giá kê sẽ vọt lố nhiều.
- **`motor_char` vẫn đề xuất kiểu cũ** (`CHAR_KP_PER_KF` 3, `CHAR_KI_PER_KF` 1, Ka = Kf·tau). Chạy `CHAR_RUN_FLOOR`
  thì bài 5 dùng thẳng bộ trong `pid.c` (không có bài 2 nên không nạp đề xuất).

### Bộ cho giá kê (30/11/2026, từ lần 2 + 3, đã thay)

Khớp lại 2 lần theo cùng một cách (bỏ mức |v| < 100 mm/s còn kẹt), lấy trung bình:
- **Trái:** chiều tới 178 + 0,607·v, chiều lùi 334 + 0,570·v. Chiều lùi cần thêm ~150 PWM, lặp lại ở cả 2 lần.
- **Phải:** 88 + 0,554·v / 93 + 0,554·v.
- **tau:** trái 57 ms, phải 66 ms.

Mô hình bánh dựng từ các số này (kể cả chiều lùi bánh trái). Đã thử 14 bộ hệ số trên mô phỏng với bài 5, ở 3 mức tải trên
sàn giả định: như kê bánh, tau ×2 / Ks ×1,25, tau ×3 / Ks ×1,5.

Bộ này dùng cho bài 5 của lần 4 trên sàn.

| Bánh | Ks | Kf | Ka = Kf·tau | Kp = 3·Kf | Ki = Kf / tau |
| :--- | :--- | :--- | :--- | :--- | :--- |
| Trái | 220 | 0,597 | 0,0340 | 1,79 | 10,5 |
| Phải | 91 | 0,554 | 0,0366 | 1,66 | 8,4 |

| Bộ (bài 5, mô phỏng) | Sai số RMS trái / phải theo 3 mức tải (mm/s) | Mức không vào ±40 mm/s | PWM rung TB / chu kỳ |
| :--- | :--- | :--- | :--- |
| Kp = Kf, Ki = Kp / tau (bộ đặt 29/11) | 24 / 16 · 36 / 28 · 61 / 52 | 0 · 2 · 5 | 4,5 |
| Kp = 2·Kf, Ki = Kf / tau | 20 / 17 · 26 / 18 · 46 / 37 | 1 · 0 · 2 | 7,5 |
| **Kp = 3·Kf, Ki = Kf / tau (bộ giá kê)** | 20 / 17 · 21 / 13 · 35 / 27 | 0 · 0 · 0 | 10–11 |
| Kp = 6·Kf, Ki = Kf / tau | 21 / 19 · 16 / 9 · 21 / 12 | 0 · 1 · 0 | 18–19 |
| Kp = Kf, Ki = 0,5 · Kp / tau | 26 / 13 · 41 / 28 · 68 / 53 | 0 · 1 · 5 | 4,7 |

- **Vì sao chọn Kp = 3·Kf:** Kp tới 6·Kf vẫn ổn định trên mô phỏng, nên Kp = 3·Kf còn dư khoảng 2 lần. Mô phỏng không có rơ
  bánh răng và xung encoder không đều. Nếu trên xe bánh rít hoặc rung, hạ về Kp = 2·Kf (trái 1,19, phải 1,11).
- **Ks trái 220** (giữa 2 chiều): lấy theo chiều tới (178) thì vọt lố ít nhất khi nhẹ tải; lấy trung bình 2 chiều (256) thì
  tốt hơn khi nặng tải.
- **`motor_char` đề xuất cùng kiểu:** `CHAR_KP_PER_KF` 3, `CHAR_KI_PER_KF` 1 (Ki = Kf / tau).

#### Bộ đặt ngày 29/11/2026 (từ lần 2, đã thay)

| Bánh | Ks | Kf | Ka = Kf·tau | Kp = Kf | Ki = Kp / tau |
| :--- | :--- | :--- | :--- | :--- | :--- |
| Trái | 265 (TB 2 chiều) | 0,589 | 0,0336 | 0,589 | 10,3 |
| Phải | 89 | 0,557 | 0,0373 | 0,557 | 8,3 |

- Bộ cũ (động cơ 700 đếm / vòng): Ks 80 / 85, Kf 4,98 / 5,12, Ka 0,174 / 0,176, Kp 5, Ki 150.
- Kiểm bằng mô phỏng (không phải xe), bài 5 chạy với bộ mới. Mô hình bánh lấy đúng số đo trên (gồm cả chiều lùi bánh trái kẹt hơn):

  | Tải giả định | Sai số RMS trái / phải | Vọt lố | Ổn định |
  | :--- | :--- | :--- | :--- |
  | Như kê bánh | 22 / 16 mm/s | 9–26 % (bước đầu bánh trái 46 %) | Sau 70–190 ms |
  | tau ×2, Ks ×1,25 | 37 / 29 mm/s | Không đổi nhiều | Hết mức 350 ms vẫn còn sai 22–38 mm/s |
  | tau ×3, Ks ×1,5 | 62 / 53 mm/s | | Nhiều mức không vào ±40 mm/s |

  Nghĩa là bộ này chỉ đúng khi không tải. Trên sàn cần chạy bài 4–5 (`CHAR_RUN_FLOOR`): bài 5 chạy với bộ này rồi in đề xuất mới (Ks, Kf có tải; tau từ bài 4).

Lần 3 cho đề xuất trái Ks 227, Kf 0,593, tau 59 ms; phải Ks 90, Kf 0,553, tau 66 ms. Bánh phải khớp lần 2 trong vòng 1 %.
Bánh trái lệch Ks khoảng 40, do chỗ kẹt lúc đứng yên ở chiều lùi khác nhau giữa 2 lần. Hệ số trong `pid.c` giữ theo lần 2.

**Chưa xác minh được (tính tới 01/12/2026):**
- **Bộ PID sàn `Kp = 10·Kf`, `Ks_rev = 600` trên xe thật:** mới kiểm trong mô phỏng (`charsim` / `sim_yawf`), chưa chạy thử bài 4–5 trên sàn hay chạy mê cung thật với `TI12` 140 đếm/vòng (đã **xác minh** `ENCODER_CPR = 140` ở lần đo `09:59`, dù chưa rõ quay tay có đúng tròn 10 vòng hay không khi đếm ra `1307 / 1193`).
- **Nguyên nhân bánh phải khựng ở mức `1517–1951 PWM` lần `09:59`** và nguyên nhân bánh trái mất đếm ở lần 1.
- **Chỗ kẹt khi khởi động từ đứng yên (nhất là chiều lùi bánh trái 145–350 PWM):** cơ khí hay do động cơ.
- **tau và Ks trên sàn:** chỉ mới khớp từ 1 bước chưa ổn định của lần 4 (`±30 %`).

## Chạy thử `Gyro_Wall_Test` và `Curve_Test` trên xe (30/11/2026)

Sau khi nạp bộ hệ số sàn ở trên, các log lưu trong `tools/logs/` ghi nhận thêm các đợt đo trên sàn ngày 30/11/2026:
- `tools/logs/char_20261130_142451.txt` (`Gyro_Wall_Test`): đứng yên 10 s cho sai số offset dư `+0,0039 °/s`, nhiễu `0,063 °/s`; lọc bỏ 3 lần lùi chạm nghi bị vặn quá `ST_BAD_ROT_DEG` (2,5°), 15 lần sạch cho `YAW_SCALE ≈ 1,0016` (gợi ý thô trước khi lọc là `1,00330`).
- `tools/logs/char_20261130_143915.txt` (`Curve_Test` trước khi thêm FF quay `ROT_*`): sai số hướng cực đại trong cung `10,37–15,34°`, 1 lượt bên phải bị hủy; khi đặt `CURVE_TEST_SIDE_CHECK` kiểm ở sàn trống ghi nhận IR phản xạ R `217–232` (tới `266` lúc kiểm tra rẽ), L `110–128`.
- `tools/logs/char_20261130_150103.txt` (`Curve_Test` sau khi thêm `ROT_*`): đi hết 10/10 vòng vuông, sai số hướng cực đại trong cung giảm còn `3,66–5,54°`; gợi ý `YAW_SCALE` từ 2 lượt sạch bên phải là `1,00436` (giữ `1,0016` từ `Gyro_Wall_Test`). Trước khi thêm lọc chạm giả trong `Back_Update`, 4/10 lượt ghi nhận chạm giả với `pos_err = −20..−44 mm`. Ghi nhận IR sàn trống: L `107–139`, R `218–231`. Chi tiết tham số xem [../hardware-integration.md](../hardware-integration.md).
