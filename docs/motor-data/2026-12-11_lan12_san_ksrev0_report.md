# Lần 12: trên sàn, bài 4–5 (`CHAR_RUN_FLOOR`), `Ks_rev` trái = 0 — 11/12/2026

File gốc: [`2026-12-11_lan12_san_ksrev0.txt`](2026-12-11_lan12_san_ksrev0.txt). Báo cáo HTML (đồ thị, do `tools/motor_char_report.py` tạo): [`2026-12-11_lan12_san_ksrev0.html`](2026-12-11_lan12_san_ksrev0.html).

Log dán vào bị mất đầu khối bài 4 (dòng `#CH_BEGIN,4` và các `#CH_PARAM` đầu, từ `ENCODER_CPR` tới `MAX_ACCEL_MMS2`). File `.txt` giữ nguyên như nhận được. Để script tạo được HTML, tôi chèn lại phần đầu đó vào **một bản sao tạm**, chép từ khối bài 5 (các tham số này là hằng số firmware, giống hệt nhau giữa 2 bài). Số liệu `CH,...` không bị sửa.

Điều kiện: `Motor_Char_Sequence(CHAR_RUN_FLOOR)`, sàn trống, `PWM_MAX = 3000` (8,30 V danh định), `ENCODER_CPR = 140`. Hệ số trong `pid.c`: bộ Lần 8/10 (`Ks 350/270`, `Kf 0,509/0,505`, `Ka 0,292/0,223`, `Kp 5,09/5,05`, `Ki 6,21/8,02`), **`Ks_rev` trái 0** (Lần 8/10: 425). Không có hệ số đề xuất (`GAINS_SUGGESTED 0`), nên bài 5 chạy đúng bộ trong `pid.c`.

**Khác Lần 8/10 cần nhớ khi so:** `MAX_ACCEL_MMS2` nay là **3500** (nâng ngày 07/12), Lần 8/10 là 2000. Dốc vận tốc đặt ở bài 5 vì thế ngắn hơn, PWM đỉnh lúc tăng tốc cao hơn. Số liệu Lần 8 lấy từ [`2026-12-05_lan8_san_full-8v3.txt`](2026-12-05_lan8_san_full-8v3.txt), Lần 10 từ [`2026-12-05_lan10_san.txt`](2026-12-05_lan10_san.txt) (file Lần 10 không có bài 4).

## Tóm tắt

| | Kết luận |
|---|---|
| `Ks_rev` trái = 0 | **Giữ được.** Lùi −300 mm/s: trái và phải chạy như nhau (sai −12,9 / −14,3 mm/s, cùng hơi nhanh hơn đặt). Lần 10 với 425: trái chậm hơn phải (+9,7 / +4,4). Trái lùi nay cần −463 PWM thay vì −713. |
| Tải trên sàn | **Nhẹ hơn rõ** so với Lần 8/10: cùng duty xe chạy nhanh hơn ~20–25 %, trôi xa hơn khi phanh, PID cần ít PWM hơn 75–150. Chưa rõ nguyên nhân (mặt sàn khác? pin đầy hơn? bánh trơn hơn sau khi sửa cọ). |
| Hệ quả | Feedforward `Ks`/`Kf` hiện tại **dư** so với tải mới, nên cả 2 bánh chạy **nhanh hơn đặt ~17–22 mm/s** ở các mức tới (Lần 8/10: 0–14). |
| Bám vận tốc | RMS cả bài **19,6 / 21,9 mm/s** (Lần 8: 17,5 / 18,0; Lần 10: 18,8 / 20,7), tính cùng một cách. Kém đi 1–4 mm/s. Chưa bão hòa PWM (đỉnh 1974 / 1752). |
| Bài 4 hở vòng | 2 bánh cân nhau: quãng đường 157 / 156 và 321 / 319 mm, hướng xe chỉ đổi 1,6° (Lần 8: 5,2°). Không đo được `tau` (bước chưa ổn định sau 900 ms). |

## Bài 5: PID vận tốc trên sàn

Sai số = vận tốc đo − đặt, trung bình nửa sau mỗi mức (đếm encoder, không lấn sang mức sau). Dương = nhanh hơn đặt theo chiều dương; ở mức −300 thì **âm = lùi nhanh hơn**, dương = lùi hụt tốc. RMS bỏ 20 ms ở 2 đầu mỗi mức, cửa sổ 40 ms. PWM TB = duty trung bình nửa sau.

| Mức (mm/s) | Sai trái L12 / L10 / L8 | Sai phải L12 / L10 / L8 | PWM TB trái L12 / L10 | PWM TB phải L12 / L10 |
|---|---|---|---|---|
| 0 → 200 | **+22,4** / −0,2 / +11,1 | **+17,0** / +2,0 / +2,0 | 364 / 483 | 325 / 419 |
| 200 → 400 | **+18,5** / +7,2 / +3,4 | **+19,0** / +7,8 / +11,6 | 446 / 593 | 406 / 517 |
| 400 → 600 | **+22,1** / +10,8 / +10,8 | **+17,3** / +13,6 / +13,6 | 541 / 693 | 520 / 617 |
| 600 → 300 | +5,4 / +1,6 / +5,4 | +3,1 / +3,1 / +6,8 | 420 / 492 | 362 / 391 |
| 0 → −300 | **−12,9** / +9,7 / −1,6 | −14,3 / +4,4 / +4,4 | **−463** / −713 | −426 / −554 |

(Lượng tử: 1 đếm trong nửa mức 175 ms ≈ 3,7 mm/s. Các số `Vot_lo%` firmware in như 18,5 / 18,7 % là 2 đếm trong cửa sổ 40 ms, không nên đọc như số liên tục.)

### Chiều lùi bánh trái (mục đích của lần đo)

- Với `Ks_rev` 0, bánh trái lùi **không còn hụt tốc**: sai −12,9 mm/s, gần bằng bánh phải (−14,3). Cả 2 cùng hơi nhanh, cùng lý do như chiều tới (xem dưới), không phải do riêng bánh trái.
- Lần 10 (`Ks_rev` 425) trái lùi lại chậm hơn đặt +9,7 mm/s dù được bù thêm 75 PWM. Tức là 425 không giúp gì trên sàn, chỉ làm PI phải gánh.
- PWM trái lùi giảm từ −713 xuống −463, tức là trái và phải nay gần đối xứng (−463 / −426).
- Firmware in "t_od --" (không vào ngưỡng ổn định) cho trái ở mức lùi. Đây là do cửa sổ vận tốc 40 ms ở cuối mức lấn sang mức sau (đặt 0, bánh đang hãm), không phải bánh trái dao động: RMS trái lùi 24,7, thấp hơn bánh phải (31,7) và Lần 8 (29,3).
- **Kết luận: giữ `Ks_rev` trái = 0.**

Lưu ý: comment tôi viết trong [`pid.c`](../../Core/Src/pid.c) hôm nay ghi tiêu chí đặt lại 425 là "sai < −20 mm/s". **Dấu này sai**: theo cách firmware tính (`v_ss − v_t`), lùi hụt tốc là sai **dương** (> +20 mm/s). Chưa sửa (xem đề xuất).

### Sai số dương ở chiều tới: feedforward dư

PWM xe thực sự cần nay thấp hơn nhiều so với lúc chỉnh bộ Lần 8:

| | Lần 12 (bài 5 firmware khớp) | Lần 10 | Lần 8 |
|---|---|---|---|
| Trái | 277 + 0,4232·v | 357 + 0,5482·v | 300 + 0,5877·v |
| Phải | 214 + 0,4858·v | 278 + 0,5447·v | 259 + 0,5455·v |

Feedforward trong `pid.c` (`Ks + Kf·v`) so với PWM cần theo khớp Lần 12:

| v (mm/s) | 200 | 400 | 600 |
|---|---|---|---|
| Trái: FF 350 + 0,509·v / cần / dư | 452 / 362 / **+90** | 554 / 446 / **+108** | 655 / 531 / **+124** |
| Phải: FF 270 + 0,505·v / cần / dư | 371 / 311 / **+60** | 472 / 408 / **+64** | 573 / 505 / **+68** |

Với `Kp` ≈ 5, phần dư ~100 PWM được khâu P bù bằng sai số ~100 / 5 ≈ 20 mm/s. Khâu I (`Ki` 6–8) cần lâu hơn 350 ms mỗi mức mới kéo về 0. Con số này khớp đúng với +17…22 mm/s đo được.

Cẩn thận với đường khớp Lần 12: độ dốc 0,42–0,49 thấp hơn cả độ dốc không tải trên giá (0,50, Lần 11), điều khó xảy ra nếu là xác lập thật. Mỗi mức chỉ 350 ms và 4 điểm, nên hệ số dốc có sai số lớn. Phần đáng tin là **mức PWM tuyệt đối thấp hơn 75–150** ở cùng vận tốc, thấy ở cả bài 4 lẫn bài 5.

### Tăng tốc

- `MAX_ACCEL_MMS2` 3500 làm PWM đỉnh lúc lên dốc 1818–1974 (Lần 10 với 2000: 1396–1518). Còn xa 3000, không bão hòa.
- Gia tốc encoder đỉnh 4232 / 3736 mm/s² (script, nhiễu ±236), sát ngưỡng trượt ~4000 ghi trong `pid.h`. Tỉ số gia tốc encoder / gia tốc kế 0,84 (Lần 10: 0,90): encoder không thấy nhanh hơn gia tốc kế, nên không có dấu hiệu bánh quay trượt.
- Vọt lố mức 0 → 200 ~2 đếm (37 mm/s) ở cả 2 bánh, như Lần 8.

### Gyro

`gz` nhảy tới 33–36 °/s lúc hãm (mức 600 → 300 và 300 → 0), rồi đổi dấu. Lần 8/10 cũng vậy (đỉnh 29–40 °/s), không phải mới. Hướng xe cả bài 5 đổi ~5° (Lần 8: 5,6°; Lần 10: 6,5°). Bài 5 không giữ hướng (2 bánh chạy độc lập), nên con số này chỉ để so giữa các lần.

## Bài 4: Bước PWM trên sàn (hở vòng)

Cùng duty với Lần 8 (528 / 446 rồi 731 / 648, feedforward cho 350 và 750 mm/s theo hệ số cũ).

| | Lần 12 | Lần 8 |
|---|---|---|
| Bước 1: v sau 750 ms (trái / phải) | 289 / 286 mm/s | 230 / 234 |
| Bước 1: v cuối, quãng đường | 308 / 306 (chưa ổn định), 157 / 156 mm | 236 / 241 (ổn định, `tau` 274 ms), 142 / 143 |
| Bước 2: v sau 750 ms | 558 / 553 | 472 / 469 |
| Bước 2: v cuối, quãng đường | 597 / 599 (chưa ổn định), 321 / 319 mm | 499 / 508, 278 / 277 |
| Phanh từ bước 1 | 292 → 0 trong 328 ms, 52,5 mm (810 mm/s²) | 219 → 0 trong 182 ms, 21,7 mm (1105) |
| Phanh từ bước 2 | 620 → 0 trong 494 ms, 150 mm (1283 / 1247) | 510 → 0 trong 378 ms, 93 mm (1398 / 1314) |
| Bánh trái bắt đầu đếm | 48 ms | 4 ms |
| Hướng xe đổi | **1,6°** | 5,2° |

- Cùng duty, xe nhanh hơn 18–25 % và hãm chậm hơn (trôi xa hơn): **lực cản lăn trên sàn giảm**. Cùng chiều với bài 5.
- Vận tốc tăng gần như **thẳng** (~400 mm/s² ở bước 1, ~750 ở bước 2) suốt 900 ms, không ra dạng mũ. Vì thế firmware không đo được `tau`. Muốn có `tau` sàn mới phải cho bước dài hơn, nhưng sân 1 m không đủ chỗ (bước 2 đã đi 32 cm, tổng ~80 cm). Ka/Ki hiện tại vẫn theo `tau` Lần 8 (274 ms).
- Bước 1 bánh trái khởi động trễ 48 ms (phải 44 ms), 100 ms đầu chỉ ~20 mm/s. Lần 8: 4 / 26 ms. Có thể là ma sát tĩnh ở duty thấp hoặc khe hở bánh răng; ở bước 2 (duty cao) không còn (6 / 4 ms).
- 2 bánh cân nhau rất tốt với cặp duty feedforward (lệch 1–2 mm quãng đường, hướng đổi 1,6°).

## Đề xuất (chưa làm gì với code)

1. **Giữ `Ks_rev` trái = 0** (đã nằm trong `pid.c`, chưa commit). Sửa lại tiêu chí trong comment ở `pid.c`: lùi hụt tốc là sai **> +20** mm/s, không phải < −20.
2. **Xác định tải nhẹ hơn là thật hay do điều kiện đo**, trước khi đụng `Ks`/`Kf`. Cho tôi biết lần này đo trên mặt sàn nào và pin mấy vôn. Nếu đổi mặt sàn so với Lần 8/10 thì nên chạy `CHAR_RUN_FLOOR` thêm một lần **trên mặt sàn mê cung thật**.
3. Nếu lần đo lặp lại vẫn ra như Lần 12, hạ phần feedforward dư, ví dụ **`Ks` trái 350 → ~260, phải 270 → ~210, giữ `Kf`**. Đây là phần dư ~90 / 60 PWM ở 200–400 mm/s; giữ `Kf` vì độ dốc khớp Lần 12 chưa đáng tin. Rồi chạy lại bài 5: kỳ vọng sai số các mức tới về trong ±10 mm/s, RMS về ~18 mm/s như Lần 8. Nếu chạy mê cung trên mặt sàn nặng hơn thì giữ bộ cũ: dư feedforward chỉ làm sai ~20 mm/s, ít hại hơn thiếu.
4. Không cần đổi `MAX_ACCEL_MMS2`: PWM đỉnh còn xa bão hòa, chưa thấy trượt. Nhưng gia tốc đo đã sát 4000, đừng nâng thêm.

Số liệu trên chỉ từ bài đo motor trên sàn trống. Chưa kiểm khi chạy mê cung (`Straight_Test`, MODE 1/2).
