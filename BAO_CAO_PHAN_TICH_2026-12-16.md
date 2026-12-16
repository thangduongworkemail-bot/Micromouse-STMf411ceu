# Báo cáo phân tích tổng hợp: số liệu thực tế 12–16/12/2026 và hướng thực hiện

*Ngày lập: 16/12/2026 · Nhánh `feature/odometry` (HEAD `2e556e2`, cộng các thay đổi chưa commit ngày 16/12)*

---

## 0. Tóm tắt 1 phút

1. **Hiệu chuẩn tĩnh gần như xong.**
   - Đường kính bánh `29,15 mm` đúng tới **0,1–0,5 %** trên 4 nguồn độc lập: Wall_Scan vuông góc, Wall_Scan chéo, `ODO ty le` trên mê cung 16×16, và chạy đều ở 2 m/s.
   - `PostEdge` sai số còn **~1,4 mm** (trước sửa 7–12 mm).
   - `SideWallHold` đúng **28/28 ô** qua 4 lượt.
   - Ở 2 m/s, hướng giữ trong **±1,3°**.
2. **Vấn đề lớn nhất còn lại là trượt lốp ở MODE 2 tốc độ cao, không phải sai số hiệu chuẩn.**
   - Đề-pa 5000 mm/s² làm encoder đếm dư **+31..+37 mm**; phanh 4500 mm/s² làm đếm thiếu **−23..−37 mm**.
   - Hai mức trượt này vượt cổng sửa của PostEdge (±20 mm) và DiagPost (±14 mm).
   - **Phát lại log thật:** sau 2 cột đầu, DiagPost **mất khóa và không tự khóa lại**. Trên Lần 7 nó chỉ nhận **3/12 cột**, trong khi 8 cột bị bỏ liền nhau đều cho cùng một sai số +18..+33 mm.
3. **Cả 3 lỗi MODE 2 trên mê cung 16×16 (15/12) đều chạy bằng bộ thông số DiagPost CŨ** (`LOOK 53,6/65,1`, `DETECT 28`), vì bản sửa 16/12 chưa có lúc đó.
   - Phát lại log chéo thật với bộ cũ: mắt trái bị loại **100 %**, mắt phải được nhận nhưng mang sai lệch hệ thống ~**−9 mm**.
   - Hệ quả: xe tưởng mình đã đi xa hơn thực tế **5–9 mm**, nên vào cung **sớm** đúng chừng ấy. Cung `DD90` chỉ còn **7,8 mm** khe hở khi lệch ±5 mm.
   - → Đây là **nghi phạm số 1** của "vùng tử thần DD90", và bộ thông số mới **chưa được thử lại trên mê cung**.
4. **Ưu tiên tiếp theo, theo thứ tự:**
   - (a) chạy lại MODE 2 trên đúng mê cung 15/12 bằng bộ DiagPost mới;
   - (b) hạ `MP_RUN_RAMP/DECEL` về khoảng 3800/3800 (kiểm bằng sim trước) rồi đo lại Wall_Scan ở 2 m/s;
   - (c) thêm cơ chế "khóa lại" cho PostEdge/DiagPost khi nhiều số đo liên tiếp cùng cho một sai số;
   - (d) sửa mấy lỗi hiển thị của ODO;
   - (e) thêm trần vận tốc cho đoạn chéo. Lý do: trong sim, chuỗi "chéo dài → `DD90`" ở 2 m/s nằm sát biên; chỉ đổi nhẹ ramp là kết quả lật giữa qua và chạm.

---

## 1. Nguồn dữ liệu và trạng thái code được phân tích

| Nguồn | Nội dung | Dùng để |
|---|---|---|
| `docs/wall-scan/` Lần 5–11 (15–16/12) | 7 lượt quét, 300 / 2000 mm/s, vuông góc 8 ô và chéo 45°, CSV 2 ms | Hiệu chuẩn bánh, PostEdge, PostCenter, DiagPost, đo trượt |
| `docs/maze-logs/2026-12-15_16x16_mode2-mode1_odo.log` | 5 lượt trên mê cung thật 16×16 (MODE 2 Tầng 1 ×3, Tầng 2 ×1, MODE 1 ×1) | Lỗi MODE 2, độ chính xác ODO |
| `docs/mode2-curves-and-pathfinding.md` | Hình học và vận tốc 8 cung, chi phí Edge-Dijkstra | Khe hở cung, ảnh hưởng của ramp |
| Code hiện tại (`git diff` so với `2e556e2`) | Các thay đổi bên dưới | Đối chiếu khuyến nghị ↔ code |

**Thông số đã đổi trong code ngày 16/12 (chưa commit):**

| Thông số | Cũ | Mới | Căn cứ | Đã kiểm chứng thực tế? |
|---|---:|---:|---|---|
| `POST_EDGE_OFFSET_L/R_MM` | 18,7 / 26,4 | **11,5 / 16,5** | Lần 6 + 8 | **Có**, Lần 9 (sai số −1,48 / −1,31 mm) |
| Khóa PostCenter khi đang bám tường (`Wall_CenterOffset` → `pc_done_cell`) | — | **có** | Lần 8 | **Có**, Lần 9 (yaw ±0,15° trên 520 mm) |
| `DIAG_POST_LOOK_L/R_MM` | 53,6 / 65,1 | **83,4 / 73,9** | Lần 7 + hình học | Một phần: Lần 10 khớp hiệu L−R; **chưa chạy trong chuỗi chéo MODE 2** |
| `DIAG_POST_DETECT/RELEASE_MM` | 28 / 38 | **44 / 60** | Lần 7 | Lần 10 bắt **12/12** đỉnh; **chưa chạy trong MODE 2** |
| Wall_Scan 4 → 8 ô (buffer 72 KB) | — | có | — | Có (Lần 8–11 dùng bản 8 ô) |
| `MP_RUN_RAMP / DECEL_MMS2` | 5000 / 4500 | **chưa đổi** | Lần 7, 10, 11 khuyến nghị 3500–3800 / 3500 | — |

> ⚠ `Core/Inc/app_config.h` hiện đang ở **`APP_MAZE 0`** (bản test), và `main.c` đang gọi `Wall_Scan_4Cells_Test(2000.0f)`. Trước khi chạy mê cung phải đặt lại `APP_MAZE 1`. Commit `2e556e2` cũng **chưa push**.

---

## 2. Ưu điểm đã được số liệu thực tế xác nhận

| Hạng mục | Số liệu | Nguồn |
|---|---|---|
| Đường kính bánh 29,15 mm | 179,78 mm/ô (−0,12 %), 179,47 (−0,29 %); chéo 253,73 / 253,32 per 2 bước (−0,3 / −0,5 %); ODO học được tỉ lệ 0,9998–1,0004 trên mê cung | Lần 8, 9, 10; maze log |
| Không có sai số tỉ lệ ở tốc độ cao | Chạy đều 2 m/s từ k=4 đến k=5 trượt thêm chỉ +1,0 / −0,4 mm trên 180 mm | Lần 11 |
| PostEdge sau sửa offset | Trung bình −1,48 (L) / −1,31 (R) mm; cải thiện 5–9× | Lần 9 |
| Khóa PostCenter | Thẳng ±0,15° trên 520 mm hành lang mở; vào lại ô có tường lệch tâm 0,4 mm | Lần 9 |
| Giữ hướng ở 2 m/s (`MPROF_RUN`) | yaw −1,30..+1,04° trên 8 ô | Lần 11 |
| `SideWallHold` (cửa sổ 125..115 mm) | 7/7 ô × 4 lượt = **28/28**, kể cả vách đơn và ở 2 m/s (2–3 mẫu/cửa sổ) | Lần 8, 9, 11 |
| DiagPost bộ mới (300 mm/s) | Bắt 12/12 đỉnh; phát lại: 12/12 được nhận, RMS sai số 3,7 mm, chênh trung bình L/R chỉ 1 mm | Lần 10 + phát lại (§4.1) |
| MODE 1 trên 16×16 | Tới đích lệch **−0,6 / −3,8 mm**, sửa dọc PostEdge 9 lần, chỉ 1 số đo bị loại | Maze log lượt 4 |
| MODE 2 nửa đầu mê cung (`[0]..[20]`, ~4 m: S1345, SS90, SD45/DS45, SS180) | 4/4 lượt qua sạch | Maze log |
| Hạ tầng đo | Wall_Scan 8 ô, CSV 2 ms, báo cáo PNG; đủ để hiệu chuẩn trên sân thật trong vài lượt | — |

---

## 3. Nhược điểm, lỗi tiềm ẩn và vùng cải thiện

Xếp theo mức ảnh hưởng tới **khả năng hoàn thành MODE 2** (mục tiêu thi đấu).

### 3.1 [CAO] Lỗi MODE 2 vùng `DD90`: bộ DiagPost cũ là nghi phạm số 1

**Bằng chứng:**
- 3/3 lỗi MODE 2 (lượt 1, 3, 5) và sai số `dx −40,8 mm` ở lượt 2 đều nằm trong cùng chuỗi chéo `SD45L → D336 → DD90R → D351 → DD90L → D208 → DS45L`.
- Log mê cung ghi ngày **15/12 lúc 17:00**, khi `pid.h` (`2e556e2`) còn `DIAG_POST_LOOK 53,6/65,1` và `DETECT 28`.
- Phát lại `DiagPost_Update()` đúng logic firmware trên log chéo thật Lần 10 (300 mm/s, không trượt), §4.1:

| Bộ thông số | Đỉnh qua ngưỡng | Được nhận | Sai số mắt trái | Sai số mắt phải | Hệ quả |
|---|---:|---:|---|---|---|
| **Cũ** 53,6/65,1, 28/38 | 8/12 | **2/8** | −19..−29 mm → **bị loại hết** | −9 mm → **được nhận** | Gốc quãng đường bị kéo dần về −9 mm: xe vào cung **sớm ~5–9 mm** |
| **Mới** 83,4/73,9, 44/60 | 12/12 | **12/12** | TB +0,4 mm | TB −0,5 mm | Sai số tích lũy cuối chỉ −2,4 mm |

- `CURVE_DD90` có khe hở danh định 15,1 mm, nhưng chỉ còn **7,8 mm** khi xe lệch ±5 mm / ±2° (`mode2-curves-and-pathfinding.md`). Lệch dọc hệ thống 5–9 mm ăn gần hết khe này.

**Lưu ý trung thực:**
- Pha hành lang trong phép phát lại được khớp bằng chính bộ mới, nên giá trị tuyệt đối "−29 / −9" của bộ cũ phụ thuộc giả thiết hình học `83,4/73,9`.
- Phần **độc lập** với giả thiết là **hiệu L−R**: đo được +8,1 (Lần 10) / +12,4 (Lần 7) mm; bộ cũ cho −11,5 mm (sai dấu); bộ mới cho +9,5 mm.
- → Bộ cũ chắc chắn sai. Bộ mới hợp lý nhưng **chưa được kiểm trên mê cung**.

**Hướng xử lý:**
1. Chạy lại MODE 2 Tầng 1 và Tầng 2 ở 1,0 m/s trên **đúng mê cung 15/12** (map Flash `#285`) bằng code hiện tại.
2. Chỉ khi vẫn lỗi ở `DD90` mới xét các biện pháp trong báo cáo maze log: hạ `MP_RUN_VMAX_DD90` 560 → 450–480, hiệu chỉnh lại mắt phải, chạy `Diag_Zigzag_Test(4, 600, 1)`.
3. Để đọc được kết quả, cần in thêm số lần DiagPost sửa (xem §3.6).

### 3.2 [CAO] Trượt lốp `MPROF_RUN` và cổng sửa dọc không tự khóa lại

**Số liệu đo (Lần 7, 10, 11):**

| Pha | Lệnh | Gia tốc đo bằng encoder | Trượt tích lũy |
|---|---:|---:|---:|
| Đề-pa 0 → 2000 mm/s | 5000 mm/s² | **3425–4120** (không theo kịp lệnh) | **+31..+37,5 mm** (encoder đếm dư) |
| Chạy đều 2000 mm/s | — | — | ~0 |
| Phanh 2000 → 0 | 4500 mm/s² | **4751–4847**, đỉnh ~5500 (vượt lệnh) | **−23..−37 mm** |

**Phát lại DiagPost trên Lần 7 (2 m/s, bộ mới, cổng ±14 mm, cổng góc 4°):**
- Chỉ nhận **3/12** đỉnh: 2 đỉnh đầu (v < 1000) và đỉnh R#10 lúc đã phanh.
- **8 đỉnh liền nhau** (m=2..9) bị loại với sai số **+18, +22, +28, +29, +27, +33, +31, +22 mm**. Các số đo nhất quán, chỉ là lớn hơn cổng.

Lần 11 cho cùng hiện tượng với PostEdge: tại k=3, `err = +27,05 / +27,12 mm` > ±20 → bị từ chối.

**Ba nhận xét rút ra:**
1. **Lệnh 5000 không đạt được**: encoder chỉ đo 3425–4120. Hạ ramp về ~3800 gần như không mất thời gian thực, mà giảm trượt.
2. Phanh đo được **mạnh hơn lệnh**, nghĩa là bánh bị bó và encoder đếm thiếu. Profile √ hãm theo encoder nên **xe thật trôi quá điểm dừng / điểm vào cung**.
3. **Thiếu cơ chế tự khóa lại.** Odometry đã có nó (`ODO_GATE_INFLATE`: mỗi lần loại thì nhân đôi phương sai), nhưng PostEdge/DiagPost thì không. Một khi lệch quá cổng, cả đoạn thẳng còn lại chạy mù dù cảm biến vẫn đo tốt.

**Chi phí thời gian khi hạ ramp/decel** (mô hình hình thang trên 13 đoạn thẳng thật của `[RQ]` 15/12, ~5 m; đây là **cận trên** vì thực tế xe vốn không đạt 5000):

| `vmax` MODE 2 | 5000/4500 | 3800/3500 | 3500/3500 |
|---:|---:|---:|---:|
| 1,0 m/s (mặc định) | 4,944 s | **+0,059 s** | +0,068 s |
| 1,5 m/s | 4,000 s | +0,175 s | +0,200 s |
| 2,0 m/s | 3,760 s | +0,240 s | +0,274 s |

→ Ở 1,0 m/s gần như không mất gì. Ở 2,0 m/s mất ≤ 0,24 s cho một lượt, đổi lại sai số dọc vào cung giảm từ ~30 mm xuống mức cổng sửa được.

**Hướng xử lý:**
1. `MP_RUN_RAMP_MMS2` 5000 → **3800**, `MP_RUN_DECEL_MMS2` 4500 → **3500–3800**.
   - **Sim (§4.2):** 3800/3500 làm `chochi` chạm ở `DD90`, còn 3800/3800 thì qua. Nên chọn theo kết quả sim đủ 13 mê cung, và kết hợp với trần vận tốc cho đoạn chéo.
   - Lưu ý: `MP_RUN_EXIT_ACCEL_MMS2` và `MP_RUN_A_WHEEL_MMS2` (4500) quyết định bảng vận tốc cung. Đổi decel sẽ làm đổi `RunQueue_FinalizeSpeeds` và chi phí Dijkstra, vì cả hai đều đọc `decel_mms2` của hồ sơ.
   - Sau khi đổi, chạy lại Wall_Scan 8 ô và chéo ở 2000 mm/s. Mục tiêu: trượt ròng < ±10 mm.
2. **Khóa lại theo đồng thuận.**
   - Cách làm: nếu ≥ 2 số đo liên tiếp (hoặc 2 mắt cùng lúc) bị loại nhưng **cùng dấu và lệch nhau < 6 mm**, thì chấp nhận trung bình của chúng với cổng rộng hơn (~±40 mm, vẫn < nửa chu kỳ 63,6 mm của đường chéo).
   - Trên Lần 7, cách này đã khóa lại được ngay ở m=2/3 (+18 / +22).
   - Hoặc dùng cùng kiểu "inflate" như odometry.
3. (Tùy chọn, sau 1 và 2) Bù trượt tiến theo gia tốc lệnh: `Δs ≈ k·max(0, |a| − a0)·dt`, hệ số lấy từ các bảng trượt Lần 10/11. Chỉ làm nếu 1 và 2 chưa đủ.

### 3.3 [TRUNG BÌNH] Phương sai Kalman PostEdge `R_L = 30`, `R_R = 8` không khớp số liệu mới

Phần dư so với offset mới (11,5 / 16,5) trên các cạnh tường→mở, cả Lần 6, 8 và 9:

| Mắt | Phần dư (mm) | σ |
|---|---|---:|
| Trái | −0,41, +1,83, −2,62, +2,12, −4,26, −2,31 | **2,6 mm** (R ≈ 7) |
| Phải | +1,53, −4,76, −2,25, −1,85, −0,77, **+6,87** (yaw −1,38°) | 2,3 mm khi bỏ điểm nghiêng; **4,0 mm** khi tính cả |

- Mắt trái **không kém** mắt phải như giả định `R_L = 30` (do Lần 4 bị tường ngang kéo trễ).
- Mắt phải lại nhạy với góc lệch hơn dự kiến.
- Mẫu còn nhỏ (6 điểm mỗi bên), nên **chưa nên đổi ngay**. Đề xuất `R_L` 30 → ~12–15 sau khi có thêm 1–2 lượt có tường ngang.
- Hiện Kalman tin mắt phải gấp ~4 lần mắt trái, nên một lần đọc phải lệch do nghiêng (+6,9 mm) được nhận gần trọn.

### 3.4 [TRUNG BÌNH] Mốc LED CAL lệch và các ngưỡng tránh trụ chéo không đối xứng

- LED CAL trong Flash `#283`: trái 43,2 / phải 37,6 mm (tổng 80,8). Danh định giữa ô là 44 / 44 (tổng 88).
- Wall_Scan cho tổng `dL + dR` là 81 (Lần 6), 83–84 (Lần 8), 84–90 (Lần 9). Bảng IR bên **trôi ±4 mm theo lượt và vị trí sân**.
- Bám tâm vuông góc đã dùng mốc LED CAL nên tự bù. Nhưng `Diag_PillarAvoid` (`DIAG_PILLAR_TRIG_MM 13,5`) và `CQ_AVOID` dùng **ngưỡng tuyệt đối** → mắt phải "thấy" trụ gần hơn ~6 mm → xe bị đẩy lệch trái suốt chuỗi chéo.
- Đỉnh trụ chéo đo được ở 300 mm/s là 17–24 (L) / 17–38 (R) mm. Ngưỡng 13,5 mm chỉ chạm khi xe đã lệch thật.

**Hướng xử lý:**
- Dời ngưỡng tránh trụ theo mốc LED CAL từng mắt: `trig = 13,5 + (wall_ctr − 44)`.
- Hoặc chạy MODE 3 mới để chụp lại mốc rồi so sánh.
- Chạy `Diag_Zigzag_Test` ghi `dL/dR` để xem có bị dạt hệ thống không.

### 3.5 [TRUNG BÌNH] Xung kéo về phía tường vừa hết (~15 ms) ở `Wall_CenterOffset`

- Lần 9: tại 4 điểm kết thúc tường, yaw có xung −1,58 / +1,64 / +0,5 / −0,8°. Nguyên nhân: khi `d` tăng 44 → 68 mm, khóa tường vẫn giữ nên bộ bám tâm hiểu là xe lệch xa tường.
- Ở 300 mm/s xung tắt sau ~25 mm. Ở 2 m/s cùng 15 ms tương ứng ~30 mm quãng, và xung này rơi đúng chỗ PostEdge đo cạnh.
- **Hướng xử lý:** nhả khóa bên đó khi `d` tăng > 2,5 mm/chu kỳ trong 2 chu kỳ liên tiếp (đề xuất của báo cáo Lần 9). Kiểm bằng Wall_Scan 2000 mm/s: so yaw tại các cạnh k=1, k=3.

### 3.6 [THẤP, chẩn đoán] Các lỗi nhỏ ở odometry và dòng in

1. **`ODO LOI o(0,0) Bac`** khi lỗi giữa hàng đợi MODE 2: `Maze_GetPose()` chỉ cập nhật khi xong cả `run_queue`, nên `lech dx/dy` vô nghĩa. Cách sửa: in thêm `rq_idx` và ô của phần tử hàng đợi đang chạy, hoặc chỉ in `x y th`.
2. **Số lần DiagPost sửa không được in.** `odo_fix_n[ODO_FIX_DIAG]` có đếm, nhưng dòng `ODO sig …` chỉ in `doc / truoc / sau / ngang / bo`. Vì thế không biết trong chuỗi chéo DiagPost có hoạt động hay không, mà đây lại chính là thứ cần nhìn ở §3.1. Cách sửa: thêm `cheo %lu`.
3. Các bộ đếm `sua doc / bo` **cộng dồn từ lúc bật nguồn**, không phải từng lượt (log: 2 → 4 → 6 → 8 → 17 → 28 → 29). Khi đọc log phải lấy hiệu. Có thể reset mỗi lượt hoặc in thêm số delta.
4. Còn tồn từ phân tích trước:
   - 3 bộ ước lượng vị trí song song (odometry, PostEdge/SideWallHold, `rob_x/y`);
   - không reset Odo sau `MRES_RECOVER`;
   - R của odometry (30 cho cả hai mắt) khác PostEdge (`R_R` 8).

### 3.7 [THẤP] Bài đo Wall_Scan trên hành lang chéo chạy ở chế độ vuông góc

- Lần 7 và 10: `straight_diag_mode = 0` nên `Wall_CenterOffset` / `Wall_Avoid` vuông góc bẻ lái theo vách 45°, làm yaw lên tới −13,7° (Lần 10).
- Phần đo vị trí cột vẫn dùng được, nhưng **không kiểm được khâu lái chéo thật** (`Diag_PillarAvoid`, `lat_deg`) và cổng góc 4° của DiagPost.
- **Hướng xử lý:** thêm tham số chọn chế độ chéo cho Wall_Scan, hoặc dùng `Diag_Zigzag_Test` với ghi log tương tự.

### 3.8 [THÔNG TIN] Những điểm đã ổn, không cần làm thêm

- `WHEEL_DIAMETER`: dừng hiệu chỉnh. Mọi nguồn đều trong ±0,5 %.
- `SideWallHold` ở 2 m/s chỉ có 2–3 mẫu/cửa sổ, nhưng MODE 2 dùng bản đồ chỉ-đọc nên không dùng tới. MODE 1/3 chạy ≤ 800 mm/s.
- Khóa PostCenter mới chỉ chạy khi `use_phase_gate = 1`, tức trên đoạn thẳng có lưới ô, nên trong cung không bị ảnh hưởng. Mặt trái nhỏ: một cột đơn nằm đúng ở biên của ô đang có tường **bên kia** sẽ không được PostCenter dùng. Ảnh hưởng không đáng kể vì tường bên kia đã bám tâm.

---

## 4. Mô phỏng và phát lại

### 4.1 Phát lại `DiagPost_Update()` trên log thật

Script: `C:\Users\ADMIN\AppData\Local\Temp\claude\s\767030992154\scratchpad\diag_replay.py`. Nó dùng đúng logic `in_peak / release / look + tan·(d−15,2) / cổng / gain 0,5` của firmware, trên cột `dL_mm / dR_mm` của log.

| Log | Bộ | Đỉnh bắt được | Nhận (cổng 14 mm + góc 4°) | Ghi chú |
|---|---|---:|---:|---|
| Lần 10, 300 mm/s | Cũ | 8 | 2 | Trái bị loại 6/6 (−19..−29), phải −9 được nhận |
| Lần 10, 300 mm/s | **Mới** | 12 | **11** | Sai số thô RMS 3,7 mm; 1 đỉnh bị loại vì yaw −5,8° |
| Lần 7, 2000 mm/s | Cũ | 8 | 3 | — |
| Lần 7, 2000 mm/s | **Mới** | 12 | **3** | Mất khóa từ m=2 tới m=9 do trượt +18..+33 mm (§3.2) |

### 4.2 Mô phỏng `hsmsim`, 13 mê cung (MODE 3 → MODE 2 + về, bánh thật 29,15 mm)

Cấu hình mô phỏng:
- `SIDEBEAM 18.5`, `ROT 0.3`, `YAWF 650`, bánh thật trong sim `WHEELD_L/R = 29.15`.
- MODE 2 trong sim chọn tầng **2,0 m/s**.
- Sim **không mô phỏng trượt dọc** của lốp.

| Biến thể | Hoàn thành | Lỗi | Ghi chú |
|---|---:|---:|---|
| **A** code hiện tại | **13/13** | 0 | Cơ sở |
| **B** như A nhưng DiagPost cũ (53,6/65,1, 28/38) | 13/13 | 0 | Hành vi **gần như giống hệt A** |
| **C** ramp/decel 3800/3500 | 13/13 | **1** | `chochi`: chạm trong cung `DD90L` ở (1696, 759) |
| **D** chỉ ramp 3800 (decel 4500) | — | **1** | `chochi`: chạm khi **đang chạy chéo** `D1099` ở (1693, 714) (chỉ chạy `chochi`) |
| **E** ramp/decel 3800/3800 | — | 0 | `chochi` qua (chỉ chạy `chochi`) |

Đọc kết quả:

1. **Sim không phân biệt được DiagPost cũ và mới** (A ≈ B), vì mô hình tia IR với trụ chéo của sim không giống xe thật (bộ cũ là sai rõ ràng trên log thật, §4.1). → Không thể dùng sim để kiểm bản sửa DiagPost. **Bắt buộc phải thử trên mê cung thật** (bước 1 ở §5).
2. **Chuỗi "chéo dài → `DD90`" ở 2,0 m/s đang nằm sát biên ngay trong sim.**
   - Trên `chochi` (`... SD45R, D1099, DD90L, D208, DS45L ...`), chỉ cần đổi nhẹ ramp/decel là kết quả lật giữa qua và chạm: A qua, C chạm trong cung, D chạm trên đường chéo, E qua.
   - Điểm chạm luôn ở cùng chỗ: cuối đoạn chéo 1099 mm, ngay trước `DD90L`.
   - Đây cũng là kiểu lỗi đã gặp trên xe thật (§3.1).
   - Code **không có giới hạn vận tốc riêng cho đoạn chéo**: đoạn chéo chạy tới `vmax` của tầng, trong khi khe tới trụ chỉ ~15 mm.
   - → Bổ sung một hướng: **trần vận tốc cho đoạn chéo** (ví dụ `MP_RUN_VMAX_DIAG` ~1200–1500 mm/s), áp vào `RunQueue_FinalizeSpeeds` và chi phí Dijkstra.
3. **Hạ ramp/decel không phải thay đổi "miễn phí" trong sim.** Phải chạy lại đủ 13 mê cung với bộ cuối cùng chọn. 3800/3800 qua được `chochi`, nhưng chưa chạy đủ 13 mê cung.
4. **Sim cần hiệu chuẩn lại theo số đo thực tế mới.**
   - Với code hiện tại, odometry trong sim học tỉ lệ **0,970–0,995** (RMS 13,9 mm, tệ hơn encoder thô 5,6 mm). Trên xe thật nó học **0,9998–1,0004**.
   - Nguyên nhân khả dĩ: mô hình tia và cạnh cột của sim được chỉnh theo offset cũ 18,7/26,4. Offset mới 11,5/16,5 khớp xe thật nhưng lệch sim, nên các lần sửa dọc trong sim bị lệch.
   - → Muốn tin sim cho phần dọc thì phải chỉnh mô hình cạnh cột của sim theo Wall_Scan Lần 8–9.

---

## 5. Hướng thực hiện đề xuất (theo thứ tự)

| Bước | Việc | Đổi code? | Cách kiểm | Tiêu chí đạt |
|---:|---|---|---|---|
| 0 | Đặt lại `APP_MAZE 1`, commit + push các thay đổi 16/12 (offset PostEdge, khóa PostCenter, DiagPost, Wall_Scan 8 ô) | Cấu hình | Build 0 warning | — |
| 1 | **Chạy lại MODE 2 Tầng 1 + Tầng 2 ở 1,0 m/s, mỗi tầng 3 lượt, trên mê cung 15/12** | Không | Log UART `[RQ]` + `ODO` | Qua chuỗi `DD90` [21..27] ≥ 5/6 lượt |
| 2 | In thêm `cheo N` (DiagPost) vào dòng `ODO sig`, sửa `ODO LOI` in `rq_idx` + ô thật | Nhỏ (`robot_hsm.c`) | Build + sim | Nên làm **trước bước 1** để log bước 1 có ích |
| 3 | `MP_RUN_RAMP/DECEL` 5000/4500 → 3800/3800 (hoặc 3800/3500 nếu qua sim). Nên làm **cùng hoặc sau bước 8** vì sim cho thấy chuỗi chéo nhạy với thay đổi này | 2 define (`pid.h`) | Sim 13 mê cung, rồi Wall_Scan 8 ô + chéo @ 2000 mm/s | Trượt ròng < ±10 mm; PostEdge/DiagPost nhận ≥ 80 % cạnh |
| 4 | Khóa lại theo đồng thuận cho PostEdge + DiagPost (§3.2) | Vừa (`pid.c`) | Phát lại log Lần 7/11 bằng script + sim | Lần 7 nhận ≥ 9/12 đỉnh |
| 5 | Nhả khóa `Wall_CenterOffset` theo độ dốc `d` (§3.5) | Nhỏ | Wall_Scan 2000 mm/s | Xung yaw ở cạnh tường < 0,5° |
| 6 | Ngưỡng tránh trụ chéo theo LED CAL (§3.4); chụp lại LED CAL bằng MODE 3 | Nhỏ | `Diag_Zigzag_Test(4, 600, 1)` | `dL_min ≈ dR_min` ±3 mm |
| 7 | Thu thêm 1–2 lượt Wall_Scan có tường ngang rồi chỉnh `POST_EDGE_R_L/R` (§3.3) | 2 define | Phát lại + Wall_Scan | σ phần dư mỗi mắt ổn định |
| 8 | Trần vận tốc cho đoạn chéo (`MP_RUN_VMAX_DIAG`, đề xuất 1200–1500 mm/s), áp cả trong `RunQueue_FinalizeSpeeds` lẫn chi phí Dijkstra (§4.2) | Vừa (`pid.h`, `solving_maze.c`) | Sim 13 mê cung ở 2,0 m/s, `chochi` qua với mọi biến thể ramp | 13/13, 0 lỗi |
| 9 | Chỉnh mô hình cạnh cột của sim theo Wall_Scan Lần 8–9 để odometry trong sim học tỉ lệ ≈ 1,000 như xe thật | Chỉ sim | `odo_summ.py` | Tỉ lệ 0,995–1,005 |
| 10 | Chỉ sau các bước trên: thử tầng tốc độ 1,5 → 2,0 m/s; nếu `DD90` vẫn yếu, hạ `MP_RUN_VMAX_DD90` | — | Mê cung thật | — |

**Vì sao làm theo thứ tự này:**
- Bước 1 rẻ nhất (không đổi code) và trả lời trực tiếp câu hỏi "bộ DiagPost mới đã chữa được `DD90` chưa".
- Bước 3–4 chỉ có tác dụng rõ ở tầng ≥ 1,5 m/s. Ở 1,0 m/s mặc định, trượt chỉ ~5–10 mm, vẫn nằm trong cổng.

---

## 6. Phụ lục: tệp phân tích

- `C:\Users\ADMIN\AppData\Local\Temp\claude\s\767030992154\scratchpad\diag_replay.py`: phát lại DiagPost trên log Wall_Scan chéo.
- `C:\Users\ADMIN\AppData\Local\Temp\claude\s\767030992154\scratchpad\ramp_cost.py`: thời gian mất khi hạ ramp/decel trên các đoạn `[RQ]` thật.
- Sim: `C:\Users\ADMIN\AppData\Local\Temp\claude\s\478616416679\scratchpad\hsmsim\` (thư mục Temp, có thể mất). Kết quả nằm ở `out_rA`, `out_rB`, `out_rC`.
