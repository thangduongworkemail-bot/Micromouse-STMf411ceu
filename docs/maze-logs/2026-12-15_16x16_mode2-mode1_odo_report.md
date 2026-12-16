# Báo cáo Phân tích Log Chạy Mê Cung `16×16` — `MODE 2` & `MODE 1` + `ODO` (15/12/2026)

- **Log gốc:** [2026-12-15_16x16_mode2-mode1_odo.log](2026-12-15_16x16_mode2-mode1_odo.log) (`74` dòng, `5` lượt chạy liên tiếp trên bản đồ `16×16` đã lưu `#283` → `#285`, đích `(7,7)` hướng Đông).
- **Cấu hình firmware:** `WHEEL_DIAMETER_L/R = 29,15 mm`, `MODE 2` tốc độ `1,0 m/s` (cả Tầng 1 `Edge-Graph Dijkstra` và Tầng 2 `Path_CompileDiagonal`), `LED CAL` từ Flash `#283`: `trai 43,2 mm (IR 956), phai 37,6 mm (IR 1765)`.

---

## 1. Tổng hợp 5 lượt chạy & Truy vết Tọa độ 2D

| Lượt | Chế độ | Kết quả | Tọa độ `ODO` lúc dừng / lỗi | Truy vết chính xác trên chuỗi `[RQ]` |
|---:|---|---|---|---|
| **1** | MODE 2 Tầng 1 (`Edge-Graph`, `1,0 m/s`, `rq=31`) | **LỖI `flt=0x40`** (`ST_CURVE_ARC` quá giờ 4 s) | `x = 1118,9`, `y = 2062,0`, `th = -106,1°` | **Kẹt bánh giữa `[27] DS45L`** (`(1146,2188) → (1079,2027)`, `-135° → -90°`), lệch `~40 mm` → mắc trụ cuối chuỗi chéo |
| **2** | MODE 2 Tầng 1 (`Edge-Graph`, `1,0 m/s`, `rq=31`) | **THÀNH CÔNG CẢ ĐI & VỀ** | Đích `(7,7)`: `dx = -40,8`, `dy = +19,7`, `th = -0,4°`<br>Về `(0,0)`: `dx = -11,4`, `dy = +0,5`, `th = 87,2°` | Chạy trọn 31 đoạn đi + 31 đoạn về (`Edge-Graph Dijkstra` cả lượt về!), nhưng thoát chuỗi chéo bị trôi `dx = -40,8 mm` khiến `Odo_LatFix` từ chối `+296` mẫu (đi) và `+411` mẫu (về) |
| **3** | MODE 2 Tầng 1 (`Edge-Graph`, `1,0 m/s`, `rq=31`) | **LỖI `flt=0x40`** (`ST_STRAIGHT_CRUISE` quá giờ) | `x = 1298,2`, `y = 2279,9`, `th = -94,9°` | **Kẹt bánh ngay đầu `[26] D208`** (ngay sau **`[25] DD90L`** ở `(1293,2335)`, hướng đúng `-135°` nhưng bị bẻ lệch `+40°` sang `-94,9°`) |
| **4** | MODE 1 (`dò lại map #283`) | **THÀNH CÔNG 100 %**, lưu `#284, #285 -> OK` | Đích `(7,7)`: **`dx = -0,6`, `dy = -3,8`, `th = +0,5°`**<br>Về `(0,0)`: `dx = -8,8`, `dy = +35,7`, `th = 87,1°` | Cực chính xác: `PostEdge` sửa dọc `+9` lần trên đường đi, kéo sai số thô (`+27,7 / -20,0`) về `-0,6 / -3,8 mm`; `bo` chỉ tăng **`+1`** trên cả đi & về |
| **5** | MODE 2 Tầng 2 (`Path_CompileDiagonal`, `1,0 m/s`, `rq=31`) | **LỖI `flt=0x80`** (`ST_CURVE_ARC` lệch > 30°) | `x = 1383,9`, `y = 2018,5`, `th = +164,1°` | **Va chạm / văng trong `[25] DD90R`** (`(1405,2088) → (1293,2088)`, `-135° → +135°`), `y` hụt `-70 mm` so với đường mẫu |

---

## 2. Xác nhận hiệu chuẩn từ số liệu `ODO`

- **`WHEEL_DIAMETER = 29,15 mm` cực chuẩn trên mê cung thật 16×16:**
  - Lượt 1: `ty le 0,9999 (D ~29,15 mm)`
  - Lượt 2 (đi): `ty le 0,9998 (D ~29,14 mm)` · Lượt 2 (về): `ty le 0,9999 (D ~29,15 mm)`
  - Lượt 4 (`MODE 1` tới đích `(7,7)`): `ty le 1,0004 (D ~29,16 mm)` — **sai số `< 0,04 %`**.
- **Nửa đầu mê cung (`[0]..[20]`, dài ~4 m gồm `S985`, `S1345`, `SS90`, `SD45/DS45`, `SS90R+SS90R`, `SS180R`) vượt sạch `4/4` lượt MODE 2.**

---

## 3. Phân tích Nguyên nhân Gốc rễ: "Vùng tử thần" Chuỗi chéo có `DD90` liên tiếp (`[21]..[27]`)

**100 % cả 3 lỗi MODE 2 (Lượt 1, 3, 5) VÀ sai số `dx = -40,8 mm` ở Lượt 2 đều nằm trong cùng một vùng góc Đông-Bắc `(x = 1100..1400, y = 2000..2350)`:**
- **Tầng 1 (`Edge-Graph`):** `SD45L → D336 → DD90R → D351 → DD90L → D208 → DS45L` (~`1,3 m` chạy chéo liên tục không có tường dọc).
- **Tầng 2 (`Path_CompileDiagonal`):** `SD45L → D336 → DD90R → D97 → DD90L → D97 → DD90R → D124 → DS135L` (3 cua `DD90` nối tiếp + `DS135L`).

### 4 yếu tố cộng dồn
1. **`DD90` có biên độ hình học chặt nhất trong 8 cung:** $R_{\min} = 43,0\text{ mm}$, bánh trong tụt xuống `48 mm/s`, khe hở khi lệch `±5 mm / ±2°` chỉ còn **`7,8 mm`**. Trước khi vào `SD45L`, xe vừa qua đoạn thẳng dài nhất map (`S1345`) + `SS90R, SS90R` nối liền + `S265` (không có `FrontFix` cho `SD45L`).
2. **Thiếu khóa dọc trong chuỗi chéo & hiện tượng `bo` (rejected fixes trong [odometry.c](../../Core/Src/odometry.c#L175)):**
   - Toàn bộ 31 đoạn MODE 2 dài ~6 m chỉ có `2` lần `sua doc` + `1` lần `truoc`.
   - Khi thoát chuỗi chéo sang đoạn thẳng `S625`, tọa độ xe đã lệch `~40 mm > ODO_LAT_GATE_MM`, khiến `Odo_LatFixISR` từ chối liên tục `+296` mẫu (chiều đi) và `+411` mẫu (chiều về), trong khi `MODE 1` chỉ bỏ đúng `+1` mẫu.
3. **Mốc `LED CAL` bên phải lệch `-6,4 mm` (`trai 43,2 mm, phai 37,6 mm`, tổng `80,8 mm`):**
   - `Diag_PillarAvoid` và `CQ_AVOID` đọc trực tiếp `IR_R_MM()`, nên thấy trụ bên phải gần hơn thực tế `~6 mm` và có xu hướng đẩy xe dạt dần sang trái suốt chuỗi chéo `1,3 m`.
4. **Lỗi hiển thị phụ của dòng `ODO LOI`:**
   - Do `rob_x, rob_y, rob_h` chỉ cập nhật khi hoàn tất toàn bộ `ACT_RUN_QUEUE`, lúc lỗi giữa chừng dòng `ODO LOI` in cố định `o(0,0) Bac` khiến `lech dx/dy` bị tính so với `(0,0)` thay vì ô đang chạy `run_queue[g_robot.rq_idx]`.

---

## 4. Hướng khắc phục ưu tiên
1. Hiệu chuẩn lại mắt phải `ir_side_r[]` trong [adc.c](../../Core/Src/adc.c) (hiện `IR 1765` ở giữa ô `44 mm` đang đổi ra `37,6 mm`) để cân bằng `Diag_PillarAvoid` / `CQ_AVOID` 2 bên trên đường chéo.
2. Kiểm tra lý do `DiagPost_Update()` chưa khóa dọc được trong chuỗi chéo dài `1,3 m`, và thử hạ khóa `MP_RUN_VMAX_DD90` từ `560 → 450–480 mm/s` để tăng biên bám bánh trong cho `DD90`.
3. Chạy bài test cô lập `Diag_Zigzag_Test(4, 600, 1)` (`with_dd90 = 1`) để đo trực tiếp sai số qua `DD90R / DD90L`, đồng thời sửa `ODO LOI` in đúng `rq_idx` và ô hiện tại của `run_queue[]`.
