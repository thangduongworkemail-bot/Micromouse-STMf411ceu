# Báo Cáo Hoàn Thiện: Cua Cong $C^2$ (7+1 Cung) & Chạy Chéo $45^\circ$ Cho MODE 2

> [!NOTE]
> - **Phạm vi thay đổi trong repo:** `Core/Inc/pid.h`, `Core/Src/pid.c`, `Core/Inc/solving_maze.h`, `Core/Src/solving_maze.c`, `Core/Inc/robot_hsm.h`, `Core/Src/robot_hsm.c` và 3 file công cụ hình học trong `tools/`.
> - **Không chạm** `Core/Inc/app_config.h` (giữ nguyên `APP_MAZE = 0` trên nhánh hiện tại) và `Core/Src/main.c`.
> - **Trạng thái kiểm thử:** Đã kiểm chứng đầy đủ bằng mô phỏng hình học 2D, biên dịch STM32 (`APP_MAZE = 0` và `1`), và mô phỏng vật lý 2 ms trên 13 mê cung chuẩn (`hsmsim`). **Chưa chạy trên xe thật. Chưa commit.**

---

## 1. Tóm Tắt Triển Khai 4 Giai Đoạn

### Giai đoạn 1 — Bộ sinh quỹ đạo $C^2$ tổng quát & Chạy thẳng chéo (`pid.h`, `pid.c`)
- **Bảng 7 (+1 cung rộng) `CurveSpec_t`:** Định nghĩa `CurveType_t` (`CURVE_SS90`, `CURVE_SS180`, `CURVE_SD45`, `CURVE_DS45`, `CURVE_SD135`, `CURVE_DS135`, `CURVE_DD90`, `CURVE_SS90_WIDE`) và hàm độ cong thống nhất `Curve_EvalC2()` (`Sin² – Const Arc – Cos²`, khi $L_c = 0$ quy về thuần $\sin^2$):
  - Cung `45°` và `90°` (`SS90`, `SD45`, `DS45`, `DD90`, `SS90_WIDE`): thuần $\sin^2$ ($L_c = 0$), jerk bằng 0 ở 2 đầu cung; riêng `CURVE_SS90_WIDE` và `CURVE_SS90` tái sử dụng trực tiếp bảng `cv_vprof_wide` (`1000 → 700 → 1000 mm/s`) và `cv_vprof` (`676 → 538 → 676 mm/s`) có sẵn (**0 B RAM tăng thêm**).
  - Cung `135°` và `180°` (`SD135`, `DS135`, `SS180`): dạng hình thang mượt $C^2$ (`L_t` ngắn + cung tròn hằng `L_c`) giữ mũi xe không thọc sâu vào tường trước.
- **Chạy thẳng chéo (`straight_diag_mode == 1`):**
  - Tắt hoàn toàn `Wall_CenterOffset()`, `Wall_FrameUpdate()` và dừng khẩn tường trước.
  - Tích hợp phản hồi lệch ngang odometry (`straight_diag_lat_mm`, hội tụ bất biến theo tốc độ `DIAG_LAT_RATE_INV_S = 4,5 1/s`) giúp triệt tiêu hiện tượng lệch hướng do bất đối xứng động cơ trái/phải khi tăng tốc gắt sau `SD45/SD135`, kết hợp `Diag_PillarAvoid()` tránh trụ góc và `DiagPost_Update()` đồng bộ vị trí dọc mỗi `127,28 mm`.
- **Nối gốc liên tục & bù pha `PostEdge_Update`:** `Motion_LoadQueueStraight()`, `Motion_LoadQueueArc()`, `Motion_QueueResetISR()` truyền liên tục gốc quãng đường (`q_next_origin_mm - q_next_ds_corr`), bù lệch ngang đầu cung (`y0` từ vách lưng ngoài với cung vào vuông góc, `straight_diag_lat_mm` với cung vào chéo), và căn pha tâm ô `straight_pe_off_mm` để `PostEdge_Update()` hoạt động chính xác sau mọi loại cung cua.
- **Bài test độc lập trên sàn gỗ:** Thêm `Curve7_Single_Test()` và `Diag_Zigzag_Test()` trong [pid.c](../Core/Src/pid.c) (chạy được ở cả `APP_MAZE = 0` và `1`, nối mượt không phanh giữa các đoạn nhờ cờ `q_chain_done`, in chẩn đoán `res`/`step` qua `UART_Print()`).

### Giai đoạn 2 — Quy hoạch đường chéo & Hàng đợi `run_queue[]` (`solving_maze.h`, `solving_maze.c`)
- **Trình biên dịch trượt cửa sổ `Path_CompileDiagonal()` (`MAZE_EDGE_DIJKSTRA = 0`):** Chuyển trực tiếp đường đi 4 hướng sang tổ hợp 7+1 cung & đoạn thẳng chéo, gộp `pre_mm / post_mm` vào `RunSeg_t run_queue[128]`.
- **Edge-Graph Dijkstra `Edge_Dijkstra_Plan()` (`MAZE_EDGE_DIJKSTRA = 1`, mặc định):**
  - Không gian trạng thái `16 × 16 × 4 × 3 = 3072` trạng thái cạnh có hướng (`EMODE_ORTHO`, `EMODE_DIAG_L`, `EMODE_DIAG_R`), đóng gói đường truy vết 12+4 bit trong `ed_back[3072]` (~24,5 KB SRAM tĩnh, chỉ chạy 1 lần lúc đứng yên trong `Maze_StartSpeedRun()`).
  - Bảng chi phí thời gian vật lý `Ed_BuildCostTable()` (đơn vị `0,5 ms`) mở rộng trực tiếp cả 15 động tác (`ORTHO`, `DIAG`, `SS90`, `SS90_WIDE`, `SS180`, `SD45`, `DS45`, `SD135`, `DS135`, `DD90`), tự động chọn tuyến chéo ngắn nhất về thời gian vật lý.
- **Backward Speed Pass `RunQueue_FinalizeSpeeds()`:** Duyệt ngược hàng đợi `run_queue[]` để tính chính xác vận tốc cuối đoạn `v_end_mms` và giới hạn hãm về đúng tốc độ vào cua kế tiếp (hoặc `0` ở ô đích).

### Giai đoạn 3 — Tích hợp HSM không trễ (`robot_hsm.h`, `robot_hsm.c`)
- Thêm `CMD_REQ_RUN_QUEUE`, trường `curve_type` / `is_diag` trong `MotionGoal_t`, trạng thái `rq_active` / `rq_idx` / `rq_len` trong `RobotContext_t`.
- Hàm `Arbiter_DispatchQueueSeg()` nạp ngay phần tử kế tiếp `run_queue[++idx]` **ngay trong ngắt TIM9 2 ms** khi `ST_STRAIGHT_CRUISE` hoặc `ST_CURVE_ARC` phát `EVT_PHASE_DONE` — triệt tiêu hoàn toàn độ trễ luồng chính và lỗi `CHAIN_REFUSED`.
- Giữ nguyên bất biến **single-writer** của `g_robot.state` (chỉ ghi trong `HSM_Transition()`), tự động xả `rq_active` khi phanh/tạm dừng/lỗi, giữ ngưỡng hủy lệch hướng chặt trong cung (`30°` cho 45°/90°, `40°` cho 135°/180°), và giữ nguyên lượt về 4 hướng `MPROF_SEARCH` an toàn tuyệt đối.

---

## 2. Kiểm Chứng Hình Học 2D (Bước 1)

Chạy [curve_geom_design.py](../tools/curve_geom_design.py) trên thân xe thật `100 × 80 mm` (`x_rear = -30 mm`, `x_front = +70 mm`, `TRACK_WIDTH = 76 mm`) và cột mê cung `12 × 12 mm`: **7/7 cung ĐẠT**, sai số khớp trung điểm biên ô RK4 `< 0,001 mm`, mọi khoảng hở danh định `>= 14,5 mm` và khoảng hở nhiễu (`±5 mm`, `±2°`) đều dương.

| Cung | Góc | $R_{\min}$ (mm) | $L_t$ (mm) | $L_c$ (mm) | $L_{\text{arc}}$ (mm) | `pre_mm` | `post_mm` | Khe danh định | Khe nhiễu (`±5 mm, ±2°`) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `CURVE_SS90` | 90° | 49,0 | 77,00 | 0,00 | 154,00 | 0,00 | 0,00 | **22,58 mm** | **20,77 mm** |
| `CURVE_SS180` | 180° | 89,8 | 23,92 | 258,35 | 306,19 | 0,00 | 0,00 | **14,53 mm** | **11,35 mm** |
| `CURVE_SD45` | 45° | 116,5 | 91,50 | 0,00 | 183,00 | 85,39 | 32,67 | **15,02 mm** | **2,55 mm** |
| `CURVE_DS45` | 45° | 116,5 | 91,50 | 0,00 | 183,00 | 32,67 | 85,39 | **15,02 mm** | **7,71 mm** |
| `CURVE_SD135` | 135° | 59,8 | 61,50 | 79,50 | 202,50 | 1,31 | 75,86 | **15,15 mm** | **5,00 mm** |
| `CURVE_DS135` | 135° | 59,8 | 61,50 | 79,50 | 202,50 | 75,86 | 1,31 | **15,15 mm** | **7,90 mm** |
| `CURVE_DD90` | 90° | 43,0 | 67,50 | 0,00 | 135,00 | 48,38 | 48,38 | **15,09 mm** | **7,81 mm** |
| `CURVE_SS90_WIDE` | 90° | 70,0 | 110,00 | 0,00 | 220,00 | 141,43 | 141,43 | **27,50 mm** | **25,00 mm** |

![Quỹ đạo hình học 2D và vùng quét thân xe 100x80 mm cho bộ 7 cung cua C2](../tools/curve_geom_7curves.png)

---

## 3. Kiểm Chứng Biên Dịch STM32 & Bộ Nhớ (STM32F411CEUx)

Biên dịch bằng `arm-none-eabi-gcc 13.3.1` (`-Wall -Wextra -Wno-unused-parameter`): **0 lỗi, 0 cảnh báo** trên cả `APP_MAZE = 0`, `APP_MAZE = 1` (ngoài cây bằng bản sao `app_config.h` trong `scratch/`), và cả 3 cấu hình macro (`MAZE_EDGE_DIJKSTRA = 1`, `MAZE_EDGE_DIJKSTRA = 0`, `MAZE_DIAG_SPEEDRUN = 0`).

| Cấu hình | `text` (B) | `data` (B) | `bss` (B) | Tổng SRAM tĩnh | RAM trống (trên 128 KB) | Cảnh báo / Lỗi |
|---|---:|---:|---:|---:|---:|---|
| `APP_MAZE = 0` *(trước tách `hw_tests`, 09/12)* | 129 484 | 976 | 90 480 | 91 456 B (69,8%) | 39 616 B (38,7 KB) | 0 / 0 |
| `APP_MAZE = 1` *(trước tách `hw_tests`, 09/12)* | 139 564 | 1 076 | 95 792 | 96 868 B (73,9%) | 34 204 B (33,4 KB) | 0 / 0 |
| `Maze_Run` (`APP_MAZE=1, APP_TESTS=0, APP_MAZE_LOG=0`, **11/12 `63c237b`**) | — | — | **47 052** | ~48 KB (37%) | **~81 KB** | 0 / 0 |
| `Maze_Run` (`APP_MAZE=1, APP_TESTS=0, APP_MAZE_LOG=1`, **11/12 `63c237b`**) | — | — | **50 332** | ~51 KB (39%) | **~78 KB** | 0 / 0 |
| `Debug` (`APP_MAZE=0, APP_TESTS=1`, **11/12 `63c237b`**) | 126 304 | 972 | **14 808** | 15 780 B *(chưa tính `hwt_buf` nếu tắt test)* | — | 0 / 0 |

---

## 4. Kết Quả Mô Phỏng Vật Lý 2 ms Trên 13 Mê Cung Chuẩn (`hsmsim`)

### 4.1. So sánh A/B thời gian chạy nhanh MODE 2 (`MODE 3 → MODE 2`)
Cả 3 biến thể đều đạt **13 / 13 mê cung hoàn thành 2/2 lượt** với **0 chu kỳ chạm tường** (`THANG = QUAY = HOLD = CUA = 0`) và **0 lỗi (`ERR = 0`)**:

| Mê cung | Base90 (chỉ 90°) | `Path_CompileDiagonal` | `Edge_Dijkstra_Plan` | Mức rút ngắn (`EdgeDijk` vs `Base90`) | Chạm tường / Lỗi |
|---|---:|---:|---:|---:|---|
| `50` | 13,382 s | 11,496 s (-14,1%) | **9,582 s** | **-28,4%** (-3,800 s) | 0 / 0 |
| `86` *(hành lang vuông thuần)* | 4,104 s | 4,236 s (+3,2%) | **4,236 s** | +3,2% (+0,132 s) | 0 / 0 |
| `Portugal-2024-Final` | 11,488 s | 10,420 s (-9,3%) | **9,822 s** | **-14,5%** (-1,666 s) | 0 / 0 |
| `alljapan-007-1986-pre` | 18,496 s | 14,264 s (-22,9%) | **14,238 s** | **-23,0%** (-4,258 s) | 0 / 0 |
| `alljapan-013-1992-exp-fin` | 11,070 s | 11,126 s (+0,5%) | **11,126 s** | +0,5% (+0,056 s) | 0 / 0 |
| `alljapan-017-1996-exp-fin` | 13,560 s | 11,782 s (-13,1%) | **11,782 s** | **-13,1%** (-1,778 s) | 0 / 0 |
| `alljapan-029-2008-exp-pre` | 11,836 s | 10,148 s (-14,3%) | **10,188 s** | **-13,9%** (-1,648 s) | 0 / 0 |
| `alljapan-033-2012-exp-pre` | 13,036 s | 12,002 s (-7,9%) | **11,066 s** | **-15,1%** (-1,970 s) | 0 / 0 |
| `apec2011` | 22,178 s | 19,748 s (-11,0%) | **19,150 s** | **-13,7%** (-3,028 s) | 0 / 0 |
| `at135` | 4,586 s | 4,438 s (-3,2%) | **4,416 s** | **-3,7%** (-0,170 s) | 0 / 0 |
| `c00d1p` | 7,150 s | 7,522 s (+5,2%) | **6,582 s** | **-7,9%** (-0,568 s) | 0 / 0 |
| `chochi` | 15,922 s | 12,546 s (-21,2%) | **10,632 s** | **-33,2%** (-5,290 s) | 0 / 0 |
| `eastjapan-014-1996` | 9,416 s | 9,812 s (+4,2%) | **8,864 s** | **-5,9%** (-0,552 s) | 0 / 0 |
| **Tổng 13 mê cung** | **156,224 s** | **139,540 s (-10,7%)** | **131,684 s** | **-15,7% (-24,540 s)** | **13/13 ĐẠT (0 / 0)** |

### 4.2. Kiểm thử hồi quy an toàn (`Edge_Dijkstra_Plan`)
- **Chuỗi liên hoàn `MODE 3 → MODE 1 → MODE 2` (`312`):** Đạt **3/3** (`86`: `4,224 s`, `50`: `9,576 s`, `apec2011`: `19,146 s`, đều `0` va chạm, `0` lỗi).
- **Chèn sự cố an toàn (7/7 ĐẠT):**
  - `lift`: Tạm dừng tức thì, đặt lại xe đúng ô và hoàn thành cả 2 lượt (`0` va chạm).
  - `curve_off`: Rơi sạch về cua quay tại chỗ (`CURVE 0`, `PIV90 28`, `0` lỗi).
  - `backpush`: Che đúng `FAULT_CRASHED` khi áp tường sau, vẫn dừng `ST_PAUSE_SAVE` trong `2 ms` khi nhấc xe.
  - `motor_off`: `CCR != 0` khi tắt motor = `0`, báo timeout an toàn.
  - `encslip2`: Bắt đúng bánh mất tải khi đang tăng/duy trì tốc, không báo nhầm khi phanh `4500 mm/s²`, tiếp tục hoàn thành lượt (`0` va chạm).
  - `fwall2`: Gặp tường giả bất ngờ giữa đường MODE 2 lập tức báo `ERR_MOTION_ABORT` (`err=4`) và in `#TRACE` thay vì lặp vô tận.
  - `yawkick2`: Bị xoay cưỡng bức `50°` giữa cung ở `54,898 s` → hủy ngay trong `4 ms` (`54,902 s`, `err=4`, `flt=80`, `CUA = 0` va chạm kéo dài).

---

## 5. Lộ Trình Test Khuyến Nghị Trên Xe Thật (Sân Gỗ)

1. **Bước 1 — Test đơn từng cung (`APP_MAZE = 0`):** Gọi `Curve7_Single_Test(type, dir, 0.5f)` rồi `0.75f` cho từng cung `CURVE_SD45`, `CURVE_DS45`, `CURVE_DD90`, `CURVE_SD135`, `CURVE_DS135`, `CURVE_SS180`; kiểm tra log UART (`USART1 / HC-05`): `ok=1`, `|err_exit| < 1,5°`, `elat_max < 5 mm`, `|slip|` nhỏ, không trượt lốp.
2. **Bước 2 — Test hành lang zíc-zắc thật:** Gọi `Diag_Zigzag_Test(4, 500.0f, 0)` (chạy không tường trước để xác nhận quỹ đạo, sau đó lắp tường thật), tăng dần `800 → 1200 mm/s` và bật `with_dd90 = 1`; kiểm tra khe trụ góc 5/5 lượt sạch (`ok=1`, `res=0`, `pe_fixes > 0`).
3. **Bước 3 — Bật MODE 2 trên mê cung thật (`APP_MAZE = 1`):** Bắt đầu với `MAZE_RUN_SPEED_MMS` thấp (`800 → 1200 → 1600 → 2000 mm/s`) và `Curve_SetSpeedScale(0.7f → 1.0f)` để khớp độ bám sàn gỗ thực tế.
