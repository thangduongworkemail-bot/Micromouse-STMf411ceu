# Báo cáo lịch sử commit — Firmware Micromouse STM32F411

| Mục | Giá trị |
|---|---|
| Kho mã | `github.com/thangduongworkemail-bot/Micromouse-STMf411ceu` |
| Nhánh báo cáo | `feature/odometry` (đã push), đầu nhánh `0953519` |
| Số commit trên nhánh | 26 (từ `5703ff4` đến `0953519`) |
| Khoảng thời gian | **08/10/2026 00:27 → 14/12/2026 00:47** |
| Múi giờ | Giờ commit theo máy tác giả, **UTC+7** |
| Ngày lập báo cáo | 14/12/2026 |
| Nguồn số liệu | `git log`, `git show --stat`, ghi chú commit, changelog `docs/README.md` §1 |

> Ghi chú: 14 commit không có ghi chú chi tiết (chỉ có tiêu đề ngắn). Với các commit đó, nội dung dưới đây được tổng hợp từ danh sách file thay đổi, diff các header chính và changelog có ngày trong `docs/README.md`, và được đánh dấu *(tổng hợp)*.

---

## 1. Tóm tắt

Dự án đi qua 7 giai đoạn trong khoảng 10 tuần:

1. **08–09/10:** dựng project CubeMX, USB CDC, PID vận tốc, gyro MPU6500.
2. **14–24/10:** giải mê cung flood fill, chọn mode bằng mắt IR, lưu bản đồ vào Flash.
3. **11/11–01/12:** cua cong nối tiếp, động cơ mới, máy trạng thái phân cấp (HSM), phiên bản 2.1 / 2.2.
4. **03–08/12:** mở full áp 8,3 V, PostEdge, Dijkstra 3D, PID riêng cho MODE 2. Merge vào `main` (PR #1).
5. **10–11/12:** bộ cua C² và chạy chéo 45° cho MODE 2; tách bài test, giảm RAM bản thi đấu từ 126,7 KB xuống 47 KB.
6. **12–13/12:** cảm biến theo mm, đường kính bánh 28,30 mm, IR lấy nhiều mẫu, FrontFix, giao diện mắt IR phải, MODE 2 quay về bằng Dijkstra.
7. **13–14/12:** odometry hệ mê cung chạy song song, in vị trí qua UART.

Kích thước bản thi đấu (`APP_MAZE=1, APP_TESTS=0`) ở commit cuối: Flash ~190,6 KB / 384 KB, RAM ~51 KB / 128 KB.

---

## 2. Các mốc chính

| Thời gian (UTC+7) | Commit | Mốc |
|---|---|---|
| 08/10/2026 00:27 | `5703ff4` | Tạo kho GitHub |
| 08/10/2026 01:04 | `ad6861b` | Mã nguồn đầu tiên (project CubeMX STM32F411) |
| 09/10/2026 01:57 | `cbc3493` | Xe chạy được: PID vận tốc + đi thẳng / quay theo gyro |
| 14/10/2026 22:45 | `e811747` | Giải mê cung flood fill đầu tiên, vẽ bản đồ trên PC |
| 18/10/2026 21:42 | `a8d2500` | Chọn mode bằng che mắt IR, lưu bản đồ Flash sector 7 |
| 01/12/2026 15:24 | `f375fc0` | **Phiên bản 2.1:** HSM, động cơ mới, đo đặc tính động cơ |
| 01/12/2026 18:43 | `7cd1675` | **Phiên bản 2.2:** LED mới, ghi vết cờ HSM |
| 03/12/2026 23:06 | `26423c7` | **Merge PR #1 vào `main`** (gồm tới `637afb0`); `origin/main` vẫn ở đây |
| 07/12/2026 22:01 | `43c5fb7` | Mở full áp pin 8,3 V, PID sàn mới |
| 10/12/2026 23:11 | `73b20f1` | MODE 2 có bộ cua C² + chạy chéo 45° + Edge-Graph Dijkstra |
| 11/12/2026 01:40 | `63c237b` | Tách bài test, RAM bản thi đấu còn 47 KB |
| 13/12/2026 19:58 | `0d0264e` | Đầu nhánh `refactor/ram-and-hw-tests` (gốc của nhánh odometry) |
| 14/12/2026 00:47 | `0953519` | **Odometry hệ mê cung**, nhánh `feature/odometry`, push 14/12/2026 |

---

## 3. Các nhánh

| Nhánh | Đầu nhánh | Thời gian đầu nhánh | Quan hệ với `feature/odometry` |
|---|---|---|---|
| `feature/odometry` (local + origin) | `0953519` | 14/12 00:47 | Nhánh hiện tại |
| `refactor/ram-and-hw-tests` (local + origin) | `0d0264e` | 13/12 19:58 | Gốc trực tiếp (kém 1 commit) |
| `refactor/thay-doi-he-so-PID` (local) | `73b20f1` | 10/12 23:11 | Nằm trên dòng chính |
| `origin/refactor/thay-doi-he-so-PID` | `43c5fb7` | 07/12 22:01 | Nằm trên dòng chính |
| `refactor/maze_soliving` (local + origin) | `fd2b546` | 08/12 22:59 | Nằm trên dòng chính |
| `origin/nhap` | `528f468` | 04/12 23:03 | Nằm trên dòng chính |
| `main` (local) | `37dbf0a` | 07/12 22:18 | Tách ra từ `637afb0` (merge `testflastspeed`) |
| `origin/main` | `26423c7` | 03/12 23:06 | Tách ra từ `637afb0` (merge PR #1 `TEST_PID`) |
| `origin/TEST_PID` | `8cd0311` | 03/12 22:59 | Tách ra từ `637afb0` |
| `origin/version2.2` | `76b18ba` | 04/12 09:36 | Tách ra từ `993ac19` (bảng IR→mm, nạp bản đồ 16×16 có sẵn) |
| `origin/testflastspeed` | `993ac19` | 01/12 19:01 | Nằm trên dòng chính |
| `origin/test` | `f375fc0` | 01/12 15:24 | Nằm trên dòng chính |
| `origin/new_motor` | `fe32f2d` | 29/11 18:46 | Tách ra từ `e811747` (thử PID động cơ mới) |
| `origin/maze_soliving` | `a8d2500` | 18/10 21:42 | Nằm trên dòng chính |
| `origin/MAZE_SOLVING_ALGORITHM` | `69c2352` | 10/10 18:50 | Tách ra từ `ad6861b` (upload file) |
| `TEST_EXTERNAL` (local + origin) | `dd6d432` | 08/10 01:51 | Nằm trên dòng chính |

Lưu ý: `main` trên GitHub mới chỉ có đến 03/12/2026. Toàn bộ công việc từ 04/12 trở đi chỉ nằm trên các nhánh `refactor/*` và `feature/odometry`.

---

## 4. Dòng thời gian đầy đủ

Số dòng tính cả file tài liệu, log đo và mã nhà cung cấp (commit 3, 4).

| # | Thời gian (UTC+7) | Commit | Tiêu đề | File | + / − dòng |
|---|---|---|---|---|---|
| 1 | 08/10/2026 00:27 | `5703ff4` | Initial commit | 3 | +78 |
| 2 | 08/10/2026 00:29 | `48ad6a8` | Update .gitignore | 1 | +5 |
| 3 | 08/10/2026 01:04 | `ad6861b` | Khởi tạo mã nguồn Micromouse STM32F411 | 106 | +154 472 |
| 4 | 08/10/2026 01:51 | `dd6d432` | TEST I2C ENCODER ADC DMA QUA USB | 31 | +12 962 / −28 |
| 5 | 09/10/2026 01:57 | `cbc3493` | PID vận tốc, vòng ngoài đi thẳng / quay, test PID hướng qua Bluetooth | 17 | +10 149 / −344 |
| 6 | 14/10/2026 22:45 | `e811747` | Giải mê cung flood fill, căn tường trước, cân giữa ô, vẽ bản đồ trên PC | 24 | +3 820 / −834 |
| 7 | 18/10/2026 21:42 | `a8d2500` | Mode Manager + lưu bản đồ Flash sector 7 | 18 | +1 788 / −257 |
| 8 | 24/10/2026 12:13 | `51acefa` | test cua cong | 20 | +2 898 / −95 |
| 9 | 11/11/2026 22:57 | `259463f` | cap nhat tl code | 21 | +3 433 / −2 125 |
| 10 | 01/12/2026 15:24 | `f375fc0` | version final 2.1 | 43 | +19 406 / −2 444 |
| 11 | 01/12/2026 18:43 | `7cd1675` | version 2.2: LED cal, retuned IR LUT, HSM trace | 15 | +627 / −85 |
| 12 | 01/12/2026 19:01 | `993ac19` | testflastspeed: cung rộng 220 mm cho chạy nhanh | 7 | +179 / −38 |
| 13 | 03/12/2026 19:02 | `938c1bc` | backup trước khi tối ưu encoder / cua | 15 | +3 437 / −105 |
| 14 | 03/12/2026 22:59 | `637afb0` | post-edge encoder calibration, Curve90, Maze_FullExplore_Loop_Test | 5 | +2 041 / −900 |
| 15 | 04/12/2026 16:58 | `cddc656` | MODE 2 đổi cơ chế, trọng số bước đi, Dijkstra 3D | 5 | +543 / −28 |
| 16 | 04/12/2026 23:03 | `528f468` | update pid.h, gọn code | 4 | +60 / −29 |
| 17 | 07/12/2026 22:01 | `43c5fb7` | tune PID (8,3 V full PWM), Max_Accel_Brake_Test, hiệu chuẩn yaw | 34 | +18 086 / −335 |
| 18 | 08/12/2026 22:59 | `fd2b546` | sửa lỗi MODE 2, chỉnh cơ chế MODE 1 | 8 | +268 / −124 |
| 19 | 10/12/2026 23:11 | `73b20f1` | wip: lưu tạm code (cua C², chạy chéo, Edge-Graph Dijkstra) | 19 | +3 212 / −133 |
| 20 | 11/12/2026 01:40 | `63c237b` | refactor: tách bài test ra hw_tests, vùng đệm RAM dùng chung | 17 | +6 050 / −5 083 |
| 21 | 12/12/2026 20:45 | `7d6e0cd` | MODE 3 đồng bộ MODE 1, điểm đọc 130 mm, mốc IR trước theo mm | 33 | +7 438 / −492 |
| 22 | 12/12/2026 22:29 | `b207ef2` | đường kính bánh 28,30 mm, PostEdge sườn xuống 50 % | 3 | +38 / −31 |
| 23 | 13/12/2026 17:20 | `ab13624` | IR lấy nhiều mẫu, FrontFix MODE 2, điểm đọc 115 mm | 37 | +9 757 / −501 |
| 24 | 13/12/2026 19:32 | `0939802` | nút ảo mắt IR phải, MODE 2 chọn thuật toán + tốc độ | 6 | +333 / −99 |
| 25 | 13/12/2026 19:58 | `0d0264e` | MODE 2 lượt quay về bằng Edge-Graph Dijkstra | 1 | +209 / −71 |
| 26 | 14/12/2026 00:47 | `0953519` | odometry hệ mê cung chạy song song + in UART | 10 | +772 / −45 |

---

## 5. Chi tiết từng commit

### Giai đoạn 1 — Khởi tạo và phần cứng nền (08–09/10/2026)

#### #1 `5703ff4` — 08/10/2026 00:27 — Initial commit
- Tạo kho GitHub (README, LICENSE, .gitignore mặc định).

#### #2 `48ad6a8` — 08/10/2026 00:29 — Update .gitignore
- Bổ sung luật bỏ qua file build.

#### #3 `ad6861b` — 08/10/2026 01:04 — Khởi tạo mã nguồn *(tổng hợp)*
- Project STM32CubeIDE / CubeMX cho STM32F411CEU6: `version1.ioc`, `main.c`, `stm32f4xx_it.c`, `stm32f4xx_hal_msp.c`, startup, linker `STM32F411CEUX_FLASH.ld` / `RAM.ld`.
- Thư viện HAL F4 và CMSIS (phần lớn trong 154 472 dòng).

#### #4 `dd6d432` — 08/10/2026 01:51 — Test I2C, encoder, ADC DMA qua USB *(tổng hợp)*
- Bật USB Device CDC (`USB_DEVICE/App`, `USB_DEVICE/Target`, middleware ST USB).
- Thử đọc I2C, encoder, ADC DMA và in qua USB. Đầu nhánh `TEST_EXTERNAL`.

#### #5 `cbc3493` — 09/10/2026 01:57 — PID vận tốc, vòng ngoài đi thẳng / quay
- **Tách module:** `pid.c/h` (động cơ, encoder, PID), `mpu6500.c/h` (IMU qua DMA I2C1), `adc.c/h` (IR + DMA). `main.c` chỉ còn khởi tạo và ngắt TIM9 2 ms.
- **Động cơ:** DRV8833 kiểu IN/IN, đẩy / phanh cả 2 chiều. Khóa an toàn `motor_hw_ok`.
- **PID vận tốc:** feedforward `Ks + Kf·v + Ka·dv/dt`, chống bão hòa tích phân, ramp `MAX_ACCEL_MMS2`. Đường kính hiệu dụng trái 29,24 / phải 29,03 mm.
- **MPU6500:** sửa `dt` yaw (sai ×2,5), lọc DLPF, bỏ ngưỡng chết, nhận biết đứng yên + bám offset gyro, `YAW_SIGN = −1`.
- **Vòng ngoài:** `Move_Straight`, `Turn_Angle` theo biên dạng √(2as), PID giữ hướng theo gyro.
- **UART HC-05** 9600 baud. Các bài test `Rectangle_Test`, `Straight_Test`, `Straight_IMU_Test`, `Heading_PID_Test`, `MPU6500_Test`.
- **Đo trên xe:** ngắt TIM9 xử lý tối đa 38 µs (1,9 % CPU); in UART không làm trễ vòng điều khiển.
- Tạo `CLAUDE.md`.

### Giai đoạn 2 — Giải mê cung và quản lý chế độ (14/10–24/10/2026)

#### #6 `e811747` — 14/10/2026 22:45 — Flood fill, căn tường, vẽ bản đồ
- `solving_maze.c/h`: flood fill, gộp ô thẳng, vừa chạy vừa đọc tường, máy trạng thái DECIDE / STRAIGHT / TURN, khám phá nhiều vòng rồi chạy nhanh. Dò map 300 mm/s, chạy nhanh 350 mm/s.
- `maze/maze_viewer.py`: chương trình PC vẽ bản đồ qua HC-05 (COM8, 9600).
- `pid.c`: đi thẳng không chặn, căn tường trước + đặt lại hướng MPU, cân giữa ô theo tường bên, tránh tường bên, `Gyro_Spin_Calibrate`.
- `mpu6500.c`: phát hiện nhấc / đặt xe.
- `adc.c`: lọc IR (trung vị 3 + thông thấp), bảng quy đổi IRFL→IRFR.
- `Simulator/mms-c`: thuật toán cho trình mô phỏng mms. `docs/`: tài liệu `.docx`.

#### #7 `a8d2500` — 18/10/2026 21:42 — Mode Manager + Flash
- `mode_manager.c/h`: máy trạng thái không chặn, còi PB8, **che mắt IR trái N lần = MODE N** (1 dò tiếp, 2 chạy nhanh + quay về, 3 dò mới), kiểm tra an toàn trước khi chạy.
- Nhấc xe → tạm dừng; đặt lại, đứng im 5 s → chạy tiếp.
- `flash_storage.c/h`: bản đồ lưu sector 7 (append log + CRC32); linker giới hạn Flash 384 KB.
- `solving_maze` hoàn toàn không chặn: PAUSED / ALIGN / CHECKPOINT, quay về.

#### #8 `51acefa` — 24/10/2026 12:13 — Test cua cong *(tổng hợp)*
- `pid.c` +363 dòng: thử nghiệm cua cong 90°. Cập nhật `mpu6500.c/h`.
- **Tạo bộ tài liệu `docs/` lần đầu:** `README`, `architecture`, `business-flows`, `data-flow`, `function-reference`, `hardware-integration`, `sequence-diagrams`, `storage-flash`.

### Giai đoạn 3 — Cua nối tiếp, động cơ mới, HSM, phiên bản 2.x (11/11–01/12/2026)

#### #9 `259463f` — 11/11/2026 22:57 — Cập nhật code và tài liệu *(tổng hợp; changelog: thay đổi tới 26/10)*
- Cua cong 90° nối tiếp khi giải mê cung (không dừng), điểm hãm đoạn thẳng, vận tốc đổi dọc cung (vào / ra ~335, giữa ~243 mm/s), dò map 500 mm/s.
- `Turn_Left` / `Turn_Right` 90° chuyển sang cua cong.
- Báo lỗi qua UART lúc bật nguồn / chọn mode / chờ chạy; sửa lỗi kẹt "bị nhấc" sau hiệu chỉnh gyro hỏng.
- **Module `collision.c/h`** phát hiện va chạm (thay `Crash_Update`).
- Viết lại `docs/`, thêm `docs/maze-run.md`.

#### #10 `f375fc0` — 01/12/2026 15:24 — Phiên bản 2.1 *(tổng hợp; changelog 29–30/11)*
- **Động cơ mới 6 V:** `ENCODER_CPR` 70, `PWM_MAX` 2168 với pin 8,3 V, đo vận tốc cửa sổ 20 ms.
- **Đo đặc tính động cơ:** `motor_char.c/h`, `tools/motor_char_report.py`, log `docs/motor-data/` (Lần 1–4), `docs/motor-characterization.md`.
- **HSM** (`robot_hsm.c/h`, mới): một biến trạng thái 16 bit `Super | Group | Leaf`, chỉ `HSM_Transition()` trong ngắt ghi; 4 thanh ghi cờ 32 bit. `mode_manager.c` thu gọn (−780 dòng).
- **`app_config.h`** (mới): công tắc `APP_MAZE`, `APP_OLD_TESTS`.
- PID sàn (Lần 4), `MAX_SPEED_MMS` 600 → 2000, ramp tách chung / lái, feedforward quay.
- **`Back_Align`** lùi ép tường sau, `MAZE_BACK_ALIGN_ON_UTURN = 1`.
- Mắt bên chéo 20°, `Wall_Avoid` né tường tức thời.
- Bài test `Straight_Test`, `Curve_Test`, `Back_Align_Test`, `Gyro_Wall_Test`.

#### #11 `7cd1675` — 01/12/2026 18:43 — Phiên bản 2.2 *(tổng hợp; changelog 01/12)*
- LED mới cả 4 mắt; mắt bên quy ra mm (`IR_L_MM` / `IR_R_MM`, 19 điểm 10–100 mm); bảng FL→FR mới.
- Lưu mốc LED (LED cal) vào Flash.
- **Ghi vết cờ HSM:** `Trace_Log` trong ngắt (128 bản ghi), `Trace_Dump` khi lỗi; `maze_viewer.py` lưu lại.
- Tắt căn tường trước (`MAZE_ALIGN_ON_FRONT_WALL = 0`); tốc độ dò 800 / chạy nhanh 2000 / quay về 800 mm/s.
- Sửa rung và treo trong `ST_STRAIGHT_BRAKE`.

#### #12 `993ac19` — 01/12/2026 19:01 — Cung rộng 220 mm *(tổng hợp)*
- Thêm cung cua rộng 220 mm cho lượt chạy nhanh (`pid.c`, `solving_maze.c`). Đầu nhánh `testflastspeed`; nhánh `version2.2` tách ra từ đây.

### Giai đoạn 4 — 8,3 V, PostEdge, Dijkstra 3D, PID MODE 2 (03–08/12/2026)

#### #13 `938c1bc` — 03/12/2026 19:02 — Bản lưu trước khi tối ưu encoder / cua *(tổng hợp)*
- CubeMX: ADC lấy mẫu 112 → 144 chu kỳ, bật ngắt TIM4.
- Mắt trước: mỗi mắt một bảng IR→mm riêng (1,0–14,0 cm, 27 điểm), bỏ bảng quy đổi IRFL→IRFR.
- `AGENT_HANDOVER.md`; log đo 400 / 800 / 2000 mm/s.

#### #14 `637afb0` — 03/12/2026 22:59 — PostEdge, Curve90, Maze_FullExplore_Loop_Test *(tổng hợp)*
- Hiệu chỉnh quãng đường theo cạnh cột (PostEdge).
- Tối ưu cua 90°: `CURVE_ARC_LEN_MM` 140 → 130 mm; điểm đọc tường 105 mm.
- Bài test `Maze_FullExplore_Loop_Test`. `pid.c` +957 dòng.
- **Merge vào `main` qua PR #1 lúc 03/12/2026 23:06 (`26423c7`).**

#### #15 `cddc656` — 04/12/2026 16:58 — Dijkstra 3D *(tổng hợp)*
- `MAZE_WEIGHTED_PATH = 1`: Dijkstra 3D trên 1024 trạng thái (x, y, hướng), min-heap tĩnh.
- Trọng số bước đi: rẽ thường 26, rẽ rộng 16, quay đầu 80.
- MODE 2 khóa bản đồ chỉ đọc. `solving_maze.c` +541 dòng.

#### #16 `528f468` — 04/12/2026 23:03 — Gọn code PID *(tổng hợp)*
- `WALL_FRAME_SLEW_DEG` 0,12 °/2 ms: xả từ từ góc sửa khung gyro, tránh nhảy bậc.
- `PID_KS_BLEND_MMS` 20: làm mượt bước nhảy `Ks` quanh vận tốc 0. Đầu nhánh `nhap`.

#### #17 `43c5fb7` — 07/12/2026 22:01 — Full 8,3 V, PID sàn mới *(tổng hợp)*
- Bỏ giới hạn 6 V: `PWM_MAX = 3000` (full pin 8,3 V); PID sàn đo Lần 8.
- Bài `Max_Accel_Brake_Test`; hiệu chuẩn hệ số yaw MPU6500.
- Log đo Lần 5–10 và báo cáo hiệu năng tối đa trong `docs/motor-data/`; cập nhật toàn bộ `docs/`.

#### #18 `fd2b546` — 08/12/2026 22:59 — Sửa lỗi MODE 2, chỉnh MODE 1 *(tổng hợp; changelog 07–08/12)*
- `MPROF_RUN` có bộ PID và vòng giữ hướng riêng, hãm 4500 mm/s².
- **Flash v2:** lưu mốc LED giữa ô đo lúc vào MODE 3 để MODE 1/2 dùng lại; đọc tương thích bản v1.
- Sửa báo nhầm "bánh mất tải" khi phanh gắt (`MM_EncSlip_ISR`).
- MODE 2 gặp tường trước bất ngờ: dừng an toàn báo lỗi, hết treo vòng lặp.

### Giai đoạn 5 — Cua C², chạy chéo, tách bài test (10–11/12/2026)

#### #19 `73b20f1` — 10/12/2026 23:11 — Cua C² và chạy chéo (WIP) *(tổng hợp; changelog 07–10/12)*
- **8 loại cung** `CurveType_t` (SS90, SS180, SD45, DS45, SD135, DS135, DD90, SS90_WIDE) theo mô hình sin² – cung tròn – cos²; hình học từ `tools/curve_geom_design.py`.
- **Chạy thẳng chéo 45°** có bù lệch ngang, tránh trụ góc, đồng bộ theo trụ (`DiagPost`).
- **Hàng đợi `run_queue[128]`** + **Edge-Graph Dijkstra** (3072 trạng thái cạnh) hoặc `Path_CompileDiagonal`; duyệt ngược vận tốc.
- HSM nạp đoạn kế tiếp ngay trong ngắt (`Arbiter_DispatchQueueSeg`).
- Bài test `Curve7_Single_Test`, `Diag_Zigzag_Test`; `docs/walkthrough.md`.

#### #20 `63c237b` — 11/12/2026 01:40 — Tách bài test, vùng đệm RAM dùng chung
- **Công tắc build** (`app_config.h`, ghi đè được bằng `-D`): `APP_MAZE`, `APP_TESTS`, các nhóm con, `APP_OLD_TESTS`, `APP_MAZE_LOG`; `#error` chặn tổ hợp mâu thuẫn.
- **Module test mới** `hw_tests.h/.c`, `hw_tests_motion.inc`: mọi bài test dùng chung 1 vùng đệm tĩnh. `pid.c` 6596 → 3306 dòng.
- **Log mê cung tùy chọn:** `FEAT_MAZE_LOG` (gửi `L` qua UART để bật / tắt).
- **RAM bản thi đấu:** bss 126 736 → **47 052 B**.
- `CLAUDE.md` viết lại; bản cũ lưu thành `CLAUDE_HISTORY.md`; `docs/hw-tests-guide.md`.
- Chưa chạy trên xe thật, chưa chạy mô phỏng.

### Giai đoạn 6 — Cảm biến mm, FrontFix, giao diện mới, MODE 2 quay về (12–13/12/2026)

#### #21 `7d6e0cd` — 12/12/2026 20:45 — MODE 3 đồng bộ MODE 1, mốc IR theo mm
- MODE 3 gỡ lỗi như MODE 1 (xóa tường ô gần nhất, dò tiếp); bỏ quay đo FCAL, MODE 3 chỉ đo mốc giữa ô trái / phải (Flash v4).
- Ngưỡng tường bên 80 mm; PostEdge có cờ bật / tắt, cân giữa ô nhanh ×1,5.
- **Mọi mốc mắt trước đổi sang mm** (mũi xe – tường).
- Điểm đọc tường 105 → 130 mm; dò map không từ chối nối cua vì quá nhanh.
- Bài `IR_Settle_Test`. Sim 13 mê cung OK; chưa chạy trên xe thật.

#### #22 `b207ef2` — 12/12/2026 22:29 — Đường kính bánh 28,30 mm
- `WHEEL_DIAMETER_L/R` 30,0 → **28,30 mm** (từ 2 lượt `Wall_Scan_4Cells_Test`: encoder 381,6 mm ứng với 360 mm thật).
- PostEdge bắt cạnh theo sườn xuống 50 % nền IR thay ngưỡng cứng 80 mm: lệch pha trái – phải giảm từ 22–26 mm xuống 1–8 mm.
- Bảng mm mắt bên trái đo lại (19 điểm), tinh chỉnh mắt phải.

#### #23 `ab13624` — 13/12/2026 17:20 — IR nhiều mẫu, FrontFix, điểm đọc 115 mm
- **IR:** DMA ghi 10 lượt quét / 2 ms, trung bình bỏ max / min, IIR 0,6. Trễ lọc ~7–8 ms → ~2,5–3 ms.
- **FrontFix (MODE 2):** đoạn thẳng trước cung có tường trước đã biết thì căn lại điểm vào cung theo 2 mắt trước. Sim: sai dọc RMS 3–8 → 0,6 mm.
- PostEdge / DiagPost tham số riêng cho 2 mắt; `PostCenter_Update`.
- Điểm đọc 130 → **115 mm**: hết vách ảo sau cua (sim: 62 → 0).
- `MAZE_FRONT_NEAR_MM` 85; không cho cảm biến xóa tường biên. Mã lỗi `ERR_MODE2_WALL`.
- `docs/wall-scan/` (báo cáo 4 đợt đo). Sim 13/13 xong, 0 lỗi; chưa chạy trên xe thật.

#### #24 `0939802` — 13/12/2026 19:32 — Nút ảo mắt IR phải, chọn thuật toán + tốc độ
- Mắt IR phải thành nút thứ hai (sự kiện `EVT_UI_R_IR_*`).
- **Quy trình chọn mode mới:**
  - MODE 1: che trái 1 lần.
  - MODE 2: che trái 2 lần + che phải 0–3 lần chọn thuật toán (Edge-Graph Dijkstra / CompileDiagonal / Flood_Fill 3D), rồi che trái 1–3 lần chọn tốc độ 1,5 / 2,0 / 2,5 m/s.
  - MODE 3: phải che phải đúng 1 lần để xác nhận xóa bản đồ.
- **Xuất phát áp tường sau** (`MAZE_START_AT_BACK_WALL = 1`): xe đặt đuôi chạm tường sau ô (0,0).
- Chưa chạy trên xe thật, chưa sim.

#### #25 `0d0264e` — 13/12/2026 19:58 — MODE 2 quay về bằng Edge-Graph Dijkstra
- Lượt quay về MODE 2 dùng hàng đợi Dijkstra (hồ sơ SEARCH, `MAZE_RETURN_SPEED_MMS`), dự phòng flood fill 4 hướng.
- Tổng quát hóa theo pha / hồ sơ tốc độ (`Edge_Dijkstra_PlanEx`, `Ed_BuildCostTable`, `RunQueue_EmitFromActs`).
- Xuất phát từ tường sau vào được SD45 / SS90W ngay ô đầu.
- In `[RQ] S144,SS90L,...` mỗi lần dùng hàng đợi.
- **Đầu nhánh `refactor/ram-and-hw-tests`**, push 13/12/2026.

### Giai đoạn 7 — Odometry (13–14/12/2026)

#### #26 `0953519` — 14/12/2026 00:47 — Odometry hệ mê cung + chẩn đoán
- **Odometry** (`odometry.h/.c`, mới), chạy song song, chưa dùng vào điều khiển:
  - hệ tọa độ: gốc tâm ô (0,0), x Đông, y Bắc;
  - cộng quãng encoder theo hướng gyro, kết hợp kiểu Kalman với PostEdge, FrontFix, ép tường sau, tường bên;
  - cổng loại số đo 3σ, học tỉ lệ quãng đường (gợi ý đường kính bánh).
- **In UART khi xe dừng** (`CHECKPT`, `DICH`, `VE NHA`, `TAM DUNG`, `LOI`): vị trí, độ lệch so với tâm ô, độ lệch thô, tỉ lệ, số lần sửa. Tắt bằng `ODO_PRINT 0`.
- **Chẩn đoán "QUAY 90 DU PHONG":** in ô và nguyên nhân gốc (CBLOCK / REFUSED / FWALL / NOCHAIN…), `Motion_GetCurveDiag()`.
- **`Flood_Fill` biên dịch -O2 riêng + dịch bit:** ~100–150 ms → ~3–6 ms ở bản Debug.
- MODE 2: không chọn tốc độ trong 3 s → mặc định 1,0 m/s.
- **Kiểm tra:**
  - Build 0 cảnh báo bản thi đấu.
  - Sim 13 mê cung: hành vi giống hệt bản không có odometry (26/26); sai số RMS 2,8 mm (bánh sai +1 %: 5,5 mm, thô 21,6 mm).
  - Xe thật (mê cung nhỏ, 1 m/s): lệch dọc ở đích 2–5 mm, tỉ lệ ~1,000.
- **Đầu nhánh `feature/odometry`**, push 14/12/2026.

---

## 6. Thống kê

| Giai đoạn | Thời gian | Số commit | Nội dung chính |
|---|---|---|---|
| 1 | 08–09/10 | 5 | Project, USB, PID, IMU |
| 2 | 14–24/10 | 3 | Flood fill, chọn mode, Flash |
| 3 | 11/11–01/12 | 4 | Cua nối, động cơ mới, HSM, v2.1 / v2.2 |
| 4 | 03–08/12 | 6 | 8,3 V, PostEdge, Dijkstra 3D, PID MODE 2 |
| 5 | 10–11/12 | 2 | Cua C², chạy chéo, tách test |
| 6 | 12–13/12 | 5 | Cảm biến mm, FrontFix, UI mắt phải, MODE 2 quay về |
| 7 | 13–14/12 | 1 | Odometry |

- Khoảng trống dài nhất giữa 2 commit: **24/10 → 11/11/2026** (18 ngày) và **11/11 → 01/12/2026** (20 ngày).
- Giai đoạn dày nhất: **01–14/12/2026**, 17 commit trong 14 ngày.

---

## 7. Trạng thái hiện tại và việc còn mở (14/12/2026)

- **Chưa kiểm trên xe thật:** phần lớn cơ chế từ 01/12/2026 trở đi mới kiểm bằng mô phỏng (xem `docs/README.md` §4). Odometry đã có 3 log xe thật trên mê cung nhỏ.
- **`main` trên GitHub dừng ở 03/12/2026**: cần merge các nhánh `refactor/*` / `feature/odometry` nếu muốn `main` là bản mới nhất.
- **`MAZE_SMALL_TEST = 1`** (đích (2,1) mê cung nhỏ): phải đặt 0 khi thi.
- **Odometry — vấn đề đã biết, chưa sửa:**
  - bánh trượt khi ép tường sau làm encoder đếm dư 30–67 mm;
  - lệch ngang 10–20 mm khi về nhà;
  - mốc giữa ô LED thay đổi ±8 mm tùy chỗ đặt xe lúc MODE 3.
- Bản test (`APP_MAZE = 0`) có 2 cảnh báo biến không dùng (`cv_ref_emg`, `cv_ref_room`).
- `docs/` chưa cập nhật cho các commit 24–26.
