# Tài liệu kỹ thuật firmware Micromouse (STM32F411CEU6)

Bộ tài liệu này mô tả **cách firmware đang hoạt động theo mã nguồn hiện tại**: kiến trúc, luồng dữ liệu, máy trạng thái,
các hàm quan trọng, lưu trữ Flash và các thông số phần cứng. Mọi mô tả được đối chiếu trực tiếp với code; chỗ nào không
xác minh được từ code đều ghi rõ "Chưa xác minh được".

## 1. Phạm vi và thời điểm đối chiếu

- Mã nguồn đối chiếu: nhánh `test`, commit `259463f` cộng các thay đổi **chưa commit** các ngày **29/11–01/12/2026** (build hiện tại trong [app_config.h](../Core/Inc/app_config.h) đặt `APP_MAZE = 1`, `APP_OLD_TESTS = 0` cho bản chạy mê cung đầy đủ; chuyển sang chạy bài đo / test trong `main.c` đặt `APP_MAZE = 0`):
  - **Ngày 01/12/2026 (bộ tài liệu bên dưới đã cập nhật theo bản code mới nhất; các hạng mục chưa kiểm trên xe thật ghi ở mục 4):**
    - **LED mới cả 4 mắt & quy đổi mm** ([adc.c](../Core/Src/adc.c), [pid.h](../Core/Inc/pid.h), [solving_maze.h](../Core/Inc/solving_maze.h), [mode_manager.h](../Core/Inc/mode_manager.h)): mắt bên quy ra khoảng cách mép thân – tường theo mm (`IR_L_MM` / `IR_R_MM`, bảng 19 điểm 10–100 mm), bảng FL → FR mới (17 điểm, `IR_FL_SAT` 3840), mắt trước có bảng quy ra mm mũi xe – tường (`IR_F_MM`, 24 điểm 25–150 mm, `print_LED` in thêm cột `dL` / `dR` / `dF`). Điều khiển bên chuyển sang mm (`WALL_SIDE_PRESENT_MM` = `MAZE_SIDE_WALL_MM` = 80 mm, cân giữa ô quanh `SIDE_WALL_EDGE_MM` 44 mm, `Wall_Avoid` dùng mm kèm `AVOID_RATE_HOLD_MS` 20 ms và kẹp `<= IR_SIDE_NEAR_MM` về 0, `WALL_SIDE_MM` 5 mm); ngưỡng tường trước tính từ bảng IRFR (`MAZE_FRONT_FAR_IR` 400, `MAZE_FRONT_NEAR_IR` 700, `WALL_SLOW_IR` 450, `WALL_TARGET_IR` 3000, `WALL_STOP_IR` 3500, `WALL_PRESENT_IR` 800, `WALL_CENTER_FRONT_IR` 1000, `WALL_DIST_TOL_IR` 120, `WALL_DIST_START_IR` 350); nút ảo IR trái nâng lên `UI_IR_PRESS_RAW` 3300 / `UI_IR_RELEASE_RAW` 2700 do vách trái ở ô xuất phát.
    - **Encoder `TI12` & PID mới** ([main.c](../Core/Src/main.c), [pid.c](../Core/Src/pid.c), [motor_char.c](../Core/Src/motor_char.c), [tools/motor_char_report.py](../tools/motor_char_report.py)): cả TIM2 và TIM3 chuyển sang `TIM_ENCODERMODE_TI12` (`ENCODER_CPR` **140**, lọc ngõ vào `IC1/2Filter`: TIM2 = 5/5, TIM3 = 5/0). `PID_TypeDef` thêm `Ks_rev` (bánh trái `Ks_rev` = 600 cho chiều lùi; CSV xuất `#CH_PARAM,KSR_L/R`); hệ số chạy sàn mới đặt `Kp = 10·Kf` (`Kp` 6,07 / 5,54, `Ki` 7,40 / 8,79, `Ka` 0,349 / 0,244 — mô hình dự đoán ổn định trên sàn nhưng **sát ngưỡng dao động trên giá kê**).
    - **Tắt căn tường trước, tốc độ cao & hồ sơ tốc độ** ([solving_maze.h](../Core/Inc/solving_maze.h), [pid.h](../Core/Inc/pid.h), [robot_hsm.h](../Core/Inc/robot_hsm.h), [mpu6500.h](../Core/Inc/mpu6500.h)): `MAZE_ALIGN_ON_FRONT_WALL` = 0 và bỏ `FEAT_FRONT_WALL_ALIGN` khỏi `FEAT_DEFAULT` (`0x1FBB`); tốc độ dò map **800**, chạy nhanh **2000**, quay về **800** mm/s; thêm 3 hồ sơ tốc độ `MPROF_BASE / SEARCH / RUN` (`Motion_SetProfile` đặt theo pha ở `Maze_OnEnterDecide`) với gia tốc hãm 1000 / 3000 / 3500 mm/s² và vận tốc vào cua 335 / 480 / 518 mm/s (giữa cung 243 / 396 / 428 mm/s); hãm 2 bậc khi dừng (`MP_STOP_TAIL_MMS` 200), dừng sớm `MAZE_STOP_SHORT_MM` 10 mm trước tường trước đã biết, quay đầu về phía rộng hơn (`MAZE_UTURN_PICK_SIDE` 1), sửa hệ hướng gyro theo vách bên (`Wall_FrameUpdate`, `WALL_FRAME_*`), lùi chạm tường chỉ đặt lại hướng khi lệch ≥ `BACK_SNAP_MIN_DEG` (1,5°), và chặn báo nhầm nhấc xe khi tăng/hãm/cua mạnh (`LIFT_GATE_*`).
    - **Ghi vết cờ HSM** ([robot_hsm.c](../Core/Src/robot_hsm.c), [maze/maze_viewer.py](../maze/maze_viewer.py)): ngắt TIM9 gọi `Trace_Log` ghi vào vòng đệm `HSM_TRACE_N` = 128 bản ghi (16 B/bản ghi) khi có cờ `evt`/`cmd` hoặc đổi trạng thái/lỗi; vào `ST_ERR_LOG_SAVE` (trừ `ERR_UI_INVALID`), luồng chính gọi `Trace_Dump` in tối đa `HSM_TRACE_DUMP_N` = 64 bản ghi gần nhất giữa `#TRACE_BEGIN` / `#TRACE_END` qua UART trước khi lưu Flash và gửi bản đồ; `maze_viewer.py` tự lưu vào `maze/logs/trace_*.txt`.
    - **Sửa lỗi rung & treo trong `ST_STRAIGHT_BRAKE`** ([pid.h](../Core/Inc/pid.h), [pid.c](../Core/Src/pid.c), [robot_hsm.h](../Core/Inc/robot_hsm.h)): hãm ngay bỏ giữ hướng khi tốc độ ≤ `STRAIGHT_BRAKE_HOLD_MMS` (50 mm/s); hãm tới đích chốt `straight_hit` khi vào vùng `MOVE_TOL_MM`, chỉ sửa lại nếu trôi ≥ `MOVE_RETRY_MM` (10 mm); thêm giới hạn `HSM_BRAKE_TIMEOUT_TICKS` = 2500 ms để chuyển sang `FAULT_MOTION_TIMEOUT` nếu quá giờ.
  - **Ngày 30/11/2026 (bản hiện tại – HSM đầy đủ + tinh chỉnh trên sàn):**
    - Công tắc build [app_config.h](../Core/Inc/app_config.h): `APP_MAZE` = **1** (biên dịch bản giải mê cung đầy đủ), `APP_OLD_TESTS` = **0** (ẩn các bài test động cơ cũ `PID_Test` / `print_SpeedPID` / `Smooth_Turn_Test` / `Rectangle_Test` cùng bộ đệm log trong ngắt).
    - **Máy trạng thái phân cấp duy nhất – HSM** ([robot_hsm.c](../Core/Src/robot_hsm.c) / [robot_hsm.h](../Core/Inc/robot_hsm.h)): gộp máy trạng thái của `mode_manager.c` và `solving_maze.c` thành một biến `g_robot.state` 16 bit (`Super | Group | Leaf`) chỉ do `HSM_Transition()` trong `Robot_DecideNextState()` (ngắt TIM9) ghi; bốn thanh ghi cờ 32 bit (`feature_flags`, `fault_flags`, `event_flags`, `cmd_flags`); ngắt TIM9 chạy `Robot_ISR_2ms_Update()` 4 bước cố định; `while(1)` trong `main.c` chỉ gọi `Robot_MainExecute()`. `mode_manager.c` chỉ còn các dịch vụ `MM_*` (`ModeManager_Init` / `ModeManager_Update` / `Check_Robot_Picked_Up` và nhánh `PICKUP_IR` không còn); `solving_maze.c` không giữ máy trạng thái riêng (`Maze_OnEnterDecide`, `Maze_SenseWalls_OnStraight`, `Maze_OnPauseRecordPose`, `Maze_OnResume`).
    - **Truyền động, PID sàn & feedforward quay** (`pid.c/.h`): hệ số PID trên sàn từ lần đo 4 (`CHAR_RUN_FLOOR`), `MAX_SPEED_MMS` 600 → **2000** mm/s (tách riêng `STRAIGHT_VLIM_MIN_MMS` = 600), ramp tách thành phần chung (giới hạn tăng tốc `Ramp_AccelLimit`) và thành phần lệch (lái), feedforward phần quay (`ROT_KA_FACTOR` = 0,3, `ROT_FRICTION_PWM` = 650, `ff_extra` trong `PID_TypeDef`), và `YAW_SCALE` = **1,0016** (từ `Gyro_Wall_Test`).
    - **Lùi chạm tường sau (`Back_Align`, `MOTION_BACK`)** và `MAZE_BACK_ALIGN_ON_UTURN` = **1**: quay đầu ở ngõ cụt xong (nếu tường sau đã biết), xe lùi 80 mm/s chạm tường (có lọc chạm giả `BACK_ARM_*` / `BACK_FALSE_*`), ép cả 2 bánh hở vòng (thêm lực lệch `BACK_PUSH_EXTRA` chỉ trong 400 ms đầu), đặt lại hướng gyro + zero gyro (`ST_ALIGN_BACK_ZERO`) rồi tiến `BACK_FWD_MM` (54 mm) về tâm ô.
    - **Mắt bên chéo 20°, né tường tức thời & tốc độ chạy nhanh** (`pid.h`, `solving_maze.h`): 2 mắt bên đặt cách trục 70 mm, lệch tâm 25 mm, nhìn chéo 20° về trước (`SIDE_EYE_LOOK_MM` = **91,5 mm** → dùng cho `MAZE_SENSE_BEFORE_MM` và `CURVE_SENSE_BEFORE_MM`); thêm `Wall_Avoid` (`AVOID_*`, `FEAT_WALL_AVOID`) bẻ lái né khi khe dự đoán < 15 mm (cộng ngoài `HEADING_MAX_DPS`, lái vi sai tới `AVOID_DIFF_ACCEL_MMS2` = 6000 mm/s²); nâng `MAZE_RUN_SPEED_MMS` 500 → **1000** mm/s (dò map giữ 500, quay về 400).
    - **Các bài test ghi RAM + in USB** (`pid.c/.h`, `tools/motor_char_report.py`): thêm `Straight_Test` (bài 6), `Curve_Test` (bài 7–8), `Back_Align_Test` (bài 9), `Gyro_Wall_Test` (bài 10); hiện đều đang comment trong `main.c` để chạy bản HSM (`Robot_FSM_Init` / `Robot_MainExecute`). Lưu ý các API chặn (`Move_Straight`, `Turn_Angle`, `Wall_Align`, `Back_Align`, các bài `*_Test`) chỉ chạy đúng khi đặt `APP_MAZE = 0`.
  - **Ngày 29/11/2026:** động cơ mới 6 V (`ENCODER_CPR` 70, `PWM_MAX` 2168 với pin 8,3 V, đo vận tốc theo cửa sổ 20 ms `SPEED_WIN_TICKS` = 10), thêm [motor_char.c](../Core/Src/motor_char.c) / [motor_char.h](../Core/Inc/motor_char.h), `CDC_WriteWait` / `cdc_rx_count` (`usbd_cdc_if.c`) và [tools/motor_char_report.py](../tools/motor_char_report.py). Xem [motor-characterization.md](motor-characterization.md) và [motor-data/README.md](motor-data/README.md).
- Commit `259463f` gồm các thay đổi tới ngày 26/10/2026 (`pid.c/.h`, `solving_maze.c/.h`, `main.c`, `mpu6500.c/.h`,
  `mode_manager.c/.h`, `collision.c/.h`):
  - cua cong 90° nối tiếp khi giải mê cung (xe không dừng), điểm hãm của đoạn thẳng, vận tốc thay đổi dọc cung (vào / ra
    cua ~335 mm/s, giữa cung ~243), tốc độ dò map 500 mm/s;
  - `Turn_Left`/`Turn_Right` với góc 90° chuyển sang cua cong;
  - báo lỗi qua USART lúc bật nguồn / khi chọn mode / khi chờ chạy, sửa lỗi kẹt "bị nhấc" mãi sau hiệu chỉnh gyro hỏng;
  - phát hiện va chạm bằng module `collision.c` (thay `Crash_Update`), đi thẳng không còn hủy theo lệch hướng 30°.
- Số liệu (ngưỡng, hằng số) lấy từ các `#define` trong code tại thời điểm trên. Comment trong code và file `CLAUDE.md`
  có chỗ ghi giá trị cũ (xem mục 5); tài liệu này theo `#define`.
- Dự án là firmware nhúng: **không có frontend web, backend hay database**. Các thành phần tương đương:
  - "Giao diện người dùng" trên xe: che tay trước mắt IR trái + còi PB8 + LED PB14/PB15 + dòng chữ qua UART.
  - "Ứng dụng phía máy tính": `maze/maze_viewer.py` (Python/Tkinter) nhận bản đồ qua Bluetooth HC-05.
  - "Lưu trữ bền vững": Flash nội sector 7 (xem [storage-flash.md](storage-flash.md)).
- `Simulator/mms-c/` là chương trình chạy trên máy tính cho trình mô phỏng mms, **không được biên dịch vào firmware**
  (IDE chỉ biên dịch `Core`, `Drivers`, `Middlewares`, `USB_DEVICE`). Bộ tài liệu này không mô tả nó.

## 2. Danh mục tài liệu

| File | Nội dung chính |
| :--- | :--- |
| [architecture.md](architecture.md) | Hai miền thực thi (`Robot_ISR_2ms_Update` 4 bước và `Robot_MainExecute`), công tắc `app_config.h`, sơ đồ module có HSM `robot_hsm.c`, đồ thị gọi hàm, ngoại vi / DMA / NVIC, biến dùng chung giữa ngắt và luồng chính |
| [data-flow.md](data-flow.md) | Truy vết dữ liệu từ cảm biến tới động cơ / bản đồ / Flash / máy tính: IR (gồm `Wall_Avoid`), IMU, encoder–ramp tách thành phần–PID có bù quay `ROT_*`, bản đồ & quyết định đường đi, lưu Flash, gửi bản đồ, giao diện người dùng |
| [maze-run.md](maze-run.md) | **Hoạt động của xe khi giải mê cung, hàm nào dùng khi nào**: 3 tầng qua HSM, một lượt chạy từ bật nguồn tới xong, hồ sơ tốc độ `MPROF_*`, trạng thái `SUPER_ACTIVE_RUN`, sửa hệ hướng `Wall_FrameUpdate`, hãm 2 bậc / dừng sớm 10 mm / quay đầu phía rộng, bảng "tình huống → hàm", các hàm không dùng khi đang chạy |
| [business-flows.md](business-flows.md) | Trình tự khởi động, máy trạng thái HSM `robot_hsm.c` (5 SuperState, 4 thanh ghi cờ, bộ phân xử 3 tầng, ghi vết cờ `#TRACE_*`), chọn chế độ, cua cong nối tiếp & hồ sơ tốc độ, căn tường trước (đã tắt từ 01/12/2026) & lùi chạm tường sau (`Back_Align`), `Wall_FrameUpdate`, né tường tức thời (`Wall_Avoid`), an toàn (`LIFT_GATE_*`), tạm dừng – chạy tiếp, xử lý lỗi |
| [function-reference.md](function-reference.md) | Tra cứu các hàm quan trọng theo module (gồm `robot_hsm.c` + `Trace_*`, `MM_*`, giao diện `MOTION_HSM`, `Motion_*Profile`, `Stop_Profile`, `Wall_FrameUpdate`, `IR_*_MM`, `Back_Align`, `Wall_Avoid`, `Straight_Test` / `Curve_Test` / `Back_Align_Test` / `Gyro_Wall_Test`): nơi gọi, ngữ cảnh, tham số, các bước xử lý, giá trị trả về |
| [sequence-diagrams.md](sequence-diagrams.md) | Sơ đồ trình tự: nhịp ngắt 2 ms của HSM (kèm `Trace_Log`), chọn chế độ, chạy thẳng + cua nối tiếp, ngõ cụt (căn tường trước đã tắt + quay đầu phía rộng + lùi chạm tường sau), nhấc xe – chạy tiếp, lưu/đọc Flash, xin bản đồ từ máy tính, lỗi kèm in vết cờ `#TRACE_BEGIN..END` |
| [storage-flash.md](storage-flash.md) | Sector 7, cấu trúc `FlashMapData` (offset từng trường), ghi nối tiếp nhiều ô, CRC-32, mất điện giữa chừng, thời điểm lưu / đọc (kèm thứ tự in vết cờ trước khi lưu khi có lỗi) |
| [motor-characterization.md](motor-characterization.md) | Động cơ mới (6 V, 140 đếm / vòng ở chế độ `TI12`; trước 01/12/2026 là 70 đếm / vòng ở `TI1`): giới hạn PWM 6 V, cách đo vận tốc kiểu cửa sổ, 5 bài đo chạy nối tiếp có còi (`motor_char.c`, hỗ trợ `Ks_rev`), CSV qua USB (`#CH_PARAM,KSR_*`) + báo cáo `tools/motor_char_report.py` (gồm bài 6–10), số đo nào sửa `#define` nào, giới hạn độ chính xác, kiểm tra công cụ bằng mô phỏng |
| [motor-data/README.md](motor-data/README.md) | Số liệu đo động cơ mới (CSV gốc + báo cáo HTML từng lần đo tới 01/12/2026), hệ số PID sàn đã đặt (`Kp = 10·Kf`, `Ks_rev`) và kết quả dự đoán trên mô phỏng |
| [hardware-integration.md](hardware-integration.md) | Xung nhịp, chân, cầu H, encoder (`TI12`, 140 đếm/vòng, bộ lọc TIM2/TIM3), cảm biến IR (bảng quy đổi & mm mắt bên/trước, hình học mắt bên 20°), IMU, hình học xe, bảng tham số hiệu chỉnh (`pid.h`, `solving_maze.h`, `mpu6500.h`, `collision.h`, `mode_manager.h`, `robot_hsm.h`, `app_config.h`) |

Thứ tự đọc gợi ý cho người mới: `architecture.md` → `maze-run.md` → `data-flow.md` → `business-flows.md`; tra chi
tiết ở `function-reference.md`.

## 3. Quy ước dùng trong tài liệu

- **Luồng chính**: code chạy trong `while(1)` của `main()` (thread mode): với bản đầy đủ (`APP_MAZE` = 1) chỉ gọi `Robot_MainExecute()`, không bao giờ tự gán `g_robot.state`.
- **Ngắt 2 ms**: `HAL_TIM_PeriodElapsedCallback` của TIM9, ở bản đầy đủ gọi `Robot_ISR_2ms_Update()` gồm 4 bước cố định (bộ phân xử `Robot_DecideNextState()` ở bước 2 là nơi duy nhất gán `g_robot.state`). **Callback I2C**: `HAL_I2C_MemRxCpltCallback`, chạy khi DMA đọc xong 14 byte IMU. Mọi ngắt ngoại vi cùng mức ưu tiên 0 nên không chen ngang nhau; SysTick ở mức 15.
- **Hướng trong mê cung**: 0 = Bắc, 1 = Đông, 2 = Nam, 3 = Tây. Ô (0,0) là ô xuất phát (góc Tây-Nam), x tăng về Đông,
  y tăng về Bắc. Khoảng cách tâm hai ô kề nhau 180 mm (`MAZE_CELL_MM`).
- **Hướng xe** (`Robot_Heading()`, độ): dương = quay trái, không quấn về ±180. (Lưu ý riêng trường `MotionGoal_t.turn_dir` của HSM dùng −1 = trái, +1 = phải.)
- **Thang IR chuẩn & quy đổi mm (cập nhật 01/12/2026)**: hai mắt trước quy về thang của mắt trước-phải (IRFR) qua `IR_FL_ToRef`, đồng thời có hàm đổi ra khoảng cách mũi xe – tường theo mm (`IR_F_MM` / `IR_F_RawToMM`, dùng cho in `print_LED` và đối chiếu; điều khiển mắt trước vẫn so trực tiếp ngưỡng IR). Hai mắt bên vừa quy đổi được IRL → IRR (`IR_L_ToRef`, dùng chung bảng) vừa quy đổi ra khoảng cách mép thân – tường theo mm (`IR_L_MM` / `IR_R_MM` / `IR_L_RawToMM` / `IR_R_RawToMM`); các khâu điều khiển bên (`WALL_SIDE_PRESENT_MM`, `MAZE_SIDE_WALL_MM`, `Wall_CenterOffset`, `Wall_Avoid`, `Wall_FrameUpdate`) đều làm việc bằng mm. `IR_*_Filt()` trả giá trị IR đã lọc theo thang chuẩn; `adc_value[]` là số ADC thô.
- Đơn vị: mm, mm/s, mm/s², độ, độ/s, ms. Tên hàm / biến / macro giữ nguyên như trong code.

## 4. Những điểm chưa xác minh được

| Nội dung | Lý do / thông tin còn thiếu |
| :--- | :--- |
| Bảng quy đổi IR ↔ mm của mắt bên và mắt trước khi xe đang chạy | Đã có code từ 01/12/2026 cho cả mắt bên (`IR_L_MM` / `IR_R_MM`, bảng 19 điểm 10–100 mm) và mắt trước (`IR_F_MM` / `IR_F_RawToMM`, bảng 24 điểm 25–150 mm mũi – tường; điều khiển mắt trước hiện vẫn so ngưỡng IR); tuy nhiên cả hai bảng mới lập từ số đo tĩnh (comment ghi sai số khi chạy 5–10 %) và **chưa kiểm chứng trên xe đang chạy** trong mê cung |
| Ngưỡng tường bên 80 mm (`WALL_SIDE_PRESENT_MM` = `MAZE_SIDE_WALL_MM`) và ngưỡng tường trước LED mới (`MAZE_FRONT_FAR_IR` 400, `MAZE_FRONT_NEAR_IR` 700, `WALL_SLOW_IR` 450, `WALL_TARGET_IR` 3000, `WALL_STOP_IR` 3500, `WALL_PRESENT_IR` 800, `WALL_CENTER_FRONT_IR` 1000) | Ngày 01/12/2026 đã đổi từ ngưỡng IR cũ (`WALL_SIDE_PRESENT_IR` 130 từng bị mắt phải đọc cao hơn ngưỡng) sang 80 mm dùng bảng `IR_L_MM`/`IR_R_MM`, và tính các ngưỡng tường trước từ bảng IRFR – mm cùng mô phỏng 1 chiều (`front_thr.py`); **chưa chạy kiểm thực tế trên xe trong mê cung thật** với bộ LED mới |
| LED phát IR thứ 4 | Code chỉ bật PA8, PA9, PA10 (`ADC_IR_EmittersOn`) |
| Mục đích chân PB12 | CubeMX cấu hình input có pull-up, nhưng không có code ứng dụng nào đọc chân này |
| Ngưỡng va chạm `COLLISION_*` | Chưa hiệu chỉnh trên xe thật (`FEAT_COLLISION_DETECT` hiện **tắt** trong `FEAT_DEFAULT` của HSM). Mô phỏng cho thấy quệt tường bên ở ~300 mm/s chưa được phát hiện với ngưỡng mặc định |
| Độ bám ngang khi cua & hãm mạnh (`CURVE_A_LAT_MAX_MMS2` 3000, `MP_SEARCH_A_LAT_MMS2` 4000 / hãm 3000, `MP_RUN_A_LAT_MMS2` 4500 / hãm 3500) | Phần A của `Curve_Test` (`grip_runs` > 0) vẫn **chưa chạy trên xe thật**; các ngưỡng trong hồ sơ `SEARCH` / `RUN` mới tính từ mô hình |
| Luồng HSM / giải mê cung đầy đủ, chạy 800 / 2000 mm/s, hồ sơ `MPROF_SEARCH` / `MPROF_RUN`, `Wall_FrameUpdate`, `Wall_Avoid`, bản sửa rung `ST_STRAIGHT_BRAKE`, `Trace_Dump` | Chưa chạy thử trọn vòng trên mê cung thật (mới kiểm trong mô phỏng `hsmsim` / `sim_yawf`, riêng bản sửa `ST_STRAIGHT_BRAKE` dựa trên phân tích code do `hsmsim` không tái hiện được rung đứng yên). `Curve_Test` phần B (30/11/2026) mới kiểm ở hồ sơ `BASE` (vào cung 335 / giữa 243 mm/s, lệch hướng 3,7–5,5° sau khi thêm `ROT_*`) |
| `BACK_AXLE_TO_TAIL_MM` (30 mm), độ vuông đuôi xe (`BACK_HEADING_OFFSET_DEG`), bản sửa chạm giả / lực ép lệch 400 ms và `BACK_SNAP_MIN_DEG` (1,5°) của `Back_Align` | `BACK_AXLE_TO_TAIL_MM` chưa đo (30 mm lấy từ ghi chú "cách một đầu xe 30 mm"; log `Curve_Test` các lần sạch lệch dọc +4…+9 mm); phần sửa chạm giả, `BACK_PUSH_EXTRA_MS` 400 ms và `BACK_SNAP_MIN_DEG` 1,5° chưa chạy lại trên xe |
| Hệ số PID sàn mới (`Kp = 10·Kf`, `Ks_rev = 600`) và hiện tượng kẹt bánh trên giá kê | Chuyển `TI12` đã xác nhận `ENCODER_CPR` **140** ở lần đo `09:59` ngày 01/12/2026, nhưng bộ PID sàn mới chỉ kiểm bằng mô phỏng `charsim` (**chưa chạy thử trên sàn**, chống chỉ định chạy bài 5 trên giá kê vì sát ngưỡng dao động); lần chạy `09:59` trên giá kê ghi nhận bánh phải bị khựng ở mức quét `1517–1951 PWM` trong bài 2, trước đó bánh trái kẹt chiều lùi ở ~530–660 PWM (`Ks_rev` 600) và từng kéo lệch trái ở `Curve_Test` 30/11 |
| Khoảng hở mũi xe – tường ở `WALL_TARGET_IR` (3000) | Theo bảng IRFR 01/12/2026 tương ứng ~3,1 cm mũi – tường (`WALL_STOP_IR` 3500 ~2,6 cm), chưa đo lại thực tế với LED mới (hiện `MAZE_ALIGN_ON_FRONT_WALL = 0` đã tắt căn tường trước trong mê cung) |

## 5. Ghi chú đối chiếu: chỗ comment / ghi chú khác code

Các giá trị dưới đây được tài liệu ghi **theo code**. Comment trong code hoặc file `CLAUDE.md` ở gốc repo còn ghi giá trị
cũ, cần lưu ý khi đọc:

| Hằng số / hành vi | Code hiện tại | Ghi chú cũ |
| :--- | :--- | :--- |
| `WALL_SIDE_PRESENT_MM` / `MAZE_SIDE_WALL_MM` | 80,0 mm (từ 01/12/2026) | `WALL_SIDE_PRESENT_IR` = 130 / 170 (một số mục cũ trong `CLAUDE.md`) |
| `WALL_ALIGN_MAX_MS` (giới hạn 1 lần căn tường) | 2500 ms (và `HSM_ALIGN_TIMEOUT_TICKS` = 6000 ms trong HSM) | 4000 ms (`CLAUDE.md` phần cũ) |
| `WALL_SLOW_IR` / `WALL_TARGET_IR` / `WALL_STOP_IR` | 450 / 3000 / 3500 (từ 01/12/2026) | 300 hoặc 500 hoặc 1000 / 1700 / 2500 (`CLAUDE.md` các phần cũ) |
| `MAZE_FRONT_FAR_IR` / `MAZE_FRONT_NEAR_IR` | 400 / 700 (theo bảng IRFR 01/12/2026) | 120 / 400 (LED cũ) hoặc 500 / 600 (ghi chú trung gian đầu ngày 01/12/2026) |
| `FEAT_DEFAULT` (tính năng mặc định HSM) | `0x1FBB` (tắt `FEAT_COLLISION_DETECT` và `FEAT_FRONT_WALL_ALIGN`) | `CLAUDE.md` dòng 173 còn ghi bật tất cả trừ `FEAT_COLLISION_DETECT` (`0x1FFB`) |
| `MAZE_ALIGN_ON_FRONT_WALL` | 0 (tắt từ 01/12/2026) | 1 (`CLAUDE.md` các phần cũ) |
| `MAX_SPEED_MMS` | 2000 mm/s (từ 30/11/2026) | 350 mm/s / 600 mm/s (`CLAUDE.md` phần cũ) |
| `MAZE_SEARCH_SPEED_MMS` / `MAZE_RUN_SPEED_MMS` / `MAZE_RETURN_SPEED_MMS` | 800 / 2000 / 800 mm/s (từ 01/12/2026) | 500 / 1000 / 400 mm/s (`CLAUDE.md` dòng 635; comment `solving_maze.h` dòng 78–80 và 97 vẫn ghi tốc độ cua ~334/243 mm/s và `MOVE_DECEL` 1000) |
| Trần gia tốc ngang trong `Wall_Avoid` | `MP->a_lat_mms2` theo hồ sơ đang chọn (`pid.c`) | Comment `pid.h` dòng 226 vẫn ghi `CURVE_A_LAT_MAX_MMS2` |
| `MAZE_SENSE_BEFORE_MM` / `CURVE_SENSE_BEFORE_MM` | `SIDE_EYE_LOOK_MM` = 91,5 mm (mắt chếch 20°) | 90 mm (mắt 45°, một số comment trong `solving_maze.h` / `pid.h` vẫn ghi 90 mm) |
| `MAZE_BACK_ALIGN_ON_UTURN` | 1 (bật, từ 30/11/2026) | 0 (ghi chú cũ) |
| `app_config.h` & trạng thái build | `APP_MAZE` = 1, `APP_OLD_TESTS` = 0 | Comment đầu file `app_config.h` vẫn ghi "CHỈ ĐỂ TEST chức năng"; `CLAUDE.md` dòng 480 ghi vừa chuyển sang `APP_MAZE = 0` để chạy `CHAR_RUN_STAND` |
| `mode_manager.h` (comment đầu file) | Dịch vụ `MM_*` cho HSM; `BUZZ_ON_MS` = 250 ms; `PAUSE_STILL_MS` = 3000 ms; bỏ `ModeManager_Update` / `Check_Robot_Picked_Up` / `PICKUP_IR` | Comment đầu file vẫn mô tả `ModeManager_Update`, `Check_Robot_Picked_Up`, 0,5 s còi và 5 s đứng im |
| `UI_IR_PRESS_RAW` / `UI_IR_RELEASE_RAW` | 3300 / 2700 (từ 01/12/2026) | 2000 / 1500 (30/11) hoặc 3000 / 2000 (`CLAUDE.md` phần cũ) |
| `MODE_START_DELAY_MS`, `CONFIRM_LONG_BEEP_MS` | 500 ms, 1000 ms | 1 s, 1500 ms (`CLAUDE.md`) |
| Chế độ & bộ lọc ngõ vào encoder (`MX_TIM2/3_Init`, `version1.ioc`) | `TI12` (`ENCODER_CPR` 140); TIM2: `IC1Filter = 5`, `IC2Filter = 5`; TIM3: `IC1Filter = 5`, `IC2Filter = 0` | `TI1` (`ENCODER_CPR` 70) và `IC1Filter` 15 hoặc 0 (`CLAUDE.md` phần cũ) |
| `CHAR_KP_PER_KF` (`motor_char.h`) | `3.0f` (`pid.c` dùng `Kp = 10·Kf`) | `CLAUDE.md` dòng 1269 đoạn cũ ghi `1` |
| `Turn_Left(90)` / `Turn_Right(90)` | Cua cong (đi 1 ô, cua, dừng ở tâm ô sau cua; chỉ dùng ở bản test `APP_MAZE = 0`) | Quay tại chỗ; `Rectangle_Test` vì vậy không còn đo quay tại chỗ |

## 6. Tài liệu khác trong thư mục

- `Micromouse_tien_trinh_hoat_dong.docx`: báo cáo dạng Word ghi "theo mã nguồn ngày 14/10/2026", tức là trước khi có
  Mode Manager, lưu Flash, phát hiện va chạm và cua cong. Nội dung không còn khớp với code hiện tại. Lượt cập nhật này
  **không sửa** file `.docx`; các file `.md` ở trên là bản cập nhật.
