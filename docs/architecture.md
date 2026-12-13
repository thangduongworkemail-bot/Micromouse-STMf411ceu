# Kiến trúc hệ thống

Tài liệu mô tả cấu trúc tĩnh của firmware: các miền thực thi, module và trách nhiệm, quan hệ gọi hàm, tài nguyên phần
cứng và dữ liệu dùng chung. Luồng dữ liệu chi tiết ở [data-flow.md](data-flow.md), máy trạng thái ở
[business-flows.md](business-flows.md).

## 1. Hai miền thực thi

Firmware không dùng RTOS. Có hai miền chạy song song, trao đổi qua biến dùng chung trong RAM (khi biên dịch bản thi đấu `APP_MAZE = 1, APP_TESTS = 0` trong [app_config.h](../Core/Inc/app_config.h), toàn bộ luồng điều hành nằm dưới một máy trạng thái phân cấp duy nhất — Single-Arbiter HSM trong [robot_hsm.c](../Core/Src/robot_hsm.c) và **0 byte RAM** cho bài test; bản mã nguồn hiện tại đang đặt `APP_MAZE = 0, APP_TESTS = 1` và `main.c` gọi `Motor_Char_Sequence(CHAR_RUN_STAND)` + `Motor_Char_Poll()`):

| Miền | Điểm vào | Chu kỳ | Việc làm |
| :--- | :--- | :--- | :--- |
| Ngắt điều khiển | `HAL_TIM_PeriodElapsedCallback` (TIM9, [main.c](../Core/Src/main.c)) | 2 ms (TIM9: PSC 1, ARR 60000 → 2,00003 ms) | Khi `APP_MAZE == 1` và `!TEST_OVR_ACTIVE()`: gọi `Robot_ISR_2ms_Update()` ([robot_hsm.c](../Core/Src/robot_hsm.c)) theo 4 bước tuần tự (đọc sensor, xử lý nối cua/hàng đợi `run_queue[]` trong `Robot_DecideNextState()` và `Trace_Log()` khi `APP_MAZE_LOG && FEAT_MAZE_LOG`, chạy `Motion_PID_Step_2ms()` / `Motion_BrakeHold()`, cập nhật `MPU6500_Tick()`, zero gyro ISR và kiểm tra `FAULT_*`). Khi `APP_MAZE == 0` **hoặc** `TEST_OVR_ACTIVE()` (`APP_TESTS == 1`): gọi `Motor_Speed_Tick()`, `Motor_Char_Tick()` (nếu `APP_TEST_MOTOR_CHAR`), `MPU6500_Tick()` |
| Callback I2C | `HAL_I2C_MemRxCpltCallback` ([mpu6500.c](../Core/Src/mpu6500.c)) | Sau mỗi lần DMA đọc xong 14 byte IMU (thường 1 lần / 2 ms) | Ghép số thô, lọc bù pitch/roll, nhận biết đứng yên, tích phân yaw, phát hiện va chạm / đặt xuống và set cờ nhấc xe (`Lift_Lock` chỉ set cờ/tắt LED, không trực tiếp cắt động cơ kể từ 30/11/2026) |
| Luồng chính | `while(1) { Robot_MainExecute(); }` ([main.c](../Core/Src/main.c)) | Liên tục, không chặn | Khi `APP_MAZE == 1`: điều phối HSM (`HSM_Transition` là single writer), còi `MM_Buzzer_Update()`, nút ảo IR trái `MM_HandOnLeftEye()`, hiệu chuẩn IMU lúc boot, hook giải mê cung (`Maze_OnEnterDecide` chọn hồ sơ `Motion_SetProfile`, `Maze_SenseWalls_OnStraight`, ...), lưu/đọc Flash (`MM_Save_Map` — bỏ qua khi `MODE_2` ở pause/lỗi từ 04/12/2026, `MM_Mode_Validate`), in vết cờ `Trace_Dump()`, in UART, gửi bản đồ |

Quy tắc chung (theo comment và cấu trúc code):

- Mọi ngắt ngoại vi (TIM9, DMA1 Stream0, DMA2 Stream0, I2C1 EV/ER, USB OTG FS) có mức ưu tiên 0; SysTick mức 15
  (`TICK_INT_PRIORITY` 15U). Vì vậy **không được gọi `HAL_Delay()` hoặc hàm chờ theo `HAL_GetTick()` trong ngắt**:
  SysTick không chạy được khi một ngắt mức 0 đang chạy, hàm chờ sẽ treo.
- Hai ngắt mức 0 không chen ngang nhau. Đây là lý do code ghi `yaw_angle` từ cả callback I2C (`MPU6500_Process_Data`)
  lẫn ngắt TIM9 (`Wall_SetHeading`, `Motion_AlignBackSnap()`, và từ 03/12/2026 là `Wall_FrameSlew()` xả dần phần tích lũy từ `Wall_FrameUpdate()`) mà không cần tắt ngắt.
- Luồng chính chỉ được chặn khi xe đứng yên: in UART (`UART_Print` chờ gửi xong), in vết cờ lỗi `Trace_Dump()` (~4 s cho 64 dòng ở 9600 baud), `Maze_SendMap` (~1 s ở 9600 baud),
  ghi Flash, hoặc `MPU6500_Setup()` ở `ST_BOOT_IMU_CALIB`. Các hàm chặn kiểu `Move_Straight`, `Turn_Angle`, `Wall_Align`, `Back_Align`,
  `MPU6500_ZeroGyroZ` chỉ dùng trong các bài test khi `APP_MAZE == 0` (trong build `APP_MAZE == 1` không dùng cho giải mê cung và bị khóa bảo vệ).

## 2. Sơ đồ module

Mũi tên `A --> B` nghĩa là A gọi hàm hoặc đọc biến của B (đã kiểm tra theo `#include` và lời gọi trong code).

```mermaid
flowchart LR
    subgraph HW["Phần cứng"]
        HIR["4 mắt IR, LED phát PA8-PA10"]
        HENC["Encoder trái TIM3, phải TIM2"]
        HIMU["MPU6500 qua I2C1"]
        HMOT["Cầu H: TIM1, TIM5 PWM 20 kHz"]
        HIO["Còi PB8, LED PB14, PB15"]
        HCOM["HC-05 USART1, USB CDC"]
        HFLS["Flash sector 7"]
    end

    subgraph FW["Firmware Core/Src (chuyển build qua app_config.h: APP_MAZE / APP_TESTS)"]
        MAIN["main.c: khởi động, ngắt TIM9, while 1, UART/CDC"]
        HSM["robot_hsm.c: HSM single-arbiter, 2ms ISR & main (APP_MAZE=1)"]
        MM["mode_manager.c: dịch vụ MM_* (còi, nút IR, mode, Flash)"]
        MZ["solving_maze.c: bản đồ, flood fill, Edge-Dijkstra, run_queue"]
        PID["pid.c: động cơ, PID+FF, hồ sơ, CurveSpec_t 7+1 cung, Motion_*"]
        HWT["hw_tests.c/.inc: vùng đệm RAM chung hwt_buf & bài test (APP_TESTS=1)"]
        IMU["mpu6500.c: IMU, yaw, zero ISR, cờ nhấc xe/va chạm"]
        COL["collision.c: phát hiện va chạm bằng gia tốc kế"]
        MC["motor_char.c: bài đo động cơ, log thô (APP_TEST_MOTOR_CHAR=1)"]
        ADC["adc.c: IR, lọc, quy đổi mm và thang chuẩn"]
        FS["flash_storage.c: lưu bản đồ (APP_MAZE)"]
    end

    PC["maze/maze_viewer.py trên máy tính (bản đồ & vết #TRACE_*)"]

    MAIN --> HSM
    MAIN --> PID
    MAIN --> IMU
    MAIN --> ADC
    MAIN --> MC
    MAIN --> HWT
    HWT --> PID
    HWT --> IMU
    MC --> HWT
    HSM --> MM
    HSM --> MZ
    HSM --> PID
    HSM --> IMU
    HSM --> ADC
    HSM --> COL
    HSM --> MAIN
    MM --> MZ
    MM --> FS
    MM --> ADC
    MM --> MAIN
    MZ --> PID
    MZ --> ADC
    MZ --> IMU
    MZ --> HSM
    MZ --> MAIN
    PID --> IMU
    PID --> ADC
    IMU --> COL
    MC --> PID
    MC --> IMU
    MC --> ADC
    COL --> MAIN
    FS --> MZ

    HIR --> ADC
    HENC --> PID
    HIMU --> IMU
    PID --> HMOT
    MM --> HIO
    IMU --> HIO
    MAIN --> HCOM
    FS --> HFLS
    HCOM <--> PC
```

Ghi chú về các mũi tên hai chiều giữa module:

- `pid.c` ↔ `mpu6500.c`: `pid.c` đọc `yaw_angle`, `yaw_rate_dps`, `robot_lifted`, `imu_ready`, `imu_raw`,
  `imu_sample_count`, gọi `Gyro_Zero_ISR_Begin` và ghi `yaw_angle` khi căn tường / sửa hệ hướng (`Wall_SetHeading`,
  `Motion_AlignBackSnap`, `Wall_FrameUpdate`); `mpu6500.c` đọc `speed_left_mms` / `speed_right_mms` và trạng thái chạy từ `pid.c`, nhưng từ
  30/11/2026 **không còn** gọi `Motion_OnLifted()` / `Motion_OnPlaced()` trực tiếp trong callback I2C.
- `robot_hsm.c` ↔ `solving_maze.c`: `robot_hsm.c` gọi các hook (`Maze_OnEnterDecide`, `Maze_SenseWalls_OnStraight`,
  `Maze_OnPauseRecordPose`, `Maze_OnResume`), còn `solving_maze.c` đẩy lệnh/mục tiêu (`HW_*`) vào `g_robot` (không
  còn giữ máy trạng thái `Maze_Step` riêng).
- `flash_storage.c` → `solving_maze.c`: chỉ dùng hằng `MAZE_CELLS` và trực tiếp lưu/khôi phục bản đồ (`#if APP_MAZE`).
- `mpu6500.c` → `collision.c`: `Lift_Update` gọi `Collision_Update` với mẫu gia tốc vừa đọc; `collision.c` không đọc
  MPU6500 và không gọi `pid.c`. `robot_hsm.c` đọc kết quả qua `Collision_Detected()` và xóa cờ qua `Collision_Clear()`.
- `robot_hsm.c` / `mode_manager.c` / `solving_maze.c` → `main.c`: dùng `UART_Print`, `UART_TryRead`, `CDC_Print` (khai báo
  trong `main.h`). Mũi tên `main.c` → `motor_char.c` chỉ dùng khi `APP_MAZE == 0` để chạy bài đo động cơ (29/11/2026).

## 3. Trách nhiệm từng module

### 3.1 `main.c` / `main.h` / `app_config.h`
- Code CubeMX: `SystemClock_Config`, `MX_*_Init` cho GPIO, DMA, ADC1, I2C1, TIM1–TIM5, TIM9, USART1, USB.
- `app_config.h` (cập nhật 11/12/2026, mọi công tắc bọc `#ifndef` để ghi đè bằng `-D`):
  - `APP_MAZE` (trong file hiện đặt `1` — bản thi đấu, 13/12/2026), `APP_TESTS` (mặc định `!APP_MAZE`: `0` khi thi đấu → 0 B RAM cho test).
  - 3 nhóm con mặc định `= APP_TESTS`: `APP_TEST_MOTOR_CHAR` (`motor_char.c`), `APP_TEST_GYRO_CAL` (`Gyro_Spin_Calibrate` + `MPU6500_Test`), `APP_TEST_MOTION` (`hw_tests_motion.inc`).
  - `APP_OLD_TESTS` (`0`, cần `APP_TEST_MOTION = 1`) và `APP_MAZE_LOG` (`0`: `trace_buf` 2 KB + `cl_log` 1,2 KB). Có `#error` chặn tổ hợp mâu thuẫn.
- Khối `USER CODE` của `main.c` (`#include "hw_tests.h"`):
  - Hàm in & giao tiếp: `CDC_Print`, `CDC_WaitHost`, `CDC_WriteWait`, `cdc_rx_count`, `UART_Print`, `UART_WaitStart`, `UART_TryRead`.
  - Khi `APP_MAZE && !APP_TESTS`: `while(1)` chỉ chạy `Robot_MainExecute()`. Khi `APP_MAZE == 0`: gọi `MPU6500_Setup()` trước `while(1)` rồi chạy bài test người dùng chọn. Hiện tại (13/12/2026) `main.c` chạy `Robot_MainExecute()` (còn dòng `IR_Settle_Test` để sẵn ở dạng chú thích).
  - Ngắt TIM9: nhánh mượn ngắt `TEST_OVR_ACTIVE()` bọc `#if APP_TESTS`, `Motor_Char_Tick()` bọc `#if APP_TEST_MOTOR_CHAR`.
- `main.h`: `CONTROL_DT` = 0,002 s và prototype các hàm in/đọc.

### 3.1b `robot_hsm.c` / `robot_hsm.h` – Single-Arbiter HSM (cập nhật 11/12/2026)
- Máy trạng thái phân cấp 3 lớp (`SuperState_t`, `StateGroup_t`, `ST_*` `0x0001..0x4002`), quy tắc **single writer**: chỉ `HSM_Transition()` được ghi `g_robot.state`.
- Ngữ cảnh dùng chung `RobotContext_t g_robot`: `MotionGoal_t` (có `curve_type`, `is_diag`), hàng đợi chạy nhanh `rq_active` / `rq_idx` / `rq_len`, `CMD_*` (gồm `CMD_REQ_RUN_QUEUE`), `EVT_*`, `FAULT_*`, `CHAIN_*`, `MRES_*`, `ERR_*`, `FEAT_*` (`FEAT_DEFAULT = 0x1FBB`, bổ sung **`FEAT_MAZE_LOG` bit 13** mặc định **TẮT** từ 11/12/2026).
- `Robot_ISR_2ms_Update` (ngắt TIM9): 4 bước cố định mỗi 2 ms; `Arbiter_DispatchQueueSeg()` nạp nối tiếp `run_queue[++idx]` với độ trễ 0 ms; `HSM_Transition()` tự xả `rq_active` và gọi `Motion_QueueResetISR()` khi rời `ST_STRAIGHT_CRUISE` / `ST_CURVE_ARC`.
- **Log mê cung tùy chọn (`APP_MAZE_LOG` + `FEAT_MAZE_LOG`, 11/12/2026):** `Trace_Log()` / `Trace_Dump()` (`trace_buf[128]`, 2 KB) chỉ biên dịch khi `APP_MAZE_LOG = 1` và chỉ chạy khi bật `FEAT_MAZE_LOG`. Ở `ST_IDLE_READY`, gửi `'L'` qua UART để bật/tắt `FEAT_MAZE_LOG` (`MAZE_LOG=ON/OFF`); gửi ký tự khác (`'M'`) vẫn gửi bản đồ. Tự động gọi `Maze_SendMap()` ở `ST_RUN_FINISH` và `ST_ERR_LOG_SAVE` chỉ chạy khi bật `FEAT_MAZE_LOG`.
- `Robot_MainExecute` (luồng chính): xử lý boot/IMU calib, UI chọn mode, hook `Maze_*`, tạm dừng/hồi phục và lưu Flash (bỏ qua `MM_Save_Map()` khi `run_mode == MODE_2` ở `ST_PAUSE_SAVE` / `ST_ERR_LOG_SAVE`).

### 3.2 `pid.c` / `pid.h` – động cơ và chuyển động (cập nhật 13/12/2026)
- Sau refactor `63c237b`, `pid.c` rút gọn còn ~3306 dòng (13/12/2026: **~4020 dòng** sau các cơ chế mới bên dưới) thuần driver (toàn bộ bài test tách sang `hw_tests_motion.inc` được `#include` cuối file khi `APP_TEST_MOTION` hoặc `APP_TEST_GYRO_CAL` bật); bỏ `Spin_BorrowBuffer()`, móc ghi log trong ngắt trở thành macro rỗng khi tắt test (`HWT_ST_REC`, `HWT_WALLSCAN_LOG`, `HWT_MAXPERF_STEP`, `HWT_SPIN_REC`).
- Xuất PWM cầu H chạy/phanh full 8,3 V (`PWM_MAX = 3000`), đọc encoder `TI12` (`ENCODER_CPR = 140`, cửa sổ 10 ms khi `MPROF_RUN` và `v > 600 mm/s`).
- PID vận tốc từng bánh có feedforward (`Ks_rev`, `ff_extra`, `ROT_*`):
  - Bộ gain sàn mặc định (`MPROF_BASE` / `MPROF_SEARCH`, Lần 8/10 + chỉnh Lần 11): trái `Ks = 350,0`, **`Ks_rev = 0,0`** (hạ từ `425,0` ngày 11/12 sau Lần 11 kê bánh hết kẹt chiều lùi; Lần 12 trên sàn xác nhận giữ 0), `Kf = 0,509`, `Ka = 0,292`, `Kp = 5,09`, `Ki = 6,21`; phải `Ks = 270,0`, `Kf = 0,505`, `Ka = 0,223`, `Kp = 5,05`, `Ki = 8,02`.
  - Bộ gain riêng cho MODE 2 (`MPROF_RUN`): `Kf = 0,548 / 0,545`, `Ka = 0,260 / 0,200`, `Kp = 5,80 / 5,80`, `Ki = 5,00 / 6,50`, PD giữ hướng `28,0 / 0,80`, bù trễ pha cung `MP_RUN_CURVE_LEAD_S = 5 ms`, cân giữa ô tối đa `1,95°`; ramp tâm xe 5000 / phần lái 8000 mm/s², hãm 4500 mm/s², mỗi loại cua 1 bảng vận tốc + khóa `MP_RUN_VMAX_*` (11/12/2026).
- Cơ chế mới 11–13/12/2026 (đều **chưa chạy trên xe thật**, trừ `ROT_FRICTION_PWM` 300 + cung L 140 đã chạy tốt): đường kính bánh 28,30 mm; mốc mắt trước theo mm (`WALL_*_MM`); cân giữa ô viết lại (vách chắc, 2 chiều, vùng chết liên tục) + khâu I giữ hướng `Straight_HeadI`; `Wall_Avoid` khe đo 30 mm khi đi thẳng / khe dự đoán 23 mm × 1,2 ở pha vào-ra cua; `PostEdge` luật mới; cửa sổ vách bên `SideWallHold_*` (125–115 / 180–115 mm); ước lượng lệch ngang `Motion_GetLateralMM`; cua khẩn cấp (`CURVE_EMG_*`); cung MODE 2 kết thúc theo gyro (`CQ_GYRO_*`) và né trong cung (`CQ_AVOID_*`); lùi ép tường quyết định ngay ở −54 mm (`start_off_mm`). Có code nhưng mặc định tắt: `USE_VEL_OBSERVER`, `USE_SLIP_GUARD`, `DIAG_FRONT_AVOID_ENABLE`, `CURVE_ELAT_CARRY_ENABLE`, `CURVE_Y0_FROM_LAT`.
- Hồ sơ `MPROF_BASE / SEARCH / RUN`, bộ 7+1 cung cua tổng quát $C^2$ (`CurveSpec_t`, `Curve_EvalC2`, tái sử dụng `cv_vprof_wide` / `cv_vprof`), chạy thẳng chéo $45^\circ$ (`straight_diag_mode`, `straight_diag_lat_mm`, `Diag_PillarAvoid`, `DiagPost_Update`), căn pha `PostEdge_Update` (`straight_pe_off_mm`), API hàng đợi HSM (`Motion_QueueResetISR`, `Motion_LoadQueueStraight`, `Motion_LoadQueueArc`).

### 3.2b `motor_char.c` / `motor_char.h` – bài đo động cơ (`#if APP_TEST_MOTOR_CHAR`)
- Toàn bộ file bọc `#if APP_TEST_MOTOR_CHAR`; bỏ `Motor_Char_BorrowBuffer()`, dùng `HwTest_BufAcquire(HWT_OWNER_MOTOR_CHAR, ...)` trên vùng đệm chung (giữ nguyên dung lượng 4650 mẫu); xuất CSV qua USB CDC (`Motor_Char_Sequence`, `Motor_Char_Poll`). Quy trình: [motor-characterization.md](motor-characterization.md).

### 3.2c `hw_tests.c` / `hw_tests.h` / `hw_tests_motion.inc` – bài test phần cứng & RAM dùng chung (mới 11/12/2026)
- `hw_tests.c` / `hw_tests.h`: 1 mảng tĩnh căn 4 byte `hwt_buf[HWT_BUF_BYTES]` (kích thước = nhóm lớn nhất đang bật; `0 B` khi `APP_TESTS = 0`), API `HwTest_BufAcquire / Release / Owner / Peek`, macro `HWT_ASSERT_FITS`, và `MPU6500_Test()` (chuyển từ `mpu6500.c`, `imu_temp_log` mượn từ vùng đệm chung).
- `hw_tests_motion.inc`: chứa toàn bộ bài test chuyển động (`Straight_Test`, `Curve_Test`, `Curve7_Single_Test`, `Diag_Zigzag_Test`, `Back_Align_Test`, `Gyro_Wall_Test`, `Wall_Scan_4Cells_Test`, `Max_Accel_Brake_Test`, `Maze_FullExplore_Loop_Test`), `Gyro_Spin_Calibrate` và các bài cũ (`#if APP_OLD_TESTS`). Hướng dẫn đầy đủ: [hw-tests-guide.md](hw-tests-guide.md).

### 3.3 `mpu6500.c` / `mpu6500.h` – IMU
- Khởi tạo (gyro ±2000 °/s, accel ±8 g, DLPF gyro 41 Hz, accel ~20 Hz, 500 mẫu/s), đọc `WHO_AM_I`.
- Hiệu chỉnh offset gyro lúc khởi động có giới hạn 3 s (`MPU6500_Calibrate`), đặt `imu_ready` và `MPU6500_OffsetsTrusted`.
- Đọc DMA mỗi 2 ms (`MPU6500_Tick`), xử lý mẫu (`MPU6500_Process_Data`): pitch/roll, đứng yên, tích phân yaw (`YAW_SCALE = 1,0016f`).
- An toàn: `Lift_Update` (nhấc xe, đặt xuống; gọi `Collision_Update` mỗi mẫu; điều khiển bởi cờ `lift_detect_enable` và
  `collision_detect_enable`; từ 01/12/2026 thêm cổng chặn báo nhầm nhấc xe khi tăng/hãm/cua mạnh với `LIFT_GATE_ACCEL_MMS2` = 1500 mm/s², `LIFT_GATE_HOLD_S` = 0,6 s), `Lift_Lock` (từ 30/11/2026 chỉ set `robot_lifted`, `imu_state`, tắt LED `LED_RUN_OFF` PB15),
  `MPU6500_ForceLifted`.
- Đo lại offset gyro Z không chặn: `MPU6500_ZeroGyroZ_Start` / `MPU6500_ZeroGyroZ_Poll`, và bản chạy thuần trong ngắt
  cho HSM `Gyro_Zero_ISR_Begin` / `Gyro_Zero_ISR_Step` (mới 30/11/2026).
- Debug & thống kê kiểm tra: `print_mpu6500`; các hàm thống kê vòng quay `MPU6500_StatBegin`, `MPU6500_StatCount`, `MPU6500_StatEnd`, `MPU6500_ErrorCount`, `MPU6500_GyroZCal` biên dịch khi `APP_TEST_GYRO_CAL = 1` (từ `63c237b` ngày 11/12/2026). `MPU6500_Test` đã chuyển sang `hw_tests.c`.

### 3.3b `collision.c` / `collision.h` – phát hiện va chạm (từ 25/10/2026, thay `Crash_Update`)
- `Collision_Update` (callback I2C, mỗi mẫu): gia tốc động ngang (bỏ trọng lực + offset bằng nền lọc chậm), biến thiên
  trong 10 ms, vận tốc bị mất trong cửa sổ 40 ms; xác nhận → trả 1, `Lift_Update` gọi `Lift_Lock(IMU_STATE_CRASHED)`.
- Cờ `collision_detected`, `Collision_Detected`, `Collision_GetEvent`, `Collision_Clear`; `print_collision`. Bộ đệm log hiệu chỉnh `cl_log` (1,2 KB) và `Collision_LogReady` / `Collision_LogPrint` chỉ biên dịch khi `APP_MAZE_LOG = 1` (khi `= 0` thành stub trả `0` / rỗng, tiết kiệm RAM). Tham số `COLLISION_*` chưa hiệu chỉnh trên xe nên `FEAT_COLLISION_DETECT` mặc định tắt trong `FEAT_DEFAULT` (30/11/2026).

### 3.4 `adc.c` / `adc.h` – cảm biến IR (cập nhật 13/12/2026)
- `ADC_IR_Start`: bật ADC1 + DMA2 Stream0 vòng tròn **trước** (vùng `adc_dma[ADC_IR_OVS_N × 4]`, `ADC_IR_OVS_N` = 10 lượt quét = 2 ms ở TIM4 5 kHz; 13/12/2026), rồi mới bật TIM4 kích chuyển đổi.
- `ADC_IR_EmittersOn` / `ADC_IR_EmittersOFF`: bật / tắt LED phát PA8, PA9, PA10 (khi chạy LED luôn bật; `OFF` chỉ cho `IR_Settle_Test`).
- Bảng đo IR ↔ mm: mắt trước mỗi mắt 1 bảng 27 điểm 10–140 mm (`ir_front_fl`, `ir_front_fr`; `IR_FL_MM`, `IR_FR_MM`, `IR_F_MM` = min, `IR_F_RawToMM` cho giá trị thang IRFR; `IR_FRONT_NEAR_MM` 10 / `IR_FRONT_FAR_MM` 400); mắt bên mỗi mắt 1 bảng (nhập lại 12/12/2026: trái 19 điểm 10–100 mm, phải 23 điểm 10–120 mm; `IR_L/R_RawToMM`, `IR_L/R_MM`; `IR_SIDE_NEAR_MM` 10 / `IR_SIDE_FAR_MM` 250). `IR_FL_ToRef` (`IR_FL_SAT` 3850) và `IR_L_ToRef` quy đổi qua 2 bảng mm.
- Số đọc chưa qua IIR: `IR_L/R_MedRaw`, `IR_L/R_MedMM` cho `SideWallHold` và bộ giải (tên giữ nguyên; 12/12/2026 là trung vị 3 mẫu, từ 13/12/2026 là trung bình khối 2 ms = `adc_value[1]` / `[2]`). `PostEdge_Update` đọc `adc_value[]` rồi tự lấy trung vị 3.
- `IR_Tick` (gọi trong ngắt 2 ms, 13/12/2026): mỗi kênh lấy trung bình 10 mẫu của khối DMA 2 ms, bỏ mẫu lớn nhất và nhỏ nhất → `adc_value[]`, rồi lọc thông thấp `IR_FILT_K` = **0,6** (trước: 1 mẫu / 2 ms, trung vị 3 + `IR_FILT_K` 0,3, trễ ~7–8 ms; nay ~2,5–3 ms). `ADC_IR_LatestSet()` trả lượt quét vừa xong trong `adc_dma[]` theo bộ đếm DMA (cho `IR_Settle_Test`). Các hàm đọc
  `IR_FL_Filt`, `IR_FR_Filt`, `IR_L_Filt`, `IR_R_Filt` và quy đổi mm `IR_L_MM`, `IR_R_MM`, `IR_F_MM`.
- Debug: `print_LED` (từ 01/12/2026 in thêm cột `dL`, `dR`, `dF` theo mm).

### 3.5 `solving_maze.c` / `solving_maze.h` – giải mê cung (`#if APP_MAZE`, cập nhật 13/12/2026)
- Lớp thuật toán (không gọi phần cứng): bản đồ `maze_map[16][16]`, `Map_SetEdge`, `Flood_Fill` (**Dijkstra 3D** trên `1024` trạng thái `(x, y, hướng)` cho dò map & lượt về), **Edge-Graph Dijkstra** `Edge_Dijkstra_Plan()` (`MAZE_EDGE_DIJKSTRA = 1`, `3072` trạng thái cạnh có hướng `(x, y, d, mode)` với bảng chi phí thời gian vật lý `Ed_BuildCostTable()`, đơn vị `0,5 ms`) và trình biên dịch trượt cửa sổ `Path_CompileDiagonal()` (`MAZE_EDGE_DIJKSTRA = 0`, dự phòng) biên dịch thành hàng đợi `RunSeg_t run_queue[128]` (`RUN_QUEUE_MAX = 128`) kèm duyệt ngược vận tốc `RunQueue_FinalizeSpeeds()` khi bắt đầu `Maze_StartSpeedRun()` (`MAZE_DIAG_SPEEDRUN = 1`).
- Khóa chỉ-đọc bản đồ ở MODE 2 (`Phase_ReadOnlyMap` cho `SPEED_RUN` và `RETURN`): không sửa `maze_map` / `rec_cells`, bỏ qua `Straight_SenseCell()`, và nếu gặp tường trước bất ngờ không có trong bản đồ chỉ đọc (`MRES_FRONT_WALL` ngoài tường thật của ô đích cuối cùng) thì dừng an toàn với `ERR_MODE2_WALL` (13/12/2026; trước là `ERR_MOTION_ABORT`) thay vì lặp vô tận, in dòng `LOI MODE 2: gap tuong truoc bat ngo (...)` kèm đoạn hàng đợi / ô, quãng đã đi và `dF`.
- Lớp phần cứng & API hàng đợi: các hàm `HW_*` gửi goal/lệnh vào `g_robot` (`CMD_REQ_RUN_QUEUE` khi `rq_ready == true`); công khai `Maze_GetRunQueueLen()` và `Maze_GetRunSeg(idx)` cho `Arbiter_DispatchQueueSeg()` trong `robot_hsm.c`.
- Dò map (MODE 1 / 3, 11–13/12/2026): điểm đọc `MAZE_SENSE_BEFORE_MM` **115 mm**, vách bên theo cửa sổ `HW_SideWallHold`, mắt trước theo mm (`HW_FrontMM`, `MAZE_FRONT_FAR/NEAR_MM` 200 / 51); không dừng ở ô đích (`MAZE_EXPLORE_NO_STOP_TURN`, `Explore_PassGoal`, `save_pending`); luôn nối cua (`MAZE_EXPLORE_FORCE_CURVE`); quay đầu theo lệch ngang ước lượng; gỡ lỗi MODE 1 và MODE 3 xóa `MAZE_RECOVER_CELLS` = 2 ô; lùi ép định kỳ tắt (`MAZE_ALIGN_EVERY_TURNS` 0). `MAZE_SMALL_TEST` = 1 (đích (2,1) mê cung nhỏ) — **phải đặt 0 khi thi**.
- Hook cho HSM: `Maze_OnEnterDecide` (đặt `MPROF_RUN` khi `MAZE_PHASE_SPEED_RUN`, ngược lại `MPROF_SEARCH`, xử lý `ACT_RUN_QUEUE`, `at_back_wall` / `ACT_BACK_TO_CENTER`), `Maze_SenseWalls_OnStraight`, `Maze_OnPauseRecordPose` (chốt lại ô từ `run_queue[g_robot.rq_idx]` nếu bị ngắt giữa hàng đợi), `Maze_OnResume`, `Maze_StartReturn`.

### 3.6 `mode_manager.c` / `mode_manager.h` – dịch vụ chế độ và còi (`#if APP_MAZE`)
- Từ 30/11/2026, toàn bộ máy trạng thái (`ModeManager_Update`) và hàm phát hiện nhấc xe (`Check_Robot_Picked_Up`, cấu
  hình `PICKUP_IR_*`) đã chuyển vào [robot_hsm.c](../Core/Src/robot_hsm.c) và gỡ khỏi `mode_manager.c`.
- `mode_manager.c` chỉ giữ các dịch vụ `MM_*` cho HSM:
  - Còi không chặn: `MM_Buzzer_Update`, `MM_Buzzer_Busy`, `MM_Beep_Press`, `MM_Beep_Confirm`, `MM_Beep_Goal`, `MM_Beep_Error`.
  - Nút ảo IR trái: `MM_HandOnLeftEye`, `MM_UI_Debounce_ISR`.
  - Kiểm tra / khởi động chế độ, mốc LED và Flash: `MM_Mode_Validate`, `MM_Mode_Start`, `MM_Save_Map`, `MM_LedCal_*`.
  - Hỗ trợ kiểm tra an toàn / đứng yên trong ISR: `MM_EncSlip_ISR` (từ 08/12/2026 chỉ báo mất tải khi tốc độ đặt không giảm và PWM đẩy cùng chiều — tránh báo nhầm khi phanh `4500 mm/s²`), `MM_Still_Restart_ISR`, `MM_Still_Holding_ISR`.
  - In thông tin UART: `MM_Print`, `MM_PrintBootInfo`, `MM_DirName`, `MM_ModeName`.

### 3.7 `flash_storage.c` / `flash_storage.h` – lưu bản đồ (`#if APP_MAZE`, v4)
- Sector 7 (0x08060000, 128 KB) chứa **442 ô `FlashMapData` v4 (296 byte)** lưu kèm mốc LED giữa ô (`FLASH_MAP_LEDCAL`), ghi nối tiếp có CRC-32; các trường v4 của FCAL (`led_open_*`, `front_ctr_*`) luôn ghi 0 từ 12/12/2026; vẫn đọc tương thích ngược v2 (288 byte) và v1 (280 byte) qua `Load_Old`.
- `Flash_LoadMap`, `Flash_SaveMap`, `Flash_EraseMap`, `Flash_ResultName`. Chi tiết: [storage-flash.md](storage-flash.md).

### 3.8 `maze/maze_viewer.py` – ứng dụng máy tính
- Python 3 + Tkinter (+ pyserial khi dùng cổng COM). Mở cổng HC-05 (mặc định `COM8`, 9600 baud), gửi `M` xin bản đồ,
  nhận khối `#MAZE_BEGIN … #MAZE_END`, kiểm tra tổng, vẽ, lưu vào `maze/logs/`. Cập nhật `STATE_NAMES` `0..11` (thêm
  `BACK_ALIGN`). Từ 01/12/2026 bắt thêm khối vết cờ `#TRACE_BEGIN … #TRACE_END`, in dòng `xe> ...` lên cửa sổ log và gọi `save_trace()` lưu vào `maze/logs/trace_YYYYMMDD_HHMMSS.txt`.
- Mọi thao tác cổng chạy trong luồng `SerialWorker`; luồng giao diện chỉ gửi lệnh vào `cmd_q` và đọc sự kiện từ
  `evt_q` mỗi 50 ms.

## 4. Đồ thị gọi hàm chính

### 4.1 Trong ngắt TIM9 (mỗi 2 ms, cấu hình `APP_MAZE == 1`)

```mermaid
flowchart TD
    T9["HAL_TIM_PeriodElapsedCallback, TIM9"] --> R2["Robot_ISR_2ms_Update trong robot_hsm.c"]
    R2 --> B1["Bước 1: Motor_Sensors_Tick (encoder TI12, tốc độ, odometry, IR_Tick)"]
    B1 --> B2["Bước 2: Robot_DecideNextState (hoàn tất Motion_*, CHAIN_ARMED) rồi Trace_Log"]
    B2 -->|"nối cua tới điểm"| LCE["Motion_LoadChainExit (theo MotionProfile)"]
    B2 --> B3["Bước 3: motor_output_enable?"]
    B3 -->|"1"| STEP["Motion_PID_Step_2ms: Motion_Update (Straight/Wall_Frame/Wall_Avoid/Curve/Hold/Back) -> Ramp + PID (Ks_rev) + FF + PWM"]
    B3 -->|"0"| BRK["Motion_BrakeHold: đặt lại PID, phanh giữ"]
    STEP --> B4["Bước 4: MPU6500_Tick, Gyro_Zero_ISR_Step, kiểm tra FAULT_* (lift/crash/slip)"]
    BRK --> B4
```

Ghi chú: khi `APP_MAZE == 0` (build test / đo động cơ), TIM9 gọi trực tiếp `Motor_Speed_Tick()`, `Motor_Char_Tick()`, `MPU6500_Tick()`.

### 4.2 Trong callback I2C (sau khi DMA đọc xong)

```mermaid
flowchart TD
    DMA["DMA1_Stream0 / I2C1_EV IRQ, HAL"] --> CB["HAL_I2C_MemRxCpltCallback"]
    CB --> PD["MPU6500_Process_Data: dt = imu_ticks x CONTROL_DT"]
    PD --> LU["Lift_Update"]
    LU --> CR["Collision_Update trong collision.c (khi collision_detect_enable=1)"]
    LU --> LL["Lift_Lock: chỉ set robot_lifted, imu_state, tắt LED PB15 (khi lift_detect_enable=1)"]
    CR -->|"trả 1: va chạm"| LL
    LL --> HFLT["HSM đọc cờ trong TIM9 Bước 4 -> phát FAULT_* và dừng xe"]
```

### 4.3 Trong luồng chính (`APP_MAZE == 1`)

```mermaid
flowchart TD
    W["while 1"] --> RME["Robot_MainExecute trong robot_hsm.c"]
    RME --> BZ["MM_Buzzer_Update, MM_HandOnLeftEye"]
    RME --> CAL["ST_BOOT_IMU_CALIB: MPU6500_Setup, MM_PrintBootInfo"]
    RME --> UI["ST_UI_WAIT_MODE / ST_IDLE_READY: MM_Mode_Validate, Flash_LoadMap, Maze_ImportMap"]
    UI --> ST["ST_RUN_START_HOLD: MM_Mode_Start, Gyro_Zero_ISR_Begin"]
    RME --> DEC["ST_RUN_DECIDE: Maze_OnEnterDecide (Motion_SetProfile) -> HW_* ghi MotionGoal_t / CMD_* vào g_robot"]
    RME --> SNS["ST_RUN_DECIDE / STRAIGHT / CHAIN_CURVE: Maze_SenseWalls_OnStraight -> CMD_*"]
    RME --> PAU["ST_PAUSE_*: Maze_OnPauseRecordPose, MM_Save_Map, Maze_OnResume"]
    RME --> ERR["ST_ERR_LOG_SAVE: Trace_Dump (khi APP_MAZE_LOG & FEAT_MAZE_LOG) -> MM_Save_Map -> Maze_SendMap (khi FEAT_MAZE_LOG)"]
    RME --> IDLS["ST_IDLE_READY / PAUSE: Maze_SendMap (UART_Print), Serve_MapRequest ('L' bật/tắt FEAT_MAZE_LOG, 'M' gửi map)"]
```

## 5. Tài nguyên phần cứng

### 5.1 Xung nhịp (`SystemClock_Config`)
- HSE 25 MHz → PLL: PLLM 15, PLLN 144, PLLP 4, PLLQ 5 → VCO 240 MHz.
- SYSCLK = HCLK = 60 MHz; APB1 = 30 MHz (chia 2, clock timer APB1 = 60 MHz); APB2 = 60 MHz; USB 48 MHz (240 / 5).
- Flash latency 1.

### 5.2 Ngoại vi, chân, DMA (theo `MX_*_Init`, `stm32f4xx_hal_msp.c`, `version1.ioc`)

| Chức năng | Ngoại vi | Chân | Cấu hình đã xác minh |
| :--- | :--- | :--- | :--- |
| IR trước-trái / trái / phải / trước-phải | ADC1 IN4 / IN5 / IN6 / IN7 | PA4 / PA5 / PA6 / PA7 | 12 bit, scan 4 kênh, không liên tục, kích ngoài `T4_CC4` cạnh lên, lấy mẫu 112 chu kỳ, clock ADC PCLK2/2 |
| DMA cho ADC | DMA2 Stream0, kênh 0 | — | Ngoại vi → bộ nhớ, half-word, vòng tròn, ghi vào `adc_value[4]` |
| Kích ADC | TIM4 CH4 (không xuất chân) | — | PSC 0, ARR 12000 → ~5,0 kHz; Pulse 2000 |
| LED phát IR | GPIO output | PA8, PA9, PA10 | Push-pull; bật mức 1 bằng `ADC_IR_EmittersOn` |
| Động cơ trái IN1 / IN2 | TIM1 CH2N / CH3N | PB0 / PB1 | PWM PSC 0, ARR 2999 → 20 kHz |
| Động cơ phải IN1 / IN2 | TIM5 CH4 / CH3 | PA3 / PA2 | PWM PSC 0, ARR 2999 → 20 kHz |
| Encoder trái | TIM3 | PB4 / PB5 | `TIM_ENCODERMODE_TI12`, ARR 65535, `IC1Filter` 5, `IC2Filter` 0 (đến 01/12/2026 đổi sang `TI12`; trước đó `TI1`, `IC1Filter` 15) |
| Encoder phải | TIM2 | PA0 / PA1 | `TIM_ENCODERMODE_TI12`, ARR 65535 (đếm như 16 bit), `IC1Filter` 5, `IC2Filter` 5 (đến 01/12/2026 đổi sang `TI12`; trước đó `TI1`, `IC1Filter` 15, `IC2Filter` 0) |
| IMU MPU6500 | I2C1 | PB6 / PB7 | 300 kHz; địa chỉ 7 bit 0x68 (`MPU6500_ADDR` = 0xD0) |
| DMA nhận I2C | DMA1 Stream0, kênh 1 | — | Ngoại vi → bộ nhớ, byte, chế độ normal |
| Nhịp điều khiển | TIM9 | — | PSC 1, ARR 60000 → 2 ms, ngắt update |
| Bluetooth HC-05 | USART1 | PA15 (TX) / PB3 (RX) | 9600 baud; không DMA, không ngắt (polling) |
| USB | USB OTG FS, lớp CDC | PA11 / PA12 | Cổng COM ảo cho báo cáo test (`CDC_Print`) |
| Còi | GPIO output | PB8 | `BUZZER_ON` = mức 1 |
| LED IMU | GPIO output | PB14 | 1 khi `MPU6500_Setup()` trả `HAL_OK` |
| LED chạy | GPIO output | PB15 | 1 khi xe trên sàn, 0 khi bị khóa an toàn |
| (không rõ) | GPIO input, pull-up | PB12 | Chưa xác minh được mục đích: không có code ứng dụng nào đọc |

### 5.3 Ngắt

| IRQ | Mức ưu tiên | Hàm phục vụ |
| :--- | :--- | :--- |
| `TIM1_BRK_TIM9_IRQn` | 0 | `HAL_TIM_IRQHandler(&htim1)`, `HAL_TIM_IRQHandler(&htim9)` → `HAL_TIM_PeriodElapsedCallback` |
| `DMA1_Stream0_IRQn` | 0 | `HAL_DMA_IRQHandler(&hdma_i2c1_rx)` → `HAL_I2C_MemRxCpltCallback` |
| `I2C1_EV_IRQn`, `I2C1_ER_IRQn` | 0 | `HAL_I2C_EV_IRQHandler`, `HAL_I2C_ER_IRQHandler` → `HAL_I2C_ErrorCallback` khi lỗi |
| `DMA2_Stream0_IRQn` | 0 | `HAL_DMA_IRQHandler(&hdma_adc1)` (không có callback ứng dụng) |
| `OTG_FS_IRQn` | 0 | `HAL_PCD_IRQHandler` |
| SysTick | 15 | `HAL_IncTick` |

### 5.4 Bộ nhớ
- Linker `STM32F411CEUX_FLASH.ld`: `FLASH` 384 KB tại 0x08000000 (sector 0–6), `RAM` 128 KB tại 0x20000000. Sector 7
  nằm ngoài vùng nạp chương trình và dành cho bản đồ.
- Bộ đệm lớn tĩnh trong RAM (cập nhật 11/12/2026 — commit `63c237b` trên nhánh `refactor/ram-and-hw-tests`):
  - **Build chạy mê cung (`APP_MAZE = 1`, `APP_TESTS = 0`, `APP_MAZE_LOG = 0`):** không biên dịch `hwt_buf`, `trace_buf`, `cl_log` → `bss = 47 052 B`, còn trống **~81 KB / 128 KB SRAM** (trước đó chỉ còn ~3,1 KB khi các bộ đệm test còn nằm trong `pid.c` / `motor_char.c`). Bật `APP_MAZE_LOG = 1` tăng thêm ~3,2 KB (`trace_buf[128]` 2 KB + `cl_log` 1,2 KB → `bss = 50 332 B`).
  - **Build test phần cứng (`APP_TESTS = 1`):** mọi bài test dùng chung **1 vùng đệm tĩnh duy nhất `hwt_buf[HWT_BUF_BYTES]`** trong `hw_tests.c` (cỡ tự tính bằng max các bài test được bật: `motor_char` 37,5 KB, `spin_rec` 36 KB, `imu_temp_log` 14,4 KB, `pid_log` 12 KB, `cv_log` 10,8 KB; cấp phát theo cơ chế mượn/trả `HwTest_BufAcquire` / `HwTest_BufRelease`).
  - **Thuật toán mê cung (`solving_maze.c`):** `maze_map`, bảng Dijkstra 3D (`w_cost`, `w_best_dir`, `w_run_len`, `w_end_dir`, min-heap ~9 KB), Edge-Graph Dijkstra (`3072` trạng thái cạnh có hướng) và hàng đợi `run_queue[128]`.

## 6. Biến dùng chung giữa ngắt và luồng chính

| Biến (file) | Bên ghi | Bên đọc | Cách bảo vệ trong code |
| :--- | :--- | :--- | :--- |
| `test_override_isr` (`pid.c`, chỉ khi `APP_TESTS = 1`) | Luồng chính (các bài test đứng riêng bật `1` trước khi chạy, trả `0` khi xong) | Ngắt TIM9 (`main.c`), `Curve_Update` (`pid.c`) kiểm tra qua macro `TEST_OVR_ACTIVE()` | Biến 8 bit `volatile`; chỉ đổi khi xe đứng yên (`TEST_OVR_ACTIVE()` thành `0` khi `APP_TESTS = 0`) |
| `g_robot` (`state`, `goal`, `cmd_flags`, `event_flags`, `fault_flags`, `feature_flags`, `leaf_entered`, `super_entered`, `chain_status`, `last_motion_result`) (`robot_hsm.c`) | `HSM_Transition` & luồng chính ghi lệnh/goal; `Robot_ISR_2ms_Update` ghi `event_flags`, `fault_flags`, `chain_status`, `last_motion_result` | Cả hai miền | Chỉ `HSM_Transition()` ghi `g_robot.state`; lệnh và cờ đọc/xóa có thứ tự trong 2 miền (`Robot_MainExecute` ↔ TIM9) |
| `trace_buf[128]`, `trace_head`, `trace_count`, `trace_frozen`, `trace_last_flt` (`robot_hsm.c`, chỉ khi `APP_MAZE_LOG = 1`) | Ngắt TIM9 (`Trace_Log`, chỉ ghi khi `FEAT_MAZE_LOG` bật) ghi bản ghi và cập nhật `trace_head` / `trace_count` / `trace_last_flt` | Luồng chính (`Trace_Dump`, chỉ in khi `FEAT_MAZE_LOG` bật) | Luồng chính đặt `trace_frozen = 1` trước khi đọc và in 64 bản ghi qua UART, đặt lại `0` khi xong để tránh ngắt ghi đè trong lúc in |
| `motion` (`mode`, `result`, `heading_target`, `move_start_mm`, `move_target_mm`, `move_speed_mms`), `straight_brake`, `straight_arrived_evt`, `straight_in_brake`, `straight_hit`, `mech_done` (`pid.c`) | `Robot_ISR_2ms_Update` nạp lệnh qua `Motion_Load*` ở TIM9 hoặc hàm khởi tạo ở luồng chính khi xe đứng | Cả hai | Trong `APP_MAZE == 1`, phần lớn `Motion_Load*` chạy ngay trong TIM9 bước 2 theo `CMD_*` / `goal` của HSM |
| `mp_sel` (`MPROF_BASE / SEARCH / RUN`), `mprof[3]`, `cv_vprof_tab[3][71]`, `cv_vt_tab[3]` (`pid.c`) | `Motor_Init` tính bảng cung lúc boot; `Motion_SetProfile` ở luồng chính khi xe đứng ở `Maze_OnEnterDecide` | Cả hai | Chỉ đổi `mp_sel` khi xe đang đứng ở `ST_RUN_DECIDE` trước khi gửi lệnh chạy; ngắt TIM9 chỉ đọc hồ sơ hiện hành |
| `wall_frame_enable`, `wall_frame_fixes`, `wall_frame_last_deg`, `wf_pending_deg` (`pid.c`) | Khởi tạo từ `MOTION_HSM` (luồng chính có thể bật/tắt khi đứng); `Wall_FrameUpdate` tích lũy `wf_pending_deg`, `Wall_FrameSlew` xả dần vào `yaw_angle` trong ngắt TIM9 | Cả hai | Ngắt TIM9 ghi đếm 16 bit và `float` 32 bit |
| `post_edge_enable`, `post_edge_fixes`, `post_edge_last_mm`, `wall_center_in_cell` (`pid.c`) | Ngắt TIM9 (`PostEdge_Update`, `Wall_CenterOffset`); `post_edge_enable` đặt lúc khởi tạo | Cả hai | Biến `volatile` 8/16 bit và `float` 32 bit |
| `move_slow_mm`, `move_slow_v` (`pid.c`) | `Move_Straight_SetSlowPoint`, `Motion_UpdateStraight`, `Motion_LoadChainExit` | `Motion_Update` | Ghi cặp trong vùng `__disable_irq()` (hoặc ngay trong TIM9) |
| `motor_output_enable`, `target_speed_*`, `wall_avoid_enable` (`pid.c`) | `Robot_ISR_2ms_Update`, `Motion_Load*`, `Motion_BrakeHold`, `Motion_Update` | `Motor_Control_Step` / `Motion_PID_Step_2ms`, `Motion_Update` | Luồng kiểm soát tập trung qua TIM9 bước 2–3 |
| `dist_*_mm`, `speed_*_mms`, `ref_speed_*`, `pwm_*`, `odo_*_mm` (`pid.c`) | Ngắt TIM9 (`Motor_Sensors_Tick`) | Luồng chính (`Maze_SenseWalls_OnStraight`, `HW_*`), `mpu6500.c` | Tắt ngắt khi đọc cặp 2 bánh cùng chu kỳ; các chỗ khác đọc `float` 32 bit |
| `cv_exits` (`pid.c`) | `Motion_LoadChainExit` / `Curve_ChainExit` trong ngắt TIM9 | `robot_hsm.c`, `solving_maze.c` (`Motion_CurveExits`) | Biến 8 bit `volatile` |
| `yaw_angle`, `yaw_rate_dps`, `imu_raw[]`, `imu_sample_count` (`mpu6500.c`) | Callback I2C; `Wall_SetHeading`, `Motion_AlignBackSnap` và `Wall_FrameUpdate` (ngắt TIM9) ghi `yaw_angle` | `pid.c`, `robot_hsm.c`, luồng chính | Cùng mức ưu tiên ngắt 0; `print_mpu6500` tắt ngắt khi chụp số |
| `gyro_z_offset` (`mpu6500.c`) | Callback I2C (bám bias khi đứng yên), `Gyro_Zero_ISR_Step` (ngắt TIM9), `MPU6500_ZeroGyroZ_Poll` | Callback I2C | Ghi 1 `float` 32 bit |
| `robot_lifted`, `imu_state`, `lift_detect_enable`, `collision_detect_enable` (`mpu6500.c`) | `Lift_Lock` (I2C/TIM9), `Lift_Update`, `MPU6500_Setup`, `robot_hsm.c` (bật/tắt detection theo trạng thái) | Mọi module | Biến 8 bit `volatile` |
| `adc_value[4]` (`adc.c`) | DMA2 | `IR_Tick` (ngắt TIM9), `MM_HandOnLeftEye`, `print_LED`, `ST_BOOT_*` | `volatile`, DMA ghi liên tục |

## 7. Ràng buộc khi bảo trì

- `version1.ioc` là nguồn gốc cấu hình chân / clock / DMA / NVIC. Không sửa tay code ngoài khối `USER CODE` trong các
  file CubeMX sinh ra; không bật tùy chọn sinh cặp `.c/.h` cho từng ngoại vi (sẽ sinh `Core/Src/adc.c` đè lên module IR).
- Thứ tự khởi động `ADC_IR_Start()` (DMA trước TIM4), `Robot_FSM_Init()` trước `HAL_TIM_Base_Start_IT(&htim9)` là có chủ ý
  (xem [business-flows.md](business-flows.md)).
- Bảo toàn quy tắc **single writer** của Single-Arbiter HSM: không tự ý bật `motor_output_enable`, gọi `Motor_SetPWM` hay
  điều khiển `Motion_*` từ ngoài `robot_hsm.c` trong cấu hình `APP_MAZE == 1`.
- Luồng chính phải quay vòng nhanh khi xe đang chạy: quyết định cua cong được đưa ra ở điểm đọc tường, khoảng
  **39,2 mm** (`MAZE_SENSE_BEFORE_MM` 115 mm − `D` 81,8 mm + 6,0 mm bắt mềm đầu cung `CURVE_CHAIN_MIN_MM`, 13/12/2026; ~67 ms ở ~584 mm/s) trước giới hạn vào cung (xem [business-flows.md](business-flows.md), mục 5).
  Không thêm `HAL_Delay` hoặc in UART vào vòng lặp khi đang chạy.
- Chỉ ghi Flash khi xe đứng yên và đã phanh (xem [storage-flash.md](storage-flash.md)).
