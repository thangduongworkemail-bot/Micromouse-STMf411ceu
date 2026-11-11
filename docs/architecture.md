# Kiến trúc hệ thống

Tài liệu mô tả cấu trúc tĩnh của firmware: các miền thực thi, module và trách nhiệm, quan hệ gọi hàm, tài nguyên phần
cứng và dữ liệu dùng chung. Luồng dữ liệu chi tiết ở [data-flow.md](data-flow.md), máy trạng thái ở
[business-flows.md](business-flows.md).

## 1. Hai miền thực thi

Firmware không dùng RTOS. Có hai miền chạy song song, trao đổi qua biến dùng chung trong RAM:

| Miền | Điểm vào | Chu kỳ | Việc làm |
| :--- | :--- | :--- | :--- |
| Ngắt điều khiển | `HAL_TIM_PeriodElapsedCallback` (TIM9, [main.c](../Core/Src/main.c)) | 2 ms (TIM9: PSC 1, ARR 60000 → 2,00003 ms) | Đọc encoder, tính tốc độ / quãng đường / odometry, lọc IR, vòng ngoài chuyển động (`Motion_Update`), ramp + PID vận tốc, xuất PWM; ra lệnh đọc IMU bằng DMA; phát hiện nhấc xe bằng encoder |
| Callback I2C | `HAL_I2C_MemRxCpltCallback` ([mpu6500.c](../Core/Src/mpu6500.c)) | Sau mỗi lần DMA đọc xong 14 byte IMU (thường 1 lần / 2 ms) | Ghép số thô, lọc bù pitch/roll, nhận biết đứng yên, tích phân yaw, phát hiện nhấc xe / va chạm / đặt xuống |
| Luồng chính | `while(1) { ModeManager_Update(); }` ([main.c](../Core/Src/main.c)) | Liên tục, không chặn | Còi, nút ảo IR trái, chọn chế độ, máy trạng thái giải mê cung (`Maze_Step`), lưu / đọc Flash, in UART, gửi bản đồ |

Quy tắc chung (theo comment và cấu trúc code):

- Mọi ngắt ngoại vi (TIM9, DMA1 Stream0, DMA2 Stream0, I2C1 EV/ER, USB OTG FS) có mức ưu tiên 0; SysTick mức 15
  (`TICK_INT_PRIORITY` 15U). Vì vậy **không được gọi `HAL_Delay()` hoặc hàm chờ theo `HAL_GetTick()` trong ngắt**:
  SysTick không chạy được khi một ngắt mức 0 đang chạy, hàm chờ sẽ treo.
- Hai ngắt mức 0 không chen ngang nhau. Đây là lý do code ghi `yaw_angle` từ cả callback I2C (`MPU6500_Process_Data`)
  lẫn ngắt TIM9 (`Wall_SetHeading`) mà không cần tắt ngắt.
- Luồng chính chỉ được chặn khi xe đứng yên: in UART (`UART_Print` chờ gửi xong), `Maze_SendMap` (~1 s ở 9600 baud),
  ghi Flash. Các hàm chặn kiểu `Move_Straight`, `Turn_Angle`, `Wall_Align`, `MPU6500_ZeroGyroZ` chỉ dùng trong các bài
  test, không dùng trong luồng giải mê cung / Mode Manager.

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

    subgraph FW["Firmware Core/Src"]
        MAIN["main.c: khởi động, ngắt TIM9, while 1, UART/CDC"]
        MM["mode_manager.c: chế độ, còi, nút ảo, an toàn, tạm dừng"]
        MZ["solving_maze.c: bản đồ, flood fill, máy trạng thái"]
        PID["pid.c: động cơ, PID, chuyển động, căn tường, cua cong"]
        IMU["mpu6500.c: IMU, yaw, nhấc xe, đặt xuống"]
        COL["collision.c: phát hiện va chạm bằng gia tốc kế"]
        ADC["adc.c: IR, lọc, bảng quy đổi"]
        FS["flash_storage.c: lưu bản đồ"]
    end

    PC["maze/maze_viewer.py trên máy tính"]

    MAIN --> MM
    MAIN --> PID
    MAIN --> IMU
    MAIN --> ADC
    MM --> MZ
    MM --> PID
    MM --> IMU
    MM --> ADC
    MM --> FS
    MM --> MAIN
    MZ --> PID
    MZ --> ADC
    MZ --> IMU
    MZ --> MAIN
    PID --> IMU
    PID --> ADC
    IMU --> PID
    IMU --> COL
    MM --> COL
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
  `imu_sample_count`, ghi `gyro_z_offset` / `yaw_angle` khi căn tường; `mpu6500.c` đọc `speed_left_mms` /
  `speed_right_mms`, `motor_pid_enable` và gọi `Motion_OnLifted()` / `Motion_OnPlaced()`.
- `flash_storage.c` → `solving_maze.c`: chỉ dùng hằng `MAZE_CELLS` (qua `#include "solving_maze.h"`).
- `mpu6500.c` → `collision.c`: `Lift_Update` gọi `Collision_Update` với mẫu gia tốc vừa đọc; `collision.c` không đọc
  MPU6500 và không gọi `pid.c`. `mode_manager.c` → `collision.c`: đọc số liệu lần va chạm, xóa cờ.
- `mode_manager.c` / `solving_maze.c` → `main.c`: dùng `UART_Print`, `UART_TryRead` (khai báo trong `main.h`).

## 3. Trách nhiệm từng module

### 3.1 `main.c` / `main.h`
- Code CubeMX: `SystemClock_Config`, `MX_*_Init` cho GPIO, DMA, ADC1, I2C1, TIM1–TIM5, TIM9, USART1, USB.
- Khối `USER CODE`:
  - Hàm in: `CDC_Print` (USB, không treo khi chưa cắm cáp), `CDC_WaitHost`, `UART_Print` (USART1, chờ gửi xong với
    timeout theo độ dài), `UART_WaitStart` (chờ 1 ký tự), `UART_TryRead` (đọc 1 ký tự không chờ).
  - Trình tự khởi động: `ADC_IR_Start()` → `Motor_Init()` → `HAL_TIM_Base_Start_IT(&htim9)` → `ADC_IR_EmittersOn()` →
    `HAL_Delay(300)` → `MPU6500_Setup()` (LED PB14 sáng nếu `HAL_OK`) → `ModeManager_Init()` (in qua USART1 lỗi IMU /
    động cơ nếu có, trạng thái Flash, "SAN SANG") → `while(1)`. `Motor_Init` còn tính bảng vận tốc dọc cung
    (`Curve_Params`).
  - Ngắt TIM9: `Motor_Speed_Tick()` → `MPU6500_Tick()` → `Check_Robot_Picked_Up()`.
- `main.h`: `CONTROL_DT` = 0,002 s và prototype các hàm in.

### 3.2 `pid.c` / `pid.h` – động cơ và chuyển động
- Xuất PWM cầu H kiểu chạy/phanh (`Motor_Write`, `Motor_SetPWM`), kiểm tra chân PWM (`Motor_PinsConfigured`).
- Đọc encoder, tốc độ đã lọc, quãng đường, odometry (`Motor_Speed_Tick`, `Motor_Speed_Control`).
- PID vận tốc từng bánh có feedforward (`PID_Compute`, `Wheel_PID`, `Ramp`).
- Vòng ngoài `Motion_Update` với 5 chế độ `MotionMode`: `MOTION_IDLE`, `MOTION_STRAIGHT` (đi thẳng giữ hướng, dừng
  trước tường, tránh tường bên, cân giữa ô, điểm hãm), `MOTION_TURN` (quay tại chỗ), `MOTION_HOLD` (đứng giữ hướng + căn
  vuông góc tường trước), `MOTION_CURVE` (cua cong 90°).
- API chặn (cho bài test): `Move_Straight`, `Turn_Angle`, `Turn_Left`, `Turn_Right`, `Wall_Align`.
- API không chặn (cho giải mê cung / Mode Manager): `Move_Straight_Begin`, `Move_Straight_SetTarget`,
  `Move_Straight_SetSlowPoint`, `Move_Straight_ChainTurn`, `Move_Straight_Traveled`, `Motion_Status`,
  `Motion_CurveExits`, `Smooth_Turn_Speed`, `Turn_Angle_Begin`, `Wall_Align_Begin` / `Wall_Align_Poll`,
  `Smooth_Turn_Begin`, `Motion_SetOrigin`.
- Bài test: `PID_Test`, `Rectangle_Test`, `Straight_Test`, `Smooth_Turn_Test`, `Gyro_Spin_Calibrate`, `print_SpeedPID`.

### 3.3 `mpu6500.c` / `mpu6500.h` – IMU
- Khởi tạo (gyro ±2000 °/s, accel ±8 g, DLPF gyro 41 Hz, accel ~20 Hz, 500 mẫu/s), đọc `WHO_AM_I`.
- Hiệu chỉnh offset gyro lúc khởi động có giới hạn 3 s (`MPU6500_Calibrate`), đặt `imu_ready`.
- Đọc DMA mỗi 2 ms (`MPU6500_Tick`), xử lý mẫu (`MPU6500_Process_Data`): pitch/roll, đứng yên, yaw.
- An toàn: `Lift_Update` (nhấc xe, đặt xuống; gọi `Collision_Update` mỗi mẫu), `Lift_Lock`, `MPU6500_ForceLifted`.
- Đo lại offset gyro Z không chặn: `MPU6500_ZeroGyroZ_Start` / `MPU6500_ZeroGyroZ_Poll`.
- Debug: `print_mpu6500`, `MPU6500_Test`.

### 3.3b `collision.c` / `collision.h` – phát hiện va chạm (từ 25/10/2026, thay `Crash_Update`)
- `Collision_Update` (callback I2C, mỗi mẫu): gia tốc động ngang (bỏ trọng lực + offset bằng nền lọc chậm), biến thiên
  trong 10 ms, vận tốc bị mất trong cửa sổ 40 ms; xác nhận → trả 1, `Lift_Update` gọi `Lift_Lock(IMU_STATE_CRASHED)`.
- Cờ `collision_detected`, `Collision_Detected`, `Collision_GetEvent`, `Collision_Clear`; log hiệu chỉnh
  `print_collision`, `Collision_LogReady`, `Collision_LogPrint`. Tham số `COLLISION_*` chưa hiệu chỉnh trên xe.

### 3.4 `adc.c` / `adc.h` – cảm biến IR
- `ADC_IR_Start`: bật ADC1 + DMA2 Stream0 vòng tròn **trước**, rồi mới bật TIM4 kích chuyển đổi.
- `ADC_IR_EmittersOn`: bật LED phát PA8, PA9, PA10.
- Bảng quy đổi: `IR_FL_ToRef` (21 điểm, IRFL → thang IRFR), `IR_L_ToRef` (13 điểm, IRL → thang IRR), dùng chung
  `IR_Interp`.
- `IR_Tick` (gọi trong ngắt 2 ms): trung vị 3 mẫu + lọc thông thấp `IR_FILT_K` = 0,3. Các hàm đọc
  `IR_FL_Filt`, `IR_FR_Filt`, `IR_L_Filt`, `IR_R_Filt`.
- Debug: `print_LED`.

### 3.5 `solving_maze.c` / `solving_maze.h` – giải mê cung
- Lớp thuật toán (không gọi phần cứng): bản đồ `maze_map[16][16]`, `Map_SetEdge`, `Flood_Fill` (BFS nhiều nguồn, hàng
  đợi tĩnh), `Plan_BestDir`, `Plan_StraightCells`, `Plan_CornerTurnDir`, `Phase_Advance`.
- Lớp phần cứng: các hàm `HW_*` là chỗ duy nhất gọi `pid.c`, `adc.c`, `mpu6500.c`, `HAL_GetTick`, `UART_Print`.
- Máy trạng thái không chặn `Maze_Step` (`MazeState`): `DECIDE_PATH`, `MOVE_STRAIGHT` (gồm cả cua nối tiếp),
  `TURN_LEFT` / `TURN_RIGHT` / `U_TURN` (quay tại chỗ), `ALIGN`, `CHECKPOINT`, `PAUSED`, `FINISHED`, `ERROR`.
- API cho Mode Manager: `Maze_Init`, `Maze_StartContinue`, `Maze_StartSpeedRun`, `Maze_StartReturn`, `Maze_Pause`,
  `Maze_Resume`, `Maze_CheckpointDone`, `Maze_ExportMap`, `Maze_ImportMap`, `Maze_HasPath`, `Maze_IsExplored`,
  `Maze_GetPose`, `Maze_GetState`, `Maze_GetPhase`, `Maze_GetStats`, `Maze_SendMap`, `Maze_PrintMap`.

### 3.6 `mode_manager.c` / `mode_manager.h` – chế độ và an toàn
- Trình phát mẫu còi không chặn (`Buzzer_PlayAfter`, `Buzzer_Update`).
- Nút ảo IR trái (`UI_Pressed`) và đếm số lần che (`Beep_Press`, `Beep_PressDue`).
- Kiểm tra an toàn khi chốt chế độ (`Check_Mode`, `Select_Mode`), bắt đầu chế độ (`Start_Mode1/2/3`).
- Máy trạng thái chính `ModeManager_Update` (`RobotState`).
- Phát hiện nhấc xe bằng encoder / IR trong ngắt (`Check_Robot_Picked_Up`; nhánh IR hiện tắt bằng
  `PICKUP_IR_ENABLE` = 0).
- Tạm dừng / chạy tiếp (`Enter_Paused`, `Still_Restart`, `Still_Holding`), lưu Flash (`Save_Map`).

### 3.7 `flash_storage.c` / `flash_storage.h` – lưu bản đồ
- Sector 7 (0x08060000, 128 KB) chứa 468 ô `FlashMapData` 280 byte, ghi nối tiếp; CRC-32 cho mỗi bản ghi.
- `Flash_LoadMap`, `Flash_SaveMap`, `Flash_EraseMap`, `Flash_ResultName`. Chi tiết: [storage-flash.md](storage-flash.md).

### 3.8 `maze/maze_viewer.py` – ứng dụng máy tính
- Python 3 + Tkinter (+ pyserial khi dùng cổng COM). Mở cổng HC-05 (mặc định `COM8`, 9600 baud), gửi `M` xin bản đồ,
  nhận khối `#MAZE_BEGIN … #MAZE_END`, kiểm tra tổng, vẽ, lưu vào `maze/logs/`.
- Mọi thao tác cổng chạy trong luồng `SerialWorker`; luồng giao diện chỉ gửi lệnh vào `cmd_q` và đọc sự kiện từ
  `evt_q` mỗi 50 ms.

## 4. Đồ thị gọi hàm chính

### 4.1 Trong ngắt TIM9 (mỗi 2 ms)

```mermaid
flowchart TD
    T9["HAL_TIM_PeriodElapsedCallback, htim TIM9"] --> MST["Motor_Speed_Tick: đọc TIM3 CNT, TIM2 CNT"]
    MST --> MSC["Motor_Speed_Control: tốc độ, quãng đường, odometry"]
    MSC --> IRT["IR_Tick: lọc 4 kênh IR"]
    MSC --> OL{"robot_lifted và còn lệnh chạy?"}
    OL -->|"có"| MOL["Motion_OnLifted"]
    MSC --> MU["Motion_Update: vòng ngoài"]
    MU --> CU["Curve_Update khi MOTION_CURVE"]
    MU --> HU["Hold_Update khi MOTION_HOLD"]
    MU --> SP["Straight_SpeedCeiling, Wall_SpeedLimit, Wall_CenterOffset khi MOTION_STRAIGHT"]
    MSC --> PIDB{"motor_pid_enable?"}
    PIDB -->|"0"| RST["PID_Reset, phanh 1 lần"]
    PIDB -->|"1"| RMP["Ramp ref_speed theo MAX_ACCEL_MMS2"]
    RMP --> WP["Wheel_PID, PID_Compute"]
    WP --> PWM["Motor_SetPWM, Motor_Write: TIM1 CCR2 CCR3, TIM5 CCR4 CCR3"]
    T9 --> MTK["MPU6500_Tick: HAL_I2C_Mem_Read_DMA 14 byte"]
    T9 --> CRP["Check_Robot_Picked_Up"]
    CRP -->|"phát hiện"| FL["MPU6500_ForceLifted, Lift_Lock"]
```

### 4.2 Trong callback I2C (sau khi DMA đọc xong)

```mermaid
flowchart TD
    DMA["DMA1_Stream0 / I2C1_EV IRQ, HAL"] --> CB["HAL_I2C_MemRxCpltCallback"]
    CB --> PD["MPU6500_Process_Data: dt = imu_ticks x CONTROL_DT"]
    PD --> LU["Lift_Update"]
    LU --> CR["Collision_Update trong collision.c"]
    LU --> LL["Lift_Lock khi bị nhấc"]
    CR -->|"trả 1: va chạm"| LL
    LL --> MOL["Motion_OnLifted trong pid.c"]
    LU --> MOP["Motion_OnPlaced trong pid.c, khi xác nhận đặt xuống"]
```

### 4.3 Trong luồng chính

```mermaid
flowchart TD
    W["while 1"] --> MMU["ModeManager_Update"]
    MMU --> BZ["Buzzer_Update"]
    MMU --> UI["UI_Pressed: adc_value 1"]
    MMU --> SEL["Select_Mode, Check_Mode"]
    SEL --> FLD["Flash_LoadMap"]
    SEL --> IMP["Maze_ImportMap, Maze_HasPath"]
    MMU --> ST["State_Start: MPU6500_ZeroGyroZ_Start, Poll"]
    ST --> SM["Start_Mode1, Start_Mode2, Start_Mode3"]
    MMU --> STEP["Maze_Step"]
    STEP --> DEC["State_DecidePath"]
    STEP --> MVS["State_MoveStraight"]
    STEP --> TRN["State_Turn"]
    STEP --> ALN["State_Align"]
    MVS --> REP["Straight_SenseCell, Straight_Replan"]
    REP --> CHN["Straight_ChainTurn: Move_Straight_ChainTurn"]
    REP --> SLW["Straight_SetSlow: Move_Straight_SetSlowPoint"]
    MMU --> SAV["Save_Map: Flash_SaveMap"]
    MMU --> SND["Maze_SendMap: UART_Print"]
    MMU --> REQ["Serve_MapRequest: UART_TryRead"]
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
| Encoder trái | TIM3 | PB4 / PB5 | `TIM_ENCODERMODE_TI1`, ARR 65535, `IC1Filter` 15, `IC2Filter` 0 |
| Encoder phải | TIM2 | PA0 / PA1 | `TIM_ENCODERMODE_TI1`, ARR 65535 (đếm như 16 bit), `IC1Filter` 15, `IC2Filter` 0 |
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
- Bộ đệm lớn tĩnh trong RAM (theo khai báo): `spin_rec` (3000 × 12 byte), `pid_log` (1000 × 12 byte),
  `imu_temp_log` (600 × 24 byte), `cv_log` (600 × 18 byte), `maze_map` / `maze_dist` / `bfs_queue`. Với
  `--gc-sections`, bộ đệm của hàm test không được gọi có thể bị linker bỏ.

## 6. Biến dùng chung giữa ngắt và luồng chính

| Biến (file) | Bên ghi | Bên đọc | Cách bảo vệ trong code |
| :--- | :--- | :--- | :--- |
| `motion_mode`, `motion_result`, `heading_target`, `move_start_mm`, `move_target_mm`, `move_speed_mms` (pid.c) | API luồng chính khi bắt đầu lệnh; `Motion_Update` trong ngắt | Cả hai | `Motion_Start` ghi `motion_mode` **sau cùng**; `Motor_SetSpeed` / `Motor_Stop` ghi `motion_mode = MOTION_IDLE` **trước** khi ghi vận tốc; `Move_Straight_ChainTurn` đổi chế độ trong vùng tắt ngắt |
| `move_slow_mm`, `move_slow_v` (pid.c) | `Move_Straight_SetSlowPoint` (luồng chính), `Curve_ChainExit` / `Straight_Prepare` | `Motion_Update` | Ghi cặp trong vùng `__disable_irq()` |
| `target_speed_*`, `motor_pid_enable` (pid.c) | `Motor_SetSpeed`, `Motor_Stop`, `Motion_Update` | `Motor_Speed_Control`, `Lift_Update` (điều kiện xét va chạm), `Check_Robot_Picked_Up` | Thứ tự ghi như trên |
| `dist_*_mm`, `speed_*_mms`, `ref_speed_*`, `pwm_*`, `odo_*_mm` (pid.c) | Ngắt TIM9 | Luồng chính (`Move_Straight_Traveled`, `Still_Holding`, `HW_Speed`), callback I2C | `Move_Straight_Traveled` tắt ngắt để đọc 2 bánh cùng chu kỳ; các chỗ khác đọc float 32 bit đơn lẻ |
| `cv_exits` (pid.c) | `Curve_ChainExit` trong ngắt | `Motion_CurveExits` (luồng chính) | Biến 8 bit `volatile` |
| `yaw_angle`, `yaw_rate_dps`, `imu_raw[]`, `imu_sample_count` (mpu6500.c) | Callback I2C; `Wall_SetHeading` (ngắt TIM9) ghi `yaw_angle` | `pid.c`, luồng chính | Cùng mức ưu tiên ngắt; `print_mpu6500` tắt ngắt khi chụp số |
| `gyro_z_offset` (mpu6500.c) | Callback I2C (bám bias khi đứng yên), `MPU6500_ZeroGyroZ_Poll` (luồng chính), `Wall_ZeroTick` (ngắt) | Callback I2C | Ghi 1 float 32 bit |
| `robot_lifted`, `imu_state` (mpu6500.c) | `Lift_Lock` (callback I2C hoặc ngắt TIM9 qua `MPU6500_ForceLifted`), `Lift_Update` khi đặt xuống, `MPU6500_Setup` | Mọi module | Biến 8 bit `volatile` |
| `adc_value[4]` (adc.c) | DMA2 | `IR_Tick` (ngắt), `UI_Pressed`, `print_LED`, `State_Start` (luồng chính), `Gyro_Spin_Calibrate` | `volatile`, DMA ghi liên tục |
| `mm_state` (mode_manager.c) | Luồng chính | `Check_Robot_Picked_Up` (ngắt) | `volatile` |

## 7. Ràng buộc khi bảo trì

- `version1.ioc` là nguồn gốc cấu hình chân / clock / DMA / NVIC. Không sửa tay code ngoài khối `USER CODE` trong các
  file CubeMX sinh ra; không bật tùy chọn sinh cặp `.c/.h` cho từng ngoại vi (sẽ sinh `Core/Src/adc.c` đè lên module IR).
- Thứ tự khởi động `ADC_IR_Start()` (DMA trước TIM4) và bật TIM9 sau `Motor_Init()` là có chủ ý (xem
  [business-flows.md](business-flows.md)).
- Luồng chính phải quay vòng nhanh khi xe đang chạy: quyết định cua cong được đưa ra ở điểm đọc tường, chỉ khoảng
  8 mm trước đầu cung (xem [business-flows.md](business-flows.md), mục 5). Không thêm `HAL_Delay` hoặc in UART vào
  vòng lặp khi đang chạy.
- Chỉ ghi Flash khi xe đứng yên và đã phanh (xem [storage-flash.md](storage-flash.md)).
