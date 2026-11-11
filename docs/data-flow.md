# Luồng dữ liệu

Tài liệu truy vết dữ liệu từ nguồn (cảm biến, người dùng, máy tính) qua các bước xử lý tới đích (động cơ, còi/LED, UART,
Flash). Mỗi luồng ghi rõ hàm, file, điểm chuyển giữa ngắt và luồng chính, cách xử lý lỗi. Các hàm được mô tả chi tiết ở
[function-reference.md](function-reference.md).

## 1. Phân loại dữ liệu

| Loại | Dữ liệu | Nơi chứa |
| :--- | :--- | :--- |
| Đầu vào | Điện áp 4 mắt IR; số đếm 2 encoder; 14 byte thanh ghi MPU6500; ký tự UART từ máy tính; bàn tay che mắt IR trái | `adc_value[4]`, `TIM3->CNT`, `TIM2->CNT`, `imu_rx_buffer[14]`, `USART1->DR` |
| Trung gian | IR đã lọc / quy đổi; tốc độ, quãng đường, odometry; góc yaw, cờ đứng yên, cờ bị nhấc; vận tốc đặt; bản đồ và khoảng cách flood fill; ô và hướng hiện tại của xe | `ir_filt[]`, `speed_*_mms`, `dist_*_mm`, `odo_*_mm`, `yaw_angle`, `imu_still`, `robot_lifted`, `target_speed_*`, `ref_speed_*`, `maze_map`, `maze_dist`, `rob_x/rob_y/rob_h` |
| Đầu ra | Duty PWM 2 động cơ; mức chân còi / LED; dòng chữ và khối bản đồ qua UART; báo cáo test qua USB | `TIM1->CCR2/CCR3`, `TIM5->CCR4/CCR3`, PB8 / PB14 / PB15, USART1, USB CDC |
| Trạng thái lưu bền | Bản đồ, ô / hướng cuối, giai đoạn, số vòng, lý do lưu, cờ | Flash sector 7, cấu trúc `FlashMapData` |
| Trạng thái RAM (mất khi tắt nguồn) | Trạng thái Mode Manager, trạng thái giải mê cung, chế độ chuyển động | `mm_state`, `maze_state`, `motion_mode` |

## 2. Sơ đồ tổng quan

```mermaid
flowchart LR
    subgraph IN["Nguồn dữ liệu"]
        S1["Mắt IR: ADC1 + DMA2"]
        S2["Encoder: TIM3, TIM2"]
        S3["MPU6500: I2C1 + DMA1"]
        S4["Tay che mắt IR trái"]
        S5["Máy tính: ký tự M qua HC-05"]
    end

    subgraph ISR["Ngắt TIM9 2 ms và callback I2C"]
        P1["IR_Tick: trung vị 3 + lọc thông thấp"]
        P2["Motor_Speed_Control: tốc độ, quãng đường, odometry"]
        P3["MPU6500_Process_Data: pitch roll, đứng yên, yaw"]
        P4["Lift_Update, Collision_Update, Check_Robot_Picked_Up"]
        P5["Motion_Update: vòng ngoài"]
        P6["Ramp + Wheel_PID"]
    end

    subgraph MAIN["Luồng chính"]
        M1["ModeManager_Update"]
        M2["Maze_Step: bản đồ, flood fill, kế hoạch"]
    end

    subgraph OUT["Đích"]
        O1["PWM: TIM1, TIM5"]
        O2["Còi PB8, LED PB15"]
        O3["UART: chữ, khối bản đồ"]
        O4["Flash sector 7"]
    end

    S1 --> P1
    S2 --> P2
    S3 --> P3
    P3 --> P4
    P2 --> P4
    P1 --> P5
    P2 --> P5
    P3 --> P5
    P5 --> P6
    P6 --> O1
    P1 --> M2
    P2 --> M2
    M2 --> P5
    P4 --> M1
    S4 --> M1
    S5 --> M1
    M1 --> M2
    M1 --> O2
    P4 --> O2
    M1 --> O3
    M2 --> O3
    M1 --> O4
    O4 --> M1
```

Điểm chuyển giữa ngắt và luồng chính:
- Luồng chính → ngắt: các hàm API của `pid.c` ghi đích chuyển động (`move_target_mm`, `heading_target`,
  `move_slow_*`, chế độ `motion_mode`). Ngắt đọc chúng mỗi 2 ms trong `Motion_Update`.
- Ngắt → luồng chính: `Motion_Status()`, `Move_Straight_Traveled()`, `Motion_CurveExits()`, `IR_*_Filt()`,
  `robot_lifted`, `imu_state`.

## 3. Luồng 1 – Cảm biến IR

```mermaid
flowchart TD
    A["Mắt thu PA4..PA7"] -->|"TIM4 CC4 kích mỗi ~200 us"| B["ADC1 quét 4 kênh 12 bit"]
    B -->|"DMA2 Stream0 vòng tròn"| C["adc_value: 0 FL, 1 L, 2 R, 3 FR"]
    C -->|"mỗi 2 ms trong ngắt"| D["IR_Tick: Median3 3 mẫu gần nhất"]
    D --> E["ir_filt += 0.3 x (trung vị - ir_filt)"]
    E --> F1["IR_FL_Filt = IR_FL_ToRef ir_filt 0"]
    E --> F2["IR_FR_Filt = ir_filt 3"]
    E --> F3["IR_L_Filt = IR_L_ToRef ir_filt 1"]
    E --> F4["IR_R_Filt = ir_filt 2"]
    F1 --> G["Motion_Update: front = max FL FR, front_rate"]
    F2 --> G
    F1 --> H["Hold_Update: căn vuông góc, r = FL - FR / FL + FR"]
    F2 --> H
    F3 --> I["Wall_CenterOffset, tránh tường bên, Curve_TurnSideWall"]
    F4 --> I
    F1 --> J["solving_maze: HW_FrontIR = trung bình FL FR"]
    F2 --> J
    F3 --> K["solving_maze: HW_LeftWall, HW_RightWall"]
    F4 --> K
    C --> L["mode_manager: UI_Pressed đọc adc_value 1 thô"]
    F1 --> M["mode_manager: Still_Holding so 4 kênh đã lọc"]
```

Các bước biến đổi:
1. **Lấy mẫu phần cứng.** TIM4 (PSC 0, ARR 12000) tạo sự kiện CC4 ~5 kHz. Mỗi sự kiện ADC1 quét IN4→IN7, DMA2 ghi đè
   4 phần tử `adc_value[]`. CPU không tham gia. `ADC_IR_Start()` bật DMA trước TIM4 để tránh lỗi tràn ADC (OVR) làm
   `adc_value[]` đứng im.
2. **Lọc** (`IR_Tick`, gọi trong `Motor_Speed_Control` mỗi 2 ms): mỗi kênh lấy trung vị của 3 mẫu gần nhất (loại 1 gai /
   1 mẫu tụt), rồi `ir_filt += IR_FILT_K × (trung vị − ir_filt)` với `IR_FILT_K` = 0,3 (hằng số thời gian ≈ 5,6 ms, cộng
   trễ trung vị ≈ 2 ms). Lần gọi đầu tiên điền đầy lịch sử bằng mẫu hiện tại.
3. **Quy đổi thang** khi đọc (`IR_*_Filt`, không lưu kết quả):
   - Mắt trước-trái: `IR_FL_ToRef()` — kẹp ở `IR_FL_SAT` (3800) rồi nội suy bảng 21 điểm `ir_fl_raw` → `ir_fl_ref`
     (thang IRFR). Ví dụ: thô 2175 → 1000; thô 3574 → 1595; thô ≥ 3800 → ~1870.
   - Mắt trái: `IR_L_ToRef()` — bảng 13 điểm `ir_l_raw` → `ir_l_ref` (thang IRR). Dưới điểm đầu (231) tính tỉ lệ
     `raw × 300 / 231`; trên điểm cuối kéo dài đoạn cuối, tối đa 4095.
   - Mắt trước-phải và mắt phải là thang chuẩn, trả nguyên giá trị đã lọc.
4. **Nơi dùng** (các ngưỡng đều theo thang chuẩn trừ khi ghi "thô"):

| Nơi dùng | Dữ liệu | Ngưỡng / công thức | Kết quả |
| :--- | :--- | :--- | :--- |
| `Motion_Update` (đi thẳng tới, cua) | `front` = max(FL, FR), `front_rate` (lọc 10 ms) | Dừng khi `front + max(front_rate,0) × 0,04 ≥ 1700` (`WALL_TARGET_IR`); giảm tốc từ `WALL_SLOW_IR` 500 | `MOTION_WALL` hoặc trần vận tốc `Wall_SpeedLimit` |
| Tránh tường bên (đi thẳng) | `IR_L_Filt`, `IR_R_Filt` | Phần vượt `WALL_SIDE_IR` 1200 × 0,1 độ, kẹp ±10° | Cộng vào lệnh lái |
| `Wall_CenterOffset` | L, R | Có tường trái khi L ≥ `IR_L_ToRef(130)` = 168; phải khi R ≥ 130; mốc tâm ô L0 = `IR_L_ToRef(240)` = 312, R0 = 280; tắt khi `front` > 600 | Góc lái thêm ≤ ±5° |
| `Hold_Update` (căn tường) | FL, FR | Có tường khi cả 2 mắt ≥ `WALL_PRESENT_IR` 600; lùi khi `front` > `WALL_STOP_IR` 2000 | Tiến / lùi / quay chỉnh / đặt lại hướng |
| `Curve_TurnSideWall` | mắt bên phía rẽ | Như `Wall_CenterOffset` (168 / 130) | Hủy cua (`MOTION_CURVE_BLOCKED`) |
| `Straight_SenseCell` (đang chạy) | `HW_LeftWall`, `HW_RightWall`, `HW_FrontIR` | Bên: như trên; trước: trung bình FL, FR > `MAZE_FRONT_FAR_IR` 120 | Ghi cạnh **chưa biết** vào bản đồ |
| `State_DecidePath` (đứng ở tâm ô) | `HW_FrontIR`, `HW_LeftWall`, `HW_RightWall` | Trước: > `MAZE_FRONT_NEAR_IR` 400, **ghi đè**; bên: ghi nếu chưa biết | Bản đồ |
| `UI_Pressed` | `adc_value[1]` **thô** | > 2000 liên tục 30 ms = nhấn; < 1500 = đã bỏ tay | Đếm số lần che |
| `Still_Holding` (tạm dừng) | 4 kênh đã lọc | Mỗi kênh không đổi quá max(25, 8 % giá trị chụp) | Đứng im hay chưa |
| `Check_Robot_Picked_Up` nhánh IR | FL, FR, L, R | Tắt (`PICKUP_IR_ENABLE` = 0) | — |

Xử lý lỗi: không có kiểm tra lỗi ADC/DMA ở runtime (không bật ngắt ADC). Mẫu nhiễu đơn lẻ bị trung vị loại; IRFL bão hòa
thì quy đổi kẹp ở giá trị cuối bảng (không còn thông tin khoảng cách).

## 4. Luồng 2 – IMU

```mermaid
flowchart TD
    A["Ngắt TIM9: MPU6500_Tick, imu_ticks++"] -->|"imu_ready = 1"| B["HAL_I2C_Mem_Read_DMA: 14 byte từ 0x3B"]
    B -->|"HAL từ chối"| B2["imu_read_fail++, chu kỳ sau thử lại"]
    B -->|"DMA xong"| C["HAL_I2C_MemRxCpltCallback: dt = imu_ticks x 0.002, imu_ticks = 0"]
    C --> D["MPU6500_Process_Data: ghép big-endian vào imu_raw 7"]
    D --> E["rate = (raw - offset) / 16.4 độ/s"]
    E --> F["pitch, roll: lọc bù tau 0.5 s"]
    E --> G["gz_avg 0.1 s, gz_dev 0.25 s, still_time"]
    G --> H{"imu_still?"}
    H -->|"có"| I["gyro_z_offset bám raw_gz, tau 2 s, yaw giữ nguyên"]
    H -->|"không"| J["yaw_angle += YAW_SIGN x rate_gz x dt"]
    E --> K["yaw_rate_dps = YAW_SIGN x rate_gz"]
    D --> L["Lift_Update: accel theo g, nghiêng, vz, tốc độ lật"]
    L --> M["Collision_Update: trung vị 3, trừ nền, gia tốc động ngang D, biến thiên J, vận tốc mất DV trong 40 ms"]
    L -->|"điều kiện nhấc đúng liên tục 200 ms"| N["Lift_Lock PICKED_UP"]
    M -->|"đủ cả 3 điều kiện trong cửa sổ, PID đang chạy"| N2["Lift_Lock CRASHED, collision_detected = 1"]
    N --> NODEO["robot_lifted = 1, LED PB15 tắt, Motion_OnLifted"]
    N2 --> NODEO
    L -->|"bị khóa và nằm yên 1 s, kiểm tra nhiễu và trôi"| P["offset 3 trục mới, lift_ref mới, yaw = 0, robot_lifted = 0, LED bật, Motion_OnPlaced"]
    J --> Q["Robot_Heading = yaw_scale x yaw_angle"]
    Q --> R["pid.c: PD giữ hướng, quay, cua, odometry"]
```

Các bước biến đổi:
1. **Kích đọc** (`MPU6500_Tick`, ngắt TIM9): tăng `imu_ticks`; nếu `imu_ready` thì `HAL_I2C_Mem_Read_DMA(0x3B, 14 byte)`.
   Nếu HAL trả lỗi (lần đọc trước chưa xong / bus kẹt) chỉ tăng `imu_read_fail`.
2. **Callback** (`HAL_I2C_MemRxCpltCallback`): `dt = imu_ticks × CONTROL_DT` — tính cả các chu kỳ bị lỡ, nên đọc lỗi
   không làm mất thời gian tích phân. Gọi `MPU6500_Process_Data(dt)`, tăng `imu_sample_count`.
3. **Đổi đơn vị**: gyro (±2000 °/s) chia 16,4 sau khi trừ `gyro_*_offset`; accel chia `ACCEL_LSB_PER_G` = 4096 (±8 g);
   nhiệt độ `raw / 333,87 + 21` (chỉ dùng khi in / test).
4. **Pitch / roll**: lọc bù, α = 0,5 / (0,5 + dt). Không dùng cho điều khiển.
5. **Đứng yên** (`imu_still`): cả 2 bánh |tốc độ| < 1 mm/s (`STILL_SPEED_MMS`, đọc từ `pid.c`), `gz_dev` < 0,2 °/s,
   |Gz| < 5 °/s; giữ đủ 0,25 s nếu |Gz| < 1 °/s, hoặc 2 s nếu 1–5 °/s.
6. **Yaw**: đứng yên → giữ `yaw_angle`, cho `gyro_z_offset` bám số thô với τ 2 s; đang chạy → cộng toàn bộ, không có
   ngưỡng chết. `YAW_SIGN` = −1 (chip lắp úp). `yaw_angle` không bao giờ bị quấn.
7. **Ghi khác vào yaw / offset**: `Wall_SetHeading` (căn tường xong, ngắt TIM9) đặt lại `yaw_angle`; `Wall_ZeroTick`,
   `MPU6500_ZeroGyroZ_Poll` đặt `gyro_z_offset`; đặt xuống sau khi bị nhấc đặt `yaw_angle` = 0.
8. **An toàn**: xem [business-flows.md](business-flows.md) mục 8 và [function-reference.md](function-reference.md)
   (`Lift_Update`, `Collision_Update`). Va chạm chỉ dùng số liệu gia tốc của MPU6500 (không encoder, không IR).

Đầu ra: `Robot_Heading()` (pid.c) = `yaw_scale × yaw_angle`; `heading_rate_f` = `yaw_rate_dps × yaw_scale` lọc 20 ms cho
khâu D; `robot_lifted` khóa động cơ ở 3 chỗ (`Motor_SetPWM` ép 0, `Motor_SetSpeed` gọi `Motor_Stop`, `Motion_Start`
từ chối).

Xử lý lỗi: `HAL_I2C_ErrorCallback` chỉ đếm `imu_i2c_errors`; HAL tự hủy lần đọc, chu kỳ sau đọc lại. Gia tốc |a| < 0,2 g
(rơi tự do / đọc hỏng) thì `Lift_Update` bỏ qua mẫu.

## 5. Luồng 3 – Encoder, vòng ngoài, PID, PWM

```mermaid
flowchart TD
    A["TIM3 CNT trái, TIM2 CNT phải"] -->|"Motor_Speed_Tick"| B["delta = int16 của uint16 curr - prev"]
    B -->|"Motor_Speed_Control"| C["raw = delta x MM_PER_COUNT / 0.002 mm/s"]
    C --> D["speed_mms += 0.3 x (raw - speed_mms)"]
    C --> E["dist_mm += raw x 0.002, không lọc"]
    E --> F["odo_x, odo_y += quãng tâm x cos sin Robot_Heading"]
    G["Đích từ luồng chính: move_target_mm, move_speed_mms, move_slow, heading_target, motion_mode"] --> H["Motion_Update"]
    E --> H
    D --> H
    I["Robot_Heading, heading_rate_f"] --> H
    J["IR đã lọc"] --> H
    H -->|"v mm/s, w độ/s"| K["dv = w x pi/180 x 76/2"]
    K --> L["target_speed_left = v - dv, target_speed_right = v + dv"]
    L --> M["Ramp: đổi tối đa 2000 x 0.002 = 4 mm/s mỗi chu kỳ"]
    M --> N["ref_speed_left, ref_speed_right"]
    N --> NODEO["Wheel_PID: ref = 0 thì reset và ra 0"]
    D --> NODEO
    NODEO --> P["PID_Compute: FF = Ks dấu ref + Kf ref + Ka dref/dt, + Kp e + I"]
    P --> Q["Kẹp +-2999, anti-windup có điều kiện"]
    Q --> R["Motor_SetPWM: bị nhấc thì ép 0"]
    R --> S["Motor_Write: duty >= 0: IN2 CCR = 3000, IN1 CCR = 3000 - duty"]
    S --> T["TIM1 CCR2 CCR3, TIM5 CCR4 CCR3"]
```

Các bước biến đổi:
1. **Đếm xung**: `delta = (int16_t)(curr − prev)` trên số đếm 16 bit, đúng cả khi tràn. Encoder ở chế độ TI1 (700 xung /
   vòng bánh theo `ENCODER_CPR`).
2. **Tốc độ / quãng đường**: `raw = ENC_SIGN × delta × MM_PER_COUNT / 0,002` với `MM_PER_COUNT_L` = π × 29,24 / 700 ≈
   0,1312 mm, `MM_PER_COUNT_R` = π × 29,03 / 700 ≈ 0,1303 mm. Tốc độ lọc α = 0,3 (`SPEED_LPF_ALPHA`). Quãng đường cộng
   từ tốc độ **chưa lọc** (đúng bằng số xung × mm/xung). Odometry dùng quãng đường tâm × hướng gyro.
3. **Vòng ngoài** (`Motion_Update`, chỉ khi `motion_mode` ≠ IDLE) tạo v (tiến) và w (quay). Chi tiết từng chế độ:
   [function-reference.md](function-reference.md) mục `Motion_Update`, `Curve_Update`, `Hold_Update`. Khi đi thẳng:
   - v = √(2 × 1000 × quãng còn lại), tối đa `move_speed_mms`;
   - điểm hãm (nếu có): v ≤ √(v_slow² + 2 × 1000 × max(s_slow − quãng đã đi, 0));
   - trần sức động cơ `Straight_SpeedCeiling` và trần trước tường `Wall_SpeedLimit`;
   - w = 20 × lệch hướng − 0,5 × tốc độ quay đã lọc + lái tránh tường bên + lái cân giữa ô, kẹp ±90 °/s.
4. **Tách 2 bánh**: dv = w × π/180 × `TRACK_WIDTH_MM`/2 (76/2). Đi thẳng và cua không kẹp theo `MAX_SPEED_MMS`; quay tại
   chỗ / đứng giữ hướng kẹp ±600 mm/s.
5. **Ramp + PID** (chỉ khi `motor_pid_enable` = 1): `ref_speed` tiến về `target_speed` tối đa 4 mm/s mỗi chu kỳ. PID mỗi
   bánh: Ks 80 / 85, Kf 4,98 / 5,12, Ka 0,174 / 0,176, Kp 5, Ki 150, Kd 0 (trái / phải). `ref` = 0 → reset PID, xuất 0
   (phanh). Khi `motor_pid_enable` = 0: phanh đúng 1 lần lúc vừa tắt, sau đó không ghi PWM (cho phép test PWM tay).
6. **PWM**: `Motor_Write` giữ một chân ở 100 % và băm chân kia: duty ≥ 0 → IN2 = 100 %, IN1 ở mức thấp trong |duty| /
   3000 chu kỳ (chạy tới / phanh xen kẽ); duty < 0 đối xứng; duty 0 → cả 2 chân 100 % (phanh). Nếu `motor_hw_ok` = 0
   (PB0 / PA3 chưa ở chế độ PWM) thì ghi 0 cả 2 kênh (thả trôi).

Trạng thái hoàn thành: đã tới đích (|quãng còn lại| < 2 mm hoặc |lệch góc| < 1° khi quay) **và** cả 2 bánh < 10 mm/s
liên tục 60 ms → `motion_mode` = IDLE, `motion_result` = `MOTION_OK` (hoặc `MOTION_CURVE_BLOCKED`). Luồng chính đọc qua
`Motion_Status()`.

Xử lý lỗi trong luồng này:
- |lệch hướng| > `motion_abort_deg` (|góc quay| + 30° khi quay tại chỗ, 30° khi cua) → `MOTION_ABORT`, vận tốc đặt 0.
  Không xét ở HOLD và (từ 25/10/2026) ở đi thẳng.
- Bị nhấc trong lúc còn lệnh → `Motion_OnLifted()`: `motion_result` = `MOTION_LIFTED`, `Motor_Stop()`.
- `Motion_Start` từ chối khi `motor_hw_ok` = 0 hoặc `imu_ready` = 0 (`MOTION_NOT_READY`) hoặc đang bị nhấc
  (`MOTION_LIFTED`).

## 6. Luồng 4 – Bản đồ và quyết định đường đi

```mermaid
flowchart TD
    A["Ngắt: quãng đã đi"] -->|"Move_Straight_Traveled"| B["State_MoveStraight"]
    B -->|"quãng >= k x 180 - 90"| C["Straight_SenseCell k: đọc trái, phải, trước xa"]
    C -->|"Map_SetEdge force = false"| D["maze_map: bit tường + bit đã biết, ghi cả 2 phía cạnh"]
    D --> E["Straight_Replan k: Flood_Fill theo giai đoạn"]
    E --> F["maze_dist: số ô tới đích"]
    F --> G["Plan_BestDir từ ô k, hướng st_h"]
    G -->|"đi thẳng"| H["Plan_StraightCells: đích = k + m ô, Move_Straight_SetTarget"]
    G -->|"rẽ trái / phải"| I["Straight_ChainTurn: Move_Straight_ChainTurn"]
    G -->|"quay đầu / ô đích / không kịp cua"| J["Đích = ô k, xe dừng ở tâm ô k"]
    H --> K["Straight_SetSlow: điểm hãm về tốc độ vào cua"]
    J --> K
    I -->|"ngắt ra khỏi cung, cv_exits++"| L["Straight_FromCorner: đoạn thẳng mới từ ô góc"]
    L --> K
    J -->|"Motion_Status DONE / WALL"| M["Straight_Finish: làm tròn ô, DECIDE_PATH"]
    M --> N["State_DecidePath: đọc tường lúc đứng yên, chọn hướng"]
    N --> D
```

Cấu trúc dữ liệu bản đồ (`maze_map[x][y]`, 1 byte / ô, cũng là định dạng lưu Flash và gửi máy tính):

| Bit | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| Ý nghĩa | Tường Bắc | Tường Đông | Tường Nam | Tường Tây | Đã biết Bắc | Đã biết Đông | Đã biết Nam | Đã biết Tây |

- `Map_SetEdge(x, y, d, wall, force)` ghi cạnh ở cả 2 ô kề (ô bên kia hướng ngược lại). `force` = false: chỉ ghi khi
  cạnh chưa biết.
- `Map_Init` (gọi trong `Maze_Init`): xóa bản đồ, đặt biên ngoài là tường đã biết, ô (0,0) có tường Đông
  (`MAZE_START_EAST_WALL` = 1).
- Bit tường chỉ có nghĩa khi bit "đã biết" tương ứng = 1; code chỉ bật bit tường cùng lúc với bit đã biết, nên cạnh chưa
  biết luôn có bit tường = 0.
- Ví dụ: ô (0,0) ngay sau `Map_Init` có tường Đông, Nam, Tây đã biết, cạnh Bắc chưa biết → byte `0xEE`
  (tường `0x0E` + đã biết `0xE0`). Nếu sau đó đọc được cạnh Bắc mở, byte thành `0xFE`.

Quy tắc ghi / đè:

| Thời điểm | Hàm | Cạnh | `force` |
| :--- | :--- | :--- | :--- |
| Đang chạy, tới điểm đọc ô k (trục cách tâm ô k 90 mm) | `Straight_SenseCell` | trái, phải, trước của ô k | false |
| Đứng ở tâm ô (DECIDE) | `State_DecidePath` | trước (ngưỡng gần 400) | **true** |
| Đứng ở tâm ô (DECIDE) | `State_DecidePath` | trái, phải | false |
| Xe bị IR trước dừng sớm (`MOTION_STATUS_WALL`) | `Straight_Finish`, `Curve_Finish` | trước của ô làm tròn được | **true** |
| Vừa ra khỏi cung | `Straight_FromCorner` | phía rẽ của ô góc = mở | false |
| Cua bị chặn | `Curve_Finish` | phía rẽ của ô góc = tường | false |
| Nạp từ Flash | `Maze_ImportMap` | toàn bộ (sau khi kiểm tra nhất quán) | — |

Flood fill (`Flood_Fill(ph, optimistic)`): mọi ô đích của giai đoạn vào hàng đợi với khoảng cách 0 (4 ô tâm (7..8, 7..8),
hoặc ô (0,0) khi đang về); lan qua cạnh `Map_CanPass` (cạnh đã biết mở, hoặc cạnh chưa biết nếu `optimistic`). Khám phá
(`SEARCH_GOAL`, `SEARCH_START`) dùng optimistic = true; chạy nhanh và quay về dùng false.

Vị trí xe trong bản đồ (`rob_x`, `rob_y`, `rob_h`) chỉ được cập nhật ở các mốc: kết thúc đoạn thẳng (`Straight_SetPosition`
làm tròn quãng đã đi tới tâm ô gần nhất, không quá đích đoạn), ra khỏi cung (`Straight_FromCorner` = ô góc, hướng mới),
cua dừng giữa chừng (`Curve_SetPosition`), quay tại chỗ xong (`rob_h` = hướng mới), tạm dừng (`Maze_Pause`).

## 7. Luồng 5 – Lưu và nạp bản đồ Flash

```mermaid
flowchart TD
    A["Mốc lưu: MODE 3 bắt đầu, chạm đích lúc dò, dò xong, bị nhấc, lỗi lúc chạy"] --> B["Save_Map reason: Motor_Stop"]
    B --> C["Maze_ExportMap vào mm_rec.maze_map"]
    C --> D["Maze_GetPose, Maze_GetPhase, stats.rounds, reason"]
    D --> E["flags = HAS_PATH nếu Maze_HasPath, EXPLORED nếu Maze_IsExplored"]
    E --> F["Flash_SaveMap: Scan, điền magic, version, size, sequence, CRC-32"]
    F --> G["Ghi 70 word vào ô trống kế tiếp, xóa sector nếu đầy"]
    G --> H["Đọc lại so sánh, trả FlashResult"]
    H --> I["UART: LUU FLASH ... -> OK / LOI"]
    J["Chọn MODE 1 hoặc 2: Check_Mode"] --> K["Flash_LoadMap: bản hợp lệ mới nhất"]
    K -->|"FLASH_EMPTY"| L["Từ chối chế độ, 3 bíp lỗi"]
    K -->|"FLASH_OK"| M["Maze_ImportMap: kiểm tra biên + 2 phía cạnh"]
    M -->|"không nhất quán"| L
    M -->|"hợp lệ"| N["maze_map trong RAM = bản đồ Flash"]
```

Chi tiết cấu trúc bản ghi và thuật toán ghi nối tiếp: [storage-flash.md](storage-flash.md).

## 8. Luồng 6 – Gửi bản đồ lên máy tính

```mermaid
flowchart LR
    A["Mốc gửi: dò xong, về tới xuất phát, lỗi lúc chạy, máy tính gửi 1 ký tự khi IDLE"] --> B["Maze_SendMap"]
    B --> C["UART_Print từng dòng, 9600 baud"]
    C --> D["HC-05 Bluetooth"]
    D --> E["maze_viewer.py SerialWorker: tách dòng bắt đầu bằng #"]
    E --> F["parse_dump: so tổng byte với dòng MAZE_END"]
    F -->|"đúng"| G["evt_q: map, vẽ, lưu maze/logs"]
    F -->|"sai"| H["Gửi lại M"]
```

Định dạng khối (sinh bởi `Maze_SendMap`, không dùng stdio):

```text
#MAZE_BEGIN 16
#STATE <maze_state> <maze_phase> <rounds>
#ROBOT <rob_x> <rob_y> <rob_h>
#STATS <straights> <cells> <turns90> <uturns> <extends> <shortens> <wall_stops> <run_cells>
#ROW 15 <32 ký tự hex = 16 byte ô x = 0..15>
...
#ROW 0 <32 ký tự hex>
#MAZE_END <tổng 256 byte ô, mod 65536>
```

- Mỗi dòng kết thúc `\r\n`. Dòng `#ROW` là 32 ký tự hex liền nhau (không có dấu cách), x tăng từ trái sang phải.
- Kích thước khối ~800 byte; ở 9600 baud (10 bit / byte) gửi mất khoảng 0,8–1 s, luồng chính bị chặn trong lúc đó (chỉ
  gọi khi xe đứng yên).
- Phía máy tính (`maze/maze_viewer.py`): gửi `M` mỗi 3 s (`REQUEST_EVERY_S`) cho tới khi nhận được khối có tổng đúng;
  khối sai thì xin lại ngay; ghi cổng có `write_timeout` 1 s, quá thời gian coi là mất kết nối và thử mở lại sau 3 s
  (`RETRY_S`) nếu bật tự nối lại.
- Phía xe chỉ phục vụ yêu cầu ở `STATE_IDLE` (`Serve_MapRequest` → `UART_TryRead`). Ký tự gửi tới lúc xe đang chạy nằm
  lại trong thanh ghi USART (có thể kèm cờ tràn) và được đọc khi xe về IDLE.

## 9. Luồng 7 – Giao diện người dùng trên xe

| Hướng | Dữ liệu | Hàm |
| :--- | :--- | :--- |
| Vào | Che tay mắt IR trái: `adc_value[1]` > 2000 liên tục 30 ms, phải bỏ tay (< 1500) trước lần sau | `UI_Pressed` |
| Ra | Mỗi lần che: 1 tiếng 250 ms, các tiếng cách nhau ≥ 300 ms (dồn hàng nếu che nhanh) | `Beep_Press`, `Beep_PressDue` |
| Ra | MODE 3 hợp lệ: 1 tiếng 1000 ms; MODE 2 tới đích: 250 – nghỉ 500 – 250 ms; lỗi: 3 tiếng 250 ms cách 150 ms | `Buzzer_PlayAfter`, `Buzzer_Update` |
| Ra | LED PB15: sáng = xe trên sàn, tắt = bị khóa an toàn; LED PB14: kết quả `MPU6500_Setup` | `Lift_Lock`, `Lift_Update`, `MPU6500_Setup`, `main` |
| Ra | Dòng chữ UART (không dấu): "SAN SANG...", "Che N lan: MODE ...", "LUU FLASH ...", "TAM DUNG ...", "CHAY TIEP", "LOI: ..." | `mode_manager.c` |
