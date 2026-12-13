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
| Trạng thái RAM (mất khi tắt nguồn) | Ngữ cảnh HSM duy nhất (`state`, `goal`, `cmd_flags`, `event_flags`, `fault_flags`, `feature_flags`, `last_motion_result`, `chain_status`), vòng đệm vết cờ (`trace_buf[128]`), hồ sơ tốc độ `mp_sel`, sửa hệ hướng `wall_frame_*` / `wf_pending_deg`, đồng bộ cột `post_edge_*`, cờ giữa ô `wall_center_in_cell`, bảng Dijkstra 3D `w_cost/w_best_dir/w_run_len/w_end_dir`, cờ hãm `straight_in_brake` / `straight_hit`, hành động giải mê cung, báo cáo `#STATE`, chế độ chuyển động | `g_robot`, `trace_buf`, `mp_sel`, `wall_frame_fixes`, `post_edge_fixes`, `wall_center_in_cell`, `w_cost`, `act`, `maze_report`, `motion.mode` (`pid.c`), `motor_output_enable` |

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

    subgraph ISR["Ngắt TIM9 2 ms (Robot_ISR_2ms_Update) và callback I2C"]
        P1["IR_Tick + quy đổi mm (IR_L_MM, IR_R_MM, IR_F_MM)"]
        P2["Motor_Sensors_Tick: tốc độ, quãng đường, odometry"]
        P3["MPU6500_Process_Data: pitch roll, đứng yên, yaw"]
        P4["Lift_Update (LIFT_GATE_*), Collision_Update, MM_EncSlip_ISR, MM_UI_Debounce_ISR"]
        P4B["Robot_DecideNextState: HSM single-arbiter, Motion_Load*, Trace_Log"]
        P5["Motion_PID_Step_2ms: Motion_Update (Straight/Wall_Frame/Wall_Avoid/Curve/Hold/Back) + Stop_Profile"]
        P6["Ramp theo MotionProfile + Wheel_PID (Ks_rev) + FF quay, hoặc Motion_BrakeHold"]
    end

    subgraph MAIN["Luồng chính (Robot_MainExecute)"]
        M1["Điều phối HSM: còi, validate mode, Trace_Dump, Flash, UART"]
        M2["solving_maze: hook Maze_*, Motion_SetProfile, bản đồ, flood fill, kế hoạch"]
    end

    subgraph OUT["Đích"]
        O1["PWM: TIM1, TIM5"]
        O2["Còi PB8, LED PB15"]
        O3["UART: chữ, vết cờ #TRACE_*, khối bản đồ"]
        O4["Flash sector 7"]
    end

    S1 --> P1
    S2 --> P2
    S3 --> P3
    P3 --> P4
    P2 --> P4
    P4 --> P4B
    S4 --> P4
    P1 --> P5
    P2 --> P5
    P3 --> P5
    P4B --> P5
    P5 --> P6
    P6 --> O1
    P1 --> M2
    P2 --> M2
    M2 --> M1
    M1 --> P4B
    P4B --> M1
    S5 --> M1
    M1 --> O2
    P4 --> O2
    M1 --> O3
    M2 --> O3
    M1 --> O4
    O4 --> M1
```

Điểm chuyển giữa ngắt và luồng chính (từ 30/11/2026 trong cấu hình `APP_MAZE = 1`):
- Luồng chính → ngắt: qua `Robot_SubmitMotionCmd` / `Robot_SetCmd` điền `g_robot.goal` rồi bật bit `CMD_REQ_*` (`cmd_flags`
  ghi sau cùng); `Robot_SetFeature` bật/tắt cờ 32-bit `feature_flags`. Ngắt `Robot_DecideNextState` đọc lệnh và gọi
  `Motion_Load*` / `Motion_UpdateStraight` / `Motion_ChainCurve` của `pid.c`.
- Ngắt → luồng chính: `g_robot.state`, `last_motion_result`, `chain_status`, `fault_flags`, `Move_Straight_Traveled()`,
  `Motion_CurveExits()`, `IR_*_Filt()`, `robot_lifted`, `imu_state`.

## 3. Luồng 1 – Cảm biến IR

```mermaid
flowchart TD
    A["Mắt thu PA4..PA7"] -->|"TIM4 CC4 kích mỗi ~200 us"| B["ADC1 quét 4 kênh 12 bit"]
    B -->|"DMA2 Stream0 vòng tròn"| B2["adc_dma: 10 lượt x 4 kênh (2 ms)"]
    B2 -->|"mỗi 2 ms trong ngắt"| D["IR_Tick: trung bình 10 mẫu bỏ max, min"]
    D --> C["adc_value: 0 FL, 1 L, 2 R, 3 FR (chưa IIR)"]
    C --> E["ir_filt += 0.6 x (adc_value - ir_filt)"]
    E --> F1["IR_FL_Filt = IR_FL_ToRef ir_filt 0"]
    E --> F2["IR_FR_Filt = ir_filt 3"]
    E --> F3["IR_L_Filt = IR_L_ToRef ir_filt 1; IR_L_MM từ ir_filt 1"]
    E --> F4["IR_R_Filt = ir_filt 2; IR_R_MM từ ir_filt 2"]
    F1 --> G["Motion_Update: front_mm = min(IR_FL_MM, IR_FR_MM), front_appr (12/12/2026, mm mũi - tường)"]
    F2 --> G
    F1 --> H["Hold_Update: căn vuông góc (tắt trong mê cung từ 01/12), khoảng cách theo mm, r = (FL - FR) / (FL + FR) thang IRFR"]
    F2 --> H
    F3 --> I["Mắt bên theo mm: Wall_CenterOffset, Wall_Avoid, Wall_FrameUpdate, SideWallHold_Update, PostEdge (trung vị thô), Curve_TurnSideWall"]
    F4 --> I
    F1 --> J["solving_maze: HW_FrontMM = IR_F_RawToMM(trung bình FL FR thang IRFR)"]
    F2 --> J
    F3 --> K["solving_maze: HW_SideWallHold (vách ô k đã chốt), dự phòng HW_Left/RightWallMed; HW_LeftWall, HW_RightWall (<= 80 mm) ở Decide"]
    F4 --> K
    C --> L["mode_manager: MM_UI_Debounce_ISR & MM_HandOnLeftEye đọc adc_value 1 thô (>3300/<2700)"]
    F1 --> M["mode_manager: MM_Still_Holding_ISR so 4 kênh đã lọc"]
```

Các bước biến đổi:
1. **Lấy mẫu phần cứng.** TIM4 (PSC 0, ARR 12000) tạo sự kiện CC4 ~5 kHz. Mỗi sự kiện ADC1 quét IN4→IN7, DMA2 ghi vòng
   vào `adc_dma[ADC_IR_OVS_N × 4]` (`ADC_IR_OVS_N` = 10 lượt = 2 ms; 13/12/2026, trước chỉ 4 ô `adc_value[]` mẫu sau đè
   mẫu trước). CPU không tham gia. `ADC_IR_Start()` bật DMA trước TIM4 để tránh lỗi tràn ADC (OVR) làm vùng DMA đứng im.
2. **Lọc** (`IR_Tick`, gọi trong `Motor_Sensors_Tick` / `Motor_Speed_Control` mỗi 2 ms; 13/12/2026): mỗi kênh lấy trung
   bình 10 mẫu của khối 2 ms, bỏ mẫu lớn nhất và nhỏ nhất (chặn gai / mẫu tụt về 0) → `adc_value[]` (trễ ~1 ms), rồi
   `ir_filt += IR_FILT_K × (adc_value − ir_filt)` với `IR_FILT_K` = **0,6** (~1,3 ms). Trễ tổng cả mắt thu ~2,5–3 ms
   (trước: trung vị 3 mẫu + `IR_FILT_K` 0,3, ~7–8 ms); nhiễu trắng còn ~0,22 lần 1 mẫu. Chưa đo nhiễu / trễ trên xe thật.
   Lần gọi đầu tiên gán thẳng `ir_filt` = trung bình khối.
3. **Quy đổi thang chuẩn & khoảng cách mm** khi đọc (`IR_*_Filt`, `IR_*_MM`, không lưu kết quả):
   - **Mắt trước-trái → thang IRFR**: `IR_FL_ToRef()` kẹp ở `IR_FL_SAT` (**3850**), đổi ra mm theo bảng `ir_front_fl` rồi ra IR theo bảng `ir_front_fr` cùng khoảng cách (03/12/2026; bỏ bảng 17 điểm FL → FR cũ).
   - **Mắt trái → thang IRR**: `IR_L_ToRef()` đổi IRL → mm theo bảng trái rồi mm → IRR theo bảng phải (2 bảng khác lưới; xa hơn bảng tính IR ~ 1/d²). Chỉ dùng để in cột `Lq` trong `print_LED`.
   - **Mắt trước-phải và mắt phải** là thang chuẩn, trả nguyên giá trị đã lọc.
   - **Đổi mắt bên ra khoảng cách mép thân – tường (mm)**: `IR_L_MM()` / `IR_R_MM()` (`IR_L_RawToMM` / `IR_R_RawToMM` trên `ir_filt[1]` / `ir_filt[2]`) nội suy ngược trong bảng riêng mỗi mắt (nhập lại 12/12/2026): trái `ir_side_l` 19 điểm `100…10 mm`, phải `ir_side_r` 23 điểm `120…10 mm`, bước `5 mm`; gần hơn điểm cuối trả `IR_SIDE_NEAR_MM` (**10,0f**); xa hơn điểm đầu (`raw <= ir[0]`) ngoại suy `mm[0] × √(ir[0] / raw)` và kẹp ở `IR_SIDE_FAR_MM` (**250,0f**).
   - **Mắt bên không qua IIR** (12/12/2026, đổi nguồn 13/12/2026): `IR_L_MedRaw()` / `IR_R_MedRaw()` trả `adc_value[1]` / `[2]` (trung bình khối 2 ms, chưa lọc thông thấp; tên hàm giữ từ thời trung vị 3 mẫu), `IR_L_MedMM()` / `IR_R_MedMM()` đổi ra mm. Dùng cho cửa sổ vách bên `SideWallHold_Update` và dự phòng đọc vách của bộ giải (`HW_Left/RightWallMed`). `PostEdge_Update` đọc `adc_value[]` và tự lấy trung vị 3 mẫu (trễ ~3 ms, bù bằng `POST_EDGE_IR_DELAY_S`).
   - **Đổi mắt trước ra khoảng cách mũi xe – tường (mm)**: mỗi mắt 1 bảng 27 điểm (`ir_front_fl`, `ir_front_fr` → `ir_front_mm` **140…10 mm** bước 5 mm, 03/12/2026): `IR_FL_MM()` / `IR_FR_MM()` trên `ir_filt[0]` / `ir_filt[3]`, `IR_F_MM()` = mắt gần hơn, `IR_F_RawToMM(v)` dùng bảng FR (cho giá trị đã ở thang IRFR); gần hơn điểm cuối trả `IR_FRONT_NEAR_MM` (**10,0f**); xa hơn 140 mm ngoại suy `140 × (ir[0] / v)^(1 / 1,38)` kẹp ở `IR_FRONT_FAR_MM` (**400,0f**). **Từ 12/12/2026 mọi mốc mắt trước của điều khiển và bộ giải tính bằng mm** (`WALL_*_MM`, `MAZE_FRONT_*_MM`, `WALL_CENTER_FRONT_MM`); thang IR chỉ còn cho cân bằng 2 mắt khi căn vuông góc.
4. **Nơi dùng**:

| Nơi dùng | Dữ liệu | Ngưỡng / công thức | Kết quả |
| :--- | :--- | :--- | :--- |
| `FrontFix_Update` (mới 13/12/2026, MODE 2: đoạn thẳng vuông góc ngay trước cung SS90 / SS180 / SD135 có tường trước đã biết; `FRONT_FIX_ENABLE` 1) | `IR_FL_MM()`, `IR_FR_MM()` | 30 mm cuối đoạn, `v > 150 mm/s`, 2 mắt lệch nhau `<= 12 mm`, lệch hướng `<= 3°`: `e = còn lại theo encoder − (TB 2 mắt − v × 3 ms − mốc)`, bỏ mẫu `|e| > 25 mm`; mốc = `FRONT_FIX_EDGE_MM` 104 − `pre_mm` của cung (`RunSeg_t.front_ref_mm`) | Còn 4 mm: nếu `>= 4` mẫu và `|TB| <= 20 mm` thì dời `move_start_mm` / `q_next_origin_mm` / cửa sổ vách 1 lần (`ff_fix_n`, `ff_skip_n`, `ff_last_mm`) |
| `Motion_Update` (đi thẳng tới, cua) | `front_mm` = min(`IR_FL_MM`, `IR_FR_MM`), `front_appr` (tốc độ tiến lại gần, lọc 10 ms) | Dừng khi `front_mm − max(front_appr,0) × 0,04 ≤ WALL_TARGET_MM` (**25,5 mm**); giảm tốc từ `WALL_SLOW_MM` **140 mm** (v² tuyến tính theo mm, 12/12/2026) | `EVT_FRONT_WALL_STOP` (`MRES_FRONT_WALL`) hoặc trần vận tốc `Wall_SpeedLimit` |
| `Wall_Avoid(v, head_err, straight)` (đi thẳng, ngoài cung cua; cập nhật 01/12–13/12/2026) | **`IR_L_MM()`, `IR_R_MM()` (mm)** | Khi `c <= WALL_SIDE_PRESENT_MM` (**80 mm**; nếu `c <= 10 mm` coi `c = 0`): không lọc tốc độ đổi khe trong `AVOID_RATE_HOLD_MS` (**20 ms**) đầu; sau `40 ms` cộng `-av_rate` (lọc 0,015 s); đi thẳng không chéo: khe **đo** `c < Avoid_StraightGap` (**30 mm**) hoặc khe dự đoán `< 15 mm`; pha vào / ra cua: khe dự đoán `cp = c − max(close,0)×0,12 < 23 mm` | Cộng `19,5×(ngưỡng − khe)` °/s né ra xa (pha cua × 1,2; kẹp `min(390, MP->a_lat_mms2 / v × 180/π)`), bật `avoid_active`; tổng `w` (PD + né) tiếp tục bị kẹp theo bám ngang khi `v >= 200 mm/s` |
| `Wall_CenterOffset` (viết lại 11–12/2026) | `IR_L_MM()`, `IR_R_MM()` (mm) | Mỗi bên chỉ dùng khi vách chắc (`<= WALL_CENTER_SOLID_MM` **68 mm** liên tục **30 mm** quãng đi; 13/12/2026: chỉ **12 mm** nếu ngoài cửa sổ cột ±25 mm và vách phẳng `d_max − d_min <= 5 mm`); 2 vách: trung bình, 1 vách: đẩy ra **và** kéo vào (kéo vào kẹp 20 mm); vùng chết liên tục `WALL_CENTER_DEADBAND_MM` (**10 mm**); tắt khi mắt trước gần hơn `WALL_CENTER_FRONT_MM` (**71 mm**); dưới 200 mm/s tính góc như ở 200 rồi giảm dần | Góc lái thêm `asin(15,6 × lệch / v)`, kẹp ±`MP->wall_ctr_max_deg` (**1,95°**), lọc 0,015 s; cập nhật `lat_est_mm` (`Motion_GetLateralMM`) |
| `Wall_FrameUpdate` + `Wall_FrameSlew` (cập nhật 03/12/2026, HSM) | `IR_L_MM()`, `IR_R_MM()`, quãng đi, `beta` | Bám 1 vách `<= WALL_FRAME_PRESENT_MM` (**70 mm**) trên đoạn `150 mm` (`≥ 30` mẫu, `v ≥ 100 mm/s`, mắt trước `>= 71 mm`, `|beta| ≤ 10°`; hồi quy có tính cánh tay đòn mắt `SIDE_EYE_LOOK_MM × sin(beta)` từ 11/12/2026); khớp `RMS ≤ 2,0 mm`, `|e| ≤ 4,0°` | Cộng `corr = -0,5 × e_deg / yaw_scale` vào `wf_pending_deg`; mỗi 2 ms `Wall_FrameSlew()` xả tối đa `WALL_FRAME_SLEW_DEG` (**0,12°**) vào `yaw_angle` |
| `PostEdge_Update` (HSM, luật mới 12/12/2026, 2 mắt riêng 13/12/2026) | `adc_value[1]` / `[2]` + trung vị 3 mẫu riêng, đổi mm | Đã thấy vách liên tục `>= 30 mm` trong `<= 68 mm`, rời mặt bằng (< 75 % nền) rồi tụt qua 50 % nền trong `<= 25 mm` ở `v >= 80 mm/s`, lệch ngang `<= 30 mm`; xác nhận mở thật trong 40 mm sau đó (`> 80 mm`) | Điểm cắt lùi `v × POST_EDGE_IR_DELAY_S` (4 ms); `s_true = k×180 + mốc − tan×(d_base − mốc giữa ô)` với trái 18,7 mm / tan 0,445, phải 26,4 mm / tan 0,130; nếu `|err| <= 20 mm`, dịch `move_start_mm` (đi thẳng) hoặc `cv_start` (`CV_APPROACH`) và cửa sổ vách ô k, tối đa 1 lần/ô |
| `PostCenter_Update` (mới 13/12/2026, đi thẳng vuông góc khi `Wall_CenterOffset` không có vách chắc; `POST_CENTER_ENABLE` 1) | `IR_L_MM()`, `IR_R_MM()` | Chụp cực tiểu mỗi mắt trong cửa sổ ±30 mm quanh mốc cột (18,7 / 26,4 mm sau tâm ô), đỉnh hợp lệ `<= 78 mm`; ra khỏi cửa sổ: 1 bên `< 46 mm` → đẩy ra; 2 bên chênh `> 16 mm` → cân | Lệnh lệch ngang (kẹp ±15 mm) xả dần trong 110 mm sau cột, `asin(8 × lệch / v)` kẹp 1,5°; cập nhật `lat_est_mm` |
| `SideWallHold_Update` (mới 12–13/12/2026, đi thẳng) | `IR_L/R_MedMM()` | Ô k: cửa sổ có tường **125 → 115 mm** trước tâm ô (trung bình 5 mẫu mới nhất `<= 80 mm`), cửa sổ không tường **180 → 115 mm** (mọi mẫu `> 80 mm`); mâu thuẫn → có tường | `Motion_GetSideWallConfirmed(k, &l, &r)` cho `Straight_SenseCell` |
| `Hold_Update` (căn tường trước — đã tắt trong mê cung 01/12/2026) | `IR_FL_MM`, `IR_FR_MM` (mm, 12/12/2026); FL, FR thang IRFR cho cân 2 mắt | Có tường khi cả 2 mắt `<= WALL_PRESENT_MM` **85 mm**; lùi khi `front_mm < WALL_STOP_MM` **22 mm** tới `> 25,5 mm` | Tiến / lùi / quay chỉnh / đặt lại hướng |
| `Curve_TurnSideWall` (cập nhật 01/12/2026) | `IR_L_MM()` / `IR_R_MM()` phía rẽ | `<= WALL_SIDE_PRESENT_MM` (**80 mm**) | Hủy cua (`EVT_CURVE_BLOCKED` / `MRES_CURVE_BLOCKED`) |
| `Straight_SenseCell` (đang chạy; **bỏ qua ở MODE 2** từ 04/12/2026) | `HW_SideWallHold` (dự phòng `HW_Left/RightWallMed`), `HW_FrontMM` | Đọc trước tâm ô `MAZE_SENSE_BEFORE_MM` (**115 mm** từ 13/12/2026). Bên: cửa sổ đã chốt (`<= MAZE_SIDE_WALL_MM` **80 mm**); trước: `HW_FrontMM() < MAZE_FRONT_FAR_MM` **200 mm** | Ghi cạnh **chưa biết** vào bản đồ (không ghi ở `SPEED_RUN` / `RETURN`) |
| `Decide` (đứng ở tâm ô `ST_RUN_DECIDE`; **chỉ-đọc ở MODE 2** từ 04/12/2026) | `HW_FrontMM`, `HW_LeftWall`, `HW_RightWall` | Trước: `< MAZE_FRONT_NEAR_MM` **85 mm** (13/12/2026, trước 51), **ghi đè**; bên: `<= 80 mm`, chỉ khi `at_back_wall` (áp đuôi tường sau), ghi nếu chưa biết | Bản đồ (không ghi khi `Phase_ReadOnlyMap`) |
| `MM_UI_Debounce_ISR` / `MM_HandOnLeftEye` (01/12/2026) | `adc_value[1]` **thô** | > **3300** (`UI_IR_PRESS_RAW`, ~1,4 cm) liên tục 30 ms = nhấn; < **2700** (`UI_IR_RELEASE_RAW`, > ~2,2 cm) = đã bỏ tay | `EVT_UI_IR_PRESSED` / `_RELEASED` |
| `MM_Still_Holding_ISR` (tạm dừng) | 4 kênh đã lọc | Mỗi kênh không đổi quá max(25, 8 % giá trị chụp) | Cho phép đếm đủ 3 s chạy tiếp |
| `print_LED` (test, 01/12/2026) | `adc_value[]`, `IR_*_Filt`, `IR_*_MM`, `IR_F_MM` | In thêm 3 cột khoảng cách `dL`, `dR`, `dF` (mm) qua USB | Gỡ lỗi / kiểm định bảng |
| Nhánh IR phát hiện nhấc xe | — | Đã gỡ khỏi `mode_manager.c` khi chuyển sang HSM (`PICKUP_IR_*` chỉ còn tham khảo trong `mode_manager.h`) | — |

Xử lý lỗi: không có kiểm tra lỗi ADC/DMA ở runtime (không bật ngắt ADC). Mẫu nhiễu đơn lẻ bị loại khi bỏ max / min của khối 10 mẫu (`PostEdge` còn trung vị 3 riêng); IRFL bão hòa trên `IR_FL_SAT` (**3840**) hoặc mắt bên/trước dưới điểm gần nhất (`10 mm` / `25 mm`) thì kẹp tại cận dưới bảng.

## 4. Luồng 2 – IMU

```mermaid
flowchart TD
    A["Ngắt TIM9 bước 4: MPU6500_Tick, imu_ticks++"] -->|"imu_ready = 1"| B["HAL_I2C_Mem_Read_DMA: 14 byte từ 0x3B"]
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
    D --> L["Lift_Update (khi lift_detect_enable=1): accel theo g, nghiêng, vz, tốc độ lật; cổng LIFT_GATE_* khi tăng/hãm/cua > 1500 mm/s2 giữ 0.6 s"]
    L --> M["Collision_Update (khi collision_detect_enable=1): trung vị 3, trừ nền, D, J, DV trong 40 ms"]
    L -->|"đủ 200 ms"| N["Lift_Lock PICKED_UP: set robot_lifted=1, tắt LED PB15"]
    M -->|"đủ 3 điều kiện"| N2["Lift_Lock CRASHED, collision_detected = 1, tắt PB15"]
    N --> H1["HSM TIM9 bước 1 đọc cờ -> FAULT_LIFTED / FAULT_CRASHED"]
    N2 --> H1
    L -->|"bị khóa và nằm yên 1 s, kiểm tra nhiễu và trôi"| P["offset 3 trục mới, lift_ref mới, yaw = 0, robot_lifted = 0, LED PB15 bật"]
    J --> Q["Robot_Heading = yaw_scale x yaw_angle (YAW_SCALE = 1.0016)"]
    Q --> R["pid.c: PD giữ hướng, quay, cua, odometry"]
```

Các bước biến đổi:
1. **Kích đọc** (`MPU6500_Tick`, ngắt TIM9 bước 4): tăng `imu_ticks`; nếu `imu_ready` thì `HAL_I2C_Mem_Read_DMA(0x3B, 14 byte)`.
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
7. **Ghi khác vào yaw / offset**: `Wall_SetHeading` (căn tường trước xong), `Motion_AlignBackSnap` (căn tường sau xong từ 30/11/2026; từ 01/12/2026 chỉ đặt lại khi lệch `>= BACK_SNAP_MIN_DEG` 1,5°) và `Wall_FrameUpdate` (sửa hệ hướng theo vách bên, mới 01/12/2026) đặt lại `yaw_angle` trong ngắt TIM9; `Wall_ZeroTick`, `Gyro_Zero_ISR_Step` (ngắt TIM9, mới 30/11/2026) và
   `MPU6500_ZeroGyroZ_Poll` cập nhật `gyro_z_offset`; đặt xuống sau khi bị nhấc đặt `yaw_angle` = 0 (và khi rời `ST_PAUSE_RESUMING`,
   HSM gọi `Motion_SetOriginISR()`).
8. **An toàn**: `Lift_Lock` từ 30/11/2026 **chỉ** set `robot_lifted`, `imu_state`, tắt LED PB15 (không gọi `Motion_OnLifted` /
   `Motion_OnPlaced`); `lift_detect_enable` và `collision_detect_enable` do HSM cập nhật theo `FEAT_LIFT_DETECT` /
   `FEAT_COLLISION_DETECT` (`FEAT_COLLISION_DETECT` mặc định tắt trong `FEAT_DEFAULT`). Từ 01/12/2026, `Lift_Update` tính gia tốc dọc và ngang từ vận tốc đặt (`a_lng`, `a_lat`): khi vượt `LIFT_GATE_ACCEL_MMS2` (**1500 mm/s²**) giữ `lift_gate_t = LIFT_GATE_HOLD_S` (**0,6 s**), tạm bỏ điều kiện nghiêng `lift_tilt_deg` và `lift_vz_ms`, chỉ giữ phát hiện nhấc bằng tốc độ lật (`tilting`) để tránh báo nhầm nhấc xe khi hãm / tăng tốc / cua mạnh.

Đầu ra: `Robot_Heading()` (`pid.c`) = `yaw_scale × yaw_angle` (**`YAW_SCALE = 1,0016f`** từ 30/11/2026 sau hiệu chỉnh
`Gyro_Wall_Test`, trước 30/11 là `1,0f`); `heading_rate_f` = `yaw_rate_dps × yaw_scale` lọc 20 ms cho khâu D;
`robot_lifted` đẩy HSM sang `ST_PAUSE_SAVE` (khi đang `SUPER_ACTIVE_RUN`) và khóa xuất phát.

Xử lý lỗi: `HAL_I2C_ErrorCallback` chỉ đếm `imu_i2c_errors`; HAL tự hủy lần đọc, chu kỳ sau đọc lại. Gia tốc |a| < 0,2 g
(rơi tự do / đọc hỏng) thì `Lift_Update` bỏ qua mẫu.

## 5. Luồng 3 – Encoder, vòng ngoài, PID, PWM

```mermaid
flowchart TD
    A["TIM3 CNT trái, TIM2 CNT phải"] -->|"Motor_Sensors_Tick"| B["delta = int16 của uint16 curr - prev"]
    B -->|"Motor_Speed_Control"| C["raw = delta x MM_PER_COUNT / 0.002 mm/s"]
    B --> W["cửa sổ 10 chu kỳ: quãng 20 ms / 20 ms"]
    W --> D["speed_mms += 0.3 x (cửa sổ - speed_mms)"]
    C --> E["dist_mm += raw x 0.002, không lọc"]
    E --> F["odo_x, odo_y += quãng tâm x cos sin Robot_Heading"]
    G["Mục tiêu HSM từ Motion_Load* / UpdateStraight / ChainCurve"] --> H["Motion_Update"]
    E --> H
    D --> H
    I["Robot_Heading, heading_rate_f"] --> H
    J["IR đã lọc"] --> H
    H -->|"v mm/s, w độ/s (+ Wall_Avoid nếu né)"| K["dv = w x pi/180 x 76/2"]
    K --> L["target_speed_left = v - dv, target_speed_right = v + dv"]
    L --> M["Tách ramp c_ref (Ramp_Limit theo hồ sơ + Ramp_AccelLimit) & d_ref (Ramp_DiffLimit 7 / 7.6 / 16 hoặc 15.6 mm/s khi né)"]
    M --> N["ref_speed_left, ref_speed_right + ff_extra (ROT_*)"]
    N --> NODEO["Wheel_PID: ref = 0 thì reset và ra 0"]
    D --> NODEO
    NODEO --> P["PID_Compute: FF = Ks/Ks_rev dấu ref + Kf ref + Ka dref/dt + ff_extra, + Kp e + I"]
    P --> Q["Kẹp +-PWM_MAX 3000 (full 8.3 V), anti-windup có điều kiện"]
    Q --> R["Motor_SetPWM: motor_output_enable = 0 hoặc bị nhấc thì ép 0"]
    R --> S["Motor_Write: duty >= 0: IN2 CCR = 3000, IN1 CCR = 3000 - duty"]
    S --> T["TIM1 CCR2 CCR3, TIM5 CCR4 CCR3"]
```

Các bước biến đổi:
1. **Đếm xung**: `delta = (int16_t)(curr − prev)` trên số đếm 16 bit, đúng cả khi tràn. Từ 01/12/2026, cả `TIM2` và `TIM3` dùng chế độ **`TIM_ENCODERMODE_TI12`** (**140** số đếm / vòng bánh theo `ENCODER_CPR`; trước là `TI1` / 70; cũ 700).
2. **Tốc độ / quãng đường**: `raw = ENC_SIGN × delta × MM_PER_COUNT / 0,002` với `MM_PER_COUNT_L/R` = π × 28,30 / 140 ≈
   **0,635 mm** (12/12/2026, hiệu chuẩn theo `Wall_Scan_4Cells_Test`: 381,6 → 360 mm; trước 29,24 / 29,03). Tốc độ = quãng đường của `SPEED_WIN_TICKS` = 10 chu kỳ gần
   nhất / 20 ms (**1 đếm ≈ 31,8 mm/s**, hay 318 mm/s nếu lấy hiệu 1 chu kỳ 2 ms; bộ quan sát vận tốc `USE_VEL_OBSERVER` có code nhưng mặc định tắt), rồi lọc α = 0,3 (`SPEED_LPF_ALPHA`). Quãng đường cộng
   từ tốc độ **chưa lọc** (đúng bằng số xung × mm/xung). Odometry dùng quãng đường tâm × hướng gyro.
3. **Vòng ngoài** (`Motion_Update`, trong `Motion_PID_Step_2ms` khi ở trạng thái động cơ của HSM) tạo v (tiến) và w (quay)
   cho 6 chế độ (`MOTION_IDLE`, `MOTION_STRAIGHT`, `MOTION_TURN`, `MOTION_HOLD`, `MOTION_CURVE`, `MOTION_BACK`), từ 01/12/2026 chạy theo hồ sơ `MP` (`MPROF_BASE / SEARCH / RUN`):
   - hãm tới đích dùng **`Stop_Profile(remaining, move_speed_mms)`** 2 bậc: còn xa hãm theo `MP->decel_mms2` (1000 / 3400 / 4500 mm/s²), khi `r <= r_t` (`MP_STOP_TAIL_MMS^2 / (2 × 1000)` ≈ 20 mm với `MP_STOP_TAIL_MMS` = 200 mm/s) chuyển sang hãm nhẹ `MOVE_DECEL_MMS2` (1000 mm/s²);
   - trong `ST_STRAIGHT_BRAKE` (01/12/2026): chế độ hãm ngay (`straight_brake`) bỏ giữ hướng khi tốc độ tâm ≤ `STRAIGHT_BRAKE_HOLD_MMS` (50 mm/s); chế độ hãm tới đích (`straight_in_brake`) chốt `straight_hit = 1` khi vào `< 2 mm` và chỉ sửa lại khi trôi `>= MOVE_RETRY_MM` (10 mm);
   - điểm hãm (nếu có): v ≤ √(v_slow² + 2 × `MP->decel_mms2` × max(s_slow − quãng đã đi, 0));
   - trần sức động cơ `Straight_SpeedCeiling` và trần trước tường `Wall_SpeedLimit`;
   - `Wall_FrameUpdate` tích lũy góc sửa hệ hướng khi đi dọc 1 vách bên ổn định (`<= 70 mm`) để `Wall_FrameSlew()` xả dần tối đa `0,12° / 2 ms` vào `yaw_angle`; `PostEdge_Update` dịch `move_start_mm` / `cv_start` khi bắt cạnh mất tường cột;
   - w = 20 × lệch hướng − 0,5 × tốc độ quay đã lọc + lái cân giữa ô (`Wall_CenterOffset`, vùng chết liên tục `10 mm`) + khâu I giữ hướng khi đi thẳng (`Straight_HeadI`, `HEADING_KI` 150, kẹp 40 °/s, 12/12/2026), kẹp ±90 °/s; sau đó cộng
     thêm đầu ra `Wall_Avoid()` (ngoài giới hạn ±90 °/s) và khi `v >= 200 mm/s` kẹp **tổng `w`** theo giới hạn bám ngang `MP->a_lat_mms2 / v × 180/π` (cả đi thẳng và pha tiếp cận/ra cua).
4. **Tách 2 bánh**: dv = w × π/180 × `TRACK_WIDTH_MM`/2 (76/2). Đi thẳng và cua không kẹp theo `MAX_SPEED_MMS`; quay tại
   chỗ / đứng giữ hướng kẹp ±`MAX_SPEED_MMS` (2000 mm/s).
5. **Ramp + PID + FF quay** (chỉ khi `motor_pid_enable` = 1): `ref_speed` tiến về `target_speed`, tách 2 thành phần: chung
   `c_ref` (tâm xe) tối đa `Ramp_Limit() × 0,002` mỗi chu kỳ (`MP->ramp_mms2` = 3500 / 3800 / 5000 mm/s², tức 7 / 7,6 / 10 mm/s khi đi thẳng / cua; `MAX_ACCEL_MMS2` 3500 mm/s² ở chế độ khác), lúc tăng tốc còn giới hạn bởi `Ramp_AccelLimit` để PWM thật (trừ phần gia tốc)
   + Ka × a ≤ `PWM_MAX` − 200 (`PWM_MAX = 3000` full 8,3 V từ 04/12/2026); lệch `d_ref` (lái) tối đa `Ramp_DiffLimit() × 0,002` bình thường (`MP->diff_ramp_mms2` 3500 / 3800 / 8000 mm/s²) hoặc 15,6 mm/s (`AVOID_DIFF_ACCEL_MMS2`
   7800 mm/s²; 9360 ở pha vào / ra cua) khi `avoid_active = 1`. `PID_Compute` dùng `Ks_rev` khi `setpoint < 0` (`Ks_rev > 0 ? Ks_rev : Ks`). Hệ số PID hiện tại (nền chạy sàn **Lần 8/10** + cập nhật `Ks_rev` sau **Lần 11** ngày 11/12/2026, `TI12` 140 đếm/vòng, `PWM_MAX = 3000`): trái `Ks = 350,0`, `Ks_rev = 0,0` *(đổi từ `425,0` ngày 11/12; Lần 12 trên sàn xác nhận giữ 0)*, `Kf = 0,509`, `Ka = 0,292`, `Kp = 5,09`, `Ki = 6,21`, `Kd = 0`; phải `Ks = 270,0`, `Ks_rev = 0`, `Kf = 0,505`, `Ka = 0,223`, `Kp = 5,05`, `Ki = 8,02`, `Kd = 0`, cộng `pid.ff_extra` (`ROT_KA_FACTOR = 0,3`, `ROT_FRICTION_PWM = 300`, `ROT_FRICTION_V0_MMS = 80` từ 11/12/2026, đã chạy tốt trên xe). `ref` = 0 → reset PID (cả `a_prev_l/r`), xuất 0 (phanh). Khi `motor_pid_enable` = 0: ở trạng thái tĩnh của HSM chạy `Motion_BrakeHold()`, còn trong `BA_PUSH`
   `Back_Update` trực tiếp gọi `Motor_SetPWM`.
6. **PWM**: `Motor_Write` giữ một chân ở 100 % và băm chân kia: duty ≥ 0 → IN2 = 100 %, IN1 ở mức thấp trong |duty| /
   3000 chu kỳ (chạy tới / phanh xen kẽ); duty < 0 đối xứng; duty 0 → cả 2 chân 100 % (phanh). Nếu `motor_hw_ok` = 0 hoặc
   `motor_output_enable` = 0 (`FEAT_MOTOR_OUTPUT` tắt) thì ghi 0 cả 2 kênh (thả trôi).

Trạng thái hoàn thành: đã tới đích (|quãng còn lại| < 2 mm — hoặc `< 10 mm` khi `straight_hit` ở `ST_STRAIGHT_BRAKE` — hoặc |lệch góc| < 1° khi quay) **và** cả 2 bánh < 10 mm/s
liên tục 60 ms → `MFIN(...)` báo `EVT_MOTION_DONE` kèm `MRES_DONE` (hoặc `MRES_CURVE_BLOCKED`, `MRES_NO_WALL`,
`MRES_WALL_FAIL`, `MRES_FAILED`) để HSM chuyển về `ST_RUN_DECIDE` (riêng `ST_STRAIGHT_CRUISE` khi tới đích phát
`EVT_PHASE_DONE` → `ST_STRAIGHT_BRAKE` trước rồi mới phát `EVT_MOTION_DONE`).

Xử lý lỗi trong luồng này:
- |lệch hướng| > `motion_abort_deg` (|góc quay| + 30° khi quay tại chỗ, 30° khi cua) → `MFIN(MOTION_ABORT, 0, MRES_ABORT)`,
  vận tốc đặt 0, `Robot_MotionReport` bật `FAULT_MOTION_ABORT` đẩy HSM sang `ST_ERR_LOG_SAVE`. Không xét ở HOLD, BACK và
  (từ 25/10/2026) ở đi thẳng.
- Quá giờ trong `ST_STRAIGHT_BRAKE` (`> HSM_BRAKE_TIMEOUT_TICKS` = 2500 ms, mới 01/12/2026) hoặc `ST_STRAIGHT_CRUISE` / `GRP_RUN_CURVE` / `GRP_RUN_PIVOT` → `FAULT_MOTION_TIMEOUT` → `ST_ERR_LOG_SAVE`.
- Bị nhấc / va chạm / mất tải bánh → `Sensors_And_Faults_Update_ISR` bật `FAULT_*`, HSM dừng ở `ST_PAUSE_SAVE` và
  `Motor_Reflex_ISR()` gọi `Motion_BrakeHold()`.

## 6. Luồng 4 – Bản đồ và quyết định đường đi

```mermaid
flowchart TD
    A["Ngắt: quãng đã đi"] -->|"HW_Traveled"| B["Maze_SenseWalls_OnStraight (ST_STRAIGHT_* / ST_CURVE_*)"]
    B -->|"quãng >= k x 180 - 115"| C["Straight_SenseCell k (bỏ qua ở MODE 2): trái, phải theo cửa sổ SideWallHold, trước xa < 200 mm"]
    C -->|"Map_SetEdge force = false"| D["maze_map: bit tường + bit đã biết, ghi cả 2 phía cạnh"]
    D --> E["Straight_Replan k: Flood_Fill (Dijkstra 3D 1024 trạng thái, có cache)"]
    E --> F["w_cost / w_best_dir / w_run_len / w_end_dir"]
    F --> G["Plan_BestDir từ ô k, hướng st_h"]
    G -->|"đi thẳng"| H["Plan_StraightCells: đích = k + m ô, HW_Straight -> CMD_REQ_STRAIGHT"]
    G -->|"rẽ trái / phải"| I["Straight_ChainTurn: HW_ChainCurve -> CMD_REQ_CURVE"]
    G -->|"quay đầu / ô đích / CHAIN_REFUSED"| J["Đích = ô k, xe dừng ở tâm ô k"]
    H --> K["Straight_SetSlow: điểm hãm về tốc độ vào cua"]
    J --> K
    I -->|"ST_CURVE_ARC xong, Motion_LoadChainExit"| L["Straight_FromCorner: đoạn thẳng mới từ ô góc"]
    L --> K
    J -->|"ST_RUN_DECIDE"| M["Maze_OnEnterDecide: làm tròn ô, Decide đọc tường lúc đứng yên"]
    M --> D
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
| Đang chạy, tới điểm đọc ô k (trục cách tâm ô k `115 mm` từ 13/12/2026) | `Straight_SenseCell` (bỏ qua khi `Phase_ReadOnlyMap` ở MODE 2) | trái, phải, trước của ô k | false |
| Đứng ở tâm ô (`ST_RUN_DECIDE`) | `Decide` (bỏ qua khi `Phase_ReadOnlyMap` ở MODE 2) | trước (ngưỡng gần `MAZE_FRONT_NEAR_MM` 85 mm từ 13/12/2026); trái / phải chỉ khi `at_back_wall` | **true** (trước) |
| Đứng ở tâm ô (`ST_RUN_DECIDE`) | `Decide` (bỏ qua khi `Phase_ReadOnlyMap` ở MODE 2) | trái, phải (`<= MAZE_SIDE_WALL_MM` 80 mm) | false |
| Xe bị IR trước dừng sớm (`MRES_FRONT_WALL`) | `Straight_Done` (không ghi ở MODE 2) | trước của ô làm tròn được | **true** |
| Vừa ra khỏi cung (`Motion_CurveExits()` đổi) | `Straight_FromCorner` (không ghi ở MODE 2) | phía rẽ của ô góc = mở | false |
| Cua bị chặn (`MRES_CURVE_BLOCKED`) | `Straight_Done` (không ghi ở MODE 2) | phía rẽ của ô góc = tường | false |
| Nạp từ Flash | `Maze_ImportMap` | toàn bộ (sau khi kiểm tra nhất quán) | — |

Tìm đường (`Flood_Fill(ph, optimistic)`, cập nhật 04/12/2026): khi `MAZE_WEIGHTED_PATH = 1` (mặc định), firmware dùng **Dijkstra 3D** trên `1024` trạng thái `(x, y, hướng)` với min-heap tĩnh (`heap_states[1024]`, `heap_pos[1024]`), đặt chi phí 0 cho mọi trạng thái đích (4 ô tâm (7..8, 7..8), hoặc ô (0,0) khi về) rồi lan ngược theo đoạn thẳng `k` ô với bảng chi phí lõm `straight_cost_tab[16] = {0, 14, 24, 32, 39, 45, 50, 54, 58, 62, 66, 70, 74, 78, 82, 86}` cộng phạt cua (`MAZE_W_TURN_NORM = 26`, `MAZE_W_TURN_WIDE = 16` khi `k >= 2 && k_out >= 2`, `MAZE_W_UTURN = 80`). Kết quả lưu vào `w_cost`, `w_best_dir`, `w_run_len`, `w_end_dir` và giữ cache theo `(plan_dirty, plan_ph, plan_opt)` (`Map_SetEdge` / `Maze_ImportMap` đặt `plan_dirty = true`). Khám phá
(`SEARCH_GOAL`, `SEARCH_START`, `MAZE_SEARCH_SPEED_MMS` = **800 mm/s**, hồ sơ `MPROF_SEARCH` đặt trong `Maze_OnEnterDecide`) dùng `optimistic = true`; chạy nhanh (`MAZE_RUN_SPEED_MMS` = **2000 mm/s**, hồ sơ `MPROF_RUN`) và quay về (`MAZE_RETURN_SPEED_MMS` = **800 mm/s**, `MPROF_SEARCH`) dùng `false` và ở chế độ **chỉ-đọc bản đồ** (`Phase_ReadOnlyMap`: tính sẵn đường 1 lần lúc xuất phát, không ghi tường mới từ cảm biến, không chạy `MRES_RECOVER`; dò map MODE 1 / MODE 3 thì có gỡ lỗi, xóa tường `MAZE_RECOVER_CELLS` = 2 ô gần nhất). Khi gửi đoạn thẳng (`Straight_Send`), nếu đích > 0 và ô đích có tường trước đã biết (`Map_HasWall`), trừ bớt `MAZE_STOP_SHORT_MM` (**10 mm**) để quay tại chỗ không chạm tường trước (`MAZE_ALIGN_ON_FRONT_WALL = 0`). Quay đầu chọn phía vách rộng hơn (`MAZE_UTURN_PICK_SIDE = 1`, `Uturn_Deg` ưu tiên `HW_LateralMM` = `Motion_GetLateralMM` khi \|lệch\| ≥ 1 mm, không có thì so `HW_LeftMM` và `HW_RightMM`); nếu có tường sau (`MAZE_BACK_ALIGN_ON_UTURN = 1`), sau `ST_PIVOT_UTURN_180` xe áp lưng tường sau (`ST_ALIGN_BACK_PUSH` → `ST_ALIGN_BACK_ZERO`) rồi quyết định ngay ở −54 mm (`at_back_wall`, từ 11/12/2026).

Vị trí xe trong bản đồ (`rob_x`, `rob_y`, `rob_h`) chỉ được cập nhật ở các mốc: kết thúc đoạn thẳng (`Straight_SetPosition`
làm tròn quãng đã đi tới tâm ô gần nhất, không quá đích đoạn), ra khỏi cung (`Straight_FromCorner` = ô góc, hướng mới),
cua dừng giữa chừng (`Curve_SetPosition`), quay tại chỗ xong (`rob_h` = `pv_new_h`), tạm dừng (`Maze_OnPauseRecordPose`).

## 7. Luồng 5 – Lưu và nạp bản đồ Flash

```mermaid
flowchart TD
    A["Mốc lưu: MODE 3 bắt đầu, ST_RUN_CHECKPOINT, ST_RUN_FINISH / ST_PAUSE_SAVE / ST_ERR_LOG_SAVE (đều bỏ qua khi MODE 2)"] --> B["MM_Save_Map(reason): kiểm tra FEAT_FLASH_AUTOSAVE"]
    B --> C["Maze_ExportMap vào mm_rec.maze_map"]
    C --> D["Maze_GetPose, Maze_GetPhase, stats.rounds, reason"]
    D --> E["flags = HAS_PATH nếu Maze_HasPath, EXPLORED nếu Maze_IsExplored"]
    E --> F["Flash_SaveMap: Scan, điền magic, version, size, sequence, CRC-32"]
    F --> G["Ghi 70 word vào ô trống kế tiếp, xóa sector nếu đầy"]
    G --> H["Đọc lại so sánh, trả FlashResult"]
    H --> I["UART: LUU FLASH ... -> OK / LOI"]
    J["Chọn MODE 1 hoặc 2: MM_Mode_Validate"] --> K["Flash_LoadMap: bản hợp lệ mới nhất"]
    K -->|"FLASH_EMPTY"| L["Từ chối chế độ -> ST_ERR_LOG_SAVE"]
    K -->|"FLASH_OK"| M["Maze_ImportMap: kiểm tra biên + 2 phía cạnh"]
    M -->|"không nhất quán"| L
    M -->|"hợp lệ"| N["maze_map trong RAM = bản đồ Flash"]
```

Chi tiết cấu trúc bản ghi và thuật toán ghi nối tiếp: [storage-flash.md](storage-flash.md).

## 8. Luồng 6 – Gửi bản đồ và vết cờ lên máy tính

```mermaid
flowchart LR
    A["Mốc gửi: ST_RUN_FINISH, ST_ERR_LOG_SAVE (lỗi trong lượt), máy tính gửi M khi ST_IDLE_READY"] --> T["Trace_Dump nếu lỗi != ERR_UI_INVALID"]
    T --> B["Maze_SendMap"]
    B --> C["UART_Print từng dòng, 9600 baud"]
    C --> D["HC-05 Bluetooth"]
    D --> E["maze_viewer.py SerialWorker: tách #TRACE_* và #MAZE_*"]
    E --> F["parse_dump: so tổng byte với dòng MAZE_END"]
    F -->|"đúng"| G["evt_q: map, vẽ, lưu maze/logs; trace -> trace_*.txt"]
    F -->|"sai"| H["Gửi lại M"]
```

Định dạng khối (sinh bởi `Maze_SendMap`, không dùng stdio):

```text
#MAZE_BEGIN 16
#STATE <maze_report 0..11> <maze_phase> <rounds>
#ROBOT <rob_x> <rob_y> <rob_h>
#STATS <straights> <cells> <turns90> <uturns> <extends> <shortens> <wall_stops> <run_cells>
#ROW 15 <32 ký tự hex = 16 byte ô x = 0..15>
...
#ROW 0 <32 ký tự hex>
#MAZE_END <tổng 256 byte ô, mod 65536>
```

- Khi vào `ST_ERR_LOG_SAVE` (với mọi lỗi trừ `ERR_UI_INVALID`, khi bật `FEAT_UART_TELEMETRY`), trước khi lưu Flash và gửi bản đồ, `Trace_Dump()` gửi khối vết cờ giữa `#TRACE_BEGIN <n> ...` và `#TRACE_END` (tối đa `HSM_TRACE_DUMP_N` = 64 bản ghi gần nhất từ `trace_buf[128]`; mất ~4 s ở 9600 baud khi xe đứng phanh). `maze/maze_viewer.py` tự nhận diện khối này, in `xe> ...` lên log và gọi `save_trace()` lưu thành `maze/logs/trace_YYYYMMDD_HHMMSS.txt`.
- Mỗi dòng kết thúc `\r\n`. Dòng `#ROW` là 32 ký tự hex liền nhau (không có dấu cách), x tăng từ trái sang phải. Từ
  30/11/2026, `<maze_report>` có thêm mã `11 = BACK_ALIGN` (`MAZE_STATE_BACK_ALIGN`).
- Kích thước khối ~800 byte; ở 9600 baud (10 bit / byte) gửi mất khoảng 0,8–1 s, luồng chính bị chặn trong lúc đó (chỉ
  gọi khi xe đứng yên).
- Phía máy tính (`maze/maze_viewer.py`): gửi `M` mỗi 3 s (`REQUEST_EVERY_S`) cho tới khi nhận được khối có tổng đúng;
  khối sai thì xin lại ngay; ghi cổng có `write_timeout` 1 s, quá thời gian coi là mất kết nối và thử mở lại sau 3 s
  (`RETRY_S`) nếu bật tự nối lại.
- Phía xe chỉ phục vụ yêu cầu ở `ST_IDLE_READY` (khi bật `FEAT_UART_TELEMETRY`, kiểm tra `UART_TryRead()`). Ký tự gửi tới
  lúc xe đang chạy nằm lại trong thanh ghi USART (có thể kèm cờ tràn) và được đọc khi xe về `ST_IDLE_READY`.

## 9. Luồng 7 – Giao diện người dùng trên xe

| Hướng | Dữ liệu | Hàm |
| :--- | :--- | :--- |
| Vào | Che tay mắt IR trái: `adc_value[1]` > **3300** (`UI_IR_PRESS_RAW`) liên tục 30 ms, phải bỏ tay (< **2700**, `UI_IR_RELEASE_RAW`) trước lần sau | `MM_UI_Debounce_ISR`, `MM_HandOnLeftEye` |
| Ra | Mỗi lần che: 1 tiếng 250 ms, các tiếng cách nhau ≥ 300 ms (luồng chính phát theo `g_robot.ui_count`) | `MM_Beep_Press` |
| Ra | MODE 3 hợp lệ: 1 tiếng 1000 ms; MODE 2 tới đích: 250 – nghỉ 500 – 250 ms; lỗi: 3 tiếng 250 ms cách 150 ms | `MM_Beep_Confirm/Goal/Error`, `MM_Buzzer_Update` |
| Ra | LED PB15: sáng = xe trên sàn, tắt = bị khóa an toàn; LED PB14: kết quả `MPU6500_Setup` | `Lift_Lock`, `Lift_Update`, `MPU6500_Setup`, `robot_hsm.c` |
| Ra | Dòng chữ UART (không dấu): `"[HSM] ..."`, `"SAN SANG..."`, `"Che N lan: MODE ..."`, `"LUU FLASH ..."`, `"TAM DUNG ..."`, `"CHAY TIEP"`, `"LOI: ..."`, khối `#TRACE_BEGIN … #TRACE_END` | `robot_hsm.c`, `mode_manager.c` |
