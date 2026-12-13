# Quy trình nghiệp vụ và máy trạng thái

Tài liệu mô tả các quy trình theo đúng thứ tự thực thi trong code: khởi động, chọn chế độ, các lượt chạy, giải mê cung
(gồm cua cong nối tiếp), căn tường, an toàn, tạm dừng – chạy tiếp và xử lý lỗi. Số liệu là `#define` hiện tại.

## 1. Khởi động

Ở cấu hình mặc định `APP_MAZE = 1` trong [app_config.h](../Core/Inc/app_config.h) (cập nhật 30/11/2026), trình tự khởi động do [main.c](../Core/Src/main.c) kết hợp với nhánh `SUPER_BOOT` của HSM trong [robot_hsm.c](../Core/Src/robot_hsm.c):

```mermaid
flowchart TD
    A["Reset"] --> B["HAL_Init, SystemClock_Config 60 MHz"]
    B --> C["MX_GPIO, MX_DMA, MX_ADC1, MX_I2C1, TIM1..TIM5, TIM9, MX_USB_DEVICE, MX_USART1"]
    C --> D["ADC_IR_Start: DMA ADC trước, rồi TIM4 CC4"]
    D --> E["Motor_Init: PWM 4 kênh, kiểm tra chân, encoder, phanh, Curve_Params"]
    E --> F["Robot_FSM_Init: ST_BOOT_HW_CHECK, FEAT_DEFAULT"]
    F --> G["HAL_TIM_Base_Start_IT htim9: ngắt 2 ms bắt đầu chạy"]
    G --> H["ADC_IR_EmittersOn: bật LED phát, HAL_Delay 300 ms"]
    H --> I["while 1: Robot_MainExecute"]
    I --> J["ST_BOOT_HW_CHECK -> ST_BOOT_IMU_CALIB: MPU6500_Setup tối đa 3 s"]
    J -->|"HAL_OK"| K["PB14 = 1, robot_lifted = 0, PB15 = 1, imu_ready = 1"]
    J -->|"Calibrate HAL_BUSY / HAL_TIMEOUT"| L["PB14 = 0, robot_lifted = 1, PB15 = 0, imu_ready = 1"]
    J -->|"Init lỗi I2C"| M["PB14 = 0, imu_ready = 0: FAULT_HW_IMU"]
    K --> N["ST_BOOT_FLASH_LOAD: MM_PrintBootInfo, CMD_BOOT_DONE"]
    L --> N
    M --> N
    N -->|"FAULT_HARD_MASK != 0"| ERR["ST_ERR_LOG_SAVE -> ST_IDLE_READY"]
    N -->|"Phần cứng đạt"| IDL["ST_IDLE_READY: sẵn sàng chọn mode"]
```

Giải thích các nhánh:
- Trong lúc `MPU6500_Setup()` / `MPU6500_Calibrate()` chạy ở `ST_BOOT_IMU_CALIB` (đọc I2C kiểu chờ ở luồng chính), ngắt
  TIM9 đã chạy nhưng `imu_ready` = 0 nên `MPU6500_Tick()` không phát lệnh DMA, tránh tranh bus I2C; đồng thời mọi trạng
  thái `SUPER_BOOT` đều phanh/khóa động cơ (`Motor_Reflex_ISR` gọi `Motion_BrakeHold()`), bỏ qua nút IR và không nhảy sang
  `SUPER_PAUSED`.
- Hiệu chỉnh không đạt (xe bị cầm / rung, hoặc hết 3 s): xe khởi động ở trạng thái **bị khóa an toàn** (`robot_lifted` = 1,
  `imu_state` = `IMU_STATE_PICKED_UP`), offset gyro là trung bình lúc đang động nên bị đánh dấu không tin được
  (`MPU6500_OffsetsTrusted() == 0`, HSM bật `FAULT_IMU_UNCALIB`). Khi đặt xe nằm yên trên sàn đủ điều kiện, `Lift_Update`
  tự đo lại offset và mở khóa (mục 7). `MM_PrintBootInfo` in `"IMU: chua hieu chinh duoc gyro … dat xe nam yen tren san, den PB15 sang la xong"`.
- `MPU6500_Init` lỗi (không giao tiếp được chip): `MPU6500_Setup` trả lỗi ngay, `imu_ready` giữ 0 (`FAULT_HW_IMU`).
- `Motor_Init`: nếu PB0 / PA3 chưa ở chế độ PWM (`Motor_PinsConfigured` = 0) thì `motor_hw_ok` = 0 (`FAULT_HW_MOTOR`), PWM
  luôn bị ghi 0. Trong cấu hình HSM, bất kỳ lỗi cứng nào (`FAULT_HARD_MASK`) ở `ST_BOOT_FLASH_LOAD` đều chuyển qua
  `ST_ERR_LOG_SAVE` (`ERR_HW`, 3 bíp lỗi) rồi mới về `ST_IDLE_READY` (ở đó mọi lần chọn chế độ sau đều bị từ chối nếu lỗi
  phần cứng chưa hết).
- Lưu ý cấu hình test: khi đặt `APP_MAZE = 0` (`APP_TESTS = 1`) trong `app_config.h`, `main.c` gọi thẳng `MPU6500_Setup()` trước `while(1)`
  và ngắt TIM9 chạy `Motor_Speed_Tick()` + `Motor_Char_Tick()` (nếu `APP_TEST_MOTOR_CHAR = 1`) + `MPU6500_Tick()`. Chi tiết: [hw-tests-guide.md](hw-tests-guide.md).

## 2. Máy trạng thái Single-Arbiter HSM (`robot_hsm.c`, từ 30/11/2026)

Từ 30/11/2026, máy trạng thái cũ `ModeManager_Update` (trong `mode_manager.c`) và `Maze_Step` (trong `solving_maze.c`) đã
được hợp nhất thành một **Single-Arbiter HSM** 3 tầng trong [robot_hsm.c](../Core/Src/robot_hsm.c) (`g_robot.state`
16-bit = `[15:12] SuperState | [11:8] Group | [7:0] Leaf`):
- **Single writer**: chỉ `HSM_Transition()` (gọi trong `Robot_DecideNextState()` ở ngắt TIM9 2 ms) được thay đổi `g_robot.state`.
- Ngắt TIM9 (`Robot_ISR_2ms_Update`) mỗi 2 ms làm đúng 4 bước: (1) đọc sensor & cập nhật `fault_flags`/`event_flags`, (2)
  phân xử chuyển trạng thái theo 3 tầng (Vỏ cha → Giới hạn thời gian nhóm → Lá) rồi gọi `Trace_Log()` ghi vết cờ nếu có sự kiện/lệnh/đổi lỗi/đổi trạng thái (`01/12/2026`), (3) phản xạ động cơ (`Motion_PID_Step_2ms`
  hay `Motion_BrakeHold`, tắt `FEAT_MOTOR_OUTPUT` thì thả trôi), (4) gọi `MPU6500_Tick()`.
- Luồng chính `Robot_MainExecute()` trong `while(1)` chạy liên tục: thực thi tác vụ "lúc vào lá" đúng 1 lần theo cờ
  `leaf_entered`, đọc cảm biến / flood fill rồi điền `g_robot.goal` + bật `cmd_flags` (`CMD_REQ_*` ghi sau cùng).

```mermaid
stateDiagram-v2
    [*] --> ST_BOOT_HW_CHECK : Robot_FSM_Init
    ST_BOOT_HW_CHECK --> ST_BOOT_IMU_CALIB : CMD_MAIN_STEP_DONE
    ST_BOOT_IMU_CALIB --> ST_BOOT_FLASH_LOAD : CMD_MAIN_STEP_DONE
    ST_BOOT_FLASH_LOAD --> ST_IDLE_READY : CMD_BOOT_DONE (OK)
    ST_BOOT_FLASH_LOAD --> ST_ERR_LOG_SAVE : CMD_BOOT_DONE (FAULT_HARD)

    ST_IDLE_READY --> ST_UI_BEEP_COUNT : EVT_UI_IR_PRESSED (ui_count=1)
    ST_UI_BEEP_COUNT --> ST_UI_BEEP_COUNT : EVT_UI_IR_PRESSED (ui_count++)
    ST_UI_BEEP_COUNT --> ST_UI_WAIT_WINDOW : CMD_MAIN_STEP_DONE (còi xong)
    ST_UI_WAIT_WINDOW --> ST_UI_BEEP_COUNT : EVT_UI_IR_PRESSED
    ST_UI_WAIT_WINDOW --> ST_UI_VALIDATE : hết 3 s (HSM_UI_WINDOW_TICKS)
    ST_UI_VALIDATE --> ST_PREP_WAIT_SAFE : CMD_UI_VALID
    ST_UI_VALIDATE --> ST_ERR_LOG_SAVE : CMD_REQ_ERROR (ERR_UI_INVALID)

    ST_PREP_WAIT_SAFE --> ST_PREP_ZERO_GYRO : an toàn 500 ms (HSM_PREP_SAFE_TICKS)
    ST_PREP_WAIT_SAFE --> ST_ERR_LOG_SAVE : quá 20 s (ERR_PREP_TIMEOUT)
    ST_PREP_ZERO_GYRO --> ST_RUN_DECIDE : EVT_GYRO_ZERO_DONE

    ST_RUN_DECIDE --> ST_STRAIGHT_CRUISE : CMD_REQ_STRAIGHT / CMD_REQ_RUN_QUEUE
    ST_RUN_DECIDE --> ST_CURVE_ENTRY : CMD_REQ_CURVE (FEAT_SMOOTH_CURVE)
    ST_RUN_DECIDE --> ST_PIVOT_TURN_90 : CMD_REQ_PIVOT_90
    ST_RUN_DECIDE --> ST_PIVOT_UTURN_180 : CMD_REQ_PIVOT_180
    ST_RUN_DECIDE --> ST_ALIGN_FRONT_WALL : CMD_REQ_ALIGN_FRONT
    ST_RUN_DECIDE --> ST_ALIGN_BACK_PUSH : CMD_REQ_ALIGN_BACK
    ST_RUN_DECIDE --> ST_RUN_CHECKPOINT : CMD_REQ_CHECKPOINT
    ST_RUN_DECIDE --> ST_RUN_GOAL_BEEP : CMD_REQ_GOAL_BEEP
    ST_RUN_DECIDE --> ST_RUN_FINISH : CMD_REQ_FINISH

    ST_STRAIGHT_CRUISE --> ST_CURVE_ENTRY : CMD_REQ_CURVE (CHAIN_ACCEPTED)
    ST_STRAIGHT_CRUISE --> ST_CURVE_ARC : EVT_PHASE_DONE (run_queue: Arbiter_DispatchQueueSeg)
    ST_CURVE_ENTRY --> ST_CURVE_ARC : EVT_PHASE_DONE
    ST_CURVE_ARC --> ST_STRAIGHT_CRUISE : EVT_PHASE_DONE (nối cua / run_queue: DispatchQueueSeg)
    ST_CURVE_ARC --> ST_CURVE_EXIT : EVT_PHASE_DONE (cua đơn)
    ST_STRAIGHT_CRUISE --> ST_STRAIGHT_BRAKE : EVT_PHASE_DONE / EVT_FRONT_WALL_STOP
    ST_CURVE_ENTRY --> ST_STRAIGHT_BRAKE : EVT_CURVE_BLOCKED / EVT_FRONT_WALL_STOP
    ST_STRAIGHT_BRAKE --> ST_RUN_DECIDE : EVT_MOTION_DONE
    ST_STRAIGHT_BRAKE --> ST_ERR_LOG_SAVE : quá 2,5 s (HSM_BRAKE_TIMEOUT_TICKS)
    ST_PIVOT_TURN_90 --> ST_RUN_DECIDE : EVT_MOTION_DONE
    ST_PIVOT_UTURN_180 --> ST_RUN_DECIDE : EVT_MOTION_DONE
    ST_ALIGN_FRONT_WALL --> ST_RUN_DECIDE : EVT_MOTION_DONE / quá 6 s
    ST_ALIGN_BACK_PUSH --> ST_ALIGN_BACK_ZERO : EVT_PHASE_DONE (áp phẳng, BACK_REZERO_GYRO)
    ST_ALIGN_BACK_ZERO --> ST_RUN_DECIDE : EVT_GYRO_ZERO_DONE (11/12/2026: quyết định ngay ở -54 mm, không tiến ra tâm ô)
    ST_ALIGN_BACK_PUSH --> ST_ALIGN_BACK_FWD : MRES_NO_WALL / MRES_WALL_FAIL
    ST_ALIGN_BACK_FWD --> ST_RUN_DECIDE : EVT_MOTION_DONE / EVT_FRONT_WALL_STOP
    ST_RUN_CHECKPOINT --> ST_RUN_DECIDE : CMD_MAIN_STEP_DONE (lưu Flash)
    ST_RUN_GOAL_BEEP --> ST_RUN_DECIDE : CMD_MAIN_STEP_DONE (Maze_StartReturn)
    ST_RUN_FINISH --> ST_IDLE_READY : CMD_REQ_IDLE

    ST_PAUSE_SAVE --> ST_PAUSE_WAIT_FLAT : CMD_MAIN_STEP_DONE (lưu Flash)
    ST_PAUSE_WAIT_FLAT --> ST_PAUSE_HOLD_3S : hết nhấc/va chạm (+ nút IR nếu FEAT_AUTO_RESUME=0)
    ST_PAUSE_HOLD_3S --> ST_PAUSE_WAIT_FLAT : bị nhấc lại
    ST_PAUSE_HOLD_3S --> ST_PAUSE_RESUMING : EVT_STILL_3S_DONE (3 s)
    ST_PAUSE_RESUMING --> ST_RUN_DECIDE : CMD_MAIN_STEP_DONE (Motion_SetOriginISR)

    ST_ERR_LOG_SAVE --> ST_ERR_ALARM_BEEP : CMD_MAIN_STEP_DONE
    ST_ERR_ALARM_BEEP --> ST_IDLE_READY : CMD_MAIN_STEP_DONE (còi xong)
```

Quy trình tầng Vỏ cha (kiểm tra trước khi vào switch lá ở `Robot_DecideNextState`):
1. Ngoài `SUPER_BOOT`: nhận `CMD_REQ_ERROR` → `ST_ERR_LOG_SAVE`; có `FAULT_HARD_MASK` ở `SUPER_ACTIVE_RUN` hoặc `GRP_STBY_PREPARE` → `ST_ERR_LOG_SAVE(ERR_HW)`; nhận `CMD_REQ_IDLE` → `ST_IDLE_READY`.
2. Lưới an toàn của `SUPER_ACTIVE_RUN`: bất kỳ `FAULT_SAFETY_ALL` (`FAULT_LIFTED | FAULT_CRASHED | FAULT_ENC_SLIP`) → xóa `cmd_flags`, ghi `pause_faults`, chuyển sang `ST_PAUSE_SAVE` (**ngoại lệ duy nhất**: ở `ST_ALIGN_BACK_PUSH` chỉ xét `FAULT_LIFTED` vì lùi ép tường có va chạm/bánh đứng là bình thường). Nếu có `FAULT_MOTION_ABORT` → `ST_ERR_LOG_SAVE(ERR_MOTION_ABORT)`.
3. Giới hạn thời gian nhóm / lá (tầng 2): `GRP_STBY_PREPARE` quá `HSM_PREP_TIMEOUT_TICKS` (20 s) → `ERR_PREP_TIMEOUT`; `GRP_RUN_CURVE` / `GRP_RUN_PIVOT` quá 4 s, `ST_STRAIGHT_CRUISE` quá `leaf_timeout_ticks`, hoặc `ST_STRAIGHT_BRAKE` quá `HSM_BRAKE_TIMEOUT_TICKS` (**2500 ms**, thêm 01/12/2026) → `FAULT_MOTION_TIMEOUT` / `ERR_MOTION_TIMEOUT`; `GRP_RUN_ALIGN` quá `HSM_ALIGN_TIMEOUT_TICKS` (6 s) → về `ST_RUN_DECIDE(MRES_FAILED)` (không phải lỗi cứng).

| Nhóm / Trạng thái chính | Việc làm ở luồng chính & ngắt | Chuyển sang |
| :--- | :--- | :--- |
| `SUPER_BOOT` (`ST_BOOT_*`) | Kiểm tra phần cứng, gọi `MPU6500_Setup()`, in boot info (`MM_PrintBootInfo`), khóa động cơ tuyệt đối | `ST_IDLE_READY` / `ST_ERR_LOG_SAVE` |
| `ST_IDLE_READY` | Phanh giữ (`Motion_BrakeHold`), nhận lệnh qua `UART_TryRead`: `'L'` bật/tắt `FEAT_MAZE_LOG` (in `MAZE_LOG=ON/OFF`), ký tự khác (`'M'`) → `Maze_SendMap()`. Có `EVT_UI_IR_PRESSED` → | `ST_UI_BEEP_COUNT` (`ui_count=1`) |
| `ST_UI_BEEP_COUNT` / `WAIT_WINDOW` | Kêu đủ `ui_count` tiếng (`MM_Beep_Press`); che thêm lại quay về `BEEP_COUNT`; hết 3 s không che (`HSM_UI_WINDOW_TICKS`) → | `ST_UI_VALIDATE` |
| `ST_UI_VALIDATE` | `MM_Mode_Validate(ui_count)` kiểm tra phần cứng + Flash; hợp lệ thì đặt `run_mode`, MODE 3 kêu dài `MM_Beep_Confirm()`, chờ còi im → | `ST_PREP_WAIT_SAFE` / `ST_ERR_LOG_SAVE` |
| `ST_PREP_WAIT_SAFE` / `ZERO_GYRO` | Chờ bỏ tay (`MM_HandOnLeftEye() == 0`), hết `FAULT_LIFTED | FAULT_IMU_UNCALIB`, xe đứng yên liên tục 500 ms (`HSM_PREP_SAFE_TICKS`), báo `"CHO CHAY"` mỗi 3 s (`START_WAIT_REPORT_MS`); đạt → `Gyro_Zero_ISR_Begin` → xong thì `Motion_SetOriginISR()` | `ST_RUN_DECIDE` (`MRES_NONE`) |
| `ST_RUN_DECIDE` | Lượt mới: gọi `MM_Mode_Start(run_mode)`; sau tạm dừng: `Maze_OnResume()`; sau đó `Maze_OnEnterDecide(last_motion_result)` tính flood fill & gửi `CMD_REQ_*` | Các nhóm chuyển động / `CHECKPOINT` / `GOAL_BEEP` / `FINISH` |
| `ST_STRAIGHT_*` / `ST_CURVE_*` | Ngắt chạy `Motion_PID_Step_2ms` (kèm `Wall_FrameSlew`, `PostEdge_Update` có pha tâm ô, `SideWallHold_Update` chốt vách bên ô k, `Wall_CenterOffset` vùng chết liên tục 10 mm, `Straight_HeadI`; riêng đoạn chéo `is_diag=1` dùng `straight_diag_lat_mm` + `Diag_PillarAvoid` + `DiagPost_Update`). Khi `rq_active=1` (MODE 2 `run_queue[]`), `Arbiter_DispatchQueueSeg()` tự chuyển `ST_STRAIGHT_CRUISE ↔ ST_CURVE_ARC` ngay trong ngắt TIM9 (0 ms trễ); khi `rq_active=0`, luồng chính gọi `Maze_SenseWalls_OnStraight()` | `ST_CURVE_*` / `ST_STRAIGHT_BRAKE` / `ST_RUN_DECIDE` |
| `ST_PIVOT_*` / `ST_ALIGN_*` | Quay tại chỗ 90°/180°, căn tường trước (`Motion_LoadAlignFront`), hoặc áp lưng tường sau (`BACK_PUSH` → `BACK_ZERO` → quyết định ngay; chỉ nhánh hỏng mới qua `BACK_FWD`), timeout nhóm `ALIGN` = 6 s | `ST_RUN_DECIDE` |
| `ST_RUN_CHECKPOINT` / `GOAL_BEEP` / `FINISH` | `CHECKPOINT` lưu Flash `FLASH_SAVE_GOAL`; `GOAL_BEEP` kêu `MM_Beep_Goal()` rồi `Maze_StartReturn()`; `FINISH` lưu `EXPLORED` (MODE 1/3), tự gửi map khi `FEAT_MAZE_LOG` bật → | `ST_RUN_DECIDE` / `ST_IDLE_READY` |
| `ST_PAUSE_*` | `Maze_OnPauseRecordPose`, in tọa độ + số liệu va chạm, lưu Flash `FLASH_SAVE_LIFTED` (bỏ qua ở MODE 2), chờ đặt phẳng & đứng yên 3 s (`MM_Still_Holding_ISR`), `Motion_SetOriginISR()` | `ST_RUN_DECIDE` |
| `ST_ERR_*` | In `"LOI: ..."`, gọi `Trace_Dump()` in 64 bản ghi `#TRACE_BEGIN..END` (chỉ khi `APP_MAZE_LOG = 1` & `FEAT_MAZE_LOG` bật, mọi lỗi trừ `ERR_UI_INVALID`), lưu Flash `ERROR` (bỏ qua ở MODE 2) & tự gửi map nếu `FEAT_MAZE_LOG` bật, kêu 3 bíp lỗi `MM_Beep_Error()` | `ST_IDLE_READY` |

Thời gian trong ngắt dùng `g_robot.tick_2ms` (1 tick = 2 ms, không gọi `HAL_GetTick` trong ISR); luồng chính dùng `HAL_GetTick()` so
hiệu không dấu 32 bit; không có `HAL_Delay` trong HSM hay Mode Manager.

## 3. Chọn chế độ bằng số lần che mắt IR trái

Quy tắc nhận 1 lần che (`MM_UI_Debounce_ISR` trong ngắt TIM9, cập nhật 01/12/2026): `adc_value[1]` (thô) > `UI_IR_PRESS_RAW` (**3300**, mép thân ~1,4 cm) liên tục
`UI_DEBOUNCE_MS` (30 ms = 15 tick), và trước đó tay đã rời đi (< `UI_IR_RELEASE_RAW` **2700**, > ~2,2 cm; sau khi bật nguồn cũng phải bỏ
tay một lần thì `ui_armed` mới lên 1 — nâng từ 2000/1500 vì với LED mới, vách trái ở ô xuất phát đọc IRL ~1510, lệch về vách đọc ~2600). Giữ tay mãi chỉ tính 1 lần.

Còi (`MM_Buzzer_Update`): mỗi lần che phát 1 tiếng `BUZZ_ON_MS` (250 ms) qua `MM_Beep_Press()`. Nếu che nhanh hơn còi ở
`ST_UI_BEEP_COUNT`, `ui_count` tăng tiếp và vòng lặp chính phát lần lượt từng tiếng cách nhau tối thiểu `UI_BEEP_GAP_MS`
(300 ms) — số tiếng nghe được luôn bằng số lần che.

Khi hết cửa sổ 3 s và vào `ST_UI_VALIDATE`, `MM_Mode_Validate(n)` kiểm tra khi xe vẫn đứng yên:

Với 1, 2, 3 lần che, `MM_Mode_Validate` kiểm tra phần cứng trước: `imu_ready` = 0 → `"IMU loi: MPU6500 khong tra loi (I2C)"`;
`motor_hw_ok` = 0 → `"dong co bi khoa (CubeMX chua doi chan PB0/PA3)"`. Qua được mới xét bản đồ:

| Số lần che | Kiểm tra theo thứ tự | Hợp lệ | Bị từ chối |
| :---: | :--- | :--- | :--- |
| 1 | `Flash_LoadMap` = OK → `Maze_ImportMap` nhận bản đồ | MODE 1: in `"Che 1 lan: MODE 1 …"`, gửi `CMD_UI_VALID` | `"Flash trong, chua co map…"` hoặc `"map trong Flash hong…"` |
| 2 | `Flash_LoadMap` = OK → cờ `FLASH_MAP_HAS_PATH` → `Maze_ImportMap` → `Maze_HasPath()` | MODE 2 | `"Flash trong…"`, `"map do, chua co duong toi dich…"`, `"map trong Flash hong…"` |
| 3 | Không đọc Flash | MODE 3: 1 tiếng dài `CONFIRM_LONG_BEEP_MS` (1000 ms) qua `MM_Beep_Confirm()`; chờ còi tắt mới gửi `CMD_UI_VALID` | Chỉ khi lỗi phần cứng ở trên |
| 0 hoặc ≥ 4 | — | — | `"che qua 3 lan…"` / `"che 0 lan"` |

Bị từ chối: in `"Che N lan: KHONG CHAY - <lý do>"`, `Robot_RequestError(ERR_UI_INVALID)` → `ST_ERR_LOG_SAVE` → 3 tiếng lỗi
(`ST_ERR_ALARM_BEEP`) → `ST_IDLE_READY`. **Không lưu Flash, không gửi bản đồ, xe không chạy.** Lưu ý: với MODE 1 / 2,
`MM_Mode_Validate` đã chép bản đồ Flash vào RAM ngay khi kiểm tra.

## 4. Các lượt chạy và điểm lưu Flash

| Chế độ | Bắt đầu (`MM_Mode_Start`) | Trong lượt | Kết thúc (`ST_RUN_FINISH`) |
| :--- | :--- | :--- | :--- |
| MODE 3 – dò map mới | `Maze_Init()` (xóa bản đồ RAM, xe (0,0) hướng Bắc), in, **`MM_Save_Map(FLASH_SAVE_NEW)`** (bản đồ trống đè bản cũ) | Mỗi lần chạm đích: `ST_RUN_CHECKPOINT` → **`MM_Save_Map(GOAL)`** | Về (0,0), quay mũi về Bắc → **`MM_Save_Map(EXPLORED)`**, gửi bản đồ, `ST_IDLE_READY` |
| MODE 1 – dò tiếp | `Maze_StartContinue(0, 0, Bắc)` (giữ bản đồ đã nạp; `MODE1_START_AT_SAVED_POS` = 1 thì xuất phát từ ô / hướng lưu cuối). Nếu bản đồ đã `Maze_IsExplored()` vẫn chạy (`"map da du: di kiem tra lai"`) | Như MODE 3 | Như MODE 3 |
| MODE 2 – chạy nhanh + về | `Maze_StartSpeedRun()` (cần đường chỉ qua cạnh đã biết; xe (0,0) hướng Bắc; từ 04/12/2026 **khóa chỉ-đọc bản đồ** `Phase_ReadOnlyMap` và tính sẵn Dijkstra 3D 1 lần lúc xuất phát) | **Không bao giờ ghi bản đồ / không lưu Flash** (kể cả khi tạm dừng hoặc lỗi) | Tới đích: `ST_RUN_GOAL_BEEP` (250 / 500 / 250 ms) → `Maze_StartReturn()` (quay 180° tại chỗ, đi đường ngắn nhất đã biết về (0,0)) → quay mũi về Bắc → gửi bản đồ, `ST_IDLE_READY` |

Ngoài ra: bị khóa an toàn trong lượt (`ST_PAUSE_SAVE`) → **`MM_Save_Map(LIFTED)`** (**bỏ qua khi `run_mode == MODE_2`** từ 04/12/2026); lỗi trong lượt (`ST_ERR_LOG_SAVE` khi `run_active == true`) → **`MM_Save_Map(ERROR)`** (**cũng bỏ qua khi `run_mode == MODE_2`** từ 04/12/2026 để không bao giờ ghi đè bản đồ Flash đã dò sẵn). Mọi thao tác ghi Flash qua `MM_Save_Map` đều bị cổng `FEAT_FLASH_AUTOSAVE` kiểm soát (mặc định bật) và luôn chạy trong trạng thái tĩnh của HSM khi động cơ đã phanh (`Motion_BrakeHold`).

Giai đoạn bên trong bộ giải (`MazePhase`): `SEARCH_GOAL` (đi tới tâm) → `SEARCH_START` (về (0,0)). Về tới (0,0),
`Phase_Advance` so độ dài đường ngắn nhất chỉ qua cạnh đã biết với đường lạc quan: bằng nhau (đường đã chắc chắn ngắn
nhất) hoặc đã đủ `MAZE_MAX_ROUNDS` (3) vòng → `DONE`; ngược lại thêm một vòng `SEARCH_GOAL`. `SPEED_RUN` và `RETURN`
về `DONE` khi tới đích của mình.

## 5. Giải mê cung: chạy liên tục và cua cong nối tiếp

Bản tóm tắt theo thứ tự thời gian, kèm bảng "tình huống → hàm được gọi" và danh sách hàm không được dùng khi đang chạy:
[maze-run.md](maze-run.md).

### 5.1 Điều phối giải mê cung dưới HSM (`act` và `maze_report`, 30/11/2026)

Từ 30/11/2026, `solving_maze.c` không còn chạy `Maze_Step()` riêng mà chỉ phản ứng theo hook của HSM (`Maze_OnEnterDecide`
khi vào `ST_RUN_DECIDE`, `Maze_SenseWalls_OnStraight` trong `ST_STRAIGHT_*` / `ST_CURVE_*`), dùng biến nội bộ `act`
(`ACT_NONE..ACT_STOP`) để nhớ lệnh vừa giao và cập nhật `maze_report` (`MAZE_STATE_*` `0..11`, bổ sung `MAZE_STATE_BACK_ALIGN`)
phục vụ `#STATE` của `maze_viewer.py`:

```mermaid
stateDiagram-v2
    [*] --> ACT_NONE : Maze_Init / StartContinue / StartSpeedRun / OnResume
    ACT_NONE --> ACT_STRAIGHT : Decide (d == rob_h) -> CMD_REQ_STRAIGHT
    ACT_NONE --> ACT_PIVOT : Decide (rẽ/quay đầu không có tường trước) -> CMD_REQ_PIVOT_*
    ACT_NONE --> ACT_ALIGN_FRONT : Decide (quay đầu và có tường trước) -> CMD_REQ_ALIGN_FRONT
    ACT_ALIGN_FRONT --> ACT_PIVOT : ST_RUN_DECIDE tiếp theo -> Pivot_Start
    ACT_PIVOT --> ACT_ALIGN_BACK : U-turn xong + MAZE_BACK_ALIGN_ON_UTURN=1 + có tường sau -> CMD_REQ_ALIGN_BACK
    ACT_PIVOT --> ACT_NONE : quay xong -> Decide tiếp
    ACT_ALIGN_BACK --> ACT_NONE : về tâm ô xong -> Decide tiếp
    ACT_STRAIGHT --> ACT_STRAIGHT : nối cua thành công -> Straight_FromCorner
    ACT_STRAIGHT --> ACT_NONE : ST_RUN_DECIDE (Straight_Done) -> Decide tiếp
    ACT_NONE --> ACT_CHECKPOINT : chạm đích dò map -> CMD_REQ_CHECKPOINT
    ACT_CHECKPOINT --> ACT_NONE : ST_RUN_DECIDE tiếp theo -> Decide tiếp
    ACT_NONE --> ACT_STOP : DONE -> CMD_REQ_GOAL_BEEP / FINISH, hoặc ERR_NO_PATH
```

### 5.2 `Maze_OnEnterDecide` và `Decide` – xe đứng ở tâm ô (`ST_RUN_DECIDE`)

```mermaid
flowchart TD
    A["Vào ST_RUN_DECIDE: Maze_OnEnterDecide(last_motion_result), đặt Motion_SetProfile (RUN / SEARCH)"] --> A0{"act trước đó?"}
    A0 -->|"ACT_STRAIGHT"| SD["Straight_Done: chốt ô, mở cạnh / ghi tường trước"]
    A0 -->|"ACT_PIVOT"| PV["rob_h = pv_new_h; nếu quay đầu + tường sau -> ACT_ALIGN_BACK"]
    A0 -->|"ACT_ALIGN_FRONT"| AF["Pivot_Start quay 180 độ"]
    SD --> B
    PV -->|"không back-align"| B
    A0 -->|"ACT_NONE / CHECKPOINT / ALIGN_BACK (thành công: at_back_wall) / BACK_TO_CENTER"| B
    B["Decide ở tâm ô rob_x rob_y (hoặc áp đuôi tường sau), hướng rob_h: tường trước HW_FrontMM < 51 mm ghi đè; vách bên <= 80 mm chỉ khi at_back_wall"] --> SP{"save_pending (vừa đi xuyên ô đích)?"}
    SP -->|"có, dò map"| SP1["ACT_CHECKPOINT -> CMD_REQ_CHECKPOINT (lưu Flash GOAL)"]
    SP -->|"không"| BW{"at_back_wall và bước kế không phải đi thẳng?"}
    BW -->|"có"| BW1["ACT_BACK_TO_CENTER: tiến BACK_FWD_MM 54 mm ra tâm ô"]
    BW -->|"không"| E{"Ô hiện tại là đích của giai đoạn?"}
    E -->|"có"| F["Phase_Advance"]
    F -->|"vừa xong SEARCH_GOAL"| F1["ACT_CHECKPOINT -> CMD_REQ_CHECKPOINT (lưu Flash)"]
    F -->|"khác"| G
    E -->|"không"| G{"Giai đoạn = DONE?"}
    G -->|"có, ở 0 0 và chưa nhìn Bắc"| G1["Turn_Toward Bắc"]
    G -->|"có, còn lại"| G2["ACT_STOP -> CMD_REQ_GOAL_BEEP (MODE 2) hoặc CMD_REQ_FINISH"]
    G -->|"không"| H["Flood_Fill, Plan_BestDir"]
    H -->|"không có hướng, MODE 1 / 3"| H0["Map_ForgetRecent: xóa tường MAZE_RECOVER_CELLS (2) ô ghi gần nhất, đọc lại, tính lại"]
    H -->|"không có hướng, MODE 2 / hết lượt gỡ"| H1["ACT_STOP -> Robot_RequestError(ERR_NO_PATH)"]
    H -->|"đi thẳng"| H2["Straight_Start n = Plan_StraightCells (trừ 10 mm nếu dừng trước tường đã biết; từ tường sau: start_off_mm 54) -> CMD_REQ_STRAIGHT"]
    H -->|"trái / phải / quay đầu"| H3["Turn_Toward: quay đầu chọn phía rộng (Uturn_Deg theo Motion_GetLateralMM), quay tại chỗ; dò map: QUAY 90 DU PHONG"]
    H3 -->|"chỉ khi MAZE_ALIGN_ON_FRONT_WALL!=0 (đã tắt 01/12) + tường trước"| H4["CMD_REQ_ALIGN_FRONT rồi PIVOT_180"]
```

Trong lượt chạy bình thường, `ST_RUN_DECIDE` chỉ xảy ra khi xe **đã dừng** ở tâm ô (hoặc áp đuôi tường sau ở −54 mm sau
lùi ép tường thành công, `at_back_wall`, từ 11/12/2026): lúc xuất phát, sau quay đầu (và căn lưng nếu có), sau khi cua bị
chặn hoặc không kịp cua (`CHAIN_REFUSED`), sau khi xe bị tường trước chặn (`MRES_FRONT_WALL`), sau khi chạy tiếp từ tạm
dừng, hoặc ở MODE 2 khi chạm đích. Khi dò map, từ 12/12/2026 (`MAZE_EXPLORE_NO_STOP_TURN` = 1) xe **không dừng ở ô đích**:
`Straight_Replan` đổi giai đoạn ngay lúc đọc ô đích (`Explore_PassGoal`), lần lưu Flash `GOAL` hoãn tới lần dừng kế tiếp
(`save_pending`, bước 1a của `Decide`). Đầu `Maze_OnEnterDecide` luôn gọi `Motion_SetProfile()` chọn
`MPROF_RUN` nếu đang `MAZE_PHASE_SPEED_RUN`, ngược lại `MPROF_SEARCH` (01/12/2026) trước khi tính điểm hãm hay gửi lệnh mới.
Từ 04/12/2026:
- Tìm đường dùng **Dijkstra 3D có trọng số** (`MAZE_WEIGHTED_PATH = 1`, `1024` trạng thái `(x, y, hướng)`, bảng chi phí đoạn thẳng lõm `straight_cost_tab[16]` + phạt cua `MAZE_W_TURN_NORM = 26` / `MAZE_W_TURN_WIDE = 16` / `MAZE_W_UTURN = 80`, cache qua `(plan_dirty, plan_ph, plan_opt)`) để ưu tiên hành lang thẳng dài và cua rộng thay vì chỉ đếm số ô như BFS 2D.
- Ở `MODE 2` (`Phase_ReadOnlyMap`: `SPEED_RUN` và `RETURN`), `Decide` **không ghi tường mới** từ cảm biến vào `maze_map`, đường đã được tính sẵn từ lúc `Maze_StartSpeedRun()` / `Maze_StartReturn()`, và `Maze_OnEnterDecide(MRES_RECOVER)` **chặn phục hồi** (dừng ngay với `ERR_MOTION_ABORT` thay vì cố quay/chạy tiếp).
- **Gỡ lỗi MODE 1 / MODE 3** (MODE 3 đồng bộ từ 12/12/2026, `Mode_CanRecover`): lỗi chuyển động (lệch hướng, quá giờ) được bộ phân xử gỡ (`Try_Recover` → `MRES_RECOVER`, in `MODE n LOI: ...`), bộ giải chốt ô, xóa tường `MAZE_RECOVER_CELLS` (**2**, người dùng đổi từ 5) ô ghi gần nhất rồi dò tiếp; "không còn đường" cũng xóa rồi tính lại. Tối đa `MAZE_RECOVER_MAX` (3) lần / lượt, quá thì `ST_ERR_LOG_SAVE`.

Rẽ 90° tại chỗ chỉ còn ở các trường hợp xe đang đứng sẵn ở ô góc như vậy; khi dò map mỗi lần như thế in `QUAY 90 DU PHONG lan N`.

### 5.3 `Maze_SenseWalls_OnStraight` – đi thẳng, đọc tường, tính lại, nối cua

Mỗi đoạn thẳng có gốc là tâm ô bắt đầu (`st_x0`, `st_y0`, hướng `st_h`); tâm ô thứ k cách gốc k × 180 mm (trừ `MAZE_STOP_SHORT_MM` = 10 mm nếu ô đích cuối cùng có tường trước đã biết — `Straight_Send`, 01/12/2026). Từ 13/12/2026,
điểm đọc tường là **`MAZE_SENSE_BEFORE_MM = 115 mm`** trước tâm ô (lịch sử 91,5 → 105 → 130 → 115; ở 130 ô thứ 2 sau cua hay bị ghi vách ảo vì tia mắt bên còn quá gần cột phía sau). Cửa sổ nối cua `115 − 81,8 + 6 = 39,2 mm`. Vách bên ô k được bộ theo dõi trong ngắt (`SideWallHold_*`, `pid.c`) chốt trước điểm đọc: cửa sổ có tường 125 → 115 mm lấy trung bình 5 mẫu mới nhất, cửa sổ không tường 180 → 115 mm, mâu thuẫn → có tường (chi tiết: [maze-run.md](maze-run.md) mục 4). Riêng ở `MODE 2` (`Phase_ReadOnlyMap`, từ 04/12/2026), `Maze_SenseWalls_OnStraight` bỏ qua `Straight_SenseCell()` và chỉ gọi `Straight_Replan()` để nối cua theo bản đồ đã nạp.

```mermaid
flowchart TD
    A["Mỗi vòng lặp Robot_MainExecute ở ST_STRAIGHT_* / ST_CURVE_*"] --> B{"st_curving?"}
    B -->|"có, HW_CurveExits đã đổi"| C["Straight_FromCorner: đoạn mới gốc tại ô góc"]
    B -->|"có, chain_status == CHAIN_REFUSED"| C1["st_curving = false, st_cells = ch_k (dừng ở tâm ô góc)"]
    B -->|"có, đang tiếp cận / trong cung"| E["Chờ ra cung hoặc chờ chuyển sang ST_RUN_DECIDE"]
    B -->|"không"| F
    C --> F["traveled = HW_Traveled()"]
    C1 --> F
    F --> G{"st_sensed < st_cells và traveled >= (k + 1) x 180 - 115?"}
    G -->|"có"| H["Straight_SenseCell k (bỏ qua ở MODE 2): trái/phải theo Motion_GetSideWallConfirmed (dự phòng số đọc chưa IIR, <= 80 mm), trước HW_FrontMM < 200 mm"]
    H --> I["Straight_Replan k (Dijkstra 3D có cache)"]
    I --> G
    G -->|"không"| J["Chờ ngắt HSM phát EVT_PHASE_DONE / EVT_MOTION_DONE -> ST_RUN_DECIDE"]
```

`Straight_Replan(k)` sau khi đọc ô k:

```mermaid
flowchart TD
    A["Plan_EnsureDist (Dijkstra 3D, chỉ tính lại khi plan_dirty)"] --> B{"Ô k là đích?"}
    B -->|"có, dò map (MAZE_EXPLORE_NO_STOP_TURN)"| PG["Explore_PassGoal: tính tiếp như ô thường; sau đó Phase_Advance, save_pending"]
    PG --> C
    B -->|"có, MODE 2 / tắt cờ"| STOPK["want = k: dừng ở tâm ô k"]
    B -->|"không"| C["d = Plan_BestDir tại ô k, hướng st_h"]
    C -->|"d = st_h"| D["want = k + Plan_StraightCells"]
    C -->|"d = trái hoặc phải"| E["Straight_ChainTurn k, d -> HW_ChainCurve (CMD_REQ_CURVE; emg nếu k = 1 ngay sau cua, force khi dò map)"]
    E -->|"HSM: CHAIN_ACCEPTED"| E1["st_curving = true, sang ST_CURVE_ENTRY, thoát"]
    E -->|"HSM: CHAIN_REFUSED (lệnh trễ, quá nhanh khi không force, hoặc tắt FEAT_SMOOTH_CURVE)"| E2["HSM tự chốt đích = tâm ô góc; Main gỡ st_curving"]
    C -->|"quay đầu / không có hướng"| STOPK
    D --> F["Cập nhật st_cells = want, Straight_SetSlow k, want -> Straight_Send (HW_Straight)"]
    STOPK --> F
```

`Straight_SetSlow(k, want)` – **điểm hãm**. Từ 12/12/2026 điểm hãm là **đầu cung** của ô góc (`HW_CurveD()` = `Curve_NormalD()` = 81,8 mm trước tâm ô góc), không còn là điểm đọc: xe tới điểm đọc (115 mm) còn nhanh hơn tốc độ vào cua, sau khi quyết định rẽ mới hãm trong ~33 mm; `Motion_ChainCurve` kiểm đúng đường hãm này. Tốc độ vào cua `Smooth_Turn_Speed()` theo hồ sơ đang chọn — không quá tốc độ giai đoạn; gọi tắt là v_vao bên dưới:
1. Tìm ô j đầu tiên trong k+1..want "có thể phải rẽ ở đó":
   - j = want (ô cuối kế hoạch) và kế hoạch ở ô đó là rẽ trái/phải (`Plan_CornerTurnDir`), hoặc
   - đang khám phá và ô j **chưa biết tường trước** (`Cell_Undecided`). Tường bên chưa biết không tính: với tìm đường lạc quan, thấy thêm vách bên không thể làm đi thẳng kém đi; chỉ tường trước mới buộc rẽ / quay đầu.
2. Không có ô nào: coi j = want (ô dừng).
3. j − k < `MAZE_FAST_MIN_CELLS` (2) và xe không nhanh hơn v_vao + 5 mm/s → đặt điểm hãm `slow_mm = 0, slow_v = v_vao`:
   giữ đều v_vao từ bây giờ (không tăng tốc rồi hãm lại trong 1 ô).
4. Ngược lại, nếu tìm được ô j → điểm hãm tại đầu cung ô j (`j × 180 − 81,8 mm`) với v_vao; nếu không → bỏ điểm hãm (chỉ hãm
   dừng ở đích đoạn theo quãng còn lại).

Hệ quả (cập nhật 01–04/12/2026): khi dò vùng chưa biết, xe chạy đều ở tốc độ vào cua của `MPROF_SEARCH`; chỉ nhanh hơn (tới `MAZE_SEARCH_SPEED_MMS` **800** / `MAZE_RUN_SPEED_MMS` **2000** / `MAZE_RETURN_SPEED_MMS` **800 mm/s**) trên các đoạn thẳng đã biết dài ≥ 2 ô. Ô phải dừng (ngõ cụt) còn `115 − 10 = 105 mm` từ điểm đọc để hãm (ở ~584 mm/s cần ~64 mm với `MPROF_SEARCH` hãm `3400 mm/s²`). Khi chạy nhanh **2000 mm/s** (`MPROF_RUN`, hãm `4500 mm/s²`, trong vùng bám phanh thực tế `4430–4560 mm/s²` đo ngày 05/12/2026), các ô rẽ đã biết có điểm hãm từ ~3 ô trước. Dò map (`MAZE_EXPLORE_FORCE_CURVE` = 1) không từ chối nối cua vì quá nhanh: hãm hết mức, không kịp thì vào cung nhanh hơn bảng (đếm `curve_force_fast_n`).

### 5.4 Cua cong nối tiếp và hồ sơ tốc độ (`Motion_ChainCurve`, `Curve_Update`, `MPROF_*`)

```mermaid
flowchart LR
    A["Đi thẳng, tới điểm đọc ô góc: trục cách tâm ô góc 115 mm"] --> B["Motion_ChainCurve: kiểm tra còn >= -6.0 mm tới đầu cung và hãm kịp về v đầu cung (MP->decel_mms2; dò map force_arc bỏ qua kiểm tốc độ)"]
    B --> C["ST_CURVE_ENTRY: PostEdge_Update (nếu s < arc0 - 8 mm), hãm về v đầu cung, kiểm tra mắt bên phía rẽ tại 91.5 mm (<= 80 mm)"]
    C -->|"phía rẽ có tường"| C1["EVT_CURVE_BLOCKED -> ST_STRAIGHT_BRAKE tới tâm ô góc, MRES_CURVE_BLOCKED"]
    C --> D["ST_CURVE_ARC: khởi tạo y0 từ vách lưng (<= 60 mm), cung L 140 mm (D = 81.8 mm), độ cong pi/L sin2, v theo bảng hồ sơ"]
    D --> E["Hết cung: EVT_PHASE_DONE -> Motion_LoadChainExit trong TIM9 (chiếu ds_exit vào gốc đoạn mới)"]
    E --> F["ST_STRAIGHT_CRUISE hướng mới, gốc = tâm ô góc, traveled ~ D = 81.8 mm, giữ v cuối cung"]
    F --> G["Luồng chính: Straight_FromCorner, đọc ngay ô sau cua (đã qua điểm đọc) bằng số đọc chưa IIR"]
    G -->|"phải rẽ ngay ở ô 1"| H["Cua khẩn cấp (emg_arc, CURVE_EMG_*): bắt đầu ngay điểm ra cung, chân vào 98.2 / ra 81.8 mm"]
```

Hình học (hằng `CURVE_*`, cập nhật 11/12/2026): người dùng đưa `CURVE_ARC_LEN_MM` từ 130 trở lại **L = 140 mm** (quỹ đạo cua bản `testflastspeed` `993ac19`, cua dò map 130 bị lệch / ra cua sát tường); đầu cung cách tâm ô góc **D = 81,8 mm**; bán kính nhỏ nhất **R_min = 44,6 mm** ở giữa cung, bánh trong **+0,15 v**. Ngoài ra:
- **Khởi tạo lệch ngang đầu cung `y0`** (`Curve_Update` lúc chuyển `CV_APPROACH → CV_ARC`): nếu có vách lưng ô góc `d_out <= 60 mm`, khởi tạo `y0` (kẹp `±12 mm`) để bộ bám ngang trong cung kéo xe về đúng tâm hành lang ra. Không có vách lưng thì `y0 = 0`; cờ `CURVE_Y0_FROM_LAT` (13/12/2026, **mặc định 0**) khi bật sẽ lấy `y0` từ lệch ngang ước lượng `lat_est_mm` (kẹp 10 mm) — giữ để thử A/B trên xe.
- **Cua khẩn cấp (`CURVE_EMG_ENABLE` = 1, 12/12/2026)**: cua thường ra cung ở 98,2 mm trước tâm ô kế tiếp, đã qua điểm đọc của ô đó. Nếu phải rẽ ngay ở ô kế tiếp, `Motion_ChainCurve(..., emg = 1, ...)` chạy cung C² lệch (`L1` 96,7 / `L2` 57,2 mm, `R_min` 49,0 mm, tính 1 lần bởi `Curve_EmgGeom`) bắt đầu ngay điểm ra cung trước và ra như cua thường, nên có thể nối bậc thang trái – phải liên tục. Nhận lệnh trễ tới `CURVE_EMG_LATE_MM` (15 mm) sau đầu cung.
- **Chiếu lệch dọc khi ra cung `ds_exit`** (`Curve_ChainExitParams`): dịch `move_start_mm` theo `Clamp(cv_dir × (cv_y − cv_yr), ±15 mm)` để chuỗi cua liên tiếp (zíc-zắc / chữ U) không tích lũy sai số ngang sang dọc, và gọi `PostEdge_Reset()` cho hành lang mới.
- **Đồng bộ cạnh cột trong pha tiếp cận**: khi `post_edge_enable != 0` và `s < cv_s_arc0 − 8 mm`, `CV_APPROACH` chạy `PostEdge_Update()` dịch `cv_start`; khi `post_edge_enable == 0` (cua đơn test), dùng dự phòng `CURVE_EDGE_POS_MM = 156 mm` (12/12/2026, cùng mốc `POST_EDGE_OFFSET_MM` 24; cửa sổ `CURVE_EDGE_MAX_CORR_MM = 20 mm`).

**3 hồ sơ tốc độ (`MPROF_BASE / SEARCH / RUN`)**: mỗi hồ sơ dựng 1 bảng 71 điểm `cv_vprof_tab[3][71]` riêng (`Curve_Profile`, tự tính theo `CURVE_ARC_LEN_MM = 140 mm` trong `Motor_Init`). Số liệu theo `pid.h` hiện tại (13/12/2026):

| Hồ sơ | Hãm / Ramp tâm / Ramp lái (mm/s²) | `wheel_max` / `a_lat` / `a_wheel` / `exit_accel` | Cua 90° thường (`L = 140`) |
| :--- | :--- | :--- | :--- |
| `MPROF_BASE` (test, `Curve_Test`) | 1000 / 3500 / 3500 | 450 / 3000 / 1500 / 1000 | vào 335 / giữa 243 mm/s |
| `MPROF_SEARCH` (dò map & quay về) | 3400 / 3800 / 3800 | 450 / 3000 / 1500 / 1000 (11/12/2026, như BASE) | vào 339 / giữa 243 / ra 335 mm/s, khóa `MP_SEARCH_CURVE_VMAX_MMS` 400 |
| `MPROF_RUN` (chạy nhanh tới đích) | 4500 / 5000 / 8000 | 2200 / 4000 / 4500 / 4500 (11/12/2026) | mỗi loại cua 1 bảng riêng + khóa `MP_RUN_VMAX_*`: SS90 630, SS180 590, SD45 900, SD135 610, DD90 560, cung rộng 820 mm/s |

Điều kiện nhận nối cua (`Motion_ChainCurve(dir, corner_mm, exit_mm, wide, emg, force)` trong ngắt TIM9): `FEAT_SMOOTH_CURVE` bật; khoảng còn tới đầu cung `room` ≥ `CURVE_CHAIN_MIN_MM` (**−6,0 mm** — bắt mềm đầu cung; cua khẩn cấp nhận trễ tới `CURVE_EMG_LATE_MM` 15 mm); vận tốc đặt hiện tại ≤ √(ve² + 2 × `MP->decel_mms2` × max(room, 0)) + 20 mm/s (`CURVE_CHAIN_V_TOL_MMS`) — điều kiện tốc độ này **bỏ qua khi `force = 1`** (dò map, `MAZE_EXPLORE_FORCE_CURVE`). Không đạt → trả 0 (`g_robot.chain_status = CHAIN_REFUSED`), `Robot_DecideNextState` cập nhật đích thẳng về tâm ô góc để dừng rồi quay tại chỗ.

Các kết thúc của cua nối tiếp và cách HSM / bộ giải xử lý:

| Kết quả | Xe ở đâu | HSM / bộ giải làm gì |
| :--- | :--- | :--- |
| Ra khỏi cung (`EVT_PHASE_DONE` ở `ST_CURVE_ARC` + `curve_chained`) | Đang chạy trên hướng mới | TIM9 gọi `Motion_LoadChainExit` → `ST_STRAIGHT_CRUISE`; luồng chính thấy `HW_CurveExits()` đổi → `Straight_FromCorner`, đặt đoạn mới & điểm hãm |
| `MRES_CURVE_BLOCKED` (`EVT_CURVE_BLOCKED` → `ST_STRAIGHT_BRAKE`) | Đứng ở tâm ô góc, hướng cũ | `Straight_Done(MRES_CURVE_BLOCKED)`: ghi tường phía rẽ của ô góc (không đè cạnh đã biết), `Decide` tiếp |
| `MRES_FRONT_WALL` (`EVT_FRONT_WALL_STOP` → `ST_STRAIGHT_BRAKE`) | Dừng sớm vì tường trước | `Straight_Done(MRES_FRONT_WALL)` (`Curve_SetPosition` làm tròn ô), ghi tường trước (đè), `Decide` |
| `FAULT_MOTION_ABORT` / `FAULT_LIFTED` / quá `HSM_CURVE_TIMEOUT_TICKS` (4000 ms) | Dừng | `ST_PAUSE_SAVE` (nếu nhấc/va/trượt) hoặc `ST_ERR_LOG_SAVE` (`ERR_MOTION_ABORT` / `ERR_MOTION_TIMEOUT`) |

`Curve_SetPosition`: quãng đã đi < tâm ô góc → làm tròn như đi thẳng, hướng cũ; ≥ tâm ô góc → ô góc, hướng mới.

Bộ giải vẫn phát hiện "đã ra cung" bằng bộ đếm `Motion_CurveExits()` (đọc trước khi nối cua) thay vì chỉ đọc trạng thái
chuyển động, nên kể cả khi xe dừng ngay sau khi ra cung, quãng đã đi vẫn được hiểu theo gốc mới.

### 5.5 Cua cong đứng riêng (`CMD_REQ_CURVE` từ đứng yên / `Smooth_Turn_*`)

Cùng `Curve_Update` nhưng bắt đầu và kết thúc đứng yên: `Motion_LoadCurve` (hoặc `Smooth_Turn_Begin` khi `APP_MAZE == 0`):
tiếp cận 1 ô (không quá vận tốc đầu cung), cung theo bảng vận tốc của hồ sơ đang chọn (giới hạn thêm bởi `v_max`), pha `ST_CURVE_EXIT` (giữ
vận tốc cuối cung tới khi lệch hướng < 2° và lệch ngang < 3 mm, rồi tăng trần tốc độ theo `MP->exit_accel_mms2` — 1000 / 1000 / 4500 mm/s²; sau 60 mm cân giữa ô
theo tường bên), hãm 2 bậc (`Stop_Profile`) dừng ở tâm ô sau cua. Nếu `FEAT_SMOOTH_CURVE` tắt khi ở `ST_RUN_DECIDE`, HSM tự hạ cấp xuống `ST_PIVOT_TURN_90`.
Lưu ý các bài test cũ `Smooth_Turn_Test` và `Rectangle_Test` hiện bị tắt bởi `APP_OLD_TESTS = 0` trong `app_config.h`.

### 5.6 Quay đầu ở ngõ cụt (tắt căn tường trước & chọn phía rộng từ 01/12/2026)

Ở điểm đọc ô k, kế hoạch quay đầu → đích = ô k (nếu tường trước ô k đã biết, `Straight_Send` trừ `MAZE_STOP_SHORT_MM` 10 mm; xe hãm trong `105 mm`) → `MRES_DONE` hoặc
`MRES_FRONT_WALL` (tường trước gần) → `ST_RUN_DECIDE` → `Turn_Toward(lui)`:
1. **Căn tường trước (đã tắt từ 01/12/2026 — `MAZE_ALIGN_ON_FRONT_WALL` = 0 và `FEAT_FRONT_WALL_ALIGN` bỏ khỏi `FEAT_DEFAULT`)**: khi bật lại `MAZE_ALIGN_ON_FRONT_WALL != 0` và tường trước đã biết hoặc `HW_FrontMM()` < `MAZE_FRONT_NEAR_MM` (51 mm) → `ST_ALIGN_FRONT_WALL` (bỏ qua nếu tắt `FEAT_FRONT_WALL_ALIGN`) → quay đầu `ST_PIVOT_UTURN_180`.
2. **Chọn chiều quay đầu về phía rộng hơn (`MAZE_UTURN_PICK_SIDE` = 1)**: từ 12/12/2026 `Uturn_Deg()` ưu tiên lệch ngang ước lượng lúc chạy (`HW_LateralMM` → `Motion_GetLateralMM`, giữ qua lúc dừng): \|lệch\| ≥ `MAZE_UTURN_LAT_MIN_MM` (1 mm) thì lệch trái → quay phải `-180°`, lệch phải → quay trái `+180°`. Lý do: đứng ở ngõ cụt, chùm tia mắt bên trúng cả tường trước (mô phỏng đọc 33 / 34 mm, chọn sai 5/7 lần). Không có ước lượng thì so `HW_LeftMM()` và `HW_RightMM()` như cũ (`>=` quay trái). Do góc mũi xe quét bán kính 80,6 mm trong hành lang nửa rộng 84 mm (chỉ hở ~3,4 mm), quay về phía rộng hơn biến lệch ngang thành khoảng hở thêm.
3. **Lùi chạm tường sau (`MAZE_BACK_ALIGN_ON_UTURN` = 1, từ 30/11/2026)**: sau khi `ST_PIVOT_UTURN_180` hoàn tất, nếu sau lưng là tường đã
   biết trong bản đồ (`Map_HasWall`), `Maze_OnEnterDecide` gửi `CMD_REQ_ALIGN_BACK` (`MAZE_STATE_BACK_ALIGN`) để xe lùi
   áp lưng vào tường sau (`ST_ALIGN_BACK_PUSH` → `ST_ALIGN_BACK_ZERO`) giúp sửa vuông góc cơ học và zero gyro (bỏ qua nếu
   tắt `FEAT_BACK_WALL_ALIGN`; quá giờ 6 s không phải lỗi cứng). Từ 11/12/2026 xe **không tiến 54 mm về tâm ô** sau khi áp
   thành công: `Decide` chạy ngay tại −54 mm (`at_back_wall`, mắt bên nhìn giữa lòng vách ô nên đọc được vách bên); đi
   thẳng được thì đi luôn từ tường (`start_off_mm` = `BACK_FWD_MM`), không thì `ACT_BACK_TO_CENTER` tiến ra tâm ô rồi quyết
   định lại. Lùi ép định kỳ sau N lần rẽ (`MAZE_ALIGN_EVERY_TURNS`) tắt từ 11/12/2026.

### 5.7 Né tường tức thời (`Wall_Avoid`, `pid.c` – 30/11/2026, đổi sang mm 01/12/2026, khe 30 / 23 mm từ 12–13/12/2026)

Để ngăn va tường do lệch ngang tích lũy khi chạy nhanh, `Wall_Avoid(v, head_err, straight)` chạy mỗi 2 ms trong `Motion_Update()`
ở pha `MOTION_STRAIGHT` (và pha tiếp cận/thoát ngoài cung của `MOTION_CURVE`) khi `wall_avoid_enable = 1` (`FEAT_WALL_AVOID`),
`wall_guard = 1` và `v >= AVOID_MIN_MMS` (100 mm/s):
- **Từ 01/12/2026 dùng mm trực tiếp**: với mỗi mắt hông, đọc `c = IR_L_MM()` / `IR_R_MM()` (mép thân – vách, mm); bỏ qua bên `> WALL_SIDE_PRESENT_MM` (`80 mm`). Nếu mắt bão hòa `c <= IR_SIDE_NEAR_MM` (`10 mm`), đặt `c = 0` để lệnh né thắng giới hạn `90 °/s` của PD (giữ `10 mm` chỉ cho 75 °/s).
- Tốc độ khép vào vách: `close = v * sin(±psi)` (theo góc lệch hướng gyro). Trong `AVOID_RATE_HOLD_MS` (**20 ms** đầu khi vách mới xuất hiện, tránh bước nhảy 80 → 44 mm gây né giả) giữ `av_rate = 0`; sau đó lọc `AVOID_RATE_TAU_S` (**0,015 s**) và sau `AVOID_SETTLE_MS` (40 ms) lấy `max(close, min(-av_rate, 0,5 * v))`.
- Dự đoán khe sau `AVOID_LOOK_S` (0,12 s): `cp = c - max(close, 0) * 0,12`. Ngưỡng né:
  - **Đi thẳng không chéo** (`straight = 1`, 12/12/2026): khe **đo được** `c` < `Avoid_StraightGap(s)` = `min(AVOID_STRAIGHT_GAP_MM 30, wall_ctr_x − WALL_CENTER_DEADBAND_MM − AVOID_STRAIGHT_CTR_MARGIN_MM 4)`, không dưới 15 mm (mốc giữa ô 44 → đúng 30 mm, luôn chừa 4 mm chỉ có cân giữa ô lái); khe dự đoán vẫn so `AVOID_GAP_MM` 15 mm. Dùng khe dự đoán cho 30 mm làm mô phỏng né gấp 3,8 lần và lệch hướng tối đa 2,8 → 5,5°, nên chỉ dùng khe đo được.
  - **Pha vào / ra cung** (`MOTION_CURVE` ngoài đoạn cung, 13/12/2026): khe dự đoán < `AVOID_CURVE_GAP_MM` (**23 mm**); KP / MAX / DIFF_ACCEL × `AVOID_CURVE_GAIN` (1,2), `AVOID_RATE_TAU_S` / 1,2.
  - Lệnh quay ra xa `w = AVOID_KP_DPS_PER_MM * (ngưỡng - khe)` (**19,5 °/s** mỗi mm thiếu, 12/12/2026 ×1,3), liên tục từ 0 tại ngưỡng, cộng dồn hai bên.
- Tổng `w` được cộng **ngoài** giới hạn `HEADING_MAX_DPS` của PD giữ hướng, nhưng kẹp trong `min(AVOID_MAX_DPS (390 °/s), MP->a_lat_mms2 / v * RAD2DEG)` (theo hồ sơ tốc độ `MP`). Khi đang né (`avoid_active = 1`), phần lái của ramp đổi nhanh tới `AVOID_DIFF_ACCEL_MMS2` (**7800 mm/s²**, 9360 ở pha vào / ra cua).
- **Trong đoạn cung hàng đợi MODE 2** dùng cơ chế riêng `CurveQ_Avoid` (`CQ_AVOID_*`, 11/12/2026): ngưỡng mỗi loại cua × mỗi 1/10 cung × mỗi mắt = số đọc nhỏ nhất khi chạy đúng quỹ đạo (`cq_avoid_nom[]`, đo trên mô phỏng) − 5 mm, kẹp 30 mm, tắt dưới 12 mm; đọc gần hơn thì lái ra 0,6 °/mm, tối đa 5°.
- **Đi chéo**: `Diag_PillarAvoid` như cũ; đẩy trụ theo mắt trước `Diag_FrontAvoid` (`DIAG_FRONT_AVOID_ENABLE`) có code nhưng **mặc định tắt**.

### 5.8 Sửa hệ hướng gyro mượt (`Wall_FrameSlew`), đồng bộ cạnh mất tường (`PostEdge`), cân giữa ô, khâu I giữ hướng, hãm 2 bậc & sửa rung `ST_STRAIGHT_BRAKE` (cập nhật 01–13/12/2026)

- **Sửa hệ hướng gyro theo vách bên + xả mượt (`Wall_FrameUpdate` & `Wall_FrameSlew`)**: khi `wall_frame_enable = 1` (`MOTION_HSM`), xe chạy thẳng với `v >= 100 mm/s`, mắt trước xa hơn `WALL_CENTER_FRONT_MM` (71 mm), `|beta| <= 10°`, và bám liên tục 1 vách `<= 70 mm` trên cửa sổ `150 mm` (`≥ 30` mẫu): `Wall_FrameUpdate` hồi quy tuyến tính; nếu `RMS <= 2,0 mm` và `|e_deg| <= 4,0°`, từ **03/12/2026** không trừ thẳng vào `yaw_angle` mà cộng `corr = -0,5 × e_deg / yaw_scale` vào `wf_pending_deg` để `Wall_FrameSlew()` xả dần tối đa `WALL_FRAME_SLEW_DEG` (**0,12° / 2 ms**) vào `yaw_angle` mỗi chu kỳ (tránh tạo bước nhảy 40 °/s cho vòng lái). Từ 11/12/2026 phép hồi quy cộng thêm `SIDE_EYE_LOOK_MM × sin(beta)` (cánh tay đòn của mắt): thiếu phần này, quá độ lái làm phép khớp sai 0,7–1,15° (mô phỏng chochi lượt về bị đâm).
- **Đồng bộ vị trí dọc theo cạnh mất tường (`PostEdge_Reset` / `PostEdge_Update`)**: bật mặc định trong HSM (`post_edge_enable = MOTION_HSM`, cờ biên dịch `POST_EDGE_ENABLE` = 1), chạy ở cả `MOTION_STRAIGHT` và `CV_APPROACH` (trước `cv_s_arc0 − 8 mm`). Từ 12/12/2026 (theo 2 log `Wall_Scan`, 16 cạnh) chỉ bắt cạnh **có tường → không tường**: một bên thấy vách ổn định `>= POST_EDGE_MIN_WALL_MM` (**30 mm**) trong `<= POST_EDGE_PLATEAU_MAX_MM` (**68 mm**); rời mặt bằng (`< POST_EDGE_PLATEAU_FRAC` 75 % nền `ir_base`) rồi tụt qua `POST_EDGE_DROP_FRAC` (**50 %**) trong `POST_EDGE_DROP_SPAN_MM` (**25 mm**) ở `v >= 80 mm/s`; lệch ngang lúc đó \|`d_base` − mốc giữa ô\| ≤ `POST_EDGE_MAX_LAT_MM` (**30 mm**, 13/12/2026). Vị trí thật `s_true = k×180 + POST_EDGE_OFFSET_MM (24) − 0,364×(d_base − mốc giữa ô)` (trục sau tâm ô k 24 mm = tâm ô kế − 156 mm). Chỉ áp khi trong `POST_EDGE_OPEN_SPAN_MM` (40 mm) sau điểm tụt mắt đọc > `SIDE_WALL_DETECT_MM` (mở thật, không phải chỗ nối vách); nếu `|err| <= POST_EDGE_MAX_CORR_MM` (**20 mm**) và chưa sửa ô `k`, dịch `move_start_mm` hoặc `cv_start` (không ghi đè `dist_left_mm/dist_right_mm`) và dịch cùng các cửa sổ vách ô k (`SideWallHold_Shift`).
- **Cân giữa ô (`Wall_CenterOffset`, viết lại 11–12/2026)**: mỗi bên chỉ dùng khi vách **chắc** (≤ `WALL_CENTER_SOLID_MM` 68 mm liên tục `WALL_CENTER_STABLE_MM` 30 mm quãng đi, `Wall_CenterSideStable`; vách vừa hiện / mép vách / khe cột không dùng). 2 vách chắc: lệch = trung bình 2 bên; 1 vách: theo bên đó **cả 2 chiều** (đẩy ra khi gần, kéo vào khi xa, phía kéo vào kẹp `WALL_CENTER_PULL_MAX_MM` 20 mm). Vùng chết **liên tục** `WALL_CENTER_DEADBAND_MM` 10 mm: \|lệch\| ≤ 10 không lái, xa hơn chỉ kéo phần vượt. Luật hội tụ theo thời gian: góc lái thêm `asin(WALL_CENTER_RATE_INV_S × lệch / v)` (RATE **15,6 1/s**), kẹp `MP->wall_ctr_max_deg` (**1,95°**; lọc `WALL_CENTER_TAU_S` 0,015 s). `wall_center_in_cell` chỉ còn là cờ báo (`IN_CENTER` khi \|lệch\| ≤ 10 mm). Kẹp **tổng vận tốc góc lái `w_dps`** (PD + `Wall_Avoid`) theo `MP->a_lat_mms2 / v × 180/π` khi `v >= 200 mm/s` giữ nguyên.
- **Khâu I giữ hướng khi đi thẳng (`Straight_HeadI`, `HEADING_KI` 150, 12/12/2026)**: yêu cầu lệch hướng thật trên đường thẳng < 1°. Mô phỏng: lệch > 1° chủ yếu lúc tăng tốc / phanh (2 bánh bám trễ khác nhau tạo tốc độ quay kéo dài ~20–25 °/s, PD chỉ có P để lại lệch tĩnh 1–1,3°). Khâu I tích sai số hướng **gồm** góc cân giữa, kẹp 40 °/s, đứng yên khi đang né hoặc \|sai số\| > 3°, về 0 khi rời chế độ đi thẳng.
- **Ước lượng lệch ngang `lat_est_mm` (`Motion_GetLateralMM`, 12/12/2026)**: lệch của xe so với giữa hành lang (mm, + = lệch trái) từ bộ cân giữa ô + trôi theo sai số hướng, giữ qua lúc dừng tới lệnh quay / cua / lùi kế tiếp; bộ giải dùng để chọn chiều quay đầu.
- **Hãm 2 bậc khi dừng (`Stop_Profile`, `MP_STOP_TAIL_MMS` = 200 mm/s)**: ở đích đoạn thẳng và cuối pha ra cua, xe hãm mạnh theo `MP->decel_mms2` (3400 / 4500 mm/s²) tới `200 mm/s` rồi ~20 mm cuối chuyển sang `MOVE_DECEL_MMS2` (1000 mm/s²).
- **Dừng sớm trước tường trước đã biết (`MAZE_STOP_SHORT_MM` = 10 mm)**: khi `Straight_Send()` gửi đoạn thẳng có `st_cells > 0` tới ô có tường trước đã biết, đích giảm 10 mm để giữ khoảng hở quay tại chỗ (~3 mm danh định thành ~13 mm; sau quay đầu, `Back_Align` kéo xe về đúng tâm ô).
- **Sửa lỗi rung đứng yên và treo trong `ST_STRAIGHT_BRAKE`**: (1) chế độ hãm ngay (`straight_brake = 1`) tắt giữ hướng khi tốc độ tâm ≤ `STRAIGHT_BRAKE_HOLD_MMS` (**50 mm/s**); (2) chế độ hãm tới đích (`straight_in_brake = 1`) chốt `straight_hit = 1` ngay khi `|remaining| < 2 mm`, chỉ sửa lại nếu trôi ≥ `MOVE_RETRY_MM` (**10 mm**); (3) thêm giới hạn `HSM_BRAKE_TIMEOUT_TICKS` (**2500 ms**) cho cả trạng thái `ST_STRAIGHT_BRAKE`.

## 6. Căn vuông góc tường trước (`MOTION_HOLD`, `Hold_Update`)

> **Lưu ý (từ 01/12/2026):** Tính năng căn tường trước khi giải mê cung đã **tắt** (`MAZE_ALIGN_ON_FRONT_WALL` = 0 trong `solving_maze.h` và `FEAT_FRONT_WALL_ALIGN` bỏ khỏi `FEAT_DEFAULT`). Mục dưới giữ lại để mô tả cơ chế `Hold_Update` khi bật lại hoặc dùng trong chế độ test `APP_MAZE == 0`.

Trong HSM (`ST_ALIGN_FRONT_WALL`), `Motion_LoadAlignFront()` bật chế độ đứng giữ hướng với `ws_force` = 1 (không thấy tường
thì báo hỏng ngay thay vì chờ); thời gian giới hạn của cả nhóm `ALIGN` trong HSM là `HSM_ALIGN_TIMEOUT_TICKS` (6000 ms,
quá giờ chuyển `ST_RUN_DECIDE` với `MRES_FAILED`).
`Hold_Update` chạy mỗi 2 ms với thứ tự ưu tiên:

1. Giới hạn thời gian nội bộ: có tường (hoặc `ws_force`) mà chưa xong quá `WALL_ALIGN_MAX_MS` (2500 ms) → hỏng (`WS_FAIL`).
2. Quá gần (mắt trước gần hơn `front_mm = min(dFL, dFR)` < `WALL_STOP_MM` **22 mm**) → lùi `WALL_CREEP_MMS` (30 mm/s) tới xa hơn `WALL_TARGET_MM` **25,5 mm**. (Từ 12/12/2026 các mốc tính bằng mm mũi – tường; trước là IR 3500 / 3000.)
3. Đang tiến tới tường → tiến 30 mm/s, dừng khi `front_mm − tốc_độ_tiến_lại_gần × 0,04 ≤ 25,5 mm`; quá `WALL_APPROACH_MAX_MM` (200 mm) → hỏng.
4. Đang quay chỉnh (`WS_TURN`) → quay ≥ 40 °/s, chốt dừng khi gần đích hoặc đã vượt; đứng yên 100 ms → đo lại.
5. Giữ hướng: lệch > 2° thì quay về (40–180 °/s), < 0,7° thì phanh.
6. Đứng yên: máy trạng thái `ws`.

```mermaid
stateDiagram-v2
    [*] --> WS_IDLE
    WS_IDLE --> WS_MEAS : đứng yên 100 ms, cả 2 mắt <= 85 mm, khoảng cách đúng
    WS_IDLE --> WS_FAIL : không thấy tường và ws_force
    WS_MEAS --> WS_TURN : quay thử 4 độ để đo g, hoặc quay chỉnh -r/g
    WS_TURN --> WS_MEAS : đứng yên, đo lại
    WS_MEAS --> WS_ZERO : còn lệch dưới 0.5 độ, hoặc dưới 1 độ sau lần quay vượt qua
    WS_ZERO --> WS_DONE : 250 mẫu Gz, đặt lại offset và hướng
    WS_MEAS --> WS_FAIL : g quá nhỏ, quá 5 lần quay, quá 20 độ, mất tường
    WS_TURN --> WS_FAIL : quay quá 1500 ms
    WS_DONE --> WS_IDLE : tường lệch hơn 2 độ, khoảng cách đổi hơn 30 phần trăm, mất tường
    WS_FAIL --> WS_IDLE : mất tường, có tường lại thì căn lại
```

Mô hình đo: r = (FL − FR) / (FL + FR) − `WALL_R_OFFSET`; r ≈ g × (hướng − hướng vuông góc). Lần đầu chưa biết g thì quay
thử `WALL_PROBE_DEG` (4°) và lấy g = Δr / Δhướng (gyro đo góc thật); |g| < `WALL_MIN_GAIN` (0,002) → không phải tường
phẳng → hỏng. Bước quay = −r / g; g cập nhật theo cát tuyến (cùng dấu, trong ×0,5…×2).

Khi xong (`WS_ZERO` → `Wall_SetHeading`): `yaw_angle` được đặt sao cho hướng vuông góc tường = `ws_href` (hướng đang
giữ), `heading_target` = `ws_href` — tức hệ hướng tuyệt đối được sửa theo tường. Khi hỏng (`Wall_Fail`):
`heading_target` về `ws_href`, MPU không đổi, `wall_gain` = 0 (lần sau đo lại). Trong HSM (`ST_ALIGN_FRONT_WALL`), khi
`ws_force` và `ws == WS_DONE` hoặc `WS_FAIL`, `Motion_Update` báo `EVT_MOTION_DONE` (`MRES_DONE` hoặc `MRES_FAILED`).
(Các hàm `Wall_Align_Begin` / `Wall_Align_Poll` với `WALL_ALIGN_TIMEOUT_MS` 3000 ms chỉ dùng ở cấu hình test `APP_MAZE == 0`.)

## 6b. Căn vuông góc tường sau (`MOTION_BACK`, `Back_Update`, từ 30/11/2026)

Khi quay đầu ở ngõ cụt xong và có tường sau (`MAZE_BACK_ALIGN_ON_UTURN = 1`), HSM vào chuỗi `ST_ALIGN_BACK_PUSH` →
`ST_ALIGN_BACK_ZERO` → `ST_RUN_DECIDE` (từ 11/12/2026; `ST_ALIGN_BACK_FWD` chỉ còn ở nhánh không có tường / không áp phẳng; bản test là `Back_Align_Test` trong `hw_tests_motion.inc`):

```mermaid
stateDiagram-v2
    [*] --> BA_APPROACH : Motion_LoadAlignBack (lùi 80 mm/s giữ hướng)
    BA_APPROACH --> BA_PUSH : đã armed + mỗi bánh lùi >= 2 mm + 1 bánh đứng 40 ms
    BA_APPROACH --> MRES_NO_WALL : lùi quá BACK_MAX_MM (94 mm) không chạm
    BA_PUSH --> BA_APPROACH : chạm giả (cả 2 bánh lùi tiếp > 4 mm, tối đa 3 lần)
    BA_PUSH --> MRES_WALL_FAIL : chạm giả > 3 lần hoặc xoay > 25 độ
    BA_PUSH --> BA_SETTLE : >= 1200 ms và đứng yên 150 ms (< 3 độ/s), hoặc >= 2500 ms
    BA_SETTLE --> MRES_DONE : hết 80 ms -> Motion_AlignBackSnap()
```

Chi tiết các sửa lỗi thực tế trong `Back_Update` ngày 30/11/2026:
- **Chống báo chạm sớm lúc mới đề pa & chạm giả**: chỉ xét chạm khi đã "armed" (cả 2 bánh đạt ≥ `BACK_ARM_FRAC` × `BACK_APPROACH_MMS` =
  `0,75 × 80 = 60 mm/s` hoặc đã lùi quá `BACK_ARM_MS` = 400 ms khi bắt đầu sát tường) và cả 2 bánh đã đi ít nhất `BACK_MIN_MOVE_MM`
  (2 mm). Trong `BA_PUSH`, nếu **cả 2 bánh** đều tiếp tục lùi thêm quá `BACK_FALSE_MM` (4 mm) → coi là chạm giả, quay lại
  `BA_APPROACH` với PID bật (tối đa `BACK_FALSE_MAX` = 3 lần; thử `Curve_Test` trước khi sửa cho thấy 4/10 lượt chạm giả ở `−20..−44 mm`).
- **Ép cân bằng sau 400 ms**: khi một bánh chạm trước, cộng thêm `BACK_PUSH_EXTRA` (400, tổng ≤ `BACK_PUSH_PWM_MAX` 1800) cho
  bánh bên kia để kéo đuôi áp phẳng **chỉ trong `BACK_PUSH_EXTRA_MS` (400 ms) đầu** (sau đó giữ hai bánh bằng nhau tăng dần
  tới `BACK_PUSH_DUTY` 1400). Sửa đổi này dựa trên kết quả chạy thử 30/11: kéo lệch lực suốt thời gian ép khiến 3/18 lượt bị vặn
  thêm 3,4–9,8° sau khi cả 2 góc đuôi đã chạm tường.
- **Chốt hướng & zero gyro**: khi `BA_SETTLE` xong (`80 ms`), `Motion_AlignBackSnap()` đặt lại `yaw_angle` và `heading_target`
  theo `ba_href` nếu góc xoay lúc ép và độ lệch gyro đều ≤ `BACK_MAX_ROT_DEG` = 15° **và** từ 01/12/2026 `|gyro_err_deg| >= BACK_SNAP_MIN_DEG` (**1,5°**, lệch nhỏ tin gyro để tránh cú ép hơi trượt làm lệch ngược); nếu `BACK_REZERO_GYRO = 1`, HSM sang
  `ST_ALIGN_BACK_ZERO` đo lại zero gyro khi đang tì vào tường rồi về thẳng `ST_RUN_DECIDE` (11/12/2026): bộ giải quyết định
  ngay ở −54 mm và đi thẳng luôn từ tường, hoặc tiến `BACK_FWD_MM` (54 mm, `BACK_FWD_MMS` 200 mm/s) ra tâm ô nếu bước kế là quay. Nhánh không áp phẳng được (`MRES_WALL_FAIL`) vẫn qua `ST_ALIGN_BACK_FWD` về tâm ô. Nếu `MRES_NO_WALL`, xe tiến đúng `Motion_BackReturnDist()` về vị trí cũ. Lưu ý:
  `BACK_AXLE_TO_TAIL_MM = 30 mm` hiện mới ước lượng, chưa đo lại trực tiếp trên xe.

## 7. An toàn: các nguồn khóa động cơ

```mermaid
flowchart TD
    A1["Lift_Update, callback I2C (khi lift_detect_enable=1): nghiêng > 20 độ hoặc vz > 0.12 m/s (bỏ qua 0.6 s sau gia tốc lệnh > 1500 mm/s2), hoặc lật > 30 độ/s khi quay trục đứng < 80 độ/s, liên tục 200 ms"] --> L["Lift_Lock"]
    A2["Collision_Update, collision.c (khi collision_detect_enable=1; MẶC ĐỊNH TẮT trong FEAT_DEFAULT): trong 40 ms có 3 mẫu gia tốc động ngang >= 0.6 g, biến thiên >= 0.3 g trong 10 ms, mất >= 0.12 m/s; chỉ khi PID chạy"] --> L
    A3["MM_EncSlip_ISR, ngắt TIM9 (khi dùng PID ở SUPER_ACTIVE_RUN): bánh nhanh hơn tốc độ đặt > 120 mm/s liên tục 30 ms, ref > 50 mm/s"] --> FLT["HSM Sensors_And_Faults_Update_ISR: FAULT_ENC_SLIP"]
    A5["MPU6500_Setup: hiệu chỉnh lỗi lúc khởi động"] --> L2["robot_lifted = 1 ngay từ đầu, MPU6500_OffsetsTrusted = 0 -> FAULT_IMU_UNCALIB"]
    L --> M["robot_lifted = 1, imu_state PICKED_UP hoặc CRASHED, LED PB15 tắt"]
    M --> FLT2["HSM TIM9 bước 1 (lọc qua FEAT_*): FAULT_LIFTED / FAULT_CRASHED"]
    FLT --> DEC["Robot_DecideNextState: nếu đang SUPER_ACTIVE_RUN -> ST_PAUSE_SAVE (trừ ST_ALIGN_BACK_PUSH chỉ xét FAULT_LIFTED)"]
    FLT2 --> DEC
    DEC --> BRK["Motor_Reflex_ISR bước 3: Motion_BrakeHold (ngắt PWM, reset PID)"]
```

Từ 30/11/2026 (cập nhật 01/12/2026):
- `Lift_Lock` trong callback I2C **chỉ** đặt `robot_lifted = 1`, `imu_state` và tắt LED PB15 (không còn gọi trực tiếp
  `Motion_OnLifted` / `Motion_OnPlaced`). Mọi quyết định dừng và khóa chạy do HSM trong ngắt TIM9 đảm nhiệm qua
  `Motor_Reflex_ISR()`.
- **Cổng chặn báo nhầm nhấc xe khi chạy nhanh (`LIFT_GATE_*`, mới 01/12/2026)**: khi `motor_pid_enable = 1` và gia tốc dọc `|a_lng|` hoặc ngang `|a_lat|` tính từ `ref_speed_*` vượt `LIFT_GATE_ACCEL_MMS2` (**1500 mm/s²**), `Lift_Update` đặt `lift_gate_t = LIFT_GATE_HOLD_S` (**0,6 s**); trong lúc `lift_gate_t > 0`, tạm bỏ xét điều kiện nghiêng `lift_tilt_deg` và vận tốc đứng `lift_vz_ms`, chỉ xét tốc độ lật `tilting` (`LIFT_TILT_RATE_DPS` 30 °/s).
- Trong `FEAT_DEFAULT` (`0x1FBB` từ 01/12/2026), `FEAT_LIFT_DETECT` và `FEAT_ENC_SLIP_DETECT` đang **bật**, còn `FEAT_COLLISION_DETECT` và `FEAT_FRONT_WALL_ALIGN` đang **tắt**. Nhánh phát hiện nhấc xe bằng IR (`Check_Robot_Picked_Up` / `PICKUP_IR_*`
  trước đây) không còn nằm trong `mode_manager.c` (chỉ còn các hằng `#define PICKUP_IR_*` tham khảo trong `mode_manager.h`).

Mở khóa chỉ có một đường (`Lift_Update`, callback I2C): khi đang bị khóa, mọi mẫu phải "yên" liên tục `LIFT_PLACE_S`
(1 s): |gyro| < 2 °/s cả 3 trục, `gz_dev` < 0,2 °/s, độ rung gia tốc < 4 mg, 2 bánh < 1 mm/s, nghiêng < 10°; sau đó nhiễu
Gz < 0,3 °/s và nửa đầu / nửa sau lệch < 0,1 °/s. Đạt → offset gyro 3 trục mới, hướng trọng lực mới, `yaw_angle` = 0,
`robot_lifted` = 0, LED PB15 sáng. (Khi chạy lại từ `ST_PAUSE_RESUMING`, HSM gọi `Motion_SetOriginISR()` để lấy góc và
vị trí lúc đặt lại làm gốc.)

Offset không tin được (`gyro_offsets_ok` = 0 / `MPU6500_OffsetsTrusted()` = 0: hiệu chỉnh lúc bật nguồn không đạt, chưa đặt xuống lần nào): bỏ điều kiện
|gyro| < 2 °/s, vì |gyro| đã trừ offset lệch thì xe nằm yên vẫn không qua; thay vào đó nhiễu cả trục X, Y trên cửa sổ
cũng phải < 0,3 °/s như lúc hiệu chỉnh. Đặt xuống thành công thì `gyro_offsets_ok` = 1. Trước 24/10/2026 không có ngoại lệ
này: bật nguồn lúc xe bị xoay làm offset X / Y lệch > 2 °/s (hoặc Z > 5 °/s, quá mức offset Z tự bám) thì xe khóa mãi,
`ST_PREP_WAIT_SAFE` chờ mãi và không in gì. Mô phỏng (`scratchpad/bootcal`, `MPU6500_Setup` + `mpu6500.c` thật): offset lệch
X 4 / Y −3 / Z 8 / (6, 5, −10) °/s → bản cũ khóa mãi, bản mới mở khóa sau 1,5–1,9 s nằm yên; cầm tay run 10 s: 0 ms bị
nhận nhầm là đã đặt xuống ở cả hai bản; 24 kịch bản tường / IMU / hiệu chỉnh cũ cho kết quả giống hệt.

## 8. Tạm dừng và chạy tiếp

```mermaid
flowchart TD
    A["Đang SUPER_ACTIVE_RUN: FAULT_LIFTED / FAULT_CRASHED / FAULT_ENC_SLIP"] --> B["HSM -> ST_PAUSE_SAVE (Motor_Reflex_ISR phanh, xóa cmd_flags)"]
    B --> C["Maze_OnPauseRecordPose(prev_state): chốt ô hiện tại theo quãng đã đi"]
    C --> D["UART: TAM DUNG ... dat lai o x y mui huong ..., dung im 3s se chay tiep (+ VA CHAM nếu có)"]
    D --> E["MM_Save_Map(LIFTED) (bỏ qua nếu MODE 2), CMD_MAIN_STEP_DONE -> ST_PAUSE_WAIT_FLAT"]
    E --> F{"IMU đặt xuống phẳng (hết FAULT_LIFTED / CRASHED) + (FEAT_AUTO_RESUME hoặc che IR trái)?"}
    F -->|"đạt"| G["MM_Still_Restart_ISR: chụp 4 IR, quãng 2 bánh -> ST_PAUSE_HOLD_3S"]
    G --> H{"MM_Still_Holding_ISR"}
    H -->|"sai"| G
    H -->|"bị nhấc lại"| E
    H -->|"đúng liên tục 3000 ms (EVT_STILL_3S_DONE)"| J["ST_PAUSE_RESUMING: UART CHAY TIEP, Motion_SetOriginISR -> ST_RUN_DECIDE"]
    J --> K["Maze_OnResume, Maze_OnEnterDecide: đọc lại tường trước, tính lại đường từ ô đã chốt"]
```

- `Maze_OnPauseRecordPose(interrupted)` chốt vị trí: đang chạy thẳng/cua (`GRP_RUN_STRAIGHT` / `GRP_RUN_CURVE`) → nếu đang cua
  chưa ra cung thì `Curve_SetPosition`; nếu vừa ra cung nhưng luồng chính chưa xử lý thì `Straight_FromCorner(false)` rồi
  `Straight_SetPosition`; nếu đang đi thẳng thì làm tròn quãng đã đi tới tâm ô gần nhất; đang quay tại chỗ / căn tường / tĩnh
  → giữ ô và hướng cũ.
- `MM_Still_Holding_ISR` (TIM9): mỗi bánh lăn ≤ 1 mm (`PAUSE_ENC_TOL_MM`), độ rung gia tốc ≤ 4 mg (`LIFT_PLACE_ACC_DEV_G`),
  |tốc độ quay| ≤ 2 °/s (`PAUSE_GYRO_DPS`), mỗi mắt IR không đổi quá max(25, 8 %) (`PAUSE_IR_TOL`, `PAUSE_IR_TOL_FRAC`).
- Nếu tắt `FEAT_AUTO_RESUME`, xe dừng ở `ST_PAUSE_WAIT_FLAT` chờ người dùng che mắt IR trái (`EVT_UI_IR_PRESSED`) mới bắt đầu đếm 3 s.
- **Người dùng phải đặt xe lại đúng ô và hướng đã in ra.** Code không có cách tự kiểm tra vị trí sau khi đặt lại.

## 9. Tổng hợp xử lý lỗi

| Lỗi | Phát hiện ở đâu | Xử lý | Người dùng thấy |
| :--- | :--- | :--- | :--- |
| IMU không trả lời / động cơ bị khóa (lúc bật nguồn) | `ST_BOOT_FLASH_LOAD` (`FAULT_HARD_MASK`: `imu_ready == 0`, `motor_hw_ok == 0`) | `MM_PrintBootInfo` in + chuyển `ST_ERR_LOG_SAVE(ERR_HW)` → 3 bíp lỗi → `ST_IDLE_READY` | `"LOI IMU: …"` / `"LOI DONG CO: …"`, `"LOI: phan cung"` |
| Hiệu chỉnh gyro lúc bật nguồn không đạt | `ST_BOOT_FLASH_LOAD` (`robot_lifted` = 1) | Xe vào `ST_IDLE_READY` nhưng có `FAULT_IMU_UNCALIB`, bị chặn ở `ST_PREP_WAIT_SAFE` tới khi nằm yên ~1 s (mục 7) | `"IMU: chua hieu chinh duoc gyro … dat xe nam yen tren san …"` |
| Chọn chế độ không hợp lệ (IMU lỗi, động cơ khóa, Flash trống / hỏng, map chưa có đường, che 0 hoặc ≥ 4 lần) | `ST_UI_VALIDATE` (`MM_Mode_Validate`) | Không chạy, không lưu, không gửi bản đồ; `Robot_RequestError(ERR_UI_INVALID)` → `ST_ERR_*` | `"Che N lan: KHONG CHAY - …"`, `"LOI: chon mode"`, 3 tiếng lỗi |
| Chọn xong mà chưa chạy được (xe bị khóa an toàn, tay còn che mắt trái, gyro chưa tin) | `GRP_STBY_PREPARE` (`ST_PREP_WAIT_SAFE`) | Chờ; quá `HSM_PREP_TIMEOUT_TICKS` (20 s) → `To_Error(ERR_PREP_TIMEOUT)` | `"CHO CHAY: …"` mỗi 3 s, rồi `"LOI: cho xuat phat qua 20s"`, 3 tiếng lỗi |
| MODE 2 không có đường lúc bắt đầu | `ST_RUN_DECIDE` (`MM_Mode_Start(MODE_2) == 0`) | `Robot_RequestError(ERR_NO_PATH)` → `ST_ERR_LOG_SAVE` | `"MODE 2: map khong co duong toi dich"`, `"LOI: khong con duong"`, gửi bản đồ, 3 tiếng lỗi |
| Không còn đường tới đích | `Decide` (`Plan_BestDir` = `DIR_NONE`) | `Robot_RequestError(ERR_NO_PATH)` → `ST_ERR_LOG_SAVE` | `"LOI: khong con duong"`, lưu Flash ERROR, gửi bản đồ, 3 tiếng lỗi |
| MODE 2 gặp tường trước không có trong bản đồ (13/12/2026) | `Maze_OnEnterDecide` (`MRES_FRONT_WALL` khi chạy hàng đợi hoặc ngoài tường thật của ô đích) | `Robot_RequestError(ERR_MODE2_WALL)` (mã 7; trước là `ERR_MOTION_ABORT`) → `ST_ERR_LOG_SAVE` | `"LOI MODE 2: gap tuong truoc bat ngo (rq i/n STRAIGHT o (x,y) s=../..mm dF=..mm)"`, `"LOI: MODE 2 gap tuong chan duong bat ngo"`, 3 tiếng lỗi |
| Quay tại chỗ vượt góc đích quá 30°, hoặc cua lệch hướng mẫu quá 30° | `Motion_Update` (`MRES_ABORT` → `FAULT_MOTION_ABORT`, không xét khi đi thẳng từ 25/10/2026) | Vận tốc đặt 0; HSM → `To_Error(ERR_MOTION_ABORT)` | `"LOI: lech huong"`, lưu Flash ERROR, gửi bản đồ, 3 tiếng lỗi |
| Đi thẳng lệch hướng nhiều | Không còn hủy theo lệch hướng; có `Wall_Avoid` hỗ trợ né sớm | Chỉ dừng nếu quá giờ đoạn thẳng hoặc `Collision_Update` (khi bật `FEAT_COLLISION_DETECT`) | Như trên (nếu quá giờ) |
| Đoạn thẳng hoặc phanh quá giờ | `HSM`: `ST_STRAIGHT_CRUISE` quá `leaf_timeout_ticks` (`3000 + 2000*dist/min(v, 600)`), hoặc `ST_STRAIGHT_BRAKE` quá `HSM_BRAKE_TIMEOUT_TICKS` (**2500 ms**, 01/12/2026) | `FAULT_MOTION_TIMEOUT` → `To_Error(ERR_MOTION_TIMEOUT)` | `"LOI: chuyen dong qua gio"`, `Trace_Dump()` (`#TRACE_*`), lưu Flash ERROR, gửi bản đồ, 3 tiếng lỗi |
| Quay / cua quá giờ | `HSM`: `GRP_RUN_CURVE` hoặc `GRP_RUN_PIVOT` quá 4000 ms | `FAULT_MOTION_TIMEOUT` → `To_Error(ERR_MOTION_TIMEOUT)` | Như trên |
| Bị nhấc / va chạm / mất tải bánh | `Sensors_And_Faults_Update_ISR` + `Robot_DecideNextState` | Chuyển `ST_PAUSE_SAVE` (trừ `ST_ALIGN_BACK_PUSH` chỉ xét nhấc); lưu Flash LIFTED trừ khi `MODE 2` | `"TAM DUNG (…)"`, với va chạm thêm `"VA CHAM #n: …"` |
| Ghi Flash lỗi | `Flash_SaveMap` trả `FLASH_ERR_*` | Chỉ in kết quả, lượt chạy vẫn tiếp tục | `"LUU FLASH … -> LOI GHI / LOI XOA / LOI DOC LAI"` |
| Lỗi I2C / DMA đọc IMU bị từ chối | `HAL_I2C_ErrorCallback`, `MPU6500_Tick` | Đếm lỗi, chu kỳ sau đọc lại; `dt` tính cả chu kỳ bị lỡ | Chỉ thấy trong `MPU6500_Test` |
| Căn tường trước / tường sau không được hoặc quá 6 s | `ST_ALIGN_FRONT_WALL`, `ST_ALIGN_BACK_*`, timeout `HSM_ALIGN_TIMEOUT_TICKS` (6 s) | Không phải lỗi cứng: về `ST_RUN_DECIDE` với `MRES_FAILED`, đi tiếp bình thường | — |
