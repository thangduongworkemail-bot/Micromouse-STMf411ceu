# Quy trình nghiệp vụ và máy trạng thái

Tài liệu mô tả các quy trình theo đúng thứ tự thực thi trong code: khởi động, chọn chế độ, các lượt chạy, giải mê cung
(gồm cua cong nối tiếp), căn tường, an toàn, tạm dừng – chạy tiếp và xử lý lỗi. Số liệu là `#define` hiện tại.

## 1. Khởi động

```mermaid
flowchart TD
    A["Reset"] --> B["HAL_Init, SystemClock_Config 60 MHz"]
    B --> C["MX_GPIO, MX_DMA, MX_ADC1, MX_I2C1, MX_TIM1, TIM2, TIM3, TIM5, TIM4, TIM9, MX_USB_DEVICE, MX_USART1"]
    C --> D["ADC_IR_Start: DMA ADC trước, rồi TIM4 CC4"]
    D --> E["Motor_Init: PWM 4 kênh, kiểm tra chân, encoder, phanh"]
    E --> F["HAL_TIM_Base_Start_IT htim9: ngắt 2 ms bắt đầu chạy"]
    F --> G["ADC_IR_EmittersOn: bật LED phát, HAL_Delay 300 ms"]
    G --> H["MPU6500_Setup: Init, Calibrate tối đa 3 s"]
    H -->|"HAL_OK"| I["PB14 = 1, robot_lifted = 0, PB15 = 1, imu_ready = 1"]
    H -->|"Calibrate HAL_BUSY / HAL_TIMEOUT"| J["PB14 = 0, robot_lifted = 1, PB15 = 0, imu_ready = 1"]
    H -->|"Init lỗi I2C"| K["PB14 = 0, imu_ready = 0: mọi lệnh chạy bị từ chối"]
    I --> L["ModeManager_Init: đọc Flash để in trạng thái, Enter_Idle"]
    J --> L
    K --> L
    L --> M["while 1: ModeManager_Update"]
```

Giải thích các nhánh:
- Trong lúc `MPU6500_Calibrate` chạy (đọc I2C kiểu chờ), ngắt TIM9 đã chạy nhưng `imu_ready` = 0 nên `MPU6500_Tick`
  không phát lệnh DMA, tránh tranh bus I2C.
- Hiệu chỉnh không đạt (xe bị cầm / rung, hoặc hết 3 s): xe khởi động ở trạng thái **bị khóa an toàn** (`robot_lifted` = 1,
  `imu_state` = `IMU_STATE_PICKED_UP`), offset gyro là trung bình lúc đang động nên bị đánh dấu không tin được
  (`gyro_offsets_ok` = 0). Khi đặt xe nằm yên trên sàn đủ điều kiện, `Lift_Update` tự đo lại offset và mở khóa (mục 8).
  `ModeManager_Init` in "IMU: chua hieu chinh duoc gyro … dat xe nam yen tren san, den PB15 sang la xong".
- `MPU6500_Init` lỗi (không giao tiếp được chip): `MPU6500_Setup` trả lỗi ngay, `imu_ready` giữ 0. `ModeManager_Init` in
  "LOI IMU: MPU6500 khong tra loi qua I2C …"; mọi lần chọn chế độ bị từ chối (mục 3). `Motion_Start` cũng từ chối mọi
  lệnh với `MOTION_NOT_READY`.
- `Motor_Init`: nếu PB0 / PA3 chưa ở chế độ PWM (`Motor_PinsConfigured` = 0) thì `motor_hw_ok` = 0, PWM luôn bị ghi 0
  (thả trôi) và `Motion_Start` từ chối. `ModeManager_Init` in "LOI DONG CO: …" và mọi lần chọn chế độ bị từ chối.
- Trước 24/10/2026 cả ba trường hợp trên đều không in gì (chỉ có LED PB14 / PB15).

## 2. Máy trạng thái Mode Manager (`ModeManager_Update`)

```mermaid
stateDiagram-v2
    [*] --> STATE_IDLE : ModeManager_Init
    STATE_IDLE --> STATE_UI_BEEP : che lần 1, ui_count = 1
    STATE_UI_BEEP --> STATE_UI_BEEP : che thêm, ui_count tăng
    STATE_UI_BEEP --> STATE_UI_WINDOW : còi im, hết tiếng dồn
    STATE_UI_WINDOW --> STATE_UI_BEEP : che thêm
    STATE_UI_WINDOW --> STATE_START : hết 3 s, chế độ hợp lệ
    STATE_UI_WINDOW --> STATE_ERROR : hết 3 s, chế độ bị từ chối
    STATE_START --> STATE_EXPLORE : MODE 1 hoặc MODE 3
    STATE_START --> STATE_MODE2_RUN : MODE 2
    STATE_START --> STATE_ERROR : MODE 2 mà Maze_StartSpeedRun thất bại
    STATE_START --> STATE_ERROR : chờ quá 20 s chưa chạy được
    STATE_EXPLORE --> STATE_EXPLORE : CHECKPOINT, lưu Flash GOAL
    STATE_EXPLORE --> STATE_IDLE : FINISHED, lưu EXPLORED, gửi bản đồ
    STATE_MODE2_RUN --> STATE_GOAL_BEEP : FINISHED tại đích
    STATE_GOAL_BEEP --> STATE_RETURN_HOME : còi xong, Maze_StartReturn
    STATE_RETURN_HOME --> STATE_IDLE : FINISHED tại xuất phát, gửi bản đồ
    STATE_EXPLORE --> STATE_ERROR : maze ERROR
    STATE_MODE2_RUN --> STATE_ERROR : maze ERROR
    STATE_RETURN_HOME --> STATE_ERROR : maze ERROR
    STATE_EXPLORE --> STATE_PAUSED : bị khóa an toàn hoặc maze PAUSED
    STATE_MODE2_RUN --> STATE_PAUSED : bị khóa an toàn hoặc maze PAUSED
    STATE_RETURN_HOME --> STATE_PAUSED : bị khóa an toàn hoặc maze PAUSED
    STATE_PAUSED --> STATE_RESUME : đứng im 3 s và robot_lifted = 0
    STATE_RESUME --> STATE_EXPLORE : quay về trạng thái dở
    STATE_RESUME --> STATE_MODE2_RUN : quay về trạng thái dở
    STATE_RESUME --> STATE_RETURN_HOME : quay về trạng thái dở
    STATE_ERROR --> STATE_IDLE : còi lỗi xong
```

Mỗi lần gọi `ModeManager_Update`:
1. `now = HAL_GetTick()`; `Buzzer_Update(now)`; `pressed = UI_Pressed(now)` (luôn gọi để theo dõi việc bỏ tay).
2. **Kiểm tra an toàn trước switch**: nếu trạng thái là "đang chạy" (`STATE_EXPLORE`, `STATE_MODE2_RUN`,
   `STATE_RETURN_HOME`) và (`robot_lifted` ≠ 0 hoặc `Maze_GetState()` = `MAZE_STATE_PAUSED`) → `Enter_Paused()`, thoát.
3. Xử lý theo trạng thái (bảng dưới).

| Trạng thái | Việc làm | Chuyển sang |
| :--- | :--- | :--- |
| `STATE_IDLE` | Động cơ đã tắt (`Enter_Idle` gọi `Motor_Stop`). Có lần che → `ui_count` = 1, `Beep_Press`. Không thì `Serve_MapRequest` | `STATE_UI_BEEP` |
| `STATE_UI_BEEP` | Che thêm → `ui_count++`, `Beep_Press`. Không che → `Beep_PressDue` (kêu tiếng đang dồn); còi im → | `STATE_UI_WINDOW` (mốc `mm_t0` = now) |
| `STATE_UI_WINDOW` | Che thêm → như trên, về `STATE_UI_BEEP`. `now − mm_t0` ≥ 3000 ms → `Select_Mode(ui_count)` | `STATE_START` / `STATE_ERROR` |
| `STATE_START` | `State_Start`: đợi ≥ 500 ms, `adc_value[1]` < 1500 (đã bỏ tay), `robot_lifted` = 0, còi im → `MPU6500_ZeroGyroZ_Start`; khi `Poll` khác `GYRO_ZERO_RUNNING` (kể cả lỗi) → `Start_SelectedMode`. Chưa chạy được (`Start_WaitReason`: xe đang bị khóa an toàn, hoặc tay còn che mắt trái): sau `START_WAIT_REPORT_MS` (3 s) in "CHO CHAY (Ns): <lý do>" và lặp lại mỗi 3 s; quá `START_WAIT_MAX_MS` (20 s) in "KHONG CHAY: cho qua 20s - <lý do>", 3 bíp lỗi | `STATE_EXPLORE` / `STATE_MODE2_RUN` / `STATE_ERROR` |
| `STATE_EXPLORE` | `Maze_Step()`: `CHECKPOINT` → `Save_Map(GOAL)`, `Maze_CheckpointDone`; `FINISHED` → `Save_Map(EXPLORED)`, in, `Maze_SendMap`, `Enter_Idle`; `ERROR` → `Enter_Error(…, true)` | như bảng |
| `STATE_MODE2_RUN` | `Maze_Step()`: `FINISHED` → còi đích; `ERROR` → `Enter_Error(…, true)` | `STATE_GOAL_BEEP` / `STATE_ERROR` |
| `STATE_GOAL_BEEP` | Còi im → `Maze_StartReturn()` | `STATE_RETURN_HOME` |
| `STATE_RETURN_HOME` | `Maze_Step()`: `FINISHED` → in, `Maze_SendMap`, `Enter_Idle`; `ERROR` → `Enter_Error(…, true)` | `STATE_IDLE` / `STATE_ERROR` |
| `STATE_PAUSED` | `Still_Holding()` sai → `Still_Restart` (đếm lại). Đúng liên tục 3000 ms **và** `robot_lifted` = 0 → | `STATE_RESUME` |
| `STATE_RESUME` | `Maze_Resume()`, in "CHAY TIEP" | `mm_resume_to` |
| `STATE_ERROR` | Chờ còi lỗi kết thúc → `Enter_Idle` | `STATE_IDLE` |

Mọi khoảng chờ đều so `now − mốc` (số không dấu 32 bit, đúng cả khi `HAL_GetTick()` tràn); không có `HAL_Delay` trong
Mode Manager.

## 3. Chọn chế độ bằng số lần che mắt IR trái

Quy tắc nhận 1 lần che (`UI_Pressed`): `adc_value[1]` (thô) > `UI_IR_PRESS_RAW` (2000) liên tục `UI_DEBOUNCE_MS`
(30 ms), và trước đó tay đã rời đi (< `UI_IR_RELEASE_RAW` 1500; sau khi bật nguồn cũng phải bỏ tay một lần). Giữ tay mãi
chỉ tính 1 lần.

Còi: mỗi lần che 1 tiếng `BUZZ_ON_MS` (250 ms). Che nhanh hơn còi thì số tiếng được dồn vào `ui_beeps_due` và kêu lần
lượt, tiếng sau cách tiếng trước ít nhất `UI_BEEP_GAP_MS` (300 ms) — số tiếng nghe được luôn bằng số lần che.

Khi chốt (`Select_Mode` → `Check_Mode`), xe vẫn đứng yên:

Với 1, 2, 3 lần che, `Check_Mode` kiểm tra phần cứng trước: `imu_ready` = 0 → "IMU loi: MPU6500 khong tra loi (I2C)";
`motor_hw_ok` = 0 → "dong co bi khoa (CubeMX chua doi chan PB0/PA3)". Qua được mới xét bản đồ:

| Số lần che | Kiểm tra theo thứ tự | Hợp lệ | Bị từ chối |
| :---: | :--- | :--- | :--- |
| 1 | `Flash_LoadMap` = OK → `Maze_ImportMap` nhận bản đồ | MODE 1: in "Che 1 lan: MODE 1 …", sang `STATE_START` | "Flash trong, chua co map…" hoặc "map trong Flash hong…" |
| 2 | `Flash_LoadMap` = OK → cờ `FLASH_MAP_HAS_PATH` → `Maze_ImportMap` → `Maze_HasPath()` | MODE 2 | "Flash trong…", "map do, chua co duong toi dich…", "map trong Flash hong…" |
| 3 | Không đọc Flash | MODE 3: 1 tiếng dài `CONFIRM_LONG_BEEP_MS` (1000 ms); `State_Start` chờ hết tiếng này mới chạy | Chỉ khi lỗi phần cứng ở trên |
| 0 hoặc ≥ 4 | — | — | "che qua 3 lan…" |

Bị từ chối: in "Che N lan: KHONG CHAY - <lý do>", 3 tiếng lỗi, `STATE_ERROR` → `STATE_IDLE`. **Không lưu Flash, không gửi
bản đồ, xe không chạy.** Lưu ý: với MODE 1 / 2, `Check_Mode` đã chép bản đồ Flash vào RAM ngay khi kiểm tra.

## 4. Các lượt chạy và điểm lưu Flash

| Chế độ | Bắt đầu (`Start_Mode*`) | Trong lượt | Kết thúc |
| :--- | :--- | :--- | :--- |
| MODE 3 – dò map mới | `Maze_Init()` (xóa bản đồ RAM, xe (0,0) hướng Bắc), in, **`Save_Map(FLASH_SAVE_NEW)`** (bản đồ trống đè bản cũ) | Mỗi lần chạm đích: `CHECKPOINT` → **`Save_Map(GOAL)`** | Về (0,0), quay mũi về Bắc → **`Save_Map(EXPLORED)`**, gửi bản đồ, IDLE |
| MODE 1 – dò tiếp | `Maze_StartContinue(0, 0, Bắc)` (giữ bản đồ đã nạp; `MODE1_START_AT_SAVED_POS` = 1 thì xuất phát từ ô / hướng lưu cuối). Nếu bản đồ đã `Maze_IsExplored()` vẫn chạy ("map da du: di kiem tra lai") | Như MODE 3 | Như MODE 3 |
| MODE 2 – chạy nhanh + về | `Maze_StartSpeedRun()` (cần đường chỉ qua cạnh đã biết; xe (0,0) hướng Bắc) | Không lưu | Tới đích: còi 250 / 500 / 250 ms → `Maze_StartReturn()` (quay 180° tại chỗ, đi đường ngắn nhất đã biết về (0,0)) → quay mũi về Bắc → gửi bản đồ, IDLE |

Ngoài ra: bị khóa an toàn trong lượt → **`Save_Map(LIFTED)`**; lỗi trong lượt (`Enter_Error(…, true)`) →
**`Save_Map(ERROR)`**. `Save_Map` luôn gọi `Motor_Stop()` trước khi ghi Flash.

Giai đoạn bên trong bộ giải (`MazePhase`): `SEARCH_GOAL` (đi tới tâm) → `SEARCH_START` (về (0,0)). Về tới (0,0),
`Phase_Advance` so độ dài đường ngắn nhất chỉ qua cạnh đã biết với đường lạc quan: bằng nhau (đường đã chắc chắn ngắn
nhất) hoặc đã đủ `MAZE_MAX_ROUNDS` (3) vòng → `DONE`; ngược lại thêm một vòng `SEARCH_GOAL`. `SPEED_RUN` và `RETURN`
về `DONE` khi tới đích của mình.

## 5. Giải mê cung: chạy liên tục và cua cong nối tiếp

Bản tóm tắt theo thứ tự thời gian, kèm bảng "tình huống → hàm được gọi" và danh sách hàm không được dùng khi đang chạy:
[maze-run.md](maze-run.md).

### 5.1 Máy trạng thái `Maze_Step`

```mermaid
stateDiagram-v2
    [*] --> MAZE_STATE_DECIDE_PATH : Maze_Init, Maze_StartContinue, Maze_StartSpeedRun
    [*] --> MAZE_STATE_U_TURN : Maze_StartReturn
    MAZE_STATE_DECIDE_PATH --> MAZE_STATE_MOVE_STRAIGHT : hướng tốt nhất là đi thẳng
    MAZE_STATE_DECIDE_PATH --> MAZE_STATE_TURN_LEFT : đang đứng ở ô phải rẽ trái
    MAZE_STATE_DECIDE_PATH --> MAZE_STATE_TURN_RIGHT : đang đứng ở ô phải rẽ phải
    MAZE_STATE_DECIDE_PATH --> MAZE_STATE_ALIGN : quay đầu và có tường trước
    MAZE_STATE_DECIDE_PATH --> MAZE_STATE_U_TURN : quay đầu, không có tường trước
    MAZE_STATE_ALIGN --> MAZE_STATE_U_TURN : căn xong hoặc không căn được
    MAZE_STATE_TURN_LEFT --> MAZE_STATE_DECIDE_PATH : quay xong
    MAZE_STATE_TURN_RIGHT --> MAZE_STATE_DECIDE_PATH : quay xong
    MAZE_STATE_U_TURN --> MAZE_STATE_DECIDE_PATH : quay xong
    MAZE_STATE_MOVE_STRAIGHT --> MAZE_STATE_MOVE_STRAIGHT : cua nối tiếp, sang đoạn thẳng mới
    MAZE_STATE_MOVE_STRAIGHT --> MAZE_STATE_DECIDE_PATH : xe dừng ở tâm ô
    MAZE_STATE_DECIDE_PATH --> MAZE_STATE_CHECKPOINT : dò map, chạm đích
    MAZE_STATE_CHECKPOINT --> MAZE_STATE_DECIDE_PATH : Maze_CheckpointDone
    MAZE_STATE_DECIDE_PATH --> MAZE_STATE_FINISHED : giai đoạn DONE
    MAZE_STATE_DECIDE_PATH --> MAZE_STATE_ERROR : không còn đường
    MAZE_STATE_MOVE_STRAIGHT --> MAZE_STATE_ERROR : quá giờ hoặc chuyển động hỏng
    MAZE_STATE_TURN_LEFT --> MAZE_STATE_ERROR : quá giờ hoặc chuyển động hỏng
    MAZE_STATE_MOVE_STRAIGHT --> MAZE_STATE_PAUSED : bị nhấc
    MAZE_STATE_PAUSED --> MAZE_STATE_DECIDE_PATH : Maze_Resume
```

(Các trạng thái quay và căn tường cũng có thể sang `MAZE_STATE_ERROR` / `MAZE_STATE_PAUSED`; sơ đồ chỉ vẽ đại diện.)

### 5.2 `State_DecidePath` – xe đứng ở tâm ô

```mermaid
flowchart TD
    A["DECIDE_PATH, xe ở tâm ô rob_x rob_y, hướng rob_h"] --> B{"robot_lifted?"}
    B -->|"có"| B1["Motion_Failed: PAUSED"]
    B -->|"không"| C["Ghi tường trước: HW_FrontIR > 400, ghi đè"]
    C --> D["Ghi tường trái, phải nếu chưa biết"]
    D --> E{"Ô hiện tại là đích của giai đoạn?"}
    E -->|"có"| F["Phase_Advance"]
    F -->|"vừa xong SEARCH_GOAL"| F1["HW_Brake, CHECKPOINT, chờ lưu Flash"]
    F -->|"khác"| G
    E -->|"không"| G{"Giai đoạn = DONE?"}
    G -->|"có, ở 0 0 và chưa nhìn Bắc"| G1["Turn_Toward Bắc"]
    G -->|"có, còn lại"| G2["HW_Stop, FINISHED"]
    G -->|"không"| H["Flood_Fill, Plan_BestDir"]
    H -->|"không có hướng"| H1["HW_Stop, ERROR"]
    H -->|"đi thẳng"| H2["Straight_Start n = Plan_StraightCells"]
    H -->|"trái / phải / quay đầu"| H3["Turn_Toward: quay tại chỗ"]
    H3 -->|"quay đầu và tường trước đã biết hoặc HW_FrontIR > 400"| H4["ALIGN rồi U_TURN"]
```

Trong lượt chạy bình thường, DECIDE chỉ xảy ra khi xe **đã dừng** ở tâm ô: lúc xuất phát, sau quay đầu, sau khi chạm đích,
sau khi cua bị chặn hoặc không kịp cua, sau khi xe bị tường trước chặn, sau khi chạy tiếp. Rẽ 90° tại chỗ chỉ còn ở các
trường hợp xe đang đứng sẵn ở ô góc như vậy.

### 5.3 `State_MoveStraight` – đi thẳng, đọc tường, tính lại, nối cua

Mỗi đoạn thẳng có gốc là tâm ô bắt đầu (`st_x0`, `st_y0`, hướng `st_h`); tâm ô thứ k cách gốc k × 180 mm.

```mermaid
flowchart TD
    A["Mỗi lần Maze_Step khi MOVE_STRAIGHT"] --> B{"st_curving?"}
    B -->|"có, Motion_CurveExits đã đổi"| C["Straight_FromCorner: đoạn mới gốc tại ô góc"]
    B -->|"có, xe đã dừng"| D["Curve_Finish: BLOCKED, WALL hoặc FAIL"]
    B -->|"có, đang cua"| E["Kiểm tra quá giờ 4000 ms, chờ"]
    B -->|"không"| F
    C --> F["traveled = Move_Straight_Traveled"]
    F --> G{"Chưa nhấc, chưa cua, ô kế tiếp k <= st_cells, traveled >= k x 180 - 90?"}
    G -->|"có"| H["Straight_SenseCell k: ghi trái, phải, trước xa"]
    H --> I["Straight_Replan k"]
    I --> G
    G -->|"không"| J{"Motion_Status"}
    J -->|"RUNNING"| K["Kiểm tra quá giờ đoạn thẳng"]
    J -->|"DONE / WALL / FAIL"| L["Straight_Finish: làm tròn ô, DECIDE hoặc PAUSED / ERROR"]
```

`Straight_Replan(k)` sau khi đọc ô k:

```mermaid
flowchart TD
    A["Flood_Fill theo giai đoạn"] --> B{"Ô k là đích?"}
    B -->|"có"| STOPK["want = k: dừng ở tâm ô k"]
    B -->|"không"| C["d = Plan_BestDir tại ô k, hướng st_h"]
    C -->|"d = st_h"| D["want = k + Plan_StraightCells"]
    C -->|"d = trái hoặc phải"| E["Straight_ChainTurn k, d"]
    E -->|"Move_Straight_ChainTurn nhận"| E1["st_curving = true, thoát"]
    E -->|"bị từ chối: quá nhanh hoặc quá muộn"| STOPK
    C -->|"quay đầu / không có hướng"| STOPK
    D --> F["want khác st_cells thì Move_Straight_SetTarget want x 180"]
    STOPK --> F
    F --> G["Straight_SetSlow k, want"]
```

`Straight_SetSlow(k, want)` – **điểm hãm** (lý do: quyết định cua đưa ra ở điểm đọc ô góc, chỉ ~8 mm trước đầu cung, nên
xe phải tới điểm đọc đó ở đúng tốc độ vào cua `Smooth_Turn_Speed()` = vận tốc đầu cung ≈ 334,6 mm/s, không quá tốc độ
giai đoạn; gọi tắt là v_vao bên dưới):
1. Tìm ô j đầu tiên trong k+1..want "có thể phải rẽ ở đó":
   - j = want (ô cuối kế hoạch) và kế hoạch ở ô đó là rẽ trái/phải (`Plan_CornerTurnDir`), hoặc
   - đang khám phá và ô j **chưa biết tường trước** (`Cell_Undecided`). Tường bên chưa biết không tính: với flood fill
     lạc quan, thấy thêm vách bên không thể làm đi thẳng kém đi; chỉ tường trước mới buộc rẽ / quay đầu.
2. Không có ô nào: coi j = want (ô dừng).
3. j − k < `MAZE_FAST_MIN_CELLS` (2) và xe không nhanh hơn v_vao + 5 mm/s → `Move_Straight_SetSlowPoint(0, v_vao)`:
   giữ đều v_vao từ bây giờ (không tăng tốc rồi hãm lại trong 1 ô).
4. Ngược lại, nếu tìm được ô j → điểm hãm tại điểm đọc ô j (j × 180 − 90 mm) với v_vao; nếu không → bỏ điểm hãm (chỉ hãm
   dừng ở đích đoạn theo quãng còn lại).

Hệ quả: khi dò vùng chưa biết, xe chạy đều ~335 mm/s; chỉ nhanh hơn (tới `MAZE_SEARCH_SPEED_MMS` 500 / `MAZE_RUN_SPEED_MMS`
500 / `MAZE_RETURN_SPEED_MMS` 400) trên các đoạn thẳng đã biết dài ≥ 2 ô.

### 5.4 Cua cong nối tiếp (`Move_Straight_ChainTurn`, `Curve_Update`)

```mermaid
flowchart LR
    A["Đi thẳng, tới điểm đọc ô góc: trục cách tâm ô góc 90 mm"] --> B["ChainTurn: kiểm tra còn >= 2 mm tới đầu cung và hãm kịp về v đầu cung"]
    B --> C["MOTION_CURVE pha A: hãm theo căn về v đầu cung, kiểm tra mắt bên phía rẽ"]
    C -->|"phía rẽ có tường"| C1["CV_STOP: dừng ở tâm ô góc, MOTION_CURVE_BLOCKED"]
    C --> D["Pha B: cung L 140 mm, độ cong pi/L sin2, v theo bảng: 335 -> 243 giữa cung -> 335"]
    D --> E["Hết cung: Curve_ChainExit trong ngắt"]
    E --> F["MOTION_STRAIGHT hướng mới, gốc = tâm ô góc, traveled = D = 81.8 mm, giữ v cuối cung"]
    F --> G["Luồng chính: Straight_FromCorner, đọc ô sau cua ở traveled 90 mm"]
```

Hình học (hằng `CURVE_*`): L = 140 mm; đầu cung cách tâm ô góc D = 81,8 mm (tích phân cos θ trên cung); bán kính nhỏ
nhất 44,6 mm ở giữa cung; ở đó bánh trong 0,15 v, bánh ngoài 1,85 v.

Vận tốc dọc cung (từ 24/10/2026) không cố định mà theo bảng `cv_vprof` 71 điểm (2 mm/điểm), `Curve_Params` tính 1 lần trong
`Motor_Init`: tại mỗi điểm lấy vận tốc lớn nhất sao cho bánh ngoài ≤ 450 mm/s, gia tốc ngang ≤ 3000 mm/s², gia tốc từng
bánh (do đổi tốc + đổi độ cong) ≤ 1500 mm/s², gia tốc tâm ≤ 1000 mm/s² (quét ngược để hãm kịp, quét xuôi để tăng tốc kịp).

| Vị trí trên cung (u = s / L) | 0 (đầu) | 0,14 | 0,25 | 0,36 | 0,5 (giữa) | 0,64 … 1 |
| :--- | ---: | ---: | ---: | ---: | ---: | :--- |
| Vận tốc tâm (mm/s) | 334,6 | 286,6 | 280 | 265,9 | 242,9 | đối xứng, về 334,6 |
| Giới hạn chặn | hãm kịp | gia tốc bánh | gia tốc bánh | bánh ngoài | bánh ngoài | — |

Trước đó cả cung chạy một tốc độ = tốc độ giữa cung (242,9 mm/s), nên xe phải hãm xuống 243 trước mỗi cua. Mô phỏng toàn
xe (`scratchpad/speed500`, chưa thử trên xe thật): thời gian 1 cung 576 → 506 ms.

Điều kiện nhận nối cua (trong vùng tắt ngắt): đang `MOTION_STRAIGHT` đi tới; khoảng còn tới đầu cung ≥
`CURVE_CHAIN_MIN_MM` (2 mm); vận tốc đặt hiện tại ≤ √(v_đầu_cung² + 2 × 1000 × khoảng còn lại) + 20 mm/s. Không đạt → hàm
trả 0, đoạn thẳng chạy tiếp như cũ và bộ giải cho xe dừng ở tâm ô góc rồi quay tại chỗ.

Các kết thúc của cua nối tiếp và cách bộ giải xử lý (`State_MoveStraight` / `Curve_Finish`):

| Kết quả | Xe ở đâu | Bộ giải làm gì |
| :--- | :--- | :--- |
| Ra khỏi cung (`Motion_CurveExits()` đổi) | Đang chạy trên hướng mới | `Straight_FromCorner`: cộng số ô, mở cạnh phía rẽ của ô góc, đoạn mới gốc tại ô góc, `st_cells` = số ô dự kiến sau cua, đặt điểm hãm |
| `MOTION_STATUS_CURVE_BLOCKED` | Đứng ở tâm ô góc, hướng cũ | Ghi tường phía rẽ của ô góc (không đè cạnh đã biết), DECIDE |
| `MOTION_STATUS_WALL` | Dừng sớm vì tường trước | `Curve_SetPosition` làm tròn ô, ghi tường trước (đè), DECIDE |
| `MOTION_STATUS_FAIL` | Dừng (lệch hướng, bị nhấc…) | `Curve_SetPosition`, `Motion_Failed` → PAUSED nếu bị nhấc, ERROR nếu không |
| Còn chạy quá `MAZE_TURN_TIMEOUT_MS` (4000 ms) | — | `HW_Brake`, ERROR |

`Curve_SetPosition`: quãng đã đi < tâm ô góc → làm tròn như đi thẳng, hướng cũ; ≥ tâm ô góc → ô góc, hướng mới.

Bộ giải phát hiện "đã ra cung" bằng bộ đếm `Motion_CurveExits()` (đọc trước khi nối cua) thay vì đọc chế độ chuyển động,
nên kể cả khi xe dừng ngay sau khi ra cung, quãng đã đi vẫn được hiểu theo gốc mới.

### 5.5 Cua cong đứng riêng (`Smooth_Turn_Begin`, `Smooth_Turn_Left_90`, `Smooth_Turn_Right_90`)

Cùng `Curve_Update` nhưng bắt đầu và kết thúc đứng yên: `Motor_SetSpeed(0,0)`, tiếp cận 1 ô (không quá vận tốc đầu
cung), cung theo bảng vận tốc (giới hạn thêm bởi `v_max`, mặc định `CURVE_V_MAX_MMS` 300: 300 → 243 → 300), pha C (giữ
vận tốc cuối cung tới khi lệch hướng < 2° và lệch ngang < 3 mm, rồi tăng trần tốc độ 1000 mm/s²; sau 60 mm cân giữa ô
theo tường bên), dừng ở tâm ô sau cua. Dùng bởi `Smooth_Turn_Test` và `Turn_Left(90)` / `Turn_Right(90)` (kéo theo
`Rectangle_Test`). Bộ giải mê cung **không** dùng bản đứng riêng.

### 5.6 Quay đầu ở ngõ cụt

Ở điểm đọc ô k, kế hoạch quay đầu → đích = ô k (xe hãm từ tốc độ vào cua trong 90 mm) → `MOTION_STATUS_DONE` hoặc
`MOTION_STATUS_WALL` (tường trước gần) → DECIDE → `Turn_Toward(lui)` → nếu tường trước đã biết hoặc `HW_FrontIR()` > 400
(`MAZE_ALIGN_ON_FRONT_WALL` = 1, `MAZE_ALIGN_MIN_INTERVAL_MS` = 0) → `MAZE_STATE_ALIGN` (`Wall_Align_Begin` / `Poll`) →
`MAZE_STATE_U_TURN` (`Turn_Angle_Begin(180)`). Căn không được không phải lỗi: vẫn quay.

## 6. Căn vuông góc tường trước (`MOTION_HOLD`, `Hold_Update`)

`Wall_Align_Begin` bật chế độ đứng giữ hướng với `ws_force` = 1 (không thấy tường thì báo hỏng ngay thay vì chờ).
`Hold_Update` chạy mỗi 2 ms với thứ tự ưu tiên:

1. Giới hạn thời gian: có tường (hoặc `ws_force`) mà chưa xong quá `WALL_ALIGN_MAX_MS` (2500 ms) → hỏng.
2. Quá gần (`front` > `WALL_STOP_IR` 2000) → lùi `WALL_CREEP_MMS` (30 mm/s) tới dưới 1700.
3. Đang tiến tới tường → tiến 30 mm/s, dừng khi `front + rate × 0,04 ≥ 1700`; quá `WALL_APPROACH_MAX_MM` (200 mm) → hỏng.
4. Đang quay chỉnh (`WS_TURN`) → quay ≥ 40 °/s, chốt dừng khi gần đích hoặc đã vượt; đứng yên 100 ms → đo lại.
5. Giữ hướng: lệch > 2° thì quay về (40–180 °/s), < 0,7° thì phanh.
6. Đứng yên: máy trạng thái `ws`.

```mermaid
stateDiagram-v2
    [*] --> WS_IDLE
    WS_IDLE --> WS_MEAS : đứng yên 100 ms, cả 2 mắt >= 600, khoảng cách đúng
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
`heading_target` về `ws_href`, MPU không đổi, `wall_gain` = 0 (lần sau đo lại). `Wall_Align_Poll` trả `WALL_ALIGN_OK`
hoặc `WALL_ALIGN_FAILED` (kèm `Motor_SetSpeed(0,0)`), quá `WALL_ALIGN_TIMEOUT_MS` (3000 ms) cũng là hỏng.

## 7. An toàn: các nguồn khóa động cơ

```mermaid
flowchart TD
    A1["Lift_Update, callback I2C: nghiêng > 20 độ, hoặc vz > 0.12 m/s, hoặc lật > 30 độ/s khi quay trục đứng < 80 độ/s, liên tục 200 ms"] --> L["Lift_Lock"]
    A2["Collision_Update, collision.c: trong 40 ms có 3 mẫu gia tốc động ngang >= 0.6 g, biến thiên >= 0.3 g trong 10 ms, mất >= 0.12 m/s; chỉ khi PID chạy"] --> L
    A3["Check_Robot_Picked_Up, ngắt TIM9, chỉ khi đang chạy MODE: bánh nhanh hơn tốc độ đặt > 120 mm/s liên tục 30 ms, ref > 50 mm/s"] --> F["MPU6500_ForceLifted"]
    A4["Nhánh IR của Check_Robot_Picked_Up: TẮT, PICKUP_IR_ENABLE = 0"] -.-> F
    F --> L
    A5["MPU6500_Setup: hiệu chỉnh lỗi lúc khởi động"] --> L2["robot_lifted = 1 ngay từ đầu, gyro_offsets_ok = 0"]
    L --> M["robot_lifted = 1, imu_state PICKED_UP hoặc CRASHED, LED PB15 tắt"]
    M --> N["Motion_OnLifted: motion_result LIFTED nếu đang chạy, Motor_Stop"]
    N --> NODEO["Các lệnh chạy sau bị chặn: Motor_SetPWM ép 0, Motor_SetSpeed gọi Motor_Stop, Motion_Start từ chối"]
    NODEO --> P["ModeManager_Update thấy robot_lifted khi đang chạy: Enter_Paused"]
```

Mở khóa chỉ có một đường (`Lift_Update`, callback I2C): khi đang bị khóa, mọi mẫu phải "yên" liên tục `LIFT_PLACE_S`
(1 s): |gyro| < 2 °/s cả 3 trục, `gz_dev` < 0,2 °/s, độ rung gia tốc < 4 mg, 2 bánh < 1 mm/s, nghiêng < 10°; sau đó nhiễu
Gz < 0,3 °/s và nửa đầu / nửa sau lệch < 0,1 °/s. Đạt → offset gyro 3 trục mới, hướng trọng lực mới, `yaw_angle` = 0,
`robot_lifted` = 0, LED PB15 sáng, `Motion_OnPlaced()` (hướng đích = hướng lúc đặt, gốc odometry = chỗ đặt).

Offset không tin được (`gyro_offsets_ok` = 0: hiệu chỉnh lúc bật nguồn không đạt, chưa đặt xuống lần nào): bỏ điều kiện
|gyro| < 2 °/s, vì |gyro| đã trừ offset lệch thì xe nằm yên vẫn không qua; thay vào đó nhiễu cả trục X, Y trên cửa sổ
cũng phải < 0,3 °/s như lúc hiệu chỉnh. Đặt xuống thành công thì `gyro_offsets_ok` = 1. Trước 24/10/2026 không có ngoại lệ
này: bật nguồn lúc xe bị xoay làm offset X / Y lệch > 2 °/s (hoặc Z > 5 °/s, quá mức offset Z tự bám) thì xe khóa mãi,
`STATE_START` chờ mãi và không in gì. Mô phỏng (`scratchpad/bootcal`, `MPU6500_Setup` + `mpu6500.c` thật): offset lệch
X 4 / Y −3 / Z 8 / (6, 5, −10) °/s → bản cũ khóa mãi, bản mới mở khóa sau 1,5–1,9 s nằm yên; cầm tay run 10 s: 0 ms bị
nhận nhầm là đã đặt xuống ở cả hai bản; 24 kịch bản tường / IMU / hiệu chỉnh cũ cho kết quả giống hệt.

## 8. Tạm dừng và chạy tiếp

```mermaid
flowchart TD
    A["Đang chạy: robot_lifted hoặc maze PAUSED"] --> B["Enter_Paused"]
    B --> C["Maze_Pause: chốt ô hiện tại, MAZE_STATE_PAUSED"]
    C --> D["Motor_Stop, mm_resume_to = trạng thái đang chạy"]
    D --> E["UART: TAM DUNG ... dat lai o x y mui huong ..., dung im 3s se chay tiep"]
    E --> F["Save_Map LIFTED"]
    F --> G["Still_Restart: chụp 4 IR, quãng 2 bánh, mốc thời gian"]
    G --> H{"Still_Holding"}
    H -->|"sai"| G
    H -->|"đúng"| I{"đã 3000 ms và robot_lifted = 0?"}
    I -->|"chưa"| H
    I -->|"rồi"| J["STATE_RESUME: Maze_Resume, UART CHAY TIEP"]
    J --> K["Về mm_resume_to; maze ở DECIDE_PATH: đọc lại tường trước, tính lại đường"]
```

- `Maze_Pause` chốt vị trí: đang đi thẳng → làm tròn quãng đã đi tới tâm ô gần nhất; đang cua → ô góc, hướng theo phần cung
  đã đi (`Curve_SetPosition`); vừa ra cung nhưng luồng chính chưa xử lý → `Straight_FromCorner` trước rồi làm tròn; đang
  căn tường → kết thúc lệnh căn; đứng / quay tại tâm ô → giữ ô và hướng cũ.
- `Still_Holding`: mỗi bánh lăn ≤ 1 mm, độ rung gia tốc ≤ 4 mg, |tốc độ quay| ≤ 2 °/s, mỗi mắt IR không đổi quá
  max(25, 8 %).
- **Người dùng phải đặt xe lại đúng ô và hướng đã in ra.** Code không có cách tự kiểm tra vị trí sau khi đặt lại.

## 9. Tổng hợp xử lý lỗi

| Lỗi | Phát hiện ở đâu | Xử lý | Người dùng thấy |
| :--- | :--- | :--- | :--- |
| IMU không trả lời / động cơ bị khóa (lúc bật nguồn) | `ModeManager_Init` (đọc `imu_ready`, `motor_hw_ok`) | Chỉ in | "LOI IMU: …" / "LOI DONG CO: …" trước "SAN SANG" |
| Hiệu chỉnh gyro lúc bật nguồn không đạt | `ModeManager_Init` (`robot_lifted` = 1) | Xe bị khóa tới khi nằm yên ~1 s (mục 7) | "IMU: chua hieu chinh duoc gyro … dat xe nam yen tren san …" |
| Chọn chế độ không hợp lệ (IMU lỗi, động cơ khóa, Flash trống / hỏng, map chưa có đường, che 0 hoặc ≥ 4 lần) | `Select_Mode`, `Check_Mode` | Không chạy, không lưu, không gửi bản đồ | "Che N lan: KHONG CHAY - …", 3 tiếng lỗi |
| Chọn xong mà chưa chạy được (xe bị khóa an toàn, tay còn che mắt trái) | `State_Start` (`Start_WaitReason`) | Chờ; quá 20 s thì bỏ, `STATE_ERROR` → IDLE | "CHO CHAY (Ns): …" mỗi 3 s, rồi "KHONG CHAY: cho qua 20s - …", 3 tiếng lỗi |
| MODE 2 không có đường lúc bắt đầu | `Start_Mode2` | `Enter_Error(…, false)` | "LOI: MODE 2: map khong co duong toi dich", bản đồ được gửi, 3 tiếng lỗi |
| Không còn đường tới đích | `State_DecidePath` (`Plan_BestDir` = `DIR_NONE`) | `HW_Stop`, `MAZE_STATE_ERROR` → `Enter_Error(…, true)` | "LOI: …", lưu Flash ERROR, gửi bản đồ, 3 tiếng lỗi |
| Quay tại chỗ vượt góc đích quá 30°, hoặc cua lệch hướng mẫu quá 30° (sai dấu gyro, bị va, kẹt) | `Motion_Update` (`MOTION_ABORT`, không xét khi đi thẳng từ 25/10/2026) | Vận tốc đặt 0; bộ giải nhận `FAIL` → ERROR (hoặc PAUSED nếu đang bị nhấc) | Như trên |
| Đi thẳng lệch hướng nhiều | Không còn hủy theo lệch hướng | Chỉ dừng khi quá giờ đoạn thẳng hoặc bộ va chạm phát hiện | Như trên (nếu quá giờ) |
| Đoạn thẳng quá giờ | `State_MoveStraight`: > 3000 ms + 2 × thời gian chạy hết đoạn ở min(tốc độ, 600) | `HW_Stop`, ERROR | Như trên |
| Quay / cua quá giờ | `State_Turn`, nhánh cua của `State_MoveStraight`: > 4000 ms | `HW_Brake`, ERROR | Như trên |
| Không bắt đầu được lệnh chuyển động | `HW_*Begin` trả false (`Motion_Start` từ chối) | `Motion_Failed` → PAUSED nếu bị nhấc, ERROR nếu không | Như trên |
| Bị nhấc / va chạm / mất tải bánh | mục 7 | Tạm dừng (mục 8) | "TAM DUNG (…)", với va chạm thêm "VA CHAM #n: D … J … DV …", lưu Flash LIFTED |
| Ghi Flash lỗi | `Flash_SaveMap` trả `FLASH_ERR_*` | Chỉ in kết quả, lượt chạy vẫn tiếp tục | "LUU FLASH … -> LOI GHI / LOI XOA / LOI DOC LAI" |
| Lỗi I2C / DMA đọc IMU bị từ chối | `HAL_I2C_ErrorCallback`, `MPU6500_Tick` | Đếm lỗi, chu kỳ sau đọc lại; `dt` tính cả chu kỳ bị lỡ | Chỉ thấy trong `MPU6500_Test` |
| Căn tường không được | `Wall_Align_Poll` = FAILED | Không phải lỗi: hướng giữ như cũ, vẫn quay đầu | — |
