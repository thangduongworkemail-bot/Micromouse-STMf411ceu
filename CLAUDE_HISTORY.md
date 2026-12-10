# CLAUDE_HISTORY.md

> Archived 2026-12-11: the full former CLAUDE.md (dated design notes, hardware measurements and sim results from 2026-10-09 to 2026-12-01), moved out of CLAUDE.md because it was 231 KB and loaded into every session. It is **not** kept up to date: later changes (PWM_MAX 3000, split YAW_SCALE, MPROF_RUN gains, C² curve set, diagonals, Edge-Graph Dijkstra, ...) are in `docs/` and the code. Use it to look up *why* a value or mechanism exists (grep by define/function name), and verify every number against the code before relying on it.

---



## Project

Micromouse robot firmware for an STM32F411CEU6 (Cortex-M4F, UFQFPN48) on a custom board, built with STM32CubeIDE 1.19 / CubeMX 6.15 (FW_F4 V1.28.3, HAL drivers). The code is at the hardware bring-up stage: IR sensors, encoders, IMU, motor PWM and USB telemetry are each wired up and tested on their own. Of the cascaded PID named in the README, only the inner per-wheel velocity loop exists so far (`Motor_Speed_Control`). It is off by default (`motor_pid_enable = 0`). Comments are in Vietnamese, and strings sent over USB are Vietnamese without diacritics. Since 2026-11-30 the full build (`APP_MAZE` 1) is driven by one hierarchical state machine with a single writer, `robot_hsm.c` (see "HSM" under Runtime architecture); the test build (`APP_MAZE` 0) keeps the older blocking architecture.

Application code is split by subsystem. Each module's header is in `Core/Inc/`:

| File | Contains |
|---|---|
| `main.c` | CubeMX init plus `USER CODE` blocks: `CDC_Print`/`CDC_WaitHost`, the start-up order, the TIM9 dispatcher `HAL_TIM_PeriodElapsedCallback` (full build: only `Robot_ISR_2ms_Update()`), and the `while(1)` loop (full build: only `Robot_MainExecute()`) |
| `robot_hsm.c` / `robot_hsm.h` | The single-arbiter HSM (2026-11-30, full build only): `g_robot` (16-bit state, feature/fault/event/cmd flag registers, motion goal), the 4-step TIM9 tick `Robot_ISR_2ms_Update`, the arbiter `Robot_DecideNextState` (sole writer of the state), the main-thread executor `Robot_MainExecute`. See "HSM" |
| `main.h` (`USER CODE` EC/EFP) | `CONTROL_DT` (shared 2 ms tick) and the `CDC_Print`/`CDC_WaitHost`/`UART_Print`/`UART_WaitStart` prototypes |
| `pid.c` / `pid.h` | Motor driver, encoders, velocity PID, the outer motion loop (`Move_Straight`/`Turn_Angle`, encoder distance plus gyro heading), the smooth 90° curve turn (standalone `Smooth_Turn_*` for tests and `Turn_Left/Right(90)`, chained `Move_Straight_ChainTurn` for the maze solver), `PID_Test`, `Rectangle_Test`, `Straight_Test`. All tuning and pin/sign config `#define`s live in `pid.h`. In the full build (`MOTION_HSM`) the mechanism is chosen from the HSM state every tick and loaded through the `Motion_Load*`/`Motion_PID_Step_2ms` API; the blocking API only works in the test build |
| `mpu6500.c` / `mpu6500.h` | **MPU6500 only**, no MPU6050/9250 code paths, I2C address `MPU6500_ADDR`. IMU init (including a `WHO_AM_I` read into `mpu_whoami`: 0x70 MPU6500, or 0x71 for the MPU9250 die actually fitted) and calibration, DMA read tick, `HAL_I2C_MemRxCpltCallback`, `HAL_I2C_ErrorCallback` (counts I2C errors), angle math, `MPU6500_Test` |
| `collision.c` / `collision.h` | Collision detection from the MPU6500 accel only (`Collision_Update` per IMU sample from `Lift_Update`, config `COLLISION_*`, calibration logs `print_collision`/`Collision_LogPrint`); see "Collision detection" under Lift detection |
| `motor_char.c` / `motor_char.h` | Characterization tests for the new motor (encoder check, PWM sweep, PWM steps, closed-loop PID) run in sequence by `Motor_Char_Sequence` with beeps, recorded by the TIM9 hook `Motor_Char_Tick`, CSV dump over USB CDC only for `tools/motor_char_report.py`; see "New motor" under Gotchas → Wheel geometry |
| `adc.c` / `adc.h` | IR ADC+DMA start, emitters, `adc_value[]`, front and side sensor equalization (`IR_FL_ToRef`, `IR_L_ToRef`), filtered values for control (`IR_Tick`, `IR_*_Filt`), side IR → body-edge distance in mm (`IR_L_MM`/`IR_R_MM`, since 2026-12-01, see "LED retune") |
| `solving_maze.c` / `solving_maze.h` | On-robot flood-fill maze solver with continuous straights (see "Maze solver"). Fully non-blocking. Since 2026-11-30 it has no state machine of its own: the HSM main thread calls `Maze_OnEnterDecide`/`Maze_SenseWalls_OnStraight`/`Maze_OnPauseRecordPose`/`Maze_OnResume`, and the solver answers with HSM commands |
| `flash_storage.c` / `flash_storage.h` | Maze map persistence in Flash sector 7 (`FlashMapData`, append log + CRC32, see "Flash map storage") |
| `mode_manager.c` / `mode_manager.h` | Since 2026-11-30: services for the HSM (`MM_*`), no states. Buzzer patterns, mode validation/start (`MM_Mode_Validate`/`MM_Mode_Start`), Flash save (`MM_Save_Map`), UART print gate, and ISR helpers (left-IR debounce, encoder overspeed, stillness snapshot). The mode/pause logic it used to own (see "Mode Manager", 3 modes since 2026-10-15) is now HSM states; `ModeManager_Init/Update` and `Check_Robot_Picked_Up` are gone |

**Build switches, `Core/Inc/app_config.h`** (2026-11-30, user: "this version is only for testing; hide the maze code to save memory").
- **Current build is the full robot again** (2026-11-30, user: "build the complete project with the current parameters, replacing the old ones"). `APP_MAZE` 1 and `APP_OLD_TESTS` 0. `main.c` calls `ModeManager_Init()` and `ModeManager_Update()` (replaced the same day by the HSM: `Robot_FSM_Init()` / `Robot_MainExecute()`, TIM9 `Robot_ISR_2ms_Update()`; HSM build text 135,356 / data 1,044 / bss 51,144 B, 0 warnings). `Curve_Test`/`Curve_Test_Poll` are commented out; the St tests and motor_char stay in the source and are dropped by `--gc-sections` until called. Size: text 130,708 / data 952 / bss 90,976 B, 0 warnings.
  - Parameters changed in that switch:
    - `YAW_SCALE` 1.0 → 1.0016, from `Gyro_Wall_Test`.
    - Old-motor comments fixed (`~550 mm/s`, `~470 PWM`, `CURVE_WHEEL_MAX_MMS`, `MAZE_RUN_SPEED_MMS`).
    - Everything else was already the new-motor set: floor PID gains, `ROT_*`, `PWM_MAX` 2168, `ENCODER_CPR` 70, back-align and false-contact fixes.
  - Kept on purpose:
    - curve and maze speeds (validated in `Curve_Test` at entry 335 mm/s);
    - IR thresholds (sensors unchanged);
    - `TRACK_WIDTH_MM` 76 (spins suggest an effective ~78.5 mm, but the gyro closes the loop);
    - `BACK_AXLE_TO_TAIL_MM` 30 (unmeasured);
    - `MAZE_BACK_ALIGN_ON_UTURN` 0.
  - `PICKUP_ENC_OVERSPEED_MMS` 120 was checked against both hardware curve logs: the largest wheel-over-ref excess on straights is 40–80 mm/s, so it is unchanged.
  - **Not run on hardware with the new motor:** the maze flow, `Wall_Align` (front-wall squaring, creep at `WALL_CREEP_MMS` 30) and the Mode Manager. The old maze harnesses (`mm_sim`, `maze_full`, `wall_sim2`) are no longer on disk.
  - **Follow-up the same day** (user: "fast run 1 m/s, explore stays 0.5 m/s; the diagonal LEDs are now at 20°; check back-wall MPU alignment and wall-following; add an instant reaction when about to hit a wall", then: "it should avoid, not stop"):
    - `MAZE_RUN_SPEED_MMS` 1000; search 500 and return 400 unchanged. The speed run brakes for its known turns through the slow point at the turn cell (√ profile at `MOVE_DECEL_MMS2` 1000, about 444 mm from 1000 to 335 mm/s).
    - **Side-eye geometry** (`SIDE_EYE_*` in `pid.h`, from the user):
      - The eyes point 20° forward of sideways and sit 70 mm ahead of the axle, 25 mm off the centre line.
      - The beam meets a centred side wall at `SIDE_EYE_LOOK_MM` = 70 + 59·tan 20° = 91.5 mm ahead of the axle; the beam path is 62.8 mm.
      - `MAZE_SENSE_BEFORE_MM` and `CURVE_SENSE_BEFORE_MM` are now that macro (was 90, which assumed 45° eyes looking ~94 mm ahead). It is still > the arc's D 81.8.
      - Near-sideways eyes move the look point only ~3.6 mm per 10 mm of lateral offset.
      - The IR thresholds (`WALL_CENTER_L/R_IR` 240/280, `WALL_SIDE_PRESENT_IR` 130) are from 2026-10-14. If the eyes were re-aimed since, re-measure them.
    - `MAZE_BACK_ALIGN_ON_UTURN` 1. The maze integration (`State_BackAlign` after a U-turn with a known wall behind; also the goal U-turn of `Maze_StartReturn`) was reviewed. Back_Align itself ran on hardware in the curve and gyro tests (heading snapped every time, gyro offset re-zeroed). The false-contact fix is not yet confirmed on hardware, and `BACK_AXLE_TO_TAIL_MM` is still unmeasured.
    - Wall centring (`wall_center` = 1, P-only `WALL_CENTER_KP` 60) is active in the full build; only the St tests switch it off while they run. Sim `CORR=y0,th0` (corridor ±84 mm, 20° eyes at (70, ±25), centre reads 240/280, no-wall 40) with ROT 0.3 / YAWF 650:
      - 20 mm + 3° start at 500 mm/s: 16 → 11 → 4.4 mm after 150/300/600 mm, then a steady 3.5 mm (the P-only offset for a 3° gyro-frame error).
      - The same start with centring off drifts to 34.8 mm.
      - −40 mm at 1000 mm/s: +2 mm after 600 mm.
      - The plain plant gives the same.
    - **`Wall_Avoid(v, head_err)`: instant wall avoidance** (`pid.c`, `AVOID_*` in `pid.h`; runtime `wall_avoid_enable`; telemetry `wall_avoid_ticks`, `wall_avoid_min_gap`). The user's correction: "the instant function is not for stopping, it is for avoiding walls/objects instantly". An emergency *brake* was written first (`Wall_Emergency`, `MOTION_EMERG`/`MOTION_WALL_EMERG`) and then removed; it stopped 800/1000 mm/s head-on approaches 39/13 mm short in the sim.
      - No stopping and no slowing down. It adds an avoidance yaw rate on top of the heading PD's `HEADING_MAX_DPS` clamp. While it is active, the differential ramp runs at `AVOID_DIFF_ACCEL_MMS2` 6000 instead of `MAX_ACCEL_MMS2` (`avoid_active` in `Motor_Speed_Control`).
      - It uses the side eyes only. Clearance of the body edge at the nose: c = `SIDE_EYE_WALL_MM` (59) · √(IR_centre/IR) − (`ROBOT_HALF_W_MM` 40 − 25); centred, c = 44 mm. **Since 2026-12-01 c = `IR_L_MM()`/`IR_R_MM()` from the measured table, saturated readings count as 0, and the rate is held 20 ms after a wall appears (see "LED retune").**
      - Closing speed = max(v·sin(heading deviation towards that side), −dc/dt from IR).
        - The IR rate is used only after the wall has been seen for `AVOID_SETTLE_MS` 40 ms, so a wall reappearing after an open cell does not count as a dive. It is clamped to v·sin 30°.
        - The gyro term alone misses a misaligned gyro frame; the IR term catches it.
      - If c − closing·`AVOID_LOOK_S` 0.12 < `AVOID_GAP_MM` 15, it turns away at 15 °/s per missing mm. The rate is clamped to min(300, `CURVE_A_LAT_MAX_MMS2`/v). With walls on both sides the two commands add up.
      - Active in `MOTION_STRAIGHT` with `move_wall`, and in `MOTION_CURVE` outside the arc; v must be > `AVOID_MIN_MMS` 100. `heading_target` is untouched, so the PD returns the robot to its heading afterwards.
      - **The front eyes are not used.** Their cones are narrow and look straight ahead at ±15 mm, so an object overlapping the body edge (15–40 mm lateral) is in a blind spot until contact. Seen at IR ≥ 300 (~70 mm) leaves ~0.14 s at 500 mm/s, about 15 mm of lateral shift. A front-asymmetry version never avoided an object in the sim and scraped longer, so it was removed. Head-on walls still use the normal front stop.
      - Sim (`sim_yawf.c`: `CORR`, `OPENL`/`OPENR` open-cell masks, 4 body-corner clearances; `OBJ=x,y,w` objects with per-eye ±12° cones), ROT 0.3 / YAWF 650, wall centring on as in the maze:
        - Diving into a wall at 20° / 30° / −30°, 500 and 1000 mm/s: without the reflex the body goes through the wall; with it there is **no contact**, minimum clearance 4.4–6.2 mm. The plain plant at 30°: 6.5 mm.
        - At 8° the old `WALL_SIDE_IR` avoidance already keeps ≥ 7 mm; the reflex adds 0–2.6 mm.
        - No false avoidance with alternating open cells, centred or 15–25 mm off (≤ 3 ticks): clearances 42.9 / 27.8 / 17.7 mm; 20 mm + 3° unchanged (20.6 mm).
        - Curve and back-align results unchanged. Curve_Test on the *plain* plant gives 17–19° max heading with or without the reflex; that is the known `ROT_*` effect, and the matched plant gives 1.1–3.1°.
      - Depends on the side IR calibration: centre readings 240/280 and presence threshold 130. If the right eye's high no-wall reading (218–266) is real, the reflex will see a right wall that is not there.
    - Size: text 133,572 / bss 91,064, 0 warnings. Still not run on hardware: maze flow, front `Wall_Align` with the new motor, 1 m/s straights, `Wall_Avoid`.
  - **IR warning (old LEDs, superseded by "LED retune" 2026-12-01, where presence is a distance and the no-wall readings map to ~120–200 mm):** in the curve tests the right side eye read 218–266 with no wall (left 105–128), above `WALL_SIDE_PRESENT_IR` 130, which `MAZE_SIDE_WALL_IR` uses. In a maze that would read as a right wall everywhere. Check `print_LED` in the real maze before running.
- `APP_MAZE` 0: `robot_hsm.c`, `solving_maze.c`, `mode_manager.c` and `flash_storage.c` are wrapped whole in `#if APP_MAZE` and compile to empty. `main.c` switches by `#if APP_MAZE`: the test build's TIM9 callback runs `Motor_Speed_Tick()` + `Motor_Char_Tick()` + `MPU6500_Tick()`, `MPU6500_Setup()` runs before `while(1)`, and `pid.c` is built with `MOTION_HSM` 0 (blocking API, legacy lift safety net). The headers stay, because `pid.c` uses `BUZZER_*`/`UI_IR_*` from `mode_manager.h`. Test build after the HSM refactor: text 106,716 / bss 88,864 B, 0 warnings.
- `APP_OLD_TESTS` 0: hides `PID_Test`/`PID_Test_Report`/`print_SpeedPID` with `pid_log` (12 KB) and `pid_test_speeds`, `Smooth_Turn_Test` with `cv_log` (10.8 KB) and its ISR logging in `Curve_Update`, and `Rectangle_Test` with `MotionSeg`. These are old-motor tests superseded by motor_char, `Curve_Test` and `Straight_Test`; prototypes in `pid.h` are behind the same switch. `motion_result_str` stays because the St tests use it.
- Measured: test-only text 139,484 / bss 93,624 B; both switches at 1 give exactly the previous 143,172 / 116,432. Both build with 0 warnings.
- `--gc-sections` already dropped never-called functions (the maze solver itself was 0 B in the image). The real cost was the ISR-referenced old-test logs.
- Switching back to a test build: set `APP_MAZE` 0 (`main.c` follows by `#if`), and enable the wanted test plus its `*_Poll` in the `WHILE` block. `scratchpad/charsim/run.sh` copies `app_config.h`.

`Simulator/mms-c/` is **host-side C, not firmware**. It is a vendored copy of github.com/mackorone/mms-c at commit `0342718` (2019-09-21), with its `.git` removed. It is the algorithm template for the mms Micromouse simulator.
- `API.c/h` (`API_wallFront()`, `API_moveForward()`, which returns 0 on crash, and so on) speaks the stdin/stdout protocol, so log through stderr only. The logger is named `log_msg` because `log` clashes with the C builtin.
- It replaced the earlier `Simulator/mms-cpp` on 2026-10-10. `Main.c` is a direct port of that `Main.cpp`; on 40 competition mazes, 10 of them with a mid-run reset, a harness found the two versions send identical command streams and logs.
- The IDE source entries are only Core/Drivers/Middlewares/USB_DEVICE, so it is never compiled into the firmware.
- Build: `gcc -O2 -static API.c Main.c -o a.exe`. Its `.gitignore` excludes `*.exe`.
- In mms on Windows, Run Command must be the **full path** to `a.exe`, because QProcess doesn't resolve relative to the algorithm directory. Watch for a pasted trailing newline, which caused "cannot find the file specified". mms keeps its config in `HKCU\Software\mackorone\mms\mouseAlgos`; the user's mms.exe is a prebuilt Qt6 build.

`Main.c` holds a **basic flood fill**. It explores start → centre and centre → start with unknown walls treated as open, re-flooding after every cell and showing distances with `setText`.
- **Exploration rounds:** after each return, it compares two shortest paths from start: one over visited cells only, one optimistic (unknown cells treated as open). If the visited-only path is longer, it does another exploration round, up to `MAX_ROUNDS` = 5. Once they are equal, the path is provably optimal.
- **Final run:** start → centre over visited cells only (`knownOnly`).
- **Reset:** keeps the wall map and restarts exploration.
- **Tested** with Python harnesses emulating the mms protocol:
  - 20 random mazes;
  - 60 real competition mazes from `Simulator/mazefiles/classic`, which is micromouseonline/mazefiles, gitignored.
  - Result: no crashes, and the final run equalled the true shortest path in 60/60, averaging 1.9 rounds (max 4).
- **Build** for mms with `gcc -O2 -static API.c Main.c -o a.exe`. Use `-static` so mms can run it without the MSYS2 DLLs.

`Simulator/mms/` (the simulator source, Qt6) is gitignored. Its MSYS2 build was attempted, but `qmake6` failed with "failed to parse default include paths" and the build was stopped at the user's request. The IDE source entries are only Core/Drivers/Middlewares/USB_DEVICE, so it is never compiled into the firmware. Build it with MSYS2 g++: `g++ API.cpp Main.cpp -o a.exe`; its `.gitignore` excludes `*.exe`.

IR → mm exists for the side eyes only (2026-12-01); the front eyes and the front-wall logic in `pid.c` (see "Walls") still work on equalized IR values. Each module has its own `static char msg[200]` for printing; there is no shared global `msg`. Do **not** enable CubeMX's "Generate peripheral initialization as a pair of .c/.h files per peripheral", because it would generate its own `Core/Src/adc.c` and clobber this one.

## Build, flash, debug

There are no tests or linters. The build is the CubeIDE managed build. Its makefiles are generated into `Debug/` (and `Release/`), which are gitignored. `make` and the GCC 13.3 toolchain come bundled inside CubeIDE and are not on PATH. To build from Git Bash at the repo root:

```bash
TC=/c/ST/STM32CubeIDE_1.19.0/STM32CubeIDE/plugins
export PATH="$TC/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.13.3.rel1.win32_1.0.0.202411081344/tools/bin:$TC/com.st.stm32cube.ide.mcu.externaltools.make.win32_2.2.0.202409170845/tools/bin:$PATH"
make -C Debug -j8 all      # -> Debug/version1.elf (+ .map, .list, size report)
make -C Debug clean
```

`Debug/**/subdir.mk` lists only the sources that existed the last time the IDE generated it. After you add or remove a `.c` file, change `.cproject` options, or start from a fresh clone, regenerate the makefiles: build once in the IDE, or close the IDE (it holds a workspace lock) and run:

```bat
C:\ST\STM32CubeIDE_1.19.0\STM32CubeIDE\headless-build.bat -data C:\Users\ADMIN\STM32CubeIDE\workspace_1.19.0 -build version1/Debug
```

On a workspace where the project isn't imported yet, add `-import <repo path>`. The IDE compiles only these source folders: `Core`, `Core/Startup`, `Drivers`, `Middlewares`, `USB_DEVICE`.

Flash over ST-Link SWD. Sector 7 holds the saved maze map and is outside the image, so a normal flash keeps it; a full chip erase wipes it:

```bash
"$TC/com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_2.2.200.202503041107/tools/bin/STM32_Programmer_CLI.exe" -c port=SWD -w Debug/version1.elf -v -rst
```

For interactive debugging, use the IDE launch config `version1 Debug.launch` (ST-Link GDB server, SWD).

Compiler settings to know about:
- Debug builds with `-O0 -g3` and Release with `-Os`.
- Hard-float `fpv4-sp-d16`.
- `-std=gnu11 -Wall`.
- newlib-nano with `-u _printf_float`, so `%f` in `snprintf` works.

## CubeMX code generation rules

- **`version1.ioc` is the source of truth** for pins, clocks, peripherals, DMA and NVIC. Make peripheral changes there and regenerate. Don't hand-edit `MX_*_Init()`, `stm32f4xx_hal_msp.c`, the IRQ handler bodies in `stm32f4xx_it.c`, or `USB_DEVICE/Target/`. Never edit the `.ioc` text by hand.
- Regeneration keeps **only** code inside `/* USER CODE BEGIN x */ … /* USER CODE END x */` blocks. Everything else in `Core/` and `USB_DEVICE/` gets overwritten. The `.ioc` also sets `DeletePrevious=true`, so generated files that are no longer needed get deleted. The module files (`pid`, `mpu6500`, `adc`) are not touched by CubeMX. In `main.c` the user code is spread across these blocks:
  - `PFP`: the USB print helpers
  - `2`: the start-up order `ADC_IR_Start()` → `Motor_Init()` → (full build) `Robot_FSM_Init()` → `HAL_TIM_Base_Start_IT(&htim9)`, with TIM9 last so the ISR never sees an uninitialized module
  - `WHILE`, before `while(1)`: `ADC_IR_EmittersOn()`; in the test build also `MPU6500_Setup()` (init plus about 1.2 s of calibration, which then sets `imu_ready`). In the full build the HSM calls it from `ST_BOOT_IMU_CALIB`
  - `WHILE`: full build `while(1) { Robot_MainExecute(); }`; test build the chosen test and its `*_Poll`. Never add `HAL_Delay` there.
  - `4`: the TIM9 callback calls `Robot_ISR_2ms_Update()` (full build) or `Motor_Speed_Tick()`, `Motor_Char_Tick()`, `MPU6500_Tick()` (test build).
  - `PFP`: also `UART_TryRead()`, a non-blocking single-byte USART1 read that clears RXNE/ORE.
- New `.c` files under `Core/Src` are compiled automatically, but the IDE only sees files created outside it after a **Refresh (F5)** of the project. A missing module shows up as `undefined reference` at link time. For CLI builds, `Debug/Core/Src/subdir.mk` and `Debug/objects.list` must also list the file; an IDE or headless build regenerates both. The same applies when CubeMX enables a new HAL module. For example, USART1 needed `stm32f4xx_hal_uart.c` added by hand to `Debug/Drivers/STM32F4xx_HAL_Driver/Src/subdir.mk` and `objects.list` before the CLI build would link.
- `Drivers/` and `Middlewares/` are vendor code copied in by CubeMX. Don't modify them.
- Put new `#include`s in `USER CODE BEGIN Includes`. That block currently has `<math.h>` and `"usbd_cdc_if.h"`; `<stdio.h>`/`<string.h>` come in indirectly via `usb_device.h` → `usbd_def.h` → `usbd_conf.h`. The Debug build has zero warnings, so keep it that way.

## Runtime architecture

Clocks: 25 MHz HSE → PLL → 60 MHz SYSCLK. APB1 runs at 30 MHz, and all timer clocks run at 60 MHz. USB takes 48 MHz from PLLQ.

| Function | Peripheral | Pins | Notes |
|---|---|---|---|
| IR wall sensors ×4 | ADC1 IN4–IN7 → DMA2_Stream0 (circular) | PA4–PA7 | Hardware-triggered by TIM4 CC4 at ~5 kHz. `adc_value[0..3]` = front-left, left, right, front-right |
| IR emitters | GPIO | PA8, PA9, PA10 (4th unknown) | Currently just switched on at boot |
| Left motor | IN/IN driver (DRV8833-style). Both inputs are PWM on the same timer: IN1 = TIM1 CH2N, IN2 = TIM1 CH3N (complementary-only outputs, which are non-inverted) | IN1 PB0, IN2 PB1 | 20 kHz, ARR 2999, CCR preload on |
| Right motor | Same, IN1 = TIM5 CH4, IN2 = TIM5 CH3 | IN1 PA3, IN2 PA2 | 20 kHz, ARR 2999, CCR preload on |
| Left encoder | TIM3 encoder mode (TI1) | PB4/PB5 | |
| Right encoder | TIM2 encoder mode (TI1) | PA0/PA1 | ARR 65535, so it wraps as 16-bit even though TIM2 is 32-bit |
| IMU (MPU6500) | I2C1 at 300 kHz, RX on DMA1_Stream0 | PB6/PB7 | 7-bit address 0x68. The macro is named `MPU6050_ADDR` |
| Control tick | TIM9 update IRQ | — | ~500 Hz (2 ms) |
| Telemetry | USB OTG FS, CDC virtual COM port | PA11/PA12 | Sent with `CDC_Print()` |
| Bluetooth (HC-05) | USART1, currently **9600** 8N1 to match the HC-05 default; no DMA/IRQ | TX PA15, RX PB3 (AF7) | `UART_Print()` (blocking; its timeout scales with length/baud, because a fixed 100 ms cut lines at 9600) and `UART_WaitStart()` (waits for any received byte) in `main.c`. At 9600 a ~90-character `print_mpu6500` line takes about 95 ms. Switching the HC-05 to 115200 (`AT+UART`) and CubeMX to match makes it 12× faster. PA9/PA10 stay IR emitters |
| MPU status LED | GPIO | PB14 | `main.c` (user code) writes 1 when `MPU6500_Setup()` returns HAL_OK, 0 otherwise |
| Buzzer | GPIO | PB8 | Configured in CubeMX (`GPIO_Output`). `BUZZER_ON`/`BUZZER_OFF` in `mode_manager.h`, assumed active-high and an *active* buzzer (DC on = sound) |
| Run LED | GPIO | PB15 | On while the robot sits on the floor and may move; off while it is lifted (see "Lift detection"). The polarity is `LED_RUN_ON`/`LED_RUN_OFF` in `mpu6500.h`, assumed active-high like PB14 |

**HSM, `robot_hsm.c/.h`** (2026-11-30, user spec "Single-Arbiter HSM": one 16-bit state, one writer, 32-bit feature/fault/event/cmd registers, `tick_2ms` timing in the ISR, a fixed 4-step ISR). Full build (`APP_MAZE` 1) only. It replaced the Mode Manager state machine and the maze solver's own state machine; their sections below describe behaviour that still applies (modes, beeps, Flash save points, pause rules, solver logic) but no longer the code structure.
- **State encoding.** `g_robot.state` = `HSM_STATE(super, group, leaf)` = Super[15:12] | Group[11:8] | Leaf[7:0]. Helpers: `HSM_SUPER_OF`, `HSM_GROUP_OF`, `HSM_LEAF_OF`, `HSM_SG_OF` (Super|Group, for group checks). The states:
  - BOOT 0x0: `ST_BOOT_HW_CHECK`/`IMU_CALIB`/`FLASH_LOAD` 0x0001–3.
  - STANDBY 0x1: `ST_IDLE_READY` 0x1001; UI `ST_UI_BEEP_COUNT`/`WAIT_WINDOW`/`VALIDATE` 0x1101–3; PREP `ST_PREP_WAIT_SAFE`/`ZERO_GYRO` 0x1201–2.
  - ACTIVE_RUN 0x2: static `ST_RUN_DECIDE`/`CHECKPOINT`/`GOAL_BEEP`/`FINISH` 0x2001–4; `ST_STRAIGHT_CRUISE`/`BRAKE` 0x2101–2; `ST_CURVE_ENTRY`/`ARC`/`EXIT` 0x2201–3; `ST_PIVOT_TURN_90`/`UTURN_180` 0x2301–2; `ST_ALIGN_FRONT_WALL`/`BACK_PUSH`/`BACK_ZERO`/`BACK_FWD` 0x2401–4.
  - PAUSED 0x3: `ST_PAUSE_SAVE`/`WAIT_FLAT`/`HOLD_3S`/`RESUMING` 0x3001–4.
  - ERROR 0x4: `ST_ERR_LOG_SAVE`/`ALARM_BEEP` 0x4001–2.
- **One writer.** Only the static `HSM_Transition()` assigns `g_robot.state`, and only `Robot_DecideNextState()` (TIM9) calls it. It sets `prev_state` and `leaf_enter_tick`, resets `leaf_timeout_ticks`, sets `group_enter_tick` on a Super|Group change and `super_entered` on a Super change, and clears `FAULT_MOTION_*` and `pause_faults` on entering IDLE. Check: `grep -n "\.state *=" Core/Src/*.c` finds only the static initialiser and that line.
- **Flag registers** (`robot_hsm.h`):
  - `feature_flags`, `FEAT_*` bits 0–12, set with `Robot_SetFeature`. `FEAT_DEFAULT` is everything except `FEAT_COLLISION_DETECT` (its thresholds are uncalibrated).
  - `fault_flags`, `FAULT_*` bits 0–7. Step 1 recomputes them every tick, filtered by the features. `FAULT_MOTION_TIMEOUT`/`ABORT` are latched and cleared on IDLE.
  - `event_flags`, `EVT_*` bits 0–7. Raised by step 1 and by `pid.c` (`Robot_RaiseEvent`, `Robot_MotionReport`).
  - `cmd_flags`, `CMD_*` bits 0–13. Set only by the main thread.
  - The arbiter consumes all events and commands every tick; a command that does not fit the current state is dropped.
- **TIM9 = `Robot_ISR_2ms_Update()`, exactly 4 steps:**
  1. `Sensors_And_Faults_Update_ISR`:
     - `tick_2ms++`, then `Motor_Sensors_Tick()` (encoders, speeds, distance, odometry, `IR_Tick`);
     - copies the features into the gates `lift_detect_enable`, `collision_detect_enable` and `wall_avoid_enable`;
     - recomputes the faults (`MM_EncSlip_ISR` gives `FAULT_ENC_SLIP`);
     - left-IR debounce (`MM_UI_Debounce_ISR`), the 3 s stillness count in `ST_PAUSE_HOLD_3S`, the safe count in `ST_PREP_WAIT_SAFE`;
     - the non-blocking gyro zero (`Gyro_Zero_ISR_Step`) in `ST_PREP_ZERO_GYRO`/`ST_ALIGN_BACK_ZERO`.
  2. `Robot_DecideNextState`:
     - **Tier 1** (not in BOOT): `CMD_REQ_ERROR` goes to `ST_ERR_LOG_SAVE`. A hard fault (`FAULT_HW_*`) in PREP or ACTIVE_RUN goes to ERROR. In ACTIVE_RUN, a safety fault goes to `ST_PAUSE_SAVE` in the same tick: `FAULT_LIFTED`/`CRASHED`/`ENC_SLIP`, but only `FAULT_LIFTED` in `ST_ALIGN_BACK_PUSH`. `FAULT_MOTION_ABORT` goes to ERROR, and `CMD_REQ_IDLE` goes to IDLE.
     - **Tier 2** (time limits): the PREP group after 20 s goes to ERROR. The CURVE or PIVOT group after 4 s, or a straight past its own distance-based limit, sets `FAULT_MOTION_TIMEOUT` and goes to ERROR. The ALIGN group after 6 s goes back to `ST_RUN_DECIDE` with `MRES_FAILED`, which is not an error.
     - **Tier 3:** per-leaf transitions from events and commands, degraded by the features: `FEAT_SMOOTH_CURVE` off gives a pivot, and the align features off give `MRES_SKIPPED`.
  3. `Motor_Reflex_ISR`:
     - `motor_output_enable` = `FEAT_MOTOR_OUTPUT`; when it is 0, `Motor_SetPWM` writes all four motor CCRs to 0 (coast).
     - Straight, curve, pivot, `ALIGN_FRONT_WALL`, `ALIGN_BACK_FWD` and `ALIGN_BACK_PUSH` run `Motion_PID_Step_2ms(st, FEAT_WALL_PID)`.
     - Every other state runs `Motion_BrakeHold()` (brake, PID and ramp reset).
  4. `MPU6500_Tick()`.

  The ISR keeps time only with `tick_2ms`. A call graph built from the `.list` disassembly from the ISR roots reaches no print, Flash, maze, delay or blocking-IMU function. The only `HAL_GetTick` is the pre-existing one inside `HAL_I2C_Mem_Read_DMA` (`I2C_RequestMemoryRead` polls with a tick timeout), so a hung I2C bus can still stall the ISR, as before.
- **Mechanism from state** (`pid.c`, `MOTION_HSM` = `APP_MAZE`).
  - `Motion_PID_Step_2ms` sets `motion_mode = Motion_ModeOf(state)` every tick, then runs `Motor_Control_Step` (the old steps 1e–6).
  - The arbiter loads parameters on transitions: `Motion_LoadStraight` (returns the timeout), `Motion_UpdateStraight`, `Motion_LoadBrake`, `Motion_LoadBrakeFromCurve`, `Motion_ChainCurve`, `Motion_LoadCurve`, `Motion_LoadChainExit`, `Motion_LoadPivot`, `Motion_LoadAlignFront`, `Motion_LoadAlignBack`, `Motion_AlignBackSnap`, `Motion_AlignBackZeroDone`, `Motion_LoadAlignBackFwd`, `Motion_SetOriginISR`.
  - A motion never ends itself. `MFIN(result, evt, mres)` calls `Robot_MotionReport(evt, mres)`, and the `mech_done` latch holds a zero target until the state changes. Phase changes raise `MEVT(EVT_PHASE_DONE)`: straight arrived, curve ENTRY→ARC, ARC→exit, back push done.
  - The chained-curve exit is now `Motion_LoadChainExit` on the arbiter's next tick, 2 ms after the arc end; it used to be `Curve_ChainExit` inside the ISR. `cv_exits++` moved with it.
- **Main thread = `Robot_MainExecute()`** in `while(1)`. It never writes `state`. Each iteration it:
  - runs the buzzer and takes an atomic snapshot of state and flags;
  - does one-time on-entry work per leaf:
    - boot: `MPU6500_Setup` in `ST_BOOT_IMU_CALIB`, then the Flash check;
    - UI: the press beeps and `MM_Mode_Validate`;
    - PREP: wait-reason prints;
    - `ST_RUN_DECIDE`: `MM_Mode_Start` after PREP, `Maze_OnResume` after RESUMING, then `Maze_OnEnterDecide(last_motion_result)`, which submits the next command;
    - `CHECKPOINT`: Flash save; `FINISH`: Flash save (not after MODE 2) and map send, then `CMD_REQ_IDLE`;
    - `GOAL_BEEP`: `Maze_StartReturn`;
    - `ST_PAUSE_SAVE`: `Maze_OnPauseRecordPose(prev_state)`, the print, the save;
    - ERROR: log, save, map, beeps;
  - calls `Maze_SenseWalls_OnStraight()` in straight and curve states;
  - on every Super change, prints `[HSM] st=0x%04X prev=0x%04X flt=0x%02lX feat=0x%04lX` over UART.

  It fills `g_robot.goal` and then sets the command bit with IRQs off (`Robot_SubmitMotionCmd`, `Robot_SetCmd`, `Robot_RequestError`). Steps that wait for main end with `CMD_MAIN_STEP_DONE`.
- **Flag trace (2026-12-01, user: "while running, save the flags that were called, then write them to a log sent over UART when the robot hits an error").**
  - **Recording (TIM9):** right after `Robot_DecideNextState`, `Trace_Log` writes a 16-byte record into the RAM ring `trace_buf[HSM_TRACE_N` 128`]` whenever the tick had event or command flags, the fault flags changed, or the state changed.
    - Record contents: tick, new state ← previous state, the `event_flags`/`cmd_flags` consumed that tick, `fault_flags` *after* the decision (so `FAULT_MOTION_TIMEOUT`/`ABORT` latched by the arbiter show up), `isr_pending_mres`, `chain_status` and `err_code`.
  - **Printing (main thread):** on entry to `ST_ERR_LOG_SAVE`, for every error except `ERR_UI_INVALID`, `Trace_Dump` prints the last `HSM_TRACE_DUMP_N` (64) records over UART between `#TRACE_BEGIN n` and `#TRACE_END`, before the Flash save and the map dump. It respects `FEAT_UART_TELEMETRY`.
    - The ISR stops recording while it prints (`trace_frozen`).
    - Line format: ms before the print, state ← previous (short names such as `CRUISE`, `C_ARC`, `PIV180`), `E:`/`C:`/`F:` flag names (`PHASE,MDONE,FWALL,CBLOCK,UI_ON,UI_OFF,STILL3S,GZERO` / `BOOT,UIVAL,STRAIGHT,CURVE,PIV90,PIV180,AL_F,AL_B,CHKPT,GOALB,FINISH,STEP,IDLE,ERROR` / `IMU,MOTOR,LIFT,CRASH,SLIP,UNCAL,TMO,ABORT`), then `R:` motion result and `K:` chain status.
    - At 9600 baud a line takes ~60 ms, so 64 lines take ~4 s with the robot braked.
  - **Cost:** +2.7 KB flash, +2 KB RAM; full build text 141,572 / bss 53,864 B, 0 warnings.
  - **Checked in hsmsim:** `motor_off` dumps the run up to `ERR_LOG <- CRUISE F:TMO`. Clean runs and pauses print nothing. Not run on hardware.
  - `maze/maze_viewer.py` shows the `#TRACE_BEGIN … #TRACE_END` block in its log pane and saves it to `maze/logs/trace_<time>.txt` (`save_trace`). Checked by feeding a sim error dump through `SerialWorker._io` with a fake port: the trace was saved and the map that follows was still parsed.
- **`ST_STRAIGHT_BRAKE` vibration fix (2026-12-01).** User report: "the robot stands still but shakes, no error". The log showed `st=0x3001 prev=0x2102 flt=0x04`: a lift fault while in BRAKE. Three causes, all confirmed in code:
  - Brake-now (`straight_brake`, the front-wall stop) kept the heading PD running with no deadband. `Ks·sign(ref)` is discontinuous, so a 0.1° error, i.e. ±1.3 mm/s of reference, already drove ±`Ks` (384/292; 600 for the left wheel in reverse). The wheels jerked, the error flipped sign, and the speeds never stayed under `MOTION_STOP_MMS` for `MOTION_SETTLE_MS`. **Fix:** below `STRAIGHT_BRAKE_HOLD_MMS` 50 the heading hold stops and the reference is exactly 0, so `Wheel_PID` brakes.
  - Brake to target recomputed `arrived` = |remaining| < 2 mm (3 counts) every tick. Drifting out of it made the √ profile command ~65 mm/s back; with the profile ramp 3750, Ka·a is ~1300 PWM. That can hunt around the target. **Fix:** inside `ST_STRAIGHT_BRAKE` (`straight_in_brake`, set in `Motion_PID_Step_2ms`), once within `MOVE_TOL_MM` it only corrects again beyond `MOVE_RETRY_MM` 10 (`straight_hit`).
  - `ST_STRAIGHT_BRAKE` had no time limit, because `HSM_Transition` clears `leaf_timeout_ticks`. **Fix:** every entry into BRAKE sets `HSM_BRAKE_TIMEOUT_TICKS` (2.5 s). The tier-2 straight-group check then raises `FAULT_MOTION_TIMEOUT`, which leads to ERROR with the flag trace.
  - hsmsim could not reproduce the shaking, even with static friction 0.5×Ks (`STICK`) and ±3 °/s gyro noise (`GNOISE`): BRAKE settled in ~0.15 s before and after the fix. The fix rests on code analysis. The 13-maze sweep and the checklist scenarios are unchanged.
- **Chained curve handshake.** While cruising, the solver sets `chain_status` = `CHAIN_PENDING` and sends `CMD_REQ_CURVE`. The arbiter answers:
  - `CHAIN_ACCEPTED`: goes to `ST_CURVE_ENTRY`;
  - `CHAIN_REFUSED`: too late, too fast, or `FEAT_SMOOTH_CURVE` off. The straight retargets to the corner centre and the next decision pivots.

  A new leg is still detected through `Motion_CurveExits()`.
- **Module changes:**
  - `mode_manager.c` keeps only `MM_*` services. `MM_Save_Map` is gated by `FEAT_FLASH_AUTOSAVE`, `MM_Print` by `FEAT_UART_TELEMETRY`, the buzzer by `FEAT_BUZZER`. `Check_Robot_Picked_Up` is gone: its encoder branch is now `MM_EncSlip_ISR` → `FAULT_ENC_SLIP` → pause, and its IR branch was dropped.
  - `solving_maze.c`: `MazeAct act` remembers the pending action, and `maze_report` (`MAZE_STATE_*`) is kept only for the map dump and viewer. `Maze_Step/Pause/Resume/CheckpointDone` became `Maze_OnEnterDecide`, `Maze_SenseWalls_OnStraight`, `Maze_OnPauseRecordPose`, `Maze_OnResume` and `Maze_ResetRun`.
  - `mpu6500.c`: `Lift_Lock` no longer calls `Motion_OnLifted`, and set-down no longer calls `Motion_OnPlaced`; the HSM reacts through `FAULT_LIFTED`. The lift lock and collision arming are gated by `lift_detect_enable`/`collision_detect_enable`. New: `Gyro_Zero_ISR_Begin/Step`, and `MPU6500_OffsetsTrusted()`, which drives `FAULT_IMU_UNCALIB`.
- **Test build (`APP_MAZE` 0)** keeps the old structure:
  - `motion_mode` is owned by the blocking API.
  - `Motor_Speed_Control` has a lift safety net: on the rising edge of `robot_lifted` it calls `Motion_OnLifted`, on the falling edge `Motion_OnPlaced`.
  - **The blocking API (`Move_Straight`, `Turn_Angle`, `Wall_Align`, `Back_Align`, `Motion_Wait`, the St and motor_char tests) is declared in both builds but only works in the test build.** In the HSM build the arbiter rewrites `motion_mode` every tick, so such a call just times out.
- **Deliberate deviations from the spec:**
  - The ALIGN group timeout is 6 s, not 4: a valid back-align takes 3.1–4.4 s.
  - Extras: `FEAT_WALL_AVOID` (bit 12), `FAULT_MOTION_ABORT` (bit 7), the goal fields `slow_dist_mm`/`exit_dist_mm`, and the `MRES_*` and `ERR_*` codes.
  - `turn_dir` uses the spec's −1 = left; `pid.c` keeps +1 = left internally.
  - Hard faults go to ERROR only from PREP and RUN. BOOT goes to ERROR from `ST_BOOT_FLASH_LOAD`; in STANDBY `MM_Mode_Validate` rejects the selection.
  - With `FEAT_AUTO_RESUME` off, resume waits for a left-IR press in `ST_PAUSE_WAIT_FLAT`.
  - With `FEAT_SMOOTH_CURVE` off while cruising, the robot stops at the corner and then pivots.
  - The `ST_ALIGN_BACK_PUSH` leaf also covers the PID reverse approach to the wall.
  - The left-IR press threshold stays at `UI_IR_PRESS_RAW` 2000 / release 1500, not the spec's 3000.
  - motor_char exists only in the test build.
- **Verification** (not run on hardware):
  - Both builds have 0 warnings. Full build: text 135,356 / data 1,044 / bss 51,144 B. Test build: text 106,716 / bss 88,864 B.
  - Host sim `scratchpad/hsmsim` (`run.sh`): the real `robot_hsm.c`, `pid.c`, `solving_maze.c` and `mode_manager.c`, mocked HAL/IMU/Flash/ADC, ray-cast IR on mazefiles, the wheel model with ROT 0.3 / YAWF 650. The sim gyro is the true body rotation; `WHEELGYRO=1` restores the old wheel-difference gyro.
  - `oldsim` (`run_old.sh`) runs the pre-refactor sources (`scratchpad/backup_pre_hsm`) in the same world. On 13 mazes (MODE 3 explore, then MODE 2 fast run + return), both give identical cell counts, run cells, U-turns and wall contacts (only during the back push), with run times within 1 %. One maze, `alljapan-033-2012-exp-pre`, ends in a U-turn wall contact and timeout at (6,12) in **both**: the known in-place U-turn sweep margin.
  - Checklist scenarios (`hsmsim.exe <maze> <modes> <test> <t_max>`):
    - `motor_off`: 0 ticks with a nonzero motor CCR; the robot stays put; the straight times out and goes to ERROR.
    - `curve_off`: 0 curves, 268 pivots, full run OK (504 s instead of 302 s).
    - `crash_off`: with a crash injected, `FAULT_CRASHED` stays 0 and there is no pause.
    - `crash_on`: `ST_PAUSE_SAVE` in the same tick; resumes 3 s after being put back; the run completes.
    - `backpush`: a crash injected 200 ms into `ST_ALIGN_BACK_PUSH` is masked; a lift then gives `ST_PAUSE_SAVE` within 2 ms.
    - `lift`: a lift while cruising pauses; it resumes exactly 3.0 s after set-down; the run completes.
  - The curve wall contacts seen in an earlier sim run were a sim artefact, not a firmware fault. The gyro was the end-of-period wheel-speed difference, so it read rotation whenever a wheel crept above stiction or the body was blocked.

**Control-loop data flow (test build; in the full build the same steps run inside `Robot_ISR_2ms_Update`, see "HSM"):**
1. Every 2 ms, TIM9 fires `HAL_TIM_PeriodElapsedCallback` in `main.c`.
2. It calls `Motor_Speed_Tick()` (`pid.c`). That function reads `TIM3->CNT` and `TIM2->CNT` and computes wrap-safe deltas (`(int16_t)(uint16_t curr - prev)`).
3. It then calls `Motor_Speed_Control(delta_left, delta_right)`, the velocity loop:
   - It converts the deltas to mm/s and low-pass filters them (`speed_*_mms`).
   - It integrates the **unfiltered** speed × dt into `dist_left_mm`/`dist_right_mm`, which equals counts × `MM_PER_COUNT_L`/`_R` with no filter lag. It also dead-reckons `odo_x_mm`/`odo_y_mm` from the centre distance and `Robot_Heading()`.
   - It calls `IR_Tick()` (`adc.c`), which filters the four IR channels for the wall logic.
   - It calls `Motion_Update()`, the outer loop. When a motion is active, this writes `target_speed_*` (see "Outer motion loop" below).
   - It ramps `ref_speed_*` toward `target_speed_*`. Since 2026-11-30 the ramp is split: the common part (centre, (L + R)/2) moves at no more than `MAX_ACCEL_MMS2`, and while speeding up also no more than `Ramp_AccelLimit` allows (the smaller of the two wheels); the differential part (steering, (R − L)/2) has its own `MAX_ACCEL_MMS2` ramp. When both parts reach their targets the refs are set to the targets exactly, so a target of 0 is exactly 0 and `Wheel_PID` brakes. See "Straight test at high speed" below.
   - It runs one `PID_TypeDef` per wheel against `ref_speed_*` (mm/s). The output is the feedforward term `Ks·sign(ref) + Kf·ref + Ka·dref/dt` plus the PID terms; for ref < 0 the `Ks` is `Ks_rev` when that is > 0 (since 2026-12-01, for the left wheel's reverse friction). `dref/dt` is taken from the ramp, and `prev_setpoint` is reset to 0 in `PID_Reset`. The integrator only accumulates while the output isn't saturated in the direction the error pushes (conditional anti-windup).
   - It writes the outputs through `Motor_SetPWM(left, right)`, which takes a signed duty of ±`PWM_MAX`.
4. Next the callback calls `MPU6500_Tick()` (`mpu6500.c`). Once `imu_ready` is set, that starts `HAL_I2C_Mem_Read_DMA`, which reads 14 bytes from register 0x3B into the static `imu_rx_buffer`. The data comes back through DMA1_Stream0 IRQ → `HAL_DMA_IRQHandler` → `I2C_DMAXferCplt`.
5. When the read finishes, `HAL_I2C_MemRxCpltCallback` calls `MPU6500_Process_Data(dt)`, where `dt = imu_ticks × CONTROL_DT` (see the IMU gotchas). That function does three things:
   - It updates pitch and roll with a complementary filter whose time constant is `ANGLE_COMP_TAU_S` = 0.5 s; α is computed from the real `dt`.
   - It detects standstill (`imu_still`). Three conditions must hold continuously:
     - both filtered wheel speeds below `STILL_SPEED_MMS`;
     - Gz is **steady**: `gz_dev`, an EMA of |Gz − 0.1 s mean| with τ 0.25 s, is below `STILL_DEV_DPS` = 0.2 °/s;
     - |Gz| < `STILL_GZ_DPS` (1 °/s) for `STILL_HOLD_S` (0.25 s), or 1–5 °/s (`STILL_GZ_MAX_DPS`) for `STILL_HOLD_LONG_S` (2 s).

     The long tier lets a big offset error self-correct; a boot calibration once came out 2.68 °/s off. The steadiness check is essential. When the robot is rotated by hand with the motors braking, the wheels skid instead of rolling, so the encoders read "still". Without the check, the slow tail of each hand rotation counted as standstill: yaw froze and bias tracking absorbed the rotation. Hardware showed −5 to +2° after rotating back by hand, and simulation showed 22° after 6 asymmetric hand turns, versus 0.4° with the check. Bias tracking τ is `GYRO_BIAS_TAU_S` = 2 s.
   - It updates yaw by integrating the gyro alone. While still, yaw is frozen and `gyro_z_offset` low-pass tracks the raw Gz (`GYRO_BIAS_TAU_S` = 2 s). While moving, every sample is integrated with **no deadband**.

   The outer motion loop runs in the TIM9 path (step 3), not in this callback, so it keeps running even if I2C reads fail. It uses yaw from the previous sample, which is at most about 2.6 ms old.

Application code sets speeds through two functions:
- `Motor_SetSpeed(left_mms, right_mms)` clamps the targets to ±`MAX_SPEED_MMS` and turns the loop on. The wheels speed up or slow down gradually to the new value, and `(0, 0)` brings them to a smooth stop.
- `Motor_Stop()` turns the PID off and brakes both motors immediately.

Both cancel any active motion: they set `motion_mode` to IDLE **before** touching the targets, so the ISR can't overwrite them afterwards. Don't write `target_speed_*` or `motor_pid_enable` directly; only `Motion_Update` inside `pid.c` does.

**Outer motion loop.** `Move_Straight(mm, speed_mms)`, `Turn_Angle(deg)` (positive is left), `Turn_Left` and `Turn_Right` block the main thread until the robot has arrived and stood still for `MOTION_SETTLE_MS`. `speed_mms` is the straight's maximum speed; `MOVE_SPEED_MMS` (250) is just the default used by `Rectangle_Test` and the examples. Since 2026-10-18 (user request "no speed limit in Move_Straight") a straight is **not clamped to `MAX_SPEED_MMS`**; see "Unlimited straight speed" below. They return 0 on any of these:
- abort: heading error above `MOTION_ABORT_DEG`, which usually means a wrong `YAW_SIGN` or a collision. Since 2026-10-25 this applies to turns and curves only, not straights;
- timeout after `MOTION_TIMEOUT_MS` plus twice the segment's time at maximum speed, so long distances aren't cut off;
- motors locked or IMU not ready.

A forward `Move_Straight` stopped by a front wall returns **2** once `Wall_Align` succeeds, or 0 with "dung truoc tuong nhung khong can vuong goc duoc" (see "Walls"). Callers that test `if (!ok)` keep working.

How it works:
- The heading target is **absolute**: it starts at `Motion_Begin()` and each `Turn_Angle` adds to it. A turn that ends 0.5° off is corrected by the next straight's heading hold, so errors don't accumulate around a path.
- **Straight:** v = min(`speed_mms`, √(2·`MOVE_DECEL_MMS2`·remaining)). Heading hold is a **PD** (no I, at the user's request) that applies ±ω·`TRACK_WIDTH_MM`/2 to the two wheels, where ω = `HEADING_KP`·err − `HEADING_KD`·rate_f, clamped to `HEADING_MAX_DPS`.
  - rate_f is `yaw_scale`·`yaw_rate_dps` low-pass filtered with `HEADING_D_TAU_S` (20 ms). The filter runs every tick, even when idle, so it is valid at the start of a segment. There is no numeric differentiation.
  - Gains are **20 / 0.5** (2026-10-10). They were chosen with the full-robot sim on the real code, with the motor fitted to the post-fix `PID_Test`:
    - A 5° yaw kick mid-run peaks at 3.1° instead of 4.3° (P 10), and is back within ±0.5° in 150 ms instead of 240 ms, with no overshoot.
    - A left wheel 1% larger gives 1.7 mm/m lateral drift instead of 3.3.
    - RMS PWM change per tick is 51 instead of 49, and 66 with 6 °/s gyro vibration.
    - 30/0.8 and 30/1.2 gain little more and add PWM jitter.
  - History: P-only 10 (2026-10-09), and before that 6/8/0.1, 10/15/0.2 and 12/6/0.4. D was dropped then because the robot jerked on hardware: about 6 °/s of gyro Z vibration, from the left-wheel tight spot that is now fixed, went unfiltered into the wheel targets every 2 ms. The velocity PID's `Ka`·dref/dt then amplified it into PWM spikes (simulated Kd 0.4 → 324, Kd 0 → 18). Keep D on the filtered rate.
  - **The PD only holds what the gyro reports.** Steady error from unequal wheels is (disturbance rate)/KP, about 0.1° for 1% mismatch, so a visible multi-degree drift while the gyro reads straight is a gyro problem, not a gain problem. The user reported about 5° left drift per 1 m in their `while(1)` loop (straight 1 m, `Turn_Angle(180)`, straight 1 m). The sim of that loop with gyro sensitivity 1.4% high gives 2.4° on the return leg and 5° after each full 360° of turning, accumulating, while P/D gains change nothing. Fix with `YAW_SCALE` (now 1.0016 from `Gyro_Wall_Test`, 2026-11-30). Check with `Straight_Test` after a fresh `Motion_Begin`: if that single leg is straight, the drift comes from the turns.
- **Hold heading:** `Move_Straight(any, 0)` **or `Move_Straight(0, any)`** starts `MOTION_HOLD` and returns at once (non-blocking). The ISR holds `heading_target` until another motion command (`Move_Straight`/`Turn_Angle`/`Motor_SetSpeed`/`Motor_Stop`).
  - If HOLD is already running, the call does nothing, so it is safe to call it every iteration of `while(1)`. The user's test loop does exactly that with `Move_Straight(0.0f, 250.0f)`.
  - Distance 0 used to mean "arrived": the robot just braked and did not hold heading. The user reported this as a regression (2026-10-10).
  - HOLD also runs the front-wall logic (back-off, squaring, MPU reset); see "Walls".
  - Hand-rotated, the robot turns back the shortest way: the error is wrapped to ±180° by moving `heading_target` in 360° steps, so later absolute targets stay consistent.
  - There is no abort in this mode.
  - Stiction (about 470 PWM from rest) would make tiny PD corrections hunt. So it starts correcting only above `HOLD_START_DEG` (2°), turns at least `HOLD_MIN_DPS` (40 °/s) while heading back, caps at `HOLD_MAX_DPS` (180), and brakes inside `HOLD_TOL_DEG` (0.7°).
  - Sim with hand turns of 3–270°: back within 2° in 0.02–1 s, final error < 0.25°, no reversals afterwards, and 0 drift standing for 5 s. `imu_still` then engages, so bias tracking keeps running.
- **Turn in place:** the same √ profile in degrees, using `TURN_SPEED_DPS` and `TURN_DECEL_DPS2`.
- Once within `MOVE_TOL_MM` or `TURN_TOL_DEG`, the targets are exactly 0, so `Wheel_PID` brakes.
- `Robot_Heading()` = `yaw_scale · yaw_angle`, and is not wrapped. `yaw_scale` is a runtime variable initialized from `YAW_SCALE`. Yaw direction is fixed at the source: `YAW_SIGN` in `mpu6500.h` is −1 on this robot, which was checked on hardware because the gyro Z was reversed. `yaw_angle` itself increases on a left (CCW) turn, so prints and tests agree with the motion code. `YAW_SCALE` calibrates gyro sensitivity (±3% tolerance per the datasheet): new = old × (true total rotation / commanded).
- `TRACK_WIDTH_MM` is 76.0 mm. It is the distance between the wheel centres, from the user's 2026-10-10 measurement: inner wheel faces 72 mm apart and outer faces 80 mm, so each tire is 4 mm wide. It only scales turn speed and correction gain; the final angles come from the gyro.
- Robot geometry (2026-10-10): length 100 mm, axle midpoint 30 mm from one end (the user didn't say which). The farthest point is about 70 mm from the axle, so an in-place turn sweeps a radius of about 81 mm if the body is 80 mm wide at that end. That leaves about 3 mm against an 84 mm half-corridor (180 mm cell, 12 mm walls).
- Gyro position on the robot doesn't matter for yaw rate, because the robot is a rigid body. A **tilted** Z axis does matter: it reads cos(tilt) × the true rate.
  - At rest the accelerometer reads ax 0.16 / ay 0.15 g. If that is real tilt rather than offset, the tilt is about 10°, which means about 1.5% low and about 5° per 360°. That matches the user's "gyro off 5°" report.
  - To check: rotate the robot by hand while running `print_mpu6500()`. With tilt, gx/gy follow gz at about 15–18% of it; with a flat chip they stay at noise level.
  - Either way `YAW_SCALE` corrects the scale. Remounting the chip flat also removes pitch-to-yaw coupling.

**Smooth 90° curve turn** (2026-10-22, user spec "Smooth_Turn_Left_90/Right_90, three phases, kinematic model, no blocking delay"). The standalone version below is used by `Smooth_Turn_Test` and `Turn_Left/Right(90)`; the maze solver uses the chained version (`Move_Straight_ChainTurn`, see "Maze solver").
- **Structure.** `MOTION_CURVE` runs in `Motion_Update` (TIM9 ISR) through `Curve_Update`.
  - `Smooth_Turn_Begin(dir, approach_mm, exit_mm, v_turn, v_max)` is non-blocking; follow it with `Motion_Status()`.
  - `Smooth_Turn_Left_90()` / `Smooth_Turn_Right_90()` go from a cell centre through the next cell and stop at the centre of the cell after the turn.
  - `Smooth_Turn_Test(dir, cells, v_max, print_log)` is blocking. It reports over UART and can dump a 4 ms CSV log (`cv_log`, 600 × 18 B).
  - Defines are the `CURVE_*` block in `pid.h`.
- **The path is parametrised by encoder distance s, not time.** Curvature is κ(s) = (π/L)·sin²(πs/L), totalling exactly 90°. Curvature and its rate are both continuous, so wheel acceleration has no steps (a trapezoid/clothoid profile would have them).
  - Reference heading θ(s) = h0 ± (π/2·u − sin(2πu)/4). It is continuous through all three phases, so there is no ω jump arc→straight, and it ends exactly at h0 ± 90 (absolute; yaw is never reset).
  - ω = κ(s)·v_ref (the ramped centre ref) + PD on (θ_ref + lateral correction − gyro heading); D is taken against the equally filtered ω_ff.
  - Wheels: v ∓ ω·b/2 into the existing velocity PID and ramp; PWM is never set directly.
- **Lateral correction.**
  - Approach: the usual wall centring.
  - Arc and early exit: odometry (encoder ds × gyro heading) versus the reference path integrated over the same s, with `CURVE_LAT_KP_DEG_PER_MM` 0.5, ±5°.
  - After `CURVE_EXIT_BLEND_MM`: wall centring again, if side walls are present.
- **Encoder versus gyro.** The heading-difference cross-check over the arc is reported, and flags slip, a wrong `YAW_SCALE` or a wrong `TRACK_WIDTH_MM`. In the sim a ±2% gyro gain gave ∓1.8°.
- **Phase A (approach).**
  - The speed follows √(v_entry² + 2·`MOVE_DECEL_MMS2`·remaining), so it reaches the arc start at exactly the arc-entry speed (see "Speed along the arc" below).
  - The arc start is D before the corner-cell centre, computed by `Curve_D` from the profile, not taken from the cell edge.
  - At `CURVE_SENSE_BEFORE_MM` (90, uncalibrated) the turn-side eye must read open (< 170). Otherwise there is no turn: the robot stops at the corner centre, or at the front-wall target, with `MOTION_CURVE_BLOCKED` ("HUY CUA").
  - Optional longitudinal correction from the turn-side wall edge, `CURVE_EDGE_POS_MM` (0 = off until calibrated). The test prints the measured value. Diagonal eyes see the edge only about 2 mm past the centre of the cell before the corner, so use `cells = 2`.
- **Phase C (exit).** v stays at the arc-end speed until the heading error is < 2° and the lateral error < 3 mm. The cap then rises at `CURVE_EXIT_ACCEL_MMS2` (1000; it jumped straight to the 2000 ramp before). There is a front-wall slow-down/stop as in straights (`MOTION_WALL`, no alignment). Done = distance reached + standstill (the normal settle).
- **Geometry** (`scratchpad/curve/geom.py`): body 100 × 80 mm, axle 30 mm from the tail, worst-case corner (all closed except entry/exit, inner post).
  - L 140 gives D 81.8, R_min 44.6, inner wheel +0.15·v, min clearance 21.3 mm (outer front corner).
  - Below L ≈ 130 the inner wheel must reverse. Above 150, D exceeds the 90 mm sense point.
- **Speed along the arc** (2026-10-24, user request "push explore to 500, fast run 500, brake less into curves"). It is no longer constant.
  - `Curve_Params()` (called once from `Motor_Init`) builds `cv_vprof`, a 71-point table (2 mm spacing, 0.25 mm sub-steps). At each point it holds the highest centre speed that keeps:
    - the outer wheel ≤ `CURVE_WHEEL_MAX_MMS` (450);
    - lateral accel ≤ `CURVE_A_LAT_MAX_MMS2` (3000);
    - each wheel's accel, a(1 ± κh) ± v²κ'h (speed change plus curvature change, h = b/2), within ±`CURVE_A_WHEEL_MAX_MMS2` (1500);
    - centre accel ≤ `MOVE_DECEL_MMS2` when braking and ≤ `CURVE_EXIT_ACCEL_MMS2` when speeding up.

    It is a backward pass (can still brake in time) followed by a forward pass (can still speed up in time).
  - Result: 334.6 mm/s at both arc ends, 280 at ¼ and ¾ of the arc (wheel-accel limit at peak dκ/ds), 242.9 at the middle (outer wheel, 1.85·v). The physical limits are the same as before; only the shape changed. Before, the whole arc ran at the middle speed, so the robot had to brake to 243 before every curve.
  - `Smooth_Turn_Speed()` returns the **entry** speed. `cv_vt_auto` is the table minimum (the middle). A `v_turn` below it scales the whole table (`cv_prof_k`), and the approach/exit cap `v_max` clips it; the standalone default `CURVE_V_MAX_MMS` 300 gives 300 → 243 → 300.
  - In the ISR, `Curve_ArcSpeed(u)` interpolates the table. The approach brakes to `cv_v_entry`, phase C starts from `cv_v_exit`, and `Curve_ChainExit` holds `cv_v_exit` until the solver sets the next slow point.
  - Trade-off if more margin is wanted: `CURVE_A_WHEEL_MAX_MMS2` 1300 gives entry 313 and 1200 gives 302. Raising `CURVE_WHEEL_MAX_MMS` raises only the middle speed: 500 gives 270 there, but the outer wheel then sits about 50 mm/s below the ~550 mm/s motor limit.
- **Sim** (`scratchpad/wall_sim2`, `MODE=CURVE`, corner walls ray-cast, 45° side eyes calibrated to 240/280):
  - left/right turns, v_max 300/400, a 4% weak wheel and side-looking eyes all ended within 1.6 mm and ±0.15° of the target cell centre, with ≥ 23 mm clearance and max heading error ≤ 0.65°;
  - gyro gain ±2% gives ±2.1° (calibration); a start offset of 10 mm / 3° or wheel diameter ±2% still leaves ≥ 19 mm clearance;
  - BLOCK gives "HUY CUA" at the corner; an exit wall gives a stop at IR 1700;
  - edge correction with a 2-cell approach and start errors of −20…+10 mm ends within 0.6 mm (without it, the error carries through and clearance drops to 13 mm);
  - wheel acceleration (10 ms average): arc 1204, exit 1249 mm/s² (straight-line baseline 92);
  - the 15 old wall scenarios are unchanged.

  **Not tested on hardware; the traction limit (`CURVE_A_LAT_MAX_MMS2`) and the sense/edge positions need measuring.**

**Speed profiles, front-wall alignment off (2026-12-01, user: "turn off front-wall alignment; explore at 0.8 m/s, run to the goal at 2 m/s; compute the curve for each speed; set up a mechanism that keeps the robot fast in the maze").** It supersedes the maze speeds and `MAZE_ALIGN_ON_FRONT_WALL` notes elsewhere in this file.
- **Front-wall alignment is off:** `MAZE_ALIGN_ON_FRONT_WALL` 0, and `FEAT_FRONT_WALL_ALIGN` is removed from `FEAT_DEFAULT`. The back push after dead-end U-turns (`MAZE_BACK_ALIGN_ON_UTURN` 1) stays.
- **Speeds:** `MAZE_SEARCH_SPEED_MMS` 800, `MAZE_RUN_SPEED_MMS` 2000, `MAZE_RETURN_SPEED_MMS` = search (800; was 400).
  - **Later the same day the user lowered exploration to 0.4 m/s** (`MAZE_SEARCH_SPEED_MMS` 400; return follows it, so it is 400 too). That is below the SEARCH arc entry speed (480), so exploration now runs at a steady 400 on known and unknown cells and curves are clipped to 400; the SEARCH profile is unchanged. hsmsim, 13 mazes (MODE 3 + MODE 2): 13/13 complete, 0 errors, 0 contacts other than the back push, same cell counts; explore 46–307 s (+12–21 % against 0.8 m/s), total 74–374 s. Not run on hardware.
  - **Then the SEARCH curve limits were lowered to match** (user: "giảm tốc độ khi cua dò map phù hợp với tốc độ hiện tại"). `MP_SEARCH_WHEEL_MAX_MMS` 1400 → 450, `MP_SEARCH_A_LAT_MMS2` 4000 → 3000, `MP_SEARCH_A_WHEEL_MMS2` 3000 → 1500, `MP_SEARCH_EXIT_ACCEL_MMS2` 3000 → 1000: the BASE arc limits that ran on hardware in `Curve_Test`. Decel/ramp stay 3000/3750.
    - The arc is now entry 339 / middle 243 mm/s, 505 ms, max lateral accel 1324 mm/s², model PWM ~1080. Before, the 0.8 m/s table (480/396) was clipped to 400 for the whole arc, about 3500 mm/s² at the middle.
    - In exploration, cells with an unknown front edge are now driven at 339; known straights still reach 400.
    - hsmsim (with the periodic back-align), 13 mazes: 13/13, 0 errors, 0 contacts other than back pushes, same cell counts. Explore +5–8 % (maze 50: 448 → 476 s). Lateral RMS on straights 1.43 → 1.38 mm. Not run on hardware.
- **Profiles** (`pid.h`):
  - `MotionProfile` holds decel, ramp, curve outer-wheel cap, lateral accel, wheel accel and exit accel. `mprof[]` in `pid.c` holds three of them: `MPROF_BASE` (the old constants; the test build and `Curve_Test` stay on it), `MPROF_SEARCH` and `MPROF_RUN`.
  - `Motion_SetProfile(p)` may only be called at rest. `Maze_OnEnterDecide` sets RUN in `MAZE_PHASE_SPEED_RUN` and SEARCH otherwise.
  - Each profile gets its own arc speed table (`cv_vprof_tab[3][71]`, `cv_vt_tab`; `cv_vprof` / `cv_vt_auto` are macros for the active one). All three are built in `Curve_Params`. `Smooth_Turn_Speed()` returns the active profile's entry speed; `Smooth_Turn_SpeedOf/MidSpeedOf(p)` return any profile's.
  - The motion runtime now uses `MP->decel_mms2` where it used `MOVE_DECEL_MMS2`: the straight √ profile and slow point, curve approach/exit, and chain acceptance in `Motion_ChainCurve`/`Move_Straight_ChainTurn`. It uses `MP->exit_accel_mms2` for curve phase C, and `MP->a_lat_mms2` for the `Wall_Avoid` rate cap.
  - `Ramp_Limit()`: in `MOTION_STRAIGHT`/`MOTION_CURVE`, the reference ramp (common and differential parts, and the `Ramp_AccelLimit` clamp) uses `MP->ramp_mms2`; every other mode keeps `MAX_ACCEL_MMS2`.
  - The `MP_*` defines are `#ifndef`-wrapped so the sim can override them.

  | Profile | Decel / ramp | Lat accel / wheel accel | Arc entry / middle | Arc time | Peak PWM (model) | Brake from cruise |
  |---|---|---|---|---|---|---|
  | BASE | 1000 / 2000 | 3000 / 1500 | 335 / 243 mm/s | 505 ms | 1084 | 2000 → 335: 1940 mm |
  | SEARCH | 3000 / 3750 | 4000 / 3000 | 480 / 396 | 340 ms | 1632 | 800 → 480: 68 mm |
  | RUN | 3500 / 4375 | 4500 / 3500 | 518 / 428 | 315 ms | 1816 | 2000 → 518: 533 mm |

  - Computed with `scratchpad/curve2/prof.py`, a copy of `Curve_Profile` plus the floor motor model and the `ROT_*` feedforward. The L 140 sin² arc is unchanged: exploration decides at the 91.5 mm sense point.
  - Search can still stop at the corner centre from the sense point up to √(2·3000·91.5) = 741 mm/s.
  - RUN 4000/4000 would need PWM ~2000, too close to `PWM_MAX` − headroom.
  - **Grip and braking limits are not measured** (`Curve_Test` part A never ran on hardware). Run `Curve_Test`/`Straight_Test` at these levels first.
- **Mechanisms added for speed and robustness:**
  - **Two-stage stop** (`Stop_Profile`, `MP_STOP_TAIL_MMS` 200): brake at the profile decel down to 200 mm/s, then the last ~20 mm at `MOVE_DECEL_MMS2`. Used for straight end points and curve phase C. A single-stage 3000 stop overshot the cell centre by ~9 mm in the sim, and the following in-place U-turn (sweep 80.6 mm against walls 84 mm away) hit the wall. Cost ~0.1 s per stop.
  - **Stop short of a known front wall** (`MAZE_STOP_SHORT_MM` 10, `Straight_Send`). The rear is always open. The cell rounding is unchanged; after a U-turn the back push recentres the robot.
  - **U-turn toward the wider side** (`MAZE_UTURN_PICK_SIDE` 1, `Uturn_Deg`, `HW_LeftMM/RightMM`). Turning left, the nose corners sweep only the front and left walls; turning right, only the front and right. The robot turns toward the side whose edge-to-wall distance is larger, so a lateral offset adds clearance instead of removing it. Used for dead ends and the `Maze_StartReturn` U-turn.
  - **Gyro frame correction from side walls** (`Wall_FrameUpdate` in `MOTION_STRAIGHT`, `WALL_FRAME_*`, runtime `wall_frame_enable` = `MOTION_HSM`, telemetry `wall_frame_fixes`/`wall_frame_last_deg`).
    - Along a continuous side wall (edge ≤ 70 mm), it regresses (believed lateral motion y_b = ∫ sin(gyro − grid heading) ds ± measured edge distance) against distance over 150 mm. The slope is sin(frame error), and steering cancels out because both terms contain it.
    - If the residual RMS is ≤ 2 mm and the error ≤ 4°, it subtracts 0.5 × error from `yaw_angle`. Left and right walls are fitted separately. The fit resets on a heading-target change, a jump in s, low speed, |β| > 10° or a close front wall.
  - **Back-push snap deadband** (`BACK_SNAP_MIN_DEG` 1.5, `Motion_AlignBackSnap` only, so the test-build `Back_Align` still always snaps): the heading is re-set only if the gyro disagrees with the push by ≥ 1.5°.
  - **Lift-detection gate** (`mpu6500.c`, `LIFT_GATE_ACCEL_MMS2` 1500, `LIFT_GATE_HOLD_S` 0.6).
    - While the PID runs and the robot's own commanded acceleration exceeds 0.15 g, the tilt and vz conditions are ignored until 0.6 s after it ends. The commanded acceleration is the ramped centre reference's derivative, or v·ω from the references.
    - Braking at 0.31–0.36 g would otherwise tilt the filtered accel vector to ~20° and leak into vz through the ~10° skew of `lift_ref`.
    - The tilt-rate condition and `FAULT_ENC_SLIP` still catch a pickup. **Not simulated:** `hsmsim` mocks the IMU.
- **Sim (`scratchpad/hsmsim`):**
  - Tooling:
    - The sim encoder now uses `ENCODER_CPR`.
    - `run2.sh` takes `SIMFLAGS`/`SRCDIR`/`OUTEXE`/`PATCH`. `sweep13.sh` runs the 13 mazes ("32": MODE 3 explore, then MODE 2 run + return). `summ.sh` summarises.
    - The sim prints `XONG LUOT n` when a run finishes.
  - **The user's front thresholds (`MAZE_FRONT_FAR_IR` 500 / NEAR 600) cannot be simulated.** The sim's front FR is the old-LED law, so it never sees a wall 114 mm away and fails at the first dead end. All runs below override them to the old 120/400.
  - Experiments (MODE 3 + MODE 2 on 13 mazes):

    | Config | Result |
    |---|---|
    | Baseline (old speeds, front align on, today's PID/CPR) | 12/13 complete (maze 50 errors) |
    | New speeds + front align **on** | 13/13 |
    | Old speeds + front align **off** | 7/13 fail |
    | New speeds, align off, before the frame fixes | 9–10/13 fail (zigzag drift, U-turn contacts) |
    | Align off, `YAW_SCALE` 1.0, no back snap | 13/13 |
    | Align off, snap deadband, real `YAW_SCALE` 1.0016 (the sim gyro is exact, so 0.16 % scale error) | 7/13 fail |
    | **Final (all of the above + wall frame correction)** | **13/13, 0 errors** |

  - Cause of the failures: with align off, a gyro frame error of ~1° or more makes chained zigzag curves (16 mm of straight between arcs) drift sideways until an arc hits a wall. The 0.16 % scale error and the sim's push residual of ~1° were the error sources. At 480 mm/s the arc-exit heading error RMS was 2.1° against 0.5° at 335; lateral RMS was 4.9 against 4.2 mm.
  - Final against baseline:
    - Fast run to goal, sum over 13 mazes: 337 → 235 s (−30 %). Return: 486 → 329 s (−32 %). Explore is ~25 % faster (e.g. 007: 145 → 106 s, apec2011: 330 → 237 s).
    - Peak speed: 814 mm/s exploring, 1272–1638 mm/s in the fast run. 2000 needs ≥ ~7 straight cells: accelerating 518 → 2000 takes ~750 mm and braking back ~530 mm.
    - The HSM checklist scenarios (motor_off, curve_off, crash_off/on, backpush, lift) behave as before.
  - The remaining "straight" contacts are the tail leaving the wall at `ST_ALIGN_BACK_FWD`.
- Builds: full build text 138,900 / data 1,052 / bss 51,800 B; the test build compiles. Both have 0 warnings.
- **Not run on hardware:** grip and braking limits, the lift gate, `WALL_FRAME_*` (depends on the side mm table), the new front thresholds, and the 2 m/s straights.

**LED centre calibration (2026-12-01, user: "at MODE 3 start, save the initial LED values as the centre reference that keeps the robot in the middle; store it for long-term use by MODE 1 and MODE 2; it only changes when MODE 3 is chosen").**
- **Capture** (`robot_hsm.c`): during `ST_PREP_ZERO_GYRO` with `run_mode` = 3, the ISR sums `IR_L_MM()`/`IR_R_MM()` and the raw `adc_value[1..2]`. That is 0.5 s with the robot still at the centre of the start cell, which has walls on both sides.
- **Validation** (`mode_manager.c`): on entry to `ST_RUN_DECIDE`, before `MM_Mode_Start(3)` saves the empty map, the main thread calls `MM_LedCal_FromStart`. The capture is accepted only if:
  - there are ≥ `LEDCAL_MIN_SAMPLES` 100 samples;
  - each side lies in `LEDCAL_MIN_MM`..`LEDCAL_MAX_MM` (15..75);
  - |dL + dR − 2·44| ≤ `LEDCAL_SUM_TOL_MM` 30.

  If accepted, `Wall_CenterRef_Set` applies it. If not, the previous reference stays and a reason is printed.
- **Use** (`pid.c`): `Wall_CenterOffset` compares dL/dR with `wall_ctr_l_mm`/`wall_ctr_r_mm` (default `SIDE_WALL_EDGE_MM` 44) instead of the fixed 44. Avoidance and frame correction are unchanged.
- **Persistence:** every `MM_Save_Map` (new map, goal, lift, error, explored) writes the active reference. `MM_Mode_Validate` for MODE 1/2 and the boot Flash check reload it (`MM_LedCal_FromRecord`). Only MODE 3 measures it again.
- **Flash record v2** (`FLASH_MAP_VERSION` 2, 288 B, 455 slots) adds `led_ctr_l/r_x10`, `led_raw_l/r` and the flag `FLASH_MAP_LEDCAL`. The layout up to `reserved` is identical to v1 (`_Static_assert`).
  - `Flash_LoadMap` falls back to the newest v1 record (`Load_V1`, 280-byte grid, no reference, `version` = 1), so the existing map still works for MODE 1/2.
  - The first save onto a sector that holds no v2 record erases the sector first (`migrate`). The 288-byte grid does not line up with old data, and a 0xFFFFFFFF word inside a v1 map could look like a blank slot. The map being saved is in the new record, so only the v1 history is lost. The sequence number restarts at 1.
  - A power cut in that erase-then-write window loses the map, as does the existing erase when the sector is full.
- **Checks:**
  - Host Flash test `scratchpad/flashtest` (real `flash_storage.c`; mock: erase = 0xFF, programming only clears bits, power cut after N words) passed all cases: empty sector; v1 read with a 0xFF map; v1 → v2 migration keeping map and reference; 1200 saves with 2 erases; power cut mid-write; power cut during migration.
  - hsmsim, right eye reading ×0.8 (`IRRK`; `LATSTAT` prints the lateral offset on straights): without the reference the mean offset was −1.7 / −3.6 mm (RMS 5.4 / 4.9); with it +0.5 / 0.0 mm (RMS 2.4 / 1.0) on mazes 50 / alljapan-007. MODE 2 reloaded the reference from Flash.
  - Right eye ×0.3: rejected, "KHONG HOP LE", the default is kept. The 13-maze sweep is identical to before.
  - The sim Flash mock now sets `version`/`magic`/`record_size` like the real `Flash_SaveMap`.
  - Not run on hardware.
- **Use on hardware:** place the robot exactly in the middle of the start cell before MODE 3. Any placement error becomes the reference.

**LED retune (2026-12-01, user: "I adjusted some LED parameters, integrate them into the project").** The user changed the LEDs/resistors on **all four eyes**. Everything under "Front IR equalization", "Side pair", the side thresholds in "Walls" / "Cell centring" and the IR numbers in the Wall_Avoid notes describe the **old** LEDs unless marked otherwise.
- **Data:**
  - Side pair: the user's table of IRL/IRR at 1.0–10.0 cm (step 0.5) from the **robot's side edge** to a parallel wall (the reference was confirmed by the user). IRR ≈ 1.5–2.2 × IRL, and IRR saturates at ~3700–3900 below ~30 mm. Cell centre (edge 44 mm): IRL 1510, IRR 2774. **The right-eye half was replaced the same day, see "Right eye re-measured" below.**
  - Front pair: a `print_LED` log (`2 led truoc`, 2061 lines). The robot was square to the wall (user confirmed) and moved back in 19 stationary steps with **no known distances**. FR/FL ≈ 0.72 at IRFR 1000–2500 and 0.75–0.78 at 520–870 (old LEDs: ~0.4). IRFL stays linear up to IRFR ~2500 (raw ~3543), enters its knee at raw ~3836, and both eyes read ~3950 at contact.
- **`adc.c`:**
  - New 17-knot `ir_fl_raw/ref` table (per-step medians) with `IR_FL_SAT` 3840, so FLq clamps at ~3130. IRFL no longer saturates in the squaring band.
  - The side table (`ir_side_l/r/mm`) doubles as the IRL→IRR table (`IR_L_ToRef`). Since the right-eye re-measurement each eye has its own mm axis, and `IR_L_ToRef` goes through mm (see below).
  - **New side IR → mm** (the planned "IR → mm conversion", side eyes only): `IR_L_MM()`/`IR_R_MM()` (filtered) and `IR_L_RawToMM`/`IR_R_RawToMM` (raw) return the edge-to-wall distance by inverse interpolation. Readings beyond the 100 mm end extrapolate as 1/d² (capped at `IR_SIDE_FAR_MM` 250); readings past the 10 mm end return `IR_SIDE_NEAR_MM` 10.
  - `print_LED` adds `dL:`/`dR:` mm.
- **Control now uses mm** (`pid.c`, `pid.h`, `solving_maze.c`):
  - `WALL_SIDE_PRESENT_MM` 80 replaces `WALL_SIDE_PRESENT_IR`. The old define was one number compared against raw IRL on the left and IRR on the right, so with IRR ≈ 2×IRL the two sides would have meant different distances. It drives centring, `Wall_Avoid`, the curve turn-side check and `MAZE_SIDE_WALL_MM` (replaces `MAZE_SIDE_WALL_IR`).
  - Centring: eL = (44 − dL)/59, eR = (dR − 44)/59 (`SIDE_WALL_EDGE_MM`). This has the same meaning as the old √ law, so `WALL_CENTER_KP` is unchanged. With the new LEDs the √ law reported only 55–70 % of the real displacement.
  - `Wall_Avoid`: c = dL/dR directly. The √ law would read a real 15 mm gap as 24 mm (left) or 35 mm (right), so the reflex would never fire. Two fixes, both found in the sim:
    - A reading at the saturated table end (c ≤ 10 mm) counts as **c = 0**. Clamped at 10 mm, the reflex gave only 75 °/s, which is less than the heading PD's `HEADING_MAX_DPS` 90, and 20–30° dives went through the wall.
    - New `AVOID_RATE_HOLD_MS` 20: the gap-rate filter is held at 0 for the first 20 ms after a wall appears. Otherwise the 80 → 44 mm step was still worth −350 mm/s after 40 ms and caused 3–5 false avoid ticks at every side-wall change.
  - `WALL_SIDE_IR`/`WALL_SIDE_DEG_PER_IR` became `WALL_SIDE_MM` 5 / `WALL_SIDE_DEG_PER_MM` 2 (max 10°).
  - `WALL_CENTER_L/R_IR` are now 1510/2774 (R 994 since the right-eye re-measurement) and are kept only for checking `print_LED`.
  - The Curve_Test report prints mm.
- **Right eye re-measured (2026-12-01, later; user: "replace the right LED IRR table, measured 1–14 cm in 0.5 cm steps").** The user re-adjusted the right LED and gave 27 IRR readings, edge-to-wall 10 → 140 mm: 1920 1640 1500 1400 1220 1130 1050 980 910 860 800 760 720 700 650 600 570 540 510 500 460 440 410 400 390 370 360.
  - `adc.c`: per-eye tables `ir_side_l`/`ir_side_l_mm` (19 points, 10–100 mm, unchanged) and `ir_side_r`/`ir_side_r_mm` (27 points, 10–140 mm), with a `_Static_assert` on each pair's length. `IR_SideMM(ir, mm, n, raw)` is generic; extrapolation (1/d², cap `IR_SIDE_FAR_MM`) starts at each table's far end.
  - `IR_L_ToRef` (Lq in `print_LED`) can no longer pair the two columns index by index, because the grids differ. It now maps IRL → mm (left table) → IRR at that mm (`IR_SideIRAt`, right table; 1/d² beyond the far end). Its only other users are `IR_L_Filt` in the pause stillness snapshot (relative check) and the Curve_Test IR averages.
  - The new right eye is much dimmer and no longer saturates in the table: 1920 at 10 mm. At the cell centre (44 mm) it reads ~994, at the 80 mm presence threshold 650.
  - The table is log-like, not 1/d². Its slope at the centre is ~14 IR/mm, against ~40 on the left, so a 10 % brightness change moves dR by ~6.7 mm at the centre (left ~3.8 mm). The MODE 3 LED centre reference absorbs a constant offset at the centre.
  - Flat spots, probably measurement noise, kept as given: 75→70 mm only +20 IR, 105→100 mm +10.
  - **Risk:** with no right wall the eye must read < 650, or it reads as a wall (`WALL_SIDE_PRESENT_MM` 80). The no-wall reading of the new LED is not measured; check `dR` in `print_LED` in an open cell.
  - Sim (`led2/irmodel.h`: right model = the new table, no-wall base `IRM_BASE_R`, default 300; `IRM_RIGHT_OLD=1` restores the old table):
    - 13 mazes (MODE 3 + MODE 2): 13/13 complete, 0 errors, 0 contacts other than the back push; identical cell counts, times within ±0.4 % of the previous run.
    - No-wall base 500 and 600: the same. Base 700 (above 650): maze 50 errors in exploration (`err=5`, false right walls) and MODE 2 is refused.
    - Right eye ×0.9 / ×1.1 / ×1.2 on mazes 50 and apec2011: all complete. Lateral RMS on straights on maze 50 at ×1.0 / ×0.9 / ×1.1 / ×1.2 is 2.55 / 2.59 / 3.04 / 3.01 mm (old table at ×1.0: 2.52). Maze 50 at ×1.1 grazes in a curve for 81 ms; the old table at ×1.1 grazed there for 19 ms, so this spot was marginal already.
  - Both builds have 0 warnings. Not run on hardware. A LED centre reference saved in Flash before this change would carry old-table mm; run MODE 3 again.
- **Left-IR button:** `UI_IR_PRESS_RAW` 3300 and `UI_IR_RELEASE_RAW` 2700 (were 2000/1500). With a left wall at the cell centre IRL is ~1510 (~2600 when 20 mm off), so the old release level would have kept the robot "hand on" in the start cell: no mode selection, and `ST_PREP_WAIT_SAFE` would hit its 20 s error.
- **Front-wall thresholds, set by the user the same day** (user: "chỉnh lại các ngưỡng"; the values are the user's, no distance table behind them):
  - `WALL_PRESENT_IR` 800 (was 600), `WALL_CENTER_FRONT_IR` 1000 (was 600), `MAZE_FRONT_FAR_IR` 500 (was 120), `MAZE_FRONT_NEAR_IR` 600 (was 400).
  - Later the same day the user also set `WALL_SLOW_IR` 1000 (was 500) and `WALL_STOP_IR` 2500 (was 2000).
- **Front thresholds from the user's distance table (2026-12-01, later).** The user measured IRFR against **nose-to-wall** distance: 15 cm 400, 10 cm 700, 8 cm 970, 6 cm 1417, 5 cm 1580, 4 cm 1950, 3 cm 3090, 2.5 cm 3620; expect 5–10 % error while driving. The table lives in `adc.c` (`ir_front_ir/mm`). `IR_F_RawToMM()`/`IR_F_MM()` convert to mm (beyond 150 mm as d^-1.38, capped at 400; below 25 mm returns 25), and `print_LED` adds `dF:`. Control still compares IR thresholds.
  - Geometry: the nose is the axle + 70 mm, and a cell's front wall face is the cell centre + 84 mm, so the nose is 14 mm from the wall at the cell centre (IR saturated).
  - Chosen with `scratchpad/curve2/front_thr.py`, a 1-D model of the two-stage stop, `Wall_SpeedLimit` and the rate-led IR stop, with IR scaled ×0.9/1.0/1.1:
    - `WALL_TARGET_IR` **3000** (~3.1 cm; was 1700 ≈ 4.7 cm) and `WALL_SLOW_IR` **450** (~13.8 cm; was 1000 ≈ 7.7 cm).
      - At a known dead end the IR stop still fires before the planned stop, because IR rises very steeply near the wall. The robot ends with the nose 29–32 mm from the wall, i.e. 13–16 mm short of the centre; with the user's 1000/1700 it was 37–45 mm.
      - An unexpected wall at 800 mm/s now leaves 17–25 mm (with 1000/1700 it crashed); at 480 mm/s, 28–32 mm. At 2000 mm/s no IR range is enough (~570 mm needed), so the fast run relies on the map.
      - The `Wall_SpeedLimit` cap at a sense point before a curve with a front wall (IR ~670) is ≥ 507 mm/s, above the 480 entry speed; a chained curve has no cap.
    - `WALL_STOP_IR` **3500** (~2.6 cm, hold/align back-off only).
    - `MAZE_FRONT_FAR_IR` **400** (wall at the sense point reads ~670, −10 % ≈ 600; the next possible wall at 285 mm reads ~165, +10 % ≈ 180; margin 1.5× / 2.2×).
    - `MAZE_FRONT_NEAR_IR` **700** (at rest within ±40 mm of the centre: a wall reads ≥ ~1500, no wall ≤ ~310).
    - `WALL_DIST_TOL_IR`/`WALL_DIST_START_IR` 120/350, about 1/3 mm at ~110 IR per mm; align only.
    - `WALL_PRESENT_IR` 800 and `WALL_CENTER_FRONT_IR` 1000 are unchanged.
  - **hsmsim now uses this table for the front eyes** (`IRM_Front`; `FRONTK` scales it for the error; `OLDFRONT=1` restores the old law), so it no longer needs the 120/400 override.
    - The contact model was also refined: only a point *newly* entering a wall blocks a move, and when only the rotation is blocked the body still translates (`OLDCONTACT=1` restores the old model). Under the old model, the heading correction at `ST_ALIGN_BACK_FWD` start pressed a tail corner into the wall and the robot froze for ~1.6 s. That was a sim artefact.
    - `STICK` (static friction ×Ks) and `GNOISE` (gyro noise) were added too.
    - Result: 13 mazes × IR ×0.9/1.0/1.1 = **39/39 runs complete, 0 errors, 0 contacts** other than the back push, with times as before (explore 38–263 s, total 63–319 s).
  - Not run on hardware.
  - To check with `print_LED`: the front mean (FLq + IRFR)/2 must stay well below 500 with no wall ahead and rise above it with the wall about 114 mm from the axle (the sense point). In the square 2026-12-01 log the farthest stationary step read IRFR ~524, distance unknown. `WALL_R_OFFSET` stays 0 because the table was fitted square.
  - Not simulated: both sims still use the old-LED physical law for front FR, so these numbers would be tested against the wrong eye. Both builds have 0 warnings.
- **`main.c`:** on 2026-12-01 the WHILE block ran `print_LED()` with `Robot_MainExecute()` commented out (logging mode). Since then the user has switched to the test build (`APP_MAZE` 0) running `Motor_Char_Sequence(CHAR_RUN_STAND)` + `Motor_Char_Poll()` (text 129,564 B). To run the maze: `APP_MAZE` 1 and `Robot_MainExecute()` in `while(1)`.
- **Sim:** both harnesses now compile the real `adc.c` and feed raw ADC values from the measured tables (`scratchpad/led2/irmodel.h`). Front FR keeps each sim's old physical law, and FL is the inverse of the new table.
  - `hsmsim`, 13 mazes (explore + fast run + return): identical cells and run cells to the old-LED run, no straight/turn/curve contacts beyond before, lateral error at arc exits RMS 2–3.8 mm. HSM checklist scenarios all pass.
  - `charsim` (`run_y.sh`, test build with centring on, ROT 0.3 / YAWF 650):
    - 20 mm + 3° start at 500 mm/s: 16.4 → 11.2 → 6.1 → 3.9 mm after 150/300/450/600 mm, then a steady 3.0 mm. With centring off it drifts to 33 mm.
    - Dives at ±20°/±30°, 500 and 1000 mm/s: no contact, minimum clearance 6.5–9.3 mm. Without the reflex the body goes through the wall.
    - Alternating open cells, centred / 15 / 25 mm off, 500 and 1000 mm/s: 0 avoid ticks.
  - Both builds have 0 warnings (test build text 108,972 / bss 89,064 B).
  - **Not run on hardware.**

**Front IR equalization** (`adc.c`, 2026-10-10; **old LEDs, table replaced 2026-12-01**, see "LED retune"): the two front sensors differ a lot.
- The data: 622 samples from `print_LED` while moving to and from a flat wall with both eyes at the same distance.
  - IRFL ≈ 2.4–2.8 × IRFR (far: about 480 vs 160).
  - IRFL **saturates at about 3850–3950** once IRFR exceeds about 1350–1500 (near the wall; 37% of the samples). IRFR peaked at 2764 unsaturated.
- IRFR is the reference scale. `IR_FL_ToRef()` maps raw IRFL through a 15-point piecewise-linear table, built from per-bin medians of the 384 unsaturated pairs. Below the table it is proportional; at `IR_FL_SAT` (3800) and above it clamps.
- After mapping the error is median 1.5% and 90% < 5.1%, checked by running the same C code on the log; before mapping the median gap was about 160%.
- **A refit from the 2026-10-10 19:20 log was reverted. Don't fit the table to a log without knowing the robot was square.**
  - The user had asked for denser knots at IRFR 1000–1200. A 22-knot refit forced `r` = 0 on that log (it read +0.016 on the old table).
  - The user then reported that the robot was about **5° right** during that log. All 13 approach passes show FL relatively brighter (old-table r +0.012…+0.022 at 1000–1200, +0.018…+0.035 at 700–900, varying between passes). That is consistent with a right (CW) rotation: the FL eye is closer.
  - The refit had baked that 5° into the table, so the session-1 table is back.
  - This gives the robot's real squaring sensitivity: g ≈ 0.016/5 ≈ **0.0032 per degree** at IR about 1100, roughly 4× smaller than the sim geometry assumed (0.014). **A 1% FL/FR mismatch is about 1.5° of squaring error on this robot.**
  - A valid fine table needs a log taken with the robot held truly square, for example sliding along a set square. Simpler: squaring always happens at about `WALL_TARGET_IR`, so calibrating `WALL_R_OFFSET` there (robot truly square, read `r:`) is enough.
- **Current table: session 3 (2026-10-10 20:17 log, 849 lines, user request for dense knots at IRFR 800–1200).**
  - **The IRFR scale changed.** At the same IRFL, IRFR read about 23% higher than in sessions 1–2: k = FR / f_old(FL) was 1.23–1.33 across 860–1730.
    - The side eyes against the front wall suggest it was FR that got brighter rather than FL dimmer. At the same IRL, FL matched session 2 while FR was +24%.
    - The cause (hardware or aim) was not confirmed by the user.
    - The old table therefore gave r ≈ −0.1, IRFL now saturates only at IRFR about 1750–1800, and every `WALL_*` IR threshold now sits about 10% farther from the wall physically.
  - **Two attitudes in the log.** Lines about 345–468 have FR/FL about 3.5% higher than the rest, with IRR higher too, which means the robot was turned more to the left. They were excluded (305 samples kept, from the start, middle and end).
  - Knots:
    - IRFL ≤ 1645 and IRFR 800/850/900: the session-1 table × 1.233, the scale factor at the lower edge, because there was no session-3 data there.
    - IRFR 950–1200: every 50, from session-3 data.
    - Above that, coarse: 1300, 1500 and 3772 → 1802. Above 1500 the attitude and the onset of IRFL compression scatter FR by up to 10% at the same FL. The range above 1200 is only used for back-off.
  - Result at IRFR 800–1200 (kept samples): r mean +0.0003, std 0.006. The excluded block reads about −0.009. `IR_FL_ToRef(≥3800)` = 1822, and the table is monotonic.
- **Session 4 (2026-10-14 15:27 log, 385 lines; user asked again for care at 800–1200). Only the range below 800 was changed.**
  - Two **stationary placements** match the current table: IRFR 1441 (23 samples) at r +0.003 and IRFR 1001 (42 samples) at r −0.001.
  - Every **hand-pushed pass** reads FL about 10% bright at 800–1500 in **both** directions. Approach and retreat agree, which rules out sensor lag and points to tilt. The pass-to-pass ratio also varies (FR/FL 0.385–0.435), and just before the final placement the ratio climbs 0.406 → 0.461 as the robot is squared. **Moving passes can't calibrate 800–1200**; only stationary, square placements can.
  - 800–900 are kept: within each pass the ratio is flat from about 750 to 1200, consistent with the table's ~0.463.
  - Below 800 the old extrapolation was really wrong: FLq was 15–40% above FR, growing with distance, because IRFL has a baseline of about 150 raw.
    - The new 130/175/250/350/450/550/650 knots (IRFL 426/524/672/861/1080/1281/1497) come from the passes. Tilt was removed using r_att = 0.043·√(IRFR/1000), fitted against the placements at 900–1500 (angular sensitivity scales as 1/d, i.e. √IR).
    - The far-range passes now read +0.02, which equals the modelled tilt.
    - No-wall FLq (raw 250–330) drops from about 104–137 to 76–100, which lowers the front mean the maze solver's `MAZE_FRONT_FAR_IR` sees.
  - The 650→800 junction is uncertain by about ±3% (it lies outside the squaring band).
  - Real C function: placements unchanged; the table is monotonic.
- **Session 5 (2026-10-14 16:03 log, 457 lines; user: the robot will square up at IRFR 1300–2000). Only IRFL ≥ 3357 (IRFR ≥ 1500) was changed.**
  - **IRFL compresses before it saturates.** Placements at IRFR 1595/1700/1738 read r +0.019/+0.030/+0.017 on the old straight segment 3357 → 3772 (→ 1802), which ran above the real convex curve. New knots: 3574 → 1595, 3775 → 1720 (the 1700 and 1738 placements merged), 3795 → 1840 (the "knee", about 5 IRFR per IRFL count, from passes). Those placements now read 0.000/+0.008/−0.007. Session 3's 3503 → 1563 placement went from +0.014 to 0.000, and its rotated-attitude block now reads a consistent −0.022…−0.035.
  - Below 1500 the table is kept: it matches the placements at 1294, 1345 and 1441 (sessions 3–4). The session-5 placement at 1354 (60 samples) reads +0.056 and contradicts them and session 5's own passes (+0.03), so it was treated as a rotated placement and not used.
  - **Limit:** above IRFR about 1720, IRFL is in the knee (3775–3800), and it saturates fully at about 3830 above about 1850. Where the knee sits varies about 8% between sessions: at IRFL 3771, session 3 read IRFR about 1860 and session 5 about 1720. **Square up at IRFR ≤ about 1650.** IRFR 1800–2000 can't be calibrated until the left channel's sensitivity is reduced in hardware.
  - Session-to-session scatter of stationary placements at the same IRFL is ±0.03 in r. That scatter, not the knot spacing, now limits accuracy. `IR_FL_ToRef(≥3800)` = 1870. Real C function on all 3 logs: monotonic, identical to the Python model.
- **The side table (IRL → IRR) was NOT refit from that log.** The user asked for it, but the log only contains a front wall. Facing a front wall, Lq/IRR is 0.60–0.65 at every distance, while side-wall data (IRL.log/IRR.log) gives 1.00. The side eyes see a front wall asymmetrically (right eye about 1.6× stronger; aim or mounting) but side walls equally. Fitting the side table to front-wall data would inflate left side-wall readings about 1.6× and break `WALL_SIDE_IR` avoidance. Re-measure the side pair with side walls (same 13-distance procedure) if needed.
- API: `IR_FL_ToRef(raw)` maps one IRFL reading; control code reads the filtered `IR_FL_Filt()`/`IR_FR_Filt()`. `print_LED` adds `FLq` (mapped IRFL), plus ` BH` when saturated, and `r:` (filtered (FLq − FR)/(FLq + FR), for `WALL_R_OFFSET`).
- While IRFL is saturated it carries no distance information, so the two sides can't be compared near the wall. That is exactly where front-wall alignment in a cell would happen: with the axle at the cell centre the robot front is about 14 mm from the wall. The fix is hardware: lower the left channel's sensitivity about 2.5×, via emitter or receiver resistor, then re-measure the table.
- The table must be re-measured after any emitter or receiver change.
- **Side pair** (`IRL.log`/`IRR.log`, same day; **old LEDs, replaced by the 2026-12-01 distance table**): a side wall was placed at the same 13 distances for each eye (the user didn't give the actual distances).
  - Plateau detection gives 13 levels for IRL after merging sub-plateaus caused by hand adjustments.
  - IRR gave 14. Its 1094 and 1060 plateaus are only 3% apart, against an 8–17% step between distances, and a bump separates them, so they were treated as one distance.
  - Each table point is the median of the **last** stable sub-plateau at that distance. For IRL level 6 that means 621 rather than the earlier 572, which was recorded while something was near the right sensor.
- The side eyes already roughly match (IRR/IRL 0.91–1.09, max about 1270, no saturation). IRR is the reference, and `IR_L_ToRef()` uses a 13-point table through the shared `IR_Interp()`: proportional below the table, last slope extrapolated above it, clamped to 4095. API: `IR_L_ToRef(raw)`; control code reads the filtered `IR_L_Filt()`/`IR_R_Filt()`. `print_LED` adds `Lq`.
- The refactor of `IR_FL_ToRef` onto `IR_Interp` was checked identical for all 4096 inputs.
- Known gap: with no front wall, IRFL reads about 240–330 while IRFR reads about 20–60. The front table maps that to about 80–110, because its lowest point (486 → 164) still had a wall in view. An anchor around (290 → 30) would fix it, but the level depends on ambient light.

**Walls** (2026-10-10, user request: "keep IR < 1200 in the straight function; stop, square up to the wall, then reset the MPU"). Defines are the `WALL_*` block in `pid.h`. Front thresholds are in equalized IR units (IRFR scale; **old-LED numbers, not re-measured after the 2026-12-01 LED retune**); side thresholds are in mm since 2026-12-01 (before: IRR scale).
- **2026-10-14: the user set `WALL_TARGET_IR` to 1700 and `WALL_STOP_IR` to 2000** (previously 1100/1200), so squaring happens closer to the wall. The values in the notes below that predate this (1100/1200, sim results) refer to the old setting.
  - 1700 is where IRFL enters its knee before saturating (raw about 3775; see session 5). Squaring accuracy there depends on the steepest, least repeatable part of the FL table. If it squares off, measure `r` at true perpendicular at 1700 and set `WALL_R_OFFSET`, or lower the target to about 1600.
  - Sim re-check (`scratchpad/wall_sim2`: current sources, FL model from the session-5 table with the knee and saturation at about 3830, IR curve doubled so contact reads about 3400 like the real log). Approach at 250 mm/s from 150/500 mm, walls at −8/+12°, eyes toed out 10/in 40°, CLOSE start (IR 3100, back-off) and ENDWALL all returned 2. True heading after squaring was within ±0.6° and the frame error ≤ 0.07°. The 7-step HOLDWALL scenario passed for 5 seeds and both IR-curve scales. Peak IR while driving in was about 1690–1820. A 2% FL table error gives about 0.8° of frame error.
  - Clearance depends on the real nose-to-wall gap at IR 1700, which hasn't been measured. In the sim, with the gap at about 10 mm, the robot's own approach and squaring kept ≥ 7 mm. Hand rotations of 30–60° near the wall, and the robot's in-place return from them, swept the corners into the wall. Measure the gap on hardware; in-place 90°/180° turns at that spot need ≥ 11 mm.
- **Filtering:** `IR_Tick()` runs every 2 ms from `Motor_Speed_Control`. It takes the median of the last 3 samples, which removes spikes and dropouts, then applies an LPF with `IR_FILT_K` 0.3 (about 9 ms total lag). `IR_FL_Filt`/`IR_FR_Filt`/`IR_L_Filt`/`IR_R_Filt` return the mapped values.
- **Forward `Move_Straight`** with `wall_guard` = 1 (the default; set it to 0 to disable): `move_wall` is set only for dist > 0, because there are no rear sensors. In `MOTION_STRAIGHT` with v > 0:
  - *Front* = max(FL, FR), so the closer eye counts.
    - Above `WALL_SLOW_IR` (300) the speed is capped at √(Va² + (Vmax² − Va²)·frac). frac is linear in 1/√IR, which is distance if IR ∝ 1/d². Va = `WALL_APPROACH_MMS` (80), reached at the target.
    - The robot stops when front + max(rate, 0)·`WALL_STOP_LEAD_S` (0.04 s) ≥ `WALL_TARGET_IR` (1700). That sets `MOTION_WALL`; the ISR sets the targets to 0, and `Move_Straight` then calls `Wall_Align` and returns 2 or 0.
    - The straight also ends with `Wall_Align` (and returns 2 or 0) when it finished its distance normally with a **confirmed** wall ahead: both front eyes ≥ `WALL_PRESENT_IR`. The robot then creeps on to the target (user request, 2026-10-10). In the sim, a wall 30 mm past the goal (IR about 760) gave about 9 mm of extra travel and returned 2. At 50 mm (IR about 420) the result was 1 with no extra travel.
    - The IR rate lead covers the braking coast plus the filter lag for any IR-vs-mm slope. Without it the robot overshot to about 1150–1250.
  - *Side:* `head_err` used for steering gets +`WALL_SIDE_DEG_PER_IR`·(excess of R over `WALL_SIDE_IR`) − (same for L), clamped to ±`WALL_SIDE_MAX_DEG`. `heading_target` is untouched, and the abort and max-error statistics use the raw error.
- **Cell centring while driving straight** (2026-10-14, user request: "keep the IMU heading and centre in the cell; one side wall → use that side, both → use both"). `Wall_CenterOffset` in `pid.c`, `WALL_CENTER_*` in `pid.h`, runtime switch `wall_center` (default 1). **Since 2026-12-01 the error and the presence test use the side distances in mm (`WALL_SIDE_PRESENT_MM` 80), see "LED retune"; the IR numbers below are the old LEDs.**
  - It runs in `MOTION_STRAIGHT` whenever v > 0, **independent of `wall_guard`**, so it also runs in the maze solver's non-blocking straights. Like side avoidance, it only adds `HEADING_KP`·offset to the steering command: `heading_target` and the absolute heading frame are unchanged.
  - The user measured the side eyes with the robot at the cell centre: IRL raw **240** (`WALL_CENTER_L_IR`, compared through `IR_L_ToRef`, about 248 Lq) and IRR **280**.
  - Lateral error uses the IR ∝ 1/d² law, which makes it linear in distance: eL = 1 − √(L0/L) and eR = √(R0/R) − 1, i.e. displacement / centre distance, positive = left. A side counts as a wall when its filtered reading is ≥ `WALL_SIDE_PRESENT_IR` = **170** in `print_LED` units (IRL raw, converted through `IR_L_ToRef`, and IRR); below 170 means no wall on that side (user setting, 2026-10-14). The no-wall baseline is about 70/40. With the centre at 240/280, a wall drops out once the robot is about 10–20 mm off-centre towards the other side; the near wall alone then keeps centring.
    - Both walls present: e = (eL + eR)/2. One wall: that side alone. Neither: gyro heading only. The filter state resets then.
  - The steering offset is −`WALL_CENTER_KP` (60)·e_f in degrees.
    - e_f is e low-passed with τ `WALL_CENTER_TAU_S` (20 ms).
    - The offset is clamped to ±`WALL_CENTER_MAX_DEG` (5°) and scaled by min(v/`WALL_CENTER_FULL_MMS` (150), 1).
    - It is off when the near front eye is > `WALL_CENTER_FRONT_IR` (1000 since 2026-12-01, was 600), because the side eyes see the front wall: with no side walls the 14/10 log shows IRR 40 → 90 at IRFR 1000.
  - It is P only. A gyro frame misaligned with the corridor by δ leaves a steady offset of about δ/(KP in rad) × the centre distance: 2° gives 1–4 mm depending on the IR law. Convergence is per distance travelled, so it is nearly speed-independent.
  - Sim (`scratchpad/wall_sim2`, `MODE=CENTER`): the real `pid.c`, a 168 mm corridor, side eyes scaled to read 240/280 at the centre. Variants tested:
    - 20 mm off: 3.0 mm left after 300 mm, 0.1 mm at 900 mm, no overshoot at 250 or 350 mm/s.
    - Eyes straight sideways or 45° diagonal, IR law offset 55.8/0/−20 mm (up to about 3× the effective gain), ADC noise ±10: all stable.
    - Without centring the same start hits the wall.
    - One wall only on either side, and a missing left-wall cell with no right wall: about 1° of heading blip and < 0.5 mm.
    - KP 40/60/80 were compared. 80 converges faster but reacts more at wall ends.
    - Front-wall APPROACH/ENDWALL/HOLDWALL results are unchanged.
  - **The maze solver uses the same threshold:** `MAZE_SIDE_WALL_IR` defaults to `WALL_SIDE_PRESENT_IR`. `HW_LeftWall`/`HW_RightWall` in `solving_maze.c` compare ≥ 170 the same way. It used to be 300 (Lq/IRR), above the 240/280 centre readings, so the solver would have seen no side walls.
- **Squaring lives in `MOTION_HOLD`** (`Hold_Update` in the TIM9 ISR, state `ws`). There is a single implementation; the first version had a separate blocking path that HOLD lacked. Each tick, in priority order:
  1. **Back-off:** if the near front eye is > `WALL_STOP_IR` (2000), the robot backs up at `WALL_CREEP_MMS` with heading hold until it is < `WALL_TARGET_IR`. Squaring then restarts.
  2. **`WS_TURN` fine turn:** at least `HOLD_MIN_DPS`.
     - It latches stopped once within `WALL_TURN_TOL_DEG` + |rate_f|·`WALL_TURN_COAST_S`, or once it has passed the target, and never turns back.
     - Stopping from the minimum speed coasts about 1°, so correcting would bounce forever.
     - It fails after `WALL_TURN_TIMEOUT_MS`.
     - After `WALL_SETTLE_MS` still, `heading_target` = actual heading and it measures. The gyro gives the true angle turned.
  3. **Normal hold:** the 2°/0.7° hysteresis. A hand rotation sends `ws` back to IDLE (except from FAIL), so the robot returns first and then squares again.
  4. **State machine** (when standing):
     - `WS_IDLE` waits for `WALL_SETTLE_MS` of stillness and needs a confirmed wall: **both** eyes ≥ `WALL_PRESENT_IR`, which is **800** since 2026-12-01 (600 before, 300 originally; user settings). It then adjusts the distance first:
       - If the near eye is above target + `WALL_DIST_TOL_IR` (25), it backs off, because a probe turn raises one eye by about 4%.
       - If the near eye is below target − `WALL_DIST_START_IR` (60), it **creeps forward** (`ws_approach`, `WALL_CREEP_MMS`, heading hold). It stops when near + rate·`WALL_STOP_LEAD_S` ≥ target, when the wall is lost, or with FAIL after `WALL_APPROACH_MAX_MM`. It sets `ws_href` = `heading_target`. It re-probes g if the mean IR is more than 30% away from `wall_gain_ir`: g varies with distance, and with toed-in eyes it can even change sign.
     - `WS_MEAS` averages r = (FL − FR)/(FL + FR) − `WALL_R_OFFSET` over `WALL_MEAS_N` ticks; the robot must stay still. `Wall_Evaluate` then decides:
       - If g is unknown, it probe-turns `WALL_PROBE_DEG` (4°) and takes g = Δr/Δheading from the gyro, which also gives the sign. |g| < `WALL_MIN_GAIN` means fail.
       - Otherwise it updates g by secant after turns over 1° (same sign, ×0.5–2 only).
       - step = −r/g. It is done when |step| < `WALL_ALIGN_TOL_DEG` (0.5°), or < `WALL_ALIGN_ACCEPT_DEG` (1°) right after a turn that crossed perpendicular. Stiction makes the smallest in-place turn about 1.5°.
       - It fails after `WALL_ALIGN_ITERS` turns or beyond ±`WALL_ALIGN_MAX_DEG`.
     - `WS_ZERO` is a non-blocking copy of `MPU6500_ZeroGyroZ`: `GYRO_REZERO_SAMPLES` new `imu_raw[6]` samples, with the std and half-drift checks. It then calls `Wall_SetHeading`: `yaw_angle` = (ws_href + Robot_Heading − ws_hperp)/`yaw_scale` and `heading_target` = ws_href. This is written in the ISR at the same priority as the I2C callback, so no IRQ masking is needed. The wall normal becomes the held heading, and the sub-degree residual is kept.
     - `WS_DONE` re-squares if the filtered r implies more than `WALL_REALIGN_DEG`, if the mean IR moved more than 30%, or if the wall is lost (then IDLE).
     - `WS_FAIL` restores `heading_target` = ws_href and leaves the MPU untouched. It retries only after the wall disappears and comes back; otherwise a hand-return would retry the probe forever.
     - **Time limit** (2026-10-14, user report that alignment "hangs"). `ws_busy` counts ticks while there is a wall (or `ws_force`) and `ws` is neither DONE nor FAIL. That covers approach, back-off, waiting for stillness, probe/turns and the gyro re-zero. After `WALL_ALIGN_MAX_MS` (4000) it goes to FAIL:
       - from `WS_IDLE`, where no turn has changed `heading_target` yet, it only sets FAIL;
       - otherwise it calls `Wall_Fail`.

       Approach and back-off stop, but a > `WALL_STOP_IR` back-off still re-arms the next tick. The counter resets in `Wall_Reset`, at DONE/FAIL, and when the wall is gone.
       - Sim: normal alignments take 1–1.5 s; creeping about 30 mm to the wall first takes about 2.5–3 s. 2500 cut that case and 1500 also cut CLOSE, so 4000 leaves margin.
       - `MODE=WOBBLE` (front wall oscillating ±4 mm at 1 Hz, so squaring can never finish): before, the wheels kept chasing for the whole 12 s; now they stop after 4 s. A later `Wall_Align` with a still wall succeeds in 1.4 s.
- **`Wall_Align()`** (blocking, used after a wall stop): it sets `ws_force` (no wall means FAIL instead of waiting), starts HOLD, and waits for DONE, FAIL or `WALL_ALIGN_TIMEOUT_MS` (= `WALL_ALIGN_MAX_MS` + 500, a backstop; it was 8000). It then calls `Motor_SetSpeed(0,0)` (brake, IDLE), like the other blocking calls. On failure it sets `MOTION_WALL_FAIL` (unless LIFTED or NOT_READY) and `heading_target` = h_ref.
- **Accuracy is set by the FL→FR table, not by the turns.** In the sim each 1% FL/FR mismatch at the target distance gives about 0.35° of heading error (g ≈ 0.014/°), versus 0.02–0.08° with a perfect table. **On the real robot g ≈ 0.0032/°, so 1% is about 1.5°** (see the reverted refit above). Calibrate it by placing the robot truly square to a wall at about `WALL_TARGET_IR`, reading `r:` from `print_LED`, and putting that into `WALL_R_OFFSET`.
- **Sim** (`scratchpad/wall_sim`): real `pid.c` + `mpu6500.c` + `adc.c`; ray-cast walls; IR = C/(L + L0)²·cos(incidence), giving 1100 at 20 mm and 160 at 100 mm; FL raw from the inverse table; plus the motor and gyro models from the hold sim.
  - Every case returned 2 with the near-eye IR < 1200 while driving: 250 and 350 mm/s from 500 mm, walls tilted −8° to +12°, eyes toed out 10° or in 40° (sign flips), gyro gain +3%, starting 12 mm from the wall, and the user's `while(1)` loop with walls at both ends.
  - Heading frame after reset was 0.01–0.08° off, and the robot was physically within ±0.65° of perpendicular. Stop plus alignment took about 1–1.5 s, of which about 0.5 s is the gyro re-zero. Later walls reuse the stored g and skip the probe.
  - Toe-in of 25° makes g ≈ 0.0018/° < `WALL_MIN_GAIN`, so it fails cleanly.
  - No wall: returns 1. Side: driving 3° into a side wall peaks at IR ≈ 1235 with 2.5 mm clearance, versus a collision with `wall_guard` = 0.
  - `MODE=HOLDWALL` reproduces the user's `while(1) { Move_Straight(0, 250); }`:
    - placed 6° off a wall at 30 mm: squared to 0.8°, frame error 0.06°;
    - hand turns of +30 and −60: returned and re-squared, ≤ 0.1°;
    - wall pushed to 12 mm (IR 1600): backed off to about 1065 and re-squared;
    - wall rotated 5°: re-squared;
    - wall removed plus a hand turn of −45: returned to the held heading;
    - a new wall placed 3° off: squared.
  - The same scenario passes with eyes toed out 10° and toed in 40°. A 2% table mismatch gives about −0.8° of frame error, as expected.
  - **Geometry warning:** an in-place 180° turn sweeps about 81 mm from the axle against a 70 mm nose. With the sim's 20 mm target the corners grazed the wall, so check on hardware that the nose-to-wall gap at `WALL_TARGET_IR` is ≥ 11 mm, and lower the target if it isn't. The braking room between `WALL_SLOW_IR` and the target also needs about v²/(2·1500) mm: 20 mm at 250 mm/s, 50 mm at 400.

**Maze solver** (`solving_maze.c`, 2026-10-13, user request: "continuous motion, merge straight cells, stop only at the centre of a turn cell, keep mapping while moving, state machine, MISRA style").
- **Non-blocking straight API added to `pid.c`.** `Move_Straight_Begin(dist, speed)` uses the same `MOTION_STRAIGHT` as `Move_Straight` (gyro PD, √ decel profile, IR front stop, side avoidance) but returns immediately and does no end-of-straight `Wall_Align`. Companions:
  - `Move_Straight_SetTarget(dist)` changes the goal mid-run. Extending keeps full speed; shortening brakes to stop exactly at the new goal.
  - `Move_Straight_Traveled()` reads the distance with IRQs off.
  - `Motion_Status()` returns `MOTION_STATUS_RUNNING/DONE/WALL/FAIL`.
- **Layers.** The algorithm part (map, `Flood_Fill`, `Plan_BestDir`, `Plan_StraightCells`, phases) never touches hardware. Only the static `HW_*` wrappers call `IR_*_Filt`, the motion API, `Turn_Angle`, `Wall_Align`, `Motion_Begin`, `MPU6500_ZeroGyroZ`, `HAL_GetTick`/`HAL_Delay` and `UART_Print`.
  - Map: one byte per cell, wall bits plus known bits, edges written on both sides.
  - BFS uses a static queue: no recursion, no heap and no stdio.
  - Config defines are wrapped in `#ifndef` so a host test can override them.
- **State machine** (fully non-blocking since 2026-10-15; **replaced by the HSM on 2026-11-30**: the solver keeps no state of its own, the motions below are HSM states such as `ST_STRAIGHT_CRUISE`/`ST_PIVOT_UTURN_180`/`ST_ALIGN_FRONT_WALL`/`ST_ALIGN_BACK_PUSH`, and `maze_report` keeps the `MAZE_STATE_*` values only for the map dump and viewer. The decision logic below still applies). It had these states:
  - `MAZE_STATE_DECIDE_PATH`;
  - `MOVE_STRAIGHT`, using `Move_Straight_Begin`;
  - `TURN_LEFT`/`TURN_RIGHT`/`U_TURN`, using `Turn_Angle_Begin` + `Motion_Status`, with `MAZE_TURN_TIMEOUT_MS`;
  - `ALIGN`, using `Wall_Align_Begin`/`Poll` before a turn with a front wall;
  - `FINISHED`/`ERROR`;
  - `PAUSED`.

  Each motion is started once (`act_started`) and polled on later `Maze_Step()` calls.
  - A motion failure while `robot_lifted` → `PAUSED`, with the cell and heading kept; anything else → `ERROR`. `DECIDE_PATH` checks `robot_lifted` first, so it never reads sensors while lifted. Straight sensing is skipped while lifted.
  - `Maze_Pause()` rounds a running straight to the nearest cell centre: the same rounding as `Straight_Finish`, and consistent with what was sensed. It also finishes a pending align. `Maze_Resume()` goes back to `DECIDE_PATH`, which re-reads the front wall and re-plans from the saved cell.
  - Phases (enum values unchanged for the viewer; `RETURN` = 4 appended): SEARCH_GOAL (unknown walls treated as open), then SEARCH_START (both at `MAZE_SEARCH_SPEED_MMS`, 500 mm/s since 2026-10-24; it was 250, then 300 on 2026-10-14, then 400; sim at 300: front-wall stop peak IR about 1760–1790, centring unchanged). The robot only reaches 500 on known straight stretches; unknown cells are driven at the arc-entry speed (see the chained curves below). Exploration now ends in DONE at (0,0) (MODE 1). There is no automatic speed run any more: `Maze_StartSpeedRun()` (MODE 2, known walls only, `MAZE_RUN_SPEED_MMS` **1000** since 2026-11-30 (was 500), refuses without a known path) → DONE at the goal; `Maze_StartReturn()` (U-turn, then known-only shortest path to (0,0) at `MAZE_RETURN_SPEED_MMS` 400) → DONE. A run that ends DONE at (0,0) first turns to face North, so it is ready for the next run.
  - `Maze_Init`/`Maze_StartSpeedRun` only call `Motion_SetOrigin()` (no gyro re-zero); the Mode Manager re-zeros the gyro beforehand, non-blocking. `MAZE_RUN_START_DELAY_MS`, `HW_Wait` and `HW_RezeroGyro` are gone.
  - On returning to start, if the known-only and optimistic shortest paths are equal the path is proven optimal; otherwise it runs another round, up to `MAZE_MAX_ROUNDS`.
- **Merging straight cells.**
  - `Plan_StraightCells` walks the flood-fill gradient while the best direction stays the current heading. Ties prefer straight, then right, left, back. The robot gets one goal at the centre of the last such cell.
  - While driving, when the axle is `MAZE_SENSE_BEFORE_MM` (90, the cell boundary) before the centre of cell k, it does three things without stopping:
    - reads cell k's side walls (diagonal side eyes look about 94 mm ahead of the axle) and the front wall about 114 mm away (`MAZE_FRONT_FAR_IR`);
    - re-runs flood fill;
    - re-plans from k, then extends or shortens the running goal.
  - A stop at k (dead end, goal) leaves 90 mm to brake (fine up to about 420 mm/s at `MOVE_DECEL_MMS2` 1000).
  - **90° turns are chained smooth curves, the robot does not stop (2026-10-24, user report: "stops and turns in place sometimes, curves other times, limps rhythmically").** The earlier integration stopped at the cell before the corner, curved from rest and stopped again at the exit cell, and any turn discovered at the corner's own sense point became an in-place turn.
    - If the replan at sense point k says left/right, `Straight_ChainTurn` calls `Move_Straight_ChainTurn(dir, k·180, m·180)` (`pid.c`). With IRQs off, that switches the running `MOTION_STRAIGHT` into `MOTION_CURVE` on the same distance origin. The arc starts D = 81.8 mm before the corner centre, only 8.2 mm after the sense point. At the arc end the ISR (`Curve_ChainExit`) switches back to `MOTION_STRAIGHT` on the new heading, with the origin at the corner centre, and increments `Motion_CurveExits()`. The solver detects the new leg by that counter, not by the mode, so a stop right after the exit is still attributed to the new leg, and then runs `Straight_FromCorner`.
    - Because the decision comes so late, the robot must already be at the arc-entry speed (`Smooth_Turn_Speed()`, about 335 mm/s since 2026-10-24; the arc itself slows to 243 at its middle, see "Speed along the arc") at the sense point of any cell where it might turn. `Move_Straight_SetSlowPoint` (√ braking to v at a distance) does this, set by `Straight_SetSlow` after every replan. In exploration that means any cell whose **front** edge is unknown; side edges don't matter, because under optimistic flood fill a newly found side wall can never make the front worse. Otherwise it means the plan-end cell if the plan turns there.
    - If the slow cell is closer than `MAZE_FAST_MIN_CELLS` (2) and the robot is not faster than the turn speed, it holds the turn speed instead of speeding up and braking again. That per-cell hump was the limp. So unknown territory is driven at a steady ~335 mm/s (it was ~243 before the speed profile), and the robot is faster only across known straight stretches.
    - The chain is refused (returns 0) when the robot is past the arc start or too fast to brake in time. The solver then stops at k and turns in place. A blocked curve (turn-side eye sees a wall) stops at the corner centre and writes the wall **non-forced**. In-place 90° turns therefore only happen at rest (after the goal checkpoint, a blocked or missed curve, a resume). U-turns at dead ends stay in place.
    - **The main loop must stay fast while running.**
      - At the old 243 mm/s entry speed, `Maze_Step` every 25 ms left 18 missed curves over 29 mazes, and every 50 ms left 1697, with stop-go everywhere.
      - At 334 mm/s (since 2026-10-24), every 25 ms leaves 932 missed curves; every 10 ms leaves none.
      - Mode Manager only prints while stopped.
    - Full-robot sim `scratchpad/maze_full`: real `pid.c` + `solving_maze.c` + `adc.c` + `mpu6500.c`, wall_sim2 motor/IR/gyro models, 12 mm walls and posts, 45° side eyes. On 29 solvable competition mazes it covered explore, speed run and return.
      - New: 29/29 explored, speed run optimal 29/29, return OK 29/29, 0 map errors, 0 lost cells. 12 stops per maze, all U-turns or goal. 1 in-place 90° in total, 0 blocked curves. Explore 188 s mean, speed run 27.5 s.
      - Commit `51acefa` (in-place only): explore 287 s, 117 stops per maze; speed run 52.9 s.
      - The previous stop-curve-stop version: only 2/29 explored, 300 wrong edges and wall contact.
      - It is robust to IR noise ×4, 30° side eyes, 10 ms loop, and lifts during the approach, the arc or the exit.
      - 60° side eyes fail in both old and new code, because `MAZE_SENSE_BEFORE_MM` must match the eye geometry.
      - In-place U-turns keep the known ~3.4 mm sweep margin. One maze touched a wall at the final U-turn at (0,0), with the robot 5.8 mm off-centre.
      - Lateral error at the first cell centre after a curve was rms 1.5–2 mm, max 6 mm, the same as after in-place turns.
    - **Speed profile plus explore at 500 (2026-10-24).** The same harness, extended in `scratchpad/speed500` to measure arc entry and middle speed, real wheel accel over 10 ms, peak |PWM| in arcs and PWM-saturation ms. On the 29 mazes:
      - Explore 154.5 s mean, against 188.0 s before and 183.0 s with explore 500 alone. Speed run 24.9 s, against 27.5 s. All 29/29/29, 0 lost, 0 wrong.
      - Arc entry 334 mm/s, middle 241 mm/s, 506 ms per arc (576 before). Lateral error after curves rms 1.41 mm.
      - Peak |PWM| in arcs 2810 (2628 before). It occurs at about ¼ of the arc, where the outer wheel is already fast and still accelerating.
      - Peak real wheel accel is about 2500 mm/s² including PD/PID; the commanded value stays ≤ 1500.
      - Robust to a 10 ms loop, IR noise, 30° side eyes and lifts.
      - **A 25 ms main loop now misses 932 chains (34 before).** At 334 mm/s the 8.2 mm before the arc lasts only 24.5 ms, so nothing may block the main loop for ~20 ms while running.
      - Wall contact happens only at in-place U-turns, mostly the final one at (0,0) after `Wall_Align`. There the robot sits about 4 mm off-centre along the cell and 3–6 mm sideways. Total: 2 mazes, 147 ms (before: 40 ms in 1 maze; explore 500 alone: 67 ms in 2 mazes).
      - PWM saturates on 500 mm/s straights for about 1.7 s per maze. `Straight_SpeedCeiling` cannot act, because its floor `MAX_SPEED_MMS` (600) is above what the motors reach (~550). Lowering the floor to 350 cut saturation from 49 s to 13 s but added 57 speed dips on straights, so it was not applied.
      - The 15 `wall_sim2` scenarios are identical. Standalone curves (`MODE=CURVE`, left/right, ±8 mm, 1–2 cells) end within 0.3 mm / 0.1° of before, with ≥ 23.1 mm clearance, about 130 ms faster.
  - If the far reading misses a wall, the IR front stop (`MOTION_STATUS_WALL`) catches it. The cell is then rounded from the distance travelled and the wall written as known.
  - At rest the front wall is re-read near (`MAZE_FRONT_NEAR_IR`) and overwrites the map. Readings taken while moving only fill unknown edges.
  - Before a U-turn with a front wall it runs `Wall_Align` (`MAZE_ALIGN_ON_FRONT_WALL`, `MAZE_ALIGN_MIN_INTERVAL_MS`; only U-turns since the curve integration). That re-squares heading and also centres the robot along the cell, but only if `WALL_TARGET_IR` equals the IR reading at the cell centre.
- **Host sim** (`scratchpad/maze_sim`, written for the old blocking API; `scratchpad/mm_sim` is the current harness, see "Mode Manager"): the real `solving_maze.c` with mock headers, motion with a √ profile, 2000 mm/s² ramp and IR front stop, front IR from true wall distance, diagonal side IR, noise, and a nose-collision check. On 60 real 16×16 mazes:
  - 60/60 finished, 0 collisions, and the speed run equalled the true shortest path in every maze.
  - No stops mid-path. The only "stop then straight" events (21) are the deliberate stop on reaching the goal before the return.
  - The same holds with 15% IR noise, and with the far front reading disabled: the IR stop then caught 3–43 walls per maze.
  - Mean sim time was 455 s with alignment at every front wall, 375 s at a 5 s minimum interval, and 328 s without alignment. The sim assumes 0.3/0.5 s turns and a 1 s align.
  - Its explored cell counts match `Simulator/mms-c`.
- **Needs hardware calibration:** `MAZE_SIDE_WALL_IR`, `MAZE_FRONT_FAR_IR` (front-eye mean with the wall about 114 mm away), `MAZE_FRONT_NEAR_IR`, `MAZE_SENSE_BEFORE_MM` (now derived from the side-eye geometry, `SIDE_EYE_LOOK_MM` 91.5), and `WALL_TARGET_IR` = the cell-centre front reading.
- Straights centre in the corridor from the side walls (`wall_center`, see "Cell centring while driving straight" under Walls) on top of the gyro PD and `WALL_SIDE_IR` avoidance.
- The CLI build needed `solving_maze` added by hand to `Debug/Core/Src/subdir.mk` and `objects.list`. In the IDE, use Refresh (F5).
- **Map to PC** (2026-10-13; since 2026-10-15 driven by the Mode Manager). The map is sent after each finished MODE 1 / return-home / error. In IDLE, any byte from the PC (`UART_TryRead`) re-sends it; this blocks about 1 s at 9600 baud, robot stopped. `UART_WaitStart` is no longer used by `main`.
  - Format (stdio-free, documented in `solving_maze.h`): `#MAZE_BEGIN n`, `#STATE`, `#ROBOT x y h`, `#STATS`, n× `#ROW y <hex bytes>` (the firmware cell bytes), and `#MAZE_END <sum of bytes mod 65536>`.
  - At 9600 baud it is about 800 bytes, about 1 s.
- **`maze/maze_viewer.py`** (host PC; Python 3 + tkinter; pyserial for `--port`; no matplotlib or Pillow).
  - `--port COMx` opens the HC-05 port (any pyserial URL also works, e.g. `socket://` for tests). It sends `M` every 3 s until a block with a valid checksum arrives (a bad block triggers a re-request), saves it to `maze/logs/maze_<time>.txt`, and draws it. A button re-requests.
  - `--file` redraws a saved log. It also parses `Maze_PrintMap` ASCII and mazefiles text. `--mazefile` draws a sample maze. `--list` lists COM ports. `--ps` exports PostScript. `--close-after N`.
  - The drawing shows known walls in red, unknown edges as grey dashes, unexplored cells in grey, start in green, the 2×2 goal in yellow, the robot as an orange arrow, and the BFS shortest path over known-open edges in blue (dashed optimistic path if none). An info panel shows state, phase, rounds, stats, % edges known, and known vs optimistic length.
  - The process is set DPI-aware and scales cell size by DPI.
  - Tested on real `Maze_SendMap`/`Maze_PrintMap` output from the host sim (`DUMP=<maze> [STOP_PHASE=1]`), and live through a fake robot on `socket://` that first sends a corrupted row: it was rejected, re-requested and then drawn.
  - The user's PC shows Bluetooth COM3/4/8/9. **COM8 is the HC-05 Outgoing port** (MAC 98:D3:51:F6:A1:FF); COM4/COM9 are Incoming and COM3 is a TWS headset.
  - `DEFAULT_PORT = "COM8"`, so running with no arguments uses it. `maze/run_viewer.bat` (double-click) runs `--port COM8 --baud 9600`.
  - **GUI app (rewritten 2026-10-13 after the user reported freezes on a momentary disconnect).**
    - Cause: serial writes ran on the Tk thread with no `write_timeout`. A pyserial write to a Bluetooth COM port whose link dropped blocks forever, and `close()` on a dead link can block too.
    - Now **all port I/O (open, write, read, close) runs in `SerialWorker`'s own thread.** The Tk thread only posts commands (`connect`, `disconnect`, `request`, `auto`, `quit`) to `cmd_q` and drains `evt_q` (`state`/`log`/`map`) every 50 ms.
    - Writes use `write_timeout=1.0`. A timeout or read error counts as a lost link: close, then retry every `RETRY_S` (3 s) if "Tự nối lại" is ticked. An open blocks in Windows for about 5–20 s ("semaphore timeout", WinError 121) when the HC-05 is off, out of range or connected elsewhere; commands queue and are applied after it returns.
    - Controls: port combobox (Bluetooth ports labelled Outgoing/Incoming from the MAC in hwid, ⟳ rescan), baud (default 9600), "Kết nối"/"Kết nối lại" (closes and reopens immediately), "Ngắt kết nối", "Xin bản đồ", "Tự nối lại", "Mở file...", "Lưu hình (.ps)", a coloured status dot and a log pane.
    - The app starts with no connection required. With no arguments it auto-connects to COM8 in the background; `--no-connect`, `--file`/`--mazefile` only draw.
    - Identical consecutive maps are saved only once.
  - **Python 3.13 pitfall:** don't subclass `threading.Thread` with private method names like `_handle`; 3.13 uses `Thread._handle` internally and the override broke the thread ("'_ThreadHandle' object is not callable"). `SerialWorker` therefore composes a Thread instead.
  - **Tests** (`scratchpad/viewer_test/test_app.py`, which measures the max Tk event-loop gap):
    - `hang://`, a pyserial handler whose write blocks 10 s and close 5 s, with reconnect and disconnect clicked meanwhile: max gap 32 ms.
    - A TCP fake robot appearing 5 s late, sending a corrupt block, then a good one, then dropping: max gap 85 ms; the map was drawn and the drop was detected and reconnected.
    - Real COM8 with the robot off: max gap 97 ms, clear "HC-05 không trả lời" message, retries.

**Wide arc for the fast run (2026-12-01, user: "tách biệt cua lúc dò map với cua lúc đi nhanh, tăng tốc độ cua cho phù hợp 2 m/s"; the user chose a separate wide arc over raising limits on the 140 mm arc).**
- **Geometry** (`pid.h` `CURVE_WIDE_LEN_MM` 220, `MP_WIDE_A_WHEEL_MMS2` 3000, other limits = RUN). The same sin² arc, but longer:
  - D 128.6 mm (the 140 mm arc: 81.8) and R_min 70 mm (45).
  - Entry / middle / exit 710 / 561 / 710 mm/s, against 518 / 428 for the RUN small arc. Arc time 354 ms, lateral 4500 mm/s², model PWM ~1780 (RUN small arc ~1820).
  - Worst-case body clearance in a fully walled corner: 27.5 mm (the small arc: 21.3).
  - Computed with `scratchpad/curve2/wide.py`, which reproduces the 21.3 mm of the old `geom.py` for L 140, together with `prof.py`.
- **pid.c:** an extra speed table, `cv_vprof_wide`/`cv_vt_wide`/`cv_D_wide`, built in `Curve_Params` from RUN with the wide a_wheel. `Curve_Profile` takes L (`cvp_L` drives `Curve_KDK`). `Curve_Setup(…, wide)` selects L, D and the table (`cv_tab`/`cv_tab_vt`); `Curve_EntrySpeed(…, wide)` does the same. `Motion_ChainCurve(…, wide)`, `Smooth_Turn_WideSpeed()`, `Curve_WideD()`.
- **HSM:** `MotionGoal_t.wide_arc`. A refused wide chain does **not** retarget the straight to the corner (`CHAIN_REFUSED` only).
- **Solver** (`MAZE_WIDE_TURN` 1). `Turn_Wide(k, d)` holds only when all of these do: `MAZE_PHASE_SPEED_RUN`, corner index k ≥ 2 in the segment, at least 2 straight cells after the corner (`Plan_StraightCells`), and k ≠ `wide_block_k`.
  - `Straight_SetSlow`: the slow point for a wide corner is its arc start (k·180 − D_w) at the wide entry speed.
  - `Straight_Replan(k)`: if the plan turns at k + 1 and it qualifies, the solver chains the wide arc from cell k's sense point, 271.5 mm before the corner centre.
  - On refusal: `wide_block_k` = k, the slow point is reset for the small arc, and the small chain is tried at the corner's own sense point (which stops at the corner if it is too fast).
  - Exploration and the return home are unchanged: SEARCH profile, 140 mm arc.
- **hsmsim** (13 mazes, MODE 3 + MODE 2; the sim prints `CHAY NHANH TOI DICH: t s, cung rong n`):
  - 53 wide arcs used (1–8 per maze); no extra pivots, 0 contacts, 0 errors.
  - Fast run to the goal, total 234.9 → 228.8 s (−2.6 %), per maze −14 % (c00d1p 11.0 → 9.5 s, eastjapan-014 15.3 → 13.8 s) to +1 % (alljapan-007).
  - The gain is small because most corners in competition mazes are zigzags or too close together for the wide arc.
  - HSM checklist scenarios, front IR ×0.9/1.1 and right eye ×0.9/1.1 all complete with no contacts; `curve_off` falls back to pivots.
  - Full build text 148,132 B, 0 warnings; the test-build modules compile cleanly. Not run on hardware: grip at 0.46 g and the wide-arc clearance are unmeasured. Backup before the change: scratchpad `backup_pre_wide`.

**MODE 1 error recovery + periodic back-align (2026-12-01, user: "when an error happens in MODE 1, erase the data of the 5 most recently recorded cells (forget their walls) and keep exploring"; "after 3 turns, press against the wall once to realign if the next cell has a wall"; back push chosen).**
- **Recovery** (`MAZE_RECOVER_MAX` 3 per run, `MAZE_RECOVER_CELLS` 5, `MAZE_RECOVER_TURN_MIN_DEG` 5; MODE 1 only).
  - Triggers: `ERR_MOTION_ABORT`, `ERR_MOTION_TIMEOUT` and `ERR_NO_PATH`.
  - Motion errors: the arbiter's `Try_Recover` clears the latched `FAULT_MOTION_*` and goes to `ST_RUN_DECIDE` with `MRES_RECOVER` instead of ERROR, incrementing `g_robot.recover_count`.
    - The main thread prints "MODE 1 LOI: … -> khong dung, xoa 5 o ghi gan nhat, do tiep (lan n/3)" and waits for 300 ms of stillness (max 2 s).
    - The solver then fixes the cell from the distance driven (`Pose_FromMotion`, the same rounding as a pause; an aborted pivot takes its target heading), forgets the walls of the recent cells, and calls `Motion_RecoverHeading`. That function snaps `heading_target` to the nearest 90° grid heading, measured from the origin heading in `heading_grid_ref` (`Motion_SetOrigin`/`Motion_SetOriginISR`). If the gyro is ≥ 5° off, the solver pivots back first (`Pivot_Fix`, not counted as a turn), then runs `Decide`.
  - `ERR_NO_PATH`: `Decide` forgets the recent cells, re-reads at rest and re-plans once; if there is still no path, it errors as before.
  - The recent cells are the last 5 **distinct** cells whose walls the solver read: `Rec_Cell` in `Straight_SenseCell` and at rest in `Decide`. Forgetting clears known+wall bits on every edge of those cells, except the outer boundary and the start cell's E wall, then empties the list.
  - **Limits:**
    - Only cells recorded in the current run count, so false walls loaded from Flash are not reached.
    - At rest the robot re-reads the same spot, so a false reading that persists comes back.
    - A robot wedged against a wall, or lost by a fraction of a cell, cannot be fixed by forgetting walls.
- **Periodic back-align** (`MAZE_ALIGN_EVERY_TURNS` 3, 0 = off; `MAZE_ALIGN_TURNS_IN_SPEED_RUN` 0).
  - `turns_since_align` counts chained curves (at acceptance) and in-place 90° pivots. U-turns are not counted.
  - Once it reaches 3:
    - in `Straight_Replan`, a cell k with a known front wall becomes the stop cell (no chain);
    - in `Decide`, with a front wall at rest, the robot does a U-turn (`pv_align`) and then `CMD_REQ_ALIGN_BACK`, even if `MAZE_BACK_ALIGN_ON_UTURN` is 0.
  - Every back-align, dead ends included, resets the count. It is not used in the MODE 2 fast run; the return home does use it.
- **Sim** (hsmsim, `flglare1` = front-left glare 1.2 s and `yawkick1` = body rotated 50° mid-arc, both in MODE 1 after MODE 3; old = the firmware before this change):
  - Yaw kick: old 6/6 error; new 5/6 recover once and finish (at135: 3 attempts, then `ERR_NO_PATH`).
  - Glare: old 6/6 error; new 2/6 finish. 4/6 use 3 attempts and then error: they are wedged in a pivot after a curve contact, or lost.
  - `poison` (false walls from Flash): still errors after 1 attempt, as expected.
  - Regression, 13 mazes MODE 3 + MODE 2: 13/13 complete, 0 errors, 0 contacts other than back pushes. Back pushes 152 → 702 in total. Explore time +34–137 % (e.g. maze 50: 189 → 448 s, apec2011: 284 → 588 s), and the return home is slower too. The fast run is unchanged.
  - HSM checklist scenarios unchanged.
- Full build text 147,236 B, 0 warnings; the test-build modules compile cleanly. Not run on hardware. Backup of the sources before this change: scratchpad `backup_pre_recover`.

**Mode Manager + Safety** (`mode_manager.c/.h`, 2026-10-15, user request: "Mode Manager and Safety System, buzzer on PB8, absolutely no `HAL_Delay`, everything as state machines on `HAL_GetTick()`").
- **Since 2026-11-30 the states below are HSM states** (see "HSM"): `STATE_IDLE` → `ST_IDLE_READY`, `UI_BEEP`/`UI_WINDOW` → `ST_UI_BEEP_COUNT`/`ST_UI_WAIT_WINDOW`/`ST_UI_VALIDATE`, `STATE_START` → `ST_PREP_WAIT_SAFE` (0.5 s safe) + `ST_PREP_ZERO_GYRO`, EXPLORE/MODE2/RETURN → the ACTIVE_RUN states, `GOAL_BEEP` → `ST_RUN_GOAL_BEEP`, PAUSED/RESUME → `ST_PAUSE_SAVE`/`WAIT_FLAT`/`HOLD_3S`/`RESUMING`, ERROR → `ST_ERR_LOG_SAVE`/`ST_ERR_ALARM_BEEP`. Timing inside the ISR is `tick_2ms`; `HAL_GetTick` is only used by main-thread services (buzzer, prints). Modes, beeps, validation rules, save points and the pause rules are unchanged.
- **Timing rule.** Every wait stores `t0 = HAL_GetTick()` on entry and checks `(now − t0) ≥ duration` on later `ModeManager_Update()` calls. The unsigned subtraction is wrap-safe. Nothing in the mode or maze path busy-waits any more:
  - turns, wall alignment and the start-of-run gyro re-zero all use start/poll APIs;
  - the only remaining blocking calls are UART prints and `Maze_SendMap` (about 1 s at 9600, no TX DMA/IRQ configured), and they run only while the robot is stopped.
- **Buzzer:** a non-blocking pattern player. A pattern is an array of ms durations alternating ON/OFF. On each step boundary `bz_t0 += step` (not `= now`), so loop jitter never accumulates. Patterns:
  - every ON pulse is `BUZZ_ON_MS` = 500 ms (user setting 2026-10-15; was 2 s for UI/goal and 150 ms for confirm/error);
  - per press: one 500 ms beep, always at least `UI_BEEP_GAP_MS` 300 after the previous one. Presses faster than the buzzer are queued (`ui_beeps_due`) and played in turn, so the number of beeps always equals the number of presses. (Restarting the pattern on each press, as before, lost beeps at ~4 presses/s: 4 presses gave 2 beeps.);
  - MODE 3 confirm: one `CONFIRM_LONG_BEEP_MS` 1500 ms beep (the user asked for "1 tiếng bíp dài");
  - goal: 500 / `GOAL_BEEP_GAP_MS` 500 / 500;
  - error ("tít tít tít"): 3 × 500 with 150 gaps, both for a rejected selection and for a run error.
- **Virtual button** = IR left raw (`adc_value[1]`, the `print_LED` IRL column).
  - A press is > `UI_IR_PRESS_RAW` **3300** continuously for `UI_DEBOUNCE_MS` 30.
  - It only counts if the hand was removed (< `UI_IR_RELEASE_RAW` **2700**) since the last press, including after power-up. Holding the hand never counts twice. (3300/2700 since the 2026-12-01 LED retune; before that the code had 2000/1500, and this file wrongly said 3000/2000.)
- **Three modes** (2026-10-15 rework; `RunMode`). The map persists in Flash sector 7 (see "Flash map storage"):
  - **MODE_1, continue the old map:** the Flash map is imported into RAM by `Check_Mode` → `Maze_StartContinue` from (0,0) facing North (`MODE1_START_AT_SAVED_POS` 1 = from the saved cell and heading instead). All known walls are kept and flood fill only explores what is unknown. A map that is already `Maze_IsExplored()` still runs (goal and back, re-checking walls; "map da du: di kiem tra lai"). It no longer switches to MODE_2.
  - **MODE_2, fast run + return:** runs on the Flash map (imported by `Check_Mode`). Fast run → goal beeps 0.5 s ×2 → U-turn → shortest known path home → face North.
  - **MODE_3, new map:** `Maze_Init()` (RAM map cleared), then immediately saves an empty-map record (`FLASH_SAVE_NEW`) on top of the old one, so a power cut mid-run never resumes the old maze map. Then it explores.
- **UI: number of covers = mode number** (2026-10-15 rework, user request "che 1 lần = luôn luôn Mode 1, 2 lần = Mode 2, 3 lần = Mode 3"). There is no suggested mode and no automatic mode change any more; `Suggest_Mode`/`Mode_Next` are gone and `mm_mode` starts as `MODE_NONE`.
  - In IDLE, each press counts (`ui_count`) and beeps once. After the beeps end, 3 s (`UI_WINDOW_MS`) without a press → `Select_Mode(ui_count)` runs the **safety check while the robot is still stopped**:
    - 1 → MODE_1: `Flash_LoadMap` must succeed and `Maze_ImportMap` must accept the map, otherwise rejected.
    - 2 → MODE_2: additionally `FLASH_MAP_HAS_PATH` and `Maze_HasPath()` after import. "Map dở" (partial) means no known-only path to the goal yet, matching the earlier wording. A map that has a path but is not proven optimal (`FLASH_MAP_EXPLORED` clear) is accepted.
    - 3 → MODE_3: always valid → long confirm beep → run.
    - 0 or ≥ 4 → rejected, so an accidental extra cover can never wipe the map.
    - For 1–3, `Check_Mode` first rejects a dead IMU (`imu_ready` = 0, "IMU loi: MPU6500 khong tra loi (I2C)") or locked motors (`motor_hw_ok` = 0), for every mode including MODE_3 (2026-10-24).
  - Rejected: UART "Che N lan: KHONG CHAY - <reason>", 3 error beeps, `STATE_ERROR` → IDLE. No save and no map send, and the robot never moves.
- **States** (`RobotState`):
  - `STATE_IDLE`: motors stopped (`Motor_Stop`); serves map requests.
  - `STATE_UI_BEEP` (press beeps playing, including queued ones) → `STATE_UI_WINDOW` (3 s count): as above.
  - `STATE_START` waits `MODE_START_DELAY_MS` 1 s, until the hand is off the left eye, `!robot_lifted` and the buzzer is idle (so MODE_3 starts after the long beep). It then re-zeros the gyro (`MPU6500_ZeroGyroZ_Start/Poll`, about 0.5 s) and calls `Start_Mode1/2/3`.
    - **It no longer waits silently** (2026-10-24, user report: after selecting a mode the robot stood still and printed nothing).
    - `Start_WaitReason()` names the blocker: the robot is locked as lifted, or the hand is still over the left eye.
    - After `START_WAIT_REPORT_MS` (3 s) it prints "CHO CHAY (Ns): <reason>", repeating every 3 s.
    - After `START_WAIT_MAX_MS` (20 s) it prints "KHONG CHAY: cho qua 20s - <reason>", gives 3 error beeps and returns to IDLE.
  - `ModeManager_Init` now prints hardware faults before "SAN SANG": "LOI DONG CO" (`motor_hw_ok` = 0), "LOI IMU" (`imu_ready` = 0), or "IMU: chua hieu chinh duoc gyro …" (boot calibration failed, robot starts locked as lifted). Before, these showed only on the PB14/PB15 LEDs.
  - Harness `scratchpad/mm_test` (real `mode_manager.c`, mocked maze/Flash/IMU/motors) checked six cases: all OK (unchanged), dead IMU, locked motors, locked forever (reports at 3/6/…/18 s, gives up at 20 s), locked then set down (starts 0.5 s later), and a hand near the left eye.
  - `STATE_EXPLORE` (MODE_1 and MODE_3):
    - maze `CHECKPOINT` (goal reached while exploring, robot braked) → `Save_Map(FLASH_SAVE_GOAL)` → `Maze_CheckpointDone()`;
    - `FINISHED` → `Save_Map(FLASH_SAVE_EXPLORED)`; send the map; IDLE;
    - `ERROR` → `Enter_Error(…, save)`.
  - `STATE_MODE2_RUN` → at the goal, `STATE_GOAL_BEEP` → `Maze_StartReturn()` → `STATE_RETURN_HOME` → at (0,0) facing North → IDLE.
  - `STATE_ERROR`: a run error saves `FLASH_SAVE_ERROR` if a run was active and sends the map. Both run errors and rejected selections then give 3 beeps and go to IDLE.
  - Moving states are EXPLORE/MODE2/RETURN. If `robot_lifted` or the maze reports `PAUSED` → `Enter_Paused()`:
    - `Maze_Pause()` and `Motor_Stop()`;
    - prints "TAM DUNG (nhac xe: …): dat lai o (x,y) mui huong …" over UART;
    - `Save_Map(FLASH_SAVE_LIFTED)`.
  - **Save points** (`Save_Map`): `Motor_Stop()` first; it exports the map, pose, phase, rounds and the HAS_PATH/EXPLORED flags, then prints "LUU FLASH (…) lan #n … -> OK". Saves happen only when stopped: at the goal and at the end of exploration, on a lift, on an error, and at the start of MODE 3. Never while driving.
  - **`STATE_PAUSED` → `STATE_RESUME`** needs `PAUSE_STILL_MS` (3 s since the user changed it on 2026-10-22; was 5 s) of continuous stillness:
    - every IR channel within max(25, 8%) of the snapshot;
    - wheels rolled ≤ 1 mm;
    - `lift_acc_dev` ≤ 4 mg;
    - |yaw rate| ≤ 2 °/s.

    Any violation restarts the 5 s. At the end `!robot_lifted` (the IMU set-down, about 1 s calm) must also hold. RESUME calls `Maze_Resume()` and returns to the interrupted state. **The user must put the robot back at the printed cell centre and heading.**
- **`Check_Robot_Picked_Up()`** (removed with the HSM on 2026-11-30: the IMU path is `FAULT_LIFTED`/`FAULT_CRASHED`, the encoder path is `MM_EncSlip_ISR` → `FAULT_ENC_SLIP`, both → `ST_PAUSE_SAVE`; the IR path was dropped and `MPU6500_ForceLifted` is no longer called) ran in the TIM9 ISR after `MPU6500_Tick()`. It counted 2 ms ticks; there is no `HAL_GetTick` in the ISR.
  1. **IMU** (primary, always on): `robot_lifted` from `Lift_Update`.
  2. **Encoder**, only in moving states: a wheel *faster* than its ramped reference by > `PICKUP_ENC_OVERSPEED_MMS` 120 for `PICKUP_ENC_MS` 30, when |ref| > 50, means it lost its load. Collisions and stuck wheels make it slower, so they don't trigger this.
  3. **IR**, only in moving states and with both wheels < 10 mm/s:
     - a strong wall (front ≥ 300 or side ≥ 170) was seen ≤ 300 ms before;
     - then all 4 eyes drop below the no-wall level (front < 130, side < 110) for 60 ms.

     It is not used while driving, because driving into an open area also drops all eyes.

  Secondary detections call `MPU6500_ForceLifted()`. That enters the same lifted state as the accelerometer (motion cancelled, motors locked, PB15 off); set-down is still confirmed by `Lift_Update`. The reason (`PICKUP_BY_*`) is printed. Both encoder and IR thresholds are untested on hardware; disable them with `PICKUP_ENC_ENABLE`/`PICKUP_IR_ENABLE`.
- **pid.c/mpu6500.c additions for this:**
  - `Motion_SetOrigin()` (= `Motion_Begin` without the gyro re-zero; `Motion_Begin` now calls it);
  - `Turn_Angle_Begin()` (`Turn_Angle` = Begin + `Motion_Wait`; a refused start now restores `heading_target`);
  - `Wall_Align_Begin()/Poll()` → `WALL_ALIGN_BUSY/OK/FAILED` (`Wall_Align` = Begin + loop);
  - `MPU6500_ZeroGyroZ_Start()/Poll()` → `GYRO_ZERO_RUNNING` or a HAL status (`MPU6500_ZeroGyroZ` = Start + loop);
  - `MPU6500_ForceLifted()`.

  The full-robot `wall_sim2` results (APPROACH/CLOSE/ENDWALL/HOLDWALL/CORRIDOR/CENTER) are identical before and after the refactor.
- **Sim** (`scratchpad/mm_sim`): the real `mode_manager.c` + `solving_maze.c` on real mazes, with mock motion, IMU and buzzer GPIO, a 1 ms loop, and `Check_Robot_Picked_Up` every 2 ms.
  - Buzzer (pre-rework measurement): 500 (UI) / 500-500-500 (goal). Window 3000 ms. Start 1500 ms after confirmation.
  - Full explore → MODE 2 → return flow correct on 29/30 competition mazes: speed run = true shortest path, back at (0,0) facing N, no crash. The 30th (`001-anomaly-test`, no path to centre) correctly ends in ERROR.
  - A lift mid-straight pauses instantly at the rounded cell, and the run resumes exactly 5.000 s after placement. A wheel roll of 3 mm or 50 ms of 8 mg vibration restarts the 5 s.
  - Encoder overspeed is detected in 30 ms, IR vanish while aligning in 60 ms. All runs then complete correctly.

**Flash map storage** (`flash_storage.c/.h`, 2026-10-15, user request: "sector 7, Magic_Word 0xA5A5B6B6, map + last X/Y, save when exploring reaches the goal and on errors, never continuously").
- **Linker:** `STM32F411CEUX_FLASH.ld` sets FLASH = 384K (sectors 0–6). Sector 7 (0x08060000–0x0807FFFF, 128 KB) is never part of the image:
  - flashing the `.elf` (CLI `-w`, IDE launch) erases only the program sectors and keeps the map;
  - "Full chip erase", `-e all` or an RDP regression wipes it;
  - code larger than 384 KB fails to link.
- **`FlashMapData`**, 280 B (word multiple, `_Static_assert`):
  - `magic_word` 0xA5A5B6B6, `version` 1, `record_size`, `sequence`;
  - `maze_map[256]` (byte x·16+y, same bits as RAM);
  - `last_x`/`last_y`/`last_heading`, `phase`, `rounds`, `reason` (`FLASH_SAVE_NEW/GOAL/EXPLORED/LIFTED/ERROR`), `flags` (`FLASH_MAP_HAS_PATH`/`EXPLORED`);
  - `checksum` (bitwise CRC-32 of everything before it).
- **Append log (wear leveling).** The sector holds 468 slots, written sequentially.
  - `Flash_SaveMap`: Unlock → (erase sector 7 only if no blank slot is left, or if `FLASH_ERASE_EVERY_SAVE` is 1) → program word by word into the next fully blank slot → Lock → flush the ART data cache (`DCEN` is on) → `memcmp` verify.
  - `Flash_LoadMap`: the first blank slot is found by first words. Then it walks back to the last record with a valid magic/version/size/CRC, usually 1 CRC.
  - A power loss mid-write leaves an invalid slot: load falls back to the previous record and the next save skips past it. Erase-before-write would lose both copies.
  - `Flash_EraseMap` wipes the sector.
- **Stalls:** the F411 has a single bank, so programming (a few ms per record) and erasing (about 1–2 s, only when full) stall instruction fetch and delay every IRQ, including the PID tick and SysTick. Callers therefore `Motor_Stop()` first and only save when the robot is stationary.
- `Maze_ExportMap`/`Maze_ImportMap`: the import rejects maps whose boundary is not known wall or whose two sides of an edge disagree. Also added: `Maze_StartContinue`, `Maze_IsExplored`, and `MAZE_STATE_CHECKPOINT` + `Maze_CheckpointDone`. `MAZE_STATE_CHECKPOINT` is appended (enum 10); `maze_viewer.py` knows it.
- **Sim** (`scratchpad/mm_sim/sim2.c`): the real `flash_storage.c` + `mode_manager.c` + `solving_maze.c` against a Flash mock (erase = 0xFF, programming only clears bits and fails on a non-blank word, optional power cut after N words), with power cycles (RAM cleared, Flash kept).
  - 1000 saves → 2 erases, 0 read/write errors.
  - A power cut mid-write → the previous record loads; the next save skips the broken slot.
  - Cover-count UI (scenario `ui`, empty Flash):
    - 1 cover → 1 beep, then rejected with 3 × 500 beeps, robot still;
    - 2 slow covers (2 s apart, the 2nd during the window) → 2 beeps, rejected;
    - 4 fast covers (250 ms period) → 4 beeps, rejected;
    - 3 fast covers → 3 beeps + 1500 ms → MODE 3 explores.
  - `full`: 3 covers → MODE 3 explored (flags HAS_PATH | EXPLORED) → power cycle → 2 covers → fast run = true shortest path, home → power cycle → 1 cover on the complete map → MODE 1 runs (goal and back) → erase Flash → 2 covers and 1 cover are both rejected.
  - `partial`: MODE 3 lifted after 10 cells → power cycle → 2 covers rejected ("map do") → 1 cover continues and finishes → 2 covers → correct fast run.
  - 120 competition mazes: 266/270 runs correct (`ui`/`full`/`partial` on the first 30, `full`/`partial` on the next 90), 0 Flash faults. The two failures are `001.txt` and `001-anomaly-test.txt` in `full`/`partial`. The harness's own BFS also finds no path to the goal there; the firmware correctly errors and rejects MODE 2.

**Lift detection** (2026-10-10, user request; reworked 2026-10-22, see below) is automatic. It runs in `Lift_Update()` at the end of `MPU6500_Process_Data`, in the I2C ISR. Thresholds are the `LIFT_*` defines in `mpu6500.h`.
- **Lifted** when any condition holds **continuously** for `LIFT_CONFIRM_S` (**200 ms** since 2026-10-22; it was 20 ms):
  - tilt > `LIFT_TILT_DEG` (20°). Tilt is the angle between the accel vector, low-passed with `LIFT_TILT_TAU_S` (0.2 s), and `lift_ref`, the accel direction captured while resting on the floor.
  - |vertical velocity| > `LIFT_VZ_MS` (0.12 m/s). This is the leaky integral (τ `LIFT_VZ_TAU_S`) of the accel component along `lift_ref` minus its rest magnitude. A vertical jolt > `LIFT_VZ_SHOCK_G` (0.5 g) zeroes vz for `LIFT_VZ_SHOCK_S` (0.1 s): a hand never accelerates the robot that hard, but a floor seam or a collision does.
  - tilt rate `lift_tilt_rate_dps` > `LIFT_TILT_RATE_DPS` (30 °/s). It is |ω·e1| + |ω·e2|, where e1/e2 are horizontal axes built from `lift_ref` (`Lift_SetBasis`), not the chip axes. It only counts while the rate about the vertical (ω·`lift_ref`) is < `LIFT_TILT_RATE_YAW_DPS` (80 °/s). Without this gate, a 300 °/s in-place turn leaks 50–80 °/s into the tilt rate, either from a ~10° chip tilt or from a `lift_ref` skewed by accel offsets; in the sim it reached 82 °/s.
- **Lock** (`Lift_Lock(state)`, shared by lift, crash and `MPU6500_ForceLifted`): sets `robot_lifted` and `imu_state` (`IMU_STATE_PICKED_UP` / `IMU_STATE_CRASHED`; `IMU_STATE_NORMAL` after set-down; boot without a good calibration = PICKED_UP), turns PB15 off. Before 2026-11-30 it also called `Motion_OnLifted()`, which cancels the motion (the waiting function returns 0 with `MOTION_LIFTED`, "HUY: xe bi nhac len"), disables the PID and brakes. Now the HSM reacts to `FAULT_LIFTED`/`FAULT_CRASHED` (→ `ST_PAUSE_SAVE`, brake), and in the test build the `robot_lifted` edge detector in `Motor_Speed_Control` calls `Motion_OnLifted`. The lock itself only happens while `lift_detect_enable` (lift) or `collision_detect_enable` (crash) is set from the HSM features.
- **Collision detection** is the module `collision.c/.h` (2026-10-25, user spec "phát hiện va chạm bằng MPU6500"). It replaced the 2026-10-22 jerk detector `Crash_Update`/`CRASH_*`.
  - `Lift_Update` calls `Collision_Update(a_g, lift_e1, lift_e2, dt, armed)` on each existing IMU sample. armed = on the floor + gravity basis known + `motor_pid_enable`. On a confirmed event → `Lift_Lock(IMU_STATE_CRASHED)`.
  - Per sample: median of 3 per axis. Dynamic accel = sample − baseline (`COLLISION_BASE_TAU_S` 0.5 s low-pass), projected on the horizontal gravity basis. Then D = |dynamic|, J = |change over 10 ms|, DV = |Σ dynamic·dt over the 40 ms window|.
  - Event when the window has ≥ `COLLISION_CONFIRM_SAMPLES` with D ≥ `COLLISION_THRESHOLD_G`, a J ≥ `COLLISION_JERK_THRESHOLD_G`, and DV ≥ `COLLISION_DV_THRESHOLD_MS`. One threshold set for frontal and side hits.
  - One event per hit: `COLLISION_COOLDOWN_MS`, plus a full window with D < `COLLISION_QUIET_G`, before it re-arms.
  - Sets `collision_detected` (`Collision_Detected`/`GetEvent`/`Clear`). `Enter_Paused` prints "VA CHAM #n: D … J … DV …" and clears it. The Mode Manager then pauses with "TAM DUNG (VA CHAM)" and resumes after `PAUSE_STILL_MS`, as before.
  - Calibration logs: `print_collision()` (peaks since the last line) and `Collision_LogPrint()` (150-sample waveform from the first D ≥ quiet while armed). `COLLISION_ENABLE 0` logs without stopping.
  - Defaults (0.6 g / 0.3 g / 0.12 m/s / 3 of 20 samples / 500 ms / 0.3 g) are **not validated on hardware**.
  - Unit test `scratchpad/collision/coll_test.c`: all 12 cases pass.
  - `wall_sim2` IMU model:
    - 0 events in drive/turn/curve/seam/spike/lift. Normal peaks: D 0.60 g (2 mm seam @500), J 0.82 g, DV 0.10 m/s from commanded accel, so the DV margin is small.
    - Frontal hits detected from 300 mm/s, and at 150–200 mm/s only with short contact. Glancing hits detected at 500 mm/s but **not at 300**.
- **The straight-heading abort is gone** (2026-10-25, user: "after continuous turning the robot reports an error, remove the 30° straight case"). `Motion_Update` skips the `motion_abort_deg` check in `MOTION_STRAIGHT`. Turns (|deg| + 30) and curves (30) keep it. A wrong `YAW_SIGN` therefore no longer stops a straight; only its timeout does.
- **Accel range is ±8 g since 2026-10-22** (`ACCEL_FS_CFG` 0x10, `ACCEL_LSB_PER_G` 4096; every conversion uses the define). With the chip upside down, Z rests at −1.17 g, so ±2 g left only 0.83 g of headroom. Seam jolts were clipped one-sided inside the chip, before the DLPF, which biased vz. In the sim that caused false lifts at 0.3–2 mm seams. The 0.5 g shock gate can't see it, because the 20 Hz DLPF output stays below 0.5 g.
- **Spec items deliberately not taken** (the user's 2026-10-22 spec):
  - fixed az windows such as |az − 16384| > 5500 and 14500 < az < 18200. With this chip, az rests at −1.17 g, so the robot would be "lifted" forever and could never resume;
  - gyro thresholds in ±250 °/s LSB;
  - the gyro-only pickup rule. It is replaced by the gated tilt rate described above.

  Resume uses the existing set-down conditions plus the Mode Manager's `PAUSE_STILL_MS` (the user set it to 3000), which already restart on any disturbance.
- **IMU sim** (`scratchpad/wall_sim2`, `MODE=IMU SC=drive|seam|spike|crash|glance|lift`).
  - Model: a 3-axis accel from the real wheel motion; the board's rest reading (0.16, 0.15, −1.17) g as offsets; clipping at the configured range; a 2-pole 20 Hz DLPF; driving vibration from the hardware std (Ax 51 / Ay 30 / Az 25 mg, Gx 2.4 / Gy 8.6 / Gz 6 °/s at 250 mm/s, scaled with speed).
  - Optional gyro coupling (`TILT=1`, a 10° tilted chip) and cosine floor seams every 180 mm (`SEAMD` depth, 6 mm long, chip 20 mm above the pitch axis).
  - Built with `mpu_wrap.c`, which `#include`s the real `mpu6500.c` to read the statics; `simold.exe` is the pre-change `mpu6500.c`.
  - Results:
    - Drive and turns at 300/500 mm/s, with or without `TILT`: no false lift or crash; the condition held ≤ 18 ms; planar ≤ 0.46 g, gz jerk ≤ 60 °/s.
    - Seams 0.3/0.5/1/2 mm at 300 and 500 mm/s: new 0/8 false lifts (held ≤ 34 ms); old 6/8. With ±2 g and only the 200 ms rule, 1 mm @300 and 0.5–1 mm @500 still false-lifted.
    - Seam planar jerk reached 0.89 g at 2 mm.
    - A single-sample spike (ax +20000 LSB, gz +2000 LSB): no crash.
    - Lift with tilt: detected at 202 ms (old ~90 ms); level lift at 270 ms; a slow level lift (0.05 g) is not detected, by either version. The robot unlocks 1.4 s after release.
  - Crash with the user's thresholds:
    - frontal at 150/300/500 mm/s with 10 ms contact gave planar 0.51/1.02/1.69 g, so only 500 mm/s was detected;
    - with 20 ms contact: 0.34/0.69/1.13 g;
    - glancing (30% Δv, yaw kick 80–300 °/s) gave planar 0.55 g with gz jerk 96–310 °/s, so it is not detected (the planar part is too small).

    At maze speeds these thresholds will likely rarely fire; tune them on hardware.
  - The 15 earlier wall scenarios are unchanged. `mm_sim` scenario `crash` paused with "TAM DUNG (VA CHAM)", resumed 3.3 s later and finished exploring; 120/120 across 30 mazes × (crash/ui/full/partial).
- While lifted, three guards keep the motors off in the test build:
  - `Motor_SetPWM` forces 0;
  - `Motor_SetSpeed` calls `Motor_Stop` and returns;
  - `Motion_Start` refuses.

  As a safety net, `Motor_Speed_Control` re-runs `Motion_OnLifted` if the main thread re-enabled something. In the HSM build the PAUSED states run `Motion_BrakeHold()` every tick instead.
- **Set down** needs every sample to be calm for `LIFT_PLACE_S` (1 s), restarting on any non-calm sample:
  - |gyro| < 2 °/s on all axes;
  - `gz_dev` < `STILL_DEV_DPS`;
  - accel vibration `lift_acc_dev` < `LIFT_PLACE_ACC_DEV_G` (4 mg; a hand always trembles more);
  - wheels still;
  - tilt < 10°.

  It then applies the same Gz std and half-drift checks as calibration.
- **Untrusted offsets** (`gyro_offsets_ok` = 0, 2026-10-24 fix). The flag is 1 only when the offsets came from a truly still measurement: `MPU6500_Calibrate` returned HAL_OK, or a set-down succeeded.
  - `MPU6500_Calibrate` keeps the last attempt's means even when it fails, so a robot being turned at power-on gets offsets several °/s off.
  - Bug: the |gyro| < 2 °/s check uses offset-corrected rates. X/Y offsets never self-correct, and the Z bias tracking only works below 5 °/s. So an X/Y error above 2 °/s, or a Z error above 5 °/s, meant the robot could never be "set down". Motors stayed locked forever and `STATE_START` waited forever with no message.
  - Fix: while the flag is 0, the per-sample |gyro| check is skipped. Instead the end-of-window check also requires X and Y noise below `GYRO_CAL_MAX_STD_DPS` (`place_gxy2`), the same criteria as the boot calibration.
  - Sim (`scratchpad/bootcal`: real `MPU6500_Setup` against an I2C mock that adds a rotation rate during calibration, then the wall_sim2 IMU model at rest). Offset errors of X 4 / Y −3 / Z 8 / (6, 5, −10) °/s: the old code stayed locked for 10 s, `Move_Straight` returned 0. The new code unlocked after 1.5–1.9 s with offsets back to ~0 and drove normally.
  - Held in a trembling hand for 10 s: 0 ms of false set-down in both versions.
  - The 15 wall scenarios plus 7 IMU and 2 CAL scenarios are identical (with the flag forced to 1, because those harness modes set the offsets directly).
- On success:
  - gyro offsets for all 3 axes are set from the window means, and `gyro_offsets_ok` = 1;
  - `lift_ref` is refreshed;
  - `yaw_angle` = 0, so the initial angle is the angle at set-down;
  - PB15 turns on;
  - `Motion_OnPlaced()` sets `heading_target` and resets the odometry origin (test build; in the HSM build `ST_PAUSE_RESUMING` calls `Motion_SetOriginISR()`).
- Interrupted motions do not resume by themselves. The HSM pauses an interrupted maze run and resumes it after the robot is put back and stays still for `PAUSE_STILL_MS` (3 s) (see "HSM" and "Mode Manager + Safety").
- **Sim** (`scratchpad/lift_sim`): the real code, a 3-axis IMU with the board's (0.16, 0.15, −1.17) g rest reading modelled both as accel offsets and as a ~10° chip tilt, driving vibration, centripetal force at 35 mm from the axle, and hand tremor.
  - No false lift during driving at 350 mm/s, 180° turns, a hard brake from 350, hitting a wall at 300, hold mode with hand rotation on the floor, or a 4 s spin. Worst cases were tilt 6.7° and |vz| 0.054 m/s.
  - A lift is detected in 70–110 ms.
  - The LED comes on 1.5–2.0 s after release, yaw is 0, and the next straight follows the set-down heading.
  - Holding the robot still in hand (6 mg / 1 °/s tremor) stays "lifted".
  - Limitation: a perfectly level lift slower than about 5 cm/s (peak velocity under 0.12 m/s) isn't detected. Lower `LIFT_VZ_MS` only after checking the `vz` column while driving on hardware.

`Gyro_Spin_Calibrate(turns)` calibrates gyro sensitivity automatically. It runs after a UART key press and reports over UART. The front IR sensors use a wall as the reference:
1. It re-zeros the gyro, then spins left at a constant `SPIN_CAL_DPS` (150 °/s) for (turns + 1) × 360 + 180°, using `Motor_SetSpeed(-v, v)` directly, not the turn profile.
2. While spinning, the ISR records a `SpinRec` every `SPIN_CAL_DECIM` × 2 ms into a 36 KB buffer (`SPIN_CAL_MAX` = 3000). Each record holds the heading (old scale), dR − dL, and FL + FR from `adc_value`.
3. The polarity is auto-detected: the wall reading may rise or fall as it gets closer.
4. Each wall peak is located by the centroid of the smoothed signal above 70%. The first is found in [h0 + 90, h0 + 450); later ones are chained at +360 ± `SPIN_CAL_WINDOW_DEG`. Contrast must be at least `SPIN_CAL_MIN_CONTRAST`.
5. The scale factor is turns·360 / (gyro angle between the first and last peak). It is applied to `yaw_scale` immediately; the user must copy the printed value into `YAW_SCALE`. Effective track width = Δ(dR − dL) / (turns·2π).
6. The robot then turns back to its start orientation.

Inertia doesn't matter, because only peak positions taken during the steady spin are used. Simulated: a 3% gyro error is measured as 3.02%, track width 80.0 mm vs 80 true, and the final orientation is 0.2° off; inverted IR polarity also works; with no wall it fails cleanly and keeps the old scale.

`Rectangle_Test(length, width)` drives 4 sides with a right turn after each, then `CDC_WaitHost()` and prints a per-segment report: target vs achieved, final heading error, max deviation or overshoot, time, and result. It ends with the odometry end position.

The blocking calls are split into `Motion_Start` (non-blocking start) and `Motion_Wait(timeout)`.

Dead code removed on 2026-10-14 (user request; still in commit `e811747` on `main`):
- mpu6500: the MPU6050-style globals `Accel_*_RAW`/`Gyro_*_RAW`/`Ax..Gz`, blocking `MPU6500_Read_All`, `I2C_ScanAndPrint_CDC` and `MPU6500_YawWrapped`. `MPU6500_Init` now uses the `REG_*` defines instead of literals.
- adc: the raw getters `IR_FrontLeft`/`IR_FrontRight`/`IR_FrontLeftSaturated`/`IR_Left`/`IR_Right`. Only the `_Filt` versions were used.
- pid: `Robot_WaitPlaced` and the unused average defines `WHEEL_DIAMETER`/`MM_PER_COUNT`.
- The test and print tools were deliberately kept: `PID_Test`, `MPU6500_Test`, `Rectangle_Test`, `Straight_Test`, `Gyro_Spin_Calibrate`, `print_*`, `Maze_PrintMap`. So were the API pairs `Turn_Left`/`Turn_Right` and `Maze_GetPhase`/`Maze_GetStats`. With `--gc-sections` they cost no flash or RAM until main calls them.

Removed test tools (2026-10-09, they are in git commit `cbc3493` on branch `TEST_PID` if needed again):
- `Straight_Log_UART`: live gyro vs encoder log over Bluetooth;
- `Straight_IMU_Test`: 54 KB RAM recording of raw IMU and encoders, per-phase noise, Goertzel spectrum, DWT interrupt timing;
- `Heading_PID_Test`: ±5° heading steps, with gains received over Bluetooth via `UART_ReadLine`.

Their hardware results are recorded under Gotchas.

**Encoder mode and input filter (user change in CubeMX, 2026-12-01):** both timers are `TIM_ENCODERMODE_TI12` (all edges of A and B, so `ENCODER_CPR` 140; see "New motor"). Filters: TIM2 (right) `IC1Filter`/`IC2Filter` 5/5, TIM3 (left) 5/**0**. Channel B of the left encoder (PB5) is unfiltered, and PB3 (UART RX) is the pin next to PB4/PB5; the old interference test (TI1, old motor) measured 0 pulses while UART was active. Setting TIM3 `IC2Filter` 5 too would make the two wheels match. Filter 5 is 8 samples at 30 MHz (~0.27 µs); counts are ≥ ~170 µs apart even at the ~3800 mm/s no-load top speed (5800 counts/s).

**Back-wall squaring, `Back_Align`** (2026-11-30, user: "a new feature that backs into the rear wall to square the body mechanically and correct encoder and gyro error").
- **ISR, new `MOTION_BACK` (`Back_Update`):**
  - `BA_APPROACH`: reverse at `BACK_APPROACH_MMS` 80 with the heading PD. Contact = one wheel without an encoder count for `BACK_STALL_MS` 40 (at 80 mm/s a count comes every 16 ms) after > 3 mm.
  - `BA_PUSH`: `motor_pid_enable` = 0 and open-loop `Motor_SetPWM(−BACK_PUSH_DUTY 800)` on both wheels. The free wheel keeps reversing until both rear corners touch. Ends after 150–600 ms, once both wheels have had no count for 60 ms and |gyro| < 3 °/s.
  - `BA_SETTLE`: brake for 80 ms.
  - Reversing more than `BACK_MAX_MM` (`BACK_FWD_MM` + 40) gives the new result `MOTION_NO_WALL`.
  - Approach at 80 mm/s keeps the lost velocity < `COLLISION_DV_THRESHOLD_MS` 0.12, so collision.c does not fire; during the push the PID is off, so it is disarmed.
- **Main thread, `Back_Align_Begin/Poll` (`BP_*`), `Back_Align()` blocking, `Back_Align_Abort()`:**
  - Snap the heading only if the push rotation and the gyro error are both ≤ `BACK_MAX_ROT_DEG` 15: `yaw_angle = (ba_href + BACK_HEADING_OFFSET_DEG)/yaw_scale`, `heading_target = ba_href`, with IRQs off.
  - Re-zero the gyro while pressed (`BACK_REZERO_GYRO`).
  - Then `Move_Straight_Begin(BACK_FWD_MM)` to the cell centre: 90 − `BACK_WALL_HALF_MM` 6 − `BACK_AXLE_TO_TAIL_MM` 30 = 54.
  - No wall: drive back to the start, FAILED. Overall `BACK_ALIGN_TIMEOUT_MS` 8 s.
  - `Back_Align_Info()`: contact distance, position error before squaring, gyro error corrected, push rotation, push ms, first wheel, gyro bias old/new.
- **`Back_Align_Test(runs)`** (test 9, same St machinery, `main.c` ran `Back_Align_Test(6)`, now commented out):
  - Each run waits for a left-IR cover. Run 3k+1 adds ±`BACK_TEST_YAW_DEG` 4 to `yaw_angle`, so the heading hold rotates the robot physically; run 3k+2 drives `BACK_TEST_POS_MM` 15 forward first.
  - `ST_SUM` gives repeatability, and `BACK_AXLE_TO_TAIL_MM` = 30 − pos_err if run 1 was placed exactly at the cell centre.
- **Maze:** `MAZE_BACK_ALIGN_ON_UTURN` (`solving_maze.h`, **1 since 2026-11-30**, was 0). After an in-place U-turn with a known wall behind, the solver goes to `MAZE_STATE_BACK_ALIGN` (appended = 11, `State_BackAlign`), then `DECIDE_PATH`, even on failure. `Maze_Pause` aborts it. `maze_viewer.py` knows the state. Compiled with 1 and 0, both 0 warnings; not simulated in a maze.
- **Sim** (`scratchpad/charsim`, `BW=axle-to-wall mm,angle BT=runs TAIL=mm`): pose and rear corners (−tail, ±40); a wheel is blocked from reversing while its corner is at the wall; a virtual hand covers the left eye every 3 s.
  - Placements 3° and −5° crooked: gyro error measured −3.00 / +4.98°. Injected ±4°: measured within 0.06°.
  - Contact distance repeatable to 0.7–0.9 mm. After each align the true heading is within 0.16° of the wall normal and the axle 0.6 mm from the centre.
  - No wall: reverses 94 mm, returns to within 0.5 mm, FAILED.
  - Note: `BW` is axle → wall face (84 at the cell centre). A first run with 54 meant "placed 30 mm off" and was measured as −29.2 mm.
- **Not run on hardware.** Must be measured: `BACK_AXLE_TO_TAIL_MM` (which end the axle is 30 mm from is unknown), whether the tail is flat and square (else `BACK_HEADING_OFFSET_DEG`), and `BACK_PUSH_DUTY` (enough to rotate the body without wheel spin). Stick-slip at 80 mm/s on the heavy floor load could fake a stall: check the contact distances in run 1.

**Finish beep** (2026-11-30, user: "does the test end with just one beep?"). All four St tests (Straight/Curve/Back_Align/Gyro_Wall) end through `St_Finish()`: `Motor_Stop`, `st_done`, one long `ST_DONE_BEEP_MS` 1500 beep, then `St_DumpAll` (waits for the PC). Before, the last sound was the same 0.3 s beep that ends every run. Re-dumps from `Straight_Test_Poll` do not beep.

**One-wall gyro test + pivot squaring** (2026-11-30, user: "backing up has no force to square; one wall only; use physical alignment so the MPU6500 can be sampled for error analysis").
- **Pivot squaring** replaces the both-wheel open-loop push in `Back_Update`. A differential robot can only rotate about a point on its axle, so pushing both wheels forced the touching side's tyre to slide sideways.
  - Contact still means one wheel without counts for `BACK_STALL_MS`, but only after BOTH wheels have reversed `BACK_MIN_MOVE_MM` 2, so a wheel stuck at start is not a contact.
  - `BA_PIVOT`: the stalled wheel gets target 0 (brake), the other reverses at `BACK_PIVOT_MMS` 40 under the speed PID, so the PWM grows as needed. The body pivots about the stopped wheel and the tail corner slides along the wall.
  - It ends when that wheel too has no counts for `BACK_SQUARE_MS` 60 (after ≥ 50 ms). Then `BA_PUSH` squeezes for `BACK_SQUEEZE_MS` 150 at `BACK_PUSH_DUTY` 700, and `BA_SETTLE` follows.
  - Failure: more than `BACK_PIVOT_MAX_DEG` 25 or `BACK_PIVOT_MAX_MS` 2500 gives `MOTION_WALL_FAIL`.
  - **Stronger version, same day** (user: "push force against the wall is too weak, the robot cannot square itself"). The PID pivot at 40 mm/s raised PWM only ~180/s (Ki ~4.4).
    - Now the pivot is open-loop with `motor_pid_enable` 0: the free wheel gets −PWM ramping `BACK_PIVOT_PWM0` 700 → `BACK_PIVOT_PWM_MAX` 1800 at `BACK_PIVOT_PWM_RATE` 3000/s; the touching wheel gets −`BACK_HOLD_PWM` 300.
    - Squared = gyro < `BACK_SQUARE_DPS` 3 for `BACK_STILL_MS` 100 (after ≥ 100 ms), and either the free wheel has rolled and then lost counts for 60 ms, or PWM is at max.
    - The squeeze is `BACK_PUSH_DUTY` 1400 for `BACK_SQUEEZE_MS` 300. `BACK_PIVOT_MMS` is gone; `BackAlignInfo.pivot_pwm` reports the PWM reached.
    - Sim: 4–7° pivots took 0.18–0.22 s at PWM ~1230–1360; an already-square start ramped to 1800 then squeezed; Gyro_Wall_Test 2 % still gave YAW_SCALE 0.98043.
    - Too much force could pitch the nose up or trip lift detection: lower `BACK_PUSH_DUTY` / `BACK_PIVOT_PWM_MAX` then.
  - **Long both-wheel push, same day — current** (user: "if the robot is crooked and only one side touches, it stops by itself and does not push any more; make the both-wheel push against the wall longer"). The open-loop pivot ended as soon as the free wheel rolled a little and then stalled on floor friction with the gyro still, and squeezed only 300 ms, so the robot stayed crooked.
    - `BA_PIVOT` is removed. Any contact goes to `BA_PUSH`: both wheels open-loop backward, ramping `BACK_PUSH_PWM0` 700 → `BACK_PUSH_DUTY` 1400 at `BACK_PUSH_RATE` 3000/s. The side not touching first gets `BACK_PUSH_EXTRA` 400 more, capped at `BACK_PUSH_PWM_MAX` 1800.
    - The push lasts at least `BACK_PUSH_MIN_MS` 1200 and then ends once the gyro has been < 3 °/s for `BACK_STILL_MS` 150; at most `BACK_PUSH_MAX_MS` 2500. More than 25° of rotation during the push gives `MOTION_WALL_FAIL`.
    - No early exit on a wheel stall. `push_ms`/`pivot_ms` hold the push time, `pivot_pwm` the PWM, `pivot_enc_deg` the encoder rotation during the push.
    - Sim: every push 1200 ms; a 5° crooked start gave +5.01° measured with 4.95° encoder rotation; injected +4° gave +3.93°; Gyro_Wall_Test 2 % gave YAW_SCALE 0.98041 (exact 0.98039).
    - **Extra force only at the start** (2026-11-30, after the first hardware `Gyro_Wall_Test`, where 3 of 18 squarings twisted the body +9.8 / −3.4 / +8.0° while the gyro had been right). `BACK_PUSH_EXTRA` now applies only for the first `BACK_PUSH_EXTRA_MS` 400 ms; after that both wheels push equally, so a one-sided force can no longer rotate the robot off square once both tail corners touch. Sim: 5° / −8° crooked starts still measured −5.02° / +8.10°. Whether it fixes the hardware twists is not verified; a tail that is not flat would give the same symptom.
    - `ST_BAD_ROT_DEG` 2.5: in the `Curve_Test` and `Gyro_Wall_Test` tables, a run whose body rotated more than this during the push is marked "CAN NGHI LOI (loai)" and left out of the means and the YAW_SCALE suggestion.
    - **False contacts** (2026-11-30, second hardware `Curve_Test`). 4 of 10 back-aligns registered a contact after only 10–34 mm of reversing (`pos_err` −20…−44 mm). Starting from rest on the floor, a wheel runs at 33–66 mm/s for the first ~160 ms, so ~40 ms between counts, which equals `BACK_STALL_MS`. The open-loop push then drove the robot backwards with no wall behind it (log: right wheel −489 mm/s, −165 dps), and it hit the wall twisted. That is where the 4.8 / 5.8 / 14° twists came from.
      - Fix, layer 1: contact counts only once both filtered wheel speeds have reached `BACK_ARM_FRAC` 0.75 × `BACK_APPROACH_MMS`, or after `BACK_ARM_MS` 400 ms of approach (a robot starting at the wall never reaches speed).
      - Fix, layer 2: in `BA_PUSH`, if **both** wheels reverse more than `BACK_FALSE_MM` 4 mm since contact, the contact was false. It goes back to `BA_APPROACH` with the PID on. On a real wall the touching side's wheel barely rolls, because the body pivots about the tail corner. More than `BACK_FALSE_MAX` 3 false contacts → `MOTION_WALL_FAIL`.
      - `BackAlignInfo.false_contacts` is new; the summaries print "CHAM GIA n lan".
    - Sim `FAKESTALL=1` (`sim_yawf.c`) freezes the left count for 60 ms once per approach, after 3 mm. The old firmware reproduces the hardware (pos_err −49 mm, 18° twist, then timeouts). The new one detects 4/4 and ends identical to the no-stall run. Back_Align_Test ±5/−8° and Gyro_Wall_Test pass with and without the stall.
    - Sim caveat: with ROT 0.3 **and** YAWF 650 together, the push no longer squares a −8° start (measures +0.3° instead of +8°). The old firmware does the same, and either effect alone squares fine. Treat it as an artefact of the crude rotational-stiction + wall-contact model, not of the firmware.
  - `BackAlignInfo` gains `pivot_ms` and `pivot_enc_deg` (the encoder angle of the pivot; the gyro angle is `push_rot_deg`). `BACK_PUSH_MIN/MAX_MS` and `BACK_SQUARE_DPS` are gone.
- **`Gyro_Wall_Test(reps)`** (test 10; `main.c` ran `Gyro_Wall_Test(3)` once on hardware, now commented out again for `Curve_Test(0, 2, 0, 5)`).
  - Tail on the wall, 2 beeps, cover the left eye. Reference: forward 30 + `Back_Align`.
  - `St_GyroStatic`: `GW_STATIC_MS` 10 s of raw `imu_raw[6]` on each new IMU sample. It gives the residual offset in heading units (`yaw_scale·YAW_SIGN·(mean − gyro_z_offset)/16.4`), noise and the half-to-half drift.
  - Then, per repetition and per rate in `GW_RATES` {180, 360, 540}, left and right: forward `GW_SPIN_FWD_MM` 70, `Turn_Angle(±360·GW_TURNS)` at the new runtime `turn_speed_dps`, reverse 70, `Back_Align`. The true heading is the reference + 360·n, so `gyro_err_deg` is the gyro's error over exactly 360·n.
  - Table per rate: ε = (g_R − g_L)/(720 n) and drift = (g_L + g_R)/2 per run time, plus the spread of ε across rates (linearity). YAW_SCALE = yaw_scale/(1 − ε); Curve_Test now uses the same exact form, replacing the linear (1 + ε).
  - St dump: `#CH_BEGIN,10`, params RATE_DPS/TURNS/REP/GYRO_ERR_DEG/PUSH_ROT_DEG/PIVOT_ENC_DEG/BIAS_RES_DPS/NOISE_DPS; the report tool names the runs.
- **Sim** (`GW=reps BW=30,0 GYRO_K=k`):
  - k 1.0: per-turn errors ≤ 0.05°, YAW_SCALE 1.00003.
  - k 1.02: gyro read ×1.0199–1.0202 at all rates, std ≤ 0.056°, YAW_SCALE 0.98037 (exact 0.98039).
  - Pivot squaring took 5–7° each time. Back_Align_Test with a 5° crooked start measured 4.96°. Curve_Test still runs and gives 0.98081 (less exact than the spin test).
- **First hardware run (2026-11-30 14:24, `tools/logs/char_20261130_142451.txt`):**
  - Static: residual offset +0.004 °/s, noise 0.063 °/s.
  - 15 good runs: left mean −0.68°, right +0.50° per 360°, so ε ≈ +0.0016 and **YAW_SCALE ≈ 1.0016 ± 0.0005** (gyro reads ~0.16 % low). The firmware's own suggestion (1.0033) included 3 twisted squarings (push rotation +9.8 / −3.4 / +8.0°); the new exclusion above leaves them out.
  - 180 °/s spins sometimes took 7–8.5 s; the log filled up (runs 17–19 have no samples).
  - YAW_SCALE is still 1.0 in `pid.h`: `Curve_Test` is run next as a cross-check before applying it.

**Grip and curve-accuracy test** (2026-11-30, user: "set up a test that measures grip and accuracy in smooth curves"). `Curve_Test(dir, cells, grip_runs, curve_runs)` in `pid.c` uses the same RAM-log/USB machinery as `Straight_Test`. `main.c` ran `Curve_Test(1, 2, 6, 4)` + `Curve_Test_Poll()` (now `Curve_Test(0, 2, 0, 5)` is the active test, see Part B below), with the `Straight_Test` lines commented out.
- **Shared machinery** (`St_*`, tests 6/7/8):
  - Runs are an `StRun` table (`ST_MAX_RUNS` 16) with a per-run test id, kind, decimation (`decim`) and params.
  - `St_Rec` logs into `spin_rec` plus, for `Curve_Test`, `ch_log` of `motor_char.c` via `Motor_Char_BorrowBuffer` (4650 samples total).
  - The segment is `st_seg`, or for curves `St_CurvePhase()`: 1 approach, 2 arc, 3 exit/after.
  - `herr` is logged in 0.1° steps (`ST_HERR_DEG`, `#CH_PARAM,HERR_DEG`). The old 0.05 is the script default for earlier logs.
  - New flag `ST_F_DRAMP` (0x10): the steering (differential) ramp was clipped at `MAX_ACCEL_MMS2`.
- **Part A, grip:**
  - 2 in-place spins (±`CURVE_TEST_SPIN_DPS` 400) give the chip-offset vector C = mean(A_spin / r_spin²) in chip axes (`St_SpinCal`; |C| = mm from the axle midpoint).
  - Then `grip_runs` steady circles, R `CURVE_TEST_GRIP_R_MM` 90, a = 1500 + k·1000 mm/s². Speed is ramped in the main thread at `CURVE_TEST_RAMP_MMS2` 1000 with a constant wheel ratio; the steady part runs until the gyro has turned 360°. Logged at `CURVE_TEST_GRIP_DECIM` 6 (12 ms).
  - On the steady part, |A − r²·C| (accelerometer at the axle centre) is compared with u·r_gyro (`St_GripStats`). imu/calc < 0.85 is reported as lateral slip; gyro/encoder moving > 5 % from the first level is reported as longitudinal slip.
  - The table suggests `CURVE_A_LAT_MAX_MMS2` ≤ 0.7 × the highest level that still held.
  - Kinematics: lateral sliding does not change r = (vR − vL)/b, so only the accelerometer sees it.
- **Part B, curve accuracy — reworked 2026-11-30** (user: "tail against the wall, drive a square with the curve function 5 times, return, read the numbers, back into the wall, read again, left then right, send over USB"). The k-sweep described below is replaced:
  - `Curve_Test(dir, cells, grip_runs, laps)`: dir 0 = left then right, ±1 one side. Per side: wait for a left-IR cover, `Motion_Begin`, `Move_Straight(CURVE_TEST_SQ_PRE_MM 30)`, then `Back_Align` as the reference (robot square and at cell centre A).
  - `St_SquareLaps` drives `laps` continuous laps of a square of side cells·180 with corners at cell centres and A as one corner, so the back wall is the outer wall of corner cell A, as in a maze. It uses `Move_Straight_Begin` + `Move_Straight_ChainTurn` and re-chains on every `Motion_CurveExits()` change: 4 turns per lap, no stops. After the last turn it drives `exit_final` (S/2 if it can brake, else S) to P.
  - Then the "believed" pose is read (odometry in the start frame, target − gyro, IR averages). It reverses `exit_final` to A, reads again, and `Back_Align` gives the TRUE accumulated error: `gyro_err_deg` and `pos_err_mm`; lateral error is not observable.
  - Settings: `CURVE_TEST_SQ_K` 1.0, logged at `CURVE_TEST_SQ_DECIM` 15 (30 ms). `StSquare` lives in `StRun.sq`.
  - The table derives the gyro scale from the opposite-sign errors: ε = (g_R − g_L)/(720·laps), suggested YAW_SCALE = yaw_scale·(1 + ε). The common part (g_L + g_R)/2 is drift or tail offset.
  - Report tool: test 8 is "hình vuông", chart 12 is the encoder-odometry square versus the ideal chained path.
  - Sim (`BW=30,0 CT=0,2,0,5`): correct gyro → true heading error +0.02/+0.01° and along −1.0/−0.4 mm after 20 turns. `GYRO_K` 1.003 → +5.42/−5.50°, suggested YAW_SCALE 0.99697 (exact 0.99701).
- **Fix 2026-11-30** (user: "the test only drives one segment and stops"). In `Curve_Update` the turn-side eye is checked at `CURVE_SENSE_BEFORE_MM`; reading ≥ `WALL_SIDE_PRESENT_IR` 130 cancels the curve and stops at the corner centre (`MOTION_CURVE_BLOCKED`), i.e. after the first 360 mm side. The same over-130 side readings on the user's floor caused the earlier straight drift.
  - New global `curve_side_check` (default 1; the condition is `wall_guard && curve_side_check && wall`). Part B sets it to `CURVE_TEST_SIDE_CHECK` 0 and restores it after; the front-wall stop stays.
  - `St_SquareStop` records why a side stopped: `stop_why` 1–5, `motion_result`, `imu_state`, plus `cv_check_ir`/`cv_check_thr`, the turn-side reading and threshold at the last check.
  - The IR at A before the laps is recorded (`irl_s/irr_s/irf_s`). 3 short beeps sound when the reference `Back_Align` or the laps fail; the summary prints "DUNG o cua thu …".
  - Sim with IR-left 150: side check on reproduces it (left 0/20, HUY CUA, reading 150 vs 130); off gives 20/20 both sides.
  - The user's `main.c` now runs `Curve_Test(0, 2, 0, 5)` (no grip part; the grip part runs first and spins next to the wall) with `Straight_Test` removed from `while(1)`. Sim with `GYRO_K` 1.0016 (current firmware, 5 × 1 lap per side): all 10 OK, +0.55 ± 0.03° / −0.55 ± 0.01° per lap, suggested YAW_SCALE 0.99847 (exact 0.99840).
- **Per-lap measurement, 2026-11-30** (user: "after the laps the robot does not come back to the start to read the data"). With an uncalibrated `YAW_SCALE` (datasheet ±3 %), 20 continuous turns accumulate ~18° per 1 % and the square spirals away from the wall. Sim with `GYRO_K` 1.02: both sides failed "HUY: lui khong cham tuong sau".
  - Now each side runs `curve_runs` repetitions of `CURVE_TEST_SQ_LAPS` (1) lap each: lap, return to A, read, `Back_Align`. That align is the next repetition's reference (`StSquare.rep`, `ba0`).
  - A failed repetition gives 3 beeps and ends that side.
  - The table prints mean ± std per side, and YAW_SCALE from the per-lap means: ε = (g_R − g_L)/(720·laps).
  - `ST_MAX_RUNS` 24, `CURVE_TEST_SQ_DECIM` 20.
  - Sim, 2 % gyro, 5 × 1 lap per side: all OK, +7.25 ± 0.06° / −7.27 ± 0.01° per lap, suggested YAW_SCALE 0.97983 (exact 0.98039).
  - Raise `CURVE_TEST_SQ_LAPS` only after YAW_SCALE is calibrated. A per-lap error above `BACK_MAX_ROT_DEG` 15° (gyro > ~4 % off) would skip the heading snap.
- **First hardware run of Part B (2026-11-30 14:39, `tools/logs/char_20261130_143915.txt`, `Curve_Test(0, 2, 0, 5)`):**
  - Left: 5/5 laps completed. Max heading error in the arcs 10.4–15.3° (sim before: ~1°). True gyro error per lap −1.68 / −0.90 / −0.33 / −3.47° (rep 5, −6.00 with a 4.8° push twist, excluded), so std 1.2°: too noisy for YAW_SCALE, and with no right side no ε at all. True along error +25–38 mm.
  - Pattern: during the arc herr stays ≤ 3°, then from about ¾ of the arc the robot stops rotating early (gz 210 → 120 → 22 dps where the plan is 270 → 215 → 125). The inner wheel accelerates 2–3× faster than planned. herr jumps 3 → 7 → 11 → 15° at the arc end, and the next straight needs ~0.5 s to recover at only ~40 dps.
  - Right: rep 1 aborted on its **first straight**, before any curve ("lech huong"). The left wheel got PWM 1100–1950 and the right 100–300 (max right correction), yet the body kept turning left at 10–20 dps. Gyro ~26° vs encoders ~10°: a wheel slipped or the left side dragged. The left side's rep 5 had already shown a contact 45 mm early with a 4.8° twist. Together with stand run 1 (left wheel 0 counts) this points to an **intermittent left-wheel mechanical/electrical fault** (tire on the rim, rubbing, connector). The user has to check it; not resolved.
  - In-place spins in the `Gyro_Wall_Test` log need PWM ~1000–1400 per wheel at 110–230 mm/s, where Ks + Kf·v predicts 350–520. That is ~600–700 PWM/wheel of extra, roughly speed-independent **turning friction**. Encoders agree with the gyro within 2.5–4.7 %, consistent with an effective track width of ~79 mm rather than slip.
  - Sim (`scratchpad/charsim/sim_yawf.c`, env `ROT`= differential/linear inertia, `YAWF`=PWM,lever mm: skid-type friction q/√(v²+q²)) reproduces the hardware only with **both** effects: ROT 0.3 + YAWF 650 → max 12.6°, same arc-end shape. Each alone gives ~4°.
- **Rotation feedforward (`ROT_*` in `pid.h`, 2026-11-30, after that run).** `Motor_Speed_Control` step 3b sets the new `PID_TypeDef.ff_extra` (added in `PID_Compute`'s feedforward) per wheel:
  - It gives back (1 − `ROT_KA_FACTOR` 0.3) of the Ka term on the differential acceleration a_d = d(½(refR − refL))/dt.
  - It adds ∓`ROT_FRICTION_PWM` 650 · q/√(v² + q² + `ROT_FRICTION_V0_MMS` 30²), where q = ω_ref·`ROT_FRICTION_LEVER_MM` 50 and v is the centre ref.
  - Straights (d ≈ 0) are unchanged. `ROT_KA_FACTOR` 1 with `ROT_FRICTION_PWM` 0 restores the old behaviour. The St dump prints the three as `#CH_PARAM`s.
  - Sim matrix (`rot_matrix.sh`, Curve_Test 2 sides × 2): on plants with ROT 0.15–0.5, YAWF 400–900 and lever 25–90, max heading 1.5–5.6° (old 10.4–17.0°), all OK. **On a plant with no turning friction the new FF is worse**: 18.7° vs 1.1° (ROT 1) and 10.9° vs 4.4° (ROT 0.3). The spin data says the friction is there, but if hardware curves get worse, set `ROT_FRICTION_PWM` 0 first.
  - Spins (Gyro_Wall_Test, ROT 0.3/YAWF 650): 180 dps turn 2.3 s instead of 3.4 s, 540 dps 1.0 s instead of 4.5 s (hardware showed 7–8.5 s). Straight_Test 3 × 2 m unchanged (heading ≤ 0.56°, lateral < 1 mm). Not run on hardware.
  - Also seen in that sim: with turning friction the back-wall push leaves the body ~0.7° off square (residual), and some squarings twist 12–13° in both old and new firmware. Squaring quality, not the gyro, limits the per-lap YAW_SCALE (sim suggestion 1.0037 with an exact gyro).
- **Second hardware run (2026-11-30 15:01, `tools/logs/char_20261130_150103.txt`, with the rotation FF):**
  - All 10 laps completed on both sides; the left-wheel problem did not reappear. Max heading in the arcs 3.7–5.5° (was 10.4–15.3°). Odometry back at A within ±3 mm.
  - Encoder − gyro per arc: +1.0…+5.3° left, −2.6…−3.0° right.
  - True gyro error per lap: left −2.55 / −2.15 / −2.31 / −2.25 / −1.99 (std 0.19); right +0.45 / +1.31 valid, 3 excluded as twisted. Suggested YAW_SCALE 1.0044, against 1.0016 ± 0.0005 from `Gyro_Wall_Test`. Both say the gyro reads low; they disagree by 0.27 %.
  - 4 of 10 back-aligns were false contacts (see "False contacts" under Back_Align). Clean runs show true along +4…+9 mm, so `BACK_AXLE_TO_TAIL_MM` may be ~6 mm off.
  - YAW_SCALE stays 1.0. Next: re-run with the false-contact fix for 5 + 5 clean laps.
- `tools/motor_char_report.py` no longer crashes on a cp1252 console (stdout `errors="replace"`), and ABORT code 6 now reads "lệch hướng / động cơ / IMU".
- **Part B, previous version (k-sweep, replaced):**
  - 2 beeps; before each run, wait for a left-IR cover (`St_WaitButton`, `UI_IR_*`, ≤ `CURVE_TEST_WAIT_MS` 60 s) so the user can measure the real end pose.
  - `Curve_SetSpeedScale(k)`: a new runtime factor `cv_speed_k`. Outer wheel ×k and every profile accel limit ×k², so `cv_vprof` ×k on the same path; `Curve_Params` rebuilds when k changes.
  - Then `Smooth_Turn_Begin(dir, cells·180, cells·180, 0, 400·k)`, with k = 1.0/1.25/1.5/1.75.
  - Report: speeds, planned peak lateral accel, heading max/final, encoder − gyro over the arc, end pose (odometry, start frame) versus the target cell centre, planned wheel accel k²·`CURVE_A_WHEEL_MAX_MMS2` versus `MAX_ACCEL_MMS2`, steering-ramp-clipped ms, PWM ≥ 1968 / = 2168 ms, and the arc-mean accelerometer check.
  - With 4 same-direction turns the robot returns to the start; the odometry closure is printed.
  - `Motion_Begin` runs only before the first curve, so the heading frame is absolute across runs.
- **Report tool:**
  - Test 7 adds a chart of the corrected accelerometer versus v·gyro (`CHIP_CX/CY` params).
  - Test 8 adds heading error, PWM versus threshold, and the odometry XY path versus the ideal straight + sin² arc + straight.
- **Sim** (`scratchpad/charsim`, `CT=dir,cells,grip,curve MU=g CHIP=x,y`): the IMU model gains u·r lateral accel clipped at μg, plus chip-offset terms −r²·r_c + ṙ×r_c, rotated 30°.
  - Chip (25, −10) was found at 27.4 mm; (−15, 20) at 24.8 mm.
  - μ 0.45 g: ratio 1.00 up to 4500, then 0.78/0.67 flagged, measured max 0.45 g. μ 0.3 g: flagged from 3500, max 0.30 g. No limit: 0.98–1.01, "not reached".
  - Curves on the floor model: k 1.0 → heading max 1.0°, end ±0.3 mm; k 1.25 → 2.7°, ±1.3 mm (plan wheel accel 2344 > 2000, PWM at 2168 for 24 ms); k 1.5 → 17.6°, −13/−10 mm; k 1.75 → 22.9°.
  - So above k ≈ 1.15 the curve is limited by the steering ramp (`MAX_ACCEL_MMS2`) and motor PWM on the heavy floor load (tau ~0.8 s), not by grip. The arc-mean accelerometer ratio is only indicative when the arc is distorted (the ṙ term no longer cancels).
- Not run on hardware. Watch for false "lifted" during high-g circles: if `lift_ref` is skewed by the accel offsets, horizontal accel leaks into `lift_vz_ms` (τ 0.3 s, threshold 0.12 m/s). The run is then reported as LIFTED.

**Straight test at high speed** (2026-11-30, user: "raise the max speed limit, put the new PID gains in, and do your plan in the existing straight test"). `Straight_Test(dist_mm, v_first_mms, v_step_mms, runs)` replaced `Straight_Test(dist_mm, speed_mms)` (the old single run with a USB report and the `WHEEL_DIAMETER` correction formula; `Straight_Test(500, 250, 0, 1)` is the single-run form now).
- **Sequence**, per run k with cap v_first + k·v_step:
  - wait `STRAIGHT_TEST_PREP_MS` 5 s, then wait for `!robot_lifted` (≤ 20 s, else 3 short beeps and the run is skipped);
  - `Motion_Begin`, 50 ms accel baseline, 0.3 s beep;
  - run with `Straight_Prepare` + `Motion_Start(MOTION_STRAIGHT)` + `Motion_Wait` (no end-of-straight `Wall_Align`), 0.3 s beep;
  - reverse back to the start at `STRAIGHT_TEST_RETURN_MMS` 400 (`STRAIGHT_TEST_RETURN` 1).
- **Logging and output:**
  - `St_Rec` at the end of `Motor_Speed_Control` writes a 16-byte `StRec` every `STRAIGHT_LOG_DECIM` 3 ticks (6 ms) into the borrowed `spin_rec` buffer (2250 samples). `enc_pos_left/right` moved to file scope for it.
  - At the end, `CDC_WaitHost`, then the `motor_char` framing (`#CH_ALL`, `#CH_BEGIN,6`, `#CH_PARAM` incl. `RUN`/`V_CMD`/`DIST_CMD`, `#CH_SEG` 0/6/0, `CH_COLS,...,herr,flags`) plus an `ST_SUM,` table outside the blocks.
  - `Straight_Test_Poll()` re-dumps on any received byte.
  - `tools/motor_char_report.py` handles test 6 (names "Đi thẳng lần k", IMU axis + ratio, heading-error chart, PWM vs the 1968 threshold) and prints the `ST_SUM` table.
- **Firmware summary per run:** peak encoder speed (±5 samples), time to 90 % of the cap, mean accel encoder vs accelerometer, braking from the setpoint drop (real vs v²/2·`MOVE_DECEL_MMS2`, mean decel, encoder/accelerometer ratio: > 1.15 = slip), ms with PWM ≥ `PWM_MAX` − 200, ceiling-lowered ms, ramp-limited ms, distances, heading max/final, lateral.
- `main.c` ran `Straight_Test(2000, 800, 400, 3)` + `Straight_Test_Poll()` (now commented out in favour of `Curve_Test`, see above); the `motor_char` lines are commented out.
- **Speed limits raised with it:**
  - `MAX_SPEED_MMS` 600 → 2000 (Motor_SetSpeed / turn / hold cap).
  - The old uses of `MAX_SPEED_MMS` as "speed the motor surely reaches" are now `STRAIGHT_VLIM_MIN_MMS` 600: the ceiling floor, the `Wall_SpeedLimit` threshold, and the straight timeouts in `Straight_Prepare` and `solving_maze.c`.
  - Maze speeds (`MAZE_*_SPEED_MMS`) and `CURVE_*` are unchanged; raise them only after hardware results.
- **Control fixes found in `scratchpad/charsim`** (`ST=dist,v1,step,n BATT=k sim.exe 0 0x10 x 1 "" tauL,tauR,ksL,ksR`, measured floor model):
  1. With Ka 0.42 a 2000 mm/s² ramp needs ~850 PWM, so P/I pushed the left wheel over 1968 during acceleration. `Straight_SpeedCeiling` then dropped the ceiling to the current speed and raised it at 300 mm/s², so caps 1200/1600 reached only ~1080 on 2 m. Now the ceiling only acts when the centre ref has reached its target. `Ramp_AccelLimit(pid, v, pwm, a_prev)` limits the acceleration so that the real last PWM minus its Ka·a_prev part, plus Ka·a, stays ≤ `PWM_MAX` − `STRAIGHT_PWM_HEADROOM`. It clamps to ±`MAX_ACCEL_MMS2` and goes negative only above 600 mm/s. A first version used the model Ks + Kf·v + I and lost steering (24°, 300 mm lateral) with a 20 % weaker battery.
  2. A pre-existing flaw: each wheel was ramped separately, so while both wheels were still ramping up, the heading correction ±dv lived only in the targets and was swallowed. Heading hold was effectively off during acceleration: 5° and 50 mm lateral at 1600, versus 0.4° and < 1 mm with the split ramp. In-place turns (common part 0) are unchanged.
- **Sim results** (3 × 2 m at 800/1200/1600; nominal floor model / battery ×0.9 / ×0.8 / tau ×1.4 / ×0.6 / Ks +20 %):
  - peaks 828/1220/1591 nominal; 1526 (×0.9) and 1427 (×0.8) at 1600, i.e. the top speed falls with the battery instead of losing steering;
  - braking distance −10…+5 % of the v²/2·1000 plan; heading max ≤ 1.8°, lateral ≤ 7.4 mm in every variant;
  - PWM never at 2168; the report tool finds the IMU axis 29–31° (model 30°) and encoder/IMU 0.99–1.02.
  - Regression: `motor_char` tests 4–5 on the floor model give the same RMS as before (13.1/7.6 vs 13.3/7.9), and the test-5 PID replica still matches the logged PWM exactly.
- **Wall centring off during the test** (2026-11-30, user: "the robot drives very crooked"). `STRAIGHT_TEST_WALL_CENTER` 0: `Straight_Test` and `Curve_Test` set `wall_center` = 0 for the run and restore it after. `WALL_SIDE_PRESENT_IR` is 130, so on an open floor a side eye reading just above it (a far object, a reflection) makes `Wall_CenterOffset` steer up to 5°. In the sim, IR-left 150 with centring on gave +172 mm lateral over 2 m; with it off, −0.7 mm. `StRec` grew to 18 B with `wsteer` (the IR steering added by side avoidance + centring, 0.1°, from `st_wall_deg` in `Motion_Update`). Column `wsteer` and the summary line "Lai them theo IR" show it; the report tool draws it in chart 10. The user's `main.c` calls `Straight_Test(2000, 800, 400, 3)` inside `while(1)` (repeats after every USB dump).
  - Not run on hardware. Ka steps at ramp start/end now move the PWM by up to ~900–1600 within 6 ms (inherent to the large floor Ka, no jerk limit). Needs ≥ 2.5 m of free floor: at 1600 mm/s the front IR cannot stop the robot before a wall.

A full-robot host simulation was used to check this. It isn't in the repo, but it can be rebuilt: compile the real `pid.c` and `mpu6500.c` against a mock `main.h` that provides TIM/GPIO structs, plus the motor model, encoders, and a gyro with DLPF lag and noise. Results:
- 300×200 closes to about 0.5 mm, with turns about 0.5° over.
- It is robust to ±20% `TRACK_WIDTH_MM` error.
- A wrong gyro sign aborts after 30°.
- A 2% gyro gain error gives a 23 mm true error with no self-visible error; one `YAW_SCALE` correction brings it to 1 mm.

`Motor_SetPWM` drives an IN1/IN2 bridge with slow decay (drive/brake) in both directions. On this board (IN1, IN2) = (0,1) drives forward, (1,0) reverse and (1,1) brakes:
- Duty ≥ 0: IN2 is held at 100% and IN1 is low for the duty fraction.
- Duty < 0: IN1 is held at 100% and IN2 is low for the duty fraction.
- Duty 0 brakes.
- The 100% pin is written first, so the intermediate state during a direction change is always brake.

The old scheme, where IN1 was a GPIO and the off phase coasted when driving forward, was measured with `PID_Test`. Forward then needed 1000–2000 PWM just to start the wheel and about twice the PWM of reverse for the same speed. Don't go back to it.

`motor_hw_ok` comes from `Motor_PinsConfigured()`, which checks that PB0/PA3 are in timer AF mode. If they aren't, `Motor_Write` forces both CCRs to 0 (coast) and `PID_Test` refuses to run. This matters because with the pins still configured as GPIO, IN1 stays low while IN2 goes to 100%, which drives the robot forward at full speed.

To fix the wheel direction, flip `MOTOR_*_SIGN`; to fix the encoder direction, flip `ENC_*_SIGN`. Both live in `pid.h`. Positive duty must produce positive measured speed, or the loop runs away. When `motor_pid_enable` is 0, the loop resets the PIDs and leaves the outputs alone, so `Motor_SetPWM()` can be called directly from `main` for open-loop tests.

The `print_LED()`, `print_mpu6500()` and `print_SpeedPID()` helpers are debug output, meant to be called by hand from the main loop.

`print_mpu6500()` prints one CSV line over **USART1** (HC-05) with the IMU values *after* the project's filtering. It also prints a header line on the first call and every 50 lines. Columns: `MPU,t_ms,pitch,roll,yaw,gx,gy,gz,ax,ay,az,nhiet,dy,nghieng,vz,rung,nhac,lat,tt`.
- `nghieng`/`vz`/`rung`/`nhac` are the lift detector's `lift_tilt_deg`, `lift_vz_ms`, `lift_acc_dev` (in mg) and `robot_lifted`.
- `lat` is `lift_tilt_rate_dps`.
- `tt` is `imu_state`. The old `giat`/`giatz` columns went with `Crash_Update`; collision numbers come from `print_collision()`.

Use these columns to tune the lift and crash thresholds. `yaw` is printed wrapped to [0, 360) by `MPU6500_Wrap360`; per the user, nothing above 360 is printed. `yaw_angle` itself is deliberately **never wrapped**: `Turn_Angle(3600)`, `Rectangle_Test`'s absolute targets and `Gyro_Spin_Calibrate` need a continuous angle, and wrapping would make the heading error jump about 360° at the 0/360 crossing. Use `MPU6500_Wrap360(yaw_angle)` for display or N/E/S/W.
- `pitch`/`roll` come from the complementary filter;
- `yaw` is held while still;
- `gx`/`gy` are offset-corrected;
- `gz` is `yaw_rate_dps`;
- accel is in g after the 20 Hz DLPF;
- `dy` is `imu_still`.

The values are snapshotted with interrupts briefly disabled. It has no internal delay; the caller paces it. At 9600 baud a line takes about 95 ms. `print_SpeedPID()` only manages about 50 lines/s, which is too slow to show a 2 ms loop's dynamics.

To tune gains, use `PID_Test(print_raw)` instead. It works like this:
- It runs the speed sequence in `pid_test_speeds[]` (0→200→300→150→−150→0 mm/s), holding each step for `PID_TEST_STAGE_LEN` × 2 ms.
- Meanwhile the TIM9 ISR records one sample into `pid_log[]` every 2 ms.
- After the run, `PID_Test_Report()` prints one line per step and wheel with:
  - rise time to 90%
  - overshoot %
  - settling time into ±`PID_SETTLE_BAND`
  - mean error over the last quarter of the step
  - maximum ref-vs-measured lag
  - peak |PWM|, flagged `BAO HOA` (saturated) if it hits `PWM_MAX`
- `print_raw = 1` also dumps `STEP,t_ms,refL,measL,pwmL,refR,measR,pwmR` lines.

`MPU6500_Test(temp_seconds)` (mpu6500.c, config `MPU_TEST_*` in `mpu6500.h`) measures IMU noise under three conditions. Wheels must be lifted, and the robot must be still from power-on.
- How it measures: each condition is 1000 samples. `HAL_I2C_MemRxCpltCallback` accumulates int64 sum/sumsq/min/max per raw channel while `imu_stat_active` is set; the main thread computes mean and std afterwards. No sample buffer is needed.
- The three conditions:
  1. PWM off (brake, no switching edges);
  2. open-loop PWM `MPU_TEST_PWM_LOW` = 150, which isolates EMI. At 300 the lifted wheels already turned at 30–50 mm/s;
  3. wheels at `MPU_TEST_SPEED` under PID, which adds vibration.
- Per condition it reports:
  - temperature;
  - residual Gz bias (`GzTB`, the mean minus the offset in use at the end of the measurement);
  - gyro and accel noise;
  - yaw drift per minute;
  - % of samples flagged still (`DYen%`; conditions 1–2 should be ~100, condition 3 should be 0);
  - received vs expected samples;
  - I2C errors plus rejected DMA reads.
- It then logs 1-second averages for `temp_seconds` (≤ `MPU_TEMP_LOG_MAX` = 600) and least-squares fits the gyro bias against temperature in °/s per °C. In that log, `gz` is relative to the start-up offset (`gyro_z_cal`) and `gz_off` is the tracked offset, which should follow it.
- Temperature uses the MPU6500 formula, raw/333.87 + 21. The header prints `WHO_AM_I`. 0x70 is MPU6500. 0x71 is an MPU9250 die, which the user's board actually reports; it has the same gyro, accel and temperature registers, so it is accepted.
- Like `PID_Test`, it runs first and then `CDC_WaitHost()` before printing.
- A host harness (`sim.c` with a mock `main.h`) drives `MPU6500_Tick`, the real callback and the blocking calibration reads against a simulated chip with known noise, bias shift and temperature slope. It reproduced the old deadband drift (1.5 °/min, matching hardware) and verified bias tracking, the 90° turn and the temperature coefficient.

Measured on hardware with the old filters (6 runs). Gyro DLPF 41 Hz, accel 41 Hz; Gz noise in °/s:

| Condition | Gz noise | Other |
|---|---|---|
| PWM off | 0.06 | — |
| PWM switching | 0.07–0.1 | No I2C errors, so EMI is small |
| Wheels at 200 mm/s | 0.36–0.42 | Mechanical vibration; accel 8–18 mg |

- The start-up offset was consistently off by +0.08–0.10 °/s.
- The 0.8 °/s deadband turned vibration plus bias into about 1.4 °/min of yaw drift.
- Temperature rose only about 1.2 °C over 6 minutes; the Gz bias moved about 0.01 °/s per °C.

Those numbers drove the current design: the deadband was replaced by standstill bias tracking, the accel DLPF was lowered, and the gyro DLPF was kept at 41 Hz.

The PID and report functions are self-contained. They can be compiled on the host against a simulated motor (MSYS2 gcc is at `/c/msys64/ucrt64/bin/gcc`):
- pull the typedefs out of `pid.h` with `sed`;
- pull `PID_Compute`, `PID_Reset`, `Wheel_PID`, `Ramp` and `PID_Test_Report` out of `pid.c` with `sed`.

Measured tuning data (30 mm wheels):
- Steady-state PWM in drive/brake mode, from 6 `PID_Test` runs:
  - left: about 832 @ 155, 1058 @ 200 and 1523 @ 297 mm/s
  - right: about 852 / 1070 / 1555 at the same speeds
  - reverse is symmetric
  - this is linear from 150 to 300 mm/s, giving `Ks` = 80/85 and `Kf` = 4.85/4.95
  - from rest, a wheel needs about 450–500 PWM before it starts turning (stiction)
- The motor time constant is about 35 ms. This was found by fitting the host simulation to the measured report, which it reproduces within about 10%. That gives `Ka` = Kf × 0.035 ≈ 0.17.
- The simulation (`pid_sil.c`, which pulls the real PID code out of `pid.c` and runs it against a motor model with stiction, the kinetic map above and τ) predicts:
  - ramp lag `Bam_max` drops from 60–100 to about 25–35 mm/s
  - settling to ±20 mm/s takes about 50–70 ms for the 200↔300 steps
  - this holds for τ between 25 and 50 ms
  - Real runs with `Ka` confirmed this: t_len 48–94 ms, `Bam_max` 20–31 mm/s, step errors within ±8 mm/s, repeatable across 4 runs.
- The report overstates two figures. "Vot_lo" of 11–17% and the scattered 0→200 `t_od` are encoder quantization, not control error. One extra count in a tick moves the filtered speed by 0.3 × 67 ≈ 20 mm/s, which is about the same as `PID_SETTLE_BAND` (20). These spikes (e.g. 222 at 200 mm/s, 317 at 300 mm/s) keep recurring long after the speed has settled.
- **Kp/Ki are now 5/150 (2026-10-10).** The previous 1.5/30 gave a feedback bandwidth of only about 6 rad/s. Evidence from 8 `PID_Test` runs at 1.5/30:
  - The right wheel tracked in every run (RMS about 6.5 mm/s, which is pure quantization).
  - The **left wheel has a mechanical tight spot once per wheel revolution.** Successive slow episodes within a run are 86–90 mm apart (circumference 91.9 mm) and sit at the same wheel angle. Speed drops to 25–45% of the setpoint even though PWM is 500–1000 above feedforward, giving an RMS of 25–44 mm/s.
  - This matches the once-per-revolution yaw spike below.
- Why 5/150: Ki/Kp = 30 ≈ 1/τ, so the closed loop is roughly first order with τ ≈ 35 ms.
- Host SIL check (`scratchpad/pidlog/sim2.c`: real `pid.c` code, motor fitted to the log, a 70° tight spot of 800 PWM on the left wheel):
  - The left RMS falls from 34 to 21 mm/s, and the minimum speed rises from 23% to 63% of the setpoint.
  - The healthy wheel is unchanged, and stays stable for τ 25–50 ms with 2 extra ticks of delay.
  - The cost is PWM jitter from quantization rising from about 12 to about 43 per tick.
- Higher gains (8/250) only reach about 71%. The tight spot has to be fixed mechanically.
- **The user fixed it mechanically and the gains were verified on 2026-10-10.** In 24 `PID_Test` runs at 5/150:
  - Both wheels behave identically, with an RMS error of 6.1–6.6 mm/s at constant setpoints, which is only quantization. No sample was off by more than 35 mm/s.
  - Step errors stay within ±2.6 mm/s. `Bam_max` is 18–32 mm/s, settling for 200↔300 takes 44–50 ms, and t_len is 44–138 ms.
  - Remaining "Vot_lo" of 10–18% and left 0→200 `t_od` of up to 142 ms are single-count spikes, not real overshoot.
  - Steady PWM is left 1094 @ 200, 1615 @ 300, −841 @ −150 and right 1157 / 1683 / −897. The integrator covers the remaining 0–65 PWM of feedforward error.
  - Mean |ΔPWM| per tick is 11–57, with a maximum of about 104.
- `MAX_SPEED_MMS` (350 then, 2000 since 2026-11-30) only limits `Motor_SetSpeed`, turns and HOLD; straights ignore it (see "Unlimited straight speed"). In the guards below, read `STRAIGHT_VLIM_MIN_MMS` (600) for `MAX_SPEED_MMS` since 2026-11-30, and the ceiling no longer acts while the ramp is accelerating (see "Straight test at high speed").
- **Unlimited straight speed** (2026-10-18). `Move_Straight`/`Move_Straight_Begin` no longer clamp `speed_mms`, and in `MOTION_STRAIGHT` the wheel targets aren't clamped either. Simply removing the clamp failed in the full-robot sim (`scratchpad/wall_sim2`, motor model saturating at about 554 mm/s at `PWM_MAX`):
  - at 1000 mm/s both wheels sat at `PWM_MAX` for 4.2 s, leaving no speed difference for steering. The robot drifted 43 mm sideways into the side wall;
  - against a front wall it crashed (IR 6080), because `Wall_SpeedLimit` built its braking curve from the commanded 1000 instead of the ~554 actually reached.

  Two guards were added, and both stay inactive at ≤ `MAX_SPEED_MMS`:
  - `Straight_SpeedCeiling()` runs every tick in a straight. If either |PWM| ≥ `PWM_MAX` − `STRAIGHT_PWM_HEADROOM` (200), the ceiling drops to the measured centre speed, but never below `MAX_SPEED_MMS`. Otherwise the ceiling rises back toward `speed_mms` at `STRAIGHT_VLIM_RISE_MMS2` (300 mm/s², so Ka adds little). The top speed therefore follows the battery and motors.
  - `Wall_SpeedLimit` uses max(`MAX_SPEED_MMS`, `straight_vpeak`, the highest ramped ref of this straight) as v_max when `speed_mms` > `MAX_SPEED_MMS`, and only once front > `WALL_SLOW_IR`. A first version applied it with no wall in view, which locked every straight at 350.
  - The `Straight_Prepare` timeout uses min(speed, `MAX_SPEED_MMS`), so slower-than-commanded straights aren't cut off.

  Sim results:
  - Corridor at 1000 or 3000 mm/s: about 504 mm/s with no PWM saturation, |Y| 0.2 mm. A 4% weaker right wheel gives about 496 mm/s. Starting 20 mm and 3° off centres the same as at 350.
  - Front wall at 500/1000/3000 from 150/500/1500 mm, and ENDWALL: all return 2, Imax ≤ 1786, nose gap 14.5 mm.
  - Headroom 100/200/300 gives 521/504/487 mm/s with equal steering. 200 was chosen because it exceeds the measured per-tick PWM jitter (max about 104).
  - Regression across 15 scenarios at 250–350: identical except the exact-350 cases (±0.2°, ±0.5 mm), where the old clamp also cut the faster wheel's steering.
  - CORRIDOR (the user's loop, return leg @400, previously clipped to 350): 3.15 s instead of 3.44 s, all ret=2.

  Not tested on hardware. The front-wall braking room between `WALL_SLOW_IR` and the target grows as v² (see Walls), and turns in the maze need v ≤ about 420 for `MAZE_SENSE_BEFORE_MM` 90.
- The ±12 mm/s jitter in `speed_*_mms` is encoder quantization (4–5 counts per tick, 67 mm/s per count), not real speed variation. Raising Kp amplifies it into PWM jitter, which the motor filters out. It doesn't improve tracking on a healthy wheel, but it does speed up the rejection of load disturbances.

## Gotchas

- **NVIC priorities:** every peripheral IRQ is at priority 0 and SysTick is at 15. A `HAL_Delay()` or a HAL tick-based timeout inside any ISR or HAL callback therefore hangs. The following all rely on `HAL_GetTick`/`HAL_Delay`, so call them only from thread context:
  - `CDC_Print()` (20 ms timeout)
  - `CDC_WaitHost()`
  - the `print_*()` helpers

  The TIM9 and I2C callbacks must stay non-blocking: no `CDC_Print`, no blocking HAL I2C calls.
- **IMU timing:** these three must stay consistent:
  - TIM9 ticks every 2 ms and requests one IMU DMA read per tick.
  - The MPU sample rate is 500 Hz (`SMPLRT_DIV = 1`).
  - `HAL_I2C_MemRxCpltCallback` integrates with `dt = imu_ticks × CONTROL_DT`. `imu_ticks` counts the TIM9 ticks since the last processed sample, so a skipped or failed I2C read doesn't lose time.

  `dt` used to be a hard-coded `0.005f`, which made yaw read 2.5× too much.
- **MPU6500 filters** (macros in `mpu6500.h`):
  - Unlike the MPU6050, `CONFIG` (0x1A, `GYRO_DLPF_CFG` 3 ≈ 41 Hz, 5.9 ms delay) filters **only the gyro**.
  - The accelerometer has its own filter in `ACCEL_CONFIG2` (0x1D, `ACCEL_DLPF_CFG` 4 ≈ 20 Hz). Its default of roughly 460 Hz aliases motor vibration at the 500 Hz read rate.
  - The gyro stays at 41 Hz on purpose. Vibration noise is zero-mean and integrates away, while 20 Hz would nearly double the delay for a future rotation loop.
- **Gyro re-zero before every motion sequence:** `Motion_Begin()` calls `MPU6500_ZeroGyroZ()`. It averages 250 DMA samples of raw Gz (0.5 s) while the wheels are still and sets `gyro_z_offset` directly. If the wheels move or the noise exceeds `GYRO_CAL_MAX_STD_DPS`, it returns HAL_BUSY and keeps the old offset. Callers must have the robot standing still; every test waits 1 s first.
- **Yaw has no deadband:** don't reintroduce one. It ate small real heading changes and rectified vibration into drift. Standstill handling depends on the encoder speeds (`speed_*_mms` from `pid.c`). If encoder jitter keeps `imu_still` at 0 (visible as a low `DYen%` in `MPU6500_Test`), bias tracking simply never runs.
- **IMU start-up order:** the ISR only starts DMA reads once `imu_ready` is set. That happens after `MPU6500_Init()` and the blocking `MPU6500_Calibrate()`, and only if init succeeded. Before this was added, the DMA reads collided with the blocking calibration reads on `hi2c1`. Don't add blocking I2C calls after `imu_ready` = 1.
  - Calibration waits 50 ms, discards `GYRO_CAL_DISCARD` samples, and averages 500. It retries up to `GYRO_CAL_RETRY` (5) times if any axis std exceeds `GYRO_CAL_MAX_STD_DPS`, or if the Gz mean of the first half differs from the second half by more than `GYRO_CAL_MAX_DRIFT_DPS` (0.1 °/s), which means the robot is being turned slowly while it is set down. `MPU6500_ZeroGyroZ` does the same half-check. The robot must be still; this takes about 1.5–1.7 s (HAL_Delay(2) waits 2–3 ms per sample).
  - **Time limit** (2026-10-14, user report that IMU calibration "hangs"):
    - It used to retry 5 times, about 8.5 s, when the robot was held or bumped. With a stuck I2C bus it could take minutes: 550 reads × 100 ms timeout × 5.
    - Now it stops after `GYRO_CAL_MAX_MS` (3000) in total. A retry starts only if another attempt, timed from the previous one, still fits. Each read uses `GYRO_CAL_I2C_TIMEOUT_MS` (5).
    - It returns HAL_TIMEOUT. Like HAL_BUSY, that means the robot starts as lifted and recalibrates itself once set down still.
    - Sim (`MODE=CAL`): still 1.7 s OK, bumped 1.7 s TIMEOUT (one attempt), stuck bus 3.0 s TIMEOUT.
  - `MPU6500_Setup` returns HAL_BUSY/HAL_TIMEOUT when calibration never got a still reading. The robot then starts as **lifted**: motors are locked and the PB15 LED stays off until it has been set down and is still. The IMU still runs, and the Z offset corrects itself at the next standstill. The set-down check does not trust these offsets (`gyro_offsets_ok` = 0, see "Lift detection"), and `ModeManager_Init` prints a message.
- **Wheel geometry:** distance comes from the per-wheel *effective* diameters `WHEEL_DIAMETER_L`/`_R` and `ENCODER_CPR`, which give `MM_PER_COUNT_L`/`_R`.
  - **New motor (2026-11-29, user: "70 pulses per revolution, 6 V motor, 2S battery 8.3 V max").** `ENCODER_CPR` is 70 (was 700): one count is 1.31 mm, one count per 2 ms tick is 656 mm/s. Whether 70 is timer counts or channel-A PPR is unverified: in `TIM_ENCODERMODE_TI1` the timer counts both edges of channel A, so a 70 PPR encoder would give 140. Test 1 of `motor_char.c` (turn a wheel 10 times by hand, expect ~700) settles it. `TI12` in CubeMX would double the resolution (set `IC2Filter` 15 too); not done.
    - **2026-12-01: the user switched both encoders to `TI12`, so `ENCODER_CPR` is now 140** (0.656 mm per count, 328 mm/s per count per tick, 33 mm/s per count with the 10-tick window).
      - Evidence: stand run `tools/logs/char_20261201_093054.txt` (`CHAR_RUN_STAND`, firmware still at 70). At every duty the measured speed was 2.0× runs 2–3: at `PWM_MAX` 6720/7627 vs 3374/3757 mm/s. tau was unchanged (60/66 ms). So it is the count, not a faster motor.
      - Rescaled to 140: left forward 148 + 0.594·v, left reverse 486 + 0.483·v (the left reverse dead zone is worse: −433 still 0, −650 only −153 mm/s); right 80 + 0.546·v / 108 + 0.539·v; no-load top speed 3360/3814 mm/s. These match runs 2–3 within ~2 % on Kf.
      - Because the physical mm/s is the same as with TI1 + 70, **the `pid.c` gains stay unchanged**.
      - Test 1 that day read left 0 counts (probably not turned) and right 1194 = 8.5 turns at 140, so it did not settle 70 vs 140 by itself. Test 1's verdict is now relative to `ENCODER_CPR` (10 × CPR ±7 %, or ×2, ×½, negative).
      - Not yet run on the floor with 140.
  - **Speed estimate is now windowed** (`Motor_Speed_Control`): `speed_*_mms` = LPF `SPEED_LPF_ALPHA` 0.3 of (position now − position `SPEED_WIN_TICKS` ticks ago) / (N × 2 ms). N = 10 (20 ms, 66 mm/s per count, like the old motor per tick); N = 1 is exactly the old 1-tick delta. Distance/odometry still integrate the raw per-tick counts. Quantization calculation (`quant.py`/`est.py`, not a measurement): 1-tick std 51–65 mm/s (≈ 320 PWM of jitter at Kp 5); N 5 / 8 / 10 with α 0.3: 18–36 / 11–28 / 8–23 mm/s, mean lag 8.7 / 11.7 / 13.7 ms. Closed-loop sim with the suggested gains (`scratchpad/charsim`, model motor): RMS tracking error / mean |ΔPWM| per tick = N 1: 7–8 / 77–82, N 5: 10–11 / 15–16, N 8: 12–13.5 / 10.6, N 10: 15–16 / 8–9, N 20: 33–45 with 45–55 % overshoot (too much lag). At 5–20 mm/s the old 1-tick estimate read < `STILL_SPEED_MMS` 54–88 % of the time.
  - Duty is clamped to `PWM_MAX` = `PWM_PERIOD` × `MOTOR_RATED_V` / `MOTOR_SUPPLY_V` = 3000 × 6 / 8.3 = 2168, so the average motor voltage stays ≤ 6 V even on a full battery (less as it drains; there is no battery ADC). `PWM_PERIOD` is now `PWM_ARR` + 1 (it was `PWM_MAX` + 1; lowering `PWM_MAX` alone would have broken the 100 % pin of the drive/brake scheme).
  - **`motor_char.c/.h` + `tools/motor_char_report.py`** measure the new motor (procedure: `docs/motor-characterization.md`). Since 2026-11-29 (user: "USB only, run tests 1–5 in sequence, 0.3 s beep at start and end of each, 5 s preparation between tests, record in the ISR, send to the PC over USB CDC at the end") there is no menu and no UART/HC-05 use at all.
    - `main.c`: `Motor_Char_Sequence(CHAR_RUN_STAND)` before `while(1)`, `Motor_Char_Poll()` inside it (`ModeManager_*` commented out), and `Motor_Char_Tick()` in the TIM9 callback right after `Motor_Speed_Tick()`.
    - `tests` is a bit mask (bit k − 1 = test k; `CHAR_RUN_STAND` 1–3, `CHAR_RUN_FLOOR` 4–5, `CHAR_RUN_ALL`, or single `CHAR_RUN_*`; user request 2026-11-29 "run the first 3 tests separately"). Disabled tests are skipped entirely (no wait, no beep, not dumped); `#CH_ALL` carries the count and the mask. Suggestions live only in RAM for one run, so a floor-only run's test 5 uses the `pid.c` gains (old motor) unless they were updated from a stand run. Sim: 0x07 → 6 beeps, 3 tests, 48 s; 0x18 → 4 beeps, 16 s, test 5 on `pid.c` gains; 0x1F unchanged.
    - Sequence: for each test, wait `CHAR_PREP_MS` 5 s → (before test 5, `CHAR_AUTO_GAINS`: load the suggested gains into RAM) → wait until `!robot_lifted` (moving the robot from the stand to the floor locks it; up to `CHAR_READY_MAX_MS` 15 s, else 3 × 100 ms beeps and the test is skipped) → 50 ms accel baseline → `BUZZER_ON` 0.3 s → run → 0.3 s beep → silent analysis (`Out_None`) to update the suggestions. Then `Motor_Stop`, `CDC_WaitHost`, dump everything. Tests 1–3 on a stand (power on there), 4–5 on the floor.
    - Test 1 is fixed-time now: motors coast for `CHAR_ENC_TIME_MS` 15 s, the user turns each wheel 10 times between the beeps, the report says ~700 = right, ~1400 = set 140, ~−700 = flip `ENC_*_SIGN`. Lifted is not an abort during coast.
    - Log: 16 B samples (counts since test start exactly as `Motor_Speed_Tick` read them via `Motor_EncoderCounts`, pwm L/R for the next period, ref (both wheels equal), gz×10, (ax, ay − baseline)/`CHAR_IMU_DIV` 32 as int8 = 7.8 mg, ±1 g, seg|flags, test). All 5 tests stay in RAM: `ch_log` 2400 samples + the 36 KB `spin_rec` of `Gyro_Spin_Calibrate` borrowed via `Spin_BorrowBuffer` (only when it isn't running; a later spin calibration overwrites it) = 4650; a full sequence uses ~4200–4500. Decimation: test 1 100 ms, test 2 20 ms, tests 3–5 2 ms; test 3 holds 0.4 s. RAM 113.7 KB of 128 KB.
    - PID meas and I term are not logged; the report script re-runs the firmware velocity loop tick by tick (window estimator, ramp, `PID_Compute` with the gains recorded per test, anti-windup, `Wheel_PID`, the hook's ordering) and compares its PWM with the logged one. On the sim it matched to ≤ 1 duty with 0/2448 ref mismatches.
    - USB: `CDC_Print` drops lines after 20 ms and `CDC_Transmit_FS` sends later from the caller's buffer, so the dump goes through the new `CDC_WriteWait` (main.c: wait for `TxState` 0, copy into its own 512 B buffer, send; 0 on timeout) with lines batched into ~500 B packets; a stalled PC (> `CHAR_USB_TIMEOUT_MS`) aborts the dump. `cdc_rx_count` (USER CODE in `usbd_cdc_if.c` `CDC_Receive_FS`) counts received bytes: any byte → `Motor_Char_Poll` dumps again. Format: `#CH_ALL`, per test `#CH_BEGIN`/`#CH_PARAM` (incl. the gains used and `GAINS_SUGGESTED` 0/1/2)/`#CH_SEG`/summary/`CH_COLS`/`CH,...`/`#CH_END,<n>,<16-bit sum>`, `#CH_ALL_END`.
    - tau = intercept of a line fit x(t) = v_ss·(t − tau) on the last third of a settled step (the 63 % crossing is biased early by count noise, and subtracting "time to first count" was wrong: that is mostly the time to travel one count). Suggested gains: Ks/Kf from test 5 (loaded) else 2, tau from test 4 else 3 (50 % step preferred), Ka = Kf·tau, Kp = `CHAR_KP_PER_KF` (1, the old verified Kp 5 / Kf 5) × Kf, Ki = Kp/tau.
    - Host sim (`scratchpad/charsim`: real `pid.c` + `motor_char.c`, mock `main.h`, model wheels with known Ks/Kf/tau, stiction, brake/coast, traction 9000 mm/s², accel chip axis at 30°, scenario switched by `Motor_Char_Running()`, `robot_lifted` 7 s while moving to the floor). Beeps: 10 × 300 ms; 5.05 s between tests; test 4 waited for set-down; with 25 s lifted test 4 was skipped (3 short beeps) and test 5 used tau from test 3. UART 0 B and `CDC_Print` 0 B during the run, 174 KB over USB at the end, identical re-dump on a received byte. Recovered: 700 counts per 10 hand turns; stand Ks/Kf 148–151/1.200 and 173/1.258 (model 150/1.20, 170/1.26); stand tau 24–25/28 (25/28); floor tau 70/74 (70/75); loaded Ks/Kf 230/1.233 and 256/1.294 (220/1.25, 245/1.31); accel axis 30°, encoder/IMU ratio 0.98. Old `pid.c` gains on that model: RMS 53 mm/s, |ΔPWM| 30; suggested: 11–15 and 8–9. Stiction prints ~40 PWM high (ramp moves while waiting for a count); "a max (80 ms fit)" underestimates short-tau starts, v/tau is closer.
    - The report script is pure Python (no numpy/matplotlib on this PC): `--port COMx` (uses `serial_for_url`, so `socket://` works for tests; sends `d` after 5 s of silence in case the robot already dumped), saves `tools/logs/char_<time>.txt` (gitignored), one HTML section per test (test 1: revolutions chart only), Savitzky-Golay derivatives of position (40/80/160 ms; 100/100/180 ms on the 20 ms sweep log) with ±2σ quantization bands, IMU forward axis by PCA of (ax, ay) during strong accel, 9 inline-SVG charts with hover, `--compare` overlays runs. Tested against a fake robot over TCP (file identical to the dump). Its chart JS ran clean against a stub DOM; the pages have not been looked at in a browser.
  - **First hardware runs (2026-11-29, `CHAR_RUN_STAND`, on a stand), saved in `docs/motor-data/` (CSV + HTML, README there):**
    - Run 1: left wheel 0 counts in every test although `pwm_l` went ±2168 (motor or encoder path; cause not identified). Unusable.
    - Run 2: both wheels counted. No-load at `PWM_MAX` (6 V) 3314/3740 mm/s forward (if `ENCODER_CPR` 70 is right).
      - Fits: left forward 191 + 0.610·v, reverse 339 + 0.568·v (excluding −650, still stuck at 38 mm/s); right 81 + 0.560·v / 97 + 0.554·v.
      - tau (50 % step) 57/67 ms; right 13–25 % faster than left at the same duty.
      - From rest, fixed levels stick (left reverse up to −650, right forward up to 650 in run 1), while a slow ramp starts both at ~216: position-dependent mechanical sticking suspected.
      - Hand test gave 617 and 781 counts on the right (0 on the left), so 70 vs 140 is still open.
    - Run 3 repeated run 2: refit the same way (|v| ≥ 100), left forward 165/0.604 vs 191/0.610, reverse 329/0.572 vs 339/0.568 (the left reverse +150 PWM is real), right within 1 %; tau L 56–59, R 66–67 ms.
    - **`pid.c` stand gains (2026-11-30, from runs 2 + 3, no-load; replaced by the floor set below):** L Ks 220 Kf 0.597 Ka 0.0340 Kp 1.79 Ki 10.5; R Ks 91 Kf 0.554 Ka 0.0366 Kp 1.66 Ki 8.4, i.e. Ka = Kf·tau, **Kp = 3·Kf**, Ki = Kf/tau, left Ks between its forward (178) and reverse (334) fits. Chosen from 14 candidates in the sim (wheel model = averaged fits incl. the left asymmetry; `tune.py`):
      - left RMS for floor load ×1 / ×2 / ×3: Kp = Kf 24/36/61 mm/s (0/2/5 unsettled stages, |ΔPWM| 4.5); Kp = 3·Kf 20/21/35 (0/0/0, |ΔPWM| 10–11);
      - still stable at Kp = 6·Kf, so about 2× margin. The sim has no gear backlash or uneven encoder edges: drop to Kp = 2·Kf if the wheels whine.
      - `CHAR_KP_PER_KF` is now 3 and `CHAR_KI_PER_KF` 1 (Ki = Kf/tau), so the floor run suggests the same form.
    - Previous sets: 2026-11-29 from run 2: L 265/0.589/0.0336/0.589/10.3, R 89/0.557/0.0373/0.557/8.3. Old motor: Ks 80/85, Kf 4.98/5.12, Ka 0.174/0.176, Kp 5, Ki 150.
    - **Test 4 reworked (2026-11-30, user agreed).**
      - Problems found in the full-sequence sim:
        - the old 50 %/100 % floor steps (~1.5/3 m/s with this motor) never settled within 400 mm, so no floor tau was measured and the suggestion fell back to the stand tau;
        - the same duty on both wheels made the robot turn 200–220° at low duty (left Ks ~2× right).
      - Now each floor step drives both wheels open-loop at their own feedforward duty `Ks + Kf·v` for `CHAR_STEP_FLOOR_MMS1/2` = 400/900 mm/s (new segment kind `SEG_PWM2`, `Ff_Duty`; ~20/35 % duty), with `CHAR_STEP_DIST_MM` 500 and `CHAR_FLOOR_MAX_MM` 1200. Test 3 keeps 50/100 % (`CHAR_STEP_STAND_PCT1/2`).
      - Sim, floor load ×1/×2/×3: both steps give tau for both wheels, 58/68, 113/129, 158/175 ms (model 57/66, 114/132, 171/198); heading change −57°, −16°, +23°; no aborts. The full sequence then suggests from the floor tau.
      - Max samples ~4500 of 4650.
    - Sim with a wheel model built from these numbers (including the left asymmetry; `sim.exe <lift> 0x10 x <tau factor>`), PID test on the new gains:
      - no-load floor: RMS 22/16 mm/s, overshoot 9–26 % (46 % on the left's first step from stiction), settle 70–190 ms;
      - tau ×2 / Ks ×1.25: RMS 37/29, 22–38 mm/s still off at the end of 350 ms stages;
      - tau ×3 / Ks ×1.5: RMS 62/53, many stages never inside ±40.
      - So they are a starting point only: run `CHAR_RUN_FLOOR` (test 5 runs on these gains and prints loaded Ks/Kf with the floor tau).
    - **Run 4, on the floor (2026-11-30 00:24, `CHAR_RUN_FLOOR`, test 5 on the stand gains; `docs/motor-data/2026-11-30_lan4_san`):**
      - Test 4 step 1 (FF duty 458/312) did not move either wheel. Step 2 (757/589) was still accelerating after 800 ms (367/365 mm/s), so the firmware got no tau.
      - A hand fit of first order + delay to step 2's position (scratchpad script, not in the report tool): L v_ss ~621 mm/s, tau ~820 ms, delay 24 ms; R ~537, ~630 ms, 44 ms (position RMS 1.0/0.8 mm). Floor tau is 10–14× the stand tau (robot inertia through a low gear ratio), floor Ks = duty − Kf·v_ss ≈ 384/292. One unsettled step only: ±30 %.
      - Test 5 on the stand gains: RMS 100/100 mm/s, 44–46 % overshoot at 400→600, many stages unsettled, left never reached −300. Stage ends are still accelerating, so test 5's steady fit (430 + 0.747·v / 311 + 0.580·v, residual 524/443) is not usable.
    - **`pid.c` floor gains (2026-11-30, from run 4):** L Ks 384 Kf 0.607 Ka 0.423 Kp 3.64 Ki 4.44; R Ks 292 Kf 0.554 Ka 0.297 Kp 3.32 Ki 5.27, i.e. Ka = 0.85·Kf·tau_floor, **Kp = 6·Kf**, Ki = Kp/tau_floor.
      - Chosen in `scratchpad/charsim` with the measured floor model (`sim.exe 0 0x10 x 1 <gains> 0.82,0.63,384,292`; floor reverse Ks additive: stand reverse + the floor increase). The stand gains on this model give RMS 115/98, matching the real 100/100.
      - Nominal RMS 13/8 mm/s; worst of tau ×0.6/×1.4 and Ks ±20 % is 40 (tau ×0.6); |ΔPWM| 21–30 per tick. Stand gains: 115/98, worst 143. Kp 3·Kf with floor Ks/Ka: 20/9, worst 67. Ka = 1.0·Kf·tau: worst 56 (tau ×0.6); 0.7: 52 (tau ×1.4). Kp 10·Kf (Ka ×0.7): worst 35 but |ΔPWM| 32–41.
      - Not run on hardware yet. Not for test 5 on a stand: Ka is ~12× the no-load value.
      - `motor_char`'s suggestion rule is unchanged (`CHAR_KP_PER_KF` 3, `CHAR_KI_PER_KF` 1, Ka = Kf·tau). A `CHAR_RUN_FLOOR` run has no test 2, so test 5 runs on the `pid.c` gains. With these Ks, test 4's FF duties become 627/514 and 930/791, so step 1 should now move; step 2 still won't settle within 800 ms.
    - **Current `pid.c` gains (2026-12-01, user: "adjust the PID to fit this data"):** L Ks 384 / **Ks_rev 600** (660 at first, same day) / Kf 0.607 / Ka 0.349 / Kp 6.07 / Ki 7.40; R Ks 292 / Ks_rev 0 (= Ks) / Kf 0.554 / Ka 0.244 / Kp 5.54 / Ki 8.79. That is Kp = 10·Kf, Ki = Kp/tau_floor, Ka = 0.7·Kf·tau_floor, plus a new per-direction `Ks_rev` field in `PID_TypeDef` (0 means use `Ks`).
      - Data: two `CHAR_RUN_STAND` runs that day (`tools/logs/char_20261201_093054` and `_094105`, firmware still at CPR 70, halved to 140 units). Kf and stand tau match the old set, so Kf is unchanged.
      - The left wheel in reverse needs ~350 PWM more than forward at low speed (fits 504 + 0.485·v vs 152 + 0.602·v). From rest it sticks up to duty −650. On 29/11 the gap was only ~150, so it is getting worse. This is mechanical; `Ks_rev` only compensates.
      - Right forward Ks varied 80 vs 158 between two runs 10 minutes apart.
      - Sim (`scratchpad/charsim/tune3.py`, test 5 on the floor model: this stand data + 30/11 floor tau 0.82/0.63 s, floor Ks 384/292, floor left reverse 736; variants tau ×0.6/×1.4, floor Ks ±20 %):
        - Old set: nominal left RMS 25 mm/s, and the 0 → −300 step never settled on the left (51 mm/s error).
        - `Ks_rev` 660 alone: nominal RMS 11, worst 45.
        - Chosen set: nominal 9.9/8.2, worst 30/26 (tau ×1.4), overshoot ≤ 19 %, mean |ΔPWM| 21–25 per tick.
        - At CPR 70 this Kp jittered 32–41 per tick and was rejected. At 140 the quantization noise halves, so the jitter now equals the old set's at 70.
        - Kp 8·Kf: worst 37–42.
      - Regression in `sim_yawf` (encoder now from `ENCODER_CPR`, same plant, ROT 0.3 / YAWF 650): Straight_Test 3 × 2 m and Curve_Test are the same as with the old set.
      - Back_Align push twists > 2.5° happened in 6/12 runs vs 4/12 with the old set. That is the known unreliable push model of that sim, so it is not conclusive.
      - The report tool's PID replica handles `KSR_L/R` (0 PWM mismatch on the sim log). motor_char's suggested gains set `Ks_rev` 0.
      - Fallback if the wheels whine or vibrate on hardware: Kp 6·Kf (L 3.64/4.44/Ka 0.423, R 3.32/5.27/0.297), keeping `Ks_rev`.
      - **Stand run with this firmware (2026-12-01 09:59, `tools/logs/char_20261201_095921.txt`, CPR 140, `CHAR_RUN_STAND`, no closed-loop test):**
        - Top speeds 3300 (left forward) / 3558 (right reverse) mm/s match the TI1 runs, so CPR 140 is confirmed. Left forward 158 + 0.610·v, tau 60/71 ms: unchanged.
        - Left reverse only 302 + 0.587·v this time (~145 above forward, like 29/11; ~350 that morning), so the left reverse friction varies between runs.
        - Sim with both levels: `Ks_rev` 530/600/660 gives nominal left RMS 11.1/12.6/14.5 (low friction) and 12.5/10.6/9.9 (high), and reverse steady error −5/−13/−24 and +13/+6/−2 mm/s. **600** was set as the middle.
        - **Right wheel forward stalled during the sweep:** at duty 1517–1951 its counts nearly stopped for 0.1–0.5 s at a time (speed 270–900 instead of ~2500 mm/s), then spun up again at the motor's own rate. Reverse and the later 2168 step were normal. That points to something mechanical rubbing or blocking (the stand, a cable, the tire), not the encoder. Not resolved.
        - Hand test: left 1307, right 1193 counts (9.3 / 8.5 turns at 140), both times ~1194 on the right. Whether exactly 10 turns were made is unknown.
      - **Predicted closed-loop behaviour** (user asked for response, overshoot and stability; the stand run has no closed-loop data, so these are model predictions):
        - Linear margins (`scratchpad/charsim/margins.py`: discrete PI, ZOH, first-order motor, 10-tick window, LPF 0.3, half-sample delay). On the floor: PM 69–80°, GM 15–24 dB, crossover 1.4–4 Hz, for tau ×0.6–1.4. **On the stand (tau 60/71 ms): PM 0–8°, GM 0.1–1.3 dB, i.e. nearly oscillating.** The fallback Kp 6·Kf gives PM 30–37° on the stand.
        - charsim test 5 with today's stand model + 30/11 floor model:
          - Floor nominal: the 90 % rise of 86–96 ms is set by the 2000 mm/s² ramp; overshoot 8–10 % (about one 16 mm/s count); settles in 78–88 ms up and 132–140 ms down; mean error ≤ 11 mm/s.
          - tau ×0.6: overshoot 15–19 %. tau ×1.4: settling up to 236 ms, error up to 28 mm/s.
          - **Stand: overshoot 53–82 %, some steps never settle. Do not run test 5 on the stand with this set.**
      - **Not run on hardware.**
  - The other motor-specific numbers below (stiction, ~550 mm/s at `PWM_MAX`, `MAX_SPEED_MMS`, `CURVE_WHEEL_MAX_MMS`, the old PID tuning history) are from the **old** motor.
  - Values measured on 2026-10-09: 29.24/29.03 mm. The nominal 30 mm tires compress under the robot: 1 m by encoder was really about 970 mm. With the gyro holding heading, the encoders showed the right wheel about 0.72% smaller.
  - The L/R values came from (encoder heading − gyro heading)·W / distance, split evenly so the mean is kept. The mean needs a tape-measured distance.
  - `Kf`/`Ka` were rescaled by 30/D per wheel so the feedforward PWM is unchanged.
  - When the wheels physically change, also scale the PID gains and `MAX_SPEED_MMS` by old/new diameter, because the same PWM now produces a different speed in mm/s.
- **Accelerometer on this board:** at rest on a flat floor it reads ax +0.16, ay +0.15, az −1.17 g, so |a| = 1.19 g instead of 1.00. Never compare az to a fixed +1 g window (e.g. 16384 LSB): compare against `lift_ref`. The range is ±8 g (`ACCEL_LSB_PER_G` 4096) since 2026-10-22, so convert raw values with the define, not with 16384. The chip is mounted upside down (roll ≈ 173°, consistent with `YAW_SIGN` = −1) and has accel offsets of roughly 0.15–0.17 g. Pitch/roll therefore read about 7–8° off. They aren't used for control, so this is harmless for now. If pitch/roll are ever needed, do a 6-position accel offset calibration first.
- **Hardware results from the removed `Straight_IMU_Test` (2026-10-09):**
  - UART/Bluetooth has no effect: 0 encoder pulses while transmitting, IMU noise ×0.9–1.1, TIM9 period 1995.9–2000.2 µs, `Motor_Speed_Tick` at most 38 µs (1.9% CPU).
  - Driving at 250 mm/s versus standing still, std ratios: Gz ×95–100 (about 6 °/s), Gx ×40, Gy ×155 (8.6 °/s, the robot pitches), Ax 51 mg, Az 22–28 mg.
  - Gz peaks at 2.75/5.5/8 Hz (1/2/3× wheel revolution) and 27.5 Hz (10× wheel, probably the motor or gear if the ratio is 10:1).
  - Rectification is negligible: the mean Gz while driving matches the mean at rest.
    - Caveat: that run had the gyro heading loop closed, which forces the mean of (Gz − offset) to about 0. A bias that appears only while driving would therefore be hidden in it, showing up as a real physical turn instead.
    - On 2026-10-10 the user reported the robot ending about 5° right after a single 1 m straight. Not resolved yet. The candidates are (a) a gyro bias while driving, which gives an arc with the final body heading rotated, or (b) start misalignment, which gives a straight diagonal path with the body still parallel to its start. A forward-then-reverse run on the same absolute heading tells them apart: (b) retraces its path, (a) does not.
- **Robot shake at about 2.7 Hz (one wheel revolution at 250 mm/s) is mechanical.** The gyro shows a yaw spike once per revolution that the encoders don't. In simulation, 4× the heading gains only reduced it by about 10%, so check the wheels (run-out, tire seating, loose hub) rather than retuning. The 2026-10-10 `PID_Test` logs locate the problem on the **left** wheel: a tight spot once per revolution (see the tuning data).
- **Speed variables:** the only wheel speeds are `speed_*_mms` (mm/s, filtered, in `pid.c`). The old `speed_*_ms`/`print_Velocity()` and the stale `extern`s in `stm32f4xx_it.c` are gone. `stm32f4xx_it.c` contains only the CubeMX handlers that call into HAL.
- **USB printing must never block:** the robot runs on battery without a PC.
  - `CDC_Print()` returns immediately when USB isn't enumerated. It returns after at most 20 ms when the host isn't reading (COM port closed), then drops lines instantly until the host reads again.
  - Before this fix it retried forever. `CDC_Transmit_FS` also dereferences `pClassData` without a NULL check, so when unplugged it read garbage and returned BUSY. The result was that the robot froze at the first print (e.g. after one `PID_Test`).
  - `PID_Test` deliberately calls `CDC_WaitHost()` before dumping its report. That blocks, with the motors braked, until a terminal actually opens the port, so a floor run without a cable can be read out afterwards.
  - For anything else, never call `CDC_Transmit_FS` directly; use `CDC_Print`.
- **ADC start order:** `ADC_IR_Start()` starts the ADC DMA *before* the TIM4 trigger. In the other order, a trigger can land after ADON but before DMA is enabled. That causes an overrun (OVR), and since the ADC IRQ isn't enabled, DMA requests stay blocked and `adc_value[]` freezes. `adc_value` is sized `ADC_IR_CHANNELS` (4), which must match the CubeMX `NbrOfConversion`.
