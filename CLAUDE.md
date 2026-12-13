# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

This is the firmware for a 16×16 micromouse robot on a custom STM32F411CEU6 board (Cortex-M4F, 60 MHz).
- Toolchain: STM32CubeIDE 1.19, CubeMX 6.15, HAL F4 1.28.3, GCC 13.3.
- Code comments are in Vietnamese. Every string sent over UART/USB is Vietnamese **without diacritics** (ASCII).

Where the details are:
- **`docs/`** (Vietnamese) describes the *current* code, and is the reference for design details.
  - `docs/README.md` has a dated changelog (§1), the doc map (§2) and what has **not** been verified on hardware (§4).
  - Suggested reading order: `architecture.md` → `maze-run.md` → `data-flow.md` → `business-flows.md`.
  - Look up functions in `function-reference.md`; pins and tunables in `hardware-integration.md`.
- **`CLAUDE_HISTORY.md`** is the former 231 KB CLAUDE.md. It has dated notes up to 2026-12-01: why each mechanism and value exists, hardware logs and sim results. Grep it by define or function name. Its numbers are often out of date.
- `AGENT_HANDOVER.md` (Vietnamese) is an agent handover snapshot from 2026-12-02. Its working rules are folded in below.

## Working with this user

- Reply in Vietnamese.
- Do exactly the requested scope.
  - When asked to analyse a log or a bug, analyse and propose, and **ask before changing code**.
  - For vague behavioural requests, ask with concrete options and say which one you recommend.
- Don't commit, push or create branches unless asked. Never run `git checkout -- <file>`, `git reset --hard`, `git clean` or `git stash` over the user's work.
- **Don't edit `Core/Inc/app_config.h` or the `/* USER CODE BEGIN WHILE */` block of `main.c`** to build or test another variant. The user changes both constantly in the IDE, and a `sed` toggle once overwrote their settings. Compile the other variant out of tree instead (see below).
- Only edit `docs/` when asked.
- End each task with a short Vietnamese report:
  - what changed, with file links;
  - how it was checked (build warnings, simulation);
  - that it has **not been run on the robot**, when that is the case;
  - that it is **not committed**.
- Respect these user decisions (context in `CLAUDE_HISTORY.md`):
  - Front-wall alignment in the maze stays off (`MAZE_ALIGN_ON_FRONT_WALL` 0).
  - The "false front-wall stop" fixes were reverted at the user's request. Don't re-add them without asking.
  - MODE 1 error recovery forgets the walls of the most recent cells and continues. It does not back up.
  - The periodic back-wall push is off (`MAZE_ALIGN_EVERY_TURNS` 0, user decision 2026-12-11). The robot still pushes against the back wall after a dead-end U-turn (`MAZE_BACK_ALIGN_ON_UTURN` 1).

## Build, flash, verify

There is no test suite or linter. Verification means:
- a build with **0 warnings** (keep it that way);
- host simulation;
- hardware tests, which the user runs.

The managed-build makefiles are generated into `Debug/`, which is gitignored. `make` and the toolchain come bundled with CubeIDE and are not on PATH. From Git Bash at the repo root:

```bash
TC=/c/ST/STM32CubeIDE_1.19.0/STM32CubeIDE/plugins
export PATH="$TC/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.13.3.rel1.win32_1.0.0.202411081344/tools/bin:$TC/com.st.stm32cube.ide.mcu.externaltools.make.win32_2.2.0.202409170845/tools/bin:$PATH"
make -C Debug -j8 all 2>&1 | grep -E "warning|error|^ +[0-9]+"   # -> Debug/version1.elf; must print no warnings
```

- **Image size changes with what `main.c` currently calls**, because `--gc-sections` drops uncalled functions.
- **Regenerate the makefiles** after adding or removing a `.c` file, or after changing `.cproject`. `Debug/**/subdir.mk` and `Debug/objects.list` only list the sources that existed at the last IDE build, and a missing module shows up as `undefined reference` at link time. Either:
  - build once in the IDE (press Refresh, F5, first for files created outside it); or
  - close the IDE (it holds a workspace lock) and run `C:\ST\STM32CubeIDE_1.19.0\STM32CubeIDE\headless-build.bat -data C:\Users\ADMIN\STM32CubeIDE\workspace_1.19.0 -build version1/Debug`.
- **Compile another variant out of tree with `-D` overrides.** Every switch in `app_config.h` is `#ifndef`-wrapped, so `-DAPP_MAZE=1 -DAPP_TESTS=0` (etc.) selects a variant without touching the file. Don't put a copied `app_config.h` first on `-I`: the headers in `Core/Inc` include it with quotes, so their own directory wins and the copy is ignored. Compile every module, then link against the vendor objects, because compile-only checks miss `undefined reference` and gc-related surprises:
  ```bash
  T=$(mktemp -d); D="-DAPP_MAZE=1 -DAPP_TESTS=0"   # Maze_Run; Hardware_Test = -DAPP_MAZE=0 -DAPP_TESTS=1
  cd Debug && for f in ../Core/Src/*.c; do
    arm-none-eabi-gcc $f -c -o $T/$(basename $f .c).o $D -I../Core/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc \
      -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include \
      -I../USB_DEVICE/App -I../USB_DEVICE/Target -I../Middlewares/ST/STM32_USB_Device_Library/Core/Inc \
      -I../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 \
      -mfloat-abi=hard -std=gnu11 -g3 -O0 -Wall -DDEBUG -DUSE_HAL_DRIVER -DSTM32F411xE -ffunction-sections \
      -fdata-sections --specs=nano.specs; done
  arm-none-eabi-gcc -o $T/v.elf $T/*.o $(grep -v '^"\./Core/Src/' objects.list | tr -d '"') -mcpu=cortex-m4 -mthumb \
    -mfpu=fpv4-sp-d16 -mfloat-abi=hard -T../STM32F411CEUX_FLASH.ld --specs=nosys.specs --specs=nano.specs \
    -Wl,--gc-sections -static -u _printf_float -Wl,--start-group -lc -lm -Wl,--end-group && arm-none-eabi-size $T/v.elf
  ```
  Anchor the `grep -v` to `^"./Core/Src/`: a bare `Core/Src` also drops `Middlewares/.../Core/Src`.
  If a warning comes from the user's own `main.c` selection (for example a call to a test whose group is switched off), report it; don't fix it.
- **Flash only when the user asks:** `"$TC/com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_2.2.200.202503041107/tools/bin/STM32_Programmer_CLI.exe" -c port=SWD -w Debug/version1.elf -v -rst`.
  - The linker script gives the image only 384 KB, so Flash sector 7 (the saved maze map) is never part of it. A normal flash keeps the map; a full chip erase wipes it.
  - To debug interactively, use the IDE launch config `version1 Debug.launch`.
- Compiler settings: Debug `-O0 -g3`, Release `-Os`, `-std=gnu11 -Wall`, hard-float `fpv4-sp-d16`, newlib-nano with `-u _printf_float` (so `%f` works in `snprintf`).

**Hardware tests** are standalone functions, compiled only with `APP_TESTS` 1. The user enables one at a time in the `WHILE` block of `main.c`, together with its `*_Poll()` if it has one. Prototypes stay in `pid.h` / `motor_char.h`; `hw_tests.h` includes those and declares the rest.
- `Core/Src/hw_tests_motion.inc` (group `APP_TEST_MOTION`): `Straight_Test`, `Curve_Test`, `Curve7_Single_Test`, `Diag_Zigzag_Test`, `Back_Align_Test`, `Gyro_Wall_Test`, `Wall_Scan_4Cells_Test`, `Max_Accel_Brake_Test`, `Maze_FullExplore_Loop_Test`; also `Gyro_Spin_Calibrate` (`APP_TEST_GYRO_CAL`) and the old tests (`APP_OLD_TESTS`). `pid.c` `#include`s it at its end, so it is the same translation unit and can use `pid.c` statics; it is not compiled on its own.
- `hw_tests.c`: `MPU6500_Test` (`APP_TEST_GYRO_CAL`) and the shared RAM buffer. `motor_char.c`: `Motor_Char_Sequence` (`APP_TEST_MOTOR_CHAR`).
- Live prints `print_LED()` and `print_mpu6500()` are always available.
- Most of them record into RAM from the TIM9 ISR. They then wait for the PC (`CDC_WaitHost`) and dump `#CH_*` CSV over USB CDC.
- **All test logs share one static buffer** in `hw_tests.c`, sized for the largest enabled group (`HWT_BUF_BYTES`; ~80 KB with everything on). A test borrows it with `HwTest_BufAcquire(owner, bytes)` (zeroes it, takes ownership), attaches its ISR pointer and record flag with IRQs off, and detaches them after printing. `*_Poll()` re-dumps only while `HwTest_BufOwner()` is still that test. Each borrow site has a `_Static_assert` (`HWT_ASSERT_FITS`). The ISR hooks in `pid.c` (`HWT_ST_REC()`, `HWT_WALLSCAN_LOG()`, `HWT_MAXPERF_STEP()`, `HWT_SPIN_REC()`) are empty macros when their group is off.
- `python tools/motor_char_report.py --port COMx` saves `tools/logs/char_<time>.txt` plus an HTML report. It is pure Python; only `tools/curve_geom_design.py` needs numpy and matplotlib.
- Procedure: `docs/motor-characterization.md`. Measured data: `docs/motor-data/`.

**Host simulation harnesses are not in the repo.** They are in an old session's scratchpad: `C:\Users\ADMIN\AppData\Local\Temp\claude\1a43b02a46cf0dea\657eb6f5-9ee2-45d7-8d5d-2b826a9cd777\scratchpad\`.
- That is a Temp folder, so it may disappear, and the harnesses may lag the current code. Offer to copy them into the repo if the user wants to keep them.
- **As of 2026-12-11, `hsmsim/mock/` (the mocked HAL headers) is empty**, so `hsmsim` no longer builds. It must be recreated before any simulation.
- They compile the real firmware sources against a mocked HAL with MSYS2 gcc (`/c/msys64/ucrt64/bin/gcc`). Their scripts patch a **copy** of the sources.
- The harnesses:
  - `hsmsim/`: the whole robot in a ray-cast maze. Scripts: `run2.sh`, the 13-maze regression `sweep13.sh`, and `summ.sh`. The target is 13/13 runs complete, 0 errors, and wall contact only during the intended back push.
  - `charsim/`: the test build (`Straight_Test`, `Curve_Test`, motor_char).
  - `flashtest/`: the real `flash_storage.c` on a mock sector.
  - `curve2/`: Python calculators for curves and thresholds.
- Invocation details: `AGENT_HANDOVER.md` §7.
- Competition mazes are in `Simulator/mazefiles/classic/` (gitignored). `Simulator/mms-c/` is a host-side algorithm template for the mms simulator; it is never compiled into the firmware.

## CubeMX rules

- **`version1.ioc` is the source of truth** for pins, clocks, peripherals, DMA and NVIC. Change peripherals there and regenerate. Never hand-edit:
  - the `.ioc` text;
  - `MX_*_Init()`;
  - `stm32f4xx_hal_msp.c`;
  - the IRQ handler bodies in `stm32f4xx_it.c`;
  - `USB_DEVICE/Target/`.
- Regeneration keeps only code inside `/* USER CODE BEGIN x */ … /* USER CODE END x */`, and `DeletePrevious=true` deletes generated files that are no longer needed. The application modules are not touched. Put new `#include`s in `USER CODE BEGIN Includes`.
- **Never enable "Generate peripheral initialization as a pair of .c/.h files per peripheral".** It would generate its own `Core/Src/adc.c` and overwrite the IR module.
- `Drivers/` and `Middlewares/` are vendor code; don't modify them. When CubeMX enables a new HAL module, a CLI build also needs it in `Debug/Drivers/.../subdir.mk` and `objects.list`, or a regenerate.
- User code in `main.c` lives in these blocks:
  - `PFP`: the print helpers `CDC_Print`, `CDC_WriteWait`, `CDC_WaitHost`, `UART_Print`, `UART_TryRead`.
  - `2`: start-up order `ADC_IR_Start()` → `Motor_Init()` → `Robot_FSM_Init()` (full build only) → `HAL_TIM_Base_Start_IT(&htim9)`. TIM9 starts last so the ISR never sees an uninitialised module.
  - `WHILE`: the main loop.
  - `4`: the TIM9 callback.

## Architecture

### Build variants (`Core/Inc/app_config.h`)
- **`APP_MAZE` 1: the full robot.** A hierarchical state machine (HSM) in `robot_hsm.c` runs everything. `while(1)` only calls `Robot_MainExecute()`, and the TIM9 callback only calls `Robot_ISR_2ms_Update()`.
- **`APP_MAZE` 0: the test build.**
  - `robot_hsm.c`, `solving_maze.c`, `mode_manager.c` and `flash_storage.c` compile to empty (`#if APP_MAZE`). Their headers stay, because `pid.c` uses `BUZZER_*` and `UI_IR_*` from `mode_manager.h`.
  - TIM9 runs `Motor_Speed_Tick()` + `Motor_Char_Tick()` + `MPU6500_Tick()`, `MPU6500_Setup()` runs before `while(1)`, and the blocking motion API works.
- Every switch is `#ifndef`-wrapped, so a CubeIDE build configuration or `-D` can override it. The default in the file is `APP_MAZE` 0.
- **`APP_TESTS`** (default: `!APP_MAZE`) controls all hardware tests, their shared buffer, their ISR hooks and the `test_override_isr` branch. With 0, tests cost 0 bytes of RAM. Sub-groups default to `APP_TESTS`: `APP_TEST_MOTOR_CHAR`, `APP_TEST_GYRO_CAL`, `APP_TEST_MOTION`.
- **`APP_OLD_TESTS`** (default 0, needs `APP_TEST_MOTION`) controls the old-motor tests (`PID_Test`, `Smooth_Turn_Test`, `Rectangle_Test`).
- **`APP_MAZE_LOG`** (default 0) compiles the HSM flag trace (`trace_buf`) and the collision waveform log (`cl_log`). Recording and printing also need the runtime bit `FEAT_MAZE_LOG`.
- `app_config.h` `#error`s on contradictory combinations.
- The `WHILE` block of `main.c` runs only `Robot_MainExecute()` when `APP_MAZE && !APP_TESTS`; otherwise it runs the user's test lines.
- `pid.c` uses `MOTION_HSM` (= `APP_MAZE`) to choose how motions are driven.
- With `APP_MAZE` 1 and `APP_TESTS` 1, a standalone test can borrow TIM9 by setting `test_override_isr`. The ISR then runs the test-build tick instead of the HSM. Core code checks it through `TEST_OVR_ACTIVE()` (`pid.h`), which is constant 0 without `APP_TESTS`.

### Two execution contexts
- **TIM9 update ISR, every 2 ms (`CONTROL_DT`):** all of the control work. It must never block, print or touch Flash (see Gotchas). It keeps time only by counting ticks (`g_robot.tick_2ms`).
- **Main loop:** all the slow work: prints, Flash saves, maze planning, buzzer patterns. While the robot moves, the main loop must stay fast. A chained curve is decided at the sense point, and there are only a few tens of ms between that point and the start of the arc.

### HSM (`robot_hsm.c/.h`, full build)
- **State encoding.** `g_robot.state` is 16 bits: `HSM_STATE(super, group, leaf)` = Super[15:12] | Group[11:8] | Leaf[7:0]. The full list is in `robot_hsm.h`. Super states:
  - BOOT;
  - STANDBY: idle, the mode-selection UI, run preparation;
  - ACTIVE_RUN: decide/checkpoint/goal/finish, plus the straight, curve, pivot and align groups;
  - PAUSED;
  - ERROR.
- **Single writer.** Only the static `HSM_Transition()` assigns the state, and only `Robot_DecideNextState()` (in the ISR) calls it. `grep -n "\.state *=" Core/Src/*.c` must find only the static initialiser and that one line.
- **Flag registers** (32-bit):
  - `feature_flags`: `FEAT_*` bits. `FEAT_DEFAULT` leaves collision detection off.
  - `fault_flags`: `FAULT_*` bits, recomputed every tick.
  - `event_flags`: `EVT_*` bits, raised by the ISR and by `pid.c`.
  - `cmd_flags`: `CMD_*` bits, set only by the main thread with IRQs off, through `Robot_SubmitMotionCmd`, `Robot_SetCmd` or `Robot_RequestError`.

  The arbiter consumes every event and command each tick. A command that does not fit the current state is dropped.
- **`Robot_ISR_2ms_Update()` runs exactly 4 steps:**
  1. `Sensors_And_Faults_Update_ISR`: encoders, speeds, odometry, `IR_Tick`, faults, UI debounce, the non-blocking gyro zero.
  2. `Robot_DecideNextState`, then `Trace_Log`. The arbiter has three tiers: safety faults go to pause or error, then time limits, then per-leaf transitions.
  3. `Motor_Reflex_ISR`: motion states run `Motion_PID_Step_2ms`; every other state runs `Motion_BrakeHold`.
  4. `MPU6500_Tick`: starts the next IMU DMA read.
- **Main thread (`Robot_MainExecute()`)** never writes the state.
  - It snapshots the state and flags, then does the one-time work on entry to each leaf: IMU calibration at boot, mode validation, `Maze_OnEnterDecide` (which submits the next command), the Flash save at checkpoints, pause and error, and the map send.
  - Steps that wait for the main thread end with `CMD_MAIN_STEP_DONE`.
- **A motion never ends itself.** `pid.c` reports through `Robot_MotionReport(evt, mres)` and holds a zero target until the arbiter changes state. The arbiter loads motion parameters on transitions (`Motion_Load*`).
- **Flag trace on errors** (needs `APP_MAZE_LOG` 1 at build time and `FEAT_MAZE_LOG` on at run time). Before the error's Flash save, the last 64 records of the flag trace are printed over UART between `#TRACE_BEGIN` and `#TRACE_END`. `maze/maze_viewer.py` saves them to a file.
- **`FEAT_MAZE_LOG`** (bit 13) is off by default. Sending `L` over UART in `ST_IDLE_READY` toggles it and prints `MAZE_LOG=ON` / `MAZE_LOG=OFF`. It also gates the automatic `Maze_SendMap()` at `ST_RUN_FINISH` and `ST_ERR_LOG_SAVE`. Any other byte in `ST_IDLE_READY` (the viewer sends `M`) still sends the map.

### Motion control (`pid.c/.h`)
- **Per-wheel velocity loop, in mm/s:**
  - speed is estimated from encoder counts over a window (`SPEED_WIN_TICKS`);
  - the reference ramp is split into a common (centre) part and a differential (steering) part;
  - `PID_Compute` adds the feedforward `Ks·sign(ref)` (`Ks_rev` when reversing) + `Kf·ref` + `Ka·dref/dt`, the rotation feedforward `ROT_*`, and a PI term with conditional anti-windup;
  - `Motor_SetPWM` drives the IN/IN bridge in drive/brake mode (slow decay), with duty ±`PWM_MAX`.
- **Outer loop:**
  - Straights: a √ deceleration profile, gyro heading PD, wall centring from the side IR distances in mm, `Wall_Avoid`, gyro frame correction from side walls (`Wall_FrameUpdate`), and a front-wall stop.
  - Chained 90° sin² curves: the path is parametrised by encoder distance, with a speed table per profile.
  - In-place pivots.
  - The back-wall push (`Back_Align`), which squares the body against the wall and re-sets the heading.
- **Motion profiles** (`mprof[]`):
  - `MPROF_BASE`: test build;
  - `MPROF_SEARCH`: exploration and the return home;
  - `MPROF_RUN`: the MODE 2 fast run, including its own PID and heading gains.

  Call `Motion_SetProfile()` only at rest. The solver picks the profile in `Maze_OnEnterDecide`.
- **MODE 2 path segments:** `CurveType_t` C² curves (sin² → arc → cos²; `CURVE_SS90`, `SS180`, `SD45`, `DS45`, `SD135`, `DS135`, `DD90`, `SS90_WIDE`; geometry from `tools/curve_geom_design.py`) and 45° diagonal straights.
- All tuning values and pin/sign `#define`s are in `pid.h`. Many `MP_*` defines are `#ifndef`-wrapped so the sims can override them.
- **The blocking API only works in the test build or under `test_override_isr`.** That covers `Move_Straight`, `Turn_Angle`, `Wall_Align`, `Back_Align`, `Motion_Wait` and the `*_Test` functions. In the HSM build the arbiter rewrites `motion_mode` every tick, so such a call just times out.
- Application code sets speed only through `Motor_SetSpeed()` and `Motor_Stop()`, which cancel any active motion first. Don't write `target_speed_*` or `motor_pid_enable` directly.

### Maze solver (`solving_maze.c/.h`)
- **Map:** one byte per cell, holding wall bits and known bits; both sides of each edge are written.
  - No recursion, no heap, no stdio.
  - Config defines are `#ifndef`-wrapped so host tests can override them.
  - Only the static `HW_*` wrappers touch hardware.
- **No state machine of its own.** The HSM calls `Maze_OnEnterDecide`, `Maze_SenseWalls_OnStraight`, `Maze_OnPauseRecordPose` and `Maze_OnResume`, and the solver answers with HSM commands.
- **Exploration (MODE 1/3):**
  - Flood fill treats unknown walls as open. The robot drives continuous straights across several cells.
  - It reads cell k's walls when the axle is `MAZE_SENSE_BEFORE_MM` before that cell's centre, then re-plans. If the new plan turns, it chains a curve without stopping. Slow points keep the robot at arc-entry speed wherever a turn is still possible.
  - Rounds continue until the known-only and the optimistic shortest paths are equal.
  - A periodic back push every `MAZE_ALIGN_EVERY_TURNS` turns exists in code but is off (0 since 2026-12-11). MODE 1 recovery forgets the walls of the last `MAZE_RECOVER_CELLS` cells.
- **Fast run (MODE 2; the map is read-only):**
  1. With `MAZE_DIAG_SPEEDRUN` and `MAZE_EDGE_DIJKSTRA` on, `Edge_Dijkstra_Plan()` finds a time-optimal path on a directed edge graph that allows diagonals.
  2. The path is compiled into `run_queue[]` (`RunSeg_t`), and `RunQueue_FinalizeSpeeds()` propagates the speed limits backwards.
  3. `CMD_REQ_RUN_QUEUE` hands the queue to the arbiter, which loads each next segment inside the ISR (`Arbiter_DispatchQueueSeg`).

  The return home uses the 4-direction SEARCH path.
- **Map to PC:**
  - `Maze_SendMap` sends `#MAZE_BEGIN … #MAZE_END <checksum>` over the HC-05; the format is in `solving_maze.h`.
  - `maze/maze_viewer.py` (tkinter + pyserial; default COM8 at 9600) draws the map and saves logs to `maze/logs/`.

### Modes, UI, persistence
- **Choosing a mode:** cover the left IR eye N times. Each cover beeps, and 3 s without one ends the count.
  - 1 = continue exploring the map in Flash.
  - 2 = fast run to the goal, then return home.
  - 3 = new map (erases the old one).

  Any other count is rejected with 3 beeps and the robot never moves. So is a missing or partial map, a dead IMU, or locked motors. MODE 3 also captures the side-LED centre reference that MODE 1/2 reuse.
- **Pause and resume:** a lift (`FAULT_LIFTED`), encoder slip or crash pauses the run. It resumes once the robot is put back at the printed cell and has stayed still for `PAUSE_STILL_MS`.
- **Flash (`flash_storage.c`):**
  - Sector 7 (0x08060000, 128 KB) is kept out of the image by `STM32F411CEUX_FLASH.ld` (FLASH = 384K).
  - It is an append log of `FlashMapData` records (magic `0xA5A5B6B6`, `FLASH_MAP_VERSION`, CRC-32). The sector is erased only when full.
  - Load walks back to the last valid record; older record versions are read through a fallback.
  - Saves happen only while the robot is stopped. Record layout: `docs/storage-flash.md`.
- `mode_manager.c` holds only `MM_*` services for the HSM: buzzer patterns, mode validation and start, map save, the print gate, and ISR helpers.

### Sensors and actuators
- **IR (`adc.c`):**
  - ADC1 IN4–7 over circular DMA, triggered by TIM4 at ~5 kHz. `adc_value[0..3]` = front-left, left, right, front-right. Emitters on PA8–PA10.
  - The DMA fills `adc_dma[]` with `ADC_IR_OVS_N` (10) scans, which is 2 ms of samples. `IR_Tick()` takes a trimmed mean of each channel into `adc_value[]`, then applies an IIR (`IR_FILT_K` 0.6). Total lag is ~2.5–3 ms (since 2026-12-13).
  - The side eyes are converted to edge-to-wall mm through a measured table per eye (`IR_L_MM`/`IR_R_MM`).
  - Each front eye has its own table to nose-to-wall mm (`IR_FL_MM`/`IR_FR_MM`). Since 2026-12-12 every front-wall threshold is in mm (`WALL_*_MM`, `MAZE_FRONT_*_MM`); `IR_FL_ToRef` only equalises the pair for squaring up against a wall.
  - Re-measure the tables after any emitter or receiver change.
- **IMU (`mpu6500.c`):**
  - MPU6500 register set. The fitted die reports WHO_AM_I 0x71 (MPU9250).
  - I2C1 at address 0x68 with DMA: one read per TIM9 tick, processed in `HAL_I2C_MemRxCpltCallback`.
  - Yaw comes from the gyro alone. It is never wrapped and has no deadband, and the gyro bias is tracked while `imu_still`.
  - `YAW_SIGN` is −1 because the chip is mounted upside down. Sensitivity is set per turn direction (`YAW_SCALE_LEFT/RIGHT`).
  - Lift detection (`Lift_Update`) and collision detection (`collision.c`) run on every sample.
- **Encoders:** TIM3 (left) and TIM2 (right) in `TI12` mode. `ENCODER_CPR` is 140 counts per wheel revolution.
- **Motors:** a DRV8833-style IN/IN bridge at 20 kHz.
  - Left: TIM1 CH2N/CH3N (PB0/PB1). Right: TIM5 CH4/CH3 (PA3/PA2).
  - `PWM_MAX` is the full 8.3 V.
  - To fix a direction, flip `MOTOR_*_SIGN` or `ENC_*_SIGN` in `pid.h`. Positive duty must give positive measured speed, or the loop runs away.
- **Clocks and other I/O:**
  - 25 MHz HSE → 60 MHz SYSCLK; APB1 30 MHz; timers 60 MHz; USB 48 MHz.
  - USB CDC for `CDC_Print`.
  - HC-05 on USART1 at 9600 baud (TX PA15, RX PB3). That is ~1 ms per character, so one printed line costs tens of ms.
  - Buzzer PB8, IMU-OK LED PB14, run LED PB15.

## Conventions

- Units are mm, mm/s, mm/s², degrees and °/s.
- Heading is absolute and unwrapped (`Robot_Heading()`); use `MPU6500_Wrap360` for display.
- A positive turn is left in `pid.c`. The HSM's `MotionGoal_t.turn_dir` uses −1 for left.
- Tunables are `#define`s in the module headers, each with a Vietnamese comment giving the date and the reason or measurement. Keep that habit.
- Each module has its own `static char msg[...]` for printing; there is no shared buffer.
- Initialise goal structs as `MotionGoal_t g = { 0 };` so new fields start at zero.
- Write host Python scripts to a file and run the file. A bash heredoc once corrupted the `"\r\n"` literals in a script.

## Gotchas

- **IRQ priorities.** Every peripheral IRQ is at priority 0 and SysTick at 15, so `HAL_Delay` or any HAL tick-based timeout inside an ISR or HAL callback hangs.
  - Call `CDC_Print`, `CDC_WaitHost`, `UART_Print` and the `print_*` helpers from thread context only.
  - Exception that already exists: `HAL_I2C_Mem_Read_DMA` polls with a tick timeout, so a hung I2C bus can stall the ISR.
- **USB printing must never block forever.** `CDC_Print` returns at once when USB isn't enumerated, and drops lines after 20 ms if the host isn't reading. Bulk dumps use `CDC_WriteWait`. Never call `CDC_Transmit_FS` directly.
- **Main-loop latency.** While the robot moves, nothing may block the main loop for more than a few ms, and that includes UART prints at 9600 baud. A missed sense point turns a chained curve into a stop.
- **IMU timing.** Three things must stay consistent: TIM9 at 2 ms, the MPU sample rate of 500 Hz (`SMPLRT_DIV` 1), and `dt = imu_ticks × CONTROL_DT`.
- **IMU start order.** DMA reads start only after `imu_ready` is set, which happens after init and the blocking calibration. No blocking I2C calls after that.
- **ADC start order.** `ADC_IR_Start()` starts the DMA before the TIM4 trigger. In the other order an ADC overrun freezes `adc_value[]`.
- **Flash stalls.** The F411 has a single Flash bank, so programming and erasing stall instruction fetch and every IRQ. Save only when the robot is stopped (`Motor_Stop()` first).
- **Accelerometer offsets.** The chip is upside down and has offsets of ~0.15 g: at rest it reads about +0.16, +0.15, −1.17 g. The range is ±8 g (`ACCEL_LSB_PER_G` 4096). Compare against `lift_ref`, never against a fixed 1 g window or 16384 LSB.
- **Motor pins.** `motor_hw_ok` checks that PB0/PA3 are in timer AF mode. If CubeMX leaves them as GPIO, the outputs are forced to coast, because otherwise IN1 low with IN2 at 100 % drives full speed.
- **Geometry.** At a cell centre the nose is ~14 mm from the front wall, so both front eyes saturate. An in-place U-turn has only ~3 mm of clearance, so the robot must be centred before it pivots.
- **Hardware verification.** Most mechanisms since 2026-12-01 have only been checked in simulation. `docs/README.md` §4 lists what has and hasn't run on the robot. Say "chưa chạy trên xe thật" whenever that applies.
