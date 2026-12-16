/**
  ******************************************************************************
  * @file    app_config.h
  * @brief   Công tắc build: chọn phần nào được dịch vào firmware (30/11/2026, tách nhóm test 11/12/2026)
  ******************************************************************************
  * Mọi công tắc nằm trong #ifndef: cấu hình build của STM32CubeIDE (Properties -> C/C++ Build -> Settings ->
  * MCU GCC Compiler -> Preprocessor) hoặc dòng lệnh -DTEN=GIA_TRI đè được mà không phải sửa file này.
  *   Maze_Run      : -DAPP_MAZE=1 -DAPP_TESTS=0            (xe thi đấu, 0 byte RAM cho test)
  *   Hardware_Test : -DAPP_MAZE=0 -DAPP_TESTS=1            (bài test phần cứng)
  *   Thêm log mê cung (flag trace + sóng va chạm): -DAPP_MAZE_LOG=1, bật / tắt lúc chạy bằng FEAT_MAZE_LOG (gửi 'L')
  *
  * Ghi chú bộ nhớ: linker có --gc-sections nên hàm KHÔNG ĐƯỢC GỌI vốn đã không nằm trong file nạp. Cái tốn thật là các
  * bộ đệm RAM tĩnh + đoạn code mà ngắt TIM9 vẫn chạm tới dù bài test không chạy. Từ 11/12/2026 mọi bài test dùng
  * chung 1 vùng đệm tĩnh trong hw_tests.c (kích thước = nhóm lớn nhất đang bật), APP_TESTS 0 thì không có vùng đệm.
  ******************************************************************************
  */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* 1: xe giải mê cung đầy đủ: HSM (robot_hsm.c), solving_maze.c, mode_manager.c, flash_storage.c.
   0: bản test: 4 file đó dịch thành rỗng, ngắt TIM9 chạy Motor_Speed_Tick + MPU6500_Tick, API chặn (Move_Straight...)
      dùng được. Header (.h) vẫn giữ: pid.c dùng BUZZER_* / UI_IR_* của mode_manager.h */
#ifndef APP_MAZE
#define APP_MAZE          0
#endif

/* 1: có các bài test phần cứng (hw_tests.c, hw_tests_motion.inc, motor_char.c, MPU6500_Test) + móc ghi log trong
      ngắt TIM9 + nhánh test_override_isr (bài test mượn ngắt TIM9 khi APP_MAZE = 1).
   0: không dịch phần nào ở trên: 0 byte RAM cho test. Mặc định: 0 khi APP_MAZE = 1, 1 khi APP_MAZE = 0 */
#ifndef APP_TESTS
#if APP_MAZE
#define APP_TESTS         0
#else
#define APP_TESTS         1
#endif
#endif

/* Từng nhóm bài test (chỉ có tác dụng khi APP_TESTS = 1; mặc định theo APP_TESTS):
   APP_TEST_MOTOR_CHAR: Motor_Char_Sequence / Motor_Char_Poll / Motor_Char_Tick (motor_char.c)
   APP_TEST_GYRO_CAL  : Gyro_Spin_Calibrate (pid.c) + MPU6500_Test (hw_tests.c)
   APP_TEST_MOTION    : Straight_Test, Curve_Test, Curve7_Single_Test, Diag_Zigzag_Test, Back_Align_Test, Gyro_Wall_Test,
                        Wall_Scan_4Cells_Test, Max_Accel_Brake_Test, Maze_FullExplore_Loop_Test (hw_tests_motion.inc) */
#ifndef APP_TEST_MOTOR_CHAR
#define APP_TEST_MOTOR_CHAR   APP_TESTS
#endif
#ifndef APP_TEST_GYRO_CAL
#define APP_TEST_GYRO_CAL     APP_TESTS
#endif
#ifndef APP_TEST_MOTION
#define APP_TEST_MOTION       APP_TESTS
#endif

/* 1: các bài test của động cơ CŨ (700 đếm / vòng), đã có bài mới thay:
      PID_Test + print_SpeedPID (thay bằng motor_char bài 5), Smooth_Turn_Test (thay bằng Curve_Test),
      Rectangle_Test (thay bằng Curve_Test phần B). Log pid_log 12 KB / cv_log 10.8 KB nằm trong vùng đệm chung.
   0: không dịch. Cần APP_TEST_MOTION = 1 */
#ifndef APP_OLD_TESTS
#define APP_OLD_TESTS     0
#endif

/* 1: dịch log chẩn đoán của mê cung: flag trace HSM (trace_buf 2 KB, in #TRACE_BEGIN lúc lỗi) + sóng va chạm (cl_log
      1.2 KB). Ghi / in thật sự còn phải bật FEAT_MAZE_LOG lúc chạy (mặc định tắt; gửi 'L' qua UART lúc chờ).
   0: không có bộ đệm, Trace_Log / Trace_Dump / Collision_LogPrint rỗng */
#ifndef APP_MAZE_LOG
#define APP_MAZE_LOG      0
#endif

/* ===== Kiểm tra tổ hợp ===== */
#if !APP_TESTS && (APP_TEST_MOTOR_CHAR || APP_TEST_GYRO_CAL || APP_TEST_MOTION || APP_OLD_TESTS)
#error "APP_TEST_* / APP_OLD_TESTS = 1 can APP_TESTS = 1"
#endif
#if APP_OLD_TESTS && !APP_TEST_MOTION
#error "APP_OLD_TESTS = 1 can APP_TEST_MOTION = 1 (bai test cu nam trong hw_tests_motion.inc)"
#endif

#endif /* APP_CONFIG_H */
