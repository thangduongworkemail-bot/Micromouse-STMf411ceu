/**
  ******************************************************************************
  * @file    app_config.h
  * @brief   Công tắc build: chọn phần nào được dịch vào firmware (30/11/2026)
  ******************************************************************************
  * Bản hiện tại CHỈ ĐỂ TEST chức năng (motor_char, Straight_Test, Curve_Test, Back_Align_Test, Gyro_Spin_Calibrate,
  * MPU6500_Test, print_LED / print_mpu6500). Phần không dùng được ẩn bằng #if, không xóa: đặt 1 là có lại nguyên vẹn.
  *
  * Ghi chú bộ nhớ: linker có --gc-sections nên hàm KHÔNG ĐƯỢC GỌI vốn đã không nằm trong file nạp. Cái tốn thật là các
  * bộ đệm / đoạn code mà ngắt TIM9 vẫn chạm tới dù bài test không chạy:
  *   - APP_OLD_TESTS: pid_log 12 KB (PID_Test) + cv_log 10.8 KB (Smooth_Turn_Test) RAM, ghi trong ngắt
  *   - APP_MAZE: Check_Robot_Picked_Up (gọi trong ngắt TIM9) + biến của Mode Manager
  ******************************************************************************
  */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* 1: giải mê cung (solving_maze.c), Mode Manager (mode_manager.c: chọn mode bằng mắt IR trái, tạm dừng khi nhấc,
      Check_Robot_Picked_Up trong ngắt TIM9) và lưu bản đồ Flash sector 7 (flash_storage.c).
   0: 3 file đó dịch thành rỗng; main.c không gọi ModeManager_* / Check_Robot_Picked_Up. Header (.h) vẫn giữ: pid.c dùng
      BUZZER_* / UI_IR_* của mode_manager.h. Bật lại: đặt 1 + bỏ chú thích ModeManager_Init / Update trong main.c */
#define APP_MAZE          0

/* 1: các bài test của động cơ CŨ (700 đếm / vòng), đã có bài mới thay:
      PID_Test + print_SpeedPID (thay bằng motor_char bài 5), Smooth_Turn_Test (thay bằng Curve_Test),
      Rectangle_Test (thay bằng Curve_Test phần B). Kèm log RAM pid_log 12 KB + cv_log 10.8 KB.
   0: không dịch, không tốn RAM */
#define APP_OLD_TESTS     0

#endif /* APP_CONFIG_H */
