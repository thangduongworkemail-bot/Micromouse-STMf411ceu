/**
  ******************************************************************************
  * @file    robot_hsm.h
  * @brief   Máy trạng thái phân cấp DUY NHẤT của xe (Single-Arbiter HSM + cờ 32-bit), 30/11/2026.
  *
  * 1 BIẾN TRẠNG THÁI g_robot.state (uint16_t) = [15:12] SuperState | [11:8] Group | [7:0] Leaf.
  * 1 NGƯỜI GHI: chỉ HSM_Transition() (gọi từ Robot_DecideNextState() trong ngắt TIM9) gán g_robot.state.
  *   - Tầng cảm biến (ngắt TIM9 bước 1, callback I2C) chỉ bật / xóa fault_flags và event_flags
  *   - Tầng chuyển động (pid.c) chỉ bật event_flags khi xong pha / gặp tường / cua bị chặn
  *   - Luồng chính (Robot_MainExecute) chỉ điền g_robot.goal rồi bật cmd_flags (bit CMD_REQ_* ghi SAU CÙNG)
  * NGẮT TIM9 2 ms (Robot_ISR_2ms_Update), đúng 4 bước:
  *   1. tick_2ms++, encoder / vận tốc / odometry / IR (Motor_Sensors_Tick), cờ lỗi (lọc qua feature_flags), chống
  *      dội IR trái, đếm đứng yên 3 s, zero gyro không chặn
  *   2. Robot_DecideNextState: tầng 1 (lỗi cứng / an toàn / lệnh từ main) -> tầng 2 (giới hạn thời gian nhóm) ->
  *      tầng 3 (chuyển trạng thái con theo event_flags + cmd_flags, hạ cấp theo feature_flags)
  *   3. Động cơ theo vỏ bọc: tắt FEAT_MOTOR_OUTPUT -> thả trôi (mọi CCR = 0); ST_ALIGN_BACK_PUSH -> ép hở vòng;
  *      nhóm STRAIGHT / CURVE / PIVOT / ALIGN_FRONT / ALIGN_BACK_FWD -> vòng ngoài + ramp + PID; còn lại -> phanh
  *   4. MPU6500_Tick (đọc DMA 14 byte mẫu kế tiếp)
  * LUỒNG CHÍNH: Robot_MainExecute() trong while(1): flood fill, đọc tường lúc chạy, giao diện IR trái + còi PB8,
  *   Flash sector 7, UART. Không bao giờ gán state; tác vụ "lúc vào trạng thái" chạy đúng 1 lần nhờ leaf_entered.
  * THỜI GIAN TRONG NGẮT: chỉ g_robot.tick_2ms (1 tick = 2 ms), không HAL_GetTick / HAL_Delay.
  ******************************************************************************
  */
#ifndef ROBOT_HSM_H
#define ROBOT_HSM_H

#include <stdint.h>
#include <stdbool.h>

/* ===== MÃ TRẠNG THÁI 3 TẦNG ===== */
typedef uint16_t RobotState_t;
#define HSM_STATE(sup, grp, leaf)  ((RobotState_t)((((uint16_t)(sup)) << 12) | (((uint16_t)(grp)) << 8) | ((uint16_t)(leaf))))
#define HSM_SUPER_OF(st)           ((uint8_t)(((uint16_t)(st) >> 12) & 0x0FU))
#define HSM_GROUP_OF(st)           ((uint8_t)(((uint16_t)(st) >> 8) & 0x0FU))
#define HSM_LEAF_OF(st)            ((uint8_t)((uint16_t)(st) & 0xFFU))
#define HSM_SG_OF(st)              ((uint16_t)((uint16_t)(st) & 0xFF00U))      /* Super | Group (so nhóm) */

typedef enum {
    SUPER_BOOT       = 0x0,
    SUPER_STANDBY    = 0x1,
    SUPER_ACTIVE_RUN = 0x2,
    SUPER_PAUSED     = 0x3,
    SUPER_ERROR      = 0x4
} SuperState_t;

typedef enum {
    GRP_NONE         = 0x0,
    GRP_STBY_IDLE    = 0x0,
    GRP_STBY_UI      = 0x1,
    GRP_STBY_PREPARE = 0x2,
    GRP_RUN_STATIC   = 0x0,
    GRP_RUN_STRAIGHT = 0x1,
    GRP_RUN_CURVE    = 0x2,
    GRP_RUN_PIVOT    = 0x3,
    GRP_RUN_ALIGN    = 0x4
} StateGroup_t;

enum {
    /* BOOT: khóa động cơ tuyệt đối, bỏ qua nút IR, không PAUSED */
    ST_BOOT_HW_CHECK     = HSM_STATE(SUPER_BOOT, GRP_NONE, 0x01),
    ST_BOOT_IMU_CALIB    = HSM_STATE(SUPER_BOOT, GRP_NONE, 0x02),
    ST_BOOT_FLASH_LOAD   = HSM_STATE(SUPER_BOOT, GRP_NONE, 0x03),
    /* STANDBY */
    ST_IDLE_READY        = HSM_STATE(SUPER_STANDBY, GRP_STBY_IDLE, 0x01),
    ST_UI_BEEP_COUNT     = HSM_STATE(SUPER_STANDBY, GRP_STBY_UI, 0x01),
    ST_UI_WAIT_WINDOW    = HSM_STATE(SUPER_STANDBY, GRP_STBY_UI, 0x02),
    ST_UI_VALIDATE       = HSM_STATE(SUPER_STANDBY, GRP_STBY_UI, 0x03),
    ST_UI_M2_WAIT_SPEED  = HSM_STATE(SUPER_STANDBY, GRP_STBY_UI, 0x04), /* MODE 2: chốt xong, đợi IR trái chọn tốc độ (0..3) + IR phải chọn phương án (0/1=Ổn định, 2=Tối đa) */
    ST_PREP_WAIT_SAFE    = HSM_STATE(SUPER_STANDBY, GRP_STBY_PREPARE, 0x01),
    ST_PREP_ZERO_GYRO    = HSM_STATE(SUPER_STANDBY, GRP_STBY_PREPARE, 0x02),
    /* ACTIVE_RUN: lưới an toàn chung (lỗi an toàn -> ST_PAUSE_SAVE) */
    ST_RUN_DECIDE        = HSM_STATE(SUPER_ACTIVE_RUN, GRP_RUN_STATIC, 0x01),
    ST_RUN_CHECKPOINT    = HSM_STATE(SUPER_ACTIVE_RUN, GRP_RUN_STATIC, 0x02),
    ST_RUN_GOAL_BEEP     = HSM_STATE(SUPER_ACTIVE_RUN, GRP_RUN_STATIC, 0x03),
    ST_RUN_FINISH        = HSM_STATE(SUPER_ACTIVE_RUN, GRP_RUN_STATIC, 0x04),
    ST_STRAIGHT_CRUISE   = HSM_STATE(SUPER_ACTIVE_RUN, GRP_RUN_STRAIGHT, 0x01),
    ST_STRAIGHT_BRAKE    = HSM_STATE(SUPER_ACTIVE_RUN, GRP_RUN_STRAIGHT, 0x02),
    ST_CURVE_ENTRY       = HSM_STATE(SUPER_ACTIVE_RUN, GRP_RUN_CURVE, 0x01),
    ST_CURVE_ARC         = HSM_STATE(SUPER_ACTIVE_RUN, GRP_RUN_CURVE, 0x02),
    ST_CURVE_EXIT        = HSM_STATE(SUPER_ACTIVE_RUN, GRP_RUN_CURVE, 0x03),
    ST_PIVOT_TURN_90     = HSM_STATE(SUPER_ACTIVE_RUN, GRP_RUN_PIVOT, 0x01),
    ST_PIVOT_UTURN_180   = HSM_STATE(SUPER_ACTIVE_RUN, GRP_RUN_PIVOT, 0x02),
    ST_ALIGN_FRONT_WALL  = HSM_STATE(SUPER_ACTIVE_RUN, GRP_RUN_ALIGN, 0x01),
    ST_ALIGN_BACK_PUSH   = HSM_STATE(SUPER_ACTIVE_RUN, GRP_RUN_ALIGN, 0x02),
    ST_ALIGN_BACK_ZERO   = HSM_STATE(SUPER_ACTIVE_RUN, GRP_RUN_ALIGN, 0x03),
    ST_ALIGN_BACK_FWD    = HSM_STATE(SUPER_ACTIVE_RUN, GRP_RUN_ALIGN, 0x04),
    /* PAUSED: PWM ngắt + PID reset khi vào */
    ST_PAUSE_SAVE        = HSM_STATE(SUPER_PAUSED, GRP_NONE, 0x01),
    ST_PAUSE_WAIT_FLAT   = HSM_STATE(SUPER_PAUSED, GRP_NONE, 0x02),
    ST_PAUSE_HOLD_3S     = HSM_STATE(SUPER_PAUSED, GRP_NONE, 0x03),
    ST_PAUSE_RESUMING    = HSM_STATE(SUPER_PAUSED, GRP_NONE, 0x04),
    /* ERROR: khóa cứng động cơ */
    ST_ERR_LOG_SAVE      = HSM_STATE(SUPER_ERROR, GRP_NONE, 0x01),
    ST_ERR_ALARM_BEEP    = HSM_STATE(SUPER_ERROR, GRP_NONE, 0x02)
};

/* ===== 1. CỜ TÍNH NĂNG (feature_flags, người dùng bật / tắt lúc chạy: Robot_SetFeature) ===== */
#define FEAT_MOTOR_OUTPUT        (1UL << 0)   /* 0: mọi CCR TIM1 / TIM5 = 0 (thả trôi), đẩy xe bằng tay để thử map / IR */
#define FEAT_LIFT_DETECT         (1UL << 1)   /* 0: không phát hiện nhấc xe (IMU không khóa), FAULT_LIFTED = 0 */
#define FEAT_COLLISION_DETECT    (1UL << 2)   /* 0: không phát hiện va chạm (collision.c không khóa), FAULT_CRASHED = 0 */
#define FEAT_ENC_SLIP_DETECT     (1UL << 3)   /* 0: không xét bánh quay nhanh hơn lệnh (mất tải), FAULT_ENC_SLIP = 0 */
#define FEAT_WALL_PID            (1UL << 4)   /* 0: đi thẳng chỉ giữ hướng gyro, không cân giữa ô theo IR bên */
#define FEAT_SMOOTH_CURVE        (1UL << 5)   /* 0: CMD_REQ_CURVE -> quay tại chỗ ST_PIVOT_TURN_90 (đang chạy: dừng ở ô góc) */
#define FEAT_FRONT_WALL_ALIGN    (1UL << 6)   /* 0: CMD_REQ_ALIGN_FRONT bỏ qua, quay lại ST_RUN_DECIDE ngay */
#define FEAT_BACK_WALL_ALIGN     (1UL << 7)   /* 0: CMD_REQ_ALIGN_BACK bỏ qua, quay lại ST_RUN_DECIDE ngay */
#define FEAT_AUTO_RESUME         (1UL << 8)   /* 0: tạm dừng thì đứng ở ST_PAUSE_WAIT_FLAT tới khi che mắt IR trái */
#define FEAT_FLASH_AUTOSAVE      (1UL << 9)   /* 0: không ghi Flash sector 7 (thử lặp nhiều lần) */
#define FEAT_BUZZER              (1UL << 10)  /* 0: còi im, các trạng thái chờ còi xong ngay */
#define FEAT_UART_TELEMETRY      (1UL << 11)  /* 0: không in UART, không nhận lệnh UART (không chặn main) */
#define FEAT_WALL_AVOID          (1UL << 12)  /* 0: tắt né tường tức thời (Wall_Avoid, pid.c) - thêm ngoài đặc tả */
/* 1: log chẩn đoán mê cung (11/12/2026): ghi + in flag trace lúc lỗi (cần APP_MAZE_LOG = 1 lúc dịch), tự gửi bản đồ
 * qua HC-05 khi xong lượt / khi lỗi. Mặc định TẮT (không có trong FEAT_DEFAULT): gửi 'L' qua UART lúc ST_IDLE_READY
 * để bật / tắt (in MAZE_LOG=ON / OFF). Máy tính xin bản đồ ('M' của maze_viewer.py) vẫn chạy khi tắt */
#define FEAT_MAZE_LOG            (1UL << 13)
/* Mặc định: tất cả BẬT trừ va chạm (ngưỡng COLLISION_* chưa hiệu chỉnh trên xe) và căn tường trước (người dùng 01/12/2026:
 * tắt; solving_maze.h MAZE_ALIGN_ON_FRONT_WALL 0 cũng không gửi lệnh nữa) */
#define FEAT_DEFAULT             (FEAT_MOTOR_OUTPUT | FEAT_LIFT_DETECT | FEAT_ENC_SLIP_DETECT | FEAT_WALL_PID | \
                                  FEAT_SMOOTH_CURVE | FEAT_BACK_WALL_ALIGN | FEAT_AUTO_RESUME | \
                                  FEAT_FLASH_AUTOSAVE | FEAT_BUZZER | FEAT_UART_TELEMETRY | FEAT_WALL_AVOID)
#define FEAT_IS_ON(f)            ((g_robot.feature_flags & (f)) != 0UL)

/* ===== 2. CỜ LỖI (fault_flags, chỉ tầng cảm biến trong ngắt ghi; MOTION_* do bộ phân xử / pid.c ghi) ===== */
#define FAULT_HW_IMU             (1UL << 0)   /* MPU6500 không trả lời (imu_ready = 0 sau khi khởi tạo) */
#define FAULT_HW_MOTOR           (1UL << 1)   /* PB0 / PA3 chưa là chân PWM (motor_hw_ok = 0) */
#define FAULT_LIFTED             (1UL << 2)   /* Bị nhấc (IMU khóa, không phải va chạm) */
#define FAULT_CRASHED            (1UL << 3)   /* Va chạm (collision.c) */
#define FAULT_ENC_SLIP           (1UL << 4)   /* Bánh quay nhanh hơn lệnh quá PICKUP_ENC_OVERSPEED_MMS liên tục (mất tải) */
#define FAULT_IMU_UNCALIB        (1UL << 5)   /* Offset gyro chưa tin được (hiệu chỉnh lúc bật nguồn hỏng, chưa đặt xuống yên) */
#define FAULT_MOTION_TIMEOUT     (1UL << 6)   /* Chuyển động quá giờ (nhóm CURVE / PIVOT 4 s, đoạn thẳng theo quãng) */
#define FAULT_MOTION_ABORT       (1UL << 7)   /* Lệch hướng > MOTION_ABORT_DEG khi cua / quay (thêm ngoài đặc tả) */
#define FAULT_HARD_MASK          (FAULT_HW_IMU | FAULT_HW_MOTOR)
#define FAULT_SAFETY_ALL         (FAULT_LIFTED | FAULT_CRASHED | FAULT_ENC_SLIP)

/* ===== 3. SỰ KIỆN (event_flags: ngắt bật -> bộ phân xử ăn và xóa ở chu kỳ đó) ===== */
#define EVT_PHASE_DONE           (1UL << 0)   /* Hết pha con: CRUISE tới đích, ENTRY -> cung, ARC -> ra cung, BACK_PUSH */
#define EVT_MOTION_DONE          (1UL << 1)   /* Chuyển động xong, xe đứng yên */
#define EVT_FRONT_WALL_STOP      (1UL << 2)   /* Mắt trước chặn (<= WALL_TARGET_MM) */
#define EVT_CURVE_BLOCKED        (1UL << 3)   /* Mắt phía rẽ thấy tường lúc kiểm (pha ENTRY) */
#define EVT_UI_IR_PRESSED        (1UL << 4)   /* Che mắt IR trái (đã chống dội) */
#define EVT_UI_IR_RELEASED       (1UL << 5)   /* Bỏ tay khỏi mắt IR trái */
#define EVT_STILL_3S_DONE        (1UL << 6)   /* Đứng yên liên tục PAUSE_STILL_MS ở ST_PAUSE_HOLD_3S */
#define EVT_GYRO_ZERO_DONE       (1UL << 7)   /* Zero gyro Z không chặn xong (được / không) */
#define EVT_UI_R_IR_PRESSED      (1UL << 8)   /* Che mắt IR phải (đã chống dội) */
#define EVT_UI_R_IR_RELEASED     (1UL << 9)   /* Bỏ tay khỏi mắt IR phải */

/* ===== 4. LỆNH (cmd_flags: chỉ main bật -> bộ phân xử ăn và xóa; lệnh không hợp với trạng thái hiện tại bị bỏ) ===== */
#define CMD_BOOT_DONE            (1UL << 0)
#define CMD_UI_VALID             (1UL << 1)
#define CMD_REQ_STRAIGHT         (1UL << 2)   /* ST_RUN_DECIDE: bắt đầu đoạn thẳng; đang CRUISE: đổi đích / điểm hãm */
#define CMD_REQ_CURVE            (1UL << 3)   /* Đang CRUISE: nối cua cong; ST_RUN_DECIDE: cua từ đứng yên */
#define CMD_REQ_PIVOT_90         (1UL << 4)
#define CMD_REQ_PIVOT_180        (1UL << 5)
#define CMD_REQ_ALIGN_FRONT      (1UL << 6)
#define CMD_REQ_ALIGN_BACK       (1UL << 7)
#define CMD_REQ_CHECKPOINT       (1UL << 8)
#define CMD_REQ_GOAL_BEEP        (1UL << 9)
#define CMD_REQ_FINISH           (1UL << 10)
#define CMD_MAIN_STEP_DONE       (1UL << 11)  /* Main xong việc của trạng thái chờ main (lưu Flash, còi, in...) */
#define CMD_REQ_IDLE             (1UL << 12)
#define CMD_REQ_ERROR            (1UL << 13)  /* Kèm err_code (Robot_RequestError) */
#define CMD_REQ_RUN_QUEUE        (1UL << 14)  /* MODE 2: chạy chuỗi quỹ đạo chéo & cua C^2 đã biên dịch sẵn trong run_queue[] */

/* ===== KẾT QUẢ CHUYỂN ĐỘNG GẦN NHẤT (last_motion_result, main đọc ở ST_RUN_DECIDE) ===== */
#define MRES_NONE                0U           /* Bắt đầu lượt / chạy tiếp sau tạm dừng */
#define MRES_DONE                1U           /* Tới đích, đứng yên */
#define MRES_FRONT_WALL          2U           /* Dừng sớm vì tường trước */
#define MRES_CURVE_BLOCKED       3U           /* Hủy cua (phía rẽ có tường), dừng ở tâm ô góc, hướng cũ */
#define MRES_FAILED              4U           /* Căn tường không được / quá giờ căn (không phải lỗi cứng) */
#define MRES_SKIPPED             5U           /* Lệnh bị bỏ qua vì cờ tính năng tắt */
#define MRES_NO_WALL             6U           /* Lùi không chạm tường sau (pid.c -> bộ phân xử) */
#define MRES_WALL_FAIL           7U           /* Chạm tường sau nhưng không áp phẳng được (pid.c -> bộ phân xử) */
#define MRES_ABORT               8U           /* Lệch hướng quá MOTION_ABORT_DEG (pid.c -> FAULT_MOTION_ABORT) */
#define MRES_RECOVER             9U           /* MODE 1 / 3: lỗi chuyển động được gỡ (không báo lỗi): chốt ô, xóa tường MAZE_RECOVER_CELLS ô ghi
                                                 gần nhất, dò tiếp (solving_maze.h MAZE_RECOVER_*) */

/* ===== MÃ LỖI (err_code, in ở ST_ERR_LOG_SAVE) ===== */
#define ERR_NONE                 0U
#define ERR_HW                   1U           /* FAULT_HW_IMU / FAULT_HW_MOTOR */
#define ERR_PREP_TIMEOUT         2U           /* Chờ xuất phát quá 20 s */
#define ERR_MOTION_TIMEOUT       3U
#define ERR_MOTION_ABORT         4U
#define ERR_NO_PATH              5U           /* Flood fill không còn đường */
#define ERR_UI_INVALID           6U           /* Chọn mode không hợp lệ (main) */
#define ERR_MODE2_WALL           7U           /* MODE 2 gặp tường chắn đường bất ngờ (không có trong bản đồ) */

/* Trạng thái nối cua (chain_status): main đặt PENDING trước khi gửi CMD_REQ_CURVE lúc đang chạy thẳng */
#define CHAIN_IDLE               0U
#define CHAIN_PENDING            1U
#define CHAIN_ACCEPTED           2U
#define CHAIN_REFUSED            3U           /* Không kịp cua / FEAT_SMOOTH_CURVE tắt: đoạn thẳng dừng ở tâm ô góc */

/* ===== GHI VẾT CỜ (01/12/2026, người dùng: "trong quá trình chạy hãy lưu các cờ đã gọi rồi ghi vào log khi xe gặp lỗi
 *       gửi uart") =====
 * Bộ phân xử (ngắt TIM9) ghi 1 bản ghi vào vòng đệm RAM mỗi chu kỳ có cờ sự kiện / lệnh, cờ lỗi đổi, hoặc trạng thái đổi:
 * thời điểm, trạng thái mới <- trạng thái trước, event_flags / cmd_flags vừa ăn, fault_flags, kết quả chuyển động
 * (MRES_*), chain_status, err_code. Vào ST_ERR_LOG_SAVE (mọi lỗi trừ chọn mode sai) luồng chính in HSM_TRACE_DUMP_N bản
 * ghi gần nhất qua UART (FEAT_UART_TELEMETRY) giữa #TRACE_BEGIN / #TRACE_END, thời gian = ms TRƯỚC lúc in, tên trạng thái
 * và tên cờ bằng chữ. 9600 baud: ~60 ms / dòng -> 64 dòng ~4 s (xe đứng phanh, ngắt vẫn chạy). Lúc in không ghi thêm.
 * Từ 11/12/2026: chỉ dịch khi APP_MAZE_LOG = 1 (app_config.h), chỉ ghi / in khi FEAT_MAZE_LOG bật */
#define HSM_TRACE_N              128U               /* Số bản ghi giữ trong RAM (16 B / bản ghi) */
#define HSM_TRACE_DUMP_N         64U                /* In tối đa chừng này bản ghi gần nhất khi lỗi (<= HSM_TRACE_N) */

/* ===== THỜI GIAN (tick 2 ms) ===== */
#define HSM_TICKS(ms)            ((uint32_t)(ms) / 2UL)
#define HSM_UI_WINDOW_TICKS      HSM_TICKS(3000)    /* Cửa sổ chọn mode 3 s */
#define HSM_PREP_TIMEOUT_TICKS   HSM_TICKS(20000)   /* Nhóm PREPARE quá 20 s -> lỗi */
#define HSM_PREP_SAFE_TICKS      HSM_TICKS(500)     /* Bỏ tay + nằm yên liên tục chừng này rồi mới zero gyro */
#define HSM_CURVE_TIMEOUT_TICKS  HSM_TICKS(4000)
#define HSM_BRAKE_TIMEOUT_TICKS  HSM_TICKS(2500)    /* ST_STRAIGHT_BRAKE tối đa (hãm 2 m/s + đứng yên < 1 s): quá -> lỗi quá giờ.
                                                       Trước 01/12/2026 không có: xe đứng rung trong BRAKE mãi không báo lỗi */
#define HSM_PIVOT_TIMEOUT_TICKS  HSM_TICKS(4000)
/* Đặc tả: 4 s cho cả nhóm ALIGN. Đo trên xe: lùi ép tường sau = lùi ~0.8 s + ép 1.2-2.5 s + zero gyro 0.5 s + tiến
 * ~0.4 s = 3.1-4.4 s -> 4 s cắt ngang được lần căn hợp lệ, xe bị bỏ lại sát tường. Đặt 6 s (đổi ở đây nếu muốn đúng 4 s).
 * Quá giờ căn KHÔNG phải lỗi cứng: về ST_RUN_DECIDE với MRES_FAILED */
#define HSM_ALIGN_TIMEOUT_TICKS  HSM_TICKS(6000)
#define HSM_STILL_TICKS          HSM_TICKS(3000)    /* ST_PAUSE_HOLD_3S: đứng yên liên tục (= PAUSE_STILL_MS) */

/* ===== DỮ LIỆU TRUNG TÂM ===== */
typedef struct {
    float   target_dist_mm;    /* Đi thẳng: đích từ tâm ô bắt đầu. Cua: tâm ô góc tính từ gốc đoạn thẳng */
    float   target_angle_deg;  /* Quay tại chỗ: dương = TRÁI (như Turn_Angle) */
    float   max_speed_mms;
    float   exit_speed_mms;    /* Đi thẳng: vận tốc tại điểm hãm (<= 0: không có điểm hãm) */
    float   slow_dist_mm;      /* Đi thẳng: điểm hãm (từ gốc đoạn) - thêm ngoài đặc tả */
    float   exit_dist_mm;      /* Cua: đoạn thẳng sau cua tính từ tâm ô góc - thêm ngoài đặc tả */
    int8_t  turn_dir;          /* Cua: -1 TRÁI, +1 PHẢI (theo đặc tả; nội bộ pid.c dương = trái) */
    uint8_t chain_straight;    /* 1: sau cua nối thẳng luôn (cua nối từ đoạn thẳng đang chạy) */
    uint8_t wide_arc;          /* Cua nối: 1 = cung rộng (chỉ chạy nhanh, pid.h CURVE_WIDE_LEN_MM). Không nhận thì đoạn thẳng
                                  chạy tiếp như cũ (bộ giải thử cung thường ở điểm đọc ô góc) */
    uint8_t emg_arc;           /* Cua nối: 1 = cua khẩn cấp ngay sau cua (12/12/2026, pid.h CURVE_EMG_*): đầu cung = điểm ra
                                  cung trước. Không nhận thì đoạn thẳng dừng ở tâm ô góc như cua thường */
    uint8_t force_arc;         /* Cua nối: 1 = không từ chối vì xe quá nhanh (12/12/2026, dò map MODE 1 / 3,
                                  solving_maze.h MAZE_EXPLORE_FORCE_CURVE). Lệnh trễ vẫn từ chối */
    uint8_t curve_type;        /* CurveType_t (CURVE_SS90..CURVE_SS90_WIDE, pid.h) */
    uint8_t is_diag;           /* 1: đoạn thẳng chéo 45 độ, 0: đoạn thẳng vuông góc */
    float   start_off_mm;      /* Đi thẳng từ ST_RUN_DECIDE (11/12/2026): trục bánh đang ở TRƯỚC tâm ô bắt đầu chừng này
                                  (vd BACK_FWD_MM khi vừa áp đuôi vào tường sau). Quãng đường đoạn bắt đầu ở -start_off_mm,
                                  bằng 0 đúng lúc trục qua tâm ô; target_dist_mm vẫn tính từ tâm ô. 0 = xuất phát ở tâm ô */
} MotionGoal_t;

typedef struct {
    volatile RobotState_t state;
    volatile RobotState_t prev_state;
    volatile bool         leaf_entered;
    volatile bool         super_entered;

    volatile uint32_t     tick_2ms;
    volatile uint32_t     leaf_enter_tick;
    volatile uint32_t     group_enter_tick;

    volatile uint32_t     feature_flags;
    volatile uint32_t     fault_flags;
    volatile uint32_t     event_flags;
    volatile uint32_t     cmd_flags;

    volatile uint8_t      run_mode;            /* 1: dò tiếp, 2: chạy nhanh + về, 3: dò mới (main đặt ở ST_UI_VALIDATE) */
    volatile uint8_t      mission_phase;       /* MazePhase (main cập nhật, chỉ để in / theo dõi) */
    volatile uint8_t      last_motion_result;  /* MRES_* (bộ phân xử đặt khi về ST_RUN_DECIDE) */
    MotionGoal_t          goal;

    /* Thêm ngoài đặc tả (đều là DỮ LIỆU, không phải trạng thái) */
    volatile uint8_t      ui_count;            /* Số lần che mắt trái (bộ phân xử đếm) */
    volatile uint8_t      ui_r_count;          /* Số lần che mắt phải trong cửa sổ chọn mode */
    volatile uint8_t      ui_stage;            /* 0: chọn mode (+ thuật toán/xác nhận), 1: MODE 2 chọn tốc độ (IR trái) + phương án (IR phải) */
    volatile uint8_t      mode2_algo;          /* Thuật toán MODE 2: 1=Dijkstra, 2=CompileDiag, 3=Flood3D */
    volatile float        mode2_speed_mms;     /* Vận tốc chạy nhanh MODE 2 (1000 / 1500 / 2000 / 2500 mm/s) */
    volatile uint8_t      mode2_tier;          /* Phương án MODE 2: 1=Ổn định (mặc định), 2=Tối đa + Reset Offset */
    volatile uint8_t      err_code;            /* ERR_* */
    volatile uint8_t      chain_status;        /* CHAIN_* */
    volatile uint8_t      gyro_zero_result;    /* Kết quả zero gyro gần nhất (HAL_OK / HAL_BUSY / HAL_TIMEOUT) */
    volatile uint32_t     pause_faults;        /* Lỗi an toàn đã đẩy xe sang PAUSED */
    volatile uint32_t     leaf_timeout_ticks;  /* Giới hạn thời gian của trạng thái con hiện tại (0 = không) */
    volatile uint32_t     transitions;         /* Đếm số lần chuyển trạng thái */
    volatile uint8_t      recover_count;       /* Số lần đã gỡ lỗi trong lượt này (MODE 1 / 3, MAZE_RECOVER_MAX). Bộ phân xử tăng
                                                  (lỗi chuyển động), bộ giải tăng (không còn đường, lúc xe đứng); main xóa
                                                  lúc bắt đầu lượt */
    volatile uint8_t      rq_active;           /* 1: đang phát chuỗi run_queue[] trực tiếp trong ngắt TIM9 (MODE 2 SPEED_RUN) */
    volatile uint16_t     rq_idx;              /* Chỉ số phần tử run_queue[] đang chạy */
    volatile uint16_t     rq_len;              /* Tổng số phần tử trong run_queue[] */
} RobotContext_t;

extern RobotContext_t g_robot;

/* ===== API ===== */
/* Luồng chính */
void         Robot_FSM_Init(void);                 /* Trước HAL_TIM_Base_Start_IT(&htim9) */
void         Robot_MainExecute(void);              /* Mỗi vòng while(1), không chặn (trừ in / Flash lúc xe đứng) */
void         Robot_SubmitMotionCmd(uint32_t cmd, const MotionGoal_t *goal);   /* Điền goal rồi bật cmd (nguyên tử) */
void         Robot_SetCmd(uint32_t cmd);           /* Bật lệnh không kèm goal */
void         Robot_RequestError(uint8_t err);      /* err_code + CMD_REQ_ERROR */
void         Robot_SetFeature(uint32_t mask, bool on);
RobotState_t Robot_GetStateHex(void);
/* Ngắt */
void         Robot_ISR_2ms_Update(void);           /* Nhánh TIM9 của HAL_TIM_PeriodElapsedCallback */
void         Robot_RaiseEvent(uint32_t evt);       /* pid.c: xong pha / sự kiện (chỉ gọi trong ngắt) */
void         Robot_MotionReport(uint32_t evt, uint8_t mres);   /* pid.c: kết thúc chuyển động (chỉ gọi trong ngắt) */

#endif /* ROBOT_HSM_H */
