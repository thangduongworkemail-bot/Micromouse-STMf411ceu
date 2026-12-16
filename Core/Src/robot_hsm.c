#include "app_config.h"
#if APP_MAZE   /* Bản đầy đủ (HSM + giải mê cung). Bản test (APP_MAZE 0) dùng đường ngắt cũ trong main.c */
/**
  ******************************************************************************
  * @file    robot_hsm.c
  * @brief   Máy trạng thái phân cấp duy nhất của xe (xem robot_hsm.h).
  *
  * Bố cục:
  *   1. Dữ liệu trung tâm g_robot + API an toàn giữa main và ngắt
  *   2. NGẮT TIM9: Sensors_And_Faults_Update_ISR -> Robot_DecideNextState (HSM_Transition = người ghi duy nhất)
  *      -> phản xạ động cơ theo vỏ bọc -> MPU6500_Tick
  *   3. LUỒNG CHÍNH: Robot_MainExecute - tác vụ lúc vào trạng thái (leaf_entered) + tác vụ liên tục (đọc tường lúc chạy,
  *      còi, UART). Main không bao giờ gán state: chỉ điền goal rồi bật cmd_flags.
  ******************************************************************************
  */
#include "robot_hsm.h"
#include "main.h"           /* HAL, UART_Print, UART_TryRead */
#include "pid.h"            /* Motion_* (HSM), tốc độ bánh, motor_hw_ok */
#include "mpu6500.h"        /* robot_lifted, imu_state, imu_ready, MPU6500_Setup, Gyro_Zero_ISR_* */
#include "adc.h"
#include "mode_manager.h"   /* MM_* dịch vụ: còi, chọn mode, Flash, kiểm tra thuần trong ngắt */
#include "solving_maze.h"   /* Maze_* */
#include "collision.h"      /* Số liệu va chạm (in khi tạm dừng) */
#include "flash_storage.h"  /* FLASH_SAVE_* */
#include "odometry.h"       /* Odo_SetCell: tư thế hệ mê cung (chạy song song) */
#include <stdio.h>          /* snprintf */
#include <math.h>           /* fabsf */

/* =====================================================================================================
 * 1. DỮ LIỆU TRUNG TÂM + API
 * =================================================================================================== */
/* Trạng thái đầu = ST_BOOT_HW_CHECK bằng khởi tạo tĩnh (không có lệnh gán ngoài HSM_Transition) */
RobotContext_t g_robot = {
    .state         = ST_BOOT_HW_CHECK,
    .prev_state    = ST_BOOT_HW_CHECK,
    .leaf_entered  = true,
    .super_entered = true,
    .feature_flags = FEAT_DEFAULT
};

/* Riêng ngắt (bộ phân xử): kết quả chuyển động pid.c vừa báo, lý do vào BRAKE, cua nối, bộ đếm */
static uint8_t  isr_pending_mres = MRES_NONE;      /* Robot_MotionReport ghi, bộ phân xử đọc */

#if APP_MAZE_LOG
/* Ghi vết cờ (robot_hsm.h HSM_TRACE_*): ngắt ghi vào trace_buf (vòng), luồng chính in khi lỗi.
 * Dịch khi APP_MAZE_LOG = 1 (app_config.h), ghi / in khi FEAT_MAZE_LOG bật lúc chạy */
typedef struct {
    uint32_t tick;                 /* g_robot.tick_2ms */
    uint16_t st, prev;             /* Trạng thái sau quyết định <- trước quyết định */
    uint16_t cmd;                  /* cmd_flags vừa ăn */
    uint16_t evt;                  /* event_flags vừa ăn (gồm cả nút ảo mắt phải) */
    uint8_t  flt, mres, chain, err;
} HsmTraceRec;
static HsmTraceRec       trace_buf[HSM_TRACE_N];
static volatile uint16_t trace_head   = 0U;       /* Chỗ ghi kế tiếp */
static volatile uint16_t trace_count  = 0U;       /* Số bản ghi hợp lệ (<= HSM_TRACE_N) */
static volatile uint8_t  trace_frozen = 0U;       /* Luồng chính đang in: ngắt không ghi */
static uint32_t          trace_last_flt = 0U;
#endif /* APP_MAZE_LOG */
static uint8_t  brake_reason     = MRES_DONE;      /* Kết quả trả về ST_RUN_DECIDE khi BRAKE xong */
static uint8_t  curve_chained    = 0U;             /* Cua hiện tại nối từ đoạn thẳng (ra cung -> CRUISE) */
static uint8_t  back_ok          = 0U;             /* Lùi ép tường sau thành công (tới BACK_FWD) */
static uint32_t still_ticks      = 0U;             /* ST_PAUSE_HOLD_3S: chu kỳ đứng yên liên tục */
static uint32_t prep_ok_ticks    = 0U;             /* ST_PREP_WAIT_SAFE: chu kỳ an toàn liên tục */
/* MỐC LED GIỮA Ô (pid.h LEDCAL_*): MODE 3, ST_PREP_ZERO_GYRO (xe đứng yên giữa ô xuất phát 0.5 s) cộng dồn trong ngắt,
 * main đọc ở lần vào ST_RUN_DECIDE ngay sau (ngắt đã thôi cộng) */
static float    ledcal_sum_l = 0.0f, ledcal_sum_r = 0.0f;
static uint32_t ledcal_raw_l = 0U, ledcal_raw_r = 0U;
static uint16_t ledcal_n = 0U;
static uint8_t  boot_imu_done    = 0U;             /* Main đã chạy MPU6500_Setup (FAULT_HW_IMU có nghĩa) */

void Robot_SetCmd(uint32_t cmd)
{
    __disable_irq();                               /* Đọc-sửa-ghi: ngắt TIM9 cũng xóa bit trong cmd_flags */
    g_robot.cmd_flags |= cmd;
    __enable_irq();
}
void Robot_SubmitMotionCmd(uint32_t cmd, const MotionGoal_t *goal)
{
    __disable_irq();                               /* goal đầy đủ TRƯỚC, bit lệnh SAU CÙNG, cùng 1 đoạn tắt ngắt */
    if (goal != NULL) {
        g_robot.goal = *goal;
    }
    g_robot.cmd_flags |= cmd;
    __enable_irq();
}
void Robot_RequestError(uint8_t err)
{
    __disable_irq();
    g_robot.err_code   = err;
    g_robot.cmd_flags |= CMD_REQ_ERROR;
    __enable_irq();
}
void Robot_SetFeature(uint32_t mask, bool on)
{
    __disable_irq();
    if (on) {
        g_robot.feature_flags |= mask;
    } else {
        g_robot.feature_flags &= ~mask;
    }
    __enable_irq();
}
RobotState_t Robot_GetStateHex(void)
{
    return g_robot.state;
}
/* Gọi trong ngắt (pid.c, cùng chu kỳ TIM9): main không ghi event_flags nên không cần tắt ngắt */
void Robot_RaiseEvent(uint32_t evt)
{
    g_robot.event_flags |= evt;
}
void Robot_MotionReport(uint32_t evt, uint8_t mres)
{
    isr_pending_mres = mres;
    if (mres == MRES_ABORT) {
        g_robot.fault_flags |= FAULT_MOTION_ABORT;
    }
    g_robot.event_flags |= evt;
}

/* =====================================================================================================
 * 2. NGẮT TIM9
 * =================================================================================================== */
/* NGƯỜI GHI DUY NHẤT của g_robot.state */
static void HSM_Transition(RobotState_t next)
{
    const RobotState_t cur = g_robot.state;
    g_robot.prev_state      = cur;
    g_robot.state           = next;
    g_robot.leaf_enter_tick = g_robot.tick_2ms;
    g_robot.leaf_timeout_ticks = 0U;
    if (HSM_SG_OF(next) != HSM_SG_OF(cur)) {
        g_robot.group_enter_tick = g_robot.tick_2ms;
    }
    if (HSM_SUPER_OF(next) != HSM_SUPER_OF(cur)) {
        g_robot.super_entered = true;
    }
    if ((g_robot.rq_active != 0U) && (next != ST_STRAIGHT_CRUISE) && (next != ST_CURVE_ARC)) {
        g_robot.rq_active = 0U;
        Motion_QueueResetISR();
    }
    if (next == ST_IDLE_READY) {                   /* Lỗi điều kiện của lượt trước không mang sang lượt sau */
        g_robot.fault_flags &= ~(FAULT_MOTION_TIMEOUT | FAULT_MOTION_ABORT);
        g_robot.pause_faults = 0U;
        g_robot.ui_stage     = 0U;
        g_robot.ui_count     = 0U;
        g_robot.ui_r_count   = 0U;
    }
    g_robot.leaf_entered = true;
    g_robot.transitions++;
}
/* Nhóm dùng PID vận tốc (bước 3) */
static bool State_UsesMotorPID(RobotState_t st)
{
    const uint8_t sup = HSM_SUPER_OF(st), grp = HSM_GROUP_OF(st);
    return (sup == (uint8_t)SUPER_ACTIVE_RUN) &&
           ((grp == (uint8_t)GRP_RUN_STRAIGHT) || (grp == (uint8_t)GRP_RUN_CURVE) || (grp == (uint8_t)GRP_RUN_PIVOT) ||
            (st == ST_ALIGN_FRONT_WALL) || (st == ST_ALIGN_BACK_FWD));
}
static bool Robot_IsStill(void)
{
    return (fabsf(speed_left_mms) < STILL_SPEED_MMS) && (fabsf(speed_right_mms) < STILL_SPEED_MMS);
}

/* BƯỚC 1: cảm biến + cờ lỗi (lọc qua feature_flags) + sự kiện IR trái + đếm đứng yên + zero gyro */
static void Sensors_And_Faults_Update_ISR(void)
{
    const RobotState_t st = g_robot.state;
    uint32_t f;
    uint32_t evt = 0U;
    g_robot.tick_2ms++;
    Motor_Sensors_Tick();                          /* Encoder -> vận tốc / quãng đường / odometry, IR_Tick */

    /* Cổng phát hiện trong IMU theo cờ tính năng (tắt: IMU không khóa -> không reset yaw khi "đặt xuống" giữa lượt) */
    lift_detect_enable      = (uint8_t)FEAT_IS_ON(FEAT_LIFT_DETECT);
    collision_detect_enable = (uint8_t)FEAT_IS_ON(FEAT_COLLISION_DETECT);
    wall_avoid_enable       = (uint8_t)FEAT_IS_ON(FEAT_WALL_AVOID);

    /* Cờ lỗi: tính lại mỗi chu kỳ; giữ 2 bit do bộ phân xử / pid.c đặt (xóa khi về IDLE) */
    f = g_robot.fault_flags & (FAULT_MOTION_TIMEOUT | FAULT_MOTION_ABORT);
    if ((boot_imu_done != 0U) && (imu_ready == 0U)) {
        f |= FAULT_HW_IMU;
    }
    if (motor_hw_ok == 0U) {
        f |= FAULT_HW_MOTOR;
    }
    if (FEAT_IS_ON(FEAT_LIFT_DETECT) && (robot_lifted != 0U) && (imu_state != IMU_STATE_CRASHED)) {
        f |= FAULT_LIFTED;
    }
    if (FEAT_IS_ON(FEAT_COLLISION_DETECT) && (robot_lifted != 0U) && (imu_state == IMU_STATE_CRASHED)) {
        f |= FAULT_CRASHED;
    }
    if (MM_EncSlip_ISR((uint8_t)(FEAT_IS_ON(FEAT_ENC_SLIP_DETECT) && State_UsesMotorPID(st) && (motor_pid_enable != 0U))) != 0U) {
        f |= FAULT_ENC_SLIP;
    }
    if ((imu_ready != 0U) && (MPU6500_OffsetsTrusted() == 0U)) {
        f |= FAULT_IMU_UNCALIB;
    }
    g_robot.fault_flags = f;

    /* Nút ảo mắt IR trái (chống dội bằng tick) */
    MM_UI_Debounce_ISR(g_robot.tick_2ms, &evt);

    /* ST_PAUSE_HOLD_3S: đứng yên liên tục 3 s (IR, bánh, rung gia tốc, gyro); biến động -> chụp lại mốc, đếm lại */
    if (st == ST_PAUSE_HOLD_3S) {
        if (MM_Still_Holding_ISR() == 0U) {
            MM_Still_Restart_ISR();
            still_ticks = 0U;
        } else if (++still_ticks >= HSM_STILL_TICKS) {
            evt |= EVT_STILL_3S_DONE;
        } else {
            /* Đang đếm */
        }
    }
    /* ST_PREP_WAIT_SAFE: bỏ tay khỏi cả 2 mắt bên + không bị nhấc + offset gyro tin được + bánh đứng, liên tục */
    if (st == ST_PREP_WAIT_SAFE) {
        if (((f & (FAULT_LIFTED | FAULT_IMU_UNCALIB)) == 0U) && (MM_HandOnLeftEye() == 0U) &&
            (MM_HandOnRightEye() == 0U) && Robot_IsStill()) {
            prep_ok_ticks++;
        } else {
            prep_ok_ticks = 0U;
        }
    }
    /* MODE 3: mốc LED giữa ô = trung bình mắt bên lúc đứng yên giữa ô xuất phát (cùng lúc đo lại gyro) */
    if ((st == ST_PREP_ZERO_GYRO) && (g_robot.run_mode == (uint8_t)MODE_3) && (ledcal_n < 0xFFFFU)) {
        ledcal_sum_l += IR_L_MM();
        ledcal_sum_r += IR_R_MM();
        ledcal_raw_l += adc_value[1];
        ledcal_raw_r += adc_value[2];
        ledcal_n++;
    }
    /* Zero gyro Z không chặn (tích lũy mẫu trong ngắt) */
    if ((st == ST_PREP_ZERO_GYRO) || (st == ST_ALIGN_BACK_ZERO)) {
        const uint8_t r = Gyro_Zero_ISR_Step(g_robot.tick_2ms);
        if (r != GYRO_ZERO_RUNNING) {
            g_robot.gyro_zero_result = r;
            evt |= EVT_GYRO_ZERO_DONE;
        }
    }
    g_robot.event_flags |= evt;
}

/* Về ST_RUN_DECIDE với kết quả cho main */
static void To_Decide(uint8_t mres)
{
    g_robot.last_motion_result = mres;
    HSM_Transition(ST_RUN_DECIDE);
}
/* MODE 1 / 3 (dò map; 12/12/2026 người dùng: "chức năng cơ bản mode 3 và mode 1 phải đồng bộ giống nhau" -> MODE 3 gỡ
 * lỗi y hệt MODE 1): lỗi chuyển động không về ERROR mà về ST_RUN_DECIDE (MRES_RECOVER): bộ giải chốt ô, xóa tường MAZE_RECOVER_CELLS ô ghi
 * gần nhất, dò tiếp (solving_maze.h MAZE_RECOVER_*). Hết lượt gỡ / MODE 2: false -> báo lỗi như cũ */
static volatile uint8_t recover_err = 0U;          /* Lỗi vừa gỡ (main in ra) */
static bool Try_Recover(uint8_t err)
{
    bool ok = false;
    if (((g_robot.run_mode == (uint8_t)MODE_1) || (g_robot.run_mode == (uint8_t)MODE_3)) &&
        (g_robot.recover_count < MAZE_RECOVER_MAX)) {
        g_robot.recover_count++;
        recover_err = err;
        g_robot.fault_flags &= ~(FAULT_MOTION_TIMEOUT | FAULT_MOTION_ABORT);
        g_robot.cmd_flags = 0U;                    /* Hủy lệnh đang chờ của đoạn hỏng */
        g_robot.last_motion_result = MRES_RECOVER;
        HSM_Transition(ST_RUN_DECIDE);
        ok = true;
    }
    return ok;
}
static void To_Error(uint8_t err)
{
    if (g_robot.err_code == ERR_NONE) {
        g_robot.err_code = err;
    }
    HSM_Transition(ST_ERR_LOG_SAVE);
}

/* Nạp trực tiếp phần tử thứ idx của hàng đợi run_queue[] trong ngắt TIM9 (0 ms trễ luồng chính, không bao giờ CHAIN_REFUSED) */
static void Arbiter_DispatchQueueSeg(uint16_t idx)
{
    const RunSeg_t *seg = Maze_GetRunSeg(idx);
    if (seg == NULL) {
        g_robot.rq_active = 0U;
        Motion_QueueResetISR();
        To_Error(ERR_NO_PATH);
        return;
    }
    g_robot.rq_active = 1U;
    g_robot.rq_idx    = idx;
    if (seg->kind == (uint8_t)RSEG_STRAIGHT) {
        const uint32_t to_ms = Motion_LoadQueueStraight(seg->dist_mm, seg->v_max_mms, seg->v_end_mms,
                                                        seg->is_diag, seg->edge_off_mm, seg->stop_end,
                                                        (float)seg->front_ref_mm);
        HSM_Transition(ST_STRAIGHT_CRUISE);
        g_robot.group_enter_tick   = g_robot.tick_2ms;
        g_robot.leaf_timeout_ticks = HSM_TICKS(to_ms);
    } else {
        const uint32_t to_ms = Motion_LoadQueueArc((CurveType_t)seg->curve_type, seg->turn_dir, seg->v_max_mms);
        HSM_Transition(ST_CURVE_ARC);
        g_robot.group_enter_tick   = g_robot.tick_2ms;
        g_robot.leaf_timeout_ticks = HSM_TICKS(to_ms);
    }
}

/* BƯỚC 2: BỘ PHÂN XỬ. Tầng 1 (vỏ cha) -> tầng 2 (nhóm) -> tầng 3 (lá). Mỗi chu kỳ tối đa 1 lần chuyển trạng thái */
static void Robot_DecideNextState(void)
{
    const RobotState_t st  = g_robot.state;
    const uint8_t      sup = HSM_SUPER_OF(st);
    const uint16_t     sg  = HSM_SG_OF(st);
    const uint32_t     evt = g_robot.event_flags;
    const uint32_t     cmd = g_robot.cmd_flags;
    const uint32_t     flt = g_robot.fault_flags;
    const uint32_t     t_leaf = g_robot.tick_2ms - g_robot.leaf_enter_tick;
    const uint32_t     t_grp  = g_robot.tick_2ms - g_robot.group_enter_tick;
    const uint8_t      mres = isr_pending_mres;
    g_robot.event_flags = 0U;                      /* Sự kiện: ăn hết ở chu kỳ này */
    g_robot.cmd_flags  &= ~cmd;                    /* Lệnh: ăn hết (không hợp trạng thái hiện tại = bỏ) */

    /* ---------- TẦNG 1: VỎ CHA ---------- */
    if (sup != (uint8_t)SUPER_BOOT) {
        if (((cmd & CMD_REQ_ERROR) != 0U) && (sup != (uint8_t)SUPER_ERROR)) {
            To_Error(ERR_NONE);                    /* err_code main đã đặt (Robot_RequestError) */
            return;
        }
        if (((flt & FAULT_HARD_MASK) != 0U) &&
            ((sup == (uint8_t)SUPER_ACTIVE_RUN) || (sg == HSM_SG_OF(ST_PREP_WAIT_SAFE)))) {
            To_Error(ERR_HW);
            return;
        }
        if (sup == (uint8_t)SUPER_ACTIVE_RUN) {
            /* Lưới an toàn chung. Ngoại lệ duy nhất: đang ép tường sau hở vòng thì va chạm / bánh khựng là bình thường,
             * chỉ còn xét bị nhấc */
            const uint32_t mask = (st == ST_ALIGN_BACK_PUSH) ? FAULT_LIFTED : FAULT_SAFETY_ALL;
            if ((flt & mask) != 0U) {
                g_robot.pause_faults = flt & mask;
                g_robot.cmd_flags = 0U;            /* Hủy mọi lệnh đang chờ */
                HSM_Transition(ST_PAUSE_SAVE);
                return;
            }
            if ((flt & FAULT_MOTION_ABORT) != 0U) {
                if (!Try_Recover(ERR_MOTION_ABORT)) {
                    To_Error(ERR_MOTION_ABORT);
                }
                return;
            }
        }
        if (((cmd & CMD_REQ_IDLE) != 0U) && (st != ST_IDLE_READY)) {
            HSM_Transition(ST_IDLE_READY);
            return;
        }
    }

    /* ---------- TẦNG 2: GIỚI HẠN THỜI GIAN NHÓM ---------- */
    if ((sg == HSM_SG_OF(ST_PREP_WAIT_SAFE)) && (t_grp >= HSM_PREP_TIMEOUT_TICKS)) {
        To_Error(ERR_PREP_TIMEOUT);
        return;
    }
    if (((sg == HSM_SG_OF(ST_CURVE_ENTRY)) && (t_grp >= HSM_CURVE_TIMEOUT_TICKS)) ||
        ((sg == HSM_SG_OF(ST_PIVOT_TURN_90)) && (t_grp >= HSM_PIVOT_TIMEOUT_TICKS)) ||
        ((sg == HSM_SG_OF(ST_STRAIGHT_CRUISE)) && (g_robot.leaf_timeout_ticks != 0U) && (t_leaf >= g_robot.leaf_timeout_ticks))) {
        g_robot.fault_flags |= FAULT_MOTION_TIMEOUT;
        if (!Try_Recover(ERR_MOTION_TIMEOUT)) {
            To_Error(ERR_MOTION_TIMEOUT);
        }
        return;
    }
    if ((sg == HSM_SG_OF(ST_ALIGN_FRONT_WALL)) && (t_grp >= HSM_ALIGN_TIMEOUT_TICKS)) {
        To_Decide(MRES_FAILED);                    /* Căn tường quá giờ: không phải lỗi cứng */
        return;
    }

    /* ---------- TẦNG 3: TRẠNG THÁI CON ---------- */
    switch (st) {
    /* BOOT: main làm từng bước (kiểm tra phần cứng, hiệu chỉnh IMU, đọc Flash) rồi báo */
    case ST_BOOT_HW_CHECK:
        if ((cmd & CMD_MAIN_STEP_DONE) != 0U) {
            HSM_Transition(ST_BOOT_IMU_CALIB);
        }
        break;
    case ST_BOOT_IMU_CALIB:
        if ((cmd & CMD_MAIN_STEP_DONE) != 0U) {
            boot_imu_done = 1U;
            HSM_Transition(ST_BOOT_FLASH_LOAD);
        }
        break;
    case ST_BOOT_FLASH_LOAD:
        if ((cmd & CMD_BOOT_DONE) != 0U) {
            if ((flt & FAULT_HARD_MASK) != 0U) {
                To_Error(ERR_HW);
            } else {
                HSM_Transition(ST_IDLE_READY);
            }
        }
        break;

    /* STANDBY */
    case ST_IDLE_READY:
        if ((evt & EVT_UI_IR_PRESSED) != 0U) {
            g_robot.ui_stage   = 0U;
            g_robot.ui_count   = 1U;
            g_robot.ui_r_count = 0U;
            HSM_Transition(ST_UI_BEEP_COUNT);
        }
        break;
    case ST_UI_M2_WAIT_SPEED:
        /* MODE 2 đã chốt thuật toán: chờ chọn tốc độ (IR trái: 0=1.0, 1=1.5, 2=2.0, 3=2.5 m/s)
         * và phương án (IR phải: 0/1=Ổn định mặc định, 2=Tối đa) trong cửa sổ UI_WINDOW_MS (3 s) */
        if ((evt & (EVT_UI_IR_PRESSED | EVT_UI_R_IR_PRESSED)) != 0U) {
            g_robot.ui_stage   = 1U;
            g_robot.ui_count   = ((evt & EVT_UI_IR_PRESSED)   != 0U) ? 1U : 0U;
            g_robot.ui_r_count = ((evt & EVT_UI_R_IR_PRESSED) != 0U) ? 1U : 0U;
            HSM_Transition(ST_UI_BEEP_COUNT);
        } else if (t_leaf >= HSM_UI_WINDOW_TICKS) {
            g_robot.ui_stage   = 1U;
            g_robot.ui_count   = 0U;
            g_robot.ui_r_count = 0U;
            HSM_Transition(ST_UI_VALIDATE);
        } else {
            /* Đang chờ chọn tốc độ / phương án */
        }
        break;
    case ST_UI_BEEP_COUNT:
    case ST_UI_WAIT_WINDOW:
        {
            bool got_press = false;
            /* Giai đoạn 0 (chọn mode): sau khi đã bắt đầu che mắt phải (ui_r_count > 0), khóa ui_count để tránh quẹt
             * nhầm mắt trái biến MODE 2 + phải thành MODE 3 xóa map Flash.
             * Giai đoạn 1 (MODE 2 chọn tốc độ + phương án): đếm độc lập cả mắt trái (tốc độ) lẫn mắt phải (phương án) */
            if (((evt & EVT_UI_IR_PRESSED) != 0U) && ((g_robot.ui_stage != 0U) || (g_robot.ui_r_count == 0U))) {
                if (g_robot.ui_count < 0xFFU) {
                    g_robot.ui_count++;
                }
                got_press = true;
            }
            if ((evt & EVT_UI_R_IR_PRESSED) != 0U) {
                if (g_robot.ui_r_count < 0xFFU) {
                    g_robot.ui_r_count++;
                }
                got_press = true;
            }
            if (got_press) {                       /* Che thêm (trái / phải): kêu 1 tiếng, cửa sổ 3 s tính lại từ đầu */
                HSM_Transition(ST_UI_BEEP_COUNT);
            } else if ((st == ST_UI_BEEP_COUNT) && ((cmd & CMD_MAIN_STEP_DONE) != 0U)) {
                HSM_Transition(ST_UI_WAIT_WINDOW); /* Main kêu đủ số tiếng, còi tắt */
            } else if ((st == ST_UI_WAIT_WINDOW) && (t_leaf >= HSM_UI_WINDOW_TICKS)) {
                HSM_Transition(ST_UI_VALIDATE);    /* 3 s không che: chốt số lần che */
            } else {
                /* Đang chờ */
            }
        }
        break;
    case ST_UI_VALIDATE:
        if ((cmd & CMD_MAIN_STEP_DONE) != 0U) {    /* MODE 2 chốt xong thuật toán + kêu còi -> đợi IR trái chọn tốc độ */
            g_robot.ui_stage   = 1U;
            g_robot.ui_count   = 0U;
            g_robot.ui_r_count = 0U;
            HSM_Transition(ST_UI_M2_WAIT_SPEED);
        } else if ((cmd & CMD_UI_VALID) != 0U) {   /* Hợp lệ & sẵn sàng chạy (MODE 1 / 3, hoặc MODE 2 đã chọn tốc độ) */
            g_robot.ui_stage = 0U;
            prep_ok_ticks = 0U;
            HSM_Transition(ST_PREP_WAIT_SAFE);
        } else {
            /* Chờ main kiểm tra / kêu còi chốt */
        }
        break;
    case ST_PREP_WAIT_SAFE:
        if (prep_ok_ticks >= HSM_PREP_SAFE_TICKS) {
            Gyro_Zero_ISR_Begin(g_robot.tick_2ms);
            ledcal_sum_l = ledcal_sum_r = 0.0f;    /* Mốc LED (MODE 3) đo lại từ đầu */
            ledcal_raw_l = ledcal_raw_r = 0U;
            ledcal_n = 0U;
            HSM_Transition(ST_PREP_ZERO_GYRO);
        }
        break;
    case ST_PREP_ZERO_GYRO:
        if ((evt & EVT_GYRO_ZERO_DONE) != 0U) {    /* Bị chạm / rung: giữ offset cũ (vẫn tự bám khi đứng yên) */
            Motion_SetOriginISR();                 /* Hướng + vị trí lúc xuất phát làm gốc */
            To_Decide(MRES_NONE);
        }
        break;

    /* ACTIVE_RUN - STATIC: xe phanh, main quyết định / lưu Flash / còi */
    case ST_RUN_DECIDE:
        if ((cmd & CMD_REQ_STRAIGHT) != 0U) {
            const MotionGoal_t *g = &g_robot.goal;
            const uint32_t to_ms = Motion_LoadStraight(g->target_dist_mm, g->max_speed_mms, g->slow_dist_mm, g->exit_speed_mms,
                                                       g->start_off_mm);   /* to_ms đã tính cả quãng start_off_mm */
            HSM_Transition(ST_STRAIGHT_CRUISE);
            g_robot.leaf_timeout_ticks = HSM_TICKS(to_ms);
        } else if ((cmd & CMD_REQ_CURVE) != 0U) {
            const MotionGoal_t *g = &g_robot.goal;
            const int8_t dir = (g->turn_dir < 0) ? (int8_t)1 : (int8_t)-1;     /* Đặc tả -1 trái -> nội bộ +1 trái */
            if (FEAT_IS_ON(FEAT_SMOOTH_CURVE) &&
                (Motion_LoadCurve(dir, g->target_dist_mm, g->exit_dist_mm, 0.0f, g->max_speed_mms) != 0U)) {
                curve_chained = 0U;
                HSM_Transition(ST_CURVE_ENTRY);
            } else {
                Motion_LoadPivot((dir > 0) ? 90.0f : -90.0f);   /* Hạ cấp mềm: quay tại chỗ */
                HSM_Transition(ST_PIVOT_TURN_90);
            }
        } else if ((cmd & (CMD_REQ_PIVOT_90 | CMD_REQ_PIVOT_180)) != 0U) {
            Motion_LoadPivot(g_robot.goal.target_angle_deg);
            HSM_Transition(((cmd & CMD_REQ_PIVOT_180) != 0U) ? ST_PIVOT_UTURN_180 : ST_PIVOT_TURN_90);
        } else if ((cmd & CMD_REQ_ALIGN_FRONT) != 0U) {
            if (FEAT_IS_ON(FEAT_FRONT_WALL_ALIGN)) {
                Motion_LoadAlignFront();
                HSM_Transition(ST_ALIGN_FRONT_WALL);
            } else {
                To_Decide(MRES_SKIPPED);
            }
        } else if ((cmd & CMD_REQ_ALIGN_BACK) != 0U) {
            if (FEAT_IS_ON(FEAT_BACK_WALL_ALIGN)) {
                back_ok = 0U;
                Motion_LoadAlignBack();
                HSM_Transition(ST_ALIGN_BACK_PUSH);
            } else {
                To_Decide(MRES_SKIPPED);
            }
        } else if ((cmd & CMD_REQ_CHECKPOINT) != 0U) {
            HSM_Transition(ST_RUN_CHECKPOINT);
        } else if ((cmd & CMD_REQ_GOAL_BEEP) != 0U) {
            HSM_Transition(ST_RUN_GOAL_BEEP);
        } else if ((cmd & CMD_REQ_FINISH) != 0U) {
            HSM_Transition(ST_RUN_FINISH);
        } else if ((cmd & CMD_REQ_RUN_QUEUE) != 0U) {
            const uint16_t qlen = Maze_GetRunQueueLen();
            if (qlen > 0U) {
                g_robot.rq_len = qlen;
                Motion_QueueResetISR();
                Arbiter_DispatchQueueSeg(0U);
            } else {
                To_Error(ERR_NO_PATH);
            }
        } else {
            /* Chờ main quyết định */
        }
        break;
    case ST_RUN_CHECKPOINT:
    case ST_RUN_GOAL_BEEP:
        if ((cmd & CMD_MAIN_STEP_DONE) != 0U) {
            To_Decide(MRES_NONE);
        }
        break;
    case ST_RUN_FINISH:
        break;                                     /* Main lưu / gửi map rồi CMD_REQ_IDLE (tầng 1) */

    /* ACTIVE_RUN - STRAIGHT */
    case ST_STRAIGHT_CRUISE:
        if ((evt & EVT_FRONT_WALL_STOP) != 0U) {
            brake_reason = MRES_FRONT_WALL;
            Motion_LoadBrake(1U);
            HSM_Transition(ST_STRAIGHT_BRAKE);
            g_robot.leaf_timeout_ticks = HSM_BRAKE_TIMEOUT_TICKS;   /* Tầng 2: nhóm STRAIGHT quá giờ -> lỗi */
        } else if (g_robot.rq_active != 0U) {
            if ((evt & EVT_PHASE_DONE) != 0U) {
                const RunSeg_t *seg = Maze_GetRunSeg(g_robot.rq_idx);
                if ((seg == NULL) || (seg->stop_end != 0U) || ((uint16_t)(g_robot.rq_idx + 1U) >= g_robot.rq_len)) {
                    brake_reason = MRES_DONE;
                    Motion_LoadBrake(0U);
                    HSM_Transition(ST_STRAIGHT_BRAKE);
                    g_robot.leaf_timeout_ticks = HSM_BRAKE_TIMEOUT_TICKS;
                } else {
                    Arbiter_DispatchQueueSeg((uint16_t)(g_robot.rq_idx + 1U));
                }
            } else if ((evt & EVT_MOTION_DONE) != 0U) {
                To_Decide(MRES_DONE);
            } else {
                /* Đang chạy theo run_queue[] */
            }
        } else if ((cmd & CMD_REQ_CURVE) != 0U) {
            const MotionGoal_t *g = &g_robot.goal;
            const int8_t dir = (g->turn_dir < 0) ? (int8_t)1 : (int8_t)-1;
            if (FEAT_IS_ON(FEAT_SMOOTH_CURVE) &&
                (Motion_ChainCurve(dir, g->target_dist_mm, g->exit_dist_mm, g->wide_arc, g->emg_arc, g->force_arc) != 0U)) {
                g_robot.chain_status = CHAIN_ACCEPTED;
                curve_chained = 1U;
                HSM_Transition(ST_CURVE_ENTRY);
            } else {
                /* Không kịp cua / cua cong tắt: dừng ở tâm ô góc, main quay tại chỗ ở lần quyết định sau */
                g_robot.chain_status = CHAIN_REFUSED;
                if (g->wide_arc == 0U) {
                    Motion_UpdateStraight(g->target_dist_mm, 0.0f, 0.0f);
                }
            }
        } else if ((evt & EVT_PHASE_DONE) != 0U) { /* Tới đích đoạn */
            brake_reason = MRES_DONE;
            Motion_LoadBrake(0U);
            HSM_Transition(ST_STRAIGHT_BRAKE);
            g_robot.leaf_timeout_ticks = HSM_BRAKE_TIMEOUT_TICKS;
        } else if ((cmd & CMD_REQ_STRAIGHT) != 0U) {
            const MotionGoal_t *g = &g_robot.goal;
            Motion_UpdateStraight(g->target_dist_mm, g->slow_dist_mm, g->exit_speed_mms);   /* Kéo dài / rút ngắn */
        } else if ((evt & EVT_MOTION_DONE) != 0U) {
            To_Decide(MRES_DONE);
        } else {
            /* Đang chạy */
        }
        break;
    case ST_STRAIGHT_BRAKE:
        if ((cmd & CMD_REQ_CURVE) != 0U) {
            g_robot.chain_status = CHAIN_REFUSED;  /* Đang dừng: không nối cua */
        }
        if ((evt & EVT_FRONT_WALL_STOP) != 0U) {
            brake_reason = MRES_FRONT_WALL;
            Motion_LoadBrake(1U);
        } else if ((evt & EVT_MOTION_DONE) != 0U) {
            To_Decide(brake_reason);
        } else {
            /* Đang hãm */
        }
        break;

    /* ACTIVE_RUN - CURVE (pid.c Curve_Update tự chuyển pha theo quãng đường, ở đây đi theo bằng sự kiện) */
    case ST_CURVE_ENTRY:
    case ST_CURVE_ARC:
    case ST_CURVE_EXIT:
        if (g_robot.rq_active != 0U) {
            if ((evt & EVT_PHASE_DONE) != 0U) {
                if ((uint16_t)(g_robot.rq_idx + 1U) < g_robot.rq_len) {
                    Arbiter_DispatchQueueSeg((uint16_t)(g_robot.rq_idx + 1U));
                } else {
                    To_Decide(MRES_DONE);
                }
            }
            break;
        }
        if ((evt & EVT_CURVE_BLOCKED) != 0U) {     /* Phía rẽ có tường: hủy cua, hãm tới tâm ô góc (không lỗi) */
            brake_reason = MRES_CURVE_BLOCKED;
            Motion_LoadBrakeFromCurve(0U);
            HSM_Transition(ST_STRAIGHT_BRAKE);
            g_robot.leaf_timeout_ticks = HSM_BRAKE_TIMEOUT_TICKS;
        } else if ((evt & EVT_FRONT_WALL_STOP) != 0U) {
            brake_reason = MRES_FRONT_WALL;
            Motion_LoadBrakeFromCurve(1U);
            HSM_Transition(ST_STRAIGHT_BRAKE);
            g_robot.leaf_timeout_ticks = HSM_BRAKE_TIMEOUT_TICKS;
        } else if ((evt & EVT_PHASE_DONE) != 0U) {
            if (st == ST_CURVE_ENTRY) {
                HSM_Transition(ST_CURVE_ARC);
            } else if ((st == ST_CURVE_ARC) && (curve_chained != 0U)) {
                Motion_LoadChainExit();            /* Ra cung: đi thẳng tiếp theo hướng mới, không dừng */
                HSM_Transition(ST_STRAIGHT_CRUISE);
                g_robot.leaf_timeout_ticks = HSM_TICKS(MOTION_TIMEOUT_MS) +
                                             HSM_TICKS((uint32_t)(2000.0f * g_robot.goal.exit_dist_mm / STRAIGHT_VLIM_MIN_MMS));
            } else if (st == ST_CURVE_ARC) {
                HSM_Transition(ST_CURVE_EXIT);
            } else {
                /* Không có pha sau EXIT */
            }
        } else if ((evt & EVT_MOTION_DONE) != 0U) {
            To_Decide((mres == MRES_CURVE_BLOCKED) ? MRES_CURVE_BLOCKED : MRES_DONE);
        } else {
            /* Đang cua */
        }
        break;

    /* ACTIVE_RUN - PIVOT */
    case ST_PIVOT_TURN_90:
    case ST_PIVOT_UTURN_180:
        if ((evt & EVT_MOTION_DONE) != 0U) {
            To_Decide(MRES_DONE);
        }
        break;

    /* ACTIVE_RUN - ALIGN */
    case ST_ALIGN_FRONT_WALL:
        if ((evt & EVT_MOTION_DONE) != 0U) {
            To_Decide(mres);                       /* MRES_DONE / MRES_FAILED */
        }
        break;
    case ST_ALIGN_BACK_PUSH:
        if ((evt & EVT_PHASE_DONE) != 0U) {
            if (mres == MRES_DONE) {               /* Đã áp phẳng: đặt lại hướng, zero gyro trong lúc ép */
                back_ok = 1U;
                Motion_AlignBackSnap();
                if (BACK_REZERO_GYRO) {
                    Gyro_Zero_ISR_Begin(g_robot.tick_2ms);
                    HSM_Transition(ST_ALIGN_BACK_ZERO);
                } else {
                    /* 11/12/2026: KHÔNG tiến BACK_FWD_MM ra tâm ô nữa. Xe đứng ở -BACK_FWD_MM (áp đuôi), bộ giải đọc tường
                     * tại đây (mắt bên nhìn giữa lòng vách ô) rồi đi thẳng luôn từ tường (MotionGoal_t.start_off_mm) */
                    To_Decide(MRES_DONE);
                }
            } else if (mres == MRES_NO_WALL) {     /* Không có tường sau: chạy về chỗ cũ */
                Motion_LoadAlignBackFwd(Motion_BackReturnDist());
                HSM_Transition(ST_ALIGN_BACK_FWD);
            } else {                               /* Không áp phẳng được: rời tường về tâm ô, không đặt lại hướng */
                Motion_LoadAlignBackFwd(BACK_FWD_MM);
                HSM_Transition(ST_ALIGN_BACK_FWD);
            }
        } else if ((evt & EVT_MOTION_DONE) != 0U) {
            To_Decide(MRES_FAILED);                /* Lùi kẹt (quá giờ lùi) */
        } else {
            /* Đang lùi / ép */
        }
        break;
    case ST_ALIGN_BACK_ZERO:
        if ((evt & EVT_GYRO_ZERO_DONE) != 0U) {
            Motion_AlignBackZeroDone((uint8_t)(g_robot.gyro_zero_result == (uint8_t)HAL_OK));
            /* 11/12/2026: áp tường thành công -> quyết định ngay tại -BACK_FWD_MM (không qua ST_ALIGN_BACK_FWD). Các nhánh
             * hỏng (MRES_NO_WALL / không áp phẳng) vẫn qua ST_ALIGN_BACK_FWD như cũ */
            To_Decide(MRES_DONE);
        }
        break;
    case ST_ALIGN_BACK_FWD:
        if ((evt & (EVT_MOTION_DONE | EVT_FRONT_WALL_STOP)) != 0U) {
            To_Decide((back_ok != 0U) ? MRES_DONE : MRES_FAILED);
        }
        break;

    /* PAUSED */
    case ST_PAUSE_SAVE:
        if ((cmd & CMD_MAIN_STEP_DONE) != 0U) {
            HSM_Transition(ST_PAUSE_WAIT_FLAT);
        }
        break;
    case ST_PAUSE_WAIT_FLAT:
        /* Đặt xuống (IMU xác nhận nằm yên) -> đếm 3 s. FEAT_AUTO_RESUME tắt: chờ che mắt IR trái (lệnh tay) */
        if (((flt & (FAULT_LIFTED | FAULT_CRASHED)) == 0U) &&
            (FEAT_IS_ON(FEAT_AUTO_RESUME) || ((evt & EVT_UI_IR_PRESSED) != 0U))) {
            MM_Still_Restart_ISR();
            still_ticks = 0U;
            HSM_Transition(ST_PAUSE_HOLD_3S);
        }
        break;
    case ST_PAUSE_HOLD_3S:
        if ((flt & (FAULT_LIFTED | FAULT_CRASHED)) != 0U) {
            HSM_Transition(ST_PAUSE_WAIT_FLAT);    /* Bị nhấc lại */
        } else if ((evt & EVT_STILL_3S_DONE) != 0U) {
            HSM_Transition(ST_PAUSE_RESUMING);
        } else {
            /* Đang đếm */
        }
        break;
    case ST_PAUSE_RESUMING:
        if ((cmd & CMD_MAIN_STEP_DONE) != 0U) {
            Motion_SetOriginISR();                 /* Hướng + vị trí lúc đặt lại làm gốc (xe đặt đúng ô, đúng hướng) */
            To_Decide(MRES_NONE);
        }
        break;

    /* ERROR */
    case ST_ERR_LOG_SAVE:
        if ((cmd & CMD_MAIN_STEP_DONE) != 0U) {
            HSM_Transition(ST_ERR_ALARM_BEEP);
        }
        break;
    case ST_ERR_ALARM_BEEP:
        if ((cmd & CMD_MAIN_STEP_DONE) != 0U) {
            HSM_Transition(ST_IDLE_READY);
        }
        break;
    default:
        HSM_Transition(ST_IDLE_READY);
        break;
    }
}

/* BƯỚC 3: phản xạ động cơ theo vỏ bọc của trạng thái (vừa chốt ở bước 2) */
static void Motor_Reflex_ISR(void)
{
    const RobotState_t st = g_robot.state;
    motor_output_enable = (uint8_t)FEAT_IS_ON(FEAT_MOTOR_OUTPUT);   /* Tắt: Motor_SetPWM chỉ ghi CCR = 0 (thả trôi) */
    if ((st == ST_ALIGN_BACK_PUSH) || State_UsesMotorPID(st)) {
        /* BACK_PUSH: lùi tới tường bằng PID rồi ép hở vòng (Back_Update tự đặt PWM, PID tắt lúc ép) */
        Motion_PID_Step_2ms(st, (uint8_t)FEAT_IS_ON(FEAT_WALL_PID));
    } else {
        Motion_BrakeHold();                        /* BOOT / STANDBY / STATIC / BACK_ZERO / PAUSED / ERROR */
    }
}

/* Ghi vết (trong ngắt, ngay sau bộ phân xử): chỉ khi có cờ sự kiện / lệnh, cờ lỗi đổi hoặc trạng thái đổi. Sự kiện /
 * lệnh lấy TRƯỚC khi bộ phân xử ăn; cờ lỗi lấy SAU (gồm FAULT_MOTION_TIMEOUT / ABORT bộ phân xử vừa chốt).
 * APP_MAZE_LOG = 0: rỗng. FEAT_MAZE_LOG tắt (mặc định): không ghi */
#if APP_MAZE_LOG
static void Trace_Log(RobotState_t st0, uint32_t evt, uint32_t cmd, uint8_t mres)
{
    const uint32_t flt = g_robot.fault_flags;
    HsmTraceRec *r;
    if ((trace_frozen != 0U) || !FEAT_IS_ON(FEAT_MAZE_LOG)) {
        return;
    }
    if (((evt | cmd) == 0U) && (flt == trace_last_flt) && (g_robot.state == st0)) {
        return;
    }
    trace_last_flt = flt;
    r = &trace_buf[trace_head];
    r->tick  = g_robot.tick_2ms;
    r->st    = (uint16_t)g_robot.state;
    r->prev  = (uint16_t)st0;
    r->cmd   = (uint16_t)cmd;
    r->evt   = (uint16_t)evt;
    r->flt   = (uint8_t)flt;
    r->mres  = mres;
    r->chain = g_robot.chain_status;
    r->err   = g_robot.err_code;
    trace_head = (uint16_t)((trace_head + 1U) % HSM_TRACE_N);
    if (trace_count < HSM_TRACE_N) {
        trace_count++;
    }
}
#else
static inline void Trace_Log(RobotState_t st0, uint32_t evt, uint32_t cmd, uint8_t mres)
{
    (void)st0;
    (void)evt;
    (void)cmd;
    (void)mres;
}
#endif /* APP_MAZE_LOG */

void Robot_ISR_2ms_Update(void)
{
#if APP_TESTS
    if (test_override_isr != 0U) {                 /* Bài test độc lập tạm mượn ngắt TIM9 (không ghi g_robot.state) */
        Motor_Speed_Tick();
        MPU6500_Tick();
        return;
    }
#endif
    Sensors_And_Faults_Update_ISR();               /* 1 */
    {
        const RobotState_t st0 = g_robot.state;    /* Cờ trước khi bộ phân xử ăn -> ghi vết */
        const uint32_t evt0 = g_robot.event_flags, cmd0 = g_robot.cmd_flags;
        const uint8_t  mres0 = isr_pending_mres;
        Robot_DecideNextState();                   /* 2 */
        Trace_Log(st0, evt0, cmd0, mres0);
    }
    Motor_Reflex_ISR();                            /* 3 */
    MPU6500_Tick();                                /* 4. DMA đọc mẫu IMU kế tiếp */
}

/* =====================================================================================================
 * 3. LUỒNG CHÍNH
 * =================================================================================================== */
static char     hsm_msg[160];
static uint16_t ui_beeps_played = 0U;              /* Tổng số tiếng đếm đã kêu (trái + phải) trong lượt chọn này */
static bool     main_step_sent  = false;           /* Đã báo CMD_MAIN_STEP_DONE / CMD_UI_VALID cho lá hiện tại */
static uint32_t wait_report_t   = 0U;              /* Mốc in lý do chờ (ST_PREP_WAIT_SAFE) */
static bool     run_active      = false;           /* Đang có lượt chạy (lỗi thì lưu Flash) */
static bool     recover_wait    = false;           /* MRES_RECOVER: chờ xe đứng yên rồi mới cho bộ giải quyết định */
static uint32_t recover_t0      = 0U;
static uint32_t recover_still_t0 = 0U;

static void Main_Print(const char *s)
{
    MM_Print(s);
}
/* Truy vết: đổi SuperState, hoặc vào PAUSED / ERROR */
static void Main_Trace(RobotState_t st, RobotState_t prev, uint32_t flt)
{
    snprintf(hsm_msg, sizeof(hsm_msg), "[HSM] st=0x%04X prev=0x%04X flt=0x%02lX feat=0x%04lX\r\n", (unsigned)st, (unsigned)prev,
             (unsigned long)flt, (unsigned long)g_robot.feature_flags);
    Main_Print(hsm_msg);
}
static void Main_StepDone(void)
{
    if (!main_step_sent) {
        main_step_sent = true;
        Robot_SetCmd(CMD_MAIN_STEP_DONE);
    }
}
/* 13/12/2026: đặt odometry hệ mê cung theo ô + hướng bộ giải vừa chốt (lượt mới / chạy tiếp sau tạm dừng; xe đứng yên,
 * Motion_SetOriginISR vừa chốt hướng lưới) */
static void Main_OdoFromMaze(void)
{
#if ODO_ENABLE
    uint8_t x, y, h;
    Maze_GetPose(&x, &y, &h);
    Odo_SetCell(x, y, h, Maze_AtBackWall() ? BACK_FWD_MM : 0.0f);
#endif
}
/* 13/12/2026: in tư thế odometry (xe ĐỨNG YÊN) để kiểm chứng trên xe thật. So với ô + hướng bộ giải đang tin (tâm ô, hoặc
 * lùi BACK_FWD_MM nếu đang áp tường sau): lệch dx / dy / dth là sai số odometry NẾU xe thật đứng đúng tâm ô -> đo thước
 * vị trí thật của xe so với tâm ô để biết phần nào là sai odometry, phần nào là xe lệch thật. "tho" = cùng tích phân
 * nhưng không hiệu chỉnh (so xem các nguồn sửa có ích không). Dòng 2: độ bất định, tỉ lệ quãng học được (gợi ý đường kính
 * bánh), số lần sửa mỗi nguồn (cộng dồn từ lúc bật nguồn) */
static void Main_OdoPrint(const char *tag)
{
#if ODO_ENABLE && ODO_PRINT
    uint8_t cx, cy, h;
    float x, y, th, rx, ry, sx, sy;
    if (!Odo_IsValid()) {
        return;
    }
    Maze_GetPose(&cx, &cy, &h);
    Odo_GetPose(&x, &y, &th);
    Odo_GetRaw(&rx, &ry);
    Odo_GetSigma(&sx, &sy);
    {
        static const float ux[4] = { 0.0f, 1.0f, 0.0f, -1.0f };    /* Bắc Đông Nam Tây */
        static const float uy[4] = { 1.0f, 0.0f, -1.0f, 0.0f };
        const float back = Maze_AtBackWall() ? BACK_FWD_MM : 0.0f;
        const float ex = 180.0f * (float)cx - back * ux[h & 3U];
        const float ey = 180.0f * (float)cy - back * uy[h & 3U];
        float dth = th - (90.0f - 90.0f * (float)(h & 3U));
        const float sc = Odo_GetScale();
        while (dth >= 180.0f) dth -= 360.0f;
        while (dth < -180.0f) dth += 360.0f;
        snprintf(hsm_msg, sizeof(hsm_msg),
                 "ODO %s o(%u,%u) %s%s: x %.1f y %.1f th %.1f | lech dx %+.1f dy %+.1f dth %+.1f | tho dx %+.1f dy %+.1f\r\n",
                 tag, (unsigned)cx, (unsigned)cy, MM_DirName(h), (back > 0.0f) ? " ap tuong sau" : "", (double)x, (double)y,
                 (double)th, (double)(x - ex), (double)(y - ey), (double)dth, (double)(rx - ex), (double)(ry - ey));
        Main_Print(hsm_msg);
        snprintf(hsm_msg, sizeof(hsm_msg),
                 "ODO sig %.1f/%.1f ty le %.4f (D banh ~%.2f mm) | sua doc %lu truoc %lu sau %lu ngang %lu bo %lu\r\n",
                 (double)sx, (double)sy, (double)sc, (double)(0.5f * (WHEEL_DIAMETER_L + WHEEL_DIAMETER_R) * sc),
                 (unsigned long)odo_fix_n[ODO_FIX_ALONG], (unsigned long)odo_fix_n[ODO_FIX_FRONT],
                 (unsigned long)odo_fix_n[ODO_FIX_BACK], (unsigned long)odo_fix_n[ODO_FIX_LAT],
                 (unsigned long)odo_fix_n[ODO_FIX_REJECT]);
        Main_Print(hsm_msg);
    }
#else
    (void)tag;
#endif
}
static const char *Err_Name(uint8_t e)
{
    static const char *const names[] = { "?", "phan cung (IMU / dong co)", "cho xuat phat qua 20s (xe chua nam yen / tay con che)",
                                         "chuyen dong qua gio (ket banh?)", "lech huong qua 30 do (sai YAW_SIGN? bi va?)",
                                         "khong con duong toi dich", "chon mode khong hop le",
                                         "MODE 2 gap tuong chan duong bat ngo" };
    return (e < (uint8_t)(sizeof(names) / sizeof(names[0]))) ? names[e] : "?";
}
/* ----- In ghi vết cờ (robot_hsm.h HSM_TRACE_*) ----- */
#if APP_MAZE_LOG
static const char *St_Short(uint16_t s)
{
    switch (s) {
    case ST_BOOT_HW_CHECK:    return "BOOT_HW";
    case ST_BOOT_IMU_CALIB:   return "BOOT_IMU";
    case ST_BOOT_FLASH_LOAD:  return "BOOT_FLASH";
    case ST_IDLE_READY:       return "IDLE";
    case ST_UI_BEEP_COUNT:    return "UI_BEEP";
    case ST_UI_WAIT_WINDOW:   return "UI_WIN";
    case ST_UI_VALIDATE:      return "UI_VALID";
    case ST_UI_M2_WAIT_SPEED: return "UI_M2SPD";
    case ST_PREP_WAIT_SAFE:   return "PREP_SAFE";
    case ST_PREP_ZERO_GYRO:   return "PREP_ZERO";
    case ST_RUN_DECIDE:       return "DECIDE";
    case ST_RUN_CHECKPOINT:   return "CHECKPT";
    case ST_RUN_GOAL_BEEP:    return "GOAL_BEEP";
    case ST_RUN_FINISH:       return "FINISH";
    case ST_STRAIGHT_CRUISE:  return "CRUISE";
    case ST_STRAIGHT_BRAKE:   return "BRAKE";
    case ST_CURVE_ENTRY:      return "C_ENTRY";
    case ST_CURVE_ARC:        return "C_ARC";
    case ST_CURVE_EXIT:       return "C_EXIT";
    case ST_PIVOT_TURN_90:    return "PIV90";
    case ST_PIVOT_UTURN_180:  return "PIV180";
    case ST_ALIGN_FRONT_WALL: return "AL_FRONT";
    case ST_ALIGN_BACK_PUSH:  return "AL_PUSH";
    case ST_ALIGN_BACK_ZERO:  return "AL_ZERO";
    case ST_ALIGN_BACK_FWD:   return "AL_FWD";
    case ST_PAUSE_SAVE:       return "P_SAVE";
    case ST_PAUSE_WAIT_FLAT:  return "P_FLAT";
    case ST_PAUSE_HOLD_3S:    return "P_HOLD";
    case ST_PAUSE_RESUMING:   return "P_RESUME";
    case ST_ERR_LOG_SAVE:     return "ERR_LOG";
    case ST_ERR_ALARM_BEEP:   return "ERR_BEEP";
    default:                  return "?";
    }
}
/* Nối tên các bit đang bật của v vào b (đã có len ký tự): " tag:A,B" */
static size_t Trace_Bits(char *b, size_t len, size_t cap, const char *tag, uint32_t v, const char *const *names, uint8_t n)
{
    uint8_t i;
    bool first = true;
    if ((v == 0U) || (len >= cap)) {
        return len;
    }
    len += (size_t)snprintf(&b[len], cap - len, " %s:", tag);
    for (i = 0U; (i < n) && (len < cap); i++) {
        if ((v & (1UL << i)) != 0U) {
            len += (size_t)snprintf(&b[len], cap - len, first ? "%s" : ",%s", names[i]);
            first = false;
        }
    }
    return (len < cap) ? len : cap - 1U;
}
/* In HSM_TRACE_DUMP_N bản ghi gần nhất (luồng chính, xe đứng yên). Thời gian = ms trước lúc in */
static void Trace_Dump(void)
{
    static const char *const evt_n[10] = { "PHASE", "MDONE", "FWALL", "CBLOCK", "UI_ON", "UI_OFF", "STILL3S", "GZERO",
                                           "UIR_ON", "UIR_OFF" };
    static const char *const cmd_n[15] = { "BOOT", "UIVAL", "STRAIGHT", "CURVE", "PIV90", "PIV180", "AL_F", "AL_B", "CHKPT",
                                           "GOALB", "FINISH", "STEP", "IDLE", "ERROR", "RUNQ" };
    static const char *const flt_n[8]  = { "IMU", "MOTOR", "LIFT", "CRASH", "SLIP", "UNCAL", "TMO", "ABORT" };
    static const char *const mres_n[9] = { "-", "DONE", "FWALL", "CBLOCK", "FAIL", "SKIP", "NOWALL", "WFAIL", "ABORT" };
    static const char *const chain_n[4] = { "-", "CHO", "NHAN", "TU_CHOI" };
    uint16_t n, i;
    uint32_t now;
    if (!FEAT_IS_ON(FEAT_UART_TELEMETRY) || !FEAT_IS_ON(FEAT_MAZE_LOG)) {
        return;
    }
    trace_frozen = 1U;                             /* Ngắt thôi ghi: trace_head / trace_count đứng yên lúc in */
    now = g_robot.tick_2ms;
    n = trace_count;
    if (n > HSM_TRACE_DUMP_N) {
        n = HSM_TRACE_DUMP_N;
    }
    snprintf(hsm_msg, sizeof(hsm_msg), "#TRACE_BEGIN %u (ms truoc luc in | trang thai <- truoc | E su kien C lenh F loi "
             "R ket qua K noi cua)\r\n", (unsigned)n);
    Main_Print(hsm_msg);
    for (i = 0U; i < n; i++) {
        const HsmTraceRec *r = &trace_buf[(uint16_t)((trace_head + HSM_TRACE_N - n + i) % HSM_TRACE_N)];
        size_t len = (size_t)snprintf(hsm_msg, sizeof(hsm_msg), "%6ld %-9s<- %-9s", -(long)((now - r->tick) * 2UL),
                                      St_Short(r->st), (r->st != r->prev) ? St_Short(r->prev) : "");
        len = Trace_Bits(hsm_msg, len, sizeof(hsm_msg) - 3U, "E", r->evt, evt_n, 10U);
        len = Trace_Bits(hsm_msg, len, sizeof(hsm_msg) - 3U, "C", r->cmd, cmd_n, 15U);
        len = Trace_Bits(hsm_msg, len, sizeof(hsm_msg) - 3U, "F", r->flt, flt_n, 8U);
        if (len < sizeof(hsm_msg) - 3U) {
            len += (size_t)snprintf(&hsm_msg[len], sizeof(hsm_msg) - 3U - len, " R:%s K:%s",
                                    (r->mres < 9U) ? mres_n[r->mres] : "?", (r->chain < 4U) ? chain_n[r->chain] : "?");
        }
        if (len > sizeof(hsm_msg) - 3U) {
            len = sizeof(hsm_msg) - 3U;
        }
        hsm_msg[len] = '\r';
        hsm_msg[len + 1U] = '\n';
        hsm_msg[len + 2U] = '\0';
        Main_Print(hsm_msg);
    }
    Main_Print("#TRACE_END\r\n");
    trace_frozen = 0U;
}
#else
static inline void Trace_Dump(void)          /* APP_MAZE_LOG = 0: không có ghi vết */
{
}
#endif /* APP_MAZE_LOG */
/* Lý do ST_PREP_WAIT_SAFE chưa xong (để in) */
static const char *Prep_WaitReason(uint32_t flt)
{
    const char *why = "xe chua dung yen";
    if ((flt & FAULT_IMU_UNCALIB) != 0U) {
        why = "gyro chua hieu chinh duoc: dat xe nam yen tren san ~1s (den PB15 sang)";
    } else if ((flt & FAULT_LIFTED) != 0U) {
        why = "xe chua nam yen tren san (den PB15 tat)";
    } else if (MM_HandOnLeftEye() != 0U) {
        why = "tay con che mat IR trai";
    } else if (MM_HandOnRightEye() != 0U) {
        why = "tay con che mat IR phai";
    } else {
        /* Bánh còn lăn */
    }
    return why;
}

/* Tác vụ lúc VÀO trạng thái (entered = true đúng 1 lần) và tác vụ liên tục */
static void Main_State(RobotState_t st, RobotState_t prev, bool entered, uint32_t flt)
{
    const uint32_t now = HAL_GetTick();
    if (entered) {
        main_step_sent = false;
    }
    switch (st) {
    case ST_BOOT_HW_CHECK:
        if (entered) {
            Main_Print("\r\n[HSM] khoi dong: kiem tra phan cung\r\n");
            Main_StepDone();
        }
        break;
    case ST_BOOT_IMU_CALIB:
        if (entered) {
            /* Khởi tạo + hiệu chỉnh gyro (~1.2-3 s, chặn, xe phải đứng yên): chỉ ở luồng chính. Ngắt TIM9 chưa đọc IMU
             * tới khi imu_ready = 1 (không tranh bus I2C với lệnh đọc kiểu chờ) */
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, (MPU6500_Setup() == HAL_OK) ? GPIO_PIN_SET : GPIO_PIN_RESET);
            Main_StepDone();
        }
        break;
    case ST_BOOT_FLASH_LOAD:
        if (entered) {
            MM_PrintBootInfo();
            Robot_SetCmd(CMD_BOOT_DONE);
        }
        break;

    case ST_IDLE_READY:
        if (entered) {
            run_active = false;
            ui_beeps_played = 0U;
            Main_Print("SAN SANG: IR trai 1=MODE1, 2=MODE2 (+IR phai 0/1=T1, 2=T2, 3=T3), 3=MODE3 (+IR phai 1 lan xac nhan)\r\n");
        }
        if (FEAT_IS_ON(FEAT_UART_TELEMETRY)) {
            const int rx = UART_TryRead();
            if ((rx == (int)'L') || (rx == (int)'l')) {  /* Bật / tắt log mê cung (FEAT_MAZE_LOG) */
                const bool on = !FEAT_IS_ON(FEAT_MAZE_LOG);
                Robot_SetFeature(FEAT_MAZE_LOG, on);
                Main_Print(on ? "MAZE_LOG=ON\r\n" : "MAZE_LOG=OFF\r\n");
            } else if (rx >= 0) {
                Maze_SendMap();                    /* maze_viewer.py xin bản đồ ('M', ~1 s ở 9600 baud, xe đứng yên) */
            }
        }
        break;
    case ST_UI_M2_WAIT_SPEED:
        break;
    case ST_UI_BEEP_COUNT:
        if (entered && ((prev == ST_IDLE_READY) || (prev == ST_UI_M2_WAIT_SPEED))) {
            ui_beeps_played = 0U;
        }
        {
            const uint16_t ui_total = (uint16_t)g_robot.ui_count + (uint16_t)g_robot.ui_r_count;
            /* Mỗi lần che (trái hoặc phải) 1 tiếng; che nhanh hơn còi thì kêu lần lượt */
            if ((ui_beeps_played < ui_total) && (MM_Buzzer_Busy() == 0U)) {
                ui_beeps_played++;
                MM_Beep_Press();
                main_step_sent = false;
            } else if ((ui_beeps_played >= ui_total) && (MM_Buzzer_Busy() == 0U)) {
                Main_StepDone();
            } else {
                /* Còi đang kêu */
            }
        }
        break;
    case ST_UI_WAIT_WINDOW:
        break;
    case ST_UI_VALIDATE:
        if (entered) {
            if (g_robot.ui_stage == 0U) {
                const uint8_t n  = g_robot.ui_count;
                const uint8_t nr = g_robot.ui_r_count;
                const char *err  = MM_Mode_Validate(n, nr);   /* Đọc Flash + chép map + kiểm tra xác nhận mắt phải */
                if (err != NULL) {
                    snprintf(hsm_msg, sizeof(hsm_msg), "Che trai %u, phai %u: KHONG CHAY - %s\r\n",
                             (unsigned)n, (unsigned)nr, err);
                    Main_Print(hsm_msg);
                    Robot_RequestError(ERR_UI_INVALID);
                    main_step_sent = true;
                } else {
                    const uint8_t algo = (n == (uint8_t)MODE_2)
                                             ? ((nr == 0U) ? (uint8_t)MAZE_M2_ALGO_DIJKSTRA : nr)
                                             : (uint8_t)MAZE_M2_ALGO_DIJKSTRA;
                    g_robot.run_mode   = n;
                    g_robot.mode2_algo = algo;
                    if (n == (uint8_t)MODE_2) {
                        snprintf(hsm_msg, sizeof(hsm_msg),
                                 "Che T2 P%u: MODE 2 (%s) -> 3s chon toc do (T:0=1.0,1=1.5,2=2.0,3=2.5) + P1/P2 (P:0/1=On dinh,2=Toi da)\r\n",
                                 (unsigned)nr, MM_Mode2AlgoName(algo));
                        Main_Print(hsm_msg);
                        MM_Beep_Confirm();         /* Tiếng bíp dài báo chốt cấu hình MODE 2, sau đó chờ chọn tốc độ + phương án 3 s */
                    } else if (n == (uint8_t)MODE_3) {
                        snprintf(hsm_msg, sizeof(hsm_msg), "Che trai 3, phai 1: MODE 3 (%s - DA XAC NHAN)\r\n",
                                 MM_ModeName(n));
                        Main_Print(hsm_msg);
                        MM_Beep_Confirm();         /* 1 tiếng dài, chờ hết mới xuất phát */
                    } else {
                        snprintf(hsm_msg, sizeof(hsm_msg), "Che trai %u: MODE %u (%s)\r\n",
                                 (unsigned)n, (unsigned)n, MM_ModeName(n));
                        Main_Print(hsm_msg);
                    }
                }
            } else {
                /* Giai đoạn 1: MODE 2 chọn tốc độ (IR trái: 0=1.0, 1=1.5, 2=2.0, 3=2.5 m/s)
                 * và phương án chạy (IR phải: 0/1=Ổn định mặc định, 2=Tối đa + Reset Offset, >=3=lỗi) */
                const uint8_t ns = g_robot.ui_count;
                const uint8_t nt = g_robot.ui_r_count;
                if ((ns > 3U) || (nt > 2U)) {
                    snprintf(hsm_msg, sizeof(hsm_msg),
                             "MODE 2 chon toc do/phuong an: trai %u, phai %u -> KHONG HOP LE (trai 0..3, phai 0/1=On dinh, 2=Toi da)\r\n",
                             (unsigned)ns, (unsigned)nt);
                    Main_Print(hsm_msg);
                    Robot_RequestError(ERR_UI_INVALID);
                    main_step_sent = true;
                } else {
                    const float spd = (ns == 0U) ? MODE2_SPEED_DEFAULT_MMS
                                                 : ((ns == 1U) ? MODE2_SPEED_1_MMS
                                                               : ((ns == 2U) ? MODE2_SPEED_2_MMS : MODE2_SPEED_3_MMS));
                    const uint8_t tier = (nt == 2U) ? MAZE_M2_TIER_MAX : MAZE_M2_TIER_STABLE;
                    g_robot.mode2_speed_mms = spd;
                    g_robot.mode2_tier      = tier;
                    snprintf(hsm_msg, sizeof(hsm_msg),
                             "MODE 2: %.1f m/s (trai %u) | %s (phai %u%s) -> chuan bi chay\r\n",
                             (double)(spd * 0.001f), (unsigned)ns, MM_Mode2TierName(tier), (unsigned)nt,
                             (nt == 0U) ? " mac dinh" : "");
                    Main_Print(hsm_msg);
                }
            }
        }
        if (!main_step_sent && (MM_Buzzer_Busy() == 0U)) {
            main_step_sent = true;
            if ((g_robot.ui_stage == 0U) && (g_robot.run_mode == (uint8_t)MODE_2)) {
                Robot_SetCmd(CMD_MAIN_STEP_DONE);  /* Sang ST_UI_M2_WAIT_SPEED chờ chọn tốc độ */
            } else {
                Robot_SetCmd(CMD_UI_VALID);        /* Sang ST_PREP_WAIT_SAFE chuẩn bị xuất phát */
            }
        }
        break;
    case ST_PREP_WAIT_SAFE:
        if (entered) {
            wait_report_t = now;
        } else if ((now - wait_report_t) >= START_WAIT_REPORT_MS) {
            wait_report_t = now;
            snprintf(hsm_msg, sizeof(hsm_msg), "CHO CHAY: %s\r\n", Prep_WaitReason(flt));
            Main_Print(hsm_msg);
        } else {
            /* Đang chờ */
        }
        break;
    case ST_PREP_ZERO_GYRO:
        break;

    case ST_RUN_DECIDE:
        if (entered) {
            if (prev == ST_PREP_ZERO_GYRO) {       /* Lượt mới: nạp map / xóa map theo mode, rồi quyết định */
                run_active = true;
                g_robot.recover_count = 0U;
                if (g_robot.run_mode == (uint8_t)MODE_3) {   /* Mốc LED giữa ô đo lúc đứng yên (trước khi lưu map mới) */
                    const float n = (ledcal_n > 0U) ? (float)ledcal_n : 1.0f;
                    MM_LedCal_FromStart(ledcal_sum_l / n, ledcal_sum_r / n, (uint16_t)((float)ledcal_raw_l / n),
                                        (uint16_t)((float)ledcal_raw_r / n), ledcal_n);
                }
                if (MM_Mode_Start(g_robot.run_mode, g_robot.mode2_algo, g_robot.mode2_speed_mms, g_robot.mode2_tier) == 0U) {
                    Robot_RequestError(ERR_NO_PATH);
                    break;
                }
                Main_OdoFromMaze();
            } else if (prev == ST_PAUSE_RESUMING) {
                Maze_OnResume();
                Main_OdoFromMaze();
            } else if (g_robot.last_motion_result == MRES_RECOVER) {
                /* MODE 1 / 3 lỗi chuyển động: xe đang phanh, chờ đứng yên rồi bộ giải chốt ô / xóa MAZE_RECOVER_CELLS ô / dò tiếp */
                snprintf(hsm_msg, sizeof(hsm_msg), "MODE %u LOI: %s -> khong dung, xoa 5 o ghi gan nhat, do tiep (lan %u/%u)\r\n",
                         (unsigned)g_robot.run_mode, Err_Name(recover_err), (unsigned)g_robot.recover_count,
                         (unsigned)MAZE_RECOVER_MAX);
                Main_Print(hsm_msg);
                recover_wait = true;
                recover_t0 = now;
                recover_still_t0 = now;
                break;
            } else {
                /* Lệnh trước vừa xong */
            }
            recover_wait = false;
            g_robot.mission_phase = (uint8_t)Maze_GetPhase();
            Maze_OnEnterDecide(g_robot.last_motion_result);
        } else if (recover_wait) {
            if (!Robot_IsStill()) {
                recover_still_t0 = now;
            }
            if (((now - recover_still_t0) >= 300U) || ((now - recover_t0) >= 2000U)) {
                recover_wait = false;
                g_robot.mission_phase = (uint8_t)Maze_GetPhase();
                Maze_OnEnterDecide(MRES_RECOVER);
            }
        } else {
            /* Chờ bộ phân xử nhận lệnh */
        }
        break;
    case ST_RUN_CHECKPOINT:
        if (entered) {
            Main_OdoPrint("CHECKPT");              /* Xe đứng yên (lần dừng đầu sau khi qua đích), trước khi ghi Flash */
            MM_Save_Map(FLASH_SAVE_GOAL);          /* Dò map chạm đích: lưu rồi đi tiếp */
            Main_StepDone();
        }
        break;
    case ST_RUN_GOAL_BEEP:
        if (entered) {
            Main_OdoPrint("DICH");                 /* Trước khi kêu: còi chạy theo vòng chính, in giữa chừng sẽ kéo dài tiếng */
            MM_Beep_Goal();
        } else if (MM_Buzzer_Busy() == 0U) {
            if (!main_step_sent) {
                Maze_StartReturn();                /* Quay 180 độ, đường ngắn nhất về (0,0) */
            }
            Main_StepDone();
        } else {
            /* Còi đang kêu */
        }
        break;
    case ST_RUN_FINISH:
        if (entered) {
            if (g_robot.run_mode != (uint8_t)MODE_2) {
                MM_Save_Map(FLASH_SAVE_EXPLORED);  /* Dò xong (MODE 1 / 3). MODE 2 về nhà: map không đổi, không ghi */
            }
            Main_Print("Xong luot: da ve o xuat phat\r\n");
            Main_OdoPrint("VE NHA");
            if (FEAT_IS_ON(FEAT_UART_TELEMETRY) && FEAT_IS_ON(FEAT_MAZE_LOG)) {   /* Tự gửi: chỉ khi bật log ('L') */
                Maze_SendMap();
            }
            run_active = false;
            Robot_SetCmd(CMD_REQ_IDLE);
        }
        break;

    case ST_STRAIGHT_CRUISE:
    case ST_STRAIGHT_BRAKE:
    case ST_CURVE_ENTRY:
    case ST_CURVE_ARC:
    case ST_CURVE_EXIT:
        Maze_SenseWalls_OnStraight();              /* Đọc tường ở điểm đọc, kéo dài / rút ngắn, nối cua */
        break;

    case ST_PAUSE_SAVE:
        if (entered) {
            const uint32_t why = g_robot.pause_faults;
            uint8_t x;
            uint8_t y;
            uint8_t h;
            Maze_OnPauseRecordPose(prev);          /* Chốt ô theo quãng đã đi của lệnh bị ngắt */
            Maze_GetPose(&x, &y, &h);
            snprintf(hsm_msg, sizeof(hsm_msg), "TAM DUNG (%s%s%s): dat lai o (%u,%u) mui huong %s, dung im %us se chay tiep\r\n",
                     ((why & FAULT_CRASHED) != 0U) ? "VA CHAM " : "", ((why & FAULT_LIFTED) != 0U) ? "nhac xe " : "",
                     ((why & FAULT_ENC_SLIP) != 0U) ? "banh mat tai" : "", (unsigned)x, (unsigned)y, MM_DirName(h),
                     (unsigned)(PAUSE_STILL_MS / 1000U));
            Main_Print(hsm_msg);
            Main_OdoPrint("TAM DUNG");             /* Tư thế lúc bị ngắt (so với ô bộ giải vừa chốt) */
            if ((why & FAULT_CRASHED) != 0U) {     /* Số liệu va chạm để hiệu chỉnh ngưỡng */
                CollisionEvent ev;
                if (Collision_GetEvent(&ev) != 0U) {
                    snprintf(hsm_msg, sizeof(hsm_msg), "VA CHAM #%lu: D %.2fg J %.2fg DV %.2fm/s\r\n", (unsigned long)ev.count,
                             (double)ev.d_max_g, (double)ev.j_max_g, (double)ev.dv_ms);
                    Main_Print(hsm_msg);
                }
                Collision_Clear();
            }
            if (g_robot.run_mode != (uint8_t)MODE_2) {
                MM_Save_Map(FLASH_SAVE_LIFTED);    /* Tắt nguồn lúc đang bị nhấc: MODE 1 / 3 lưu tiếp; MODE 2 không sửa Flash */
            }
            Main_StepDone();
        }
        break;
    case ST_PAUSE_WAIT_FLAT:
    case ST_PAUSE_HOLD_3S:
        break;
    case ST_PAUSE_RESUMING:
        if (entered) {
            Main_Print("CHAY TIEP\r\n");
            Main_StepDone();
        }
        break;

    case ST_ERR_LOG_SAVE:
        if (entered) {
            snprintf(hsm_msg, sizeof(hsm_msg), "LOI: %s\r\n", Err_Name(g_robot.err_code));
            Main_Print(hsm_msg);
            if (g_robot.err_code != ERR_UI_INVALID) {
                Trace_Dump();                      /* Các cờ / trạng thái gần nhất trước lỗi (robot_hsm.h HSM_TRACE_*) */
            }
            if (run_active) {
                Main_OdoPrint("LOI");
                if (g_robot.run_mode != (uint8_t)MODE_2) {
                    MM_Save_Map(FLASH_SAVE_ERROR); /* MODE 2 bản đồ cố định: không ghi đè Flash khi lỗi */
                }
                if (FEAT_IS_ON(FEAT_UART_TELEMETRY) && FEAT_IS_ON(FEAT_MAZE_LOG)) {
                    Maze_SendMap();                /* Xe đứng yên: gửi bản đồ để xem chỗ hỏng (bật log: 'L') */
                }
            }
            run_active = false;
            Main_StepDone();
        }
        break;
    case ST_ERR_ALARM_BEEP:
        if (entered) {
            MM_Beep_Error();
        } else if (MM_Buzzer_Busy() == 0U) {
            g_robot.err_code = ERR_NONE;           /* Dữ liệu: ngắt không ghi nữa cho tới lỗi sau */
            Main_StepDone();
        } else {
            /* Còi đang kêu */
        }
        break;
    default:
        break;
    }
}

void Robot_FSM_Init(void)
{
    /* Trạng thái đầu đã khởi tạo tĩnh (ST_BOOT_HW_CHECK). Đây chỉ đưa còi về im */
    HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, BUZZER_OFF);
}

void Robot_MainExecute(void)
{
    RobotState_t st;
    RobotState_t prev;
    bool         leaf;
    bool         super;
    uint32_t     flt;
    MM_Buzzer_Update();
    /* Chụp nguyên tử (state, leaf_entered, super_entered) rồi xóa cờ entered */
    __disable_irq();
    st    = g_robot.state;
    prev  = g_robot.prev_state;
    leaf  = g_robot.leaf_entered;
    super = g_robot.super_entered;
    flt   = g_robot.fault_flags;
    g_robot.leaf_entered  = false;
    g_robot.super_entered = false;
    __enable_irq();
    if (super) {                                   /* Đổi SuperState (vào PAUSED / ERROR luôn là đổi SuperState) */
        Main_Trace(st, prev, flt);
    }
    Main_State(st, prev, leaf, flt);
}
#endif /* APP_MAZE */
