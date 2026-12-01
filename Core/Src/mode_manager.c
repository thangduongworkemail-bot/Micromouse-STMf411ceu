#include "app_config.h"
#if APP_MAZE   /* Giải mê cung / HSM / lưu map: tắt ở bản chỉ để test (app_config.h) */
/**
  ******************************************************************************
  * @file    mode_manager.c
  * @brief   DỊCH VỤ cho HSM (robot_hsm.c) - xem mode_manager.h. 30/11/2026: máy trạng thái cũ (RobotState, Enter_*,
  *          ModeManager_Update) đã gộp vào robot_hsm.c; ở đây chỉ còn việc THỰC THI, không đổi trạng thái:
  *   1. Còi PB8: phát mẫu kêu / nghỉ không chặn (luồng chính, HAL_GetTick)
  *   2. Chọn mode: kiểm tra an toàn, bắt đầu lượt, lưu Flash sector 7, in UART (luồng chính, xe đứng yên)
  *   3. Kiểm tra thuần trong ngắt TIM9: chống dội mắt IR trái, bánh quay nhanh hơn lệnh (FAULT_ENC_SLIP), đứng yên
  ******************************************************************************
  */
#include "mode_manager.h"
#include "robot_hsm.h"      /* g_robot, FEAT_*, EVT_*, HSM_TICKS */
#include "pid.h"            /* tốc độ / tốc độ đặt bánh, quãng đường encoder, motor_hw_ok */
#include "adc.h"            /* adc_value[], IR_*_Filt */
#include "mpu6500.h"        /* imu_ready, robot_lifted, lift_acc_dev, yaw_rate_dps */
#include "solving_maze.h"   /* Maze_* */
#include "flash_storage.h"  /* Flash_LoadMap / Flash_SaveMap (sector 7) */
#include <math.h>           /* fabsf, fmaxf */
#include <stdio.h>          /* snprintf */

#define COUNT_OF(a)         (sizeof(a) / sizeof((a)[0]))

static char         mm_msg[128];                   /* Bộ đệm in UART của module này */
static FlashMapData mm_rec;                        /* Bản ghi Flash (static: 280 byte, không để trên stack) */

void MM_Print(const char *s)
{
    if (FEAT_IS_ON(FEAT_UART_TELEMETRY)) {
        UART_Print(s);
    }
}
const char *MM_DirName(uint8_t h)
{
    static const char *const names[4] = { "Bac", "Dong", "Nam", "Tay" };
    return (h < 4U) ? names[h] : "?";
}
const char *MM_ModeName(uint8_t m)
{
    static const char *const names[4] = { "?", "do tiep map cu", "chay nhanh + quay ve", "do map moi" };
    return (m < 4U) ? names[m] : "?";
}

/* =====================================================================================================
 * 1. CÒI: mẫu = mảng thời lượng (ms) xen kẽ KÊU, NGHỈ, KÊU... Mỗi MM_Buzzer_Update: hết bước hiện tại -> mốc bước sau
 *    = bz_t0 + bước (cộng đúng thời lượng: vòng lặp chậm vài ms nhịp còi cũng không trôi), đảo còi.
 *    FEAT_BUZZER tắt: không kêu, MM_Buzzer_Busy() = 0 (trạng thái chờ còi xong ngay)
 * =================================================================================================== */
static const uint16_t bz_press[]   = { UI_BEEP_MS };
static const uint16_t bz_confirm[] = { CONFIRM_LONG_BEEP_MS };
static const uint16_t bz_goal[]    = { GOAL_BEEP_MS, GOAL_BEEP_GAP_MS, GOAL_BEEP_MS };
static const uint16_t bz_error[]   = { ERROR_BEEP_MS, ERROR_BEEP_GAP_MS, ERROR_BEEP_MS, ERROR_BEEP_GAP_MS, ERROR_BEEP_MS };
static const uint16_t *bz_pat  = NULL;             /* Mẫu đang phát, NULL = còi im */
static uint8_t  bz_len  = 0U;
static uint8_t  bz_step = 0U;                      /* Bước đang phát: chẵn = kêu, lẻ = nghỉ */
static uint32_t bz_t0   = 0U;                      /* Mốc HAL_GetTick() lúc bắt đầu bước hiện tại / lúc còi vừa tắt */
static uint16_t bz_lead = 0U;                      /* Khoảng lặng (ms) trước tiếng đầu của mẫu */

static void Buzzer_Out(uint8_t on)
{
    HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, (on && FEAT_IS_ON(FEAT_BUZZER)) ? BUZZER_ON : BUZZER_OFF);
}
static void Buzzer_PlayAfter(const uint16_t *pat, uint8_t len, uint16_t lead_ms)
{
    const uint32_t now = HAL_GetTick();
    bz_len  = len;
    bz_step = 0U;
    bz_t0   = now;
    bz_lead = lead_ms;
    if (!FEAT_IS_ON(FEAT_BUZZER) || (len == 0U) || (pat[0] == 0U)) {
        bz_pat = NULL;
        Buzzer_Out(0U);
    } else {
        bz_pat = pat;
        Buzzer_Out((uint8_t)(lead_ms == 0U));
    }
}
#define BUZZ(pat)   Buzzer_PlayAfter((pat), (uint8_t)COUNT_OF(pat), 0U)
void MM_Buzzer_Update(void)
{
    const uint32_t now = HAL_GetTick();
    if (!FEAT_IS_ON(FEAT_BUZZER) && (bz_pat != NULL)) {   /* Vừa tắt còi lúc đang kêu */
        bz_pat = NULL;
        Buzzer_Out(0U);
    }
    if ((bz_pat != NULL) && (bz_lead != 0U) && ((now - bz_t0) >= bz_lead)) {
        bz_t0  += bz_lead;
        bz_lead = 0U;
        Buzzer_Out(1U);
    }
    while ((bz_pat != NULL) && (bz_lead == 0U) && ((now - bz_t0) >= bz_pat[bz_step])) {
        bz_t0 += bz_pat[bz_step];
        bz_step++;
        if (bz_step >= bz_len) {
            bz_pat = NULL;
            Buzzer_Out(0U);
        } else {
            Buzzer_Out((uint8_t)((bz_step & 1U) == 0U));
        }
    }
}
uint8_t MM_Buzzer_Busy(void)
{
    return (uint8_t)(bz_pat != NULL);
}
void MM_Beep_Press(void)
{
    const uint32_t quiet = HAL_GetTick() - bz_t0;  /* Còi đã im bao lâu (bz_t0 = lúc tiếng trước tắt) */
    Buzzer_PlayAfter(bz_press, (uint8_t)COUNT_OF(bz_press), (quiet < UI_BEEP_GAP_MS) ? (uint16_t)(UI_BEEP_GAP_MS - quiet) : 0U);
}
void MM_Beep_Confirm(void) { BUZZ(bz_confirm); }
void MM_Beep_Goal(void)    { BUZZ(bz_goal); }
void MM_Beep_Error(void)   { BUZZ(bz_error); }

/* =====================================================================================================
 * 2. CHỌN MODE / BẮT ĐẦU LƯỢT / LƯU FLASH (luồng chính, xe đứng yên đã phanh)
 * =================================================================================================== */
const char *MM_Mode_Validate(uint8_t count)
{
    const char *err = "che qua 3 lan (1 = MODE 1, 2 = MODE 2, 3 = MODE 3)";
    if ((count < (uint8_t)MODE_1) || (count > (uint8_t)MODE_3)) {
        /* 0 hoặc >= 4: không hợp lệ (che lố tay không xóa mất map) */
    } else if (imu_ready == 0U) {
        err = "IMU loi: MPU6500 khong tra loi (I2C)";
    } else if (motor_hw_ok == 0U) {
        err = "dong co bi khoa (CubeMX chua doi chan PB0/PA3)";
    } else if (count == (uint8_t)MODE_3) {
        err = NULL;                                /* Luôn hợp lệ: MM_Mode_Start xóa trắng bản đồ */
    } else if (Flash_LoadMap(&mm_rec) != FLASH_OK) {
        err = "Flash trong, chua co map (che 3 lan = do moi)";
    } else if ((count == (uint8_t)MODE_2) && ((mm_rec.flags & FLASH_MAP_HAS_PATH) == 0U)) {
        err = "map do, chua co duong toi dich (che 1 lan = do tiep)";
    } else if (!Maze_ImportMap(mm_rec.maze_map)) {
        err = "map trong Flash hong (che 3 lan = do moi)";
    } else if ((count == (uint8_t)MODE_2) && !Maze_HasPath()) {
        err = "map do, chua co duong toi dich (che 1 lan = do tiep)";
    } else {
        err = NULL;
    }
    return err;
}
void MM_Save_Map(uint8_t reason)
{
    static const char *const why[] = { "map moi", "cham dich", "do xong", "bi nhac", "loi" };
    const MazeStats *st = Maze_GetStats();
    uint8_t x;
    uint8_t y;
    uint8_t h;
    FlashResult r;
    if (!FEAT_IS_ON(FEAT_FLASH_AUTOSAVE)) {
        return;
    }
    /* Xe đứng yên, đã phanh (trạng thái tĩnh của HSM): lúc ghi / xóa Flash CPU dừng đọc lệnh -> ngắt bị hoãn */
    Maze_ExportMap(mm_rec.maze_map);
    Maze_GetPose(&x, &y, &h);
    mm_rec.last_x       = x;
    mm_rec.last_y       = y;
    mm_rec.last_heading = h;
    mm_rec.phase        = (uint8_t)Maze_GetPhase();
    mm_rec.rounds       = st->rounds;
    mm_rec.reason       = reason;
    mm_rec.flags        = (uint8_t)((Maze_HasPath() ? FLASH_MAP_HAS_PATH : 0U) | (Maze_IsExplored() ? FLASH_MAP_EXPLORED : 0U));
    mm_rec.reserved     = 0U;
    r = Flash_SaveMap(&mm_rec);
    snprintf(mm_msg, sizeof(mm_msg), "LUU FLASH (%s) lan #%lu: o (%u,%u) huong %s, %s%s -> %s\r\n",
             (reason < 5U) ? why[reason] : "?", (unsigned long)mm_rec.sequence, (unsigned)x, (unsigned)y, MM_DirName(h),
             ((mm_rec.flags & FLASH_MAP_HAS_PATH) != 0U) ? "co duong toi dich" : "chua co duong",
             ((mm_rec.flags & FLASH_MAP_EXPLORED) != 0U) ? " (do xong)" : "", Flash_ResultName(r));
    MM_Print(mm_msg);
}
uint8_t MM_Mode_Start(uint8_t mode)
{
    uint8_t ok = 1U;
    if (mode == (uint8_t)MODE_1) {                 /* MM_Mode_Validate đã chép bản đồ Flash vào RAM */
        uint8_t x = 0U;
        uint8_t y = 0U;
        uint8_t h = 0U;
#if (MODE1_START_AT_SAVED_POS != 0)
        x = mm_rec.last_x;
        y = mm_rec.last_y;
        h = mm_rec.last_heading;
#endif
        snprintf(mm_msg, sizeof(mm_msg), "MODE 1: do tiep map cu (lan luu #%lu) tu o (%u,%u) huong %s%s\r\n",
                 (unsigned long)mm_rec.sequence, (unsigned)x, (unsigned)y, MM_DirName(h),
                 Maze_IsExplored() ? ", map da du: di kiem tra lai" : "");
        MM_Print(mm_msg);
        Maze_StartContinue(x, y, h);
    } else if (mode == (uint8_t)MODE_2) {
        ok = (uint8_t)Maze_StartSpeedRun();
        MM_Print(ok ? "MODE 2: chay nhanh toi dich\r\n" : "MODE 2: map khong co duong toi dich\r\n");
    } else {
        Maze_Init();                               /* MODE 3: xóa trắng, ghi 1 bản đồ trống đè bản cũ trong Flash */
        MM_Print("MODE 3: do map moi tu dau\r\n");
        MM_Save_Map(FLASH_SAVE_NEW);
    }
    return ok;
}
void MM_PrintBootInfo(void)
{
    if (motor_hw_ok == 0U) {
        MM_Print("LOI DONG CO: PB0/PA3 chua la chan PWM (CubeMX) -> xe khong chay duoc\r\n");
    }
    if (imu_ready == 0U) {
        MM_Print("LOI IMU: MPU6500 khong tra loi qua I2C (kiem tra day SDA/SCL, nguon) -> xe khong chay duoc\r\n");
    } else if (robot_lifted != 0U) {
        MM_Print("IMU: chua hieu chinh duoc gyro (xe bi xe dich luc bat nguon) -> dat xe nam yen tren san, "
                 "den PB15 sang la xong\r\n");
    } else {
        /* IMU hiệu chỉnh xong, xe nằm trên sàn */
    }
    if (Flash_LoadMap(&mm_rec) == FLASH_OK) {
        snprintf(mm_msg, sizeof(mm_msg), "Flash: co map (lan luu #%lu, %s%s)\r\n", (unsigned long)mm_rec.sequence,
                 ((mm_rec.flags & FLASH_MAP_HAS_PATH) != 0U) ? "co duong toi dich" : "chua co duong",
                 ((mm_rec.flags & FLASH_MAP_EXPLORED) != 0U) ? ", do xong" : "");
        MM_Print(mm_msg);
    } else {
        MM_Print("Flash: trong (chua co map)\r\n");
    }
}

/* =====================================================================================================
 * 3. KIỂM TRA THUẦN TRONG NGẮT TIM9 (đếm tick 2 ms, không HAL_GetTick, không gọi chuyển động / IMU)
 * =================================================================================================== */
/* NÚT ẢO = MẮT IR TRÁI (adc_value[1] thô). 1 lần nhấn: > UI_IR_PRESS_RAW liên tục UI_DEBOUNCE_MS, trước đó đã bỏ tay
 * (< UI_IR_RELEASE_RAW). Bật nguồn mà tay đang che: chưa nhận (ui_armed = 0) */
static uint8_t  ui_armed   = 0U;
static uint8_t  ui_above   = 0U;
static uint8_t  ui_down    = 0U;
static uint32_t ui_t_above = 0U;
void MM_UI_Debounce_ISR(uint32_t tick, uint32_t *evt)
{
    const uint16_t raw = adc_value[1];
    if (raw < UI_IR_RELEASE_RAW) {
        if (ui_down != 0U) {
            *evt |= EVT_UI_IR_RELEASED;
            ui_down = 0U;
        }
        ui_armed = 1U;
        ui_above = 0U;
    } else if ((raw > UI_IR_PRESS_RAW) && (ui_armed != 0U)) {
        if (ui_above == 0U) {
            ui_above   = 1U;
            ui_t_above = tick;
        } else if ((tick - ui_t_above) >= HSM_TICKS(UI_DEBOUNCE_MS)) {
            ui_armed = 0U;
            ui_above = 0U;
            ui_down  = 1U;
            *evt |= EVT_UI_IR_PRESSED;
        } else {
            /* Đang chờ đủ thời gian chống nhiễu */
        }
    } else {
        ui_above = 0U;
    }
}
uint8_t MM_HandOnLeftEye(void)
{
    return (uint8_t)(adc_value[1] >= UI_IR_RELEASE_RAW);
}
/* Bánh quay NHANH HƠN tốc độ đặt (theo chiều đang chạy) quá PICKUP_ENC_OVERSPEED_MMS = mất tải (nhấc lên, bánh quay tự
 * do). Va tường / kẹt bánh làm bánh CHẬM lại nên không nhầm. Trước đây (Check_Robot_Picked_Up) gọi MPU6500_ForceLifted;
 * giờ chỉ trả kết quả, robot_hsm.c bật FAULT_ENC_SLIP */
static uint16_t pk_enc_n = 0U;
static uint8_t Wheel_Overspeed(float meas, float ref)
{
    uint8_t over = 0U;
    if (ref > PICKUP_ENC_MIN_REF_MMS) {
        over = (uint8_t)((meas - ref) > PICKUP_ENC_OVERSPEED_MMS);
    } else if (ref < -PICKUP_ENC_MIN_REF_MMS) {
        over = (uint8_t)((ref - meas) > PICKUP_ENC_OVERSPEED_MMS);
    } else {
        /* Bánh đứng / chạy chậm: không xét */
    }
    return over;
}
uint8_t MM_EncSlip_ISR(uint8_t active)
{
#if PICKUP_ENC_ENABLE
    if ((active != 0U) && (Wheel_Overspeed(speed_left_mms, ref_speed_left) || Wheel_Overspeed(speed_right_mms, ref_speed_right))) {
        if (pk_enc_n < 0xFFFFU) {
            pk_enc_n++;
        }
    } else {
        pk_enc_n = 0U;
    }
    return (uint8_t)(pk_enc_n >= HSM_TICKS(PICKUP_ENC_MS));
#else
    (void)active;
    pk_enc_n = 0U;
    return 0U;
#endif
}
/* ĐỨNG YÊN (ST_PAUSE_HOLD_3S): mốc IR + encoder; có biến động quá ngưỡng -> người gọi chụp lại mốc, đếm lại */
static float still_ir[ADC_IR_CHANNELS];
static float still_dl = 0.0f;
static float still_dr = 0.0f;
static void IR_ReadAll(float ir[ADC_IR_CHANNELS])
{
    ir[0] = IR_FL_Filt();
    ir[1] = IR_L_Filt();
    ir[2] = IR_R_Filt();
    ir[3] = IR_FR_Filt();
}
void MM_Still_Restart_ISR(void)
{
    IR_ReadAll(still_ir);
    still_dl = dist_left_mm;
    still_dr = dist_right_mm;
}
uint8_t MM_Still_Holding_ISR(void)
{
    float   ir[ADC_IR_CHANNELS];
    uint8_t ok = (uint8_t)((fabsf(dist_left_mm - still_dl) <= PAUSE_ENC_TOL_MM) &&
                           (fabsf(dist_right_mm - still_dr) <= PAUSE_ENC_TOL_MM) &&
                           (lift_acc_dev <= LIFT_PLACE_ACC_DEV_G) && (fabsf(yaw_rate_dps) <= PAUSE_GYRO_DPS));
    IR_ReadAll(ir);
    for (uint8_t k = 0U; k < ADC_IR_CHANNELS; k++) {
        if (fabsf(ir[k] - still_ir[k]) > fmaxf(PAUSE_IR_TOL, PAUSE_IR_TOL_FRAC * still_ir[k])) {
            ok = 0U;
        }
    }
    return ok;
}
#endif /* APP_MAZE */
