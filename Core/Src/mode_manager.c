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

static char         mm_msg[176];                   /* Bộ đệm in UART của module này */
static FlashMapData mm_rec;                        /* Bản ghi Flash (static: 296 byte, không để trên stack) */
/* Mốc LED giữa ô đang dùng (pid.h LEDCAL_*): MODE 3 đo, mọi lần MM_Save_Map ghi kèm, MODE 1 / 2 / bật nguồn nạp lại */
static struct {
    uint8_t  valid;
    int16_t  l_x10, r_x10;                         /* mm x 10 */
    uint16_t raw_l, raw_r;
} mm_ledcal;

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
const char *MM_Mode2AlgoName(uint8_t algo)
{
    static const char *const names[4] = { "?", "Edge-Graph Dijkstra", "Path_CompileDiagonal", "Flood_Fill 3D (4 huong)" };
    return (algo < 4U) ? names[algo] : "?";
}
const char *MM_Mode2TierName(uint8_t tier)
{
    return (tier == MAZE_M2_TIER_MAX) ? "Toi da + Reset Offset (P2)" : "On dinh (P1)";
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
const char *MM_Mode_Validate(uint8_t count, uint8_t r_count)
{
    const char *err = "che IR trai qua 3 lan (1 = MODE 1, 2 = MODE 2, 3 = MODE 3)";
    if ((count < (uint8_t)MODE_1) || (count > (uint8_t)MODE_3)) {
        /* 0 hoặc >= 4: không hợp lệ (che lố tay không xóa mất map) */
    } else if (imu_ready == 0U) {
        err = "IMU loi: MPU6500 khong tra loi (I2C)";
    } else if (motor_hw_ok == 0U) {
        err = "dong co bi khoa (CubeMX chua doi chan PB0/PA3)";
    } else if ((count == (uint8_t)MODE_1) && (r_count != 0U)) {
        err = "MODE 1 khong dung mat IR phai (chi che IR trai 1 lan)";
    } else if ((count == (uint8_t)MODE_2) && (r_count > 3U)) {
        err = "MODE 2 che IR phai qua 3 lan (0/1 = tang 1, 2 = tang 2, 3 = tang 3)";
    } else if (count == (uint8_t)MODE_3) {
        if (r_count == 0U) {
            err = "MODE 3 chua xac nhan (can che IR phai 1 lan de xac nhan)";
        } else if (r_count > 1U) {
            err = "MODE 3 che IR phai qua 1 lan (chi che 1 lan de xac nhan)";
        } else {
            err = NULL;                            /* Đã xác nhận đúng 1 lần mắt phải -> cho chạy MODE 3 */
        }
    } else if (Flash_LoadMap(&mm_rec) != FLASH_OK) {
        err = "Flash trong, chua co map (che 3 lan trai + 1 lan phai = do moi)";
    } else if ((count == (uint8_t)MODE_2) && ((mm_rec.flags & FLASH_MAP_HAS_PATH) == 0U)) {
        err = "map do, chua co duong toi dich (che 1 lan = do tiep)";
    } else if (!Maze_ImportMap(mm_rec.maze_map)) {
        err = "map trong Flash hong (che 3 lan trai + 1 lan phai = do moi)";
    } else if ((count == (uint8_t)MODE_2) && !Maze_HasPath()) {
        err = "map do, chua co duong toi dich (che 1 lan = do tiep)";
    } else {
        err = NULL;
        MM_LedCal_FromRecord();                    /* MODE 1 / 2: mốc LED giữa ô của lần MODE 3 trước (không đo lại) */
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
    mm_rec.flags        = (uint8_t)((Maze_HasPath() ? FLASH_MAP_HAS_PATH : 0U) | (Maze_IsExplored() ? FLASH_MAP_EXPLORED : 0U) |
                                    ((mm_ledcal.valid != 0U) ? FLASH_MAP_LEDCAL : 0U));
    mm_rec.reserved     = 0U;
    mm_rec.led_ctr_l_x10 = (mm_ledcal.valid != 0U) ? mm_ledcal.l_x10 : 0;   /* Mốc LED: giữ nguyên qua mọi lần lưu */
    mm_rec.led_ctr_r_x10 = (mm_ledcal.valid != 0U) ? mm_ledcal.r_x10 : 0;
    mm_rec.led_raw_l     = (mm_ledcal.valid != 0U) ? mm_ledcal.raw_l : 0U;
    mm_rec.led_raw_r     = (mm_ledcal.valid != 0U) ? mm_ledcal.raw_r : 0U;
    /* v4: 12/12/2026 bỏ quay đo đầu MODE 3 (người dùng: "bỏ lấy ngưỡng trung bình ở mode 3, chỉ giữ lấy mốc trái và
     * phải") -> 4 trường này luôn ghi 0 (không cờ), giữ bố cục v4 để bản ghi đã lưu vẫn đọc được */
    mm_rec.led_open_l    = 0U;
    mm_rec.led_open_r    = 0U;
    mm_rec.front_ctr_fl  = 0U;
    mm_rec.front_ctr_fr  = 0U;
    r = Flash_SaveMap(&mm_rec);
    snprintf(mm_msg, sizeof(mm_msg), "LUU FLASH (%s) lan #%lu: o (%u,%u) huong %s, %s%s -> %s\r\n",
             (reason < 5U) ? why[reason] : "?", (unsigned long)mm_rec.sequence, (unsigned)x, (unsigned)y, MM_DirName(h),
             ((mm_rec.flags & FLASH_MAP_HAS_PATH) != 0U) ? "co duong toi dich" : "chua co duong",
             ((mm_rec.flags & FLASH_MAP_EXPLORED) != 0U) ? " (do xong)" : "", Flash_ResultName(r));
    MM_Print(mm_msg);
}
/* ----- MỐC LED GIỮA Ô (pid.h LEDCAL_*) ----- */
static void LedCal_Apply(void)
{
    if (mm_ledcal.valid != 0U) {
        Wall_CenterRef_Set(0.1f * (float)mm_ledcal.l_x10, 0.1f * (float)mm_ledcal.r_x10);
    } else {
        Wall_CenterRef_Default();
    }
}
static void LedCal_PrintActive(const char *src)
{
    if (mm_ledcal.valid != 0U) {
        snprintf(mm_msg, sizeof(mm_msg), "LED CAL (%s): moc giua o trai %.1f mm (IR %u), phai %.1f mm (IR %u)\r\n", src,
                 (double)(0.1f * (float)mm_ledcal.l_x10), (unsigned)mm_ledcal.raw_l,
                 (double)(0.1f * (float)mm_ledcal.r_x10), (unsigned)mm_ledcal.raw_r);
    } else {
        snprintf(mm_msg, sizeof(mm_msg), "LED CAL (%s): chua co moc -> dung mac dinh %.0f mm (che 3 lan = MODE 3 de do)\r\n",
                 src, (double)SIDE_WALL_EDGE_MM);
    }
    MM_Print(mm_msg);
}
/* MODE 3, xe vừa đứng yên 0.5 s giữa ô xuất phát: trung bình mép thân - vách 2 bên (mm) + IR thô, n mẫu 2 ms */
void MM_LedCal_FromStart(float l_mm, float r_mm, uint16_t raw_l, uint16_t raw_r, uint16_t n)
{
    const bool ok = (n >= LEDCAL_MIN_SAMPLES) &&
                    (l_mm >= LEDCAL_MIN_MM) && (l_mm <= LEDCAL_MAX_MM) &&
                    (r_mm >= LEDCAL_MIN_MM) && (r_mm <= LEDCAL_MAX_MM) &&
                    (fabsf(l_mm + r_mm - 2.0f * SIDE_WALL_EDGE_MM) <= LEDCAL_SUM_TOL_MM);
    if (ok) {
        mm_ledcal.valid = 1U;
        mm_ledcal.l_x10 = (int16_t)(l_mm * 10.0f + 0.5f);
        mm_ledcal.r_x10 = (int16_t)(r_mm * 10.0f + 0.5f);
        mm_ledcal.raw_l = raw_l;
        mm_ledcal.raw_r = raw_r;
        LedCal_Apply();
        LedCal_PrintActive("MODE 3 do moi, luu Flash cung ban do");
    } else {
        snprintf(mm_msg, sizeof(mm_msg), "LED CAL MODE 3 KHONG HOP LE: trai %.1f phai %.1f mm (%u mau). Can vach 2 ben, "
                 "xe giua o -> giu moc cu\r\n", (double)l_mm, (double)r_mm, (unsigned)n);
        MM_Print(mm_msg);
        LedCal_Apply();
        LedCal_PrintActive("dang dung");
    }
}
/* Từ mm_rec vừa đọc Flash: bản ghi v2 có FLASH_MAP_LEDCAL thì dùng, không thì mặc định */
void MM_LedCal_FromRecord(void)
{
    mm_ledcal.valid = (uint8_t)((mm_rec.version >= 2U) && ((mm_rec.flags & FLASH_MAP_LEDCAL) != 0U));
    mm_ledcal.l_x10 = mm_rec.led_ctr_l_x10;
    mm_ledcal.r_x10 = mm_rec.led_ctr_r_x10;
    mm_ledcal.raw_l = mm_rec.led_raw_l;
    mm_ledcal.raw_r = mm_rec.led_raw_r;
    LedCal_Apply();
    LedCal_PrintActive("tu Flash");
}

uint8_t MM_Mode_Start(uint8_t mode, uint8_t mode2_algo, float mode2_speed_mms, uint8_t mode2_tier)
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
        const uint8_t req = ((mode2_algo >= MAZE_M2_ALGO_DIJKSTRA) && (mode2_algo <= MAZE_M2_ALGO_FLOOD3D))
                                ? mode2_algo
                                : MAZE_M2_ALGO_DIJKSTRA;
        const uint8_t tier_req = (mode2_tier == MAZE_M2_TIER_MAX) ? MAZE_M2_TIER_MAX : MAZE_M2_TIER_STABLE;
        const float spd = (mode2_speed_mms > 0.0f) ? mode2_speed_mms : MODE2_SPEED_DEFAULT_MMS;
        Maze_SetSpeedRunAlgo(req);
        Maze_SetSpeedRunSpeed(spd);
        Maze_SetSpeedRunTier(tier_req);
        ok = (uint8_t)Maze_StartSpeedRun();
        if (ok != 0U) {
            const uint8_t used = Maze_GetSpeedRunAlgoUsed();
            snprintf(mm_msg, sizeof(mm_msg), "MODE 2: %.1f m/s | %s [algo %u->%u: %s, rq=%u]\r\n",
                     (double)(Maze_GetSpeedRunSpeed() * 0.001f), MM_Mode2TierName(Maze_GetSpeedRunTier()),
                     (unsigned)req, (unsigned)used, MM_Mode2AlgoName(used), (unsigned)Maze_GetRunQueueLen());
            MM_Print(mm_msg);
        } else {
            MM_Print("MODE 2: map khong co duong toi dich\r\n");
        }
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
        snprintf(mm_msg, sizeof(mm_msg), "Flash: co map (lan luu #%lu, %s%s%s)\r\n", (unsigned long)mm_rec.sequence,
                 ((mm_rec.flags & FLASH_MAP_HAS_PATH) != 0U) ? "co duong toi dich" : "chua co duong",
                 ((mm_rec.flags & FLASH_MAP_EXPLORED) != 0U) ? ", do xong" : "",
                 (mm_rec.version < FLASH_MAP_VERSION) ? ", ban ghi cu: lan luu sau se chuyen sang ban moi" : "");
        MM_Print(mm_msg);
        MM_LedCal_FromRecord();                    /* Mốc LED giữa ô có sẵn ngay khi bật nguồn */
    } else {
        MM_Print("Flash: trong (chua co map)\r\n");
        mm_ledcal.valid = 0U;
        LedCal_Apply();
    }
}

/* =====================================================================================================
 * 3. KIỂM TRA THUẦN TRONG NGẮT TIM9 (đếm tick 2 ms, không HAL_GetTick, không gọi chuyển động / IMU)
 * =================================================================================================== */
/* NÚT ẢO = MẮT IR TRÁI (adc_value[1]) VÀ MẮT IR PHẢI (adc_value[2]) thô. Cùng cơ chế chống dội:
 * 1 lần nhấn = > press_raw liên tục UI_DEBOUNCE_MS, trước đó đã bỏ tay (< rel_raw).
 * Bật nguồn mà tay đang che: chưa nhận (armed = 0) */
typedef struct {
    uint8_t  armed;
    uint8_t  above;
    uint8_t  down;
    uint32_t t_above;
} UiEyeState;
static UiEyeState ui_eye_l = { 0U, 0U, 0U, 0U };
static UiEyeState ui_eye_r = { 0U, 0U, 0U, 0U };

static void UI_Eye_Debounce_ISR(uint16_t raw, uint16_t press_raw, uint16_t rel_raw, uint32_t tick, UiEyeState *s,
                                uint32_t evt_press, uint32_t evt_rel, uint32_t *evt)
{
    if (raw < rel_raw) {
        if (s->down != 0U) {
            *evt |= evt_rel;
            s->down = 0U;
        }
        s->armed = 1U;
        s->above = 0U;
    } else if ((raw > press_raw) && (s->armed != 0U)) {
        if (s->above == 0U) {
            s->above   = 1U;
            s->t_above = tick;
        } else if ((tick - s->t_above) >= HSM_TICKS(UI_DEBOUNCE_MS)) {
            s->armed = 0U;
            s->above = 0U;
            s->down  = 1U;
            *evt |= evt_press;
        } else {
            /* Đang chờ đủ thời gian chống nhiễu */
        }
    } else {
        s->above = 0U;
    }
}
void MM_UI_Debounce_ISR(uint32_t tick, uint32_t *evt)
{
    UI_Eye_Debounce_ISR(adc_value[1], UI_IR_PRESS_RAW, UI_IR_RELEASE_RAW, tick, &ui_eye_l, EVT_UI_IR_PRESSED,
                        EVT_UI_IR_RELEASED, evt);
    UI_Eye_Debounce_ISR(adc_value[2], UI_IR_R_PRESS_RAW, UI_IR_R_RELEASE_RAW, tick, &ui_eye_r, EVT_UI_R_IR_PRESSED,
                        EVT_UI_R_IR_RELEASED, evt);
}
uint8_t MM_HandOnLeftEye(void)
{
    return (uint8_t)(adc_value[1] >= UI_IR_RELEASE_RAW);
}
uint8_t MM_HandOnRightEye(void)
{
    return (uint8_t)(adc_value[2] >= UI_IR_R_RELEASE_RAW);
}
/* Bánh quay NHANH HƠN tốc độ đặt (theo chiều đang chạy) quá PICKUP_ENC_OVERSPEED_MMS = mất tải (nhấc lên, bánh quay tự
 * do). Va tường / kẹt bánh làm bánh CHẬM lại nên không nhầm. 08/12/2026: bỏ qua khi bánh đang giảm tốc / phanh (|ref|
 * giảm > PICKUP_ENC_DECEL_STEP mỗi chu kỳ 2 ms) và giữ thêm PICKUP_ENC_DECEL_HOLD_MS sau khi hết hãm -> tránh báo nhầm
 * khi MODE 2 phanh 4500 mm/s^2 (trễ lọc vận tốc + thiếu Ka làm speed_meas > ref > 120 mm/s là bình thường), trong khi
 * vẫn bắt được mất tải thật ở mọi tốc độ (không phụ thuộc dấu PWM vì khâu Kp đẩy PWM âm ngay khi bánh vọt tốc) */
typedef struct {
    float    prev_ref;
    uint16_t decel_hold;
} EncSlipWheel;
static uint16_t     pk_enc_n = 0U;
static EncSlipWheel pk_wl    = { 0.0f, 0U };
static EncSlipWheel pk_wr    = { 0.0f, 0U };
static uint8_t Wheel_Overspeed(EncSlipWheel *w, float meas, float ref)
{
    uint8_t over = 0U;
    const uint8_t decel = (uint8_t)(((w->prev_ref > 0.0f) && (ref < (w->prev_ref - PICKUP_ENC_DECEL_STEP))) ||
                                    ((w->prev_ref < 0.0f) && (ref > (w->prev_ref + PICKUP_ENC_DECEL_STEP))));
    w->prev_ref = ref;
    if (decel != 0U) {
        w->decel_hold = (uint16_t)HSM_TICKS(PICKUP_ENC_DECEL_HOLD_MS);
    } else if (w->decel_hold > 0U) {
        w->decel_hold--;
    } else if (ref > PICKUP_ENC_MIN_REF_MMS) {
        over = (uint8_t)((meas - ref) > PICKUP_ENC_OVERSPEED_MMS);
    } else if (ref < -PICKUP_ENC_MIN_REF_MMS) {
        over = (uint8_t)((ref - meas) > PICKUP_ENC_OVERSPEED_MMS);
    } else {
        /* Bánh đứng hoặc chạy chậm: không xét */
    }
    return over;
}
uint8_t MM_EncSlip_ISR(uint8_t active)
{
#if PICKUP_ENC_ENABLE
    const uint8_t slip_l = Wheel_Overspeed(&pk_wl, speed_left_mms, ref_speed_left);
    const uint8_t slip_r = Wheel_Overspeed(&pk_wr, speed_right_mms, ref_speed_right);
    if ((active != 0U) && ((slip_l != 0U) || (slip_r != 0U))) {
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
    pk_wl.prev_ref = 0.0f;
    pk_wl.decel_hold = 0U;
    pk_wr.prev_ref = 0.0f;
    pk_wr.decel_hold = 0U;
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
