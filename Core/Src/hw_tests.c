/**
  ******************************************************************************
  * @file    hw_tests.c
  * @brief   Vùng đệm RAM dùng chung của các bài test phần cứng + MPU6500_Test (11/12/2026), xem hw_tests.h
  ******************************************************************************
  * APP_TESTS = 0: file dịch thành rỗng (không vùng đệm, không bài test).
  * Bài test chuyển động + Gyro_Spin_Calibrate: hw_tests_motion.inc (pid.c include). Đo động cơ: motor_char.c.
  ******************************************************************************
  */
#include "hw_tests.h"

#if APP_TESTS

#include <math.h>
#include <stdio.h>
#include <string.h>

/* ===== VÙNG ĐỆM CHUNG ===== */
#if HWT_HAS_BUF
static uint32_t    hwt_buf[(HWT_BUF_BYTES + 3) / 4];   // uint32_t: căn 4 byte
static HwTestOwner hwt_owner = HWT_OWNER_NONE;

void *HwTest_BufAcquire(HwTestOwner owner, uint32_t bytes)
{
    if (bytes > (uint32_t)sizeof(hwt_buf)) {
        hwt_owner = HWT_OWNER_NONE;
        return NULL;
    }
    hwt_owner = owner;
    (void)memset(hwt_buf, 0, bytes);
    return hwt_buf;
}
void HwTest_BufRelease(HwTestOwner owner)
{
    if (hwt_owner == owner) hwt_owner = HWT_OWNER_NONE;
}
HwTestOwner HwTest_BufOwner(void)
{
    return hwt_owner;
}
void *HwTest_BufPeek(HwTestOwner owner)
{
    return ((owner != HWT_OWNER_NONE) && (hwt_owner == owner)) ? (void *)hwt_buf : NULL;
}
#endif /* HWT_HAS_BUF */

#if APP_TEST_GYRO_CAL
/* ===== TEST NHIỄU / NHIỆT ĐỘ (MPU6500_Test, chuyển từ mpu6500.c 11/12/2026) ===== */
static char msg[256];                     // Bộ đệm in USB của module này

// Kênh thống kê, đúng thứ tự 14 byte đọc từ thanh ghi 0x3B (IMU_CH_COUNT ở mpu6500.h)
enum { CH_AX, CH_AY, CH_AZ, CH_TEMP, CH_GX, CH_GY, CH_GZ };
_Static_assert(CH_GZ + 1 == IMU_CH_COUNT, "so kenh thong ke IMU");

// Kết quả 1 lần đo, giá trị thô của chip (đổi đơn vị lúc in)
typedef struct {
    uint32_t n;                    // Số mẫu nhận được
    uint32_t expected;             // Số mẫu lẽ ra phải có (1 mẫu / 2ms)
    uint32_t errors;               // Lỗi I2C + lệnh đọc DMA bị từ chối trong lúc đo
    float mean[IMU_CH_COUNT];
    float std[IMU_CH_COUNT];       // Độ lệch chuẩn = độ nhiễu
    float p2p[IMU_CH_COUNT];       // Đỉnh - đỉnh
    float yaw_drift;               // Yaw thay đổi trong lúc đo (độ)
    float seconds;
    float speed_l, speed_r;        // Vận tốc bánh lúc đo (mm/s): kiểm tra bánh có quay hay không
    float still_pct;               // % mẫu nhận ra đứng yên (yaw giữ nguyên, offset Gz tự chỉnh)
    float gz_off;                  // Offset Gz (số thô) lúc đo xong, offset tự chỉnh nên thay đổi dần
} IMU_Result;
// 1 điểm theo dõi nhiệt độ (trung bình 1 giây). Mảng nằm trong vùng đệm chung (trước đây imu_temp_log 14.4 KB tĩnh)
typedef struct {
    float temp;                    // °C
    float gx, gy, gz;              // Gyro trung bình trừ offset LÚC KHỞI ĐỘNG (độ/s) = bias đã trôi
    float gz_off;                  // Offset Gz tự chỉnh - offset lúc khởi động (độ/s): phải bám theo gz
    float yaw;                     // Góc yaw lúc đó (độ)
} IMU_TempPoint;
HWT_ASSERT_FITS(IMU_TempPoint, MPU_TEMP_LOG_MAX);
_Static_assert(sizeof(IMU_TempPoint) * MPU_TEMP_LOG_MAX <= HWT_MPU_TEMP_BYTES, "HWT_MPU_TEMP_BYTES nho hon imu_temp_log");

// Đổi số thô nhiệt độ sang °C (datasheet MPU6500: 333.87 LSB/°C, 0 = 21°C)
static float IMU_TempC(float raw)
{
    return raw / 333.87f + 21.0f;
}
// Đo 'samples' mẫu (2ms/mẫu) ở điều kiện hiện tại của xe. Gọi ở luồng chính.
// IMU ngừng trả dữ liệu (bus I2C kẹt) thì thoát sau thời gian dự kiến + 1s, không treo.
static void IMU_Measure(uint32_t samples, IMU_Result *r)
{
    IMU_ChStat st[IMU_CH_COUNT];
    uint32_t n = 0U, n_still = 0U;
    uint32_t err0 = MPU6500_ErrorCount();
    float yaw0 = yaw_angle;
    uint32_t t0 = HAL_GetTick();
    MPU6500_StatBegin();
    while (MPU6500_StatCount() < samples && HAL_GetTick() - t0 < samples * 2U + 1000U) {}
    MPU6500_StatEnd(st, &n, &n_still);   // Callback I2C chạy xong trọn vẹn trước khi luồng chính chạy tiếp
    uint32_t ms = HAL_GetTick() - t0;

    r->n         = n;
    r->expected  = ms / 2U;
    r->errors    = MPU6500_ErrorCount() - err0;
    r->yaw_drift = yaw_angle - yaw0;
    r->seconds   = ms / 1000.0f;
    r->speed_l   = speed_left_mms;
    r->speed_r   = speed_right_mms;
    r->still_pct = (r->n > 0U) ? 100.0f * n_still / r->n : 0.0f;
    r->gz_off    = gyro_z_offset;
    for (int c = 0; c < IMU_CH_COUNT; c++) {
        if (r->n == 0U) {
            r->mean[c] = r->std[c] = r->p2p[c] = 0.0f;
            continue;
        }
        double mean = (double)st[c].sum / r->n;
        double var  = (double)st[c].sumsq / r->n - mean * mean;
        r->mean[c] = (float)mean;
        r->std[c]  = (var > 0.0) ? (float)sqrt(var) : 0.0f;
        r->p2p[c]  = (float)(st[c].max - st[c].min);
    }
}
static uint32_t IMU_Lost(const IMU_Result *r)
{
    return (r->expected > r->n) ? r->expected - r->n : 0U;
}
// Bias Gz còn lại (độ/s) = Gz trung bình trừ offset đang dùng: phần yaw thật sự cộng nhầm khi xe chạy
static float IMU_GzResidual(const IMU_Result *r)
{
    return (r->mean[CH_GZ] - r->gz_off) / 16.4f;
}
// 1 dòng bảng kết quả. Gyro: độ/s (chia 16.4), accel: mg (chia ACCEL_LSB_PER_G x 1000)
static void IMU_PrintRow(const char *name, const IMU_Result *r)
{
    snprintf(msg, sizeof(msg),
             "%-22s %6.2f %+7.3f %7.3f %8.2f %7.3f %7.3f %7.2f %7.2f %7.2f %8.2f %6.0f %5lu/%-5lu %3lu %4.0f/%-4.0f\r\n",
             name, IMU_TempC(r->mean[CH_TEMP]),
             IMU_GzResidual(r), r->std[CH_GZ] / 16.4f, r->p2p[CH_GZ] / 16.4f,
             r->std[CH_GX] / 16.4f, r->std[CH_GY] / 16.4f,
             r->std[CH_AX] * 1000.0f / ACCEL_LSB_PER_G, r->std[CH_AY] * 1000.0f / ACCEL_LSB_PER_G, r->std[CH_AZ] * 1000.0f / ACCEL_LSB_PER_G,
             (r->seconds > 0.0f) ? r->yaw_drift * 60.0f / r->seconds : 0.0f, r->still_pct,
             (unsigned long)r->n, (unsigned long)r->expected, (unsigned long)r->errors, r->speed_l, r->speed_r);
    CDC_Print(msg);
}
// Tên chip theo WHO_AM_I
static const char *IMU_ChipName(void)
{
    if (mpu_whoami == MPU6500_WHO_AM_I) return "MPU6500";
    if (mpu_whoami == MPU9250_WHO_AM_I) return "loi MPU9250, gyro/accel/nhiet giong MPU6500 -> dung duoc";
    return "LA - khong phai MPU6500/9250, kiem tra chip";
}
// ĐO NHIỄU IMU VÀ ẢNH HƯỞNG CỦA NHIỆT ĐỘ
//   1. Tắt PWM (phanh: 2 chân IN giữ mức cao, không có xung đóng cắt)
//   2. PWM băm xung MPU_TEST_PWM_LOW, bánh chưa quay   -> chỉ có nhiễu điện từ dòng đóng cắt 20kHz
//   3. Bánh quay đều MPU_TEST_SPEED bằng PID           -> nhiễu điện + rung cơ khí
//   4. Theo dõi bias gyro theo nhiệt độ temp_seconds giây, xe đứng yên tắt PWM (0 = bỏ qua)
// KÊ BÁNH LÊN (bước 3 bánh quay ~2.5s). Xe phải đứng yên tuyệt đối, kể cả lúc khởi động (hiệu chỉnh gyro).
// Chạy xong đứng phanh, CHỜ máy tính mở cổng COM rồi mới in (chạy không cắm dây vẫn lấy được kết quả).
// Mảng theo dõi nhiệt độ mượn vùng đệm chung (HWT_OWNER_MPU_TEST), in xong thì trả.
void MPU6500_Test(uint16_t temp_seconds)
{
    static const char *names[3] = { "1.Tat PWM (phanh)", "2.PWM bam xung, dung", "3.Banh quay" };
    IMU_Result res[3];
    uint8_t n_res = 0;
    uint16_t n_temp = (temp_seconds > MPU_TEMP_LOG_MAX) ? MPU_TEMP_LOG_MAX : temp_seconds;
    IMU_TempPoint *imu_temp_log = NULL;
    const float gyro_z_cal = MPU6500_GyroZCal();

    if (!imu_ready) {
        CDC_WaitHost();
        CDC_Print("\r\nLOI: IMU chua san sang (MPU6500_Setup loi hoac chua goi) - khong test duoc\r\n");
        return;
    }
    if (n_temp > 0U) {
        imu_temp_log = (IMU_TempPoint *)HwTest_BufAcquire(HWT_OWNER_MPU_TEST, (uint32_t)n_temp * sizeof(IMU_TempPoint));
        if (imu_temp_log == NULL) n_temp = 0U;
    }

    // 1. Tắt PWM
    Motor_Stop();
    HAL_Delay(300);
    IMU_Measure(MPU_TEST_SAMPLES, &res[n_res++]);

    if (motor_hw_ok) {
        // 2. PWM băm xung, bánh đứng yên (PID đang tắt nên ngắt TIM9 không ghi đè PWM này)
        Motor_SetPWM(MPU_TEST_PWM_LOW, MPU_TEST_PWM_LOW);
        HAL_Delay(300);
        IMU_Measure(MPU_TEST_SAMPLES, &res[n_res++]);

        // 3. Bánh quay đều: chờ tăng tốc xong rồi mới đo
        Motor_SetSpeed(MPU_TEST_SPEED, MPU_TEST_SPEED);
        HAL_Delay(600);
        IMU_Measure(MPU_TEST_SAMPLES, &res[n_res++]);
        Motor_SetSpeed(0.0f, 0.0f);
        HAL_Delay(300);
    }
    Motor_Stop();

    // 4. Theo dõi nhiệt độ: mỗi giây 1 điểm (trung bình 500 mẫu)
    float yaw_start = yaw_angle;
    for (uint16_t i = 0; i < n_temp; i++) {
        IMU_Result r;
        IMU_Measure(500, &r);
        imu_temp_log[i].temp = IMU_TempC(r.mean[CH_TEMP]);
        imu_temp_log[i].gx   = (r.mean[CH_GX] - gyro_x_offset) / 16.4f;
        imu_temp_log[i].gy   = (r.mean[CH_GY] - gyro_y_offset) / 16.4f;
        imu_temp_log[i].gz   = (r.mean[CH_GZ] - gyro_z_cal) / 16.4f;
        imu_temp_log[i].gz_off = (r.gz_off - gyro_z_cal) / 16.4f;
        imu_temp_log[i].yaw  = yaw_angle - yaw_start;
    }

    // 5. Chờ máy tính rồi in báo cáo
    CDC_WaitHost();
    CDC_Print("\r\n================ TEST MPU6500 ================\r\n");
    snprintf(msg, sizeof(msg), "Chip: WHO_AM_I=0x%02X (%s)\r\n", mpu_whoami, IMU_ChipName());
    CDC_Print(msg);
    snprintf(msg, sizeof(msg), "Offset gyro luc khoi dong (do/s): X=%+.3f Y=%+.3f Z=%+.3f | Offset Z tu chinh hien tai %+.3f (da sua %+.3f)\r\n",
             gyro_x_offset / 16.4f, gyro_y_offset / 16.4f, gyro_z_cal / 16.4f,
             gyro_z_offset / 16.4f, (gyro_z_offset - gyro_z_cal) / 16.4f);
    CDC_Print(msg);
    snprintf(msg, sizeof(msg), "Bo loc: gyro DLPF cfg %d, accel DLPF cfg %d, bu pitch/roll tau %.2f s | Dung yen: banh <%.1f mm/s, |Gz| <%.1f do/s trong %.2f s\r\n",
             GYRO_DLPF_CFG, ACCEL_DLPF_CFG, ANGLE_COMP_TAU_S, STILL_SPEED_MMS, STILL_GZ_DPS, STILL_HOLD_S);
    CDC_Print(msg);
    snprintf(msg, sizeof(msg), "Moi dieu kien %d mau (%.1f s) | PWM bam xung = %d/%d | Banh quay = %.0f mm/s\r\n",
             MPU_TEST_SAMPLES, MPU_TEST_SAMPLES * CONTROL_DT, MPU_TEST_PWM_LOW, PWM_MAX, MPU_TEST_SPEED);
    CDC_Print(msg);
    if (!motor_hw_ok) CDC_Print("(Dong co dang bi khoa -> bo qua dieu kien 2, 3)\r\n");
    snprintf(msg, sizeof(msg), "%-22s %6s %7s %7s %8s %7s %7s %7s %7s %7s %8s %6s %11s %3s %9s\r\n",
             "Dieu kien", "Nhiet", "GzTB", "GzNhieu", "GzDinh", "GxNhieu", "GyNhieu",
             "AxNhieu", "AyNhieu", "AzNhieu", "YawTroi", "DYen%", "Mau/DuKien", "Loi", "VbanhT/P");
    CDC_Print(msg);
    for (int k = 0; k < n_res; k++) IMU_PrintRow(names[k], &res[k]);
    CDC_Print("Don vi: Nhiet C | Gz/Gx/Gy do/s | Ax/Ay/Az mg | YawTroi do/phut | Vbanh mm/s\r\n");
    CDC_Print("GzTB: Gz trung binh tru offset dang dung = bias con lai | Nhieu: do lech chuan | GzDinh: dinh-dinh\r\n");
    CDC_Print("DYen%: % mau nhan ra dung yen (yaw giu nguyen, offset Z tu chinh) - dieu kien 1, 2 phai ~100, 3 phai 0\r\n");
    CDC_Print("Mau/DuKien: mau nhan duoc / le ra (1 mau 2ms) | Loi: loi I2C + lenh doc DMA bi tu choi\r\n");

    // Nhận xét: bias còn lại là phần yaw cộng nhầm khi xe chạy (nhiễu trung bình 0 thì tích phân tự triệt tiêu)
    float base = res[0].std[CH_GZ] / 16.4f;
    for (int k = 0; k < n_res; k++) {
        float noise = res[k].std[CH_GZ] / 16.4f;
        float resid = fabsf(IMU_GzResidual(&res[k]));
        uint8_t bad_bus = (res[k].errors > 0U) || (IMU_Lost(&res[k]) > res[k].expected / 100U);
        uint8_t spun = (k == 1) && (fabsf(res[k].speed_l) > 20.0f || fabsf(res[k].speed_r) > 20.0f);
        uint8_t no_still = (k < 2) && !spun && (res[k].still_pct < 50.0f);
        snprintf(msg, sizeof(msg), "%s: nhieu Gz x%.1f so voi tat PWM | bias con lai %.3f do/s (~%.1f do/phut khi chay) %s%s%s%s\r\n",
                 names[k], (base > 0.0f) ? noise / base : 0.0f, resid, resid * 60.0f,
                 (resid > YAW_BIAS_WARN_DPS) ? "CAO" : "OK",
                 no_still ? " | CANH BAO: khong nhan ra dung yen (encoder rung?)" : "",
                 bad_bus ? " | CANH BAO: mat mau/loi I2C" : "",
                 spun ? " | banh da quay -> giam MPU_TEST_PWM_LOW" : "");
        CDC_Print(msg);
    }

    // Nhiệt độ: in từng giây + hệ số trôi bias theo nhiệt độ (đường thẳng bình phương nhỏ nhất)
    if (n_temp > 0U) {
        snprintf(msg, sizeof(msg), "---------------- THEO DOI NHIET DO %u s (xe dung yen, tat PWM) ----------------\r\n", n_temp);
        CDC_Print(msg);
        CDC_Print("gz: bias Gz so voi luc khoi dong | gz_off: offset tu chinh so voi luc khoi dong (phai bam theo gz)\r\n");
        CDC_Print("TEMP,t_s,nhiet_C,gx_dps,gy_dps,gz_dps,gz_off_dps,yaw_do\r\n");
        for (uint16_t i = 0; i < n_temp; i++) {
            snprintf(msg, sizeof(msg), "TEMP,%u,%.2f,%+.4f,%+.4f,%+.4f,%+.4f,%.2f\r\n", i + 1,
                     imu_temp_log[i].temp, imu_temp_log[i].gx, imu_temp_log[i].gy, imu_temp_log[i].gz,
                     imu_temp_log[i].gz_off, imu_temp_log[i].yaw);
            CDC_Print(msg);
        }
        double mt = 0.0, mg[3] = { 0.0, 0.0, 0.0 };
        for (uint16_t i = 0; i < n_temp; i++) {
            mt    += imu_temp_log[i].temp;
            mg[0] += imu_temp_log[i].gx;
            mg[1] += imu_temp_log[i].gy;
            mg[2] += imu_temp_log[i].gz;
        }
        mt /= n_temp;
        for (int a = 0; a < 3; a++) mg[a] /= n_temp;
        double stt = 0.0, stg[3] = { 0.0, 0.0, 0.0 };
        for (uint16_t i = 0; i < n_temp; i++) {
            double d = imu_temp_log[i].temp - mt;
            stt    += d * d;
            stg[0] += d * (imu_temp_log[i].gx - mg[0]);
            stg[1] += d * (imu_temp_log[i].gy - mg[1]);
            stg[2] += d * (imu_temp_log[i].gz - mg[2]);
        }
        float t_first = imu_temp_log[0].temp, t_last = imu_temp_log[n_temp - 1].temp;
        snprintf(msg, sizeof(msg), "Nhiet do: %.2f -> %.2f C (thay doi %+.2f C) | Yaw troi %.2f do trong %u s (dung yen: phai ~0)\r\n",
                 t_first, t_last, t_last - t_first, imu_temp_log[n_temp - 1].yaw, n_temp);
        CDC_Print(msg);
        snprintf(msg, sizeof(msg), "Bias Gz tu luc khoi dong: %+.4f do/s | offset tu chinh con lech %+.4f do/s\r\n",
                 imu_temp_log[n_temp - 1].gz, imu_temp_log[n_temp - 1].gz - imu_temp_log[n_temp - 1].gz_off);
        CDC_Print(msg);
        if (fabsf(t_last - t_first) >= 1.0f && stt > 0.0) {
            snprintf(msg, sizeof(msg), "He so troi bias theo nhiet do: Gx %+.4f  Gy %+.4f  Gz %+.4f do/s/C\r\n",
                     stg[0] / stt, stg[1] / stt, stg[2] / stt);
        } else {
            snprintf(msg, sizeof(msg), "Nhiet do thay doi < 1 C: chua du de tinh he so troi (chay lau hon tu luc nguoi, hoac lam nong MPU)\r\n");
        }
        CDC_Print(msg);
    }
    CDC_Print("================ HET TEST MPU6500 ================\r\n");
    HwTest_BufRelease(HWT_OWNER_MPU_TEST);   // Không có hàm in lại: trả vùng đệm
}
#endif /* APP_TEST_GYRO_CAL */

#endif /* APP_TESTS */
