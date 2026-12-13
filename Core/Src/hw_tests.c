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
#include "main.h"            // UART_Print, UART_WaitStart, thanh ghi TIM4 / ADC1 / GPIOA / DWT
#include "adc.h"             // adc_value[], ADC_IR_CHANNELS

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

/* ===== ĐO THỜI GIAN ỔN ĐỊNH MẮT THU IR SAU KHI BẬT / TẮT LED PHÁT (IR_Settle_Test, 12/12/2026) =====
   Mục đích: biết phải chờ bao lâu sau khi bật (tắt) LED thì giá trị ADC của mắt thu mới đứng yên, để làm cách đo
   "LED bật - LED tắt" (trừ ánh sáng nền / nắng) mà không lấy mẫu lúc mắt thu còn đang lên / xuống.
   Cách đo (không cần dao động ký): ADC1 được TIM4 kích mỗi 200us ở đúng lúc TIM4->CNT = CCR4 (sự kiện CC4). TIM4 và lõi
   cùng đếm 60 MHz nên từ TIM4->CNT tính được chính xác chu kỳ DWT của lần kích tới. Mỗi mẫu:
     1. Đặt LED ở trạng thái đầu (tắt khi quét BẬT, bật khi quét TẮT), giữ IRS_HOLD_US để mắt thu về hẳn trạng thái đó.
     2. Tắt ngắt, tính lần kích ADC tới, chờ tới (lần kích - d us) thì đổi LED, chờ tới (lần kích + IRS_READ_AFTER_US)
        thì đọc lượt quét vừa xong trong vùng DMA (ADC_IR_LatestSet: DMA đã chép xong cả 4 kênh), bật ngắt lại. Tắt ngắt
        <= d + 240 us. 13/12/2026: adc_value[] nay là trung bình khối 2 ms do IR_Tick ghi (ngắt đang tắt -> không cập nhật),
        nên đọc thẳng lượt quét theo bộ đếm DMA.
   Kênh k (0 FL, 1 L, 2 R, 3 FR) bắt đầu lấy mẫu chậm hơn kênh 0 k x 5.2us ((144 + 12) chu kỳ / 30 MHz), cửa sổ lấy mẫu
   4.8us -> độ trễ thật của kênh k = d + k x 5.2us. Báo cáo in cả 2.
   Đổi cả 3 chân PA8 / PA9 / PA10 cùng lúc (như ADC_IR_EmittersOn), không đụng động cơ. Xong trả LED về trạng thái cũ.
   Nên chạy ở bản test (APP_MAZE 0, APP_TESTS 1): ở bản HSM ngắt TIM9 vẫn đọc IR (giao diện che mắt chọn mode) trong
   lúc LED nhấp nháy.
   Sửa 12/12/2026 sau lần đo đầu trên xe (tường gần, trong nhà, DARK ~2):
   - Mắt bên chậm (R: t50 ~160us, còn sót 17% sau 300us) -> mặc định quét tới 1000us, bước 10us.
   - Giá trị chuẩn lấy KIỂU XUNG (LED tắt 3ms -> bật 3ms -> lấy mẫu, và ngược lại) thay cho LED sáng liên tục: sáng liên
     tục thấp hơn 2-3% (LED nóng), đường quét BẬT leo vượt qua mức đó -> lần trước báo sai "L ổn định 270us". Vẫn in mức
     sáng liên tục (#LIT) + độ sụt (#HEAT) để biết LED nóng làm số đọc trôi bao nhiêu.
   - Mắt trước bão hòa ở trần mạch ~3867 (không phải 4095) -> ngưỡng cảnh báo bão hòa 3800; kênh bão hòa không tính vào
     gợi ý thời gian (thời gian đo được ngắn hơn thật). */
#define IRS_D_MAX_DEF       1000U     // us, quét độ trễ 0 .. 1000us (mặc định khi tham số = 0)
#define IRS_D_MAX_LIMIT     1000U     // us, trần: tắt ngắt <= ~1.25ms < chu kỳ TIM9 2ms (không mất nhịp nào)
#define IRS_STEP_DEF        10U       // us, bước quét mặc định
#define IRS_REPS_DEF        32U       // Số lần lặp lấy trung bình mỗi điểm (mặc định)
#define IRS_REPS_MAX        255U
#define IRS_HOLD_US         3000U     // Giữ trạng thái đầu trước mỗi mẫu (ngắt vẫn bật trong lúc giữ)
#define IRS_READ_AFTER_US   30U       // Đọc sau lần kích: 4 kênh x 5.2us = 21us đã xong
#define IRS_LEAD_MIN_US     10U       // Từ lúc tính xong tới lúc đổi LED tối thiểu (đủ cho vài lệnh)
#define IRS_CH_OFFSET_US    5.2f      // Kênh k lấy mẫu chậm hơn kênh 0 k x 5.2us
#define IRS_TOL_FRAC        0.02f     // "Đã ổn định" = cách giá trị cuối <= 2% biên độ (và >= 3 sai số trung bình, >= 2)
#define IRS_MIN_SPAN        40.0f     // Biên độ bật - tắt nhỏ hơn: không đủ tín hiệu để đo kênh đó
#define IRS_SAT_LEVEL       3800.0f   // Giá trị bật >= mức này: mắt thu bão hòa (trần mạch đo 12/12: ~3867), thời gian đo được ngắn hơn thật
#define IRS_EMIT_PINS       (GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10)

static char     irs_msg[200];        // Bộ đệm in UART của bài này
static uint32_t irs_cyc_us;          // Chu kỳ DWT / us (= HCLK / 1e6)
static uint32_t irs_period;          // TIM4 ARR + 1 (nhịp TIM4 = chu kỳ DWT)
static uint32_t irs_cc;              // TIM4 CCR4: lúc kích ADC

// Kết quả 1 điểm đo cho 4 kênh
typedef struct {
    float mean[ADC_IR_CHANNELS];
    float sd[ADC_IR_CHANNELS];
} IrsPoint;
// Theo dõi 1 lần quét (BẬT hoặc TẮT) để tính thời gian ổn định không cần lưu cả đường cong
typedef struct {
    float    tol[ADC_IR_CHANNELS];     // Sai lệch cho phép quanh giá trị cuối
    float    half[ADC_IR_CHANNELS];    // Mức 50% giữa giá trị đầu và cuối
    int32_t  last_bad[ADC_IR_CHANNELS];// d (us) cuối cùng còn lệch > tol; -1 = chưa có
    int32_t  t50[ADC_IR_CHANNELS];     // d (us) đầu tiên qua mức 50%; -1 = chưa qua
} IrsTrack;

static void Irs_WaitUntil(uint32_t t)
{
    while ((int32_t)(DWT->CYCCNT - t) < 0) { }
}
// 1 mẫu: LED ở 'before' (giữ IRS_HOLD_US), đổi sang 'after' d_us trước lần kích ADC, đọc 4 kênh sau lần kích đó.
// before == after: mẫu ở trạng thái đứng yên (đo giá trị cuối + nhiễu)
static void Irs_Sample(uint8_t before, uint8_t after, uint32_t d_us, uint16_t out[ADC_IR_CHANNELS])
{
    GPIOA->BSRR = (before != 0U) ? IRS_EMIT_PINS : ((uint32_t)IRS_EMIT_PINS << 16);
    Irs_WaitUntil(DWT->CYCCNT + IRS_HOLD_US * irs_cyc_us);
    __disable_irq();
    uint32_t cnt = TIM4->CNT;
    uint32_t t0  = DWT->CYCCNT;
    uint32_t d_cyc = d_us * irs_cyc_us;
    uint32_t n = (irs_cc + irs_period - cnt) % irs_period;            // Số nhịp tới lần kích kế tiếp
    while (n < d_cyc + IRS_LEAD_MIN_US * irs_cyc_us) n += irs_period;  // Lần kích đủ xa để kịp đổi LED trước d_us
    uint32_t t_trig = t0 + n;
    Irs_WaitUntil(t_trig - d_cyc);
    GPIOA->BSRR = (after != 0U) ? IRS_EMIT_PINS : ((uint32_t)IRS_EMIT_PINS << 16);
    Irs_WaitUntil(t_trig + IRS_READ_AFTER_US * irs_cyc_us);
    ADC_IR_LatestSet(out);                                               // 13/12/2026: lượt quét vừa xong (adc_dma[])
    __enable_irq();
}
// reps mẫu cùng điều kiện -> trung bình + độ lệch chuẩn từng kênh.
// ref = 1: mẫu chuẩn kiểu xung: LED 'before' IRS_HOLD_US rồi 'after' IRS_HOLD_US (ngắt bật trong lúc giữ), lấy mẫu ở lần
// kích kế tiếp (d_us bỏ qua). Khác Irs_Point(x, x, ..., 0): LED giữ nguyên suốt reps lần (sáng liên tục -> LED nóng hơn)
static void Irs_Point(uint8_t before, uint8_t after, uint32_t d_us, uint16_t reps, uint8_t ref, IrsPoint *p)
{
    uint32_t sum[ADC_IR_CHANNELS] = { 0 };
    uint64_t sq[ADC_IR_CHANNELS]  = { 0 };
    uint16_t v[ADC_IR_CHANNELS];
    for (uint16_t r = 0; r < reps; r++) {
        if (ref != 0U) {
            GPIOA->BSRR = (before != 0U) ? IRS_EMIT_PINS : ((uint32_t)IRS_EMIT_PINS << 16);
            Irs_WaitUntil(DWT->CYCCNT + IRS_HOLD_US * irs_cyc_us);
            Irs_Sample(after, after, 0U, v);                // Giữ 'after' IRS_HOLD_US rồi lấy mẫu, không đổi LED
        } else {
            Irs_Sample(before, after, d_us, v);
        }
        for (uint32_t k = 0; k < ADC_IR_CHANNELS; k++) {
            sum[k] += v[k];
            sq[k]  += (uint64_t)v[k] * v[k];
        }
    }
    for (uint32_t k = 0; k < ADC_IR_CHANNELS; k++) {
        float m   = (float)sum[k] / (float)reps;
        float var = (float)((double)sq[k] / (double)reps - (double)m * (double)m);
        p->mean[k] = m;
        p->sd[k]   = (var > 0.0f) ? sqrtf(var) : 0.0f;
    }
}
// Chuẩn bị theo dõi 1 lần quét từ giá trị đầu v0 tới giá trị cuối v1 (độ lệch chuẩn ở trạng thái cuối sd1)
static void Irs_TrackInit(IrsTrack *t, const IrsPoint *v0, const IrsPoint *v1, uint16_t reps)
{
    for (uint32_t k = 0; k < ADC_IR_CHANNELS; k++) {
        float span = fabsf(v1->mean[k] - v0->mean[k]);
        float tol  = IRS_TOL_FRAC * span;
        float sem3 = 3.0f * v1->sd[k] / sqrtf((float)reps);
        if (tol < sem3) tol = sem3;
        if (tol < 2.0f) tol = 2.0f;
        t->tol[k]      = tol;
        t->half[k]     = 0.5f * (v0->mean[k] + v1->mean[k]);
        t->last_bad[k] = -1;
        t->t50[k]      = -1;
    }
}
static void Irs_TrackPoint(IrsTrack *t, const IrsPoint *v0, const IrsPoint *v1, const IrsPoint *p, uint32_t d_us)
{
    for (uint32_t k = 0; k < ADC_IR_CHANNELS; k++) {
        if (fabsf(p->mean[k] - v1->mean[k]) > t->tol[k]) t->last_bad[k] = (int32_t)d_us;
        if (t->t50[k] < 0) {
            uint8_t rising = (v1->mean[k] >= v0->mean[k]) ? 1U : 0U;
            if ((rising != 0U) ? (p->mean[k] >= t->half[k]) : (p->mean[k] <= t->half[k])) t->t50[k] = (int32_t)d_us;
        }
    }
}
// In thời gian ổn định 1 kênh vào s; trả thời gian thật (đã cộng độ lệch kênh), < 0 = không xác định được
static float Irs_FmtSettle(char *s, size_t n, const IrsTrack *t, uint32_t k, uint32_t step, uint32_t d_max)
{
    float off = (float)k * IRS_CH_OFFSET_US;
    if (t->last_bad[k] < 0) {
        snprintf(s, n, "<=%.1f", off);
        return off;
    }
    if ((uint32_t)t->last_bad[k] + step > d_max) {
        snprintf(s, n, ">%.1f", (float)d_max + off);
        return -1.0f;
    }
    float v = (float)((uint32_t)t->last_bad[k] + step) + off;
    snprintf(s, n, "%.1f", v);
    return v;
}

void IR_Settle_Test(uint16_t d_max_us, uint16_t step_us, uint16_t reps)
{
    static const char *const ch_name[ADC_IR_CHANNELS] = { "FL", "L", "R", "FR" };
    uint32_t d_max = (d_max_us == 0U) ? IRS_D_MAX_DEF : d_max_us;
    uint32_t step  = (step_us == 0U) ? IRS_STEP_DEF : step_us;
    if (d_max > IRS_D_MAX_LIMIT) d_max = IRS_D_MAX_LIMIT;
    if (reps == 0U) reps = IRS_REPS_DEF;
    if (reps > IRS_REPS_MAX) reps = IRS_REPS_MAX;

    UART_WaitStart("IR_Settle_Test: dat xe (vat can truoc cac mat), gui 1 ky tu de bat dau\r\n");

    // Kiểm điều kiện: TIM4 đang chạy, ADC đang bật, nhịp TIM4 = nhịp lõi (để quy đổi CNT -> chu kỳ DWT)
    uint32_t hclk  = HAL_RCC_GetHCLKFreq();
    uint32_t tclk  = HAL_RCC_GetPCLK1Freq();
    if ((RCC->CFGR & RCC_CFGR_PPRE1_2) != 0U) tclk *= 2U;          // APB1 chia > 1: đồng hồ timer = 2 x PCLK1
    tclk /= (TIM4->PSC + 1U);
    if (((TIM4->CR1 & TIM_CR1_CEN) == 0U) || ((ADC1->CR2 & ADC_CR2_ADON) == 0U) || (tclk != hclk)) {
        snprintf(irs_msg, sizeof(irs_msg), "LOI: TIM4 %s, ADC %s, nhip TIM4 %lu Hz / loi %lu Hz (phai bang nhau). Bo qua\r\n",
                 ((TIM4->CR1 & TIM_CR1_CEN) != 0U) ? "chay" : "DUNG", ((ADC1->CR2 & ADC_CR2_ADON) != 0U) ? "bat" : "TAT",
                 (unsigned long)tclk, (unsigned long)hclk);
        UART_Print(irs_msg);
        return;
    }
    irs_cyc_us = hclk / 1000000U;
    irs_period = TIM4->ARR + 1U;
    irs_cc     = TIM4->CCR4;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;                 // Bật bộ đếm chu kỳ DWT
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    uint32_t led_was = GPIOA->ODR & IRS_EMIT_PINS;                  // Trả lại trạng thái LED lúc xong
    ADC1->SR &= ~ADC_SR_OVR;

    uint32_t npts = d_max / step + 1U;
    snprintf(irs_msg, sizeof(irs_msg), "#IRS_BEGIN d 0..%lu us buoc %lu, %u lan/diem, giu %u us. ADC kich moi %lu us. ~%lu s\r\n",
             (unsigned long)d_max, (unsigned long)step, reps, IRS_HOLD_US, (unsigned long)(irs_period / irs_cyc_us),
             (unsigned long)(((2U * npts + 2U) * reps * (IRS_HOLD_US + d_max / 2U + 150U)
                              + 2U * reps * (2U * IRS_HOLD_US + 150U)) / 1000000U + 2U * npts * 26U / 1000U + 1U));
    UART_Print(irs_msg);

    // Giá trị đứng yên: LED tắt liên tục (nền / nắng), sáng liên tục, và chuẩn kiểu xung (dùng làm đích của 2 lần quét)
    IrsPoint v_off, v_on, ref_on, ref_off, p;
    Irs_Point(0U, 0U, 0U, reps, 0U, &v_off);
    Irs_Point(1U, 1U, 0U, reps, 0U, &v_on);
    Irs_Point(0U, 1U, 0U, reps, 1U, &ref_on);    // Tắt 3ms -> bật 3ms
    Irs_Point(1U, 0U, 0U, reps, 1U, &ref_off);   // Bật 3ms -> tắt 3ms
    snprintf(irs_msg, sizeof(irs_msg), "#DARK,%.1f,%.1f,%.1f,%.1f,sd,%.1f,%.1f,%.1f,%.1f\r\n",
             v_off.mean[0], v_off.mean[1], v_off.mean[2], v_off.mean[3], v_off.sd[0], v_off.sd[1], v_off.sd[2], v_off.sd[3]);
    UART_Print(irs_msg);
    snprintf(irs_msg, sizeof(irs_msg), "#LIT,%.1f,%.1f,%.1f,%.1f,sd,%.1f,%.1f,%.1f,%.1f\r\n",
             v_on.mean[0], v_on.mean[1], v_on.mean[2], v_on.mean[3], v_on.sd[0], v_on.sd[1], v_on.sd[2], v_on.sd[3]);
    UART_Print(irs_msg);
    snprintf(irs_msg, sizeof(irs_msg), "#PULSE_ON,%.1f,%.1f,%.1f,%.1f,sd,%.1f,%.1f,%.1f,%.1f\r\n", ref_on.mean[0],
             ref_on.mean[1], ref_on.mean[2], ref_on.mean[3], ref_on.sd[0], ref_on.sd[1], ref_on.sd[2], ref_on.sd[3]);
    UART_Print(irs_msg);
    snprintf(irs_msg, sizeof(irs_msg), "#PULSE_OFF,%.1f,%.1f,%.1f,%.1f,sd,%.1f,%.1f,%.1f,%.1f\r\n", ref_off.mean[0],
             ref_off.mean[1], ref_off.mean[2], ref_off.mean[3], ref_off.sd[0], ref_off.sd[1], ref_off.sd[2], ref_off.sd[3]);
    UART_Print(irs_msg);
    // Độ sụt khi LED sáng liên tục so với sáng 3ms (% biên độ xung): dương = LED nóng làm yếu đi
    float heat[ADC_IR_CHANNELS];
    for (uint32_t k = 0; k < ADC_IR_CHANNELS; k++) {
        float span_p = ref_on.mean[k] - v_off.mean[k];
        heat[k] = (span_p > 1.0f) ? 100.0f * (ref_on.mean[k] - v_on.mean[k]) / span_p : 0.0f;
    }
    snprintf(irs_msg, sizeof(irs_msg), "#HEAT_PCT,%.1f,%.1f,%.1f,%.1f\r\n", heat[0], heat[1], heat[2], heat[3]);
    UART_Print(irs_msg);

    // Quét BẬT (tắt -> bật) rồi quét TẮT (bật -> tắt). Mỗi dòng: loại, d (us), trung bình FL, L, R, FR
    IrsTrack tr_on, tr_off;
    Irs_TrackInit(&tr_on, &ref_off, &ref_on, reps);
    Irs_TrackInit(&tr_off, &ref_on, &ref_off, reps);
    UART_Print("#COLS,loai,d_us,FL,L,R,FR\r\n");
    for (uint32_t sweep = 0; sweep < 2U; sweep++) {
        uint8_t  after = (sweep == 0U) ? 1U : 0U;
        IrsTrack *tr   = (sweep == 0U) ? &tr_on : &tr_off;
        const IrsPoint *v0 = (sweep == 0U) ? &ref_off : &ref_on;
        const IrsPoint *v1 = (sweep == 0U) ? &ref_on : &ref_off;
        for (uint32_t d = 0; d <= d_max; d += step) {
            Irs_Point((uint8_t)(1U - after), after, d, reps, 0U, &p);
            Irs_TrackPoint(tr, v0, v1, &p, d);
            snprintf(irs_msg, sizeof(irs_msg), "%s,%lu,%.0f,%.0f,%.0f,%.0f\r\n", (sweep == 0U) ? "ON" : "OFF",
                     (unsigned long)d, p.mean[0], p.mean[1], p.mean[2], p.mean[3]);
            UART_Print(irs_msg);
        }
    }
    GPIOA->BSRR = led_was | ((uint32_t)(IRS_EMIT_PINS & ~led_was) << 16);   // Chân đang bật lúc đầu: bật, còn lại: tắt

    // Tóm tắt: thời gian ổn định thật (us, đã cộng độ lệch kênh k x 5.2us) = từ lúc đổi LED tới lúc ADC bắt đầu lấy mẫu
    // Đích = chuẩn kiểu xung (#PULSE_OFF, #PULSE_ON). Kênh bão hòa / biên độ nhỏ không tính vào gợi ý
    UART_Print("#SUM kenh: toi,sang,bien_do (xung) | BAT: t50 t_on(us) | TAT: t50 t_off(us) | ghi chu\r\n");
    float worst_on = 0.0f, worst_off = 0.0f;
    uint8_t ok_any = 0U, unk = 0U, sat_any = 0U;
    for (uint32_t k = 0; k < ADC_IR_CHANNELS; k++) {
        char s_on[16], s_off[16];
        float span = ref_on.mean[k] - ref_off.mean[k];
        float t_on  = Irs_FmtSettle(s_on, sizeof(s_on), &tr_on, k, step, d_max);
        float t_off = Irs_FmtSettle(s_off, sizeof(s_off), &tr_off, k, step, d_max);
        float off = (float)k * IRS_CH_OFFSET_US;
        const char *note = "ok";
        if (span < IRS_MIN_SPAN) {
            note = "bien do nho: dat vat can gan mat hon (bo qua kenh)";
        } else if ((ref_on.mean[k] >= IRS_SAT_LEVEL) || (v_on.mean[k] >= IRS_SAT_LEVEL)) {
            note = "BAO HOA: dat vat can xa hon (thoi gian do duoc ngan hon that, bo qua kenh)";
            sat_any = 1U;
        } else {
            ok_any = 1U;
            if ((t_on < 0.0f) || (t_off < 0.0f)) unk = 1U;
            if (t_on > worst_on) worst_on = t_on;
            if (t_off > worst_off) worst_off = t_off;
        }
        snprintf(irs_msg, sizeof(irs_msg), "#SUM %s: %.0f,%.0f,%.0f | %.1f %s | %.1f %s | %s\r\n", ch_name[k],
                 ref_off.mean[k], ref_on.mean[k], span,
                 (tr_on.t50[k] >= 0) ? (float)tr_on.t50[k] + off : -1.0f, s_on,
                 (tr_off.t50[k] >= 0) ? (float)tr_off.t50[k] + off : -1.0f, s_off, note);
        UART_Print(irs_msg);
    }
    if (ok_any == 0U) {
        UART_Print((sat_any != 0U)
                   ? "#SUM moi kenh du tin hieu deu bao hoa: dat tuong xa hon (mat truoc ~8-10 cm) roi do lai\r\n"
                   : "#SUM khong kenh nao du tin hieu: dat tuong cach mat ~3-8 cm roi do lai\r\n");
    } else if (unk != 0U) {
        UART_Print("#SUM co kenh chua on dinh trong khoang quet: tang d_max_us\r\n");
    } else {
        snprintf(irs_msg, sizeof(irs_msg), "#SUM goi y: lay mau sau khi BAT LED >= %.0f us, sau khi TAT LED >= %.0f us (+ du 20%%)\r\n",
                 worst_on, worst_off);
        UART_Print(irs_msg);
    }
    if ((ADC1->SR & ADC_SR_OVR) != 0U) UART_Print("#SUM CANH BAO: ADC tran (OVR) trong luc do, so lieu co the cu\r\n");
    UART_Print("#IRS_END\r\n");
}

#endif /* APP_TESTS */
