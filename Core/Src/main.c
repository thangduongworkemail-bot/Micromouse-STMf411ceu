/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body (Fixed ADC DMA + Timer Trigger)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"    // CDC_Transmit_FS, USBD_CDC_HandleTypeDef
#include "app_config.h"     // APP_MAZE, APP_OLD_TESTS: phần nào được dịch (bản chỉ để test)
#include "mpu6500.h"        // IMU
#include "adc.h"            // cảm biến hồng ngoại
#include "pid.h"            // động cơ + encoder + PID vận tốc
#include "solving_maze.h"   // giải mê cung flood fill, chạy liên tục
#include "mode_manager.h"   // dịch vụ còi PB8 / chọn mode / Flash cho HSM
#include "robot_hsm.h"      // HSM: 1 biến trạng thái g_robot.state, ngắt TIM9 = Robot_ISR_2ms_Update (APP_MAZE 1)
#include "motor_char.h"     // bài đo đặc tính động cơ mới + PID vận tốc (Motor_Char_Sequence)
#include "hw_tests.h"       // bài test phần cứng (APP_TESTS, app_config.h): MPU6500_Test, vùng đệm chung
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

I2C_HandleTypeDef hi2c1;
DMA_HandleTypeDef hdma_i2c1_rx;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;
TIM_HandleTypeDef htim9;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
extern USBD_HandleTypeDef hUsbDeviceFS;   // khai báo trong usb_device.c
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM5_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM9_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
// Hàm gửi dữ liệu qua CDC
// Không bao giờ treo chương trình khi chưa cắm USB hoặc máy tính chưa mở cổng COM:
//   - chưa cắm USB (chưa enumerate): bỏ qua luôn (pClassData = NULL, CDC_Transmit_FS sẽ đọc rác)
//   - máy tính không đọc: chờ tối đa 20ms rồi bỏ dòng này; các dòng sau bỏ ngay cho tới khi máy tính đọc lại
// Trước đây hàm này chờ vô hạn -> xe chạy pin không cắm USB sẽ đứng im ở lần in đầu tiên
void CDC_Print(const char *str) {
    static uint8_t host_stalled = 0;
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) return;
    uint16_t len = (uint16_t)strlen(str);
    uint32_t start = HAL_GetTick();
    while (CDC_Transmit_FS((uint8_t*)str, len) == USBD_BUSY) {
        if (host_stalled || HAL_GetTick() - start > 20) {
            host_stalled = 1;
            return;
        }
    }
    host_stalled = 0;
}
// Chờ tới khi máy tính thật sự đọc dữ liệu USB (đã cắm cáp VÀ mở cổng COM trong phần mềm terminal):
// gửi 1 dòng trống, máy tính đọc xong trong 100ms nghĩa là cổng đã mở. Gọi ở luồng chính, không gọi trong ngắt.
void CDC_WaitHost(void)
{
    while (1) {
        if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED &&
            CDC_Transmit_FS((uint8_t*)"\r\n", 2) == USBD_OK) {
            USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef*)hUsbDeviceFS.pClassData;
            uint32_t start = HAL_GetTick();
            while (HAL_GetTick() - start < 100) {
                if (hcdc->TxState == 0) return;
            }
        }
        HAL_Delay(200);
    }
}
// Gửi khối dữ liệu lớn qua USB CDC KHÔNG mất dòng (khác CDC_Print: bỏ dòng khi máy tính đọc chậm 20ms):
// chờ gói trước gửi xong (TxState = 0) rồi mới chép vào bộ đệm riêng (CDC_Transmit_FS gửi trễ, không chép dữ liệu)
// và gửi. Trả 1 = đã gửi, 0 = hết timeout_ms (máy tính đóng cổng / rút cáp). Chỉ gọi ở luồng chính
uint8_t CDC_WriteWait(const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
    static uint8_t tx[512];
    if (len > sizeof(tx)) len = sizeof(tx);
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED || hUsbDeviceFS.pClassData == NULL) return 0;
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef*)hUsbDeviceFS.pClassData;
    uint32_t start = HAL_GetTick();
    while (hcdc->TxState != 0) {
        if (HAL_GetTick() - start > timeout_ms) return 0;
    }
    memcpy(tx, data, len);
    while (CDC_Transmit_FS(tx, len) == USBD_BUSY) {
        if (HAL_GetTick() - start > timeout_ms) return 0;
    }
    return 1;
}
// Gửi chuỗi qua USART1 (PA15 TX -> HC-05), kiểu chờ: ~87us/byte ở 115200 (dòng 70 ký tự ~6ms).
// HC-05 chưa kết nối vẫn nhận rồi bỏ -> không treo. Chỉ gọi ở luồng chính, KHÔNG gọi trong ngắt.
// HC-05 mặc định 9600 baud: phải đổi sang 115200 (lệnh AT+UART=115200,0,0) cho khớp, không thì ra ký tự rác.
void UART_Print(const char *str)
{
    uint16_t len = (uint16_t)strlen(str);
    // Thời gian chờ theo độ dài + baud (10 bit/byte) + dư 20ms: ở 9600 baud 1 dòng 100 ký tự mất ~104ms,
    // chờ cố định 100ms thì bị cắt mất cuối dòng
    uint32_t timeout_ms = (uint32_t)len * 10000U / huart1.Init.BaudRate + 20U;
    HAL_UART_Transmit(&huart1, (uint8_t *)str, len, timeout_ms);
}
// Chờ nhận 1 ký tự bất kỳ qua USART1 (gửi từ app Bluetooth). In lời nhắc mỗi 2s để máy vừa kết nối cũng thấy.
void UART_WaitStart(const char *prompt)
{
    uint8_t c;
    __HAL_UART_CLEAR_OREFLAG(&huart1);    // Đọc SR + DR: bỏ ký tự cũ còn kẹt và cờ tràn
    while (1) {
        UART_Print(prompt);
        if (HAL_UART_Receive(&huart1, &c, 1, 2000) == HAL_OK) return;
    }
}
// Đọc 1 ký tự USART1 KHÔNG CHỜ: -1 = chưa có. Đọc SR (cờ) rồi DR -> xóa cả RXNE lẫn cờ tràn ORE
// (ký tự đến lúc không ai đọc, vd đang chạy mê cung, thì chỉ giữ ký tự cuối)
int UART_TryRead(void)
{
    if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE) || __HAL_UART_GET_FLAG(&huart1, UART_FLAG_ORE)) {
        return (int)(huart1.Instance->DR & 0xFFU);
    }
    return -1;
}
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM5_Init();
  MX_TIM4_Init();
  MX_TIM9_Init();
  MX_USB_DEVICE_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  // 1. Cảm biến hồng ngoại: ADC quét 4 kênh bằng DMA, TIM4 CC4 kích ~5kHz (adc.c)
  ADC_IR_Start();
  // 2. Động cơ: PWM TIM1/TIM5 + encoder TIM2/TIM3, động cơ ở trạng thái phanh (pid.c)
  Motor_Init();
  // 2b. Phân cấp ưu tiên ngắt NVIC (14/12/2026, đặt trong USER CODE để CubeMX không ghi đè):
  //   - SysTick = 0: luôn ngắt chồng được TIM9 -> triệt deadlock HAL_GetTick() nếu bus I2C kẹt trong MPU6500_Tick().
  //   - TIM9 + DMA1_Stream0 + I2C1_EV + I2C1_ER = cùng mức 1: không chen ngang nhau (bảo toàn yaw_angle, imu_ticks,
  //     robot_lifted dùng chung giữa TIM9 và callback I2C).
  //   - OTG_FS (USB) = 3: không gây jitter cho vòng điều khiển 500 Hz khi cắm cáp USB.
  HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);
  HAL_NVIC_SetPriority(TIM1_BRK_TIM9_IRQn, 1, 0);
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 1, 0);
  HAL_NVIC_SetPriority(I2C1_EV_IRQn, 1, 0);
  HAL_NVIC_SetPriority(I2C1_ER_IRQn, 1, 0);
  HAL_NVIC_SetPriority(OTG_FS_IRQn, 3, 0);
#if APP_MAZE
  // 3a. HSM: dữ liệu trung tâm g_robot (trạng thái đầu ST_BOOT_HW_CHECK, động cơ khóa) trước khi bật ngắt
  Robot_FSM_Init();
#endif
  // 3. Bật ngắt TIM9 500Hz SAU CÙNG: nhịp 2ms chạy vòng vận tốc + đọc IMU,
  //    lúc này PWM, encoder đã sẵn sàng (IMU tự chờ imu_ready mới đọc)
  HAL_TIM_Base_Start_IT(&htim9);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  // INIT CÁC GPIO
  // Bật LED phát hồng ngoại (adc.c), chờ cho led bật hoàn toàn.
  ADC_IR_EmittersOn();
  HAL_Delay(300);
  //
// KHỞI ĐÔNG MPU LỖI NẾU LED KO SÁNG
#if !APP_MAZE
  // Bản test: khởi tạo + hiệu chỉnh gyro (~1.2s, để xe đứng yên), xong mới cho ngắt TIM9 đọc IMU bằng DMA (mpu6500.c).
  // Bản đầy đủ: HSM làm ở ST_BOOT_IMU_CALIB (Robot_MainExecute)
  if (MPU6500_Setup() == HAL_OK) {
	  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, 1);
    	      } else {
    	    	  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, 0);
    	      }
#endif
  // Ví dụ chạy PID vận tốc (mm/s, dương = chạy tới):
  // Motor_SetSpeed(300.0f, 300.0f);   // tăng tốc dần lên 300 mm/s
  // Motor_SetSpeed(0.0f, 0.0f);       // giảm tốc dần rồi dừng
  // Motor_Stop();                     // dừng ngay, tắt PID
  //print_LED();
  // PID_Test(1);
  // gọi print_SpeedPID() trong while(1) để xem đáp ứng
  // PID_Test(0);                      // chạy bài test PID rồi in báo cáo (bỏ 2 dòng trong while(1))
  // PID_Test(1);                      // như trên, in thêm dữ liệu thô từng 2ms để vẽ đồ thị
  // PID_Test chạy xong sẽ đứng phanh CHỜ máy tính mở cổng COM rồi mới in, in xong mới chạy lần tiếp theo.
  // Gọi trong while(1) -> lặp lại; muốn chạy đúng 1 lần thì gọi ở đây (trước while) và để while(1) trống.
  // MPU6500_Test(60);                 // đo nhiễu IMU khi tắt PWM / PWM băm xung / bánh quay + 60s theo dõi
                                       // bias gyro theo nhiệt độ (KÊ BÁNH LÊN), xong chờ mở cổng COM rồi in
  // Rectangle_Test(300.0f, 200.0f);   // đi hình chữ nhật 30x20cm quay phải, về chỗ cũ (ĐẶT TRÊN SÀN), xong chờ COM rồi in
  // Straight_Test(500.0f, 250.0f, 0.0f, 1);   // đi thẳng 1 lần 500mm (âm = lùi), 250mm/s, xong chờ COM USB rồi in
//   print_mpu6500();                  // in giá trị MPU sau bộ lọc qua USART1 (HC-05), gọi lặp trong while(1)
  // Move_Straight(180.0f, 250.0f); Turn_Right(90.0f); Turn_Left(90.0f);   // các lệnh lẻ (chờ xong mới chạy lệnh sau)
  // Move_Straight(0.0f, 0.0f);       // tốc độ 0: ĐỨNG GIỮ HƯỚNG, trả về ngay, xoay tay thì xe tự quay về
                                       // (giữ tới lệnh chuyển động khác; while(1) vẫn chạy, vd in print_mpu6500)
  // GIẢI MÊ CUNG: do mode_manager.c điều khiển (trước đây gọi trực tiếp:
  //   Maze_Init(); while (Maze_Step() != MAZE_STATE_FINISHED && Maze_GetState() != MAZE_STATE_ERROR) {} Maze_SendMap();)
  // Đặt xe ở TÂM ô xuất phát, mũi hướng Bắc (ra lối mở). Che mắt IR trái N lần (mỗi lần còi kêu 1 tiếng), hết còi 3s
  // không che = chạy MODE N: 1 dò tiếp map cũ trong Flash, 2 chạy nhanh + quay về, 3 dò map mới (1 tiếng bíp dài).
  // MODE 1 khi Flash trống, MODE 2 khi Flash trống / map chưa có đường tới đích: 3 bíp lỗi, xe không chạy.
  // Bản đồ lưu Flash sector 7 (còn sau khi tắt nguồn) và gửi qua HC-05 cho maze/maze_viewer.py khi xong mỗi lượt và
  // mỗi khi máy tính gửi 1 ký tự lúc xe đứng chờ.
  // Bản đầy đủ (app_config.h APP_MAZE 1): HSM (robot_hsm.c) điều khiển toàn bộ: khởi động, chọn mode, giải mê cung,
  // tạm dừng, lỗi. Luồng chính chỉ gọi Robot_MainExecute() trong while(1)
  // ĐO ĐỘNG CƠ MỚI (motor_char.h): các bài được bật chạy nối tiếp, mỗi bài chờ 5s chuẩn bị, còi 0.3s lúc bắt đầu /
  // kết thúc, chỉ ghi RAM. Xong thì dừng động cơ, chờ máy tính mở cổng COM USB rồi in CSV (tools/motor_char_report.py).
  // Chọn bài: CHAR_RUN_STAND (bài 1-3, xe trên GIÁ KÊ), CHAR_RUN_FLOOR (bài 4-5, TRÊN SÀN), CHAR_RUN_ALL (1-5: bật
  // nguồn trên giá kê, bê xuống sàn trong lúc chờ trước bài 4), hoặc ghép từng bài: CHAR_RUN_SWEEP | CHAR_RUN_PID ...
  // Motor_Char_Sequence(CHAR_RUN_FLOOR);   // (đổi lại: bỏ 2 dòng Straight_Test, bật dòng này + Motor_Char_Poll)
  // TEST ĐI THẲNG TỐC ĐỘ CAO (pid.h): 3 lần 2 m, trần 800 / 1200 / 1600 mm/s, TRÊN SÀN TRỐNG dài >= 2.5 m. Mỗi lần
  // chờ 5s (đặt xe ở vạch), còi 0.3s, chạy, còi, tự lùi về vạch. Xong chờ máy tính mở cổng COM USB rồi in CSV
  // (python tools/motor_char_report.py)
  // Straight_Test(2000.0f, 800.0f, 400.0f, 3);   // (+ Straight_Test_Poll trong while)
  // ĐO ĐỘ BÁM + ĐỘ CHÍNH XÁC CUA CONG (pid.h): sàn trống ~1 x 1 m. Bật nguồn, chờ 5s: quay tại chỗ trái / phải, 6 vòng
  // tròn R 90mm gia tốc ngang 0.15 -> 0.66 g (xe gần như đứng 1 chỗ). Rồi 2 tiếng bíp: đặt xe ĐUÔI ÁP TƯỜNG (trước mặt
  // trống ~3 x 3 ô mỗi bên), che mắt IR trái -> tiến 30mm, lùi chạm tường làm mốc -> 5 LẦN: chạy 1 vòng hình vuông 2 ô
  // (4 cua nối, cua TRÁI) -> về chỗ cũ đọc thông số -> lùi chạm tường căn, đọc lại -> lần sau. Che mắt trái lần nữa: làm
  // lại với cua PHẢI. 3 tiếng bíp = lần đó hỏng (xe không còn ở tường): đặt lại xe đuôi áp tường rồi che mắt.
  // Xong chờ máy tính mở cổng COM USB (python tools/motor_char_report.py).
  // Tham số: (chiều 0 = trái rồi phải, cạnh 2 ô, số mức đo độ bám, số vòng). Đo độ bám riêng (sàn trống, KHÔNG sát tường):
  // Curve_Test(0, 2, 6, 0). Ở đây chỉ chạy phần đo độ chính xác (đuôi áp tường ngay khi bật nguồn):
  // Curve_Test(0, 2, 0, 5);
  // ĐO SAI SỐ MPU6500 VỚI 1 TƯỜNG (pid.h): đuôi xe áp tường, trước mặt trống ~0.4 m. 2 tiếng bíp, che mắt IR trái ->
  // lùi chạm tường làm mốc -> đứng yên 10s -> 3 lần x (180 / 360 / 540 độ/s) x (trái / phải): ra 70mm, quay đúng 1 vòng,
  // về, lùi chạm tường đo gyro sai bao nhiêu. ~2 phút. Xong chờ máy tính mở cổng COM USB (tools/motor_char_report.py)
  // Gyro_Wall_Test(3);
  // LÙI CHẠM TƯỜNG SAU (pid.h, Back_Align): đặt xe ở TÂM 1 ô, tường SAU lưng, mũi ra lối mở. 2 tiếng bíp, che mắt IR trái
  // để chạy mỗi lần (có thể xoay / dời xe bằng tay trước). 6 lần: thường, giả lệch gyro +4 độ, giả lệch vị trí 15 mm, ...
  // Xong chờ máy tính mở cổng COM USB (python tools/motor_char_report.py). Dùng trong code: Back_Align() (chặn) hoặc
  // Back_Align_Begin() + Back_Align_Poll() (không chặn); mê cung: MAZE_BACK_ALIGN_ON_UTURN (solving_maze.h)
 // Back_Align_Test(6);

  while (1)
  {
#if APP_MAZE && !APP_TESTS
	  Robot_MainExecute();                // Cấu hình Maze_Run (app_config.h): HSM, không chặn, KHÔNG thêm HAL_Delay
#else
	 // IR_Settle_Test(0, 0, 0);    // mặc định: quét 0..300 us, bước 5 us, 32 lần/điểm, mất ~15 s
	////  Maze_FullExplore_Loop_Test(0.0f);  // 0 = mặc định 800 mm/s (vào/ra cua 400 mm/s, 15 lần rẽ áp tường như MODE 1)
	//  Wall_Scan_4Cells_Test(300.0f);    // Đi 4 ô (720 mm) dùng PID MODE 2 (MPROF_RUN, đổi số tốc độ tùy ý)
	// Max_Accel_Brake_Test();            // 5 ô tăng tốc lên 4 m/s (900 mm) + 3 ô phanh về 0 (540 mm), PID MODE 2 + MPU6500
	  // print_mpu6500();
	  // Test lần lượt từng cung (đổi type / dir / scale theo từng bài)
	//  Curve7_Single_Test(CURVE_SD45,  1, 0.5f);   // Trái 45°, 50% tốc độ MPROF_BASE
	  // Curve7_Single_Test(CURVE_SD45,  1, 0.75f);
	  // Curve7_Single_Test(CURVE_DS45,  1, 0.5f);
	  // Curve7_Single_Test(CURVE_DD90,  1, 0.5f);
	  // Curve7_Single_Test(CURVE_SD135, 1, 0.5f);
	  // Curve7_Single_Test(CURVE_DS135, 1, 0.5f);
	  // Curve7_Single_Test(CURVE_SS180, 1, 0.5f);
	  // 1. Test chuỗi SD45 -> DIAG(4) -> DS45 ở 500 -> 800 -> 1200 mm/s:
	//  Diag_Zigzag_Test(4, 500.0f, 0);
	  // Diag_Zigzag_Test(4, 800.0f, 0);
	  // Diag_Zigzag_Test(4, 1200.0f, 0);

	  // 2. Sau khi đạt 5/5 lượt sạch, bật with_dd90 = 1 (SD45 -> DIAG -> DD90 -> DIAG -> DS45):
	  // Diag_Zigzag_Test(2, 600.0f, 1);
	  // Diag_Zigzag_Test(2, 900.0f, 1);
	  // Straight_Test(2000.0f, 800.0f, 400.0f, 3);   // (để ở đây: xe chạy thẳng 2 m lặp lại ngay sau bài cua!)
	//  print_LED();
//	   PID_Test(1);
	  // Motor_Char_Poll();               // Máy tính gửi 1 ký tự qua USB -> in lại CSV (motor_char)
	  // Curve_Test_Poll();               // (khi chạy bài test) máy tính gửi 1 ký tự qua USB -> in lại CSV
	 // print_SpeedPID();


		  // ===== THU CUA CONG: 1 vong hinh vuong moi lan nhan phim (HC-05) =====
//		  UART_WaitStart("Dat xe o tam o giua canh, nhan phim de chay vong vuong\r\n");
//		  HAL_Delay(1000);                         // bo tay ra, xe nam yen
//		  Motion_Begin();                          // do lai gyro, lay huong + vi tri hien tai lam goc
//		  const int laps = 1;                      // so vong lien tiep (tang len de thay sai so cong don)
//		  float h0 = Robot_Heading();
//		  uint8_t ok = 1;
//		  for (int k = 0; k < 4 * laps && ok; k++) {
//			  if (!Smooth_Turn_Left_90()) ok = 0;  // Smooth_Turn_Right_90(): di chieu kim dong ho
//			  while (ok && Motion_Status() == MOTION_STATUS_RUNNING) { }
//			  if (Motion_Status() != MOTION_STATUS_DONE) ok = 0;
//		  }
//		  char buf[140];
//		  snprintf(buf, sizeof(buf), "Vong vuong: %s | xe tu tinh: lech vi tri %.1f mm (x %+.1f y %+.1f), lech huong %+.2f do\r\n",
//		           ok ? "XONG" : "DUNG GIUA CHUNG", sqrtf(odo_x_mm * odo_x_mm + odo_y_mm * odo_y_mm),
//		           odo_x_mm, odo_y_mm, Robot_Heading() - h0 - 360.0f * laps);   // cua phai: + 360 * laps
//		  UART_Print(buf);
//
//	  Move_Straight(1000.0f, 500.0f);
//	  print_LED();
	 
	  // 2s để bỏ tay ra, xe nằm yên trên sàn
#endif /* APP_MAZE && !APP_TESTS */



    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 15;
  RCC_OscInitStruct.PLL.PLLN = 144;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 5;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T4_CC4;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 4;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_144CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = 2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = 3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_7;
  sConfig.Rank = 4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 300000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 2999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 5;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 5;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 5;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 12000;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_OC4REF;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 2000;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 0;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 2999;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */
  HAL_TIM_MspPostInit(&htim5);

}

/**
  * @brief TIM9 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM9_Init(void)
{

  /* USER CODE BEGIN TIM9_Init 0 */

  /* USER CODE END TIM9_Init 0 */

  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM9_Init 1 */

  /* USER CODE END TIM9_Init 1 */
  htim9.Instance = TIM9;
  htim9.Init.Prescaler = 1;
  htim9.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim9.Init.Period = 60000;
  htim9.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim9.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim9) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim9, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM9_Init 2 */

  /* USER CODE END TIM9_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14|GPIO_PIN_15|GPIO_PIN_8, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10, GPIO_PIN_RESET);

  /*Configure GPIO pin : PB12 */
  GPIO_InitStruct.Pin = GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PB14 PB15 PB8 */
  GPIO_InitStruct.Pin = GPIO_PIN_14|GPIO_PIN_15|GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PA8 PA9 PA10 */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim)
{
    // Cú pháp đúng: TIM9 (không có &htim)
    if (htim->Instance == TIM9)
    {
        // Nhịp điều khiển 2ms (ngắt TIM1_BRK_TIM9). Chỉ gọi hàm không chặn, không in USB ở đây.
#if APP_MAZE
#if APP_TESTS
        if (test_override_isr != 0U) {
            // Bài test độc lập (Motor_Char_Sequence / Straight_Test / Curve_Test...) tạm mượn ngắt TIM9
            Motor_Speed_Tick();
#if APP_TEST_MOTOR_CHAR
            Motor_Char_Tick();
#endif
            MPU6500_Tick();
        } else
#endif /* APP_TESTS */
        {
            // HSM (robot_hsm.c), đúng 4 bước: cảm biến + cờ lỗi -> bộ phân xử (người ghi duy nhất g_robot.state)
            // -> động cơ theo vỏ bọc trạng thái -> DMA đọc IMU
            Robot_ISR_2ms_Update();
        }
#else
        // Bản test: 1. Đọc encoder + PID vận tốc động cơ (pid.c, API chặn cũ cho các bài test)
        Motor_Speed_Tick();
#if APP_TEST_MOTOR_CHAR
        // 1b. Bài đo động cơ (motor_char.c): chạy chương trình đo + ghi log, không làm gì khi không đo
        Motor_Char_Tick();
#endif
        // 2. Ra lệnh đọc IMU bằng DMA; đọc xong HAL gọi HAL_I2C_MemRxCpltCallback (mpu6500.c)
        MPU6500_Tick();
#endif
    }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
