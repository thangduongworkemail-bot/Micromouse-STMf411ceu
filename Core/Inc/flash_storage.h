/**
  ******************************************************************************
  * @file    flash_storage.h
  * @brief   Lưu bản đồ mê cung vào Flash nội, SECTOR 7 (0x0806 0000 - 0x0807 FFFF, 128 KB) - còn sau khi tắt nguồn
  *
  * Linker (STM32F411CEUX_FLASH.ld) chỉ cho chương trình dùng sector 0-6 (384K) -> nạp code không xóa bản đồ.
  * Thao tác ghi: Unlock -> (Erase sector 7 nếu cần) -> Program từng word 32 bit -> Lock -> đọc lại so sánh.
  *
  * GHI NỐI TIẾP (wear leveling): sector chứa nhiều bản ghi FlashMapData liên tiếp. Mỗi lần lưu ghi bản mới vào ô trống
  * kế tiếp (sequence + 1), CHỈ XÓA sector khi đã đầy (~468 lần lưu mới xóa 1 lần). Đọc = bản hợp lệ có sequence lớn nhất.
  *   - Tuổi thọ: Flash chịu ~10 000 lần xóa / sector -> thực tế không bao giờ hết
  *   - Mất điện giữa lúc ghi: bản đang ghi sai checksum -> bỏ qua, vẫn còn bản trước (xóa-rồi-ghi thì mất cả 2)
  *   - Xóa sector mất ~1-2 s: hiếm khi xảy ra (chỉ khi đầy / Flash_EraseMap)
  *   FLASH_ERASE_EVERY_SAVE = 1: xóa sector trước MỌI lần ghi (đúng trình tự Unlock-Erase-Write-Lock, mỗi lần lưu ~1-2 s)
  *
  * CHỈ GỌI KHI XE ĐỨNG YÊN, ĐỘNG CƠ ĐÃ PHANH: STM32F411 chỉ có 1 bank Flash, lúc xóa / ghi CPU không đọc được lệnh từ
  * Flash -> mọi ngắt (PID 2ms, IMU, SysTick) bị hoãn tới khi xong (ghi 1 bản ~ vài ms, xóa sector ~1-2 s), timer PWM
  * vẫn xuất mức cũ. Chỉ gọi từ luồng chính (không gọi trong ngắt).
  ******************************************************************************
  */
#ifndef FLASH_STORAGE_H
#define FLASH_STORAGE_H

#include <stdint.h>
#include <stdbool.h>
#include "solving_maze.h"           /* MAZE_CELLS */

/* ===== VÙNG NHỚ ===== */
#define FLASH_MAP_SECTOR          7U            /* = FLASH_SECTOR_7 (HAL) */
#ifndef FLASH_MAP_ADDR
#define FLASH_MAP_ADDR            0x08060000UL  /* Địa chỉ bắt đầu sector 7 của STM32F411 */
#endif
#define FLASH_MAP_BYTES           (128UL * 1024UL)
#define FLASH_MAP_MAGIC           0xA5A5B6B6UL  /* Có bản đồ hợp lệ (Flash trống đọc ra 0xFFFFFFFF) */
#define FLASH_MAP_VERSION         4U            /* Đổi cấu trúc FlashMapData thì tăng. 2 (01/12/2026): thêm mốc LED giữa ô.
                                                   4 (12/12/2026): thêm mốc không tường mắt bên + mốc 2 mắt trước ở tâm ô
                                                   (pid.h FCAL_*). Bỏ qua số 3: 1 bản v3 296 byte cũ (mốc mắt trước, đã
                                                   mất, khác bố cục) có thể còn trong Flash -> không đọc nhầm.
                                                   Bản ghi v2 (288 byte) / v1 (280 byte) vẫn ĐỌC được (Flash_LoadMap, thiếu
                                                   phần mới); lần GHI đầu tiên lên sector còn dữ liệu cũ thì xóa sector rồi
                                                   ghi bản mới (bản đồ hiện tại nằm trong bản ghi mới, chỉ mất lịch sử cũ) */
#define FLASH_MAP_V1_BYTES        280U          /* Kích thước bản ghi v1 (đến hết 'reserved' + checksum) */
#define FLASH_MAP_V2_BYTES        288U          /* Kích thước bản ghi v2 (đến hết led_raw_r + checksum) */
#ifndef FLASH_ERASE_EVERY_SAVE
#define FLASH_ERASE_EVERY_SAVE    0             /* 1: xóa sector trước mỗi lần ghi (chậm, mòn Flash nhanh hơn) */
#endif

/* Lý do lưu (FlashMapData.reason) */
#define FLASH_SAVE_NEW            0U            /* MODE 3 bắt đầu: bản đồ trống (đè bản đồ mê cung cũ) */
#define FLASH_SAVE_GOAL           1U            /* Đang dò map, chạm đích */
#define FLASH_SAVE_EXPLORED       2U            /* Dò map xong: về lại xuất phát, đường ngắn nhất đã chắc chắn */
#define FLASH_SAVE_LIFTED         3U            /* Bị nhấc xe giữa chừng */
#define FLASH_SAVE_ERROR          4U            /* Lỗi: kẹt bánh, lệch hướng, quá giờ, không có đường */

/* Cờ (FlashMapData.flags), tính lúc lưu */
#define FLASH_MAP_HAS_PATH        0x01U         /* Đã có đường xuất phát -> đích chỉ qua cạnh đã biết (chạy MODE 2 được) */
#define FLASH_MAP_EXPLORED        0x02U         /* Đường đó đã chắc chắn ngắn nhất (dò xong) */
#define FLASH_MAP_LEDCAL          0x04U         /* led_ctr_* hợp lệ: mốc LED giữa ô đo lúc bắt đầu MODE 3 (01/12/2026) */
#define FLASH_MAP_OPEN_L          0x08U         /* v4: led_open_l hợp lệ (không còn dùng từ 12/12/2026) */
#define FLASH_MAP_OPEN_R          0x10U         /* v4: led_open_r hợp lệ */
#define FLASH_MAP_FRONTCAL        0x20U         /* v4: front_ctr_fl / front_ctr_fr hợp lệ (2 mắt trước ở tâm ô nhìn vách) */

/* Bản ghi lưu trong Flash. Kích thước bội số 4 (ghi theo word 32 bit) */
typedef struct
{
    uint32_t magic_word;                        /* FLASH_MAP_MAGIC */
    uint16_t version;                           /* FLASH_MAP_VERSION */
    uint16_t record_size;                       /* sizeof(FlashMapData) */
    uint32_t sequence;                          /* Số thứ tự lần lưu: lớn nhất = mới nhất */
    uint8_t  maze_map[MAZE_CELLS];              /* Bản đồ (byte ô x*16+y: bit 0..3 tường N E S W, 4..7 đã biết) */
    uint8_t  last_x;                            /* Ô cuối cùng của xe trước khi lưu (trạng thái dang dở) */
    uint8_t  last_y;
    uint8_t  last_heading;                      /* 0 Bắc 1 Đông 2 Nam 3 Tây */
    uint8_t  phase;                             /* MazePhase lúc lưu */
    uint8_t  rounds;                            /* Số vòng khám phá đã chạy */
    uint8_t  reason;                            /* FLASH_SAVE_* */
    uint8_t  flags;                             /* FLASH_MAP_* */
    uint8_t  reserved;
    /* v2 (01/12/2026): MỐC LED GIỮA Ô, đo lúc bắt đầu MODE 3 ở ô xuất phát (2 bên có vách), chỉ MODE 3 đổi. MODE 1 / 2
     * dùng lại (mode_manager.c MM_LedCal_*). Hợp lệ khi flags có FLASH_MAP_LEDCAL */
    int16_t  led_ctr_l_x10;                     /* Mép thân trái - vách khi xe ở giữa ô (mm x 10, theo mắt bên trái) */
    int16_t  led_ctr_r_x10;                     /* Mép thân phải - vách (mm x 10) */
    uint16_t led_raw_l;                         /* IR trái / phải thô trung bình lúc đo (để đối chiếu print_LED) */
    uint16_t led_raw_r;
    /* v4 (12/12/2026): đo lúc bắt đầu MODE 3 bằng cách quay tại chỗ ở ô xuất phát. Cùng ngày BỎ quay đo -> firmware
     * hiện luôn ghi 0 (không cờ OPEN_* / FRONTCAL) và không đọc; giữ chỗ để bố cục v4 không đổi */
    uint16_t led_open_l;                        /* IR trái thô TB khi bên trái KHÔNG có vách (FLASH_MAP_OPEN_L) */
    uint16_t led_open_r;                        /* IR phải thô TB khi bên phải không có vách (FLASH_MAP_OPEN_R) */
    uint16_t front_ctr_fl;                      /* Mắt trước trái (thang IRFR, IR_FL_Filt) ở tâm ô nhìn vách (FLASH_MAP_FRONTCAL) */
    uint16_t front_ctr_fr;                      /* Mắt trước phải (IR_FR_Filt) ở tâm ô nhìn vách */
    uint32_t checksum;                          /* CRC32 của mọi byte phía trước (phát hiện ghi dở / hỏng) */
} FlashMapData;

typedef enum
{
    FLASH_OK = 0,
    FLASH_EMPTY,                                /* Không có bản ghi hợp lệ (Flash trống / sai magic / sai checksum) */
    FLASH_ERR_ERASE,
    FLASH_ERR_PROGRAM,
    FLASH_ERR_VERIFY                            /* Đọc lại khác dữ liệu vừa ghi */
} FlashResult;

/* ===== API (luồng chính, xe đứng yên + đã phanh) ===== */
FlashResult Flash_LoadMap(FlashMapData *out);   /* Chép bản hợp lệ mới nhất ra out. FLASH_EMPTY nếu không có */
FlashResult Flash_SaveMap(FlashMapData *rec);   /* Điền magic / version / sequence / checksum vào rec rồi ghi */
FlashResult Flash_EraseMap(void);               /* Xóa trắng sector 7 (~1-2 s) */
const char *Flash_ResultName(FlashResult r);    /* Tên kết quả để in */

#endif /* FLASH_STORAGE_H */
