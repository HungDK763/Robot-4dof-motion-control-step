
#ifndef __CLCD_I2C_H
#define __CLCD_I2C_H

#include "main.h"
#include "i2c.h"

/* =========================================================
 * LCD I2C Non-Blocking Driver
 * Sử dụng DMA + TX Queue để truyền I2C hoàn toàn non-blocking.
 * Gọi CLCD_I2C_Process() trong main loop để driver tự xử lý queue.
 * ========================================================= */

/* ----- Protocol defines ----- */
#define CLCD_COMMAND            0x00
#define CLCD_DATA               0x01

#define LCD_EN                  0x04
#define LCD_RW                  0x02
#define LCD_RS                  0x01

/* ----- LCD Commands ----- */
#define LCD_CLEARDISPLAY        0x01
#define LCD_RETURNHOME          0x02
#define LCD_ENTRYMODESET        0x04
#define LCD_DISPLAYCONTROL      0x08
#define LCD_CURSORSHIFT         0x10
#define LCD_FUNCTIONSET         0x20
#define LCD_SETCGRAMADDR        0x40
#define LCD_SETDDRAMADDR        0x80

/* ----- Entry mode flags ----- */
#define LCD_ENTRYRIGHT          0x00
#define LCD_ENTRYLEFT           0x02
#define LCD_ENTRYSHIFTINCREMENT 0x01
#define LCD_ENTRYSHIFTDECREMENT 0x00

/* ----- Display control flags ----- */
#define LCD_DISPLAYON           0x04
#define LCD_DISPLAYOFF          0x00
#define LCD_CURSORON            0x02
#define LCD_CURSOROFF           0x00
#define LCD_BLINKON             0x01
#define LCD_BLINKOFF            0x00

/* ----- Cursor/display shift flags ----- */
#define LCD_DISPLAYMOVE         0x08
#define LCD_CURSORMOVE          0x00
#define LCD_MOVERIGHT           0x04
#define LCD_MOVELEFT            0x00

/* ----- Function set flags ----- */
#define LCD_8BITMODE            0x10
#define LCD_4BITMODE            0x00
#define LCD_2LINE               0x08
#define LCD_1LINE               0x00
#define LCD_5x10DOTS            0x04
#define LCD_5x8DOTS             0x00
#define LCD_BACKLIGHT           0x08
#define LCD_NOBACKLIGHT         0x00

/* ----- Queue config ----- */
/* Mỗi byte LCD cần 4 byte I2C (EN high/low x2 nibble).
 * Queue lưu các "entry" — mỗi entry là 4 byte.
 * Tăng LCD_QUEUE_SIZE nếu cần buffer nhiều hơn. */
#define LCD_QUEUE_SIZE          128u    /* số lượng entry tối đa trong queue */

/* ----- DMA transfer state ----- */
typedef enum {
    LCD_DMA_IDLE = 0,
    LCD_DMA_BUSY
} LCD_DMA_State_t;

/* ----- Queue entry: 4 byte I2C cho 1 nibble pair ----- */
typedef struct {
    uint8_t buf[4];
} LCD_QueueEntry_t;

/* ----- Main LCD handle ----- */
typedef struct {
    I2C_HandleTypeDef *I2C;
    uint8_t  ADDRESS;
    uint8_t  COLUMS;
    uint8_t  ROWS;
    uint8_t  ENTRYMODE;
    uint8_t  DISPLAYCTRL;
    uint8_t  CURSORSHIFT;
    uint8_t  FUNCTIONSET;
    uint8_t  BACKLIGHT;

    /* Queue */
    LCD_QueueEntry_t  queue[LCD_QUEUE_SIZE];
    volatile uint16_t q_head;           /* index để đọc (ISR/DMA consume) */
    volatile uint16_t q_tail;           /* index để ghi (producer)         */
    volatile uint16_t q_count;          /* số entry đang chờ               */

    /* DMA buffer: luôn giữ entry hiện tại đang truyền */
    uint8_t  dma_buf[4];

    /* Trạng thái DMA */
    volatile LCD_DMA_State_t dma_state;

    /* Init phase flag — dùng blocking khi init */
    uint8_t  init_done;
} CLCD_I2C_Name;


/* =========================================================
 *  Public API  (tên hàm không thay đổi)
 * ========================================================= */

/**
 * @brief  Khởi tạo LCD — blocking (chỉ gọi 1 lần khi startup).
 */
void CLCD_I2C_Init(CLCD_I2C_Name *LCD, I2C_HandleTypeDef *hi2c_CLCD,
                   uint8_t Address, uint8_t Colums, uint8_t Rows);

/**
 * @brief  Đặt cursor tới vị trí (Xpos, Ypos) — non-blocking, vào queue.
 */
void CLCD_I2C_SetCursor(CLCD_I2C_Name *LCD, uint8_t Xpos, uint8_t Ypos);

/**
 * @brief  Ghi 1 ký tự — non-blocking, vào queue.
 */
void CLCD_I2C_WriteChar(CLCD_I2C_Name *LCD, char character);

/**
 * @brief  Ghi chuỗi — non-blocking, toàn bộ chuỗi được đẩy vào queue.
 */
void CLCD_I2C_WriteString(CLCD_I2C_Name *LCD, char *String);

/**
 * @brief  Xóa màn hình — non-blocking, vào queue.
 */
void CLCD_I2C_Clear(CLCD_I2C_Name *LCD);

/**
 * @brief  Về đầu dòng — non-blocking, vào queue.
 */
void CLCD_I2C_ReturnHome(CLCD_I2C_Name *LCD);

void CLCD_I2C_CursorOn(CLCD_I2C_Name *LCD);
void CLCD_I2C_CursorOff(CLCD_I2C_Name *LCD);
void CLCD_I2C_BlinkOn(CLCD_I2C_Name *LCD);
void CLCD_I2C_BlinkOff(CLCD_I2C_Name *LCD);

/* ----- Legacy stubs (giữ tên cũ để tương thích) ----- */
void I2C_LCD_setCursor(uint8_t col, uint8_t row);
void I2C_LCD_SendString(char *str);

/* =========================================================
 *  Driver process — GỌI TRONG MAIN LOOP
 * ========================================================= */
/**
 * @brief  Kiểm tra queue và kick DMA nếu bus rảnh.
 *         Phải được gọi liên tục trong while(1).
 */
void CLCD_I2C_Process(CLCD_I2C_Name *LCD);

/**
 * @brief  Callback — gọi trong HAL_I2C_MasterTxCpltCallback.
 *         Báo cho driver biết DMA đã xong, có thể gửi entry tiếp theo.
 */
void CLCD_I2C_DMA_TxCpltCallback(CLCD_I2C_Name *LCD);

/**
 * @brief  Trả về 1 nếu queue đang rỗng và DMA idle (tất cả đã gửi xong).
 */
uint8_t CLCD_I2C_IsIdle(CLCD_I2C_Name *LCD);

#endif /* __CLCD_I2C_H */

//#ifndef __CLCD_I2C_H
//#define __CLCD_I2C_H
//
//#include "main.h"
//#include "i2c.h"
//
//#define CLCD_COMMAND 	0x00
//#define CLCD_DATA 		0x01
//
//#define LCD_EN 0x04  // Enable bit
//#define LCD_RW 0x02  // Read/Write bit
//#define LCD_RS 0x01  // Register select bit
//
//#define CLCD_COMMAND 			0x00
//#define CLCD_DATA 				0x01
//
//// commands
//#define LCD_CLEARDISPLAY 		0x01
//#define LCD_RETURNHOME 			0x02
//
//#define LCD_ENTRYMODESET 		0x04
//#define LCD_DISPLAYCONTROL 		0x08
//#define LCD_CURSORSHIFT 		0x10
//#define LCD_FUNCTIONSET 		0x20
//#define LCD_SETCGRAMADDR 		0x40
//#define LCD_SETDDRAMADDR	 	0x80
//
//// flags for display entry mode
//#define LCD_ENTRYRIGHT 			0x00
//#define LCD_ENTRYLEFT 			0x02
//#define LCD_ENTRYSHIFTINCREMENT 0x01
//#define LCD_ENTRYSHIFTDECREMENT 0x00
//
//// flags for display on/off control
//#define LCD_DISPLAYON 			0x04
//#define LCD_DISPLAYOFF 			0x00
//#define LCD_CURSORON 			0x02
//#define LCD_CURSOROFF 			0x00
//#define LCD_BLINKON 			0x01
//#define LCD_BLINKOFF 			0x00
//
//// flags for display/cursor shift
//#define LCD_DISPLAYMOVE 		0x08
//#define LCD_CURSORMOVE 			0x00
//#define LCD_MOVERIGHT 			0x04
//#define LCD_MOVELEFT 			0x00
//
//// flags for function set
//#define LCD_8BITMODE 			0x10
//#define LCD_4BITMODE 			0x00
//#define LCD_2LINE 				0x08
//#define LCD_1LINE 				0x00
//#define LCD_5x10DOTS 			0x04
//#define LCD_5x8DOTS 			0x00
//#define LCD_BACKLIGHT 			0x08
//#define LCD_NOBACKLIGHT 		0x00
//typedef struct
//{
//	I2C_HandleTypeDef* I2C;
//	uint8_t ADDRESS;
//	uint8_t COLUMS;
//	uint8_t ROWS;
//	uint8_t ENTRYMODE;
//	uint8_t DISPLAYCTRL;
//	uint8_t CURSORSHIFT;
//	uint8_t FUNCTIONSET;
//	uint8_t BACKLIGHT;
//}CLCD_I2C_Name;
//void CLCD_I2C_Init(CLCD_I2C_Name* LCD, I2C_HandleTypeDef* hi2c_CLCD, uint8_t Address, uint8_t Colums, uint8_t Rows);
//void CLCD_I2C_SetCursor(CLCD_I2C_Name* LCD, uint8_t Xpos, uint8_t YPos);
//void CLCD_I2C_WriteChar(CLCD_I2C_Name* LCD, char character);
//void CLCD_I2C_WriteString(CLCD_I2C_Name* LCD, char *String);
//void CLCD_I2C_Clear(CLCD_I2C_Name* LCD);
//void CLCD_I2C_ReturnHome(CLCD_I2C_Name* LCD);
//void CLCD_I2C_CursorOn(CLCD_I2C_Name* LCD);
//void CLCD_I2C_CursorOff(CLCD_I2C_Name* LCD);
//void CLCD_I2C_BlinkOn(CLCD_I2C_Name* LCD);
//void CLCD_I2C_BlinkOff(CLCD_I2C_Name* LCD);
//void I2C_LCD_setCursor(uint8_t col, uint8_t row);
//void I2C_LCD_SendString(char *str);
//
//
//
//#endif
