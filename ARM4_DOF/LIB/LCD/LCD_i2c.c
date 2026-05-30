/* =========================================================
 * LCD_i2c.c — Non-Blocking I2C LCD Driver
 *
 * Cơ chế hoạt động:
 *   1. Mỗi lần ghi byte (command/data) → pack thành 4 byte I2C
 *      (2 nibble, mỗi nibble có EN high rồi EN low) → đẩy vào circular queue.
 *   2. CLCD_I2C_Process() trong main loop: nếu DMA idle và queue có data
 *      → copy entry ra dma_buf → gọi HAL_I2C_Master_Transmit_DMA.
 *   3. Khi DMA xong → HAL_I2C_MasterTxCpltCallback → CLCD_I2C_DMA_TxCpltCallback
 *      → set state = IDLE → Process() tự kick entry tiếp theo.
 *
 * ⚠️  Yêu cầu: I2C phải được cấu hình với DMA TX trong CubeMX.
 * ========================================================= */

#include "LCD_i2c.h"
#include <string.h>

/* =========================================================
 *  Internal helpers
 * ========================================================= */

/** Đẩy 1 entry (4 byte) vào circular queue. Bỏ qua nếu queue đầy. */
static void Queue_Push(CLCD_I2C_Name *LCD, const uint8_t buf[4])
{
    if (LCD->q_count >= LCD_QUEUE_SIZE) {
        /* Queue đầy — drop. Có thể thêm error counter ở đây nếu cần debug. */
        return;
    }
    memcpy(LCD->queue[LCD->q_tail].buf, buf, 4);
    LCD->q_tail = (LCD->q_tail + 1u) % LCD_QUEUE_SIZE;
    LCD->q_count++;
}

/** Lấy 1 entry ra khỏi queue, copy vào dst. Return 1 nếu có data. */
static uint8_t Queue_Pop(CLCD_I2C_Name *LCD, uint8_t dst[4])
{
    if (LCD->q_count == 0u) return 0u;
    memcpy(dst, LCD->queue[LCD->q_head].buf, 4);
    LCD->q_head = (LCD->q_head + 1u) % LCD_QUEUE_SIZE;
    LCD->q_count--;
    return 1u;
}

/**
 * Pack 1 byte data/command thành 4 byte I2C rồi đẩy vào queue.
 * Non-blocking — chỉ ghi vào RAM.
 */
static void Write_Queue(CLCD_I2C_Name *LCD, uint8_t data, uint8_t mode)
{
    uint8_t hi = data & 0xF0u;
    uint8_t lo = (data << 4u) & 0xF0u;

    if (LCD->BACKLIGHT) {
        hi |= LCD_BACKLIGHT;
        lo |= LCD_BACKLIGHT;
    }

    if (mode == CLCD_DATA) {
        hi |= LCD_RS;
        lo |= LCD_RS;
    }
    /* mode == CLCD_COMMAND: RS = 0, không cần clear vì hi/lo đã 0 ở bit RS */

    uint8_t buf[4];
    buf[0] = hi | LCD_EN;   /* EN high — nibble cao */
    buf[1] = hi;            /* EN low  — nibble cao */
    buf[2] = lo | LCD_EN;   /* EN high — nibble thấp */
    buf[3] = lo;            /* EN low  — nibble thấp */

    Queue_Push(LCD, buf);
}

/**
 * Blocking write — chỉ dùng trong CLCD_I2C_Init trước khi DMA sẵn sàng.
 */
static void Write_Blocking(CLCD_I2C_Name *LCD, uint8_t data, uint8_t mode)
{
    uint8_t hi = data & 0xF0u;
    uint8_t lo = (data << 4u) & 0xF0u;

    if (LCD->BACKLIGHT) {
        hi |= LCD_BACKLIGHT;
        lo |= LCD_BACKLIGHT;
    }
    if (mode == CLCD_DATA) {
        hi |= LCD_RS;
        lo |= LCD_RS;
    }

    uint8_t buf[4];
    buf[0] = hi | LCD_EN;
    buf[1] = hi;
    buf[2] = lo | LCD_EN;
    buf[3] = lo;

    HAL_I2C_Master_Transmit(LCD->I2C, LCD->ADDRESS, buf, 4u, 10u);
}

/* =========================================================
 *  Public API
 * ========================================================= */

void CLCD_I2C_Init(CLCD_I2C_Name *LCD, I2C_HandleTypeDef *hi2c_CLCD,
                   uint8_t Address, uint8_t Colums, uint8_t Rows)
{
    LCD->I2C       = hi2c_CLCD;
    LCD->ADDRESS   = Address;
    LCD->COLUMS    = Colums;
    LCD->ROWS      = Rows;

    LCD->FUNCTIONSET  = LCD_FUNCTIONSET | LCD_4BITMODE | LCD_2LINE | LCD_5x8DOTS;
    LCD->ENTRYMODE    = LCD_ENTRYMODESET | LCD_ENTRYLEFT | LCD_ENTRYSHIFTDECREMENT;
    LCD->DISPLAYCTRL  = LCD_DISPLAYCONTROL | LCD_DISPLAYON | LCD_CURSOROFF | LCD_BLINKOFF;
    LCD->CURSORSHIFT  = LCD_CURSORSHIFT | LCD_CURSORMOVE | LCD_MOVERIGHT;
    LCD->BACKLIGHT    = LCD_BACKLIGHT;

    /* Queue reset */
    LCD->q_head    = 0u;
    LCD->q_tail    = 0u;
    LCD->q_count   = 0u;
    LCD->dma_state = LCD_DMA_IDLE;
    LCD->init_done = 0u;

    /* ----- Init sequence — blocking (LCD cần thời gian power-up) ----- */
    HAL_Delay(50u);
    Write_Blocking(LCD, 0x33u, CLCD_COMMAND);
    Write_Blocking(LCD, 0x33u, CLCD_COMMAND);
    HAL_Delay(5u);
    Write_Blocking(LCD, 0x32u, CLCD_COMMAND);
    HAL_Delay(5u);
    Write_Blocking(LCD, 0x20u, CLCD_COMMAND);
    HAL_Delay(5u);

    Write_Blocking(LCD, LCD->FUNCTIONSET,  CLCD_COMMAND);
    Write_Blocking(LCD, LCD->DISPLAYCTRL,  CLCD_COMMAND);
    Write_Blocking(LCD, LCD->ENTRYMODE,    CLCD_COMMAND);
    Write_Blocking(LCD, LCD_CLEARDISPLAY,  CLCD_COMMAND);
    HAL_Delay(2u);
    Write_Blocking(LCD, LCD_RETURNHOME,    CLCD_COMMAND);
    HAL_Delay(2u);

    LCD->init_done = 1u;
    /* Từ đây tất cả ghi đều qua DMA queue */
}

void CLCD_I2C_SetCursor(CLCD_I2C_Name *LCD, uint8_t Xpos, uint8_t Ypos)
{
    uint8_t addr = 0x00u;

    if (Xpos >= LCD->COLUMS) Xpos = LCD->COLUMS - 1u;
    if (Ypos >= LCD->ROWS)   Ypos = LCD->ROWS   - 1u;

    switch (Ypos) {
        case 0u: addr = 0x00u + Xpos; break;
        case 1u: addr = 0x40u + Xpos; break;
        case 2u: addr = 0x14u + Xpos; break;
        case 3u: addr = 0x54u + Xpos; break;
        default: addr = 0x00u + Xpos; break;
    }

    Write_Queue(LCD, LCD_SETDDRAMADDR | addr, CLCD_COMMAND);
}

void CLCD_I2C_WriteChar(CLCD_I2C_Name *LCD, char character)
{
    Write_Queue(LCD, (uint8_t)character, CLCD_DATA);
}

void CLCD_I2C_WriteString(CLCD_I2C_Name *LCD, char *String)
{
    while (*String) {
        CLCD_I2C_WriteChar(LCD, *String++);
    }
}

void CLCD_I2C_Clear(CLCD_I2C_Name *LCD)
{
    Write_Queue(LCD, LCD_CLEARDISPLAY, CLCD_COMMAND);
}

void CLCD_I2C_ReturnHome(CLCD_I2C_Name *LCD)
{
    Write_Queue(LCD, LCD_RETURNHOME, CLCD_COMMAND);
}

void CLCD_I2C_CursorOn(CLCD_I2C_Name *LCD)
{
    LCD->DISPLAYCTRL |= LCD_CURSORON;
    Write_Queue(LCD, LCD->DISPLAYCTRL, CLCD_COMMAND);
}

void CLCD_I2C_CursorOff(CLCD_I2C_Name *LCD)
{
    LCD->DISPLAYCTRL &= ~LCD_CURSORON;
    Write_Queue(LCD, LCD->DISPLAYCTRL, CLCD_COMMAND);
}

void CLCD_I2C_BlinkOn(CLCD_I2C_Name *LCD)
{
    LCD->DISPLAYCTRL |= LCD_BLINKON;
    Write_Queue(LCD, LCD->DISPLAYCTRL, CLCD_COMMAND);
}

void CLCD_I2C_BlinkOff(CLCD_I2C_Name *LCD)
{
    LCD->DISPLAYCTRL &= ~LCD_BLINKON;
    Write_Queue(LCD, LCD->DISPLAYCTRL, CLCD_COMMAND);
}

/* ----- Legacy stubs ----- */
void I2C_LCD_setCursor(uint8_t col, uint8_t row)  { (void)col; (void)row; }
void I2C_LCD_SendString(char *str)                 { (void)str; }

/* =========================================================
 *  Driver engine — gọi trong main loop
 * ========================================================= */

void CLCD_I2C_Process(CLCD_I2C_Name *LCD)
{
    /* Chỉ kick DMA khi bus rảnh và queue có data */
    if (LCD->dma_state != LCD_DMA_IDLE) return;
    if (LCD->q_count   == 0u)           return;

    if (Queue_Pop(LCD, LCD->dma_buf)) {
        LCD->dma_state = LCD_DMA_BUSY;
        HAL_I2C_Master_Transmit_DMA(LCD->I2C, LCD->ADDRESS, LCD->dma_buf, 4u);
    }
}

void CLCD_I2C_DMA_TxCpltCallback(CLCD_I2C_Name *LCD)
{
    /* Gọi từ HAL_I2C_MasterTxCpltCallback trong main.c (hoặc i2c.c) */
    LCD->dma_state = LCD_DMA_IDLE;
    /* Process() trong main loop sẽ tự kick entry tiếp theo */
}

uint8_t CLCD_I2C_IsIdle(CLCD_I2C_Name *LCD)
{
    return (LCD->dma_state == LCD_DMA_IDLE && LCD->q_count == 0u) ? 1u : 0u;
}


//
///******************************************************************************************************************/
//#include "LCD_i2C.h"
//#include "i2c.h"
////************************** Low Level Function ****************************************************************//
//static void CLCD_Delay(uint16_t Time)
//{
//	HAL_Delay(Time);
//}
//static void CLCD_WriteI2C(CLCD_I2C_Name* LCD, uint8_t Data, uint8_t Mode)
//{
//	char Data_H;
//	char Data_L;
//	uint8_t Data_I2C[4];
//	Data_H = Data&0xF0;
//	Data_L = (Data<<4)&0xF0;
//	if(LCD->BACKLIGHT)
//	{
//		Data_H |= LCD_BACKLIGHT;
//		Data_L |= LCD_BACKLIGHT;
//	}
//	if(Mode == CLCD_DATA)
//	{
//		Data_H |= LCD_RS;
//		Data_L |= LCD_RS;
//	}
//	else if(Mode == CLCD_COMMAND)
//	{
//		Data_H &= ~LCD_RS;
//		Data_L &= ~LCD_RS;
//	}
//	Data_I2C[0] = Data_H|LCD_EN;
//	Data_I2C[1] = Data_H;
//	Data_I2C[2] = Data_L|LCD_EN;
//	Data_I2C[3] = Data_L;
//	HAL_I2C_Master_Transmit(LCD->I2C, LCD->ADDRESS, (uint8_t *)Data_I2C, sizeof(Data_I2C), 1000);
//}
//
//
////************************** High Level Function ****************************************************************//
//void CLCD_I2C_Init(CLCD_I2C_Name* LCD, I2C_HandleTypeDef* hi2c_CLCD, uint8_t Address, uint8_t Colums, uint8_t Rows)
//{
//	LCD->I2C = hi2c_CLCD;
//	LCD->ADDRESS = Address;
//	LCD->COLUMS = Colums;
//	LCD->ROWS = Rows;
//
//	LCD->FUNCTIONSET = LCD_FUNCTIONSET|LCD_4BITMODE|LCD_2LINE|LCD_5x8DOTS;
//	LCD->ENTRYMODE = LCD_ENTRYMODESET|LCD_ENTRYLEFT|LCD_ENTRYSHIFTDECREMENT;
//	LCD->DISPLAYCTRL = LCD_DISPLAYCONTROL|LCD_DISPLAYON|LCD_CURSOROFF|LCD_BLINKOFF;
//	LCD->CURSORSHIFT = LCD_CURSORSHIFT|LCD_CURSORMOVE|LCD_MOVERIGHT;
//	LCD->BACKLIGHT = LCD_BACKLIGHT;
//
//	CLCD_Delay(50);
//	CLCD_WriteI2C(LCD, 0x33, CLCD_COMMAND);
////	CLCD_Delay(5);
//	CLCD_WriteI2C(LCD, 0x33, CLCD_COMMAND);
//	CLCD_Delay(5);
//	CLCD_WriteI2C(LCD, 0x32, CLCD_COMMAND);
//	CLCD_Delay(5);
//	CLCD_WriteI2C(LCD, 0x20, CLCD_COMMAND);
//	CLCD_Delay(5);
//
//	CLCD_WriteI2C(LCD, LCD->ENTRYMODE,CLCD_COMMAND);
//	CLCD_WriteI2C(LCD, LCD->DISPLAYCTRL,CLCD_COMMAND);
//	CLCD_WriteI2C(LCD, LCD->CURSORSHIFT,CLCD_COMMAND);
//	CLCD_WriteI2C(LCD, LCD->FUNCTIONSET,CLCD_COMMAND);
//
//	CLCD_WriteI2C(LCD, LCD_CLEARDISPLAY,CLCD_COMMAND);
//	CLCD_WriteI2C(LCD, LCD_RETURNHOME,CLCD_COMMAND);
//}
//void CLCD_I2C_SetCursor(CLCD_I2C_Name* LCD, uint8_t Xpos, uint8_t Ypos)
//{
//	uint8_t DRAM_ADDRESS = 0x00;
//	if(Xpos >= LCD->COLUMS)
//	{
//		Xpos = LCD->COLUMS - 1;
//	}
//	if(Ypos >= LCD->ROWS)
//	{
//		Ypos = LCD->ROWS -1;
//	}
//	if(Ypos == 0)
//	{
//		DRAM_ADDRESS = 0x00 + Xpos;
//	}
//	else if(Ypos == 1)
//	{
//		DRAM_ADDRESS = 0x40 + Xpos;
//	}
//	else if(Ypos == 2)
//	{
//		DRAM_ADDRESS = 0x14 + Xpos;
//	}
//	else if(Ypos == 3)
//	{
//		DRAM_ADDRESS = 0x54 + Xpos;
//	}
//	CLCD_WriteI2C(LCD, LCD_SETDDRAMADDR|DRAM_ADDRESS, CLCD_COMMAND);
//}
//void CLCD_I2C_WriteChar(CLCD_I2C_Name* LCD, char character)
//{
//	CLCD_WriteI2C(LCD, character, CLCD_DATA);
//}
//void CLCD_I2C_WriteString(CLCD_I2C_Name* LCD, char *String)
//{
//	while(*String)CLCD_I2C_WriteChar(LCD, *String++);
//}
//void CLCD_I2C_Clear(CLCD_I2C_Name* LCD)
//{
//	CLCD_WriteI2C(LCD, LCD_CLEARDISPLAY, CLCD_COMMAND);
//}
//void CLCD_I2C_ReturnHome(CLCD_I2C_Name* LCD)
//{
//	CLCD_WriteI2C(LCD, LCD_RETURNHOME, CLCD_COMMAND);
//}
//void CLCD_I2C_CursorOn(CLCD_I2C_Name* LCD)
//{
//	LCD->DISPLAYCTRL |= LCD_CURSORON;
//	CLCD_WriteI2C(LCD, LCD->DISPLAYCTRL, CLCD_COMMAND);
//}
//void CLCD_I2C_CursorOff(CLCD_I2C_Name* LCD)
//{
//	LCD->DISPLAYCTRL &= ~LCD_CURSORON;
//	CLCD_WriteI2C(LCD, LCD->DISPLAYCTRL, CLCD_COMMAND);
//}
//void CLCD_I2C_BlinkOn(CLCD_I2C_Name* LCD)
//{
//	LCD->DISPLAYCTRL |= LCD_BLINKON;
//	CLCD_WriteI2C(LCD, LCD->DISPLAYCTRL, CLCD_COMMAND);
//}
//void CLCD_I2C_BlinkOff(CLCD_I2C_Name* LCD)
//{
//	LCD->DISPLAYCTRL &= ~LCD_BLINKON;
//	CLCD_WriteI2C(LCD, LCD->DISPLAYCTRL, CLCD_COMMAND);
//}
//
//
//
//
//
//
