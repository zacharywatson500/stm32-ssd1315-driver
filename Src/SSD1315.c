/*
 * SSD1315.c
 *
 *  Created on: Nov 28, 2026
 *      Author: zwlem
 */


#include "SSD1315.h"
#include "zw_i2c.h"
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "zw_i2c.h"

/* ============================================================================
 * 1. I2C ADDRESS & PROTOCOL CONTROL BYTES (Datasheet Sec 6.1.5, pp. 15-16)
 * ============================================================================ */
/* 7-bit unshifted I2C addresses (zw_i2c.c shifts left by 1 for us).
 * SA0 is the D/C# pin on the display module (usually tied LOW -> 0x3C). */

#define SSD1315_I2C_ADDR_SA0_LOW    0x3C //0b0111100
#define SSD1315_I2C_ADDR_SA0_HIGH   0x3D //0b0111101
#define SSD1315_I2C_ADDR            SSD1315_I2C_ADDR_SA0_LOW

/* Control byte format: [Co][D/C#][0][0][0][0][0][0] (Figure 6-7, p. 16)
 *   Co = 0: all following bytes in this I2C transfer are same type (stream)
 *   Co = 1: only ONE byte follows, then another control byte is expected
 *   D/C# = 0: Command   |   D/C# = 1: GDDRAM pixel data */

#define SSD1315_CTRL_CMD_STREAM     0x00 //Co = 0 D/C# = 0 (1 + commands until STOP)
#define SSD1315_CTRL_CMD_SINGLE     0x80 //Co = 1 D/C# = 0 (single command)
#define SSD1315_CTRL_DATA_STREAM    0x40 //Co = 0 D/C# = 1 (GDRAMN pixel bytes)

/* ============================================================================
 * 2. DISPLAY GEOMETRY (Datasheet Sec 6.7, p. 21)
 * ============================================================================ */

#define SSD1315_PAGES               (SSD1315_HEIGHT >> 3) // 8 Pages, 8 vertical bits/byte
#define SSD1315_BUF_SIZE            (SSD1315_WIDTH * SSD1315_PAGES) // 1024 bytes

/* ============================================================================
 * 3. SSD1315 COMMAND DEFINITIONS (Appendix IV, Table 1-1, pp. 37-40)
 * ============================================================================ */

/* --- Display Power & Mode --- */


#define SSD1315_CMD_DISP_OFF          0xAE  // Sleep Mode (RESET)
#define SSD1315_CMD_DISP_ON           0xAF  // Normal Mode ON

#define SSD1315_CMD_SET_CONTRAST      0x81  // + 1 arg: 0x01..0xFF (RESET = 0x7F)
#define SSD1315_ARG_SET_CONTRAST_RST  0x7F  // + 1 arg: 0x01..0xFF (RESET = 0x7F)

#define SSD1315_CMD_ENTIRE_DISP_RAM   0xA4  // Display follows GDDRAM (RESET)
#define SSD1315_CMD_ENTIRE_DISP_ON    0xA5  // Force all pixels ON (great for testing!)
#define SSD1315_CMD_NORMAL_DISP       0xA6  // 1 in RAM = pixel ON (RESET)
#define SSD1315_CMD_INVERSE_DISP      0xA7  // 0 in RAM = pixel ON


/* --- Addressing Settings (pp. 37, 47-49) --- */


#define SSD1315_CMD_MEM_ADDR_MODE     0x20  // +1 arg: 0x00=Horiz, 0x01=Vert, 0x02=Page
#define SSD1315_ARG_ADDR_MODE_HORIZ   0x00
#define SSD1315_ARG_ADDR_MODE_VERT    0x01
#define SSD1315_ARG_ADDR_MODE_PAGE    0X02

#define SSD1315_CMD_SET_COL_ADDR      0x21  // +2 args: start (0..127), end (0..127)
#define SSD1315_ARG_COL_ADDR_0        0x00
#define SSD1315_ARG_COL_ADDR_127      0x7F

#define SSD1315_CMD_SET_PAGE_ADDR     0x22  // +2 args: start (0..7),   end (0..7)
#define SSD1315_ARG_PAGE_ADDR_0       0x00
#define SSD1315_ARG_PAGE_ADDR_7       0x07


#define SSD1315_CMD_PAGE_START_BADE   0xB0  // )xB0..0xB7 (Page Addressing Mode only)


/* --- Hardware & Panel Layout (pp. 37-39)--- */


#define SSD1315_CMD_SET_START_LINE    0x40  // 0x40..0x7F (start line 0..63)
#define SSD1315_CMD_SEG_REMAP_0       0xA0  // Col 0   -> SEG0 (RESET)
#define SSD1315_CMD_SEG_REMAP_127     0xA1  // Col 127 -> SEG0 (horizontal flip)

#define SSD1315_CMD_SET_MUX_RATIO     0xA8  // +1 arg: 0x0F..0x3F
#define SSD1315_ARG_MUX_RATIO_64      0x3F  // +1 arg: 0x0F..0x3F

#define SSD1315_CMD_COM_SCAN_INC      0xC0  // Scan COM0 -> COM[N-1] (RESET)
#define SSD1315_CMD_COM_SCAN_DEC      0xC8  // Scan COM[N-1] -> COM0 (vertical flip)

#define SSD1315_CMD_SET_DISP_OFFSET   0xD3  // +1 arg: 0x00..0x3F (RESET + 0x00)
#define SSD1315_ARG_DISP_OFFSET_RST   0x00

#define SSD1315_CMD_SET_COM_PINS      0xDA  // +1 arg: 0x12 (Alternative COM, no L/R remap)
#define SSD1315_ARG_ALT_COM_PINS      0x12  // Alt Com, Disable L/R


/* --- Timing, Charge Pump & IREF  (pp. 38-40) --- */


#define SSD1315_CMD_SET_DISP_CLK      0xD5  // + 1 arg: [7:4] Fosc, [3:0] = Div-1 (RESET = 0x80)
#define SSD1315_ARG_DISP_CLK_RESET    0x80

#define SSD1315_CMD_SET_PRECHARGE     0xD9  // + 1 arg: [7:4] = Phase 2, [3:0] = Phase 1 (RESET 0x22)
#define SSD1315_ARG_SET_PRECHARGE_RST 0x22

#define SSD1315_CMD_SET_VCOMH         0xDB  // + 1 arg: 0x00(0.65), 0x10(0.71), 0x20(0.77), 0x30(0.83)
#define SSD1315_ARG_SET_VCOMH_0_77    0x20

#define SSD1315_CMD_IREF_SETTING      0xAD  // + 1 arg: 0x00 =Ext, 0x10 = Int 19 uA, 0x30 =Int 30uA

#define SSD1315_CMD_CHARGE_PUMP_ON    0x8D  // + 1 arg below
#define SSD1315_CMD_CHARGE_PUMP_OFF   0x10  //
#define SSD1315_CMD_CHARGE_PUMP_7_5V  0x14  // Standard Internal Charge Pump On
#define SSD1315_CMD_CHARGE_PUMP_8_5V  0x94  // 8.5V (SSD1315 feature)
#define SSD1315_CMD_CHARGE_PUMP_9_0V  0x95  // 9.V  (SSD1315 feature)

/* ============================================================================
 * 4. STATIC BUFFERS (IMPORTANT FOR ASYNC I2C!)
 * ============================================================================ */

/* WHY STATIC?
 * Your i2c1_write_async() stores a pointer to the buffer and transmits it later
 * inside I2C1_EV_IRQHandler. If you pass a local stack array and return before
 * the transfer finishes, the ISR will read corrupted stack memory!
 */

/* Trick: Reserve byte [0] for the 0x40 Data Control Byte, and [1..1024] for pixels.
 * That lets you push the ENTIRE screen in one single i2c1_write_async() call! */
static uint8_t ssd1315_tx_frame[1U + SSD1315_BUF_SIZE];



/* Scratch buffer for sending short command packets: [0x00, cmd0, cmd1, ...] */
#define SSD1315_MAX_CMD_BUF          32U
static uint8_t ssd1315_cmd_buf[1U + SSD1315_MAX_CMD_BUF];

/* ============================================================================
 * 5. LOW-LEVEL I2C TRANSPORT HELPERS (Fill these in first!)
 * ============================================================================ */

/**
 * @brief Wait untile the async I2C1 driver finishes any active transmission
 * @return 0 if the bus is IDLE and ready, -1 if an I2C error occured.
 *
 */

static int ssd1315_wait_i2c_ready(void)
{


		/* TODO:
	     * 1. Expose a helper in zw_i2c.h (or declare `extern volatile I2C_Transaction_t i2c_tx;`)
	     *    so this file can inspect the I2C state machine.
	     * 2. Spin-wait while the state is neither IDLE nor ERROR.
	     *    (Bonus: add a simple timeout counter so a disconnected OLED won't hang forever.)
	     * 3. If state == I2C_STATE_ERROR, reset it back to I2C_STATE_IDLE and return -1.
	     * 4. Otherwise return 0.
	     */


	// "extern volatile I2C_Transaction_t;" i2c_tx declared in zw_i2c.h
	//spin wait
	while(!((i2c_tx.state == I2C_STATE_IDLE)||(i2c_tx.state == I2C_STATE_ERROR))) {}

	if(i2c_tx.state == I2C_STATE_ERROR)
	{
		i2c_tx.state = I2C_STATE_IDLE;
		return -1;
	}
	else
	{
		while (i2c1_is_bus_busy()) {}
		return 0;
	}
}

/**
 * @brief Send a single 1-byte command to the SSD1315.
 */
int ssd1315_send_cmd(uint8_t cmd)
{
    /* TODO:
     * 1. Call ssd1315_wait_i2c_ready() so we don't overwrite ssd1315_cmd_buf
     *    while the previous transfer is still being read by the ISR.
     * 2. Fill ssd1315_cmd_buf[0] with SSD1315_CTRL_CMD_STREAM (0x00).
     * 3. Fill ssd1315_cmd_buf[1] with `cmd`.
     * 4. Call i2c1_write_async(SSD1315_I2C_ADDR, ssd1315_cmd_buf, 2).
     * 5. Return the status from i2c1_write_async().
     */

	//Wait until the State Machine is Ready
	if (ssd1315_wait_i2c_ready() != 0)
	{
		return -1;
	}
	//Input the command and Pre_Req into the buffer
	ssd1315_cmd_buf[0] = SSD1315_CTRL_CMD_STREAM;
	ssd1315_cmd_buf[1] = cmd;
	//send Buffer
	return (i2c1_write_async(SSD1315_I2C_ADDR, ssd1315_cmd_buf, 2));
}


/**
 * @brief Send a sequence of command bytes in a single I2C transaction.
 *        Useful for multi-byte commands (e.g. Set Contrast) and init sequences.
 */
int ssd1315_send_cmd_list(const uint8_t *cmds, uint16_t len)
{
    /* TODO:
     * 1. Guard against NULL pointer, len == 0, or len > SSD1315_MAX_CMD_BUF.
     * 2. Wait for I2C to be ready (ssd1315_wait_i2c_ready()).
     * 3. Put SSD1315_CTRL_CMD_STREAM in ssd1315_cmd_buf[0].
     * 4. Copy `len` bytes from `cmds` into &ssd1315_cmd_buf[1] (memcpy or a loop).
     * 5. Kick off i2c1_write_async(SSD1315_I2C_ADDR, ssd1315_cmd_buf, len + 1U).
     */


	if((cmds == NULL) || len <= 0 || len > SSD1315_MAX_CMD_BUF)
    {
    	return -1;
    }

    if (ssd1315_wait_i2c_ready() != 0)
    {
    	return -1;
    }
    ssd1315_cmd_buf[0] = SSD1315_CTRL_CMD_STREAM;
    for(uint16_t i = 0; i < len; i++)
    {
    	ssd1315_cmd_buf[i + 1U] = cmds[i];
    }
    return (i2c1_write_async(SSD1315_I2C_ADDR, ssd1315_cmd_buf, len + 1U));

}

/* ============================================================================
 * 6. DISPLAY INITIALIZATION & CONTROL
 * ============================================================================ */

/**
 * @brief Initialize the SSD1315 with internal charge pump and Horizontal Addressing.
 *        See Datasheet Sec 6.9.2 (p. 24) and Table 1-1 (pp. 37-40).
 */
int ssd1315_init(void)
{
    /* Initialize byte 0 of our framebuffer once so it's always ready to transmit */
    ssd1315_tx_frame[0] = SSD1315_CTRL_DATA_STREAM;

    /* TODO: Build your initialization command array!
     * Hint — a typical 128x64 I2C OLED sequence configures:
     *   1. Display OFF                     (0xAE)
     *   2. Clock Divide / Osc Freq         (0xD5, 0x80)
     *   3. Multiplex Ratio = 64            (0xA8, 0x3F)
     *   4. Display Offset = 0              (0xD3, 0x00)
     *   5. Display Start Line = 0          (0x40)
     *   6. Charge Pump ON (7.5V)           (0x8D, 0x14)  <-- Must precede Display ON!
     *   7. Memory Addressing Mode = Horiz  (0x20, 0x00)
     *   8. Segment Re-map                  (0xA1)        <-- Flip if image is mirrored
     *   9. COM Scan Direction              (0xC8)        <-- Flip if upside-down
     *  10. COM Pins Hardware Config        (0xDA, 0x12)
     *  11. Contrast                        (0x81, 0x7F)
     *  12. Pre-charge Period               (0xD9, 0x22)
     *  13. VCOMH Deselect Level            (0xDB, 0x20)
     *  14. Resume to RAM content           (0xA4)
     *  15. Normal Display (non-inverted)   (0xA6)
     *  16. Display ON                      (0xAF)
     *
     * Note: Check Datasheet p. 24 — after VDD stabilizes, wait >= 20 ms before
     * sending commands, and SEG/COM takes ~100 ms after 0xAF to light up.
     */
    static const uint8_t init_cmds[] = {
        SSD1315_CMD_DISP_OFF,
        /* TODO: Fill in the remaining commands using the #defines above */
		SSD1315_CMD_SET_DISP_CLK,
		SSD1315_ARG_DISP_CLK_RESET,

		SSD1315_CMD_SET_MUX_RATIO,
		SSD1315_ARG_MUX_RATIO_64,

		SSD1315_CMD_SET_DISP_OFFSET,
		SSD1315_ARG_DISP_OFFSET_RST,

		SSD1315_CMD_SET_START_LINE,

		SSD1315_CMD_CHARGE_PUMP_ON,

		SSD1315_CMD_CHARGE_PUMP_7_5V,

		SSD1315_CMD_MEM_ADDR_MODE,
		SSD1315_ARG_ADDR_MODE_HORIZ,

		SSD1315_CMD_SEG_REMAP_127,

		SSD1315_CMD_COM_SCAN_DEC,

		SSD1315_CMD_SET_COM_PINS,
		SSD1315_ARG_ALT_COM_PINS,

		SSD1315_CMD_SET_CONTRAST,
		SSD1315_ARG_SET_CONTRAST_RST,

		SSD1315_CMD_SET_PRECHARGE,
		SSD1315_ARG_SET_PRECHARGE_RST,

		SSD1315_CMD_SET_VCOMH,
		SSD1315_ARG_SET_VCOMH_0_77,

		SSD1315_CMD_ENTIRE_DISP_RAM,

		SSD1315_CMD_NORMAL_DISP,

        SSD1315_CMD_DISP_ON
    };

    /* TODO:
     * 1. Send init_cmds using ssd1315_send_cmd_list().
     * 2. Clear the framebuffer and push a blank screen (optional, avoids random RAM snow).
     *
     *
     */




    return ssd1315_send_cmd_list(init_cmds, sizeof(init_cmds));


}

/**
 * @brief Adjust display brightness (contrast).
 * @param contrast  0x01 (dimmest) .. 0xFF (brightest)
 */
int ssd1315_set_contrast(uint8_t contrast)
{
    /* TODO: Send the 2-byte command { SSD1315_CMD_SET_CONTRAST, contrast }
     * using ssd1315_send_cmd_list(). */

	uint8_t cmds[2] = {SSD1315_CMD_SET_CONTRAST, contrast };
	return ssd1315_send_cmd_list(cmds, 2);
}

/* ============================================================================
 * 7. FRAMEBUFFER & DRAWING FUNCTIONS
 * ============================================================================ */

/**
 * @brief Set every pixel in the local framebuffer to OFF (0).
 */
void ssd1315_clear_buffer(void)
{
    /* TODO:
     * Zero out bytes [1 .. SSD1315_BUF_SIZE] of ssd1315_tx_frame.
     * CAREFUL: Do NOT overwrite ssd1315_tx_frame[0] (that's 0x40)!
     * Also: If an async screen update might still be running, wait for I2C ready first.
     */

	ssd1315_wait_i2c_ready();
	memset(&ssd1315_tx_frame[1], 0x00, SSD1315_BUF_SIZE);
}

/**
 * @brief Turn a single pixel ON or OFF in the local framebuffer.
 *        Datasheet Figure 6-14 (p. 21):
 *          - Each page is 8 vertical rows tall (y = 0..7 is Page 0, etc.)
 *          - Within a byte, LSB (bit 0) is the top row, MSB (bit 7) is the bottom row.
 *
 * @param x   Column (0 .. 127)
 * @param y   Row    (0 .. 63)
 * @param on  1 = pixel ON, 0 = pixel OFF
 */
void ssd1315_draw_pixel(uint8_t x, uint8_t y, uint8_t on)
{
    /* TODO:
     * 1. Bounds check: if (x >= SSD1315_WIDTH || y >= SSD1315_HEIGHT) return;
     * 2. Compute which page (0..7) row `y` belongs to:       page = y / 8  (or y >> 3)
     * 3. Compute which bit (0..7) inside that byte:          bit  = y % 8  (or y & 0x07)
     * 4. Compute byte index inside ssd1315_tx_frame:
     *      idx = 1U + (page * SSD1315_WIDTH) + x;   // +1 skips the 0x40 control byte!
     * 5. If `on` is non-zero, set that bit with `|= (1U << bit)`.
     *    Otherwise clear that bit with `&= ~(1U << bit)`.
     */

	if((x >= SSD1315_WIDTH )||(y >= SSD1315_HEIGHT))
	{
		return;
	}
	uint8_t  page = y >> 3;
	uint8_t  y_byte = y & 0x07;
	uint16_t index = 1U + (page * SSD1315_WIDTH) + x;

	if (on)
	{
		ssd1315_tx_frame[index] |= (uint8_t)(1U << y_byte);
	}
	else
	{
		ssd1315_tx_frame[index] &= ~(uint8_t)(1U << y_byte);
	}
}


int ssd1315_draw_picture(const uint8_t *buf_map, uint16_t len)
{
	if (buf_map == NULL || len > SSD1315_BUF_SIZE) {
	        return -1;
	    }

	if (ssd1315_wait_i2c_ready() != 0) {
	        return -1;
	}

	    memcpy(&ssd1315_tx_frame[1], buf_map, len);
	    return 0;
}




/**
 * @brief Push the entire 1024-byte framebuffer to the OLED's GDDRAM.
 *        Assumes Horizontal Addressing Mode (0x20, 0x00) was set in ssd1315_init().
 */
int ssd1315_update_screen(void)
{
    /* TODO:
     * 1. Reset the GDDRAM window to the full screen (pp. 48-49):
     *      - Set Column Address: { SSD1315_CMD_SET_COL_ADDR,  0, 127 }
     *      - Set Page Address:   { SSD1315_CMD_SET_PAGE_ADDR, 0, 7   }
     *    (You can send all 6 bytes in a single ssd1315_send_cmd_list() call!)
     * 2. Wait for that command transfer to finish with ssd1315_wait_i2c_ready().
     * 3. Send the full framebuffer in one non-blocking call:
     *      return i2c1_write_async(SSD1315_I2C_ADDR, ssd1315_tx_frame, sizeof(ssd1315_tx_frame));
     *    Because ssd1315_tx_frame[0] is already 0x40, the SSD1315 treats all 1024
     *    following bytes as GDDRAM pixel data and auto-increments across all 8 pages!
     *
     */

	// 1. Reset the GDDRAM to full screen
	uint8_t gddram_cmds[] =
	{
			SSD1315_CMD_SET_COL_ADDR,
			SSD1315_ARG_COL_ADDR_0,
			SSD1315_ARG_COL_ADDR_127,

			SSD1315_CMD_SET_PAGE_ADDR,
			SSD1315_ARG_PAGE_ADDR_0,
			SSD1315_ARG_PAGE_ADDR_7,


	};
	if (ssd1315_send_cmd_list(gddram_cmds,sizeof(gddram_cmds)) != 0)
	{
		return -1;
	}

	//2. Wait for channel to be ready
	if(ssd1315_wait_i2c_ready() != 0)
	{
		return -1;
	}

	//3. Send list
	return i2c1_write_async(SSD1315_I2C_ADDR, ssd1315_tx_frame, sizeof(ssd1315_tx_frame));
}
