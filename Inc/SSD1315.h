/*
 * SSD1315.h
 *
 *  Created on: Nov 28, 2026
 *      Author: zwlem
 */

#ifndef SSD1315_H_
#define SSD1315_H_

#include<stdint.h>


/* Public display geometry */
#define SSD1315_WIDTH    128U
#define SSD1315_HEIGHT   64U


int ssd1315_init(void);
int ssd1315_send_cmd(uint8_t cmd);
int ssd1315_send_cmd_list(const uint8_t *cmds, uint16_t len);
int ssd1315_set_contrast(uint8_t contrast);


void ssd1315_clear_buffer(void);
void ssd1315_draw_pixel(uint8_t x, uint8_t y, uint8_t on);
int ssd1315_draw_picture(const uint8_t *buf_map, uint16_t len);
int ssd1315_update_screen(void);



#endif /* SSD1315_H_ */
