/*
 * defines.h
 *
 *  Created on: 28.12.2024
 *      Author: oleg.evsegneev@gmail.com
 */

#ifndef INC_DEFINES_H_
#define INC_DEFINES_H_

#define VERSION "2.2"

/* USART1 carries commands. EEPROM diagnostics use I2C to ESP32. */
#define UART_DEBUG_LOG 0

#define BUTTON_TO 50
#define BUTTON_LONG_TO 3000
#define CRC8_POLYNOMIAL 0x07

#define FIFO_BUF_SIZE 512
#define DMA_BUF_SIZE 128

#define CMD_REL 0xA0
#define CMD_TST 0xA1
#define CMD_INFO 0xA2
#define CMD_RULE_SET 0xA3
#define CMD_RULE_INFO 0xA4
#define CMD_RST 0xAA
#define CMD_VER 0xAF

#define CMD_BEGIN 0xA0
#define CMD_END 0xAF

#define DP_CMD_SEND		0xB2
#define DP_CMD_RESET	0xBF

#define BUFF_SIZE 1
#define REL_SIZE 8
#define DET_SIZE 8
#define RULES_SIZE 8

#define DET1 1<<0
#define DET2 1<<1
#define DET3 1<<2
#define DET4 1<<3
#define DET5 1<<4
#define DET6 1<<5
#define DET7 1<<6
#define DET8 1<<7

#define SIG1 1<<0
#define SIG2 1<<1
#define SIG3 1<<2
#define SIG4 1<<3
#define SIG5 1<<4
#define SIG6 1<<5
#define SIG7 1<<6
#define SIG8 1<<7

//#define DEFAULT_RULES(tmp_rules) {
#define DEFAULT_RULES {\
	{DET1,SIG1,0},\
	{DET2,SIG2,0},\
	{DET3,SIG3,0},\
	{DET4,SIG4,0},\
	{DET5,SIG5,0},\
	{DET6,SIG6,0},\
	{DET7,SIG7,0},\
	{DET8,SIG8,0}\
}

#define STATE_IDLE 0
#define STATE_TEST 1
#define STATE_INFO 2
#define STATE_RESET 3
#define STATE_MAINTENANCE 4

#define EEPROM_I2C_ADDRESS 0xA0

#define COLOR_RED		0b001
#define COLOR_GREEN		0b010
#define COLOR_BLUE		0b100
#define COLOR_PURPLE	0b101

#endif /* INC_DEFINES_H_ */
