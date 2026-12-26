/*
 * net.c
 *
 *  Created on: Mar 23, 2025
 *      Author: olege
 */

#include "defines.h"
#include "socket.h"

uint8_t net_dhcp;
uint8_t net_mqtt;

wiz_NetInfo net_info;

//void (*indicator_callback)();
//void (*log_callback)(const char* fmt, ...);
//void (*down_callback)(const char*);

/*
void netSetCallbacks( void (*ind_cb)(), void (*log_cb)(const char* fmt, ...), void (*down_cb)(const char* str) ){
	indicator_callback = ind_cb;
	log_callback = log_cb;
	down_callback = down_cb;
}
*/
