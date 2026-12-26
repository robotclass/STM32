/*
 * net.h
 *
 *  Created on: Mar 23, 2025
 *      Author: olege
 */

#ifndef INC_NET_H_
#define INC_NET_H_

#include "dhcp.h"

//void netSetCallbacks( void (*ind_cb)(), void (*log_cb)(const char* fmt, ...), void (*down_cb)(const char* str) );

extern wiz_NetInfo net_info;
extern uint8_t net_dhcp;
extern uint8_t net_mqtt;


#endif /* INC_NET_H_ */
