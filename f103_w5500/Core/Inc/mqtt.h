/*
 * mqtt.h
 *
 *  Created on: Feb 27, 2025
 *      Author: oleg.evsegneev@gmail.com
 */

#ifndef INC_MQTT_H_
#define INC_MQTT_H_

#include "mqtt_interface.h"
#include "MQTTClient.h"

// MQTT
struct mqtt_settings {
	uint16_t port;
	uint8_t broker_ip[4];
	uint8_t sub_topic[16];
	uint8_t pub_topic[16];
	uint8_t username[16];
	uint8_t password[16];
	uint8_t client_id[8];
};

struct mqtt_settings* mqttGetSettings();

void mqttResetSettings(void);
void mqttSaveEEPROM(void);
void mqttLoadEEPROM(void);

uint8_t mqttInit(void);
uint8_t mqttHandle(void);
uint8_t mqttSend(char* str);



#endif /* INC_MQTT_H_ */
