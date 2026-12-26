/*
 * mqtt.c
 *
 *  Created on: Feb 27, 2025
 *      Author: oleg.evsegneev@gmail.com
 */

#include <string.h>
#include "defines.h"
#include "main.h"
#include "mqtt.h"

static uint8_t g_mqtt_send_buf[ETHERNET_BUF_MAX_SIZE] = {0,};
static uint8_t g_mqtt_recv_buf[ETHERNET_BUF_MAX_SIZE] = {0,};

static Network mqtt_network;
static MQTTClient mqtt_client;
static MQTTMessage mqtt_message;
static MQTTPacket_connectData mqtt_packet_connect_data = MQTTPacket_connectData_initializer;

struct mqtt_settings mqtt_setup;

struct mqtt_settings* mqttGetSettings(){
	return &mqtt_setup;
}

uint8_t cnt = 0;

// сброс настроек
void mqttResetSettings(void){
	uint8_t br[4] = MQTT_BROKER;
	memcpy(mqtt_setup.broker_ip, br, 4);

	mqtt_setup.port = MQTT_PORT;

	strcpy((char*)(mqtt_setup.sub_topic), MQTT_SUBSCRIBE_TOPIC);
	strcpy((char*)(mqtt_setup.pub_topic), MQTT_PUBLISH_TOPIC);
	strcpy((char*)(mqtt_setup.username), MQTT_USERNAME);
	strcpy((char*)(mqtt_setup.password), MQTT_PASSWORD);
	strcpy((char*)(mqtt_setup.client_id), MQTT_CLIENT_ID);
}

// сохранение в EEPROM
void mqttSaveEEPROM(void){
	// сохранение mqtt
	uint8_t port_[2];
	port_[0] = mqtt_setup.port & 0xFF;
	port_[1] = (mqtt_setup.port>>8) & 0xFF;
	storeEEPROM(EEPROM_MQTT_PORT, 1, port_, 2);
	storeEEPROM(EEPROM_MQTT_BROKER, 1, mqtt_setup.broker_ip, 4);
	storeEEPROM(EEPROM_MQTT_CLIENT_ID, 1, mqtt_setup.client_id, 8);

	storeEEPROM(EEPROM_MQTT_USERNAME, 1, mqtt_setup.username, 8);
	storeEEPROM(EEPROM_MQTT_USERNAME+8, 1, mqtt_setup.username+8, 8);

	storeEEPROM(EEPROM_MQTT_PASSWORD, 1, mqtt_setup.password, 8);
	storeEEPROM(EEPROM_MQTT_PASSWORD+8, 1, mqtt_setup.password+8, 8);

	storeEEPROM(EEPROM_MQTT_PUBLISH_TOPIC, 1, mqtt_setup.pub_topic, 8);
	storeEEPROM(EEPROM_MQTT_PUBLISH_TOPIC+8, 1, mqtt_setup.pub_topic+8, 8);

	storeEEPROM(EEPROM_MQTT_SUBSCRIBE_TOPIC, 1, mqtt_setup.sub_topic, 8);
	storeEEPROM(EEPROM_MQTT_SUBSCRIBE_TOPIC+8, 1, mqtt_setup.sub_topic+8, 8);
}

// чтение из EEPROM
void mqttLoadEEPROM(void){
	// чтение mqtt
	uint8_t port_[2];
	storeEEPROM(EEPROM_MQTT_PORT, 0, port_, 2);
	mqtt_setup.port = port_[0] | (port_[1]<<8);

	storeEEPROM(EEPROM_MQTT_BROKER, 0, mqtt_setup.broker_ip, 4);
	storeEEPROM(EEPROM_MQTT_CLIENT_ID, 0, mqtt_setup.client_id, 8);

	storeEEPROM(EEPROM_MQTT_USERNAME, 0, mqtt_setup.username, 8);
	storeEEPROM(EEPROM_MQTT_USERNAME+8, 0, mqtt_setup.username+8, 8);

	storeEEPROM(EEPROM_MQTT_PASSWORD, 0, mqtt_setup.password, 8);
	storeEEPROM(EEPROM_MQTT_PASSWORD+8, 0, mqtt_setup.password+8, 8);

	storeEEPROM(EEPROM_MQTT_PUBLISH_TOPIC, 0, mqtt_setup.pub_topic, 8);
	storeEEPROM(EEPROM_MQTT_PUBLISH_TOPIC+8, 0, mqtt_setup.pub_topic+8, 8);

	storeEEPROM(EEPROM_MQTT_SUBSCRIBE_TOPIC, 0, mqtt_setup.sub_topic, 8);
	storeEEPROM(EEPROM_MQTT_SUBSCRIBE_TOPIC+8, 0, mqtt_setup.sub_topic+8, 8);
}

// событие - пришло сообщение
void mqttMessageArrived(MessageData *msg_data){
	MQTTMessage *message = msg_data->message;

	#ifdef DEBUG
	uint8_t len = message->payloadlen;
	uint8_t offset = 0;
	char str[32];

	for (size_t i = 0; i < len; i++) {
        offset += sprintf(str + offset, "%02X", ((uint8_t *)message->payload)[i]);
    }

	printfUART("%s-%d\n", str, cnt);
	cnt++;
	#endif

	sendUART( message->payload, message->payloadlen );
	blink();
}

// инициализация MQTT
uint8_t mqttInit(void){
	uint8_t retval = 0;

	NewNetwork(&mqtt_network, SOCKET_MQTT);

	#ifdef DEBUG
	printfUART("MQTT Network connecting...");
	#endif

	retval = ConnectNetwork(&mqtt_network, mqtt_setup.broker_ip, mqtt_setup.port);

	if (retval != 1){
		#ifdef DEBUG
		printfUART("MQTT Network connect failed\n");
		#endif
		return 0;
	}
	#ifdef DEBUG
	printfUART("ok\n");
	#endif

	MQTTClientInit(&mqtt_client, &mqtt_network, MQTT_TIMEOUT, g_mqtt_send_buf, ETHERNET_BUF_MAX_SIZE, g_mqtt_recv_buf, ETHERNET_BUF_MAX_SIZE);

	mqtt_packet_connect_data.MQTTVersion = 3;
	mqtt_packet_connect_data.cleansession = 1;
	mqtt_packet_connect_data.willFlag = 0;
	mqtt_packet_connect_data.keepAliveInterval = MQTT_KEEP_ALIVE;
	mqtt_packet_connect_data.clientID.cstring = (char*)mqtt_setup.client_id;
	mqtt_packet_connect_data.username.cstring = (char*)mqtt_setup.username;
	mqtt_packet_connect_data.password.cstring = (char*)mqtt_setup.password;

	#ifdef DEBUG
	printfUART("MQTT connecting...");
	#endif

	retval = MQTTConnect(&mqtt_client, &mqtt_packet_connect_data);

	if (retval < 0){
		#ifdef DEBUG
		printfUART(" MQTT connect failed : %d\n", retval);
		#endif
		return 0;
	}

	#ifdef DEBUG
	printfUART("ok\n");
	#endif

	retval = MQTTSubscribe(&mqtt_client, (char*)mqtt_setup.sub_topic, QOS0, mqttMessageArrived);

	if (retval < 0){
		#ifdef DEBUG
		printfUART(" MQTT Subscribe failed : %d\n", retval);
		#endif
		return 0;
	}

	#ifdef DEBUG
	printfUART(" MQTT Subscribed\n");
	#endif

	return 1;
}

// обработка MQTT сообщений
uint8_t mqttHandle(void){
	uint8_t retval = 0;
	if ((retval = MQTTYield(&mqtt_client, mqtt_packet_connect_data.keepAliveInterval)) < 0){
		#ifdef DEBUG
		printfUART(" MQTT Yield error : %d\n", retval);
		#endif
		return 0;
	}
	return 1;
}

// отправка MQTT пакета
uint8_t mqttSend( char* str ){
	mqtt_message.qos = QOS0;
	mqtt_message.retained = 0;
	mqtt_message.dup = 0;
	mqtt_message.payload = str;
	mqtt_message.payloadlen = strlen(mqtt_message.payload);

	return MQTTPublish(&mqtt_client, (char*)mqtt_setup.pub_topic, &mqtt_message);
}

