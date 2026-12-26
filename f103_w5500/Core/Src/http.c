/*
 * http.c
 *
 *  Created on: Mar 23, 2025
 *      Author: oleg.evsegneev@gmail.com
 */

#include <string.h>
#include <stdlib.h>
#include "defines.h"
#include "socket.h"
#include "http.h"
#include "main.h"
#include "mqtt.h"
#include "html.h"
#include "net.h"

struct http_settings http_setup;

struct http_settings* httpGetSettings(){
	return &http_setup;
}

char page[4096];

// преобразование символа вида 0..F в нибл
uint8_t hex2byte(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return 10 + c - 'A';
    if (c >= 'a' && c <= 'f') return 10 + c - 'a';
    return 0;
}

// преобразование строки вида A0010F в массив байт
uint16_t hex2bytes(const char* source, uint8_t* target) {
    uint16_t len = strlen(source);
    if( len % 2 != 0 ){
        return 0;
    }

    for( size_t i = 0; i < len; i += 2 ){
        uint8_t high_nibble = hex2byte(source[i]);
        uint8_t low_nibble = hex2byte(source[i + 1]);
        target[i / 2] = (high_nibble << 4) | low_nibble;
    }

    return len / 2;
}

// декодирование спецсимволов URL
void urlDecode(char *str) {
    char *src = str;
    char *dst = str;

    while (*src) {
        if (*src == '%' && src[1] && src[2]) {
            char hex[3] = {src[1], src[2], '\0'};
            *dst = (char)strtol(hex, NULL, 16);
            src += 3;
        } else if (*src == '+') {
            *dst = ' ';
            src++;
        } else {
            *dst = *src;
            src++;
        }
        dst++;
    }
    *dst = '\0';
}

/*
uint8_t char2base64(char c) {
    if (c >= 'A' && c <= 'Z') return c - 'A';        // 0-25
    if (c >= 'a' && c <= 'z') return c - 'a' + 26;   // 26-51
    if (c >= '0' && c <= '9') return c - '0' + 52;    // 52-61
    if (c == '+') return 62;
    if (c == '/') return 63;
    if (c == '=') return 64; // Специальное значение для паддинга
    return 255; // Некорректный символ
}
*/

// декодирование base64
const uint8_t B64index[256] = { 0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0, 62, 63, 62, 62, 63, 52, 53, 54, 55,
56, 57, 58, 59, 60, 61,  0,  0,  0,  0,  0,  0,  0,  0,  1,  2,  3,  4,  5,  6,
7,  8,  9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25,  0,
0,  0,  0, 63,  0, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40,
41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51 };

uint16_t base64Decode(const char *src, char *dst, uint16_t len){
    unsigned char* p = (unsigned char*)src;
    uint8_t pad = len > 0 && (len % 4 || p[len - 1] == '=');
    const size_t L = ((len + 3) / 4 - pad) * 4;
    const size_t out_len = ((L / 4U) * 3U) + pad;

    for (size_t i = 0, j = 0; i < L; i += 4){
        uint32_t n = B64index[p[i]] << 18 | B64index[p[i + 1]] << 12 | B64index[p[i + 2]] << 6 | B64index[p[i + 3]];
        dst[j++] = n >> 16;
        dst[j++] = n >> 8 & 0xFF;
        dst[j++] = n & 0xFF;
    }
    if (pad){
    	uint32_t n = B64index[p[L]] << 18 | B64index[p[L + 1]] << 12;
        //uint16_t dst_len = strlen(dst);
        dst[out_len - 1] = n >> 16;

        if (len > L + 2 && p[L + 2] != '='){
            n |= B64index[p[L + 2]] << 6;
            dst[out_len] = n >> 8 & 0xFF;
            dst[out_len+1] = '\0';
        }
    }
    return out_len;
}

// сброс настроек
void httpResetSettings(void){
	strcpy((char*)(http_setup.username), HTTP_USERNAME);
	strcpy((char*)(http_setup.password), HTTP_PASSWORD);
}

// сохранение в EEPROM
void httpSaveEEPROM(void){
	storeEEPROM(EEPROM_HTTP_USERNAME, 1, (uint8_t*)http_setup.username, 8);
	storeEEPROM(EEPROM_HTTP_USERNAME+8, 1, (uint8_t*)http_setup.username+8, 8);

	storeEEPROM(EEPROM_HTTP_PASSWORD, 1, (uint8_t*)http_setup.password, 8);
	storeEEPROM(EEPROM_HTTP_PASSWORD+8, 1, (uint8_t*)http_setup.password+8, 8);
}

// чтение из EEPROM
void httpLoadEEPROM(void){
	storeEEPROM(EEPROM_HTTP_USERNAME, 0, (uint8_t*)http_setup.username, 8);
	storeEEPROM(EEPROM_HTTP_USERNAME+8, 0, (uint8_t*)http_setup.username+8, 8);

	storeEEPROM(EEPROM_HTTP_PASSWORD, 0, (uint8_t*)http_setup.password, 8);
	storeEEPROM(EEPROM_HTTP_PASSWORD+8, 0, (uint8_t*)http_setup.password+8, 8);
}

// инициализация HTTP
uint8_t httpInit(){
	#ifdef DEBUG
	printfUART("Creating HTTP socket...");
	#endif
    uint8_t http_socket = HTTP_SOCKET;
    uint8_t code = socket(http_socket, Sn_MR_TCP, HTTP_PORT, 0);
    if(code != http_socket) {
		#ifdef DEBUG
    	printfUART("socket() failed, code = %d\n", code);
		#endif
        return 0;
    }

    listen(http_socket);

    #ifdef DEBUG
    printfUART("ok\nHTTP socket created, listening...\n");
	#endif

    return 1;
}

// отправка HTTP заголовков
// parts - регистр заголовоков HDR_OK | HDR_TEXT_PLAIN и т.п.
// length - длина тела
void httpSendHeader(uint16_t parts, uint16_t length){
	char header[128];
	header[0] = '\0';
	for(uint8_t i=0; i<16; i++){
		if( parts & (1<<i) ){
			switch( 1<<i ){
			case HDR_OK:
				strcat(header, header_ok);
				break;
			case HDR_NFOUND:
				strcat(header, header_not_found);
				break;
			case HDR_PLAIN:
			    strcat(header, header_text_plain);
				break;
			case HDR_HTML:
				strcat(header, header_text_html);
				break;
			case HDR_LENGTH:
			    sprintf(header+strlen(header), header_length, length);
				break;
			}
		}
	}
    strcat(header, header_end);

    send(HTTP_SOCKET, (uint8_t*)header, strlen(header));
	#ifdef DEBUG
    printfUART("HTTP Header sent: %d\n", strlen(header));
    printfUART("%s\n", header);
	#endif
}

// сборка страницы
void httpRenderPage( char* page ){
	page[0] = '\0';

    char checked_net_dhcp[8] = {0};
    if( net_dhcp ){
    	strcpy(checked_net_dhcp, "checked");
    }

    char checked_net_mqtt[8] = {0};
    if( net_mqtt ){
    	strcpy(checked_net_mqtt, "checked");
    }

    uint8_t v = 10 + VERSION;
    uint8_t v_1 = v / 10;
    uint8_t v_2 = v % 10;

	strcat(page, html_header);
	strcat(page, html_css);

	strcat(page, html_body[0]);
    sprintf(page + strlen(page), html_body[1], v_1, v_2);
	strcat(page, html_body[2]);
    sprintf(page + strlen(page), html_body[3], checked_net_dhcp);
	sprintf(page + strlen(page), html_body[4], net_info.mac[0], net_info.mac[1], net_info.mac[2], net_info.mac[3], net_info.mac[4], net_info.mac[5]);
    sprintf(page + strlen(page), html_body[5], net_info.ip[0], net_info.ip[1], net_info.ip[2], net_info.ip[3]);
    sprintf(page + strlen(page), html_body[6], net_info.sn[0], net_info.sn[1], net_info.sn[2], net_info.sn[3]);
    sprintf(page + strlen(page), html_body[7], net_info.gw[0], net_info.gw[1], net_info.gw[2], net_info.gw[3]);

	strcat(page, html_body[8]);
	sprintf(page + strlen(page), html_body[9], http_setup.username);
    sprintf(page + strlen(page), html_body[10], http_setup.password);

    sprintf(page + strlen(page), html_body[11], checked_net_mqtt);
    sprintf(page + strlen(page), html_body[12], mqttGetSettings()->sub_topic);
    sprintf(page + strlen(page), html_body[13], mqttGetSettings()->pub_topic);
	sprintf(page + strlen(page), html_body[14], mqttGetSettings()->port);
    sprintf(page + strlen(page), html_body[15], mqttGetSettings()->broker_ip[0], mqttGetSettings()->broker_ip[1], mqttGetSettings()->broker_ip[2], mqttGetSettings()->broker_ip[3]);
    sprintf(page + strlen(page), html_body[16], mqttGetSettings()->client_id);
	sprintf(page + strlen(page), html_body[17], mqttGetSettings()->username);
    sprintf(page + strlen(page), html_body[18], mqttGetSettings()->password);
	strcat(page, html_body[19]);

	uint8_t idx = 0;
	while( html_js[idx] != NULL ){
		strcat(page + strlen(page), html_js[idx]);
		idx++;
	}

	strcat(page, html_footer);
}

// отправка страницы
void httpSendPage(){
	// отправка заголовков
	httpSendHeader( HDR_OK | HDR_HTML | HDR_LENGTH, strlen(page) );

	// отправка тела
	uint16_t tail = strlen(page);
	uint16_t sent = 0;
	while( tail > 0 ){
		if( tail < SEND_CHUNK ){
			send(HTTP_SOCKET, (uint8_t*)page + sent, tail);
			#ifdef DEBUG
			printfUART("HTTP Content sent: %d\n", tail);
			#endif
			break;
		}
		send(HTTP_SOCKET, (uint8_t*)page + sent, SEND_CHUNK);
		#ifdef DEBUG
		printfUART("HTTP Content sent: %d\n", SEND_CHUNK);
		#endif
		sent += SEND_CHUNK;
		tail -= SEND_CHUNK;
	}
}

void httpProxyResponse(char* str){
	httpSendHeader( HDR_OK | HDR_PLAIN | HDR_LENGTH, strlen(str) );
    send(HTTP_SOCKET, (uint8_t*)str, strlen(str));
}

// разбор строки вида x=4&y=6&.. с изменением настроек
void httpParseToken( char* token ){
	uint8_t cmd;
	char key[8];
	char value[24];

	char *delimiter_pos = strchr(token, '=');
    if (delimiter_pos != NULL) {
        // копируем часть строки до '=' в key
        strncpy(key, token, delimiter_pos - token);
        key[delimiter_pos - token] = '\0';

        // копируем часть строки после '=' в value
        strcpy(value, delimiter_pos + 1);
    }

    cmd = atoi(key);

	#ifdef DEBUG
    printfUART("HTTP token: %d=%s\n", cmd, value);
	#endif

    switch(cmd){
    case UART_CMD_NET_DHCP:
    	net_dhcp = atoi(value);
    	switch( net_dhcp ){
    		case 0: net_info.dhcp = NETINFO_STATIC; break;
    		case 1: net_info.dhcp = NETINFO_DHCP; break;
    	}
    	break;
    case UART_CMD_NET_MQTT:
    	net_mqtt = atoi(value);
       	break;
    case UART_CMD_NET_MAC:
    	scanMAC(value, net_info.mac);
        break;
    case UART_CMD_NET_IP:
    	scanIP(value, net_info.ip);
    	break;
    case UART_CMD_NET_MASK:
    	scanIP(value, net_info.sn);
    	break;
    case UART_CMD_NET_GATEWAY:
    	scanIP(value, net_info.gw);
    	break;

    case UART_CMD_HTTP_USR:
    	strcpy((char*)(http_setup.username), value);
    	break;
    case UART_CMD_HTTP_PWD:
    	strcpy((char*)(http_setup.password), value);
    	break;

    case UART_CMD_MQTT_SUBT:
    	strcpy((char*)(mqttGetSettings()->sub_topic), value);
    	break;
    case UART_CMD_MQTT_PUBT:
    	strcpy((char*)(mqttGetSettings()->pub_topic), value);
    	break;
    case UART_CMD_MQTT_PORT:
    	mqttGetSettings()->port = atoi(value);
    	break;
    case UART_CMD_MQTT_BROKER:
    	scanIP(value, mqttGetSettings()->broker_ip);
    	break;
    case UART_CMD_MQTT_USR:
    	strcpy((char*)(mqttGetSettings()->username), value);
    	break;
    case UART_CMD_MQTT_PWD:
    	strcpy((char*)(mqttGetSettings()->password), value);
    	break;
    case UART_CMD_MQTT_CLIENTID:
    	strcpy((char*)(mqttGetSettings()->client_id), value);
    	break;

    case UART_CMD_EEPROM_RESET:
        send(HTTP_SOCKET, (uint8_t*)header_ok, strlen(header_ok));
        disconnect(HTTP_SOCKET);
        close(HTTP_SOCKET);

        resetEEPROM();
    	break;
    case UART_CMD_EEPROM_SAVE:
        send(HTTP_SOCKET, (uint8_t*)header_ok, strlen(header_ok));
        disconnect(HTTP_SOCKET);
        close(HTTP_SOCKET);

        saveEEPROM();
    	NVIC_SystemReset();
    	break;
    case UART_CMD_RESET:
        send(HTTP_SOCKET, (uint8_t*)header_ok, strlen(header_ok));
        disconnect(HTTP_SOCKET);
        close(HTTP_SOCKET);

        NVIC_SystemReset();
    	break;
    }
}

// выделение последней части URL в GET строке
// source - строка вида GET /bin/A0FF
// action - строка вида /bin/
char* extractPayload(char* source, const char* action){
	char *payload_start = strstr((char*)source, action);
    payload_start += strlen(action);

    const char *payload_end = strchr((char*)payload_start, ' ');

    uint16_t payload_len = payload_end - payload_start;
    if( payload_len > UART_MAX_PAYLOAD ){
		#ifdef DEBUG
    	printfUART("Error: payload too big %d\n", payload_len);
		#endif
    	httpSendHeader( HDR_NFOUND | HDR_PLAIN | HDR_LENGTH, strlen(html_error) );
        send(HTTP_SOCKET, (uint8_t*)html_error, strlen(html_error));
    	return 0;
    } else
    if( !payload_len ){
		#ifdef DEBUG
    	printfUART("Error: empty payload\n");
		#endif
    	httpSendHeader( HDR_NFOUND | HDR_PLAIN | HDR_LENGTH, strlen(html_error) );
        send(HTTP_SOCKET, (uint8_t*)html_error, strlen(html_error));
    	return 0;
    }

    payload_start[payload_len] = '\0';
    return payload_start;
}

// проверка логина/пароля
uint8_t validateCredentials( const char *auth_header ){
    char decoded[64] = {0};
    char* str_end = strchr(auth_header, '\r');

    int len = base64Decode(auth_header, decoded, str_end-auth_header);

    if(len <= 0) return 0;

    char *colon = strchr(decoded, ':');
    if(colon == NULL) return 0;

    *colon = '\0';
    const char *username = decoded;
    const char *password = colon + 1;

    if(strcmp(username, http_setup.username) != 0) return 0;
    if(strcmp(password, http_setup.password) != 0) return 0;

    return 1;
}

// обработка HTTP запросов
uint8_t httpHandle(){
    uint8_t buffer[HTTP_BUF_MAX_SIZE];
    uint16_t len = 0;
    uint8_t status;

    status = getSn_SR(HTTP_SOCKET);
    switch( status ) {
    case SOCK_ESTABLISHED:
        len = getSn_RX_RSR(HTTP_SOCKET);
        //printfUART("len %d\n", len);
        if (len > 0) {
        	len = recv(HTTP_SOCKET, buffer, len);
            buffer[len] = '\0';

            // авторизация только при непустом пароле
            if( strlen(http_setup.password) ){
				#ifdef DEBUG
            	printfUART("HTTP Auth\n");
				#endif
            	if( strstr((char*)buffer, "Authorization: Basic ") == NULL) {
					#ifdef DEBUG
            		printfUART("Request auth\n");
					#endif
            		send(HTTP_SOCKET, (uint8_t*)header_auth, strlen(header_auth));
            		break;

            	} else {
            		char *auth = strstr((char*)buffer, "Authorization: Basic ");
            		auth += 21;

            		if( !validateCredentials(auth) ){
						#ifdef DEBUG
            			printfUART("Access denied\n");
						#endif
            			send(HTTP_SOCKET, (uint8_t*)header_auth, strlen(header_auth));
            			//send(HTTP_SOCKET, (uint8_t*)header_unauth, strlen(header_unauth));
            			break;
            		}
            	}
            }

            if (strstr((char*)buffer, "POST")) {
				#ifdef DEBUG
            	printfUART("HTTP POST\n");
				#endif

                // ищем начало тела запроса (двойной перевод строки)
                char *body = strstr((char*)buffer, "\r\n\r\n");
                if (body != NULL) {
                    body += 4; // пропускаем "\r\n\r\n"

                    urlDecode(body);
                    // теперь body указывает на начало данных POST-запроса
					#ifdef DEBUG
                    printfUART("POST Data: %s\n", body);
					#endif

                    char *token = strtok(body, "&");
                    while (token != NULL) {
                        httpParseToken(token);
                        token = strtok(NULL, "&");
                    }
                    httpRenderPage(page);
                    httpSendPage();
                }
            } else

            if( strstr((char*)buffer, "GET /proxy/") ){
				#ifdef DEBUG
            	printfUART("HTTP GET proxy\n");
				#endif

            	char* payload = extractPayload((char*)buffer, "/proxy/");
            	if( !payload )
            		return 0;

                sendUART( (uint8_t*)payload, strlen(payload) );
                break;

            	//httpSendHeader( HDR_OK | HDR_PLAIN | HDR_LENGTH, strlen(html_status_ok) );
                //send(HTTP_SOCKET, (uint8_t*)html_status_ok, strlen(html_status_ok));
            } else

            if( strstr((char*)buffer, "GET /str/") ){
    			#ifdef DEBUG
                printfUART("HTTP GET str\n");
    			#endif

                char* payload = extractPayload((char*)buffer, "/str/");
                if( !payload )
                	return 0;

                sendUART( (uint8_t*)payload, strlen(payload) );
                //break;

                httpSendHeader( HDR_OK | HDR_PLAIN | HDR_LENGTH, strlen(html_status_ok) );
                send(HTTP_SOCKET, (uint8_t*)html_status_ok, strlen(html_status_ok));
            } else

            if( strstr((char*)buffer, "GET /bin/") ){
				#ifdef DEBUG
            	printfUART("HTTP GET bin\n");
				#endif

            	char* payload = extractPayload((char*)buffer, "/bin/");
            	if( !payload )
            		return 0;

                uint8_t data[UART_MAX_PAYLOAD];
                uint8_t byte_count = hex2bytes(payload, data);
                if( byte_count ){
                	sendUART( data, byte_count );
                }

            	httpSendHeader( HDR_OK | HDR_PLAIN | HDR_LENGTH, strlen(html_status_ok) );

                send(HTTP_SOCKET, (uint8_t*)html_status_ok, strlen(html_status_ok));
            } else

            if (strstr((char*)buffer, "GET / ")) {
				#ifdef DEBUG
            	printfUART("HTTP GET root\n");
				#endif
            	httpRenderPage(page);
            	httpSendPage();
            } else

            if (strstr((char*)buffer, "GET /status ")) {
				#ifdef DEBUG
            	printfUART("HTTP GET Status\n");
				#endif

            	httpSendHeader( HDR_OK | HDR_PLAIN | HDR_LENGTH, strlen(html_status_ok) );

                send(HTTP_SOCKET, (uint8_t*)html_status_ok, strlen(html_status_ok));
            } else

            if (strstr((char*)buffer, "GET /favicon.ico")) {
            	httpSendHeader( HDR_NFOUND | HDR_PLAIN | HDR_LENGTH, strlen(html_not_found) );

                send(HTTP_SOCKET, (uint8_t*)html_not_found, strlen(html_not_found));
            }

            disconnect(HTTP_SOCKET);
        }
        break;
    case SOCK_CLOSE_WAIT:
    	disconnect(HTTP_SOCKET);
    	break;
    case SOCK_CLOSED:
        uint8_t code = socket(HTTP_SOCKET, Sn_MR_TCP, HTTP_PORT, 0);
        if(code != HTTP_SOCKET) {
    		#ifdef DEBUG
        	printfUART("socket() failed, code = %d\n", code);
    		#endif
            break;
        }
    	break;
	case SOCK_INIT:
		listen(HTTP_SOCKET);
		break;
	case SOCK_LISTEN:
		break;
	default :
		break;
    }

    return 1;
}
