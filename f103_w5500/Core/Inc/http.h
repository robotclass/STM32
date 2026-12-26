/*
 * http.h
 *
 *  Created on: Mar 23, 2025
 *      Author: oleg.evsegneev@gmail.com
 */

#ifndef INC_HTTP_H_
#define INC_HTTP_H_

#define HDR_OK 1
#define HDR_NFOUND 2
#define HDR_PLAIN 4
#define HDR_HTML 8
#define HDR_LENGTH 16
#define HDR_END 128

#define SEND_CHUNK 512

struct http_settings {
	char username[16];
	char password[16];
};

struct http_settings* httpGetSettings();

void httpResetSettings(void);
void httpSaveEEPROM(void);
void httpLoadEEPROM(void);

uint8_t httpInit(void);
void httpSendHeader(uint16_t parts, uint16_t length);
void httpRenderPage(char* page);
void httpSendPage();
void httpParseToken(char* token);
uint8_t httpHandle(void);
void httpProxyResponse(char* str);


#endif /* INC_HTTP_H_ */
