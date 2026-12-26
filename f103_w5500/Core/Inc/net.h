#pragma once
#include <stdint.h>
typedef struct {
    uint8_t flags, baud, mac[6], ip[4], mask[4], gateway[4], broker[4];
    uint16_t port;
    char client[8], user[16], password[16], pub[16], sub[16];
    char login[15], secret[15];
} Config;
enum { AUTO=1, DHCP_ENABLED=2, MQTT_ENABLED=4 };
extern Config config;
extern const Config defaults;
int validConfig(const Config *);
int configField(Config *,unsigned,const char *);
int configSave(const Config *);
int configLoad(Config *);
int number(const char *,unsigned);
void restartSoon(void);
void networkStart(void);
void networkPoll(void);
int factoryReset(void);
int storageError(void);

// Independent counters for DHCP transactions and MQTT sessions.
static inline uint32_t retryDelay(uint8_t *step){
    static const uint16_t seconds[]={3,5,10,30,60,120,300};
    uint32_t delay=1000U*seconds[*step];
    if(*step+1U<sizeof seconds/sizeof seconds[0]) ++*step;
    return delay;
}
