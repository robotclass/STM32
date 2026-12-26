#include "main.h"
#include "defines.h"
#include "net.h"
#include <string.h>
#include <stdlib.h>
extern I2C_HandleTypeDef hi2c1;
Config config;
const Config defaults={AUTO|DHCP_ENABLED,DEFAULT_BAUD,NET_MAC,NET_IP,NET_MASK,NET_GATEWAY,
    MQTT_BROKER,MQTT_PORT,MQTT_CLIENT_ID,MQTT_USERNAME,MQTT_PASSWORD,
    MQTT_PUBLISH_TOPIC,MQTT_SUBSCRIBE_TOPIC,HTTP_USERNAME,HTTP_PASSWORD};

int number(const char *s,unsigned max){
    unsigned n=0;
    if(!*s) return -1;
    while(*s){
        if(*s<'0'||*s>'9') return -1;
        n=n*10+(*s++-'0');
        if(n>max) return -1;
    }
    return (int)n;
}
static int address(uint8_t *dst,const char *s,int mac){
    uint8_t a[6];
    unsigned count=mac?6:4;
    for(unsigned i=0;i<count;i++){
        const char *start=s;
        unsigned v=0;
        while(*s && *s!=(mac?':':'.')){
            char c=*s++;
            unsigned d;
            if(c>='0'&&c<='9') d=c-'0';
            else if(mac && c>='a'&&c<='f') d=c-'a'+10;
            else if(mac && c>='A'&&c<='F') d=c-'A'+10;
            else return 0;
            v=v*(mac?16:10)+d;
            if(v>255 || s-start>(mac?2:3)) return 0;
        }
        if(start==s || (!!*s)!=(i+1<count)) return 0;
        a[i]=v;
        if(*s) s++;
    }
    memcpy(dst,a,count);
    return 1;
}
static int field(char *dst,unsigned size,const char *s){
    if(strlen(s)>=size) return 0;
    memset(dst,0,size);
    strcpy(dst,s);
    return 1;
}
int configField(Config *c,unsigned k,const char *s){
    switch(k){
    case UART_CMD_NET_DHCP:
    case UART_CMD_NET_MQTT:{
        int n=number(s,1),bit=k==UART_CMD_NET_DHCP?DHCP_ENABLED:MQTT_ENABLED;
        if(n<0) return 0;
        c->flags=(c->flags & ~bit)|(n?bit:0);
        return 1;
    }
    case UART_CMD_NET_MAC:return address(c->mac,s,1);
    case UART_CMD_NET_IP:return address(c->ip,s,0);
    case UART_CMD_NET_GATEWAY:return address(c->gateway,s,0);
    case UART_CMD_NET_MASK:return address(c->mask,s,0);
    case UART_CMD_MQTT_BROKER:return address(c->broker,s,0);
    case UART_CMD_MQTT_PORT:{
        int n=number(s,65535);
        if(n<=0) return 0;
        c->port=n;return 1;
    }
#define STRING_FIELD(key,name) case key:return field(c->name,sizeof c->name,s)
    STRING_FIELD(UART_CMD_MQTT_CLIENTID,client);
    STRING_FIELD(UART_CMD_MQTT_SUBT,sub);
    STRING_FIELD(UART_CMD_MQTT_PUBT,pub);
    STRING_FIELD(UART_CMD_MQTT_USR,user);
    STRING_FIELD(UART_CMD_MQTT_PWD,password);
    STRING_FIELD(UART_CMD_HTTP_USR,login);
    STRING_FIELD(UART_CMD_HTTP_PWD,secret);
    default:return 0;
    }
}
static int unicast(const uint8_t *a){return a[0] && a[0]<224 && a[0]!=127;}
int validConfig(const Config *c){
    if((c->flags&~7)||c->baud>6||!c->port||(c->mac[0]&1)||!memcmp(c->mac,(uint8_t[6]){0},6)) return 0;
    if(!(c->flags&DHCP_ENABLED)){
        uint32_t mask=0;
        for(int i=0;i<4;i++) mask=(mask<<8)|c->mask[i];
        if(!unicast(c->ip)||!mask||((~mask)&(1U+~mask))) return 0;
        if(memcmp(c->gateway,(uint8_t[4]){0},4)&&!unicast(c->gateway)) return 0;
    }
    const char *strings[]={c->user,c->password,c->client,c->pub,c->sub,c->login,c->secret};
    for(unsigned i=0;i<7;i++)
        for(const unsigned char *s=(const unsigned char*)strings[i];*s;s++)
            if(*s<32||*s==127) return 0;
    if((c->flags&MQTT_ENABLED) && !strncmp(c->sub,c->pub,strlen(c->pub)) &&
       !strcmp(c->sub+strlen(c->pub),"/status")) return 0;
    if(!*c->login||strchr(c->login,':')||!*c->secret) return 0;
    return !(c->flags&MQTT_ENABLED) || (unicast(c->broker)&&*c->client&&*c->sub&&*c->pub&&
        !strpbrk(c->pub,"+#")&&!strpbrk(c->sub,"+#")&&strcmp(c->sub,c->pub)&&
        (*c->user||!*c->password));
}

// Two 128-byte banks. Bytes 0..6 are metadata, bytes 7..127 are payload.
// Strings omit the final NUL on media. No compiler-dependent structure layout.
static uint16_t crc(const uint8_t *p,unsigned n){
    uint16_t v=0xffff;
    while(n--){
        v^=*p++<<8;
        for(int i=0;i<8;i++) v=(v<<1)^((v&0x8000)?0x1021:0);
    }
    return v;
}
static void encode(uint8_t *b,const Config *c,uint8_t gen){
    b[0]=0xd2;b[1]=2;b[2]=gen;
    b[7]=c->flags;b[8]=c->baud;
#define PUT(i,f,n) memcpy(b+i,c->f,n)
    PUT(9,mac,6);PUT(15,ip,4);PUT(19,mask,4);PUT(23,gateway,4);PUT(27,broker,4);
    b[31]=c->port;b[32]=c->port>>8;
    PUT(33,client,7);PUT(40,user,15);PUT(55,password,15);PUT(70,pub,15);
    PUT(85,sub,15);PUT(100,login,14);PUT(114,secret,14);
    b[3]=crc(b+7,26);b[4]=crc(b+33,67);
    b[5]=b[6]=0;
    uint16_t sum=crc(b,128);
    b[5]=sum;b[6]=sum>>8;
}
static int decode(uint8_t *b,Config *c){
    uint16_t sum=b[5]|(b[6]<<8);
    b[5]=b[6]=0;
    int ok=b[0]==0xd2&&b[1]==2&&crc(b,128)==sum&&
        (uint8_t)crc(b+7,26)==b[3]&&(uint8_t)crc(b+33,67)==b[4];
    b[5]=sum;b[6]=sum>>8;
    if(!ok) return 0;
    *c=(Config){.flags=b[7],.baud=b[8],.port=b[31]|(b[32]<<8)};
#define GET(i,f,n) memcpy(c->f,b+i,n)
    GET(9,mac,6);GET(15,ip,4);GET(19,mask,4);GET(23,gateway,4);GET(27,broker,4);
    GET(33,client,7);GET(40,user,15);GET(55,password,15);GET(70,pub,15);
    GET(85,sub,15);GET(100,login,14);GET(114,secret,14);
    return validConfig(c);
}
static int readAt(unsigned addr,uint8_t *b,unsigned len){
    for(int i=0;i<3;i++){
        if(HAL_I2C_Mem_Read(&hi2c1,EEPROM_I2C_ADDRESS,addr,I2C_MEMADD_SIZE_8BIT,b,len,40)==HAL_OK) return 1;
        HAL_Delay(2);
    }
    return 0;
}
static int pageWrite(unsigned addr,uint8_t *b){
    uint8_t verify[8];
    if(HAL_I2C_Mem_Write(&hi2c1,EEPROM_I2C_ADDRESS,addr,I2C_MEMADD_SIZE_8BIT,b,8,20)!=HAL_OK) return 0;
    for(int i=0;i<12;i++){
        HAL_Delay(1);
        if(HAL_I2C_IsDeviceReady(&hi2c1,EEPROM_I2C_ADDRESS,1,5)==HAL_OK)
            return readAt(addr,verify,8)&&!memcmp(verify,b,8);
    }
    return 0;
}
static uint8_t banks[2][128],good[2],active;
static int scan(Config *out){
    Config a,b;
    int ra=readAt(0,banks[0],128),rb=readAt(128,banks[1],128);
    good[0]=ra&&decode(banks[0],&a);
    good[1]=rb&&decode(banks[1],&b);
    active=good[1]&&(!good[0]||(uint8_t)(banks[1][2]-banks[0][2])<128);
    if(good[active]) *out=active?b:a;
    return ra&&rb;
}
static int storageFault;
int storageError(void){return storageFault;}
int configLoad(Config *out){
    int readable=scan(out);
    // Old format or blank EEPROM is normal on first start.
    storageFault=!readable || (good[0]!=good[1]) ||
        (!good[active] && (banks[0][0]==0xd2 || banks[1][0]==0xd2));
    return good[active];
}
static int commit(unsigned slot,uint8_t *b){
    unsigned base=128*slot;
    uint8_t blank[8]={0};
    if(!pageWrite(base,blank)) return 0;
    for(unsigned i=8;i<128;i+=8) if(!pageWrite(base+i,b+i)) return 0;
    return pageWrite(base,b)&&readAt(base,banks[slot],128)&&!memcmp(b,banks[slot],128);
}
static int saveBanks(const Config *next){
    Config old;
    uint8_t b[128];
    if(!validConfig(next)||!scan(&old)) return 0;
    uint8_t gen=good[active]?banks[active][2]:0;
    encode(b,next,gen);
    if(good[0]&&good[1]&&!memcmp(b,banks[active],128)) return 1;
    encode(b,next,gen+1);
    if(!commit(active^1,b)) return 0;
    if(!good[active]){
        encode(b,next,gen+2);
        if(!commit(active,b)) return 0;
    }
    return 1;
}

// An explicit reset must replace the backup too.
static int resetBanks(void){
    Config old;
    if(!configSave(&defaults)||!scan(&old)||!good[active]) return 0;
    uint8_t b[128];
    encode(b,&defaults,banks[active][2]+1);
    return commit(active^1,b);
}

int configSave(const Config *next){
    if(!validConfig(next)) return 0;
    storageFault=!saveBanks(next);
    return !storageFault;
}
int factoryReset(void){
    storageFault=!resetBanks();
    if(!storageFault) resetIndicator();
    return !storageFault;
}
