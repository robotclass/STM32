#include "main.h"
#include "defines.h"
#include "net.h"
#include "mqtt.h"
#include "socket.h"
#include "MQTTClient.h"
#include <string.h>

#define SN SOCKET_MQTT
static enum {IDLE,TCP,CONNACK_WAIT,SUBACK_WAIT,CONNECTED} state;
static uint8_t rx[768],tx[600];
static unsigned used,queued;
static uint32_t since,lastTx,pingAt,ackAt;
static uint16_t seq=1,waiting;
static uint8_t ping,retryStep;
static uint32_t retryStart,retryWait;
static char availability[32];

void mqttStop(void){
    state=IDLE;
    since=HAL_GetTick();
    ping=0;
    queued=used=waiting=0;
}
static void drop(void){
    close(SN);
    mqttStop();
    retryStart=HAL_GetTick();
    retryWait=retryDelay(&retryStep);
}
static int queue(int n){
    if(n<=0||n>(int)sizeof tx) return 0;
    queued=n;
    return 1;
}
static int publish(char *topic,const char *data,int retain){
    if(queued||waiting) return -1;
    MQTTString name=MQTTString_initializer;
    name.cstring=topic;
    if(++seq==0) seq=1;
    if(!queue(MQTTSerialize_publish(tx,sizeof tx,0,1,retain,seq,name,
                (unsigned char*)data,strlen(data)))) return -1;
    waiting=seq;ackAt=HAL_GetTick();
    return 0;
}
static char outbox[2][FIFO_BUF_SIZE];
static unsigned head,count;
int mqttSend(const char *s){
    if(state!=CONNECTED||count==2||strlen(s)>=FIFO_BUF_SIZE) return -1;
    strcpy(outbox[(head+count)%2],s);
    count++;
    return 0;
}
static int connectPacket(void){
    MQTTPacket_connectData opt=MQTTPacket_connectData_initializer;
    opt.MQTTVersion=4;
    opt.keepAliveInterval=MQTT_KEEP_ALIVE;
    opt.cleansession=1;
    opt.clientID.cstring=config.client;
    if(config.user[0]) opt.username.cstring=config.user;
    if(config.password[0]) opt.password.cstring=config.password;
    snprintf(availability,sizeof availability,"%s/status",config.pub);
    opt.willFlag=1;
    opt.will.topicName.cstring=availability;
    opt.will.message.cstring="offline";
    opt.will.retained=1;opt.will.qos=1;
    return queue(MQTTSerialize_connect(tx,sizeof tx,&opt));
}
static unsigned be16(const uint8_t *p){return (p[0]<<8)|p[1];}
static int packet(unsigned header,uint8_t *p,unsigned n){
    if(state==CONNACK_WAIT){
        if(header!=0x20||n!=2||p[0]||p[1]) return 0;
        MQTTString name=MQTTString_initializer;
        name.cstring=config.sub;
        char qos=1;
        state=SUBACK_WAIT;since=HAL_GetTick();
        return queue(MQTTSerialize_subscribe(tx,sizeof tx,0,1,1,&name,&qos));
    }
    if(state==SUBACK_WAIT){
        if(header!=0x90||n!=3||be16(p)!=1||p[2]>1) return 0;
        state=CONNECTED;
        retryStep=0;
        ledSignal(3);
        return publish(availability,"online",1)==0;
    }
    if(header==0xd0&&n==0){ping=0;return 1;}
    if(header==0x40&&n==2&&waiting&&be16(p)==waiting){waiting=0;return 1;}
    if((header>>4)!=3||n<2) return 0;
    unsigned len=be16(p),qos=(header>>1)&3;
    if(qos>1||len!=strlen(config.sub)||n<2+len+2*qos||memcmp(p+2,config.sub,len)) return 0;
    p+=2+len;n-=2+len;
    if(qos){
        if(!be16(p)) return 0;
        tx[0]=0x40;tx[1]=2;tx[2]=p[0];tx[3]=p[1];queued=4;
        p+=2;n-=2;
    }
    // Retained messages delivered after subscription are never commands.
    if(!(header&1)&&n&&n<=UART_MAX_PAYLOAD){
        if(!sendUART(p,n)) return 0;
        // The relay returns its actual state on I, and the effective mapping on Y.
        if(n>=3 && p[n-1]=='\n' && !memchr(p,'\n',n-1)){
            if(p[0]=='S' && !sendUART((const uint8_t*)"I\n",2)) return 0;
            if(p[0]=='U' && !sendUART((const uint8_t*)"Y\n",2)) return 0;
        }
        blink();
    }
    return 1;
}
static int receivePacket(void){
    unsigned available=getSn_RX_RSR(SN);
    if(available&&used<sizeof rx){
        if(available>sizeof rx-used) available=sizeof rx-used;
        int r=recv(SN,rx+used,available);
        if(r<0) return 0;
        used+=r;
    }
    if(used<2) return 1;
    unsigned n=rx[1]&127,start=2;
    if(rx[1]&128){
        if(used<3) return 1;
        if(rx[2]&128) return 0;
        n+=rx[2]*128;start++;
    }
    if(n>sizeof rx-start) return 0;
    if(used<n+start) return 1;
    if(!packet(rx[0],rx+start,n)) return 0;
    used-=start+n;
    memmove(rx,rx+start+n,used);
    return 1;
}
void mqttPoll(void){
    uint32_t now=HAL_GetTick();
    if(state==IDLE){
        if(now-retryStart<retryWait) return;
        retryWait=0;
        head=count=0;
        if(socket(SN,Sn_MR_TCP,0,SF_IO_NONBLOCK)!=SN||
           connect(SN,config.broker,config.port)<0){drop();return;}
        state=TCP;since=now;return;
    }
    uint8_t status=getSn_SR(SN);
    if(state!=CONNECTED&&now-since>5000){drop();return;}
    if(state==TCP){
        if(status==SOCK_CLOSED){drop();return;}
        if(status!=SOCK_ESTABLISHED) return;
        if(!connectPacket()){drop();return;}
        state=CONNACK_WAIT;since=now;
    }
    if(status!=SOCK_ESTABLISHED||(waiting&&now-ackAt>5000)||
       (ping&&now-pingAt>10000)||(now-lastTx>55000U&&state==CONNECTED)){drop();return;}
    if(queued){
        int n=send(SN,tx,queued);
        if(n<0||(n>0&&(unsigned)n!=queued)){drop();return;}
        if(n>0){queued=0;lastTx=now;}
        return;
    }
    if(!receivePacket()){drop();return;}
    if(state!=CONNECTED||queued) return;
    if(!waiting&&count){
        if(publish(config.pub,outbox[head],0)<0){drop();return;}
        head=(head+1)%2;count--;
    }else if(!ping&&now-lastTx>=25000){
        tx[0]=0xc0;tx[1]=0;queued=2;ping=1;pingAt=now;
    }
}
