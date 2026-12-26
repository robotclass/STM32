#include "main.h"
#include "defines.h"
#include "socket.h"
#include "http.h"
#include "net.h"
#include "html.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <strings.h>

#define HS HTTP_SOCKET
static char request[2049],page[4608],header[224];
static unsigned filled,length,sent,headerLen;
static uint32_t opened;
static int responding,proxy,reboot,connected;

static int append(const char *fmt,...){
    va_list ap;
    va_start(ap,fmt);
    int n=vsnprintf(page+length,sizeof page-length,fmt,ap);
    va_end(ap);
    if(n<0||(unsigned)n>=sizeof page-length) return 0;
    length+=n;
    return 1;
}
static int escaped(const char *fmt,const char *s){
    char buf[100],*p=buf;
    for(;*s;s++){
        const char *entity=NULL;
        switch(*s){
        case '&':entity="&amp;";break;
        case '"':entity="&quot;";break;
        case '<':entity="&lt;";break;
        case '>':entity="&gt;";break;
        }
        if(entity){strcpy(p,entity);p+=strlen(p);}else *p++=*s;
    }
    *p=0;return append(fmt,buf);
}
#define IP(a) (a)[0],(a)[1],(a)[2],(a)[3]
static int render(void){
    length=0;
    const Config *c=&config;
    uint8_t ip[4],mask[4],gw[4];
    getSIPR(ip);getSUBR(mask);getGAR(gw);
    if(!append("%s%s%s",html_header,html_css,html_body[0])||
       !append(html_body[1],VERSION/10,VERSION%10)||!append("%s",html_body[2])||
       !append(html_body[3],c->flags&DHCP_ENABLED?"checked":"")||
       !append(html_body[4],IP(c->mac),c->mac[4],c->mac[5])||
       !append(html_body[5],IP(ip))||!append(html_body[6],IP(mask))||
       !append(html_body[7],IP(gw))||!append("%s",html_body[8])||
       !escaped(html_body[9],c->login)||!append("%s",html_body[10])||
       !append(html_body[11],c->flags&MQTT_ENABLED?"checked":"")||
       !escaped(html_body[12],c->sub)||!escaped(html_body[13],c->pub)||
       !append(html_body[14],c->port)||!append(html_body[15],IP(c->broker))||
       !escaped(html_body[16],c->client)||!escaped(html_body[17],c->user)||
       !append("%s%s",html_body[18],html_body[19])) return 0;
    for(unsigned i=0;html_js[i];i++) if(!append("%s",html_js[i])) return 0;
    return append("%s",html_footer);
}
static void respond(const char *status,const char *text){
    if(text){
        length=0;
        if(!append("%s",text)) length=0;
    }
    headerLen=snprintf(header,sizeof header,
        "HTTP/1.1 %s\r\n%sContent-Type: %s; charset=utf-8\r\nContent-Length: %u\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n",
        status,status[0]=='4'&&status[2]=='1'?"WWW-Authenticate: Basic realm=\"DPORT\"\r\n":"",
        text?"text/plain":"text/html",length);
    sent=0;responding=1;proxy=0;opened=HAL_GetTick();
}
int httpProxyResponse(const char *s){
    if(!proxy) return 0;
    respond("200 OK",s);
    return 1;
}
static int authorized(const char *auth){
    if(!auth||strncasecmp(auth,"Basic ",6)) return 0;
    static const char alphabet[]="ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    char raw[32],encoded[48];
    unsigned n=snprintf(raw,sizeof raw,"%s:%s",config.login,config.secret),pos=0;
    for(unsigned i=0;i<n;i+=3){
        unsigned v=(uint8_t)raw[i]<<16;
        if(i+1<n) v|=(uint8_t)raw[i+1]<<8;
        if(i+2<n) v|=(uint8_t)raw[i+2];
        encoded[pos++]=alphabet[v>>18];encoded[pos++]=alphabet[(v>>12)&63];
        encoded[pos++]=i+1<n?alphabet[(v>>6)&63]:'=';
        encoded[pos++]=i+2<n?alphabet[v&63]:'=';
    }
    encoded[pos]=0;
    return !strcmp(encoded,auth+6);
}
static int hex(char c){
    if(c>='0'&&c<='9') return c-'0';
    if(c>='A'&&c<='F') return c-'A'+10;
    if(c>='a'&&c<='f') return c-'a'+10;
    return -1;
}
static int decodeURL(char *s,int form){
    char *out=s;
    while(*s){
        if(*s=='%'){
            if(!s[1]||!s[2]||hex(s[1])<0||hex(s[2])<0) return 0;
            int v=hex(s[1])*16+hex(s[2]);
            if(!v) return 0;
            *out++=v;s+=3;
        }else{
            *out++=form&&*s=='+'?' ':*s;
            s++;
        }
    }
    *out=0;return 1;
}
static int apply(char *s){
    Config next=config;
    unsigned action=0;
    uint8_t seen[256]={0};
    while(s){
        char *rest=strchr(s,'&');
        if(rest) *rest++=0;
        char *v=strchr(s,'=');
        if(!v) return 0;
        *v++=0;
        int key=number(s,255);
        if(key<0||seen[key]++||!decodeURL(v,1)) return 0;
        if(key==UART_CMD_RESET||key==UART_CMD_EEPROM_RESET||key==UART_CMD_EEPROM_SAVE){
            if(action||strcmp(v,"1")) return 0;
            action=key;
        }else if(key==199){
            if(strcmp(v,"1")) return 0;
            memset(next.password,0,sizeof next.password);
        }else if((key==UART_CMD_HTTP_PWD||key==UART_CMD_MQTT_PWD)&&!*v){
            // Blank password inputs keep the current value.
        }else if(!configField(&next,key,v)) return 0;
        s=rest;
    }
    if(!action) return 0;
    if(seen[199]) memset(next.password,0,sizeof next.password);
    if(action==UART_CMD_EEPROM_SAVE&&!validConfig(&next)) return 0;
    if(action==UART_CMD_EEPROM_RESET&&!factoryReset()) return -1;
    if(action==UART_CMD_EEPROM_SAVE&&!configSave(&next)) return -1;
    return 1;
}
static void bad(void){respond("400 Bad Request","Invalid request or settings");}
static void parse(void){
    char *end=strstr(request,"\r\n\r\n");
    if(!end) return;
    char *body=end+4,*line=strstr(request,"\r\n");
    int size=-1;
    char *auth=NULL;
    for(char *s=line+2;s<end;){
        char *e=strstr(s,"\r\n");
        if(!e){bad();return;}
        *e=0;
        if(!strncasecmp(s,"Content-Length:",15)){
            char *v=s+15;while(*v==' ')v++;
            if(size>=0||(size=number(v,2048))<0){bad();return;}
        }else if(!strncasecmp(s,"Authorization:",14)){
            auth=s+14;while(*auth==' ')auth++;
        }else if(!strncasecmp(s,"Transfer-Encoding:",18)){bad();return;}
        *e='\r';s=e+2;
    }
    if(size>0 && filled<(unsigned)(body-request+size)) return;
    if(auth) *strchr(auth,'\r')=0;
    if(!authorized(auth)){respond("401 Unauthorized","Login required");return;}
    *line=0;
    if(!strncmp(request,"POST / HTTP/",12)){
        if(size<=0||body+size!=request+filled){bad();return;}
        int ok=apply(body);
        if(ok<0) respond("500 Write Failed","EEPROM verification failed");
        else if(!ok) bad();
        else {reboot=1;respond("200 OK","ok");}
        return;
    }
    if(strncmp(request,"GET /",5)){bad();return;}
    char *url=request+4,*space=strchr(url,' ');
    if(!space){bad();return;}
    *space=0;
    if(!strcmp(url,"/")){
        if(render()) respond("200 OK",NULL);
        else respond("500 Render Failed","Page too large");
    }else if(!strcmp(url,"/status")) respond("200 OK","ok");
    else if(!strncmp(url,"/str/",5)||!strncmp(url,"/bin/",5)||!strncmp(url,"/proxy/",7)){
        int wait=url[1]=='p';
        char *arg=url+(wait?7:5);
        if(!decodeURL(arg,0)){bad();return;}
        unsigned n=strlen(arg);
        if(url[1]=='b'){
            if(n%2){bad();return;}
            n/=2;
            for(unsigned i=0;i<n;i++){
                int a=hex(arg[2*i]),b=hex(arg[2*i+1]);
                if(a<0||b<0){bad();return;}
                arg[i]=a*16+b;
            }
        }
        if(!n||n>UART_MAX_PAYLOAD){bad();return;}
        if(!sendUART((uint8_t*)arg,n)) respond("503 UART Error","UART failed");
        else if(wait) proxy=1;
        else respond("200 OK","ok");
    }else respond("404 Not Found","Not found");
}
void httpStop(void){
    if(reboot) restartSoon();
    reboot=responding=proxy=connected=0;filled=0;
}
static uint8_t transitioning;
static uint32_t transitionStart;
static void finish(void){close(HS);httpStop();}
void httpPoll(void){
    uint8_t status=getSn_SR(HS);
    // W5500 completes the handshake and FIN exchange asynchronously.
    // Closing here during SYN_RECV sends a reset before the request arrives.
    switch(status){
    case SOCK_SYNRECV:
    case SOCK_FIN_WAIT:
    case SOCK_CLOSING:
    case SOCK_TIME_WAIT:
    case SOCK_LAST_ACK:
        if(!transitioning){
            transitioning=1;
            transitionStart=HAL_GetTick();
        }else if(HAL_GetTick()-transitionStart>=5000U){
            transitioning=0;
            finish();
        }
        return;
    default:
        transitioning=0;
        break;
    }
    if(status==SOCK_CLOSED){
        httpStop();
        if(socket(HS,Sn_MR_TCP,HTTP_PORT,SF_IO_NONBLOCK)==HS&&listen(HS)!=SOCK_OK) finish();
        return;
    }
    if(status==SOCK_LISTEN) return;
    if(status!=SOCK_ESTABLISHED&&status!=SOCK_CLOSE_WAIT){finish();return;}
    if(!connected){connected=1;opened=HAL_GetTick();}
    if(HAL_GetTick()-opened>5000){finish();return;}
    if(responding){
        if(sent==headerLen+length){
            if(getSn_IR(HS)&Sn_IR_SENDOK){disconnect(HS);httpStop();}
            return;
        }
        char *data=sent<headerLen?header+sent:page+(sent-headerLen);
        unsigned n=sent<headerLen?headerLen-sent:headerLen+length-sent;
        int r=send(HS,(uint8_t*)data,n>512?512:n);
        if(r<0) finish();else sent+=r;
        return;
    }
    if(proxy) return;
    unsigned n=getSn_RX_RSR(HS);
    if(!n){if(status==SOCK_CLOSE_WAIT) finish();return;}
    if(n>=sizeof request-filled){respond("413 Too Large","Request too large");return;}
    int r=recv(HS,(uint8_t*)request+filled,n);
    if(r<=0){if(r<0)finish();return;}
    if(memchr(request+filled,0,r)){bad();return;}
    filled+=r;request[filled]=0;
    parse();
}
