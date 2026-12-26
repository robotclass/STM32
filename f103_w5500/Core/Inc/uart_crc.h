#ifndef UART_CRC_H
#define UART_CRC_H
#include <stdint.h>
#include <string.h>

// @<payload>*<four uppercase hex digits> LF. CRC covers all payload bytes,
// including a binary command prefix or CR, excluding framing and LF.
#define LINK_OVERHEAD 7U
static inline uint16_t linkCrc(const uint8_t *p, unsigned n){
    uint16_t crc=0xFFFF;
    while(n--){
        crc^=(uint16_t)*p++<<8;
        for(unsigned bit=0;bit<8;bit++)
            crc=(uint16_t)((crc<<1)^((crc&0x8000)?0x1021:0));
    }
    return crc;
}
static inline void linkSuffix(uint8_t *out,uint16_t crc){
    static const char hex[]="0123456789ABCDEF";
    out[0]='*';
    for(unsigned i=0;i<4;i++) out[i+1]=hex[(crc>>(12-4*i))&15];
    out[5]='\n';
}
static inline unsigned linkEncode(uint8_t *frame,unsigned capacity,const uint8_t *p,unsigned n){
    if(!n||capacity<=LINK_OVERHEAD||n>capacity-LINK_OVERHEAD||
       memchr(p,0,n)||memchr(p,'\n',n)) return 0;
    frame[0]='@';
    memcpy(frame+1,p,n);
    linkSuffix(frame+1+n,linkCrc(p,n));
    return n+LINK_OVERHEAD;
}
// Restore the original LF-terminated line expected by both command parsers.
static inline int linkDecode(uint8_t *line,unsigned size){
    if(size<=LINK_OVERHEAD||line[0]!='@') return 0;
    unsigned n=size-LINK_OVERHEAD;
    uint8_t expected[6];
    linkSuffix(expected,linkCrc(line+1,n));
    if(memcmp(line+1+n,expected,6)) return 0;
    memmove(line,line+1,n);
    line[n]='\n';
    line[n+1]=0;
    return 1;
}
#endif
