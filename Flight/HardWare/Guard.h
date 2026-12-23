#ifndef FLIGHT_GUARD_H
#define FLIGHT_GUARD_H
#include "Protocol.h"
typedef struct {
    uint32_t rx,imu,power,idleSince;
    uint8_t linked,imuOK,powerOK,seq,ready,armed,parts,configured;
    uint16_t tag;
    uint8_t config[40];
} Guard;
static inline void inhibit(Guard *g){
    g->armed=g->ready=0;
}
static inline void expire(Guard *g,uint32_t now){
    if(now-g->rx>=LINK_MS){
        g->linked=g->parts=g->configured=0;
    }
    if(now-g->imu>=IMU_MS) g->imuOK=0;
    if(now-g->power>=100) g->powerOK=0;
    if(!g->linked || !g->imuOK || !g->powerOK) inhibit(g);
}
/* A rejected unlock consumes the edge. An unlocked stream cannot rearm. */
static inline int acceptFrame(Guard *g,const uint8_t *p,uint32_t now,int level){
    expire(g,now);
    if(!validFrame(p)) return 0;
    if(p[2]) g->armed=0;
    uint8_t delta=(uint8_t)(p[1]-g->seq);
    if(g->linked && (!delta || delta>=128)) return 0;
    if(!g->linked || now-g->rx>120) g->ready=0;
    g->linked=1; g->rx=now; g->seq=p[1];
    uint16_t tag=get16(p+28);
    int idle=p[7]<=IDLE_MAX && centered(p[4],p[5],p[6]) && level;
    if(p[2]){
        unsigned half=p[1]&1u;
        if(tag!=g->tag){
            g->ready=g->configured=g->parts=0;
            g->tag=tag;
        }
        if(!g->configured){
            memcpy(g->config+20*half,p+8,20);
            g->parts|=1u<<half;
            if(g->parts==3){
                g->configured=crc16(g->config,40)==tag && validConfig(g->config);
                g->parts=0;
            }
        }
        if(!idle || !g->imuOK || !g->powerOK || !g->configured) g->ready=0;
        else if(!g->ready){g->ready=1;g->idleSince=now;}
    }else{
        if(!g->configured || tag!=g->tag) inhibit(g);
        if(!g->armed && g->ready && idle && now-g->idleSince>=500) g->armed=1;
        g->ready=0;
    }
    return 1;
}
#endif
