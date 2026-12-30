#ifndef SAFETY_PROTOCOL_H
#define SAFETY_PROTOCOL_H
#include <stdint.h>
#include <string.h>
#define FRAME_BYTES 32
#define LINK_MS 250u
#define IMU_MS 35u
#define IDLE_MAX 3
#define MAGIC_V2 0xB2
#define PAIR_ADDR {0xD3,0x71,0x94,0x2B,0xC6}
extern volatile uint32_t ticks;
static inline uint16_t crc16(const uint8_t *p,unsigned n){
    uint16_t c=0xffff;
    while(n--){
        c^=(uint16_t)*p++<<8;
        for(unsigned i=0;i<8;i++) c=(uint16_t)((c<<1)^((c&0x8000)?0x1021:0));
    }
    return c;
}
static inline void put16(uint8_t *p,uint16_t v){p[0]=v>>8;p[1]=(uint8_t)v;}
static inline uint16_t get16(const uint8_t *p){return (uint16_t)((p[0]<<8)|p[1]);}
#define CONFIG_BYTES 60u
/* Two trims in centidegrees biased by 1000, 6 P/I/D triplets (0..39), plus Flow/Alt params (40..59). */
static inline int validConfig(const uint8_t *p){
    if(get16(p)>2000 || get16(p+2)>2000) return 0;
    for(unsigned i=4;i<40;i+=6){
        if(get16(p+i)<100 || get16(p+i)>10000 ||
           get16(p+i+2)>50 || get16(p+i+4)>500) return 0;
    }
    if(p[40]>1) return 0; /* p[41]: bit0=alt_en, bits1..7=yaw_reset_seq */
    if(get16(p+42)<6 || get16(p+42)>50) return 0;
    if(get16(p+44)>2000 || get16(p+46)>1000 || get16(p+48)>800) return 0;
    if(get16(p+50)<4 || get16(p+50)>50) return 0;
    if(get16(p+52)>1000 || get16(p+54)>500 || get16(p+56)>500 || get16(p+58)>400) return 0;
    return 1;
}
static inline int centered(unsigned pitch,unsigned roll,unsigned yaw){
    return pitch>=40 && pitch<=60 && roll>=40 && roll<=60 && yaw>=98 && yaw<=102;
}
static inline int validFrame(const uint8_t *p){
    return p[0]==MAGIC_V2 && p[2]<=1 && p[7]<=100 &&
        p[3]==((p[2] || p[7]<=IDLE_MAX)?0:p[7]) &&
        p[4]<=100 && p[5]<=100 && p[6]>=10 && p[6]<=190 &&
        get16(p+30)==crc16(p,30);
}
/* Dedicated bench packets. A V2 receiver rejects the distinct magic.
   0..7 magic, sequence, lock=1, throttle=0, pitch, roll, yaw, raw throttle
   8..13 session, selection (5=all), percent, action, physical input valid */
#define MOT_MAGIC 0xB7u
#define MOT_REPORT 0xD7u
#define MOT_ACK_LEN 16u
#define TEL_MAGIC 0xD2u
#define TEL_PAYLOAD_LEN 26u
#define TEL_ACK_LEN 30u
#define CONFIRM_LEN 22u
#define MOT_GAP 150u
#define MOT_LIMIT 1000u
#define MOT_PAGE 6u
enum { MOT_STOP, MOT_PREP, MOT_HOLD };
enum { MS_IDLE,MS_WAIT,MS_READY,MS_ON,MS_IMU,MS_LOW,MS_TILT,MS_INPUT,MS_RETRY };
enum { DR_NONE,DR_USER_LOCK,DR_LINK_LOST,DR_IMU_LOST,DR_LOW_BATT,DR_CPU_LEASE,DR_CFG_BAD,DR_REM_DROP };
static inline int motFrame(const uint8_t *p){
    return p[0]==MOT_MAGIC && p[2]==1 && !p[3] && p[4]<=100 && p[5]<=100 &&
        p[6]>=10 && p[6]<=190 && p[7]<=100 && get16(p+8) &&
        p[10]>=1 && p[10]<=5 && (p[11]==5 || p[11]==10 || p[11]==15) &&
        p[12]<=MOT_HOLD && p[13]<=1 &&
        get16(p+30)==crc16(p,30);
}
#endif
