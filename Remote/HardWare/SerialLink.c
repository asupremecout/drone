/* USART1, 8N1, PA9 TX and PA10 RX, interrupt-driven. */
#include "RadioLink.h"
#if LINK_USART
#ifndef LINK_HOST_TEST
#include "stm32f10x.h"
#endif

#define HELLO 0xC3u
#define HELLO_ACK 0xD3u
#define CONFIRM 0xD2u
#define SHORT_CONTROL 0xB4u
#define SHORT_MOTOR 0xB8u
#define BUFSIZE 128u
#define MASK (BUFSIZE-1u)
#define WIRE_MAX 32
#define PAIR_TAG 0x942bu
/* Counters for a non-intrusive SWD check. rxBytes includes noise. */
volatile struct {
    uint32_t baud,rxBytes,txFrames,validFrames,badCRC,errors,overflows,
             lastRx,lastTx,roundTrip,matched,stale;
} linkStats;
#if LINK_REMOTE
volatile struct {
    uint32_t seq,tick;
    int16_t  pitch_cdeg,roll_cdeg,yaw_cdeg;
    uint16_t batt_mv;
    uint8_t  state,flags,pwm[4],remReason,retryTotal;
} flightTelem;
#endif
static unsigned char fifo[BUFSIZE],outgoing[WIRE_MAX];
static uint32_t arrival[BUFSIZE];
static volatile uint8_t head,tail,txN,txPos,broken;
static uint8_t frame[WIRE_MAX],used;
static uint32_t lastByte;
static const uint32_t rates[]={9600,115200,57600,19200,38400,4800,2400};
#define RATE_COUNT (sizeof rates/sizeof rates[0])
static uint8_t rateIndex;
static uint32_t changedAt;
static void storeByte(uint8_t v){
    uint8_t i=head,next=(i+1)&MASK;
    linkStats.rxBytes++;
    if(next==tail){broken=1;linkStats.overflows++;return;}
    fifo[i]=v;arrival[i]=ticks;
    __DMB();head=next;
}
#ifndef LINK_HOST_TEST
void USART1_IRQHandler(void){
    uint32_t sr=USART1->SR;
    if(sr&(USART_SR_RXNE|USART_SR_ORE|USART_SR_NE|USART_SR_FE|USART_SR_PE)){
        uint8_t v=(uint8_t)USART1->DR;
        if(sr&(USART_SR_ORE|USART_SR_NE|USART_SR_FE|USART_SR_PE)){
            linkStats.errors++;broken=1;
        }else storeByte(v);
    }
    if((sr&USART_SR_TXE) && (USART1->CR1&USART_CR1_TXEIE)){
        if(txPos<txN)USART1->DR=outgoing[txPos++];
        if(txPos==txN){USART1->CR1&=~USART_CR1_TXEIE;txN=0;}
    }
}
static void setRate(uint32_t baud){
    NVIC_DisableIRQ(USART1_IRQn);
    USART1->CR1=0;
    USART1->CR2=0;USART1->CR3=0;
    USART1->BRR=(SystemCoreClock+baud/2)/baud;
    (void)USART1->SR;(void)USART1->DR;
    head=tail=broken=used=txN=txPos=0;
    linkStats.baud=baud;changedAt=ticks;
    NVIC_ClearPendingIRQ(USART1_IRQn);
    NVIC_SetPriority(USART1_IRQn,9);
    USART1->CR1=USART_CR1_UE|USART_CR1_RE|USART_CR1_TE|USART_CR1_RXNEIE;
    NVIC_EnableIRQ(USART1_IRQn);
}
void LinkInit(void){
    RCC->APB2ENR|=RCC_APB2ENR_IOPAEN|RCC_APB2ENR_IOPBEN|RCC_APB2ENR_USART1EN;
    /* Keep the legacy transceiver deselected with CE low. No SPI transfers. */
#if LINK_REMOTE
    GPIOA->BSRR=(1u<<11)|(1u<<28);
    GPIOA->CRH=(GPIOA->CRH&~0xff000u)|0x22000u;
#else
    GPIOA->BSRR=1u<<4; GPIOB->BRR=1u<<14;
    GPIOA->CRL=(GPIOA->CRL&~0xf0000u)|0x20000u;
    GPIOB->CRH=(GPIOB->CRH&~0xf000000u)|0x2000000u;
#endif
    GPIOA->BSRR=(1u<<10)|(1u<<9);
    GPIOA->CRH=(GPIOA->CRH&~0xff0u)|0x8b0u;
    setRate(LINK_BAUD?LINK_BAUD:rates[0]);
}
static int busy(void){return txN!=0 || !(USART1->SR&USART_SR_TC);}
static void startTx(void){USART1->CR1|=USART_CR1_TXEIE;}
#else
static int busy(void){return txN!=0;}
static void startTx(void){}
static void setRate(uint32_t rate){
    linkStats.baud=rate;changedAt=ticks;head=tail=broken=used=0;
}
void LinkInit(void){setRate(LINK_BAUD?LINK_BAUD:rates[0]);}
#endif

static int sendWire(const uint8_t *data,unsigned n){
    if(busy() || n>WIRE_MAX)return 0;
    memcpy(outgoing,data,n);
    linkStats.txFrames++;linkStats.lastTx=ticks;
    txPos=0;__DMB();txN=(uint8_t)n;startTx();
    return 1;
}
static void advanceRate(void){
    rateIndex=(rateIndex+1)%RATE_COUNT;
    setRate(rates[rateIndex]);
}
static unsigned lengthOf(uint8_t id){
#if LINK_REMOTE
    if(id==HELLO_ACK)return 8;
    if(id==CONFIRM)return CONFIRM_LEN;
    if(id==MOT_REPORT)return MOT_ACK_LEN;
#else
    if(id==HELLO)return 8;
    if(id==MAGIC_V2)return FRAME_BYTES;
    if(id==SHORT_CONTROL)return 14;
    if(id==SHORT_MOTOR)return 18;
#endif
    return 0;
}
static void finish(uint8_t *p,unsigned n){put16(p+n-2,crc16(p,n-2));}
/* A stripped byte, bad prefix, inserted byte or partial packet cannot
   permanently misalign the stream. Only time-stamped CRC-valid frames pass. */
static int readWire(uint8_t *dst){
    unsigned limit=BUFSIZE;
    while(limit-- && (head!=tail || used)){
        if(broken){tail=head;used=0;broken=0;return 0;}
        unsigned n=used?lengthOf(frame[0]):0;
        if(used && (!n || used>=n)){
            if(n && get16(frame+n-2)==crc16(frame,n-2)){
                memcpy(dst,frame,n);used-=n;memmove(frame,frame+n,used);
                if(ticks-lastByte>=25){linkStats.stale++;continue;}
                linkStats.validFrames++;linkStats.lastRx=lastByte;
                return 1;
            }
            if(n)linkStats.badCRC++;
            used--;memmove(frame,frame+1,used);
            continue;
        }
        uint8_t i=tail;
        if(i==head)break;
        __DMB();
        uint32_t t=arrival[i];uint8_t v=fifo[i];
        __DMB();tail=(i+1)&MASK;
        if(t-lastByte>45)used=0;
        lastByte=t;
        if(used || lengthOf(v))frame[used++]=v;
    }
    return 0;
}

uint32_t LinkBaud(void){return linkStats.baud;}
static void makeHello(uint8_t *p,uint8_t code,uint16_t id){
    p[0]=code;p[1]=0x51;put16(p+2,PAIR_TAG);put16(p+4,id);finish(p,8);
}

#if LINK_REMOTE
#define RETRY_MS 155u
#define RETRY_MAX 2u
static uint8_t paired,waiting,lastSeq,haveReport,lastReport[MOT_ACK_LEN];
static uint8_t lastWire[WIRE_MAX],lastWireLen,retries;
static uint16_t probeId,expected,permit;
static uint32_t sent,replyTime,lastProbe,lastAttempt;
static uint8_t urgentPending;
static unsigned waitLimit(void){return waiting==MOT_REPORT ? MOT_GAP : LINK_MS;}
int LinkOnline(void){return paired && ticks-replyTime<LINK_MS;}
int LinkBench(int enable){
    (void)enable;haveReport=0;waiting=0;lastWireLen=0;retries=0;permit=0;urgentPending=1;return 1;
}
int LinkRead(uint8_t *p){
    if(!haveReport)return 0;
    haveReport=0;memcpy(p,lastReport,MOT_ACK_LEN);return 1;
}
uint16_t LinkFlightMv(void){return flightTelem.batt_mv;}
uint8_t LinkFlightState(void){return flightTelem.state;}
int LinkFlightFresh(void){return flightTelem.seq!=0 && ticks-flightTelem.tick<1000u;}
int16_t LinkFlightPitch(void){return flightTelem.pitch_cdeg;}
int16_t LinkFlightRoll(void){return flightTelem.roll_cdeg;}
int16_t LinkFlightYaw(void){return flightTelem.yaw_cdeg;}
uint16_t LinkFlightDistMm(void){return 0u;}
uint8_t LinkFlightAvgPwm(void){
    return (uint8_t)(((uint16_t)flightTelem.pwm[0]+flightTelem.pwm[1]+
                      flightTelem.pwm[2]+flightTelem.pwm[3]+2u)/4u);
}
static void disconnect(void){
    if(lastWireLen && lastWire[0]==SHORT_CONTROL)flightTelem.remReason=DR_REM_DROP;
    paired=waiting=haveReport=lastWireLen=retries=0;permit=0;
    changedAt=ticks;lastProbe=ticks-300;
}
void LinkPoll(void){
    uint8_t p[WIRE_MAX];
    if(paired && (!LinkOnline() || (waiting && ticks-sent>=waitLimit())))disconnect();
    while(readWire(p)){
        if(!paired){
            if(p[0]!=HELLO_ACK || p[1]!=0x51 || get16(p+2)!=PAIR_TAG ||
               get16(p+4)!=probeId || !probeId || ticks-lastProbe>=240)continue;
            paired=1;waiting=0;lastWireLen=0;retries=0;replyTime=ticks;linkStats.matched++;continue;
        }
        if(!waiting || p[0]!=waiting || p[1]!=lastSeq ||
           get16(p+2)!=expected || ticks-sent>=waitLimit())continue;
        if(p[0]==MOT_REPORT){
            memcpy(lastReport,p,16);haveReport=1;
            permit=((uint16_t)p[1]<<8)|p[13];
            flightTelem.batt_mv=get16(p+5);
            memcpy((void*)flightTelem.pwm,p+7,4);
            flightTelem.state=(p[4]==MS_ON?8u:7u);
            flightTelem.tick=ticks;
            flightTelem.seq++;
        }else{
            permit=get16(p+4);
            flightTelem.state=p[6];
            flightTelem.flags=p[7];
            if(p[7]&1u)flightTelem.remReason=DR_NONE;
            flightTelem.pitch_cdeg=(int16_t)get16(p+8);
            flightTelem.roll_cdeg=(int16_t)get16(p+10);
            flightTelem.yaw_cdeg=(int16_t)get16(p+12);
            flightTelem.batt_mv=get16(p+14);
            memcpy((void*)flightTelem.pwm,p+16,4);
            flightTelem.tick=ticks;
            flightTelem.seq++;
        }
        linkStats.roundTrip=ticks-sent;linkStats.matched++;
        replyTime=ticks;waiting=0;lastWireLen=0;retries=0;
    }
    if(paired && waiting && !busy() && lastWireLen && retries<RETRY_MAX &&
       ticks-lastAttempt>=RETRY_MS && ticks-sent+80u<waitLimit()){
        if(sendWire(lastWire,lastWireLen)){
            lastAttempt=ticks;retries++;flightTelem.retryTotal++;
        }
    }
    if(paired || busy())return;
    if(!LINK_BAUD && ticks-changedAt>=830){advanceRate();lastProbe=ticks-300;}
    if(!probeId || ticks-lastProbe>=260){
        ++probeId;if(!probeId)++probeId;
        makeHello(p,HELLO,probeId);
        if(sendWire(p,8))lastProbe=ticks;
    }
}
int LinkDue(int urgent){
    if(urgent)urgentPending=1;
    if(!LinkOnline() || busy())return 0;
    if(urgentPending){
        waiting=0;lastWireLen=0;retries=0;urgentPending=0;return 1;
    }
    return !waiting && ticks-sent>=10 && ticks-replyTime>=10;
}
int LinkSubmit(const uint8_t *p){
    uint8_t w[WIRE_MAX];
    if(!LinkOnline() || waiting)return 0;
    unsigned n;
    memcpy(w,p,32);
    if(motFrame(p)){
        n=18;w[0]=SHORT_MOTOR;put16(w+14,permit);finish(w,n);
        expected=get16(p+8);waiting=MOT_REPORT;
    }else if(validFrame(p)){
        if(!p[2]){
            n=14;w[0]=SHORT_CONTROL;put16(w+8,permit);
            memcpy(w+10,p+28,2);finish(w,n);
        }else n=FRAME_BYTES;
        expected=get16(p+30);waiting=CONFIRM;
    }else return 0;
    if(!sendWire(w,n)){waiting=0;lastWireLen=0;return 0;}
    memcpy(lastWire,w,n);lastWireLen=(uint8_t)n;retries=0;
    lastSeq=p[1];sent=ticks;lastAttempt=ticks;return 1;
}
#else
static uint8_t synced,hasPermit,permitFor;
static uint16_t nonce,permit;
static uint32_t lastContact,issued;
static uint8_t lastReply[CONFIRM_LEN],lastReplyLen,lastReqType,lastReqSeq;
static uint16_t lastReqPermit;
static uint32_t lastReplyTick;
int LinkBench(int enable){(void)enable;return 1;}
static int takePermit(unsigned code,unsigned kind,unsigned age){
    int ok=hasPermit && permitFor==kind && code==permit && ticks-issued<age;
    hasPermit=0;
    if(!ok)linkStats.stale++;
    return ok;
}
void LinkReply(const uint8_t *p){
    uint8_t a[16];memcpy(a,p,16);
    a[13]=(uint8_t)(++nonce+ticks);finish(a,16);
    permit=((uint16_t)a[1]<<8)|a[13];permitFor=SHORT_MOTOR;
    memcpy(lastReply,a,16);lastReplyLen=16;lastReplyTick=ticks;
    issued=ticks;hasPermit=sendWire(a,16);
}
void LinkConfirm(const uint8_t *p,const uint8_t *tel){
    uint8_t a[CONFIRM_LEN]={CONFIRM,p[1],p[30],p[31]};
    permit=(uint16_t)(++nonce+ticks);permitFor=SHORT_CONTROL;
    put16(a+4,permit);
    if(tel)memcpy(a+6,tel,14);
    finish(a,CONFIRM_LEN);
    memcpy(lastReply,a,CONFIRM_LEN);lastReplyLen=CONFIRM_LEN;lastReplyTick=ticks;
    issued=ticks;hasPermit=sendWire(a,CONFIRM_LEN);
}
int LinkReceive(uint8_t *p){
    uint8_t w[WIRE_MAX];
    if(synced && ticks-lastContact>=950){
        synced=hasPermit=lastReplyLen=0;changedAt=ticks;
    }
    if(!synced && !LINK_BAUD && ticks-changedAt>=((RATE_COUNT+1)*830u) && !busy())advanceRate();
    if(!readWire(w))return 0;
    if(w[0]==HELLO && w[1]==0x51 && get16(w+2)==PAIR_TAG){
        makeHello(w,HELLO_ACK,get16(w+4));
        synced=1;lastContact=ticks;hasPermit=0;lastReplyLen=0;
        sendWire(w,8);return 0;
    }
    if(!synced)return 0;
    if(lastReplyLen && w[0]==lastReqType && w[1]==lastReqSeq && ticks-lastReplyTick<LINK_MS){
        int match=(w[0]==MAGIC_V2) ||
                  (w[0]==SHORT_CONTROL && get16(w+8)==lastReqPermit) ||
                  (w[0]==SHORT_MOTOR && get16(w+14)==lastReqPermit);
        if(match){
            lastContact=ticks;
            if(hasPermit)issued=ticks;
            sendWire(lastReply,lastReplyLen);
            return 0;
        }
    }
    memset(p,0,32);
    uint16_t reqPermit=0;
    if(w[0]==MAGIC_V2){
        if(w[2]!=1 || !validFrame(w))return 0;
        memcpy(p,w,32);hasPermit=0;
    }else if(w[0]==SHORT_CONTROL){
        reqPermit=get16(w+8);
        if(w[2] || !takePermit(reqPermit,SHORT_CONTROL,LINK_MS))return 0;
        memcpy(p,w,8);p[0]=MAGIC_V2;memcpy(p+28,w+10,2);finish(p,32);
        if(!validFrame(p))return 0;
    }else if(w[0]==SHORT_MOTOR){
        reqPermit=get16(w+14);
        if(w[12]!=MOT_STOP && !takePermit(reqPermit,SHORT_MOTOR,MOT_GAP))return 0;
        hasPermit=0;
        memcpy(p,w,14);p[0]=MOT_MAGIC;finish(p,32);
        if(!motFrame(p))return 0;
    }else return 0;
    lastReqType=w[0];lastReqSeq=w[1];lastReqPermit=reqPermit;lastReplyLen=0;
    lastContact=ticks;linkStats.matched++;return 1;
}
#endif
#endif
