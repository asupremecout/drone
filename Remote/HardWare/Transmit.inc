#include "Protocol.h"
static uint8_t seq, failures, config[40], adcOK;
static uint32_t sampleTime;
#include "MotorPage.inc"
static void stopRemote(void){Lock=1;holdTarget=0;holdCurrent=0;Key_LED=7;}
static uint8_t effThrottle(void){
    if(holdEnable){
        if(Lock) return 0u;
        uint32_t c=holdCurrent;
        return (uint8_t)(c>HOLD_MAX ? HOLD_MAX : c);
    }
    if(LX<=0) return 0u;
    if(LX>=100) return 100u;
    return (uint8_t)LX;
}
int CanArm(void){
#if LINK_USART
    if(!LinkOnline())return 0;
#endif
    return !inMot() && OLED_Choose_Row!=MOT_PAGE && adcOK && ticks-sampleTime<25 && effThrottle()<=IDLE_MAX &&
        centered((unsigned)RX,(unsigned)RY,Yaw_Control) && failures<5 && validConfig(config);
}
void SampleValid(int ok){
#if LINK_USART
    if(!LinkOnline()){
        failures=3;stopRemote();mot.linked=0;
        if(inMot())motCancel();
    }else failures=0;
#endif
    adcOK=ok;
    sampleTime=ticks;
    if(!ok) stopRemote();
}
static void prepareConfig(void){
    memset(config,0,sizeof config);
    if(!(fly_pitch_zero>=-10 && fly_pitch_zero<=10 &&
         fly_roll_zero>=-10 && fly_roll_zero<=10)) return;
    put16(config,(uint16_t)((fly_pitch_zero+10)*100+0.5f));
    put16(config+2,(uint16_t)((fly_roll_zero+10)*100+0.5f));
    for(int i=0;i<6;i++) for(int j=0;j<3;j++){
        float v=PID_Data[i][j];
        if(!(v>=0 && v<=10)){memset(config,0,sizeof config);return;}
        put16(config+4+6*i+2*j,(uint16_t)(v*1000+0.5f));
    }
}
void Data_Send(void){
    uint8_t p[FRAME_BYTES]={0};
    if(!adcOK || ticks-sampleTime>=25 || !validConfig(config)) stopRemote();
    uint8_t thr=effThrottle();
    p[0]=MAGIC_V2; p[1]=seq++; p[2]=Lock;
    p[3]=(Lock || thr<=IDLE_MAX)?0:thr;
    p[4]=(uint8_t)RX; p[5]=(uint8_t)RY; p[6]=(uint8_t)Yaw_Control;
    p[7]=adcOK?thr:100;
    if(inMot()){motSend(p);return;}
    mot.changed=0;
    if(Lock) memcpy(p+8,config+20*(p[1]&1),20);
    put16(p+28,crc16(config,40));
    put16(p+30,crc16(p,30));
#if LINK_USART
    if(!LinkSubmit(p)){failures=3;stopRemote();}
#else
    if(Send(p)==0x20) failures=0;
    else if(failures<10 && ++failures>=10){LinkLost(!Lock);stopRemote();}
#endif
}
