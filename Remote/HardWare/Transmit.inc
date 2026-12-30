#include "Protocol.h"
static uint8_t seq, failures, config[CONFIG_BYTES], adcOK, yawResetSeq;
static uint32_t sampleTime;
#include "MotorPage.inc"
static void stopRemote(void){Lock=1;holdTarget=0;holdCurrent=0;thrLockMode=0;autoLandMode=0;thrLockVal=0;landThr=0;Key_LED=7;}
static uint8_t effThrottle(void){
    if(autoLandMode && !Lock) return landThr;
    if(holdEnable){
        if(Lock) return 0u;
        uint32_t c=holdCurrent;
        return (uint8_t)(c>HOLD_MAX ? HOLD_MAX : c);
    }
    if(thrLockMode && !Lock) return thrLockVal;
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
    if(!(flow_kp>=0 && flow_kp<=20.0f && flow_ki>=0 && flow_ki<=10.0f &&
         flow_max_deg>=0 && flow_max_deg<=8.0f && flow_min_cm>=4.0f && flow_min_cm<=50.0f &&
         alt_min_cm>=6.0f && alt_min_cm<=50.0f &&
         alt_kp>=0 && alt_kp<=1000.0f && alt_ki>=0 && alt_ki<=500.0f &&
         alt_kd>=0 && alt_kd<=500.0f && alt_max_pwm>=0 && alt_max_pwm<=400.0f)){
        memset(config,0,sizeof config);return;
    }
    if(Lock && yawResetReq){
        yawResetReq=0u;
        Encoder_number=0;
        Yaw_Control=100;
        yawResetSeq=(uint8_t)((yawResetSeq+1u)&0x7Fu);
    }
    config[40]=(uint8_t)(flow_en>=0.5f?1u:0u);
    config[41]=(uint8_t)((alt_en>=0.5f?1u:0u)|((yawResetSeq&0x7Fu)<<1));
    put16(config+42,(uint16_t)(alt_min_cm+0.5f));
    put16(config+44,(uint16_t)(flow_kp*100.0f+0.5f));
    put16(config+46,(uint16_t)(flow_ki*100.0f+0.5f));
    put16(config+48,(uint16_t)(flow_max_deg*100.0f+0.5f));
    put16(config+50,(uint16_t)(flow_min_cm+0.5f));
    put16(config+52,(uint16_t)(alt_kp+0.5f));
    put16(config+54,(uint16_t)(alt_ki+0.5f));
    put16(config+56,(uint16_t)(alt_kd+0.5f));
    put16(config+58,(uint16_t)(alt_max_pwm+0.5f));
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
    if(Lock) memcpy(p+8,config+20u*(p[1]%3u),20u);
    put16(p+28,crc16(config,CONFIG_BYTES));
    put16(p+30,crc16(p,30));
#if LINK_USART
    if(!LinkSubmit(p)){failures=3;stopRemote();}
#else
    if(Send(p)==0x20) failures=0;
    else if(failures<10 && ++failures>=10){LinkLost(!Lock);stopRemote();}
#endif
}
