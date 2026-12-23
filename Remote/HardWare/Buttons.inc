#include "Protocol.h"
#include "Data_Proc.h"
static uint8_t rawKey,stableKey;
void Key_Tick(void){
    static uint8_t last, reported, holding, released;
    static uint32_t since, start;
    uint8_t k=Key_GetState();
    uint32_t now=ticks;
    if(k==7){
        Lock=1; holdTarget=0; holdCurrent=0; Key_LED=7; Key_Num=0;
        holding=released=0;
    }
    if(k!=last){
        if(last==8) released=0;
        last=k;since=now;reported=holding=0;
    }
    rawKey=k; stableKey=now-since>=25;
    /* A held key cannot issue a different event without a clean release. */
    if(k==KEY_AMBIGUOUS){
        released=holding=stableKey=Key_Num=0;
        return;
    }
    if(!stableKey)return;
    if(!k){released=1;return;}
    if(k==8){
        if(!Lock || !released || !CanArm()){holding=released=0;return;}
        if(!holding){start=now;holding=1;}
        if(now-start>=1000){Key_Num=8;holding=released=0;}
    }else if(k!=7 && (Lock || (holdEnable && (k==1 || k==2))) && released && !reported){
        reported=1; released=0; Key_Num=k;
    }
}
