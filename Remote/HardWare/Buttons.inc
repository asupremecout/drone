#include "Protocol.h"
#include "Data_Proc.h"
static uint8_t rawKey,stableKey;
void Key_Tick(void){
    static uint8_t last, reported, holding, released;
    static uint32_t since, start;
    uint8_t k=Key_GetState();
    uint32_t now=ticks;
    if(k==7){
        Lock=1; holdTarget=0; holdCurrent=0;
        thrLockMode=0; autoLandMode=0; thrLockVal=0; landThr=0;
        Key_LED=7; Key_Num=0;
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
        if(Lock){
            if(!released || !CanArm()){holding=released=0;return;}
            if(!holding){start=now;holding=1;}
            if(now-start>=1000){Key_Num=8;holding=released=0;}
        }else if(released && !reported){
            /* 已解锁飞行中：短按解锁键(K8) -> 锁油门定高 */
            reported=1; released=0; Key_Num=8;
        }
    }else if(k!=7 && (Lock || k==5 || ((holdEnable || thrLockMode) && (k==1 || k==2))) && released && !reported){
        /* 已解锁飞行中允许：K5(返回键)=一键降落, K1/K2=锁油门微调 */
        reported=1; released=0; Key_Num=k;
    }
}
