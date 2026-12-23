#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "RadioLink.h"
#include "Motor.h"
#include "Timer.h"
#include "Variable.h"
#include "MPU6050.h"
#include "inv_mpu.h"
#include "Data_Proc.h"
#include "PowerDetection.h"
#include "LED.h"


#include "Protocol.h"
volatile uint32_t ticks;
// TIM1 provides a 1 ms tick before this function is called.
static int watchdog_init(void){
    const uint32_t start = ticks;
    // Start the IWDG before waiting for PR and RLR to synchronize.
    IWDG_Enable();
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_32);
    IWDG_SetReload(499);
    while (IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) {
        if (ticks - start >= 100U) return 0;
    }
    IWDG_ReloadCounter();
    return 1;
}

void TIM1_UP_IRQHandler(void){
    if(TIM_GetITStatus(TIM1,TIM_IT_Update)==SET){
        TIM_ClearITPendingBit(TIM1,TIM_IT_Update);
        ++ticks;
        Safety_Tick();
    }
}

int main(void){
    uint32_t ctrl=0,adc=0,imu=0,disp=0,feed=0;
    Motor_Init();
    LED_Init();
    Delay_ms(150);  // Let the OLED supply settle with all four PWM channels at zero.
    OLED_Init();
#if !LINK_USART
    LinkInit();
#endif
    GetBattery_Init();
    MPU6050_Init();
    uint8_t imu_error = MPU6050_DMP_Init();
    if (imu_error) {
        Lock = 1;
        Oil_Set = 0;
        Motor_Control();
        OLED_Clear();
        OLED_ShowString(0, 0, "IMU INIT FAIL", OLED_8X16);
        OLED_Printf(0, 16, OLED_8X16, "E%02d", (int)imu_error);
        if (imu_error == 12) {
            OLED_Printf(0, 32, OLED_8X16, "ACC %d GYR %d",
                        (int)mpu_test.accel_mask, (int)mpu_test.gyro_mask);
            OLED_ShowString(0, 48, "X=1 Y=2 Z=4", OLED_8X16);
        }
        OLED_Update();
        for(;;){LED_Light(1);Delay_ms(100);LED_Light(0);Delay_ms(100);}
    }
    Timer_Init();
#if LINK_USART
    LinkInit();
#endif
    if (!watchdog_init()) {
        Lock = 1;
        Oil_Set = 0;
        Motor_Control();
        OLED_Clear();
        OLED_ShowString(0, 0, "IWDG ERR", OLED_8X16);
        OLED_Update();
        for (;;) {}  // Keep outputs off and let the watchdog reset the MCU.
    }
    for(;;){
        Data_Receive();
        if(ticks-adc>=10){adc=ticks;Power_Sample();}
        if(ticks-imu>=2){imu=ticks;Attitude_Data_Proc();}
        if(ticks-ctrl>=4){ctrl=ticks;Data_Proc();}
        int state=Flight_State();
        LED_Light(state==6 || (ticks/(state==5?500u:100u))%2);
        if(ticks-disp>=250){
            disp=ticks;
            OLED_Printf(0,0,OLED_6X8,"S%d %04dmV   ",state,(int)(Battery_average*1000));
            OLED_UpdateArea(0,0,80,8);
        }
        if(ticks!=feed){feed=ticks;IWDG_ReloadCounter();}
    }
}
