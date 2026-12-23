/*头文件引用*/
#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "RadioLink.h"
#include "Rocker_ADC.h"
#include "Timer.h"
#include "Data_Proc.h"
#include "Variable.h"
#include "Key.h"
#include "LED.h"
#include "PowerDetection.h"
#include "Encoder.h"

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
        
    }
}

int main(void){
    uint32_t disp=0,feed=0;
#if !LINK_USART
    uint32_t send=0;
#endif
    Delay_ms(150);  // Allow the OLED supply to settle on cold power-up.
    OLED_Init();
#if !LINK_USART
    LinkInit();
#endif
    Key_Init();
    Rocker_ADC_Init();
    LED_Init();
    Encoder_Init();
    Timer_Init();
#if LINK_USART
    LinkInit();
#endif
    if (!watchdog_init()) {
        // Stay locked and never start transmitting if initialization failed.
        Lock = 1;
        OLED_Clear();
        OLED_ShowString(0, 0, "IWDG ERR", OLED_8X16);
        OLED_Update();
        for (;;) {}  // Do not feed the watchdog. Let it reset the MCU.
    }
    for(;;){
#if LINK_USART
        LinkPoll();
#endif
        if(ticks!=feed){
            feed=ticks;
            int ok=DMA_GetFlagStatus(DMA1_FLAG_TC1) && !DMA_GetFlagStatus(DMA1_FLAG_TE1);
            DMA_ClearFlag(DMA1_FLAG_TC1);
            SampleValid(ok);
            Data_Proc();
            uint8_t before=Lock;
            KeyNum();
            LED_Control();
#if LINK_USART
            if(LinkDue((!before && Lock) || MotUrgent()))Data_Send();
#else
            if(before!=Lock || MotUrgent() || ticks-send>=10){send=ticks;Data_Send();}
#endif
            if(ticks-disp>=(OLED_Choose_Page==MOT_PAGE?12u:35u)){disp=ticks;Data_Display();}
            IWDG_ReloadCounter();
        }
    }
}
