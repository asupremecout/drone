#include "Protocol.h"
#include "RadioLink.h"
#include <stdint.h>
#include "Delay.h"
#include "stm32f10x.h"                  // Device header
#include "Variable.h"


#define OUTPUT1(x) GPIO_WriteBit(GPIOB,GPIO_Pin_12,(BitAction)(x))
#define OUTPUT2(x) GPIO_WriteBit(GPIOB,GPIO_Pin_6,(BitAction)(x))


void Key_Init(void)
{
	/*开启时钟*/
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB,ENABLE);
	/*配置GPIO*/
	GPIO_InitTypeDef GPIO_InitStructure;
	
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_Out_OD;//推挽输出
	GPIO_InitStructure.GPIO_Pin=GPIO_Pin_12|GPIO_Pin_6;
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_SetBits(GPIOB, GPIO_Pin_12 | GPIO_Pin_6);
	GPIO_Init(GPIOB,&GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_IPU;//上拉输入
	GPIO_InitStructure.GPIO_Pin=GPIO_Pin_0|GPIO_Pin_11;
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(GPIOB,&GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Pin=GPIO_Pin_6|GPIO_Pin_7;
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(GPIOA,&GPIO_InitStructure);
	
}


uint8_t Key_GetNum(void)
{
	uint8_t Temp;
	if (Key_Num)
	{
		Temp = Key_Num;
		Key_Num = 0;
		return Temp;
	}
	return 0;
}

/* Matrix rows are open drain. K2 and K6 share PA7. Release both rows
   and check that the input pull-ups have restored all columns first. */
#define KEY_AMBIGUOUS 0xffu
static uint8_t keyColumns(void)
{
    uint32_t a = GPIOA->IDR;
    uint32_t b = GPIOB->IDR;
    return (uint8_t)((!(b & GPIO_Pin_11) ? 1u : 0u) |
                     (!(a & GPIO_Pin_7)  ? 2u : 0u) |
                     (!(a & GPIO_Pin_6)  ? 4u : 0u) |
                     (!(b & GPIO_Pin_0)  ? 8u : 0u));
}

static int rowsReleased(void)
{
    GPIO_SetBits(GPIOB, GPIO_Pin_12 | GPIO_Pin_6);
    /* Bound the wait on a stuck column. Require two high samples. */
    for (unsigned i=0; i<8; ++i) {
        Delay_us(10);
        if (!keyColumns()) {
            Delay_us(5);
            if (!keyColumns()) return 1;
        }
    }
    return 0;
}

uint8_t Key_GetState(void)
{
    int clean = rowsReleased();
    /* Scan K5..K8 first, preserving immediate priority for LOCK. */
    OUTPUT2(0);
    Delay_us(10);
    uint8_t high = keyColumns();
    int recovered = rowsReleased();
    if (high & 4u) return 7;
    if (!clean || !recovered) return KEY_AMBIGUOUS;

    OUTPUT1(0);
    Delay_us(10);
    uint8_t low = keyColumns();
    OUTPUT1(1);
    uint8_t pressed = (uint8_t)((high << 4) | low);
    if (!pressed) return 0;
    if (pressed & (pressed-1u)) return KEY_AMBIGUOUS;
    uint8_t code=1;
    while (pressed >>= 1) ++code;
    return code;
}

#include "Buttons.inc"
void KeyNum(void)
{
		Key_Tick();
		Key_NumberCurr=Key_GetNum();
        if(MotKey(Key_NumberCurr,rawKey,stableKey))return;
		if(!Lock){
			if(holdEnable && Key_NumberCurr==1){
				uint32_t next=holdTarget+5u;
				holdTarget=(next>HOLD_MAX)?HOLD_MAX:next;
				Key_LED=1;
			}else if(holdEnable && Key_NumberCurr==2){
				holdTarget=(holdTarget>=5u)?(holdTarget-5u):0u;
				Key_LED=2;
			}else if(!holdEnable && Key_NumberCurr==8){
				/* 起飞/飞行中再按一次解锁键(K8)：锁定当前油门实现激光定高 */
				if(autoLandMode){
					if(landThr>=36u){
						autoLandMode=0;
						thrLockMode=1;
						thrLockVal=landThr;
						Key_LED=8;
					}
				}else if(!thrLockMode){
					uint8_t cur=(LX<=0)?0u:(LX>=100?100u:(uint8_t)LX);
					if(cur>=35u){
						if(cur>70u) cur=70u;
						thrLockVal=cur;
						thrLockMode=1;
						Key_LED=8;
					}
				}else{
					/* 摇杆回到锁定值附近(±6%)再按K8安全切回手动，防止摇杆归零时误按坠机 */
					int diff=(int)LX-(int)thrLockVal;
					if(diff>=-6 && diff<=6){
						thrLockMode=0;
						Key_LED=8;
					}
				}
			}else if(Key_NumberCurr==5){
				/* 起飞/飞行中按返回键(K5)：一键平滑自动降落并在触地后自动上锁 */
				if(!autoLandMode){
					uint8_t cur=holdEnable ? (uint8_t)(holdCurrent>HOLD_MAX?HOLD_MAX:holdCurrent)
					          : (thrLockMode ? thrLockVal
					          : ((LX<=0)?0u:(LX>=100?100u:(uint8_t)LX)));
					if(cur<30u){
						Lock=1; thrLockMode=0; autoLandMode=0; thrLockVal=0; landThr=0;
						holdTarget=0; holdCurrent=0; Key_LED=7;
					}else{
						uint8_t base=cur;
						if(LinkFlightFresh()){
							uint8_t avg=LinkFlightAvgPwm();
							if(avg>=38u && avg<base) base=avg;
						}
						if(base>62u) base=62u;
						landThr=(base>36u)?(uint8_t)(base-2u):34u;
						thrLockMode=0;
						holdTarget=0;
						autoLandMode=1;
						Key_LED=5;
					}
				}
			}else if(thrLockMode && !holdEnable && Key_NumberCurr==1){
				if(thrLockVal<70u) thrLockVal++;
				Key_LED=1;
			}else if(thrLockMode && !holdEnable && Key_NumberCurr==2){
				if(thrLockVal>35u) thrLockVal--;
				Key_LED=2;
			}
			return;
		}
		
		if(Key_NumberCurr==1)   //上一个
		{
			switch(OLED_Choose_Page)
			{
				case 0://菜单界面
				  OLED_Choose_Row--;
			    if(OLED_Choose_Row<1) OLED_Choose_Row=1;
					break;
				case 2://飞行数据（机械零点调整）
					OLED_Choose_Data[OLED_Choose_Page]--;
				  if(OLED_Choose_Data[OLED_Choose_Page] <1) 
					OLED_Choose_Data[OLED_Choose_Page] =1;
					break;
				case 3://PID数据（飞控PID调整）
					OLED_Choose_Data[OLED_Choose_Page]--;
				  if(OLED_Choose_Data[OLED_Choose_Page] <1) 
					OLED_Choose_Data[OLED_Choose_Page] =1;
					break;
				case 4://NAV数据（光流与激光定高专属页）
					OLED_Choose_Data[OLED_Choose_Page]--;
				  if(OLED_Choose_Data[OLED_Choose_Page] <1) 
					OLED_Choose_Data[OLED_Choose_Page] =1;
					break;
			}
			
			Key_LED=1;
		}
	  else if(Key_NumberCurr==2)//下一个
		{		
			switch(OLED_Choose_Page)
			{
				case 0://菜单界面
					OLED_Choose_Row++;
			    if(OLED_Choose_Row>MOT_PAGE) OLED_Choose_Row=MOT_PAGE;
					break;
				case 2://飞行数据（机械零点调整）
					OLED_Choose_Data[OLED_Choose_Page]++;
				  if(OLED_Choose_Data[OLED_Choose_Page] >4) 
					OLED_Choose_Data[OLED_Choose_Page] =4;
			  	break;
				case 3://PID数据（飞控PID调整）
					OLED_Choose_Data[OLED_Choose_Page]++;
				 if(OLED_Choose_Data[OLED_Choose_Page] >24) 
					OLED_Choose_Data[OLED_Choose_Page] =24;
					break;
				case 4://NAV数据（光流与激光定高专属页）
					OLED_Choose_Data[OLED_Choose_Page]++;
				 if(OLED_Choose_Data[OLED_Choose_Page] >11) 
					OLED_Choose_Data[OLED_Choose_Page] =11;
					break;
			}
						
			Key_LED=2;
		}
	  else if(Key_NumberCurr==3)//数值减（主菜单下为一键偏航归零）
		{			
			if(OLED_Choose_Page==0)
			{
				yawResetReq=1u;
				Key_LED=3;
				return;
			}
			switch(OLED_Choose_Page==2 ? OLED_Choose_Data[2] : 0)
			{
				case 1://选择精度
					if(Tuning_precision_index==0) Tuning_precision_index=3;
					Tuning_precision_index--;
				  break;
				
				case 2:
					fly_pitch_zero-=Tuning_precision[Tuning_precision_index];
					break;
				case 3:
					fly_roll_zero-=Tuning_precision[Tuning_precision_index];
					break;
				case 4:
					yawResetReq=1u;
					break;
			}
			
			switch(OLED_Choose_Page==3 ? OLED_Choose_Data[3] : 0)
			{
				case 1:
				case 5:
				case 9:
				case 13:
				case 17:
				case 21:
					if(Tuning_precision_index==0) Tuning_precision_index=3;
					Tuning_precision_index--;
				  break;

				
				//外环
				case 2:
					pitch_angle_balance_Kp-=Tuning_precision[Tuning_precision_index];
				  if(pitch_angle_balance_Kp<0)pitch_angle_balance_Kp=0;
					break;
				case 3:
					pitch_angle_balance_Ki-=Tuning_precision[Tuning_precision_index];
				  if(pitch_angle_balance_Ki<0)pitch_angle_balance_Ki=0;
					break;
				case 4:
					pitch_angle_balance_Kd-=Tuning_precision[Tuning_precision_index];
				  if(pitch_angle_balance_Kd<0) pitch_angle_balance_Kd=0;
					break;
				case 6:
					roll_angle_balance_Kp-=Tuning_precision[Tuning_precision_index];
				  if(roll_angle_balance_Kp<0)roll_angle_balance_Kp=0;
					break;
				case 7:
					roll_angle_balance_Ki-=Tuning_precision[Tuning_precision_index];
				  if(roll_angle_balance_Ki<0)roll_angle_balance_Ki=0;
				  break;
				case 8:
					roll_angle_balance_Kd-=Tuning_precision[Tuning_precision_index];
			  	if(roll_angle_balance_Kd<0)	roll_angle_balance_Kd=0;
					break;
				case 10:
					yaw_angle_balance_Kp-=Tuning_precision[Tuning_precision_index];
				  if(yaw_angle_balance_Kp<0)yaw_angle_balance_Kp=0;
					break;
				case 11:
					yaw_angle_balance_Ki-=Tuning_precision[Tuning_precision_index];
			  	if(yaw_angle_balance_Ki<0)yaw_angle_balance_Ki=0;
					break;
				case 12:
					yaw_angle_balance_Kd-=Tuning_precision[Tuning_precision_index];
				  if(yaw_angle_balance_Kd<0) yaw_angle_balance_Kd=0;
					break;
				
				//内环
				case 14:
					pitch_gyro_balance_Kp-=Tuning_precision[Tuning_precision_index];
				  if(pitch_gyro_balance_Kp<0) pitch_gyro_balance_Kp=0;
					break;
				case 15:
					pitch_gyro_balance_Ki-=Tuning_precision[Tuning_precision_index];
				  if(pitch_gyro_balance_Ki<0) pitch_gyro_balance_Ki=0;
					break;
				case 16:
					pitch_gyro_balance_Kd-=Tuning_precision[Tuning_precision_index];
			  	if(pitch_gyro_balance_Kd<0) pitch_gyro_balance_Kd=0;
					break;
				case 18:
					roll_gyro_balance_Kp-=Tuning_precision[Tuning_precision_index];
				  if(roll_gyro_balance_Kp<0) roll_gyro_balance_Kp=0;
					break;
				case 19:
					roll_gyro_balance_Ki-=Tuning_precision[Tuning_precision_index];
			  	if(roll_gyro_balance_Ki<0) roll_gyro_balance_Ki=0;
				  break;
				case 20:
					roll_gyro_balance_Kd-=Tuning_precision[Tuning_precision_index];
				  if(roll_gyro_balance_Kd<0) roll_gyro_balance_Kd=0;
					break;
				case 22:
					yaw_gyro_balance_Kp-=Tuning_precision[Tuning_precision_index];
			  	if(yaw_gyro_balance_Kp<0) yaw_gyro_balance_Kp=0;
					break;
				case 23:
					yaw_gyro_balance_Ki-=Tuning_precision[Tuning_precision_index];
			  	if(yaw_gyro_balance_Ki<0) yaw_gyro_balance_Ki=0;
					break;
				case 24:
					yaw_gyro_balance_Kd-=Tuning_precision[Tuning_precision_index];
				  if(yaw_gyro_balance_Kd<0) yaw_gyro_balance_Kd=0;
					break;
			}
			switch(OLED_Choose_Page==4 ? OLED_Choose_Data[4] : 0)
			{
				//光流定点 (1..5)
				case 1: flow_en = (flow_en>=0.5f)?0.0f:1.0f; break;
				case 2: flow_kp -= 0.5f; if(flow_kp<0) flow_kp=0; break;
				case 3: flow_ki -= 0.2f; if(flow_ki<0) flow_ki=0; break;
				case 4: flow_max_deg -= 0.5f; if(flow_max_deg<0) flow_max_deg=0; break;
				case 5: flow_min_cm -= 1.0f; if(flow_min_cm<4.0f) flow_min_cm=4.0f; break;
				//激光定高 (6..11)
				case 6: alt_en = (alt_en>=0.5f)?0.0f:1.0f; break;
				case 7: alt_min_cm -= 1.0f; if(alt_min_cm<6.0f) alt_min_cm=6.0f; break;
				case 8: alt_kp -= 20.0f; if(alt_kp<0) alt_kp=0; break;
				case 9: alt_ki -= 20.0f; if(alt_ki<0) alt_ki=0; break;
				case 10: alt_kd -= 20.0f; if(alt_kd<0) alt_kd=0; break;
				case 11: alt_max_pwm -= 20.0f; if(alt_max_pwm<0) alt_max_pwm=0; break;
			}
		}
	  else if(Key_NumberCurr==4)//数值加（主菜单下同样支持一键偏航归零）
		{
			if(OLED_Choose_Page==0)
			{
				yawResetReq=1u;
				Key_LED=4;
				return;
			}
			switch(OLED_Choose_Page==2 ? OLED_Choose_Data[2] : 0)
			{
				case 1://选择精度
					Tuning_precision_index++;
				  if(Tuning_precision_index>2) Tuning_precision_index=0;
				  break;
				
				case 2:
					fly_pitch_zero+=Tuning_precision[Tuning_precision_index];
					break;
				case 3:
					fly_roll_zero+=Tuning_precision[Tuning_precision_index];
					break;
				case 4:
					yawResetReq=1u;
					break;
			}
			switch(OLED_Choose_Page==3 ? OLED_Choose_Data[3] : 0)
			{
				case 1:
				case 5:
				case 9:
				case 13:
				case 17:
				case 21:
				  Tuning_precision_index++;
				  if(Tuning_precision_index>2) Tuning_precision_index=0;
				  break;
	
				
				//外环
				case 2:
					pitch_angle_balance_Kp+=Tuning_precision[Tuning_precision_index];
					break;
				case 3:
					pitch_angle_balance_Ki+=Tuning_precision[Tuning_precision_index];
					break;
				case 4:
					pitch_angle_balance_Kd+=Tuning_precision[Tuning_precision_index];
					break;
				case 6:
					roll_angle_balance_Kp+=Tuning_precision[Tuning_precision_index];
					break;
				case 7:
					roll_angle_balance_Ki+=Tuning_precision[Tuning_precision_index];
				  break;
				case 8:
					roll_angle_balance_Kd+=Tuning_precision[Tuning_precision_index];
					break;
				case 10:
					yaw_angle_balance_Kp+=Tuning_precision[Tuning_precision_index];
					break;
				case 11:
					yaw_angle_balance_Ki+=Tuning_precision[Tuning_precision_index];
					break;
				case 12:
					yaw_angle_balance_Kd+=Tuning_precision[Tuning_precision_index];
					break;
				
				//内环
				case 14:
					pitch_gyro_balance_Kp+=Tuning_precision[Tuning_precision_index];
					break;
				case 15:
					pitch_gyro_balance_Ki+=Tuning_precision[Tuning_precision_index];
					break;
				case 16:
					pitch_gyro_balance_Kd+=Tuning_precision[Tuning_precision_index];
					break;
				case 18:
					roll_gyro_balance_Kp+=Tuning_precision[Tuning_precision_index];
					break;
				case 19:
					roll_gyro_balance_Ki+=Tuning_precision[Tuning_precision_index];
				  break;
				case 20:
					roll_gyro_balance_Kd+=Tuning_precision[Tuning_precision_index];
					break;
				case 22:
					yaw_gyro_balance_Kp+=Tuning_precision[Tuning_precision_index];
					break;
				case 23:
					yaw_gyro_balance_Ki+=Tuning_precision[Tuning_precision_index];
					break;
				case 24:
					yaw_gyro_balance_Kd+=Tuning_precision[Tuning_precision_index];
					break;
			}
			switch(OLED_Choose_Page==4 ? OLED_Choose_Data[4] : 0)
			{
				//光流定点 (1..5)
				case 1: flow_en = (flow_en>=0.5f)?0.0f:1.0f; break;
				case 2: flow_kp += 0.5f; if(flow_kp>20.0f) flow_kp=20.0f; break;
				case 3: flow_ki += 0.2f; if(flow_ki>10.0f) flow_ki=10.0f; break;
				case 4: flow_max_deg += 0.5f; if(flow_max_deg>8.0f) flow_max_deg=8.0f; break;
				case 5: flow_min_cm += 1.0f; if(flow_min_cm>50.0f) flow_min_cm=50.0f; break;
				//激光定高 (6..11)
				case 6: alt_en = (alt_en>=0.5f)?0.0f:1.0f; break;
				case 7: alt_min_cm += 1.0f; if(alt_min_cm>50.0f) alt_min_cm=50.0f; break;
				case 8: alt_kp += 20.0f; if(alt_kp>1000.0f) alt_kp=1000.0f; break;
				case 9: alt_ki += 20.0f; if(alt_ki>500.0f) alt_ki=500.0f; break;
				case 10: alt_kd += 20.0f; if(alt_kd>500.0f) alt_kd=500.0f; break;
				case 11: alt_max_pwm += 20.0f; if(alt_max_pwm>400.0f) alt_max_pwm=400.0f; break;
			}

		}
 
		else if(Key_NumberCurr==7)
		{	
			Lock=1;
			Key_LED=7;
		}
	  else if(Key_NumberCurr==8 && CanArm()) 
		{
			Lock=0;
			Key_LED=8;
		}
	  else if(Key_NumberCurr==5) /*返回菜单界面*/
		{
			OLED_Choose_Page=0;
			//清除选择的数据
			for(unsigned i=0;i<sizeof OLED_Choose_Data;i++)
			OLED_Choose_Data[i]=0;
		}
	  else if(Key_NumberCurr==6) /*确认按键*/
		{
			/*偏航角一键归零*/
			if(OLED_Choose_Page==2 && OLED_Choose_Data[2]==4)
			{
				yawResetReq=1u;
				Key_LED=11;
				return;
			}
			
  		if(OLED_Choose_Row>=sizeof OLED_Choose_Data) return;
            OLED_Choose_Page=OLED_Choose_Row;
			OLED_Choose_Data[OLED_Choose_Page]=1;
					
			Key_LED=11;
		}
	
	
	
	
}
