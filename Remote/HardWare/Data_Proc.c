#include "stm32f10x.h"                  // Device header
#include "Variable.h"
#include "OLED.h"
#include "RadioLink.h"
#include "PowerDetection.h"
#include "Encoder.h"

#include "Transmit.inc"
static uint8_t mapStick(uint16_t adc, int32_t lowAdc, int32_t highAdc)
{
	int32_t span = highAdc - lowAdc;
	int32_t num  = (int32_t)adc - lowAdc;
	if (span < 0) { span = -span; num = -num; }
	if (num <= 0) return 0;
	if (num >= span) return 100;
	return (uint8_t)((num * 100 + span / 2) / span);
}

void Data_Proc(void)
{
	/*------数据处理------*/
	//按实际焊接摇杆通道与方向校准映射（美国手 Mode 2）：
	//  左上下 Rocker_Value[1]: 下(91%)->0低油门, 上(5%)->100高油门  -> LX(油门)
	//  左左右 Rocker_Value[0]: 左(92%)->0,       右(0%)->100        -> LY
	//  右上下 Rocker_Value[3]: 上(97%)->0前倾,   下(9%)->100后倾    -> RX(俯仰 p[4])
	//  右左右 Rocker_Value[2]: 左(3%)->0左倾,    右(97%)->100右倾   -> RY(横滚 p[5])
	LX = mapStick(Rocker_Value[1], 3604, 328);
	LY = mapStick(Rocker_Value[0], 3685, 82);
	RX = mapStick(Rocker_Value[3], 3890, 450);
	RY = mapStick(Rocker_Value[2], 205, 3890);

	/* 调试架定油门 + 一键锁油门定高(K8) / 一键柔和降落(K5) 状态机 */
	{
		static uint32_t holdRampTick, landStepTick, landTouchTick;
		static uint8_t  landPrevMode;
		if(holdEstop){
			holdEstop=0; holdTarget=0; holdCurrent=0;
			thrLockMode=0; autoLandMode=0; thrLockVal=0; landThr=0;
			Lock=1; Key_LED=7;
		}
		if(holdEnable>1u) holdEnable=1u;
		if(holdTarget>HOLD_MAX) holdTarget=HOLD_MAX;
		if(Lock || inMot()){
			thrLockMode=0; autoLandMode=0; thrLockVal=0; landThr=0;
			landPrevMode=0; landTouchTick=0;
		}else if(autoLandMode){
			if(!landPrevMode){
				landStepTick=ticks;
				landTouchTick=0;
			}
			/* 每120ms缓降1%油门(240ms降2% < 飞控250ms锁高阈值，避免定高反抗重锁)，全程保留光流定点 */
			if(ticks-landStepTick>=120u){
				landStepTick=ticks;
				if(landThr>16u) landThr--;
			}
			/* 激光测距贴地(<=3.2cm 持续220ms)或油门降至16%兜底 -> 自动停桨上锁 */
			if(LinkFlightFresh() && landThr<=42u && LinkFlightDistMm()<=32u){
				if(!landTouchTick) landTouchTick=ticks;
				else if(ticks-landTouchTick>=220u){
					Lock=1; autoLandMode=0; thrLockMode=0; landThr=0; thrLockVal=0;
					holdTarget=0; holdCurrent=0; Key_LED=7;
				}
			}else{
				landTouchTick=0;
			}
			if(autoLandMode && landThr<=16u){
				Lock=1; autoLandMode=0; thrLockMode=0; landThr=0; thrLockVal=0;
				holdTarget=0; holdCurrent=0; Key_LED=7;
			}
		}
		landPrevMode=autoLandMode;
		if(!holdEnable || Lock || inMot()){
			holdTarget=0; holdCurrent=0; holdRampTick=ticks;
		}else{
			if(holdCurrent>holdTarget){
				holdCurrent=holdTarget;
				holdRampTick=ticks;
			}else if(holdCurrent<holdTarget && ticks-holdRampTick>=100u){
				holdRampTick=ticks;
				uint32_t next=holdCurrent+2u;
				holdCurrent=(next>holdTarget)?holdTarget:next;
			}
		}
	}
	//获取当前手柄电量
	Battery_Value=(3.3*2*Rocker_Value[4]/4096);

	//获得编码器数据
	Encoder_pulse=Encoder_Get();
    if(inMot()){MotEncoder(Encoder_pulse);Encoder_pulse=0;}
	int32_t enc=(int32_t)Encoder_number+Encoder_pulse;
    Encoder_number=enc>180?180:enc< -180?-180:enc;
	
	Yaw_Control=(Encoder_number/2)+100;
	if(Yaw_Control>=190) 
	{
		Yaw_Control=190;
		Encoder_number=180;
	}
	if(Yaw_Control<=10)
	{
		Yaw_Control=10;
		Encoder_number=-180;
	}
	
	/*------无线通信信息处理------*/
	//获取当前的PID参数
	
	PID_Data[0][0]=pitch_angle_balance_Kp;
	PID_Data[0][1]=pitch_angle_balance_Ki;
	PID_Data[0][2]=pitch_angle_balance_Kd;
	PID_Data[1][0]=roll_angle_balance_Kp;
	PID_Data[1][1]=roll_angle_balance_Ki;
	PID_Data[1][2]=roll_angle_balance_Kd;
	PID_Data[2][0]=yaw_angle_balance_Kp;
	PID_Data[2][1]=yaw_angle_balance_Ki;
	PID_Data[2][2]=yaw_angle_balance_Kd;
	PID_Data[3][0]=pitch_gyro_balance_Kp;
	PID_Data[3][1]=pitch_gyro_balance_Ki;
	PID_Data[3][2]=pitch_gyro_balance_Kd;
	PID_Data[4][0]=roll_gyro_balance_Kp;
	PID_Data[4][1]=roll_gyro_balance_Ki;
	PID_Data[4][2]=roll_gyro_balance_Kd;
	PID_Data[5][0]=yaw_gyro_balance_Kp;
	PID_Data[5][1]=yaw_gyro_balance_Ki;
	PID_Data[5][2]=yaw_gyro_balance_Kd;
    if(Lock) prepareConfig();
}
static void drawMenuSidebar(void)
{
	static const char *labels[5] = {"CTL","FLY","PID","NAV","BAT"};
	uint8_t top = (OLED_Choose_Row > 4u) ? 1u : 0u;
	uint8_t sel = (OLED_Choose_Row >= 1u && OLED_Choose_Row <= 5u) ? (uint8_t)(OLED_Choose_Row - 1u - top) : 0u;
	for(uint8_t i=0;i<4u;i++){
		OLED_ShowString(0, (uint8_t)(16u*i), (char *)labels[top + i], OLED_8X16);
	}
	OLED_ShowString(24, (uint8_t)(16u*sel), "*", OLED_8X16);
	OLED_ReverseArea(0, (uint8_t)(16u*sel), 32, 16);
}
void Data_Display(void)
{
	if(inMot())motDraw();
    else if(!OLED_Choose_Page && OLED_Choose_Row==MOT_PAGE){
        OLED_Clear();
        OLED_ShowString(0,0,"MOT*  MOTOR TEST",OLED_8X16);
        OLED_ReverseArea(0,0,32,16);
        OLED_ShowString(0,20,"REMOVE ALL PROPS",OLED_6X8);
        OLED_ShowString(0,32,"OK: OPEN   UP: BAT",OLED_6X8);
        OLED_ShowString(0,48,"LOCK = STOP",OLED_6X8);
    }else switch(OLED_Choose_Page)
	{
		case 0:/*主菜单界面*/
				
		  OLED_Clear();
			drawMenuSidebar();
			if(Lock==1)
			{
				OLED_ShowString(40,0,failures>=10?LINK_DOWN_TEXT:!validConfig(config)?"BAD PID":holdEnable?"LOCK H":"LOCK",OLED_8X16);
				if(holdEnable)
					OLED_Printf(40,16,OLED_6X8,"HLD: 0%% E:%3d",Yaw_Control-100);
				else
					OLED_Printf(40,16,OLED_6X8,"Raw:%3d E:%3d",LX,Yaw_Control-100);
			}
			else
			{
				if(autoLandMode){
					OLED_ShowString(40,0,"LANDING",OLED_8X16);
					OLED_Printf(40,16,OLED_6X8,"Lnd:%2u%% %3ucm",(unsigned)landThr,(unsigned)(LinkFlightDistMm()/10u));
				}else if(thrLockMode){
					OLED_ShowString(40,0,"ALT HLD",OLED_8X16);
					OLED_Printf(40,16,OLED_6X8,"Lck:%2u%% %3ucm",(unsigned)thrLockVal,(unsigned)(LinkFlightDistMm()/10u));
				}else if(holdEnable){
					OLED_ShowString(40,0,"ARM HLD",OLED_8X16);
					OLED_Printf(40,16,OLED_6X8,"H:%2u/%2u E:%3d",(unsigned)holdCurrent,(unsigned)holdTarget,Yaw_Control-100);
				}else{
					OLED_ShowString(40,0,"ARM REQ",OLED_8X16);
					OLED_Printf(40,16,OLED_6X8,"Oil:%3d E:%3d",LX,Yaw_Control-100);
				}
			}
            OLED_Printf(40,24,OLED_6X8,"Rem:%4.2fV",Battery_Value);
            if(LinkFlightFresh()){
                OLED_Printf(40,32,OLED_6X8,"Fly:%4.2fV S%u",LinkFlightMv()*0.001f,(unsigned)LinkFlightState());
                OLED_Printf(40,40,OLED_6X8,"Pit:%6.1f",LinkFlightPitch()*0.01f);
                OLED_Printf(40,48,OLED_6X8,"Rol:%6.1f",LinkFlightRoll()*0.01f);
                OLED_Printf(40,56,OLED_6X8,"Yaw:%6.1f",LinkFlightYaw()*0.01f);
            }else{
                OLED_ShowString(40,32,"Fly:--.--V --",OLED_6X8);
                OLED_ShowString(40,40,"Pit:  --.-",OLED_6X8);
                OLED_ShowString(40,48,"Rol:  --.-",OLED_6X8);
                OLED_ShowString(40,56,"Yaw:  --.-",OLED_6X8);
            }
		  	
		  break;
		
		case 1:/*遥感数据*/
		  OLED_Clear();	
		 	drawMenuSidebar();
		  OLED_Printf(50,0 ,OLED_8X16,"LX:%d",LX);
		  OLED_Printf(50,16,OLED_8X16,"LY:%d",LY);
		  OLED_Printf(50,32,OLED_8X16,"RY:%d",RY);
		  OLED_Printf(50,48,OLED_8X16,"RX:%d",RX);
		  
			break;
		
		case 2:/*初始角度*/
			OLED_Clear();
	
		 	drawMenuSidebar();
			OLED_Printf(50,0 ,OLED_6X8,"Fly_Zero:");
			OLED_Printf(50,12,OLED_6X8,"Preci:%04.3f",Tuning_precision[Tuning_precision_index]);
			OLED_Printf(50,28,OLED_6X8,"pitch:%04.3f",fly_pitch_zero);
			OLED_Printf(50,40,OLED_6X8,"roll:%04.3f",fly_roll_zero);
			OLED_Printf(50,52,OLED_6X8,"yaw: RST(K3)");
			switch(OLED_Choose_Data[OLED_Choose_Page])
			{	
				case 1://选择精度
					OLED_ReverseArea(52,12,66,8);
				  break;
				case 2://第一个数据
					OLED_ReverseArea(50,28,72,8);
					break;
				case 3://第二个数据
					OLED_ReverseArea(50,40,72,8);
					break;
			  case 4://第三个数据
					OLED_ReverseArea(50,52,72,8);
					break;
			}
	  	
			break;
		
		case 3:/*参数设置*/
			OLED_Clear();
		 	drawMenuSidebar();
		  /*PID调试*/
			if(OLED_Choose_Data[OLED_Choose_Page]<=4)
			{
				OLED_Printf(52,0 ,OLED_6X8,"Angle_Pitch:");
				OLED_Printf(52,12,OLED_6X8,"Preci:%04.3f",Tuning_precision[Tuning_precision_index]);
				OLED_Printf(52,28,OLED_6X8,"P:%04.3f",pitch_angle_balance_Kp);
				OLED_Printf(52,40,OLED_6X8,"I:%04.3f",pitch_angle_balance_Ki);
				OLED_Printf(52,52,OLED_6X8,"D:%04.3f",pitch_angle_balance_Kd);
			}
			else if(OLED_Choose_Data[OLED_Choose_Page]<=8)
			{
				OLED_Printf(52,0,OLED_6X8,"Angle_Roll:");
				OLED_Printf(52,12,OLED_6X8,"Preci:%04.3f",Tuning_precision[Tuning_precision_index]);
				OLED_Printf(52,28,OLED_6X8,"P:%04.3f",roll_angle_balance_Kp);
				OLED_Printf(52,40,OLED_6X8,"I:%04.3f",roll_angle_balance_Ki);
				OLED_Printf(52,52,OLED_6X8,"D:%04.3f",roll_angle_balance_Kd);
	   	}
			else if(OLED_Choose_Data[OLED_Choose_Page]<=12)
			{
				OLED_Printf(52,0,OLED_6X8,"Angle_Yaw:");
				OLED_Printf(52,12,OLED_6X8,"Preci:%04.3f",Tuning_precision[Tuning_precision_index]);
				OLED_Printf(52,28,OLED_6X8,"P:%04.3f",yaw_angle_balance_Kp);
				OLED_Printf(52,40,OLED_6X8,"I:%04.3f",yaw_angle_balance_Ki);
				OLED_Printf(52,52,OLED_6X8,"D:%04.3f",yaw_angle_balance_Kd);
			}
			else if(OLED_Choose_Data[OLED_Choose_Page]<=16)
			{
				OLED_Printf(52,0,OLED_6X8,"Gyro_Pitch:");
				OLED_Printf(52,12,OLED_6X8,"Preci:%04.3f",Tuning_precision[Tuning_precision_index]);
				OLED_Printf(52,28,OLED_6X8,"P:%04.3f",pitch_gyro_balance_Kp);
				OLED_Printf(52,40,OLED_6X8,"I:%04.3f",pitch_gyro_balance_Ki);
				OLED_Printf(52,52,OLED_6X8,"D:%04.3f",pitch_gyro_balance_Kd);
			}
			else if(OLED_Choose_Data[OLED_Choose_Page]<=20)
			{
				OLED_Printf(52,0,OLED_6X8,"Gyro_Roll:");
				OLED_Printf(52,12,OLED_6X8,"Preci:%04.3f",Tuning_precision[Tuning_precision_index]);
				OLED_Printf(52,28,OLED_6X8,"P:%04.3f",roll_gyro_balance_Kp);
				OLED_Printf(52,40,OLED_6X8,"I:%04.3f",roll_gyro_balance_Ki);
				OLED_Printf(52,52,OLED_6X8,"D:%04.3f",roll_gyro_balance_Kd);
				
			}
			else if(OLED_Choose_Data[OLED_Choose_Page]<=24)
			{
				OLED_Printf(52,0,OLED_6X8,"Gyro_Yaw:");
				OLED_Printf(52,12,OLED_6X8,"Preci:%04.3f",Tuning_precision[Tuning_precision_index]);
				OLED_Printf(52,28,OLED_6X8,"P:%04.3f",yaw_gyro_balance_Kp);
				OLED_Printf(52,40,OLED_6X8,"I:%04.3f",yaw_gyro_balance_Ki);
				OLED_Printf(52,52,OLED_6X8,"D:%04.3f",yaw_gyro_balance_Kd);
			}
			switch(OLED_Choose_Data[OLED_Choose_Page])
			{
				case 1:
				case 5:
				case 9:
				case 13:
				case 17:
				case 21:
					OLED_ReverseArea(52,12,66,8);
				break;

				//显示外环数据
				case 2://第一个数据
				case 6://第四个数据
				case 10://第七个数据
					OLED_ReverseArea(52,28,54,8);
					break;
				case 3://第二个数据
				case 7://第五个数据
				case 11://第八个数据
					OLED_ReverseArea(52,40,54,8);
					break;
				case 4://第三个数据
				case 8://第六个数据
				case 12://第九个数据
					OLED_ReverseArea(52,52,54,8);
					break;
				
				//显示内环数据
				case 14://第一个数据
				case 18://第四个数据
				case 22://第七个数据
					OLED_ReverseArea(52,28,42,8);
					break;
				case 15://第二个数据
				case 19://第五个数据
				case 23://第八个数据
					OLED_ReverseArea(52,40,42,8);
					break;
				case 16://第三个数据
				case 20://第六个数据
				case 24://第九个数据
					OLED_ReverseArea(52,52,42,8);
					break;
			}
			
	    	
			break;

		case 4:/*光流 & 激光定高专属页 (NAV)*/
			OLED_Clear();
			drawMenuSidebar();
			if(OLED_Choose_Data[4]<=5)
			{
				OLED_Printf(46,0 ,OLED_6X8,"Flow(1/2):");
				OLED_Printf(46,12,OLED_6X8,"En:%d",flow_en>=0.5f?1:0);
				OLED_Printf(46,22,OLED_6X8,"Kp:%04.1f",flow_kp);
				OLED_Printf(46,32,OLED_6X8,"Ki:%04.1f",flow_ki);
				OLED_Printf(46,42,OLED_6X8,"Max:%03.1f",flow_max_deg);
				OLED_Printf(46,52,OLED_6X8,"MinH:%2dcm",(int)(flow_min_cm+0.5f));
				static const uint8_t fy[5]={12,22,32,42,52};
				if(OLED_Choose_Data[4]>=1 && OLED_Choose_Data[4]<=5)
					OLED_ReverseArea(46,fy[OLED_Choose_Data[4]-1],76,8);
			}
			else
			{
				OLED_Printf(46,0 ,OLED_6X8,"Alt(2/2):");
				OLED_Printf(46,10,OLED_6X8,"En:%d",alt_en>=0.5f?1:0);
				OLED_Printf(46,19,OLED_6X8,"MinH:%2dcm",(int)(alt_min_cm+0.5f));
				OLED_Printf(46,28,OLED_6X8,"P:%4d",(int)(alt_kp+0.5f));
				OLED_Printf(46,37,OLED_6X8,"I:%4d",(int)(alt_ki+0.5f));
				OLED_Printf(46,46,OLED_6X8,"D:%4d",(int)(alt_kd+0.5f));
				OLED_Printf(46,55,OLED_6X8,"Max:%3d",(int)(alt_max_pwm+0.5f));
				static const uint8_t ay[6]={10,19,28,37,46,55};
				if(OLED_Choose_Data[4]>=6 && OLED_Choose_Data[4]<=11)
					OLED_ReverseArea(46,ay[OLED_Choose_Data[4]-6],76,8);
			}
			break;
			
	  case 5:/*显示电量*/
			OLED_Clear();
			drawMenuSidebar();
    	OLED_Printf(50,0,OLED_8X16,"B:%04.2f",Battery_Value);
		  break;
	}

    static uint8_t page;
    OLED_UpdateArea(0,page*8,128,8);
    page=(page+1)%8;
}
