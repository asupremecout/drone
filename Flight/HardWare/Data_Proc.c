#include "stm32f10x.h"                  // Device header
#include "RadioLink.h"
#include "Variable.h"
#include "MPU6050.h"
#include "MPU6050.h"
#include "inv_mpu.h"
#include "OLED.h"
#include "PowerDetection.h"
#include "Motor.h"
#include "LED.h"
#include "FlowTof.h"

//角度转弧度，参与PID计算
#define DEG_TO_RAD 0.0174532925f


/*经过观察后得出*/
//飞机向前倾斜--pitch负数增大      角速度：  即是绕Y轴 gy负
//飞机向后倾斜--pitch正数增大                          gy正

//飞机向左倾斜--roll正数增大                 即是绕X轴 gx正
//飞机向右倾斜--roll负数增大                           gx负

//从上往下看：
//飞机逆时针--yaw正数增大                    即是绕Z轴 gz正
//飞机顺时针--yaw负数增大                              gz负

/*---PID调控数据处理---*/

#define PID_Oil_Min 360
#define PID_I_Oil_Min 1260   // 35%油门以上允许光流/航向激活
#define PID_ATT_I_OIL_MIN 1404 // 39%油门以上(临近离地)才累加俯仰/横滚外环积分，防止地面提前攒满卡死光流刹车
#define PWM_MAX 2880
#define PWM_MIN 360

#define ANGLE_ERR_THRESHOLD 10.0f   // 外环积分分离阈值：避免3°以上静差直接锁死积分
#define TARGET_GYRO_MAX 300.0f       // 最大目标角速度（°/s），空心杯推荐±50
#define TARGET_GYRO_MIN -300.0f
#define I_ANGLE_IMAX 900.0f           // 外环积分上限（收紧防饱和退不下来压死光流反向刹车）

#define GYRO_ERR_THRESHOLD  3.0f   // 内环积分分离阈值（角速度误差<5°/s才累加）
#define TARGET_PWM_MAX 1000           // 最大目标PWM
#define TARGET_PWM_MIN -1000
#define I_GYRO_IMAX 1200.0f           // 积分上限（适配角速度指令）

int16_t Limit_PWM(int16_t pwm) {
    if(pwm > PWM_MAX) return PWM_MAX;
    if(pwm < PWM_MIN) return PWM_MIN;
    return pwm;
}

/*--------------------*/
/*--------俯仰--------*/
/*--------------------*/
//角度外环
float Pitch_Angle_Balance(float Angle,float Gyro) //设置的角度与角速度
{
	float PID_Angle_Out;
	PID_Pitch_Angle_err=(fly_pitch_zero+getpitch_SET)-Angle;//期望值(0点＋遥控值)-实际值
	
	if(Oil_Set > PID_ATT_I_OIL_MIN  && fabsf(pitch_angle_balance_Ki) > (1e-6f))
  {
		// 积分分离：只有误差绝对值小于阈值，才累加积分（避免大误差饱和）
		if(fabsf(PID_Pitch_Angle_err) < ANGLE_ERR_THRESHOLD)
		{
			PID_Pitch_Angle_Integral += PID_Pitch_Angle_err;
			// 积分限幅（浮点型防溢出）
			PID_Pitch_Angle_Integral = fminf(PID_Pitch_Angle_Integral, (float)I_ANGLE_IMAX);
			PID_Pitch_Angle_Integral = fmaxf(PID_Pitch_Angle_Integral, (float)-I_ANGLE_IMAX);
		}
		//初步计算角度外环输出量（角速度）
		PID_Angle_Out=pitch_angle_balance_Kp*PID_Pitch_Angle_err+pitch_angle_balance_Ki*PID_Pitch_Angle_Integral-pitch_angle_balance_Kd*Gyro;
		// 积分抗饱和：输出的角速度超限时，反向修正积分（核心！）
		if(PID_Angle_Out > TARGET_GYRO_MAX)
		{
			PID_Pitch_Angle_Integral -= (PID_Angle_Out - TARGET_GYRO_MAX) / pitch_angle_balance_Ki;
		}
		else if(PID_Angle_Out < TARGET_GYRO_MIN)
		{
			PID_Pitch_Angle_Integral -= (PID_Angle_Out - TARGET_GYRO_MIN) / pitch_angle_balance_Ki;
		}	
		// 二次积分限幅
		PID_Pitch_Angle_Integral = fminf(PID_Pitch_Angle_Integral, (float)I_ANGLE_IMAX);
		PID_Pitch_Angle_Integral = fmaxf(PID_Pitch_Angle_Integral, (float)-I_ANGLE_IMAX);
		
  }
	else  PID_Pitch_Angle_Integral = 0; // 油门不足时清零积分
	
	//位置式PID公式-计算最终的输出量
	PID_Angle_Out=pitch_angle_balance_Kp*PID_Pitch_Angle_err+pitch_angle_balance_Ki*PID_Pitch_Angle_Integral-pitch_angle_balance_Kd*Gyro;
	//限幅度
	PID_Angle_Out = fminf(fmaxf(PID_Angle_Out, (float)TARGET_GYRO_MIN), (float)TARGET_GYRO_MAX);
	
	return PID_Angle_Out;
}

//角速度内环
int16_t Pitch_Gyro_Balance(float PID_Angle_Out,float Gyro) //设置的角度与角速度
{
	float PID_PWM_Balance;
  // 计算角速度误差：目标角速度（外环输出）- 实际角速度（DMP滤波后）
  PID_Pitch_Gyro_err = PID_Angle_Out - Gyro;
  // 边界条件：油门足够 + 内环Ki有效（非零）
  if (Oil_Set > PID_Oil_Min && fabsf(pitch_gyro_balance_Ki) > (1e-6f))
  {
		// 积分分离：仅角速度误差小的时候累加积分（避免大误差饱和）
		if (fabsf(PID_Pitch_Gyro_err) < GYRO_ERR_THRESHOLD)
		{
				PID_Pitch_Gyro_Integral += PID_Pitch_Gyro_err;
				//积分限幅：双向约束，防止积分溢出
				PID_Pitch_Gyro_Integral = fminf(PID_Pitch_Gyro_Integral, I_GYRO_IMAX);
				PID_Pitch_Gyro_Integral = fmaxf(PID_Pitch_Gyro_Integral, -I_GYRO_IMAX);
		}
		//初步计算内环输出（预判，用于积分抗饱和）
		PID_PWM_Balance=pitch_gyro_balance_Kp*PID_Pitch_Gyro_err+pitch_gyro_balance_Ki*PID_Pitch_Gyro_Integral
		+pitch_gyro_balance_Kd*(PID_Pitch_Gyro_err-PID_Pitch_Gyro_err_last);

		//积分抗饱和：输出超PWM限时，反向修正积分（核心！）
		if (PID_PWM_Balance > TARGET_PWM_MAX)
		{
				PID_Pitch_Gyro_Integral -= (PID_PWM_Balance - TARGET_PWM_MAX) / pitch_gyro_balance_Ki;
		}
		else if (PID_PWM_Balance < TARGET_PWM_MIN)
		{
				PID_Pitch_Gyro_Integral -= (PID_PWM_Balance - TARGET_PWM_MIN) / pitch_gyro_balance_Ki;
		}
		
		//二次积分限幅
		PID_Pitch_Gyro_Integral = fminf(PID_Pitch_Gyro_Integral, I_GYRO_IMAX); 
    PID_Pitch_Gyro_Integral = fmaxf(PID_Pitch_Gyro_Integral, -I_GYRO_IMAX); 
		
	}
	else
	{
		//油门不足/Ki无效时，清零内环积分
		PID_Pitch_Gyro_Integral = 0.0f;
	}
	//重新计算最终输出（基于修正后的积分）
	PID_PWM_Balance=pitch_gyro_balance_Kp*PID_Pitch_Gyro_err+pitch_gyro_balance_Ki*PID_Pitch_Gyro_Integral
                  +pitch_gyro_balance_Kd*(PID_Pitch_Gyro_err-PID_Pitch_Gyro_err_last);
	// PWM限幅（内环最终输出是电机PWM，需转整型）
	PID_PWM_Balance = fminf(fmaxf(PID_PWM_Balance, (float)TARGET_PWM_MIN), (float)TARGET_PWM_MAX);
	//记录当前角速度，用于下一帧D项计算
	PID_Pitch_Gyro_err_last = PID_Pitch_Gyro_err;

	// 转整型返回（电机驱动需整型PWM）
	return (int16_t)PID_PWM_Balance;
}

/*--------------------*/
/*--------翻滚--------*/
/*--------------------*/
//角度外环
float Roll_Angle_Balance(float Angle,float Gyro) //设置的角度与角速度
{
	float PID_Angle_Out;
	PID_Roll_Angle_err=(fly_roll_zero+getroll_SET)-Angle;//期望值(0点＋遥控值)-实际值
	
	if(Oil_Set > PID_ATT_I_OIL_MIN && fabsf(roll_angle_balance_Ki) > (1e-6f))
  {
		// 积分分离：只有误差绝对值小于阈值，才累加积分（避免大误差饱和）
		if(fabsf(PID_Roll_Angle_err) < ANGLE_ERR_THRESHOLD)
		{
			PID_Roll_Angle_Integral += PID_Roll_Angle_err;
			// 积分限幅（浮点型防溢出）
			PID_Roll_Angle_Integral = fminf(PID_Roll_Angle_Integral, (float)I_ANGLE_IMAX);
			PID_Roll_Angle_Integral = fmaxf(PID_Roll_Angle_Integral, (float)-I_ANGLE_IMAX);
		}
		//初步计算角度外环输出量（角速度）
		PID_Angle_Out=roll_angle_balance_Kp*PID_Roll_Angle_err+roll_angle_balance_Ki*PID_Roll_Angle_Integral-roll_angle_balance_Kd*Gyro;
		
		//积分抗饱和：输出的角速度超限时，反向修正积分（核心！）
		if(PID_Angle_Out > TARGET_GYRO_MAX)
		{
			PID_Roll_Angle_Integral -= (PID_Angle_Out - TARGET_GYRO_MAX) / roll_angle_balance_Ki;
		}
		else if(PID_Angle_Out < TARGET_GYRO_MIN)
		{
			PID_Roll_Angle_Integral -= (PID_Angle_Out - TARGET_GYRO_MIN) / roll_angle_balance_Ki;
		}	
			//二次积分限幅
		PID_Roll_Angle_Integral = fminf(PID_Roll_Angle_Integral, (float)I_ANGLE_IMAX);
		PID_Roll_Angle_Integral = fmaxf(PID_Roll_Angle_Integral, (float)-I_ANGLE_IMAX);
  }
	else  PID_Roll_Angle_Integral = 0; // 油门不足时清零积分
	
	//位置式PID公式-计算最终的输出量
	PID_Angle_Out=roll_angle_balance_Kp*PID_Roll_Angle_err+roll_angle_balance_Ki*PID_Roll_Angle_Integral-roll_angle_balance_Kd*Gyro;
	//限幅度
	PID_Angle_Out = fminf(fmaxf(PID_Angle_Out, (float)TARGET_GYRO_MIN), (float)TARGET_GYRO_MAX);
	
	return PID_Angle_Out;
}

//角速度内环
int16_t Roll_Gyro_Balance(float PID_Angle_Out,float Gyro) //设置的角度与角速度
{
	float PID_PWM_Balance;
  // 计算角速度误差：目标角速度（外环输出）- 实际角速度（DMP滤波后）
  PID_Roll_Gyro_err = PID_Angle_Out - Gyro;
  // 边界条件：油门足够 + 内环Ki有效（非零）
  if (Oil_Set > PID_Oil_Min && fabsf(roll_gyro_balance_Ki) > (1e-6f))
  {
		// 积分分离：仅角速度误差小的时候累加积分（避免大误差饱和）
		if (fabsf(PID_Roll_Gyro_err) < GYRO_ERR_THRESHOLD)
		{
				PID_Roll_Gyro_Integral += PID_Roll_Gyro_err;
				//积分限幅：双向约束，防止积分溢出
				PID_Roll_Gyro_Integral = fminf(PID_Roll_Gyro_Integral, I_GYRO_IMAX);
				PID_Roll_Gyro_Integral = fmaxf(PID_Roll_Gyro_Integral, -I_GYRO_IMAX);
		}
		//初步计算内环输出（预判，用于积分抗饱和）
		PID_PWM_Balance=roll_gyro_balance_Kp*PID_Roll_Gyro_err+roll_gyro_balance_Ki*PID_Roll_Gyro_Integral
		+roll_gyro_balance_Kd*(PID_Roll_Gyro_err-PID_Roll_Gyro_err_last);

		//积分抗饱和：输出超PWM限时，反向修正积分（核心！）
		if (PID_PWM_Balance > TARGET_PWM_MAX)
		{
				PID_Roll_Gyro_Integral -= (PID_PWM_Balance - TARGET_PWM_MAX) / roll_gyro_balance_Ki;
		}
		else if (PID_PWM_Balance < TARGET_PWM_MIN)
		{
				PID_Roll_Gyro_Integral -= (PID_PWM_Balance - TARGET_PWM_MIN) / roll_gyro_balance_Ki;
		}
		
		//二次积分限幅
		PID_Roll_Gyro_Integral = fminf(PID_Roll_Gyro_Integral, I_GYRO_IMAX); 
    PID_Roll_Gyro_Integral = fmaxf(PID_Roll_Gyro_Integral, -I_GYRO_IMAX); 
		
	}
	else
	{
		//油门不足/Ki无效时，清零内环积分
		PID_Roll_Gyro_Integral = 0.0f;
	}
	//重新计算最终输出（基于修正后的积分）
	PID_PWM_Balance=roll_gyro_balance_Kp*PID_Roll_Gyro_err+roll_gyro_balance_Ki*PID_Roll_Gyro_Integral
                  +roll_gyro_balance_Kd*(PID_Roll_Gyro_err-PID_Roll_Gyro_err_last);
	//PWM限幅（内环最终输出是电机PWM，需转整型）
	PID_PWM_Balance = fminf(fmaxf(PID_PWM_Balance, (float)TARGET_PWM_MIN), (float)TARGET_PWM_MAX);
	//记录当前角速度，用于下一帧D项计算
	PID_Roll_Gyro_err_last = PID_Roll_Gyro_err;

	//转整型返回（电机驱动需整型PWM）
	return (int16_t)PID_PWM_Balance;
	
}

/*--------------------*/
/*--------航向--------*/
/*--------------------*/
//角度外环
float Yaw_Angle_Balance(float Angle,float Gyro) //设置的角度与角速度
{
	float PID_Angle_Out;
	PID_Yaw_Angle_err=(fly_yaw_zero+getyaw_SET)-Angle;
    if(PID_Yaw_Angle_err>180) PID_Yaw_Angle_err-=360;
    if(PID_Yaw_Angle_err< -180) PID_Yaw_Angle_err+=360;//期望值(0点＋遥控值)-实际值
	
	if(Oil_Set > PID_I_Oil_Min && fabsf(yaw_angle_balance_Ki) > (1e-6f))
  {
		// 积分分离：只有误差绝对值小于阈值，才累加积分（避免大误差饱和）
		if(fabsf(PID_Yaw_Angle_err) < ANGLE_ERR_THRESHOLD)
		{
			PID_Yaw_Angle_Integral += PID_Yaw_Angle_err;
			// 积分限幅（浮点型防溢出）
			PID_Yaw_Angle_Integral = fminf(PID_Yaw_Angle_Integral, (float)I_ANGLE_IMAX);
			PID_Yaw_Angle_Integral = fmaxf(PID_Yaw_Angle_Integral, (float)-I_ANGLE_IMAX);
		}
		//初步计算角度外环输出量（角速度）
		PID_Angle_Out=yaw_angle_balance_Kp*PID_Yaw_Angle_err+yaw_angle_balance_Ki*PID_Yaw_Angle_Integral-yaw_angle_balance_Kd*Gyro;
		// 积分抗饱和：输出的角速度超限时，反向修正积分（核心！）
		if(PID_Angle_Out > TARGET_GYRO_MAX)
		{
			PID_Yaw_Angle_Integral -= (PID_Angle_Out - TARGET_GYRO_MAX) / yaw_angle_balance_Ki;
		}
		else if(PID_Angle_Out < TARGET_GYRO_MIN)
		{
			PID_Yaw_Angle_Integral -= (PID_Angle_Out - TARGET_GYRO_MIN) / yaw_angle_balance_Ki;
		}	
		
				//二次积分限幅
		PID_Yaw_Angle_Integral = fminf(PID_Yaw_Angle_Integral, (float)I_ANGLE_IMAX);
		PID_Yaw_Angle_Integral = fmaxf(PID_Yaw_Angle_Integral, (float)-I_ANGLE_IMAX);
		
  }
	else  PID_Yaw_Angle_Integral = 0; // 油门不足时清零积分
	
	//位置式PID公式-计算最终的输出量
	PID_Angle_Out=yaw_angle_balance_Kp*PID_Yaw_Angle_err+yaw_angle_balance_Ki*PID_Yaw_Angle_Integral-yaw_angle_balance_Kd*Gyro;
	//限幅度
	PID_Angle_Out = fminf(fmaxf(PID_Angle_Out, (float)TARGET_GYRO_MIN), (float)TARGET_GYRO_MAX);
	return PID_Angle_Out;
}

//角速度内环
int16_t Yaw_Gyro_Balance(float PID_Angle_Out,float Gyro) //设置的角度与角速度
{
	float PID_PWM_Balance;
  // 计算角速度误差：目标角速度（外环输出）- 实际角速度（DMP滤波后）
  PID_Yaw_Gyro_err = PID_Angle_Out - Gyro;
  // 边界条件：油门足够 + 内环Ki有效（非零）
  if (Oil_Set > PID_Oil_Min && fabsf(yaw_gyro_balance_Ki) > (1e-6f))
  {
		// 积分分离：仅角速度误差小的时候累加积分（避免大误差饱和）
		if (fabsf(PID_Yaw_Gyro_err) < GYRO_ERR_THRESHOLD)
		{
				PID_Yaw_Gyro_Integral += PID_Yaw_Gyro_err;
				//积分限幅：双向约束，防止积分溢出
				PID_Yaw_Gyro_Integral = fminf(PID_Yaw_Gyro_Integral, I_GYRO_IMAX);
				PID_Yaw_Gyro_Integral = fmaxf(PID_Yaw_Gyro_Integral, -I_GYRO_IMAX);
		}
		//初步计算内环输出（预判，用于积分抗饱和）
		PID_PWM_Balance=yaw_gyro_balance_Kp*PID_Yaw_Gyro_err+yaw_gyro_balance_Ki*PID_Yaw_Gyro_Integral
		+yaw_gyro_balance_Kd*(PID_Yaw_Gyro_err-PID_Yaw_Gyro_err_last);

		//积分抗饱和：输出超PWM限时，反向修正积分（核心！）
		if (PID_PWM_Balance > TARGET_PWM_MAX)
		{
				PID_Yaw_Gyro_Integral -= (PID_PWM_Balance - TARGET_PWM_MAX) / yaw_gyro_balance_Ki;
		}
		else if (PID_PWM_Balance < TARGET_PWM_MIN)
		{
				PID_Yaw_Gyro_Integral -= (PID_PWM_Balance - TARGET_PWM_MIN) / yaw_gyro_balance_Ki;
		}
		
		//二次积分限幅
		PID_Yaw_Gyro_Integral = fminf(PID_Yaw_Gyro_Integral, I_GYRO_IMAX); 
    PID_Yaw_Gyro_Integral = fmaxf(PID_Yaw_Gyro_Integral, -I_GYRO_IMAX); 
		
	}
	else
	{
		// 油门不足/Ki无效时，清零内环积分
		PID_Yaw_Gyro_Integral = 0.0f;
	}
	//重新计算最终输出（基于修正后的积分）
	PID_PWM_Balance=yaw_gyro_balance_Kp*PID_Yaw_Gyro_err+yaw_gyro_balance_Ki*PID_Yaw_Gyro_Integral
		+yaw_gyro_balance_Kd*(PID_Yaw_Gyro_err-PID_Yaw_Gyro_err_last);
	//PWM限幅（内环最终输出是电机PWM，需转整型）
	PID_PWM_Balance = fminf(fmaxf(PID_PWM_Balance, (float)TARGET_PWM_MIN), (float)TARGET_PWM_MAX);
	// 记录当前角速度，用于下一帧D项计算
	PID_Yaw_Gyro_err_last = PID_Yaw_Gyro_err;

	//转整型返回（电机驱动需整型PWM）
	return (int16_t)PID_PWM_Balance;
	
}

static void Fly_task(void)
{
	//俯仰外环输出
	 Pitch_Angle_out=Pitch_Angle_Balance(Pitch,gy);   
	 Roll_Angle_out=Roll_Angle_Balance(Roll,gx);     
	 Yaw_Angle_out=Yaw_Angle_Balance(Yaw,gz);       
	//俯仰内环输出(直接叠加作用到PWM)
	 Pitch_Balance_out=Pitch_Gyro_Balance(Pitch_Angle_out,gy);
	 Roll_Balance_out=Roll_Gyro_Balance(Roll_Angle_out,gx);
	 Yaw_Balance_out=Yaw_Gyro_Balance(Yaw_Angle_out,gz);
	
	/*组合算法*/
	if(Oil_Set>PID_Oil_Min)  //油门大于10开始PID调试
	{
		PWM_OUT1= Oil_Set+Pitch_Balance_out-Roll_Balance_out-Yaw_Balance_out;
		PWM_OUT2= Oil_Set+Pitch_Balance_out+Roll_Balance_out+Yaw_Balance_out;
		PWM_OUT3= Oil_Set-Pitch_Balance_out-Roll_Balance_out+Yaw_Balance_out;
		PWM_OUT4= Oil_Set-Pitch_Balance_out+Roll_Balance_out-Yaw_Balance_out;
		/*PWM限幅*/
		PWM_OUT1=Limit_PWM(PWM_OUT1);
		PWM_OUT2=Limit_PWM(PWM_OUT2);
	  PWM_OUT3=Limit_PWM(PWM_OUT3);
		PWM_OUT4=Limit_PWM(PWM_OUT4);
	}
	else
	{
		PWM_OUT1= Oil_Set;
		PWM_OUT2= Oil_Set;
		PWM_OUT3= Oil_Set;
		PWM_OUT4= Oil_Set;
	}
	
	
}

#include "Control.inc"
