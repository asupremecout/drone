/* Included once in Data_Proc.c. Main owns control state. IRQ only revokes PWM. */
#include "Guard.h"
static Guard guard;
static volatile uint8_t lease, tripped;
static uint8_t goodPower,lowPower,badPower,initPower,disarmReason;
static float stickPitchCmd,stickRollCmd,estVelPitch,estVelRoll;
static float mapStickExpo(uint8_t raw,float maxDeg){
    float u=0.0f;
    if(raw<46u)      u=((float)((int)raw-46))/46.0f;
    else if(raw>54u) u=((float)((int)raw-54))/46.0f;
    else             return 0.0f;
    float a=fabsf(u);
    /* Soft indoor Expo: 40% linear + 60% quadratic (50% stick -> ~4.5 deg, full -> maxDeg). */
    return u*(0.40f+0.60f*a)*maxDeg;
}
static void clearControl(void){
    lease=0;
    Lock=1; Oil_Set=0;
    stickPitchCmd=stickRollCmd=estVelPitch=estVelRoll=0.0f;
    getpitch_SET=getroll_SET=0.0f;
    PWM_OUT1=PWM_OUT2=PWM_OUT3=PWM_OUT4=0;
    PID_Pitch_Angle_Integral=PID_Roll_Angle_Integral=PID_Yaw_Angle_Integral=0;
    PID_Pitch_Gyro_Integral=PID_Roll_Gyro_Integral=PID_Yaw_Gyro_Integral=0;
    PID_Pitch_Gyro_err_last=PID_Roll_Gyro_err_last=PID_Yaw_Gyro_err_last=0;
    Motor_Control();
}
static void commitConfig(void){
    const uint8_t *p=guard.config;
    fly_pitch_zero=((int)get16(p)-1000)*0.01f;
    fly_roll_zero=((int)get16(p+2)-1000)*0.01f;
    for(int i=0;i<6;i++) for(int j=0;j<3;j++)
        PID_Data[i][j]=get16(p+4+6*i+2*j)*0.001f;
    		pitch_angle_balance_Kp=PID_Data[0][0];
		pitch_angle_balance_Ki=PID_Data[0][1];
		pitch_angle_balance_Kd=PID_Data[0][2];
		roll_angle_balance_Kp =PID_Data[1][0];
		roll_angle_balance_Ki =PID_Data[1][1];
		roll_angle_balance_Kd =PID_Data[1][2];
		yaw_angle_balance_Kp  =PID_Data[2][0];
		yaw_angle_balance_Ki  =PID_Data[2][1];
		yaw_angle_balance_Kd  =PID_Data[2][2];
		pitch_gyro_balance_Kp =PID_Data[3][0];
		pitch_gyro_balance_Ki =PID_Data[3][1];
		pitch_gyro_balance_Kd =PID_Data[3][2];
		roll_gyro_balance_Kp  =PID_Data[4][0];
		roll_gyro_balance_Ki  =PID_Data[4][1];
		roll_gyro_balance_Kd  =PID_Data[4][2];
		yaw_gyro_balance_Kp   =PID_Data[5][0];
		yaw_gyro_balance_Ki   =PID_Data[5][1];
		yaw_gyro_balance_Kd   =PID_Data[5][2];

}
void Safety_Tick(void){
    if(lease && --lease==0){
        tripped=1;
        TIM2->CCR1=TIM2->CCR2=TIM2->CCR3=TIM2->CCR4=0;
    }
}
#include "Bench.inc"
static void supervise(void){
    if(ticks-guard.power>=100) goodPower=lowPower=badPower=0;
    if(guard.armed){
        if(ticks-guard.rx>=LINK_MS) disarmReason=DR_LINK_LOST;
        else if(ticks-guard.imu>=IMU_MS || !guard.imuOK) disarmReason=DR_IMU_LOST;
        else if(ticks-guard.power>=100 || !guard.powerOK) disarmReason=DR_LOW_BATT;
        else if(tripped) disarmReason=DR_CPU_LEASE;
    }
    expire(&guard,ticks);
    benchCheck();
    if(tripped){inhibit(&guard);tripped=0;}
    connect_protect=!guard.linked;
    Battery_Protect=!guard.powerOK;
    if(!guard.armed && !(bench.active && bench.phase==MS_ON)){lease=0;clearControl();}
}
void Power_Sample(void){
    float v=GetBattery();
    supervise();
    guard.power=ticks;
    if(!initPower){Battery_average=v;initPower=1;}
    else if(v>=2.0f && v<=4.8f) Battery_average=0.9f*Battery_average+0.1f*v;
    if(!(v>=2.2f && v<=4.55f)){
        if(++badPower>=10){guard.powerOK=goodPower=0;badPower=10;}
    }else{
        badPower=0;
        if(!guard.powerOK){
            if(Battery_average<3.60f) goodPower=0;
            else if(++goodPower>=50){guard.powerOK=1;lowPower=0;}
        }else{
            float floorV=guard.armed ? 3.20f : 3.50f;
            uint8_t lim=guard.armed ? 50u : 30u;
            if(Battery_average<=floorV){
                if(++lowPower>=lim){guard.powerOK=goodPower=0;lowPower=0;}
            }else lowPower=0;
        }
    }
    supervise();
}
void Attitude_Data_Proc(void){
    float p,r,y,xg,yg,zg;
    supervise();
    if(MPU6050_DMP_Get_Data(&p,&r,&y,&xg,&yg,&zg)) return;
    if(!(fabsf(p)<=90.1f && fabsf(r)<=180.1f && fabsf(y)<=180.1f &&
         fabsf(xg)<=2000 && fabsf(yg)<=2000 && fabsf(zg)<=2000)){
        guard.imuOK=0; supervise(); return;
    }
    supervise();
    Pitch=p; Roll=r; Yaw=y;
    if(!guard.imuOK){gx=xg; gy=yg; gz=zg;}
    else{
        gx=0.55f*gx+0.45f*xg;
        gy=0.55f*gy+0.45f*yg;
        gz=0.55f*gz+0.45f*zg;
    }
    guard.imu=ticks; guard.imuOK=1;
}
int Flight_State(void);
void Data_Receive(void){
    uint8_t p[FRAME_BYTES];
    supervise();
    if(!LinkReceive(p)) return;
    if(motFrame(p)){benchRx(p);return;}
    if(bench.active)benchLeave();
    uint8_t was=guard.armed;
    int level=fabsf(Pitch)<15 && fabsf(Roll)<15 &&
              fabsf(gx)<15 && fabsf(gy)<15 && fabsf(gz)<15;
    int fresh=acceptFrame(&guard,p,ticks,level);
    supervise();
    if(!fresh) return;
    if(!was && guard.armed) disarmReason=DR_NONE;
    else if(was && !guard.armed && !disarmReason) disarmReason=p[2]?DR_USER_LOCK:DR_CFG_BAD;
    {
        uint8_t tel[14];
        int16_t pc=(int16_t)(Pitch*100.0f);
        int16_t rc=(int16_t)(Roll*100.0f);
        int16_t yc=(int16_t)(Yaw*100.0f);
        uint16_t mv=(uint16_t)(Battery_average*1000.0f);
        tel[0]=(uint8_t)Flight_State();
        tel[1]=(uint8_t)((guard.armed?1u:0u)|(guard.configured?2u:0u)|
                         (guard.powerOK?4u:0u)|(guard.imuOK?8u:0u)|(guard.linked?16u:0u)|
                         ((disarmReason&7u)<<5));
        put16(tel+2,(uint16_t)pc);
        put16(tel+4,(uint16_t)rc);
        put16(tel+6,(uint16_t)yc);
        put16(tel+8,mv);
        tel[10]=(uint8_t)(TIM2->CCR1/36u);
        tel[11]=(uint8_t)(TIM2->CCR2/36u);
        tel[12]=(uint8_t)(TIM2->CCR3/36u);
        tel[13]=(uint8_t)(TIM2->CCR4/36u);
        LinkConfirm(p,tel);
    }
    if(!guard.armed){
        if(p[2] && guard.configured) commitConfig();
        return;
    }
    if(!was) fly_yaw_zero=Yaw;
    stickPitchCmd=mapStickExpo(p[4],13.0f);
    stickRollCmd=-mapStickExpo(p[5],13.0f);
    getpitch_SET=stickPitchCmd;
    getroll_SET=stickRollCmd;
    getyaw_SET=(int)p[6]-100;
    Oil_Set=p[3]*36u;
    Lock=0;
    if(!Oil_Set){clearControl();Lock=0;}
}
void Data_Proc(void){
    supervise();
    if(bench.active){benchUpdate();return;}
    if(!guard.armed || !Oil_Set) return;
    /* Leaky virtual-velocity auto-brake: counter-tilts up to +-3 deg on stick release
     * to arrest coasting momentum smoothly, strictly decaying to 0 with zero runaway. */
    if(Oil_Set > PID_I_Oil_Min){
        const float dt=0.004f;
        float brakePitch=(stickPitchCmd==0.0f)?(-0.20f*estVelPitch):0.0f;
        float brakeRoll =(stickRollCmd ==0.0f)?(-0.20f*estVelRoll) :0.0f;
        if(brakePitch> 1.5f) brakePitch= 1.5f; else if(brakePitch<-1.5f) brakePitch=-1.5f;
        if(brakeRoll > 1.5f) brakeRoll = 1.5f; else if(brakeRoll <-1.5f) brakeRoll =-1.5f;
        getpitch_SET=stickPitchCmd+brakePitch;
        getroll_SET =stickRollCmd +brakeRoll;
        estVelPitch+=(getpitch_SET-1.40f*estVelPitch)*dt;
        estVelRoll +=(getroll_SET -1.40f*estVelRoll )*dt;
    }else{
        estVelPitch=estVelRoll=0.0f;
        getpitch_SET=stickPitchCmd;
        getroll_SET =stickRollCmd;
    }
    Fly_task();
    /* Recheck deadlines after the floating-point work, before publishing. */
    __disable_irq();
    uint32_t now=ticks;
    expire(&guard,now);
    if(tripped || !guard.armed){
        inhibit(&guard); lease=0; clearControl();
    }else{
        uint32_t left=LINK_MS-(now-guard.rx);
        if(left>IMU_MS-(now-guard.imu)) left=IMU_MS-(now-guard.imu);
        if(left>100u-(now-guard.power)) left=100u-(now-guard.power);
        lease=(uint8_t)(left<16u?left:16u);
        Motor_Control();
    }
    __enable_irq();
}
int Flight_State(void){
    if(!guard.imuOK) return 1;
    if(!guard.powerOK) return 2;
    if(bench.active) return bench.phase==MS_ON?8:7;
    if(!guard.linked) return 3;
    if(!guard.configured) return 4;
    if(guard.armed) return 6;
    return guard.ready && ticks-guard.idleSince>=500 ? 5 : 0;
}
