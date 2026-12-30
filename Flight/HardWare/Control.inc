/* Included once in Data_Proc.c. Main owns control state. IRQ only revokes PWM. */
#include "Guard.h"
static Guard guard;
static volatile uint8_t lease, tripped;
static uint8_t goodPower,lowPower,badPower,initPower,disarmReason;
static float stickPitchCmd,stickRollCmd,estVelPitch,estVelRoll;
static uint16_t pilotOilSet,altOilRef;
static uint32_t altSteadySince,flowAirSince;
static float altInt,autoTrimPitch,autoTrimRoll;
static uint8_t yawResetSeen,yawResetSeq;
/* 250Hz tilt-accel prediction + 40ms delay-aligned steady-state Kalman velocity fusion */
#define KF_DELAY_N 10u
static float kfVx,kfVy,kfAxBias,kfAyBias;
static float kfHistVx[KF_DELAY_N],kfHistVy[KF_DELAY_N];
static float gndPitch,gndRoll;
static uint32_t kfLastFlowFrm;
static uint8_t kfHistIdx,kfActive,gndInit;
static void kfReset(void){
    kfVx=flowNav.vx_mps;
    kfVy=flowNav.vy_mps;
    float p0=gndInit ? gndPitch : Pitch;
    float r0=gndInit ? gndRoll  : Roll;
    kfAxBias=-9.80665f*sinf(p0*0.0174532925f);
    kfAyBias=-9.80665f*sinf(r0*0.0174532925f);
    for(uint8_t i=0u;i<KF_DELAY_N;i++){
        kfHistVx[i]=kfVx;
        kfHistVy[i]=kfVy;
    }
    kfHistIdx=0u;
    kfLastFlowFrm=flowTof.flow_frames;
    kfActive=0u;
}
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
    Lock=1; Oil_Set=0; pilotOilSet=0; altOilRef=0; altSteadySince=0; flowAirSince=0; altInt=0.0f;
    autoTrimPitch=autoTrimRoll=0.0f;
    kfReset();
    stickPitchCmd=stickRollCmd=estVelPitch=estVelRoll=0.0f;
    flowNav.pos_x_m=flowNav.pos_y_m=0.0f;
    flowNav.pitch_corr_deg=flowNav.roll_corr_deg=0.0f;
    flowNav.alt_pwm_corr=0; flowNav.alt_locked=0u;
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
		flowHoldEn            =p[40];
		altHoldEn             =(uint8_t)(p[41]&1u);
		{
			uint8_t yseq=(uint8_t)(p[41]>>1);
			if(!yawResetSeen){
				yawResetSeen=1u;
				yawResetSeq=yseq;
			}else if(yseq!=yawResetSeq){
				yawResetSeq=yseq;
				MPU6050_Reset_Yaw();
				Yaw=0.0f;
				fly_yaw_zero=0.0f;
				PID_Yaw_Angle_Integral=0.0f;
			}
		}
		altMinCm              =get16(p+42);
		flowKp                =get16(p+44)*0.01f;
		flowKi                =get16(p+46)*0.01f;
		flowMaxDeg            =get16(p+48)*0.01f;
		flowMinCm             =get16(p+50);
		altKp                 =(float)get16(p+52);
		altKi                 =(float)get16(p+54);
		altKd                 =(float)get16(p+56);
		altMaxPwm             =get16(p+58);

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
    FlowTof_FeedGyro(gx,gy,Pitch,Roll);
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
        uint8_t tel[TEL_PAYLOAD_LEN];
        int16_t pc=(int16_t)(Pitch*100.0f);
        int16_t rc=(int16_t)(Roll*100.0f);
        int16_t yc=(int16_t)(Yaw*100.0f);
        uint16_t mv=(uint16_t)(Battery_average*1000.0f);
        int16_t vx_c=(int16_t)(flowNav.vx_mps*100.0f);
        int16_t vy_c=(int16_t)(flowNav.vy_mps*100.0f);
        int16_t pcc=(int16_t)(flowNav.pitch_corr_deg*100.0f);
        int16_t rcc=(int16_t)(flowNav.roll_corr_deg*100.0f);
        int32_t ap_h=(int32_t)flowNav.alt_pwm_corr/2;
        if(ap_h>127) ap_h=127; else if(ap_h<-127) ap_h=-127;
        uint8_t ftf=(uint8_t)((flowNav.flow_ok?1u:0u)|(flowNav.alt_ok?2u:0u)|
                              (flowNav.alt_locked?4u:0u)|(flowTof.flow_quality==245u?8u:0u)|
                              (((uint8_t)flowTof.tof_status&0x0Fu)<<4));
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
        put16(tel+14,flowTof.tof_dist_mm);
        put16(tel+16,(uint16_t)vx_c);
        put16(tel+18,(uint16_t)vy_c);
        put16(tel+20,(uint16_t)pcc);
        put16(tel+22,(uint16_t)rcc);
        tel[24]=(uint8_t)(int8_t)ap_h;
        tel[25]=ftf;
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
    pilotOilSet=p[3]*36u;
    if(!flowNav.alt_locked) Oil_Set=pilotOilSet;
    Lock=0;
    if(!pilotOilSet){clearControl();Lock=0;}
}
void Data_Proc(void){
    supervise();
    if(bench.active){benchUpdate();return;}
    if(!guard.armed || pilotOilSet < 720u){
        if(guard.imuOK){
            if(!gndInit){ gndPitch=Pitch; gndRoll=Roll; gndInit=1u; }
            else{ gndPitch=0.96f*gndPitch+0.04f*Pitch; gndRoll=0.96f*gndRoll+0.04f*Roll; }
        }
    }
    if(!guard.armed || !pilotOilSet) return;
    const float dt=0.004f;
    /* 1. Optical-flow horizontal velocity + position hold + persistent Auto-Trim (gyro-compensated).
     *    Engage quickly once above flowMinCm for >= 30ms with hysteresis (exit 2cm lower) to prevent
     *    mid-flight dropouts when altitude momentarily dips near flowMinCm. */
    float min_h = (float)flowMinCm * 0.01f;
    float exit_h = (min_h > 0.025f) ? (min_h - 0.02f) : (min_h * 0.5f);
    float gate_h = flowAirSince ? exit_h : min_h;
    if(pilotOilSet >= PID_I_Oil_Min && flowNav.alt_ok && flowNav.alt_m >= gate_h){
        if(!flowAirSince) flowAirSince = ticks;
    }else{
        flowAirSince = 0u;
    }
    if(flowHoldEn && flowAirSince && (ticks - flowAirSince >= 30u) && flowNav.flow_ok){
        /* 250Hz tilt-acceleration prediction + 40ms delay-aligned optical-flow Kalman fusion */
        if(!kfActive){
            kfReset();
            kfActive=1u;
        }
        float ax_p = -9.80665f * sinf(Pitch * 0.0174532925f) - kfAxBias;
        float ay_p = -9.80665f * sinf(Roll  * 0.0174532925f) - kfAyBias;
        kfVx += ax_p * dt;
        kfVy += ay_p * dt;
        if(kfVx > 1.5f) kfVx = 1.5f; else if(kfVx < -1.5f) kfVx = -1.5f;
        if(kfVy > 1.5f) kfVy = 1.5f; else if(kfVy < -1.5f) kfVy = -1.5f;

        if(flowTof.flow_frames != kfLastFlowFrm){
            kfLastFlowFrm = flowTof.flow_frames;
            if(flowTof.flow_quality == 245u){
                float evx = flowNav.vx_mps - kfHistVx[kfHistIdx];
                float evy = flowNav.vy_mps - kfHistVy[kfHistIdx];
                /* Overdamped steady-state Kalman gains at ~50Hz (L1=5.8/s, L2=4.8/s^2, zeta=1.32) */
                float dvx = 0.12f * evx;
                float dvy = 0.12f * evy;
                kfVx += dvx;
                kfVy += dvy;
                kfAxBias -= 0.10f * evx;
                kfAyBias -= 0.10f * evy;
                if(kfAxBias > 1.5f) kfAxBias = 1.5f; else if(kfAxBias < -1.5f) kfAxBias = -1.5f;
                if(kfAyBias > 1.5f) kfAyBias = 1.5f; else if(kfAyBias < -1.5f) kfAyBias = -1.5f;
                for(uint8_t i=0u;i<KF_DELAY_N;i++){
                    kfHistVx[i] += dvx;
                    kfHistVy[i] += dvy;
                }
            }
        }
        kfHistVx[kfHistIdx] = kfVx;
        kfHistVy[kfHistIdx] = kfVy;
        if(++kfHistIdx >= KF_DELAY_N) kfHistIdx = 0u;

        float vx_use = kfVx;
        float vy_use = kfVy;
        float max_d = flowMaxDeg;
        float trim_max = max_d * 0.80f;
        if(trim_max > 5.5f) trim_max = 5.5f;
        uint32_t air_ms = ticks - flowAirSince;
        float ramp = (float)(air_ms - 30u) / 150.0f;
        if(ramp < 0.15f) ramp = 0.15f; else if(ramp > 1.0f) ramp = 1.0f;
        /* Cascade Position -> Target Return Velocity -> Velocity PI (commercial hover architecture):
         * Outer P converts position error into an explicit return-to-origin velocity command;
         * Inner PI tracks (v - v_target) so Auto-Trim rapidly cancels zero/battery-sag drift
         * AND actively flies the quad back to (0, 0) instead of settling with an offset. */
        float kx = (flowKi > 0.01f) ? (0.25f * flowKi) : 0.0f; /* 1.0 s^-1 at flowKi=4.0 */
        if(kx > 1.25f) kx = 1.25f;
        float ki_v = flowKi; /* Velocity-error integral into Auto-Trim (4.0 deg/m at flowKi=4.0) */
        if(ki_v > 5.0f) ki_v = 5.0f;
        const float v_ret_max = 0.28f; /* Max smooth return-to-origin speed (28 cm/s) */

        if(stickPitchCmd == 0.0f){
            float px = flowNav.pos_x_m + vx_use * dt;
            if(px > 0.80f) px = 0.80f; else if(px < -0.80f) px = -0.80f;
            flowNav.pos_x_m = px;
            float vx_tgt = -kx * px;
            if(vx_tgt > v_ret_max) vx_tgt = v_ret_max; else if(vx_tgt < -v_ret_max) vx_tgt = -v_ret_max;
            float evx = vx_use - vx_tgt;
            float dyn_p = ramp * (flowKp * evx);
            float pc_pre = autoTrimPitch + dyn_p;
            if(ramp >= 0.60f && !((pc_pre >= max_d && evx > 0.0f) || (pc_pre <= -max_d && evx < 0.0f))){
                autoTrimPitch += ki_v * evx * dt;
                if(autoTrimPitch > trim_max) autoTrimPitch = trim_max;
                else if(autoTrimPitch < -trim_max) autoTrimPitch = -trim_max;
            }
            float pc = autoTrimPitch + dyn_p;
            if(pc > max_d) pc = max_d; else if(pc < -max_d) pc = -max_d;
            flowNav.pitch_corr_deg = pc;
        }else{
            flowNav.pos_x_m *= 0.90f;
            flowNav.pitch_corr_deg = autoTrimPitch;
        }
        if(stickRollCmd == 0.0f){
            float py = flowNav.pos_y_m + vy_use * dt;
            if(py > 0.80f) py = 0.80f; else if(py < -0.80f) py = -0.80f;
            flowNav.pos_y_m = py;
            float vy_tgt = -kx * py;
            if(vy_tgt > v_ret_max) vy_tgt = v_ret_max; else if(vy_tgt < -v_ret_max) vy_tgt = -v_ret_max;
            float evy = vy_use - vy_tgt;
            float dyn_r = ramp * (flowKp * evy);
            float rc_pre = autoTrimRoll + dyn_r;
            if(ramp >= 0.60f && !((rc_pre >= max_d && evy > 0.0f) || (rc_pre <= -max_d && evy < 0.0f))){
                autoTrimRoll += ki_v * evy * dt;
                if(autoTrimRoll > trim_max) autoTrimRoll = trim_max;
                else if(autoTrimRoll < -trim_max) autoTrimRoll = -trim_max;
            }
            float rc = autoTrimRoll + dyn_r;
            if(rc > max_d) rc = max_d; else if(rc < -max_d) rc = -max_d;
            flowNav.roll_corr_deg = rc;
        }else{
            flowNav.pos_y_m *= 0.90f;
            flowNav.roll_corr_deg = autoTrimRoll;
        }
        getpitch_SET = stickPitchCmd + flowNav.pitch_corr_deg;
        getroll_SET  = stickRollCmd  + flowNav.roll_corr_deg;
    }else if(pilotOilSet > PID_I_Oil_Min){
        /* Graceful fallback when texture lost or below min_h: freeze learned Auto-Trim & preserve origin */
        kfActive = 0u;
        flowNav.pitch_corr_deg = autoTrimPitch + 0.92f * (flowNav.pitch_corr_deg - autoTrimPitch);
        flowNav.roll_corr_deg  = autoTrimRoll  + 0.92f * (flowNav.roll_corr_deg  - autoTrimRoll);
        flowNav.pos_x_m        *= 0.996f;
        flowNav.pos_y_m        *= 0.996f;
        getpitch_SET = stickPitchCmd + flowNav.pitch_corr_deg;
        getroll_SET  = stickRollCmd  + flowNav.roll_corr_deg;
    }else{
        estVelPitch=estVelRoll=0.0f;
        autoTrimPitch=autoTrimRoll=0.0f;
        kfReset();
        flowNav.pos_x_m=flowNav.pos_y_m=0.0f;
        flowNav.pitch_corr_deg=flowNav.roll_corr_deg=0.0f;
        getpitch_SET=stickPitchCmd;
        getroll_SET =stickRollCmd;
    }
    /* 2. Soft VL53L1X laser altitude hold (locks when throttle stick is held steady >=250ms,
     *    with 4cm exit hysteresis once locked so brief dips below altMinCm are caught instead of dropped). */
    float alt_min_m = (float)altMinCm * 0.01f;
    float alt_exit_m = (alt_min_m > 0.05f) ? (alt_min_m - 0.04f) : 0.03f;
    float alt_gate_m = flowNav.alt_locked ? alt_exit_m : alt_min_m;
    if(altHoldEn && pilotOilSet >= 1368u && flowNav.alt_ok && flowNav.alt_m >= alt_gate_m){
        int diff = (int)pilotOilSet - (int)altOilRef;
        if(diff > 36 || diff < -36){
            altOilRef = pilotOilSet;
            altSteadySince = ticks;
            flowNav.alt_locked = 0u;
            flowNav.alt_target_m = flowNav.alt_m;
            altInt *= 0.92f;
        }else if(!flowNav.alt_locked && (ticks - altSteadySince >= 250u)){
            float tgt = flowNav.alt_m;
            if(tgt < alt_min_m) tgt = alt_min_m; else if(tgt > 2.00f) tgt = 2.00f;
            flowNav.alt_target_m = tgt;
            flowNav.alt_locked = 1u;
            altInt = 0.0f;
        }
        if(flowNav.alt_locked){
            float aerr = flowNav.alt_target_m - flowNav.alt_m;
            altInt += aerr * dt;
            if(altInt > 1.50f) altInt = 1.50f; else if(altInt < -1.50f) altInt = -1.50f;
            float apwm = altKp * aerr + altKi * altInt - altKd * flowNav.vz_mps;
            float amax = (float)altMaxPwm;
            if(apwm > amax) apwm = amax; else if(apwm < -amax) apwm = -amax;
            flowNav.alt_pwm_corr = (int16_t)apwm;
            int32_t eff = (int32_t)pilotOilSet + (int32_t)flowNav.alt_pwm_corr;
            if(eff < 1296) eff = 1296; else if(eff > 3200) eff = 3200;
            Oil_Set = (uint16_t)eff;
        }else{
            float apwm = -0.60f * altKd * flowNav.vz_mps;
            if(apwm > 90.0f) apwm = 90.0f; else if(apwm < -90.0f) apwm = -90.0f;
            flowNav.alt_pwm_corr = (int16_t)apwm;
            int32_t eff = (int32_t)pilotOilSet + (int32_t)flowNav.alt_pwm_corr;
            if(eff < 0) eff = 0; else if(eff > 3200) eff = 3200;
            Oil_Set = (uint16_t)eff;
        }
    }else{
        flowNav.alt_locked = 0u;
        flowNav.alt_pwm_corr = 0;
        altInt = 0.0f;
        altOilRef = pilotOilSet;
        altSteadySince = ticks;
        Oil_Set = pilotOilSet;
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
