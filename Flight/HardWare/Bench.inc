/* Separate, locked bench state. The normal controller cannot arm in this state.
   A new output requires STOP -> PREP (500 ms) -> HOLD. Recovery never resumes. */
typedef struct {
    uint32_t rx,prep,start;
    uint16_t id;
    uint8_t active,radio,seen,seq,phase,target,duty,idle;
} Bench;
static Bench bench;
static void benchOff(void){
    bench.phase=MS_RETRY;bench.idle=0;
    inhibit(&guard);clearControl();
}
static void benchLeave(void){
    benchOff();
    LinkBench(0);
    memset(&bench,0,sizeof bench);
    guard.linked=guard.parts=guard.configured=0;
}
static int benchHealth(void){
    if(!guard.imuOK)return MS_IMU;
    if(!guard.powerOK || lowPower)return MS_LOW;
    if(!(fabsf(Pitch)<15 && fabsf(Roll)<15 &&
         fabsf(gx)<15 && fabsf(gy)<15 && fabsf(gz)<15))return MS_TILT;
    return MS_IDLE;
}
static void benchCheck(void){
    if(!bench.active)return;
    if(ticks-bench.rx>=LINK_MS){benchLeave();return;}
    if(ticks-bench.rx>=MOT_GAP || tripped || guard.armed ||
       !Lock || benchHealth()!=MS_IDLE ||
       (bench.phase==MS_ON && ticks-bench.start>=MOT_LIMIT) ||
       ((bench.phase==MS_WAIT || bench.phase==MS_READY) && ticks-bench.prep>=6000))
        benchOff();
}
/* Periodic 4 ms renewal. TIM1 clears all outputs independently of main. */
static void benchUpdate(void){
    if(bench.phase!=MS_ON)return;
    __disable_irq();
    uint32_t now=ticks,rx=now-bench.rx,run=now-bench.start;
    expire(&guard,now);
    if(tripped || guard.armed || !Lock || !guard.imuOK || !guard.powerOK ||
       lowPower || !bench.radio || rx>=MOT_GAP || run>=MOT_LIMIT ||
       bench.target<1 || bench.target>5 ||
       (bench.duty!=5 && bench.duty!=10 && bench.duty!=15)){
        benchOff();
    }else{
        uint32_t left=MOT_GAP-rx;
        if(left>MOT_LIMIT-run)left=MOT_LIMIT-run;
        if(left>IMU_MS-(now-guard.imu))left=IMU_MS-(now-guard.imu);
        if(left>100u-(now-guard.power))left=100u-(now-guard.power);
        uint16_t pulse=36u*bench.duty;
        uint8_t m=bench.target;
        lease=(uint8_t)(left<16u?left:16u);
        TIM2->CCR1=m==1||m==5?pulse:0;
        TIM2->CCR2=m==2||m==5?pulse:0;
        TIM2->CCR3=m==3||m==5?pulse:0;
        TIM2->CCR4=m==4||m==5?pulse:0;
    }
    __enable_irq();
}
static void benchRx(const uint8_t *p){
    if(!bench.active){
        benchOff();
        guard.linked=guard.parts=guard.configured=0;
        bench.active=1;
        bench.radio=LinkBench(1);
    }
    uint32_t now=ticks;
    uint16_t id=get16(p+8);
    uint8_t delta=(uint8_t)(p[1]-bench.seq);
    if(bench.seen && bench.id==id && (!delta || delta>=128)){
        benchOff();return;
    }
    if(bench.id!=id || bench.target!=p[10] || bench.duty!=p[11] ||
       now-bench.rx>=MOT_GAP)benchOff();
    bench.seq=p[1];bench.rx=now;bench.id=id;bench.seen=1;
    bench.target=p[10];bench.duty=p[11];
    uint8_t health=benchHealth();
    if(!p[13] || p[7]>IDLE_MAX || !centered(p[4],p[5],p[6]))health=MS_INPUT;
    if(!bench.radio || health!=MS_IDLE || tripped){
        benchOff();
    }else if(p[12]==MOT_STOP){
        benchOff();bench.idle=1;bench.phase=MS_IDLE;
    }else if(p[12]==MOT_PREP){
        if(bench.idle && bench.phase==MS_IDLE){
            bench.idle=0;bench.prep=now;bench.phase=MS_WAIT;
        }else if(bench.phase==MS_WAIT && now-bench.prep>=500){
            bench.phase=MS_READY;
        }else if(bench.phase!=MS_WAIT && bench.phase!=MS_READY)benchOff();
    }else if(p[12]==MOT_HOLD && bench.phase==MS_READY){
        bench.start=now;bench.phase=MS_ON;
    }else if(p[12]!=MOT_HOLD || bench.phase!=MS_ON)benchOff();

    uint8_t a[MOT_ACK_LEN]={MOT_REPORT,p[1]};
    put16(a+2,id);a[4]=health?health:bench.phase;
    put16(a+5,(uint16_t)(Battery_average*1000));
    a[7]=TIM2->CCR1/36u;a[8]=TIM2->CCR2/36u;
    a[9]=TIM2->CCR3/36u;a[10]=TIM2->CCR4/36u;
    a[11]=bench.target;a[12]=bench.duty;
    put16(a+14,crc16(a,14));
    LinkReply(a);
}
