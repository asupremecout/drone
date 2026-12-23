/* MOT is separate from the regular arm path. K4 is the ordinary '+' key. */
typedef struct {
    uint32_t heard,prepared,started;
    uint16_t id,mv;
    int16_t steps;
    uint8_t target,duty,action,status,pwm[4],radio,linked,released,changed;
} MotUi;
static MotUi mot;
static uint8_t motKeyShown;
static uint32_t motKeyTime;
static int inMot(void){return OLED_Choose_Page==MOT_PAGE;}
static int motFresh(void){return mot.linked && ticks-mot.heard<MOT_GAP;}
static int motInputs(void){
    return Lock && adcOK && ticks-sampleTime<25 && LX<=IDLE_MAX &&
           centered(RX,RY,Yaw_Control);
}
static void motCancel(void){
    if(mot.action!=MOT_STOP)mot.changed=1;
    mot.action=MOT_STOP;mot.released=0;
}
static void motSelect(int delta){
    motCancel();
    mot.target=(mot.target+4+delta)%5+1;
    mot.duty=5;
}
void MotEncoder(int16_t delta){
    if(!delta)return;
    motCancel();
    int32_t v=mot.steps+delta;
    if(v>=4 || v<=-4){motSelect(v>0?1:-1);v=0;}
    mot.steps=(int16_t)v;
}
static void motExit(void){
    motCancel();mot.changed=1;
    LinkBench(0);
    OLED_Choose_Row=4;OLED_Choose_Page=0;
    Key_Num=0;Lock=1;Key_LED=7;
}
int MotKey(uint8_t event,uint8_t raw,uint8_t stable){
    if(!inMot()){
        if(!Lock || OLED_Choose_Page || OLED_Choose_Row!=MOT_PAGE || event!=6)return 0;
        memset(&mot,0,sizeof mot);
        mot.id=(uint16_t)(ticks^(ticks>>16)); if(!mot.id)mot.id=1;
        mot.target=1;mot.duty=5;mot.changed=1;motKeyShown=0;
        mot.radio=LinkBench(1);
        Encoder_number=0;Yaw_Control=100;
        OLED_Choose_Page=MOT_PAGE;Key_LED=7;
        return 1;
    }
    Lock=1;
    if(raw && stable){motKeyShown=raw;motKeyTime=ticks;}
    if(raw==7 || event==5){motExit();return 1;}
    if(raw>=8){motCancel();return 1;} /* unlock or ambiguous scan */
    if(mot.action!=MOT_STOP && (!motInputs() || !motFresh() || mot.status>=MS_IMU ||
       (mot.action==MOT_HOLD && (raw!=4 || ticks-mot.started>=MOT_LIMIT)) ||
       (mot.action==MOT_PREP && ticks-mot.prepared>=6000))){
        motCancel();return 1;
    }
    if(event==1 || event==2)motSelect(event==1?-1:1);
    else if(event==3){
        motCancel();
        mot.duty=mot.duty==15?5:mot.duty+5;
    }else if(event==6){
        if(mot.action!=MOT_STOP)motCancel();
        else if(motFresh() && motInputs() && mot.status==MS_IDLE){
            mot.action=MOT_PREP;mot.prepared=ticks;mot.released=0;
        }
    }else if(mot.action==MOT_PREP){
        if(!raw && stable && mot.status==MS_READY)mot.released=1;
        if(event==4){
            if(mot.released && mot.status==MS_READY){
                mot.action=MOT_HOLD;mot.started=ticks;
            }else motCancel();
        }
    }
    return 1;
}
int MotUrgent(void){return mot.changed;}
static void motSend(uint8_t *p){
    uint8_t a[MOT_ACK_LEN];
    if(!motInputs() || !motFresh() || (mot.action==MOT_HOLD && ticks-mot.started>=MOT_LIMIT))
        motCancel();
    mot.changed=0;
    p[0]=MOT_MAGIC;p[2]=1;p[3]=0;
    put16(p+8,mot.id);p[10]=mot.target;p[11]=mot.duty;p[12]=mot.action;p[13]=motInputs();
    put16(p+30,crc16(p,30));
#if LINK_USART
    if(!LinkSubmit(p)){
#else
    if(Send(p)!=0x20){
#endif
        failures=3;mot.linked=0;
        if(mot.action!=MOT_STOP)motCancel();
        return;
    }
    failures=0;
    /* The receiver preloads feedback for a subsequent acknowledged frame. */
    if(!LinkRead(a) || a[0]!=MOT_REPORT || get16(a+2)!=mot.id ||
       !(uint8_t)(p[1]-a[1]) || (uint8_t)(p[1]-a[1])>3 ||
       get16(a+14)!=crc16(a,14) || a[4]>MS_RETRY ||
       a[11]!=mot.target || a[12]!=mot.duty)return;
    mot.status=a[4];mot.mv=get16(a+5);
    memcpy(mot.pwm,a+7,4);mot.heard=ticks;mot.linked=1;
}
static void motDraw(void){
    int live=motFresh();
    char *msg=!mot.radio?"RADIO UNSUP":failures?LINK_DOWN_TEXT:!live?"NO DATA":
        mot.status==MS_IMU?"IMU FAIL":mot.status==MS_LOW?"LOW BAT":
        mot.status==MS_TILT?"KEEP LEVEL":!motInputs() || mot.status==MS_INPUT?"IDLE STICKS":
        mot.status==MS_RETRY?"RESET":mot.status==MS_ON?"OUTPUT ON":
        mot.action==MOT_HOLD?"REQUEST":
        mot.action==MOT_PREP?(mot.released?"HOLD K4+":"WAIT"):"OK: PREP";
    OLED_Clear();
    OLED_ShowString(0,0,mot.target==5?"ALL 4M ":"MOT PWM",OLED_6X8);
    if(motKeyShown && ticks-motKeyTime<1000)
        OLED_Printf(48,0,OLED_6X8,"K%u%s",(unsigned)motKeyShown,motKeyShown==4?"+":"");
    if(live)OLED_Printf(78,0,OLED_6X8,"%umV",(unsigned)mot.mv);
    else OLED_ShowString(78,0,"----mV",OLED_6X8);
    for(int i=0;i<4;i++){
        int y=8+8*i;
        OLED_Printf(0,y,OLED_6X8,"%cM%d",mot.target==5||mot.target==i+1?'>':' ',i+1);
        OLED_DrawRectangle(24,y,64,7,0);
        if(live){
            unsigned duty=mot.pwm[i];
            if(duty && duty<=15){
                OLED_DrawRectangle(26,y+2,duty*4,3,1);
                OLED_ShowString(90,y,((ticks/100)&1)?"+":"x",OLED_6X8);
            }
            OLED_Printf(98,y,OLED_6X8,"%2u%%",duty);
        }else OLED_ShowString(98,y,"--%",OLED_6X8);
    }
    OLED_Printf(0,40,OLED_6X8,"SET %2u%%  %s",(unsigned)mot.duty,msg);
    OLED_ShowString(0,48,"K3:STEP K4:+ K5:BACK",OLED_6X8);
    OLED_ShowString(0,56,"NO PROPS  LOCK:STOP",OLED_6X8);
}
