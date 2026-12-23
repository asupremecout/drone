"""Host tests using firmware source with peripheral stubs, never opens a device."""
import subprocess,tempfile,re
from pathlib import Path
root=Path(__file__).resolve().parent
def src(path):
    s=(root/path).read_bytes().decode('ascii','replace')
    return re.sub(r'^#include "[^"]+\.h".*$', '',s,flags=re.M)
common='''
#include <math.h>
#include <assert.h>
#include <stdio.h>
#include "Protocol.h"
volatile uint32_t ticks;
'''
remote=common+src('Remote/System/Variable.c')+'''
uint8_t frame[32],key,ack=0x20;
int Send(uint8_t*p){memcpy(frame,p,32);return ack;}
int Encoder_Get(void){return 0;}
int Key_GetState(void){return key;}
'''+src('Remote/HardWare/Data_Proc.c').split('void Data_Display')[0]+'uint8_t Key_GetNum'+src('Remote/HardWare/Key.c').split('uint8_t Key_GetNum')[1].split('uint8_t Key_GetState')[0]+'#include "Buttons.inc"\n'+src('Remote/HardWare/Key.c').split('#include "Buttons.inc"')[1]+'''
void hold(int k,int n){
    key=k;
    while(n--){++ticks;SampleValid(1);Data_Proc();KeyNum();}
}
int main(void){
    Rocker_Value[2]=Rocker_Value[3]=2048;
    Rocker_Value[0]=2048;
    hold(0,40);hold(8,1100);Data_Send();
    assert(Lock && frame[3]==0 && frame[7]==50);
    Rocker_Value[0]=0;hold(8,1100);assert(Lock);
    hold(0,40);hold(8,100);assert(Lock);hold(0,40);
    FILE *f=fopen("frames","wb");assert(f);
    for(int i=0;i<70;i++){Data_Send();assert(validFrame(frame));fwrite(frame,1,32,f);}
    hold(8,1100);assert(!Lock);Data_Send();fwrite(frame,1,32,f);
    Rocker_Value[0]=2048;hold(0,40);Data_Send();assert(frame[3]==50);fwrite(frame,1,32,f);
    fclose(f);
    hold(7,1);assert(Lock);Data_Send();assert(!frame[3]);
    OLED_Choose_Row=4;hold(0,40);hold(6,40);assert(OLED_Choose_Data[4]==1);
    hold(0,40);hold(5,40);assert(OLED_Choose_Data[4]==0);
    Lock=0;ack=0;Data_Send();Data_Send();Data_Send();assert(Lock);
    Lock=0;SampleValid(0);assert(Lock);
    puts("PASS remote: high stick, release, hold, stop, menu, ACK, ADC");
}
'''
flight=common+src('Flight/System/Variable.c')+'''
struct Timer {int CCR1,CCR2,CCR3,CCR4;} hw;
#define TIM2 (&hw)
#define __disable_irq()
#define __enable_irq()
void Set_Setcompare1(int x){hw.CCR1=x;}
void Set_Setcompare2(int x){hw.CCR2=x;}
void Set_Setcompare3(int x){hw.CCR3=x;}
void Set_Setcompare4(int x){hw.CCR4=x;}
uint8_t frames[72][32],pkt[32];
float volts=3.9f,angle=0;
int fail;
float GetBattery(void){return volts;}
int MPU6050_DMP_Get_Data(float*p,float*r,float*y,float*a,float*b,float*c){
    *p=angle;*r=*y=*a=*b=*c=0;return fail;
}
int Receive_NRF24L01_Data(uint8_t*p){memcpy(p,pkt,32);return 1;}
'''+'void Motor_Control'+src('Flight/HardWare/Motor.c').split('void Motor_Control')[1]+src('Flight/HardWare/Data_Proc.c')+'''
void advance(unsigned n){
    while(n--){ticks++;Safety_Tick();if(ticks%5==0)Attitude_Data_Proc();
        if(ticks%10==0)Power_Sample();
        if(ticks%4==0)Data_Proc();}
}
void rx(int i){memcpy(pkt,frames[i],32);Data_Receive();Data_Proc();}
void start(void){
    guard=(Guard){0};lowPower=goodPower=lease=tripped=fail=0;
    volts=3.9f;angle=0;ticks=0;advance(550);
    for(int i=0;i<70;i++){rx(i);advance(10);}
    assert(Flight_State()==5 && Lock && !hw.CCR1);
    assert(fabsf(pitch_gyro_balance_Kp-4)<.001);
}
void run(void){start();rx(70);assert(!Lock && hw.CCR1==0);rx(71);assert(hw.CCR1>0);}
void stopped(void){assert(!hw.CCR1 && !hw.CCR2 && !hw.CCR3 && !hw.CCR4);}
int main(void){
    FILE*f=fopen("frames","rb");assert(f && fread(frames,32,72,f)==72);fclose(f);
    advance(550);rx(0);assert(!guard.configured && pitch_gyro_balance_Kp==5.2f);
    rx(71);assert(Lock);stopped();
    start();rx(71);assert(Lock);stopped();
    run();memcpy(pkt,frames[70],32);pkt[1]=guard.seq+1;put16(pkt+30,crc16(pkt,30));Data_Receive();
    advance(50);assert(!Lock && guard.armed);stopped();
    run();advance(149);rx(71);assert(hw.CCR1);advance(1);stopped();
    rx(71);assert(Lock);stopped();
    run();fail=1;advance(35);stopped();fail=0;advance(5);rx(71);stopped();
    run();angle=NAN;advance(5);stopped();
    run();for(int i=0;i<16;i++){ticks++;Safety_Tick();} stopped();Data_Proc();assert(Lock);
    run();volts=3.4f;for(int i=0;i<21;i++){
        advance(10);pkt[1]++;put16(pkt+30,crc16(pkt,30));Data_Receive();
    }assert(!guard.powerOK && Lock);stopped();
    run();rx(0);stopped();
    start();memcpy(pkt,frames[70],32);pkt[4]=101;put16(pkt+30,crc16(pkt,30));Data_Receive();assert(Lock);
    start();angle=25;advance(5);rx(70);assert(Lock);stopped();
    start();memcpy(pkt,frames[70],32);pkt[28]^=1;put16(pkt+30,crc16(pkt,30));Data_Receive();assert(Lock);
    run();volts=0;advance(10);assert(Lock);stopped();
    start();uint8_t bad[40];memcpy(bad,guard.config,40);
    put16(bad+4,0);assert(!validConfig(bad));
    for(int j=0;j<2;j++){
        memcpy(pkt,frames[0],32);pkt[1]=guard.seq+1;memcpy(pkt+8,bad+20*(pkt[1]&1),20);
        put16(pkt+28,crc16(bad,40));put16(pkt+30,crc16(pkt,30));Data_Receive();
    }
    assert(!guard.configured && fabsf(pitch_gyro_balance_Kp-4)<.001);
    for(unsigned i=0;i<256;i++){memcpy(pkt,frames[70],32);pkt[i/8]^=1<<(i%8);assert(!validFrame(pkt));}
    Guard g={0};g.rx=0xfffffff0u;g.seq=255;g.linked=1;
    uint8_t p[32];memcpy(p,frames[0],32);p[1]=0;put16(p+30,crc16(p,30));
    assert(acceptFrame(&g,p,5,1) && g.rx==5);
    puts("PASS flight: config, arm, stale/invalid packets, timeout, reconnect, IMU, CPU stall, voltage, lock, wrap");
}
'''
with tempfile.TemporaryDirectory() as tmp:
    for name,code in [('Remote',remote),('Flight',flight)]:
        Path(tmp,'test.c').write_text(code,encoding='ascii',errors='replace')
        subprocess.run(['gcc','-std=c99','-O2','-I',root/name/'HardWare','test.c','-o','test.exe','-lm'],cwd=tmp,check=True)
        subprocess.run([str(Path(tmp,'test.exe'))],cwd=tmp,check=True)
