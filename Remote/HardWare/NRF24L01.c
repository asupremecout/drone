#include "RadioLink.h"
#include "stm32f10x.h"                  // Device header
#include "NRF24L01_Reg.H"
#include "MySPI.h"
#include "Delay.h"

uint8_t T_ADDR[5]=PAIR_ADDR;
uint8_t R_ADDR[5]=PAIR_ADDR;

void NRF24L01_GPIO_Init()
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);//开启GPIOA的时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB,ENABLE);//开启GPIOB的时钟
	//输出的配置
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_Out_PP;//推挽输出
	GPIO_InitStructure.GPIO_Pin=MOSI_Pin;
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(MOSI_Port,&GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Pin=CE_Pin;
	GPIO_Init(CE_Port,&GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Pin=SCK_Pin;
	GPIO_Init(SCK_Port,&GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Pin=CSN_Pin;
	GPIO_Init(CSN_Port,&GPIO_InitStructure);
	
	//输入的配置
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_IPU;//上拉输入
	GPIO_InitStructure.GPIO_Pin=IRQ_Pin;
	GPIO_Init(IRQ_Port,&GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Pin=MISO_Pin;
	GPIO_Init(MISO_Port,&GPIO_InitStructure);
}

//NRF24L01中断读取位
uint8_t NRF24L01_R_IRQ(void)
{
	return GPIO_ReadInputDataBit(IRQ_Port,IRQ_Pin);
}

//写入NRF24L01寄存器一个数据的操作
void Write_NRF24L01_Val(uint8_t Reg,uint8_t Value)
{
	MySPI_W_CSN(0);													//选中从机
	MySPI_SwapData(Reg);									//指令
	MySPI_SwapData(Value);									//数据
	MySPI_W_CSN(1);													//停止选中从机
}

//读NRF24L01寄存器的操作
uint8_t Read_NRF24L01_Val(uint8_t Reg)
{
	uint8_t value;
	MySPI_W_CSN(0);												//选中从机
	MySPI_SwapData(Reg);									//指令
	value=MySPI_SwapData(NOP);						//数据
	MySPI_W_CSN(1);												//停止选中从机
	return value;
}

//写入NRF24L01寄存器一个数组的操作
void Write_NRF24L01_Buf(uint8_t Reg,uint8_t *Buf,uint8_t Len)
{
	uint8_t i;
	MySPI_W_CSN(0);													//选中从机
	MySPI_SwapData(Reg);									//指令
	for(i=0;i<Len;i++)
	{
		MySPI_SwapData(Buf[i]);
	}
	MySPI_W_CSN(1);												//停止选中从机
}

//接收NRF24L01寄存器一个数组的操作
void Receive_NRF24L01_Buf(uint8_t Reg,uint8_t *Buf,uint8_t Len)
{
	uint8_t i;
	MySPI_W_CSN(0);													//选中从机
	MySPI_SwapData(Reg);									//指令
	for(i=0;i<Len;i++)
	{
		Buf[i]=MySPI_SwapData(NOP);
	}
	MySPI_W_CSN(1);												//停止选中从机
}

//NRF24L01初始化

/* Always attempt dynamic ACK payload on pipe 0 so normal frames carry 100 Hz
   telemetry (18 B) and MOT bench frames carry 16 B reports. */
volatile struct {
    uint32_t baud,rxBytes,txFrames,validFrames,badCRC,errors,overflows,
             lastRx,lastTx,roundTrip,matched,stale;
} linkStats;
volatile uint8_t paired;
volatile struct {
    uint32_t seq,tick;
    int16_t  pitch_cdeg,roll_cdeg,yaw_cdeg;
    uint16_t batt_mv;
    uint8_t  state,flags,pwm[4],remReason,retryTotal;
} flightTelem;
volatile struct {
    uint16_t dist_mm;
    int16_t  vx_cmps,vy_cmps,pcorr_cdeg,rcorr_cdeg;
    int8_t   alt_pwm_half;
    uint8_t  ft_flags;
} flightNavTelem;

static int dynamicAck;
static uint8_t report[MOT_ACK_LEN], reportPending;

static int enableDynamicAck(void){
    Write_NRF24L01_Val(W_REGISTER+FEATURE,6);
    if(Read_NRF24L01_Val(FEATURE)!=6){
        Write_NRF24L01_Val(ACTIVATE,0x73);
        Write_NRF24L01_Val(W_REGISTER+FEATURE,6);
    }
    Write_NRF24L01_Val(W_REGISTER+DYNPD,1);
    dynamicAck=Read_NRF24L01_Val(FEATURE)==6 && Read_NRF24L01_Val(DYNPD)==1;
    if(!dynamicAck){
        Write_NRF24L01_Val(W_REGISTER+DYNPD,0);
        Write_NRF24L01_Val(W_REGISTER+FEATURE,0);
    }
    return dynamicAck;
}

int RadioBench(int enable){
    MySPI_W_CE(0);
    reportPending=0;
    Write_NRF24L01_Val(FLUSH_TX,NOP);
    Write_NRF24L01_Val(FLUSH_RX,NOP);
    Write_NRF24L01_Val(W_REGISTER+STATUS,0x70);
    if(enable) enableDynamicAck();
    return enable ? dynamicAck : 0;
}
void RadioReply(uint8_t *p){ (void)p; }
int RadioRead(uint8_t *p){
    if(!reportPending)return 0;
    memcpy(p,report,MOT_ACK_LEN);reportPending=0;return 1;
}
uint16_t LinkFlightMv(void){return flightTelem.batt_mv;}
uint8_t LinkFlightState(void){return flightTelem.state;}
int LinkFlightFresh(void){return flightTelem.seq!=0 && ticks-flightTelem.tick<1000u;}
int16_t LinkFlightPitch(void){return flightTelem.pitch_cdeg;}
int16_t LinkFlightRoll(void){return flightTelem.roll_cdeg;}
int16_t LinkFlightYaw(void){return flightTelem.yaw_cdeg;}
uint16_t LinkFlightDistMm(void){return flightNavTelem.dist_mm;}
uint8_t LinkFlightAvgPwm(void){
    return (uint8_t)(((uint16_t)flightTelem.pwm[0]+flightTelem.pwm[1]+
                      flightTelem.pwm[2]+flightTelem.pwm[3]+2u)/4u);
}
void LinkLost(int wasArmed){
    paired=0;
    if(wasArmed) flightTelem.remReason=DR_REM_DROP;
}

void NRF24L01_Init(void){
    NRF24L01_GPIO_Init();
    MySPI_W_CE(0); MySPI_W_CSN(1); MySPI_W_SCLK(0);
    Delay_ms(100);
    Write_NRF24L01_Buf(W_REGISTER+TX_ADDR,T_ADDR,5);
    Write_NRF24L01_Buf(W_REGISTER+RX_ADDR_P0,R_ADDR,5);
    Write_NRF24L01_Val(W_REGISTER+EN_AA,1);
    Write_NRF24L01_Val(W_REGISTER+EN_RXADDR,1);
    Write_NRF24L01_Val(W_REGISTER+RF_CH,80);
    Write_NRF24L01_Val(W_REGISTER+RF_SETUP,0x0F);
    Write_NRF24L01_Val(W_REGISTER+RX_PW_P0,FRAME_BYTES);
    Write_NRF24L01_Val(W_REGISTER+SETUP_RETR,0x2F);
    enableDynamicAck();
    Write_NRF24L01_Val(FLUSH_RX,NOP);
    Write_NRF24L01_Val(FLUSH_TX,NOP);
    Write_NRF24L01_Val(W_REGISTER+STATUS,0x70);
    linkStats.baud=2000000u;
    paired=0;
    Write_NRF24L01_Val(W_REGISTER+CONFIG,0x0E);
    Delay_ms(2);
}
uint8_t Receive_NRF24L01_Data(uint8_t *buf){
    (void)buf;
    return 0;
}
uint8_t Send(uint8_t *buf){
    linkStats.txFrames++;
    linkStats.lastTx=ticks;
    MySPI_W_CE(0);
    Write_NRF24L01_Val(W_REGISTER+STATUS,0x70);
    Write_NRF24L01_Buf(W_TX_PAYLOAD,buf,FRAME_BYTES);
    MySPI_W_CE(1);Delay_us(20);MySPI_W_CE(0);
    uint32_t start=ticks;
    for(unsigned i=0;i<1600 && NRF24L01_R_IRQ() && ticks-start<14;i++) Delay_us(10);
    uint8_t status=Read_NRF24L01_Val(STATUS);
    uint8_t arc=Read_NRF24L01_Val(OBSERVE_TX)&0x0Fu;
    Write_NRF24L01_Val(W_REGISTER+STATUS,0x70);
    if(arc) flightTelem.retryTotal=(uint8_t)(flightTelem.retryTotal+arc);
    reportPending=0;
    if(dynamicAck && ((status&RX_OK) || !(Read_NRF24L01_Val(FIFO_STATUS)&1))){
        for(int i=0;i<3;i++){
            if(Read_NRF24L01_Val(FIFO_STATUS)&1) break;
            uint8_t wid=Read_NRF24L01_Val(R_RX_PL_WID);
            if(wid==MOT_ACK_LEN){
                Receive_NRF24L01_Buf(R_RX_PAYLOAD,report,MOT_ACK_LEN);
                reportPending=1;
                if(report[0]==MOT_REPORT && get16(report+14)==crc16(report,14)){
                    flightTelem.batt_mv=get16(report+5);
                    memcpy((void*)flightTelem.pwm,report+7,4);
                    flightTelem.state=(report[4]==MS_ON?8u:7u);
                    flightTelem.tick=ticks;
                    flightTelem.seq++;
                    linkStats.validFrames++;
                    linkStats.rxBytes+=MOT_ACK_LEN;
                    linkStats.lastRx=ticks;
                    linkStats.matched++;
                }
            }else if(wid==TEL_ACK_LEN || wid==18u){
                uint8_t a[TEL_ACK_LEN];
                Receive_NRF24L01_Buf(R_RX_PAYLOAD,a,wid);
                uint8_t clen=(uint8_t)(wid-2u);
                if(a[0]==TEL_MAGIC && get16(a+clen)==crc16(a,clen)){
                    flightTelem.state=a[2];
                    flightTelem.flags=a[3];
                    if(a[3]&1u) flightTelem.remReason=DR_NONE;
                    flightTelem.pitch_cdeg=(int16_t)get16(a+4);
                    flightTelem.roll_cdeg=(int16_t)get16(a+6);
                    flightTelem.yaw_cdeg=(int16_t)get16(a+8);
                    flightTelem.batt_mv=get16(a+10);
                    memcpy((void*)flightTelem.pwm,a+12,4);
                    if(wid==TEL_ACK_LEN){
                        flightNavTelem.dist_mm=get16(a+16);
                        flightNavTelem.vx_cmps=(int16_t)get16(a+18);
                        flightNavTelem.vy_cmps=(int16_t)get16(a+20);
                        flightNavTelem.pcorr_cdeg=(int16_t)get16(a+22);
                        flightNavTelem.rcorr_cdeg=(int16_t)get16(a+24);
                        flightNavTelem.alt_pwm_half=(int8_t)a[26];
                        flightNavTelem.ft_flags=a[27];
                    }
                    flightTelem.tick=ticks;
                    flightTelem.seq++;
                    linkStats.validFrames++;
                    linkStats.rxBytes+=wid;
                    linkStats.lastRx=ticks;
                    linkStats.matched++;
                }else{
                    linkStats.badCRC++;
                }
            }else{
                Write_NRF24L01_Val(FLUSH_RX,NOP);
                linkStats.badCRC++;
                break;
            }
        }
    }
    if((status&0xB0)==TX_OK){
        paired=1;
        linkStats.roundTrip=ticks-start;
        return TX_OK;
    }
    Write_NRF24L01_Val(FLUSH_TX,NOP);
    linkStats.errors++;
    return 0;
}
