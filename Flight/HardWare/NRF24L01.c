#include "RadioLink.h"
#define RECEIVER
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
	MySPI_W_CSN(0);												//选中从机
	MySPI_SwapData(Reg);									//指令
	MySPI_SwapData(Value);								//数据
	MySPI_W_CSN(1);												//停止选中从机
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
	MySPI_W_CSN(0);												//选中从机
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
	MySPI_W_CSN(0);												//选中从机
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

static int dynamicAck;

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
    Write_NRF24L01_Val(FLUSH_TX,NOP);
    Write_NRF24L01_Val(FLUSH_RX,NOP);
    Write_NRF24L01_Val(W_REGISTER+STATUS,0x70);
    if(enable) enableDynamicAck();
    MySPI_W_CE(1);
    return enable ? dynamicAck : 0;
}
void RadioReply(uint8_t *p){
    if(!dynamicAck) return;
    Write_NRF24L01_Val(FLUSH_TX,NOP);
    Write_NRF24L01_Buf(W_ACK_PAYLOAD,p,MOT_ACK_LEN);
    linkStats.txFrames++;
    linkStats.lastTx=ticks;
}
void LinkConfirm(const uint8_t *p,const uint8_t *tel){
    if(!dynamicAck) return;
    uint8_t a[TEL_ACK_LEN];
    a[0]=TEL_MAGIC;
    a[1]=p[1];
    memcpy(a+2,tel,TEL_PAYLOAD_LEN);
    put16(a+2+TEL_PAYLOAD_LEN,crc16(a,2+TEL_PAYLOAD_LEN));
    Write_NRF24L01_Val(FLUSH_TX,NOP);
    Write_NRF24L01_Buf(W_ACK_PAYLOAD,a,TEL_ACK_LEN);
    linkStats.txFrames++;
    linkStats.lastTx=ticks;
}
int RadioRead(uint8_t *p){ (void)p; return 0; }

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
    Write_NRF24L01_Val(W_REGISTER+CONFIG,0x0F);
    Delay_ms(2);
    MySPI_W_CE(1);
}
uint8_t Receive_NRF24L01_Data(uint8_t *buf){
    if(NRF24L01_R_IRQ()) return 0;
    uint8_t status=Read_NRF24L01_Val(STATUS);
    Write_NRF24L01_Val(W_REGISTER+STATUS,0x70);
    if(!(status&RX_OK) || (status&0x8E)) return 0;
    /* Drain up to the hardware FIFO depth. Preserve any pending stop. */
    uint8_t tmp[FRAME_BYTES],got=0;
    for(int i=0;i<3;i++){
        if(Read_NRF24L01_Val(FIFO_STATUS)&1) break;
        if(dynamicAck && Read_NRF24L01_Val(R_RX_PL_WID)!=FRAME_BYTES){
            Write_NRF24L01_Val(FLUSH_RX,NOP);
            linkStats.badCRC++;
            return 0;
        }
        Receive_NRF24L01_Buf(R_RX_PAYLOAD,tmp,FRAME_BYTES);
        if(!validFrame(tmp) && !motFrame(tmp)){linkStats.badCRC++;continue;}
        memcpy(buf,tmp,FRAME_BYTES);got=1;
        if(tmp[2]){Write_NRF24L01_Val(FLUSH_RX,NOP);break;}
    }
    if(got){
        paired=1;
        linkStats.validFrames++;
        linkStats.rxBytes+=FRAME_BYTES;
        linkStats.lastRx=ticks;
        linkStats.matched++;
    }
    return got;
}
uint8_t Send(uint8_t *buf){ (void)buf; return 0; }
