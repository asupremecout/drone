#ifndef SAFETY_RADIO_LINK_H
#define SAFETY_RADIO_LINK_H
#include "Protocol.h"
#ifndef LINK_USART
#define LINK_USART 0
#endif
#ifndef LINK_BAUD
#define LINK_BAUD 9600u
#endif
#define LINK_REMOTE 1
#if LINK_USART
#define LINK_DOWN_TEXT "NO LINK"
void LinkInit(void);
int LinkBench(int enable);
uint32_t LinkBaud(void);
#if LINK_REMOTE
void LinkPoll(void);
int LinkDue(int urgent);
int LinkOnline(void);
int LinkSubmit(const uint8_t *p);
int LinkRead(uint8_t *report);
uint16_t LinkFlightMv(void);
uint8_t LinkFlightState(void);
int LinkFlightFresh(void);
int16_t LinkFlightPitch(void);
int16_t LinkFlightRoll(void);
int16_t LinkFlightYaw(void);
uint16_t LinkFlightDistMm(void);
uint8_t LinkFlightAvgPwm(void);
#else
int LinkReceive(uint8_t *p);
void LinkReply(const uint8_t *p);
void LinkConfirm(const uint8_t *p,const uint8_t *tel);
#endif
#else
#include "NRF24L01.h"
#define LINK_DOWN_TEXT "NO ACK"
#define LinkInit NRF24L01_Init
#define LinkBench RadioBench
#define LinkReply RadioReply
#define LinkReceive Receive_NRF24L01_Data
#define LinkRead RadioRead
#if LINK_REMOTE
uint16_t LinkFlightMv(void);
uint8_t LinkFlightState(void);
int LinkFlightFresh(void);
int16_t LinkFlightPitch(void);
int16_t LinkFlightRoll(void);
int16_t LinkFlightYaw(void);
uint16_t LinkFlightDistMm(void);
uint8_t LinkFlightAvgPwm(void);
void LinkLost(int wasArmed);
#else
void LinkConfirm(const uint8_t *p,const uint8_t *tel);
#endif
#endif
#endif
