#ifndef __CAN_H
#define __CAN_H

#include "stm32f4xx.h"

// Must match KYDAS parameter 0002/0032 before motion testing.
#define MAX_RPM                       3000.0f

// Balance_task runs at 100 Hz: 30 ticks = 300 ms.
#define CAN_FEEDBACK_TIMEOUT_TICKS    30U
#define CAN_TX_FAILURE_LIMIT          10U

extern volatile int16_t Speed_L;
extern volatile int16_t Speed_R;
extern volatile int16_t Current_L;
extern volatile int16_t Current_R;
extern volatile uint16_t CAN_FeedbackAgeTicks;
extern volatile uint16_t CAN_TxFailStreak;

void CAN_Init_Config(void);
void CAN_Enable(void);
void CAN_Send_Speed(float speedA, float speedB);
void CAN_Query_Data(uint8_t mode);

void CAN_Watchdog_Reset(void);
void CAN_Watchdog_Tick(void);
uint8_t CAN_Feedback_Timeout(void);
uint8_t CAN_Tx_Fault(void);

void CAN1_RX0_IRQHandler(void);
#endif
