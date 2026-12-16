#include "can.h"
#include "robot_init.h"
#include "stm32f4xx_can.h"



volatile int16_t Speed_L = 0;
volatile int16_t Speed_R = 0;
volatile int16_t Current_L = 0;
volatile int16_t Current_R = 0;
volatile uint16_t CAN_FeedbackAgeTicks = 0;
volatile uint16_t CAN_TxFailStreak = 0;

static void CAN_Transmit_Checked(CanTxMsg *message)
{
    uint8_t mailbox = CAN_Transmit(CAN1, message);

    if(mailbox == CAN_TxStatus_NoMailBox)
    {
        if(CAN_TxFailStreak < 0xFFFFU) CAN_TxFailStreak++;
    }
    else if(CAN_TxFailStreak > 0U)
    {
        CAN_TxFailStreak--;
    }
}

void CAN_Watchdog_Reset(void)
{
    CAN_FeedbackAgeTicks = 0;
    CAN_TxFailStreak = 0;
}

void CAN_Watchdog_Tick(void)
{
    if(CAN_FeedbackAgeTicks < 0xFFFFU) CAN_FeedbackAgeTicks++;
}

uint8_t CAN_Feedback_Timeout(void)
{
    return CAN_FeedbackAgeTicks > CAN_FEEDBACK_TIMEOUT_TICKS;
}

uint8_t CAN_Tx_Fault(void)
{
    return CAN_TxFailStreak >= CAN_TX_FAILURE_LIMIT;
}


// ===================== CAN 初始化 =====================
// void CAN_Init_Config(void)
// {
//     GPIO_InitTypeDef GPIO_InitStructure;
//     CAN_InitTypeDef        CAN_InitStructure;
//     CAN_FilterInitTypeDef  CAN_FilterInitStructure;
//     NVIC_InitTypeDef NVIC_InitStructure;

//     RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
//     RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1, ENABLE);

//     // 配置PA11(CAN_RX)、PA12(CAN_TX)
//     GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11 | GPIO_Pin_12;
//     GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
//     GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
//     GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
//     GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
//     GPIO_Init(GPIOA, &GPIO_InitStructure);

//     GPIO_PinAFConfig(GPIOA, GPIO_PinSource11, GPIO_AF_CAN1); // RX
//     GPIO_PinAFConfig(GPIOA, GPIO_PinSource12, GPIO_AF_CAN1); // TX

//     CAN_DeInit(CAN1);
//     CAN_StructInit(&CAN_InitStructure);
//     CAN_InitStructure.CAN_TTCM = DISABLE;
//     CAN_InitStructure.CAN_ABOM = ENABLE;
//     CAN_InitStructure.CAN_AWUM = DISABLE;
//     CAN_InitStructure.CAN_NART = DISABLE;
//     CAN_InitStructure.CAN_RFLM = DISABLE;
//     CAN_InitStructure.CAN_TXFP = ENABLE;
//     CAN_InitStructure.CAN_Mode = CAN_Mode_Normal;

//     // ----------- 波特率 500K，APB1=42MHz -----------
//     // 42M/(7*(1+8+3)) = 500K
//     CAN_InitStructure.CAN_SJW = CAN_SJW_1tq;
//     CAN_InitStructure.CAN_BS1 = CAN_BS1_8tq;
//     CAN_InitStructure.CAN_BS2 = CAN_BS2_3tq;
//     CAN_InitStructure.CAN_Prescaler = 7;
//     CAN_Init(CAN1, &CAN_InitStructure);

//     // 过滤器，接收所有ID
//     CAN_FilterInitStructure.CAN_FilterNumber = 0;
//     CAN_FilterInitStructure.CAN_FilterMode = CAN_FilterMode_IdMask;
//     CAN_FilterInitStructure.CAN_FilterScale = CAN_FilterScale_32bit;
//     CAN_FilterInitStructure.CAN_FilterIdHigh = 0x0000;
//     CAN_FilterInitStructure.CAN_FilterIdLow = 0x0000;
//     CAN_FilterInitStructure.CAN_FilterMaskIdHigh = 0x0000;
//     CAN_FilterInitStructure.CAN_FilterMaskIdLow = 0x0000;
//     CAN_FilterInitStructure.CAN_FilterFIFOAssignment = CAN_FIFO0;
//     CAN_FilterInitStructure.CAN_FilterActivation = ENABLE;
//     CAN_FilterInit(&CAN_FilterInitStructure);

//     // CAN FIFO0接收中断
//     CAN_ITConfig(CAN1, CAN_IT_FMP0, ENABLE);
//     NVIC_InitStructure.NVIC_IRQChannel = CAN1_RX0_IRQn;
//     NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
//     NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
//     NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
//     NVIC_Init(&NVIC_InitStructure);

//     // 发送CANopen NMT 启动帧 (ID 0, 0x01 0x00)
//     CanTxMsg nmtMsg;
//     nmtMsg.StdId = 0x000;
//     nmtMsg.IDE = CAN_ID_STD;
//     nmtMsg.RTR = CAN_RTR_Data;
//     nmtMsg.DLC = 2;
//     nmtMsg.Data[0] = 0x01; // Start Remote Node
//     nmtMsg.Data[1] = 0x00; // 驱动器ID=1
//     CAN_Transmit(CAN1, &nmtMsg);

// }


void CAN_Init_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    CAN_InitTypeDef        CAN_InitStructure;
    CAN_FilterInitTypeDef  CAN_FilterInitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1, ENABLE);

    // 配置PA11(CAN_RX)、PA12(CAN_TX)
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11 | GPIO_Pin_12;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource11, GPIO_AF_CAN1); // RX
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource12, GPIO_AF_CAN1); // TX

    CAN_DeInit(CAN1);
    CAN_StructInit(&CAN_InitStructure);
    CAN_InitStructure.CAN_TTCM = DISABLE;
    CAN_InitStructure.CAN_ABOM = ENABLE;
    CAN_InitStructure.CAN_AWUM = DISABLE;
    CAN_InitStructure.CAN_NART = DISABLE;
    CAN_InitStructure.CAN_RFLM = DISABLE;
    CAN_InitStructure.CAN_TXFP = ENABLE;
    CAN_InitStructure.CAN_Mode = CAN_Mode_Normal;

    // ----------- 波特率 500K，APB1=42MHz -----------
    CAN_InitStructure.CAN_SJW = CAN_SJW_1tq;
    CAN_InitStructure.CAN_BS1 = CAN_BS1_8tq;
    CAN_InitStructure.CAN_BS2 = CAN_BS2_3tq;
    CAN_InitStructure.CAN_Prescaler = 7;
    CAN_Init(CAN1, &CAN_InitStructure);
    CAN_Watchdog_Reset();

    // 过滤器，接收所有ID (使用屏蔽位模式)
    CAN_FilterInitStructure.CAN_FilterNumber = 0;
    CAN_FilterInitStructure.CAN_FilterMode = CAN_FilterMode_IdMask;
    CAN_FilterInitStructure.CAN_FilterScale = CAN_FilterScale_32bit;
    CAN_FilterInitStructure.CAN_FilterIdHigh = 0x0000;
    CAN_FilterInitStructure.CAN_FilterIdLow = 0x0000;
    CAN_FilterInitStructure.CAN_FilterMaskIdHigh = 0x0000;
    CAN_FilterInitStructure.CAN_FilterMaskIdLow = 0x0000;
    CAN_FilterInitStructure.CAN_FilterFIFOAssignment = CAN_FIFO0;
    CAN_FilterInitStructure.CAN_FilterActivation = ENABLE;
    CAN_FilterInit(&CAN_FilterInitStructure);

    // CAN FIFO0接收中断
    CAN_ITConfig(CAN1, CAN_IT_FMP0, ENABLE);
    NVIC_InitStructure.NVIC_IRQChannel = CAN1_RX0_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    // 注意：通用CAN模式下，不需要发送NMT Start帧
}

// ===================== CAN 使能AB两路电机 =====================
// void CAN_Enable(void)
// {
//     CanTxMsg TxMsgA, TxMsgB;

//     // ======= 先装填 A 路 =======
//     TxMsgA.StdId = 0x201;
//     TxMsgA.IDE = CAN_ID_STD;
//     TxMsgA.RTR = CAN_RTR_Data;
//     TxMsgA.DLC = 8;
//     TxMsgA.Data[0] = 0x01;
//     TxMsgA.Data[1] = 0x20;
//     TxMsgA.Data[2] = 0x0D;
//     TxMsgA.Data[3] = 0x03;
//     TxMsgA.Data[4] = 0x00;
//     TxMsgA.Data[5] = 0x00;
//     TxMsgA.Data[6] = 0x00;
//     TxMsgA.Data[7] = 0x00;

//     // ======= 先装填 B 路 =======
//     TxMsgB.StdId = 0x301;
//     TxMsgB.IDE = CAN_ID_STD;
//     TxMsgB.RTR = CAN_RTR_Data;
//     TxMsgB.DLC = 8;
//     TxMsgB.Data[0] = 0x02;
//     TxMsgB.Data[1] = 0x20;
//     TxMsgB.Data[2] = 0x0D;
//     TxMsgB.Data[3] = 0x03;
//     TxMsgB.Data[4] = 0x00;
//     TxMsgB.Data[5] = 0x00;
//     TxMsgB.Data[6] = 0x00;
//     TxMsgB.Data[7] = 0x00;

//     // ======= 后发送（连续发） =======
//     CAN_Transmit(CAN1, &TxMsgA);
//     delay_ms(10);  
//     CAN_Transmit(CAN1, &TxMsgB);
// }
// ===================== CAN 使能AB两路电机 (通用CAN协议) =====================
void CAN_Enable(void)
{
    CanTxMsg TxMsg;

    CAN_Watchdog_Reset();

    // ----------------- 配置为扩展帧 ID: 0x06000001 -----------------
    // 0x06000000 + 驱动器ID(1)
    TxMsg.ExtId = 0x06000001; 
    TxMsg.IDE = CAN_Id_Extended; // 必须使用扩展帧
    TxMsg.RTR = CAN_RTR_Data;
    TxMsg.DLC = 8;

    // ----------------- 发送 A路 使能指令 -----------------
    // 指令格式: 23 0D 20 01 00 00 00 00 (参考手册第30页)
    TxMsg.Data[0] = 0x23; // 写入命令
    TxMsg.Data[1] = 0x0D; // 索引低位 0x0D
    TxMsg.Data[2] = 0x20; // 索引高位 0x20 -> 0x200D (使能寄存器)
    TxMsg.Data[3] = 0x01; // 子索引 01 (电机A)
    TxMsg.Data[4] = 0x00;
    TxMsg.Data[5] = 0x00;
    TxMsg.Data[6] = 0x00;
    TxMsg.Data[7] = 0x00;
    
    CAN_Transmit_Checked(&TxMsg);
    
    delay_ms(5); // 稍微延时，防止指令冲突

    // ----------------- 发送 B路 使能指令 -----------------
    // 指令格式: 23 0D 20 02 00 00 00 00
    TxMsg.Data[3] = 0x02; // 子索引 02 (电机B)
    
    CAN_Transmit_Checked(&TxMsg);
}


// ===================== CAN 下发AB两路电机速度 =====================
// speedA, speedB: 单位为线速度(m/s)
// void CAN_Send_Speed(double speedA, double speedB)
// {
//     CanTxMsg TxMsgA, TxMsgB;

//     // ============= 计算A路参数 =============
//     double rpmA = speedA / robot.HardwareParam.Wheel_Circ * 60.0 * robot.HardwareParam.GearRatio;
//     int32_t percentA = (int32_t)(rpmA / MAX_RPM * 10000.0);
//     if (percentA > 10000) percentA = 10000;
//     if (percentA < -10000) percentA = -10000;

//     TxMsgA.StdId = 0x201;
//     TxMsgA.IDE = CAN_ID_STD;
//     TxMsgA.RTR = CAN_RTR_Data;
//     TxMsgA.DLC = 8;
//     TxMsgA.Data[0] = 0x00;
//     TxMsgA.Data[1] = 0x00;
//     TxMsgA.Data[2] = 0x00;
//     TxMsgA.Data[3] = 0x00;
//     TxMsgA.Data[4] = (percentA >> 0) & 0xFF;
//     TxMsgA.Data[5] = (percentA >> 8) & 0xFF;
//     TxMsgA.Data[6] = (percentA >> 16) & 0xFF;
//     TxMsgA.Data[7] = (percentA >> 24) & 0xFF;

//     // ============= 计算B路参数 =============
//     double rpmB = speedB / robot.HardwareParam.Wheel_Circ * 60.0 * robot.HardwareParam.GearRatio;
//     int32_t percentB = (int32_t)(rpmB / MAX_RPM * 10000.0);
//     if (percentB > 10000) percentB = 10000;
//     if (percentB < -10000) percentB = -10000;

//     TxMsgB.StdId = 0x301;
//     TxMsgB.IDE = CAN_ID_STD;
//     TxMsgB.RTR = CAN_RTR_Data;
//     TxMsgB.DLC = 8;
//     TxMsgB.Data[0] = 0x00;
//     TxMsgB.Data[1] = 0x00;
//     TxMsgB.Data[2] = 0x00;
//     TxMsgB.Data[3] = 0x00;
//     TxMsgB.Data[4] = (percentB >> 0) & 0xFF;
//     TxMsgB.Data[5] = (percentB >> 8) & 0xFF;
//     TxMsgB.Data[6] = (percentB >> 16) & 0xFF;
//     TxMsgB.Data[7] = (percentB >> 24) & 0xFF;

//     // ============= 分别发送 =============
//     CAN_Transmit(CAN1, &TxMsgA);
//     CAN_Transmit(CAN1, &TxMsgB);
// }


// ===================== CAN 下发AB两路电机速度 (通用CAN协议) =====================
// void CAN_Send_Speed(double speedA, double speedB)
// {
//     CanTxMsg TxMsg;

//     // ============= 计算A路参数 (保持原逻辑) =============
//     double rpmA = speedA / robot.HardwareParam.Wheel_Circ * 60.0 * robot.HardwareParam.GearRatio;
//     int32_t percentA = (int32_t)(rpmA / MAX_RPM * 10000.0);
//     // 限幅
//     if (percentA > 10000) percentA = 10000;
//     if (percentA < -10000) percentA = -10000;

//     // ============= 计算B路参数 (保持原逻辑) =============
//     double rpmB = speedB / robot.HardwareParam.Wheel_Circ * 60.0 * robot.HardwareParam.GearRatio;
//     int32_t percentB = (int32_t)(rpmB / MAX_RPM * 10000.0);
//     if (percentB > 10000) percentB = 10000;
//     if (percentB < -10000) percentB = -10000;

//     // ================= 配置发送帧 =================
//     TxMsg.ExtId = 0x06000001; // 扩展帧ID 0x06000001
//     TxMsg.IDE = CAN_Id_Extended;
//     TxMsg.RTR = CAN_RTR_Data;
//     TxMsg.DLC = 8;

//     // ----------------- 发送 A路 速度 -----------------
//     // 指令格式: 23 00 20 01 [数据低] ... [数据高] (参考手册第30页)
//     TxMsg.Data[0] = 0x23;
//     TxMsg.Data[1] = 0x00; // 索引低位 0x00
//     TxMsg.Data[2] = 0x20; // 索引高位 0x20 -> 0x2000 (速度寄存器)
//     TxMsg.Data[3] = 0x01; // 子索引 01 (电机A)
    
//     // 填充4字节速度数据 (小端模式: 低位在前)
//     TxMsg.Data[4] = (uint8_t)(percentA & 0xFF);
//     TxMsg.Data[5] = (uint8_t)((percentA >> 8) & 0xFF);
//     TxMsg.Data[6] = (uint8_t)((percentA >> 16) & 0xFF);
//     TxMsg.Data[7] = (uint8_t)((percentA >> 24) & 0xFF);
    
//     CAN_Transmit_Checked(&TxMsg);

//     // ----------------- 发送 B路 速度 -----------------
//     TxMsg.Data[3] = 0x02; // 子索引 02 (电机B)
    
//     // 填充B路数据
//     TxMsg.Data[4] = (uint8_t)(percentB & 0xFF);
//     TxMsg.Data[5] = (uint8_t)((percentB >> 8) & 0xFF);
//     TxMsg.Data[6] = (uint8_t)((percentB >> 16) & 0xFF);
//     TxMsg.Data[7] = (uint8_t)((percentB >> 24) & 0xFF);
    
//     CAN_Transmit_Checked(&TxMsg);
// }


// ===================== CAN 下发AB两路电机速度 (通用CAN协议 + 万分比模式) =====================
void CAN_Send_Speed(float speedA, float speedB)
{
    CanTxMsg TxMsg;
    
    // 1. 先算出 RPM (和你之前的逻辑一样)
    float rpmA = speedA / robot.HardwareParam.Wheel_Circ * 60.0f * robot.HardwareParam.GearRatio;
    float rpmB = speedB / robot.HardwareParam.Wheel_Circ * 60.0f * robot.HardwareParam.GearRatio;

    // 2. 关键修正：转换为万分比 (0 ~ 10000)
    // 假设 MAX_RPM 是你在驱动器里设置的最大转速(例如3000)
    int32_t percentA = (int32_t)(rpmA / MAX_RPM * 10000.0f);
    int32_t percentB = (int32_t)(rpmB / MAX_RPM * 10000.0f);

    // 3. 限幅 (-10000 ~ 10000)
    if (percentA > 10000) percentA = 10000;
    if (percentA < -10000) percentA = -10000;
    if (percentB > 10000) percentB = 10000;
    if (percentB < -10000) percentB = -10000;

    // 4. 配置发送帧 (通用协议扩展帧)
    TxMsg.ExtId = 0x06000001;
    TxMsg.IDE = CAN_Id_Extended;
    TxMsg.RTR = CAN_RTR_Data;
    TxMsg.DLC = 8;

    // --- 发送 A路 速度 ---
    // 23 00 20 01 [数据高] [数据] [数据] [数据低]
    TxMsg.Data[0] = 0x23;
    TxMsg.Data[1] = 0x00; 
    TxMsg.Data[2] = 0x20; // 0x2000
    TxMsg.Data[3] = 0x01; // A路
    
    // 必须使用大端模式 (High Byte First)
    TxMsg.Data[4] = (uint8_t)((percentA >> 24) & 0xFF);
    TxMsg.Data[5] = (uint8_t)((percentA >> 16) & 0xFF);
    TxMsg.Data[6] = (uint8_t)((percentA >> 8) & 0xFF);
    TxMsg.Data[7] = (uint8_t)(percentA & 0xFF);
    
    CAN_Transmit_Checked(&TxMsg);
    
    // --- 发送 B路 速度 ---
    TxMsg.Data[3] = 0x02; // B路
    TxMsg.Data[4] = (uint8_t)((percentB >> 24) & 0xFF);
    TxMsg.Data[5] = (uint8_t)((percentB >> 16) & 0xFF);
    TxMsg.Data[6] = (uint8_t)((percentB >> 8) & 0xFF);
    TxMsg.Data[7] = (uint8_t)(percentB & 0xFF);
    
    CAN_Transmit_Checked(&TxMsg);
}


// ===================== 查询速度和电流 (通用CAN协议) =====================
// mode: 0-查速度, 1-查电流
void CAN_Query_Data(uint8_t mode)
{
    CanTxMsg TxMsg;
    TxMsg.ExtId = 0x06000001; // 扩展帧ID: 0x06000000 + 驱动器ID(1)
    TxMsg.IDE = CAN_Id_Extended;
    TxMsg.RTR = CAN_RTR_Data;
    TxMsg.DLC = 8;

    if (mode == 0) // === 查询速度 ===
    {
        // 手册第28页: 40 03 21 01 ...
        TxMsg.Data[0] = 0x40; // 读指令
        TxMsg.Data[1] = 0x03; // 索引低位 (0x2103)
        TxMsg.Data[2] = 0x21; // 索引高位
        TxMsg.Data[3] = 0x01; // 子索引
    }
    else // === 查询电流 ===
    {
        // 手册第28页: 40 00 21 01 ...
        TxMsg.Data[0] = 0x40; // 读指令
        TxMsg.Data[1] = 0x00; // 索引低位 (0x2100)
        TxMsg.Data[2] = 0x21; // 索引高位
        TxMsg.Data[3] = 0x01; // 子索引
    }
    
    // 后4位补0
    TxMsg.Data[4] = 0x00;
    TxMsg.Data[5] = 0x00;
    TxMsg.Data[6] = 0x00;
    TxMsg.Data[7] = 0x00;

    CAN_Transmit_Checked(&TxMsg);
}






// ===================== CAN1 接收中断 =====================
// void CAN1_RX0_IRQHandler(void)
// {
//     CanRxMsg RxMessage;
//     CAN_Receive(CAN1, CAN_FIFO0, &RxMessage);

//     if ((RxMessage.StdId == 0x181) && (RxMessage.IDE == CAN_ID_STD))
//     {
//         SpeedL = (int16_t)(RxMessage.Data[0] | (RxMessage.Data[1] << 8));
//         int16_t currentA = (int16_t)(RxMessage.Data[2] | (RxMessage.Data[3] << 8));
//         int32_t posA = (int32_t)(
//             (RxMessage.Data[4]) |
//             (RxMessage.Data[5] << 8) |
//             (RxMessage.Data[6] << 16) |
//             (RxMessage.Data[7] << 24)
//         );
//     }
//     else if ((RxMessage.StdId  == 0x281) && (RxMessage.IDE == CAN_ID_STD))
//     {
//         SpeedR = (int16_t)(RxMessage.Data[0] | (RxMessage.Data[1] << 8));
//         int16_t currentB = (int16_t)(RxMessage.Data[2] | (RxMessage.Data[3] << 8));
//         int32_t posB = (int32_t)(
//             (RxMessage.Data[4]) |
//             (RxMessage.Data[5] << 8) |
//             (RxMessage.Data[6] << 16) |
//             (RxMessage.Data[7] << 24)
//         );
//     }
// }




void CAN1_RX0_IRQHandler(void)
{
    CanRxMsg RxMessage;
    CAN_Receive(CAN1, CAN_FIFO0, &RxMessage);

    // 检查反馈ID: 0x05800001
    if ((RxMessage.ExtId == 0x05800001) &&
        (RxMessage.IDE == CAN_ID_EXT) &&
        (RxMessage.DLC == 8) &&
        (RxMessage.Data[0] == 0x60) &&
        (RxMessage.Data[3] == 0x01))
    {
        // ---------------- 解析速度反馈 (索引 0x2103) ----------------
        // 反馈格式: 60 03 21 01 [A高] [A低] [B高] [B低]
        if(RxMessage.Data[1] == 0x03 && RxMessage.Data[2] == 0x21)
        {
            Speed_L = (int16_t)((RxMessage.Data[4] << 8) | RxMessage.Data[5]);
            Speed_R = (int16_t)((RxMessage.Data[6] << 8) | RxMessage.Data[7]);
            CAN_FeedbackAgeTicks = 0;
        }
        
        // ---------------- 解析电流反馈 (索引 0x2100) ----------------
        // 反馈格式: 60 00 21 01 [A高] [A低] [B高] [B低]
        else if(RxMessage.Data[1] == 0x00 && RxMessage.Data[2] == 0x21)
        {
            Current_L = (int16_t)((RxMessage.Data[4] << 8) | RxMessage.Data[5]);
            Current_R = (int16_t)((RxMessage.Data[6] << 8) | RxMessage.Data[7]);
            CAN_FeedbackAgeTicks = 0;
        }
    }
}
