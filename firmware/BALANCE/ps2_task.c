#include "ps2_task.h"
#include "balance_task.h" // 【修正】引用这个头文件来使用 Set_Control_Mode
#include "buzzer.h"

// ============================================================
// 全局接管标志位
// 0: 航模接管 (单片机静默)
// 1: PS2接管 (单片机发CAN)
// ============================================================
volatile uint8_t PS2_Takeover_Flag = 0; 

void pstwo_task(void *pvParameters)
{
    u32 lastWakeTime = getSysTickCnt();
    
    // 用于按键防抖和边沿检测
    static uint8_t Last_Start_State = 0; 

    while(1)
    {
        // 100Hz 频率
        vTaskDelayUntil(&lastWakeTime, F2T(PS2_TASK_RATE));
		
        // --- 1. 读取手柄原始数据 (保持原代码不变) ---
		if( SysVal.HardWare_Ver == V1_0 ) 
		{
			static uint8_t lowfre=0;
			if(++lowfre==5) { lowfre = 0; PS2_Read(); }		
		}
		else if( SysVal.HardWare_Ver == V1_1 ) 
		{
			USBH_Process(&USB_OTG_Core_dev, &USB_Host);
			if( Get_Control_Mode(_PS2_Control) )
			{	
				if( ++ps2_val.usb_ps2_alive>PS2_TASK_RATE ) ps2_val.usb_ps2_ready = 0;
				if( ps2_val.usb_ps2_ready == 0 ) 
				{
					robot_control.Vx = 0, robot_control.Vy = 0, robot_control.Vz = 0;
					PS2_Key_Param_Init(&ps2_val);
					// 拔出时退出PS2模式，这里可以设为0让其静默
					Set_Control_Mode(0); 
					// Release CAN takeover after a USB PS2 loss; balance_task sends one zero frame first.
					PS2_Takeover_Flag = 0;
				}
			}
		}

        // ============================================================
        // --- 2. START 键一键切换逻辑 ---
        // ============================================================
        
        // 读取 START 键当前状态 (按下为 1, 没按为 0)
        u8 Current_Start_State = (Read_PS2_KEY(START_KEY) == PS2_KEY_ON) ? 1 : 0;

        // 检测上升沿：上次没按(0)，这次按了(1) -> 说明刚刚按下
        if(Current_Start_State == 1 && Last_Start_State == 0)
        {
            // 翻转标志位
            PS2_Takeover_Flag = !PS2_Takeover_Flag;
            
            if(PS2_Takeover_Flag == 1)
            {
                // 【开启：PS2 接管】
                // 设置控制模式为 PS2。
                // 这样 balance_task.c 里就会自动调用 PS2_control() -> Drive_Motor()
                Set_Control_Mode(_PS2_Control); 
                
                Buzzer_AddTask(1, 10); // 响1声提示
            }
            else
            {
                // 【关闭：航模 RC 接管】
                // 退出 PS2 模式 (设为0或者其他空闲模式)
                Set_Control_Mode(0); 
                
                // 清零目标速度，防止切回瞬间有残留
                robot.MOTOR_A.Target = 0;
                robot.MOTOR_B.Target = 0;

                Buzzer_AddTask(2, 10); // 响2声提示
            }
        }
        
        // 更新历史状态
        Last_Start_State = Current_Start_State;
    }
}
