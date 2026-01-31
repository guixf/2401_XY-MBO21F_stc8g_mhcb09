/**************************************************************************************
 * 程序文档说明（V2.1 最终版，使用定时器版本）
 * 1. 硬件平台：STC8G1K17单片机，晶振频率24MHz，MHCB09P和HLK2401电源受控型
 * 2. 编译环境：VSCode + SDCC/STC官方编译器
 * 3. 功能描述：
 *    - 预定义省电模式，当定义为1时，允许设备进入省电模式，定义为0时，设备不进入省电模式，不需要使用中断模式退出省电模式，直接循环判断P3.3是否为高电平
 *    - 基于2410s（P3.2）和PIR（P3.3）双人体传感器检测人员状态，P3.3上升沿中断唤醒掉电模式
 *    - 集成CH15通道LVD+ADC电压检测
 *    - P3.3中断防重复触发机制：唤醒后屏蔽中断，掉电前恢复中断
 *    - 核心计时逻辑：唤醒后P5.5置低→延时1s→LED1联动Key1→LED2联动Key2→执行Relay3/电压联动→根据结果重置计时/进入掉电
 *    - 精准控制HMBC09P芯片的Key1/Key2/Key3输出指定时长低脉冲，LED1→Key1、LED2→Key2、Relay3→Key3
 *    - 低功耗设计：无人员活动时进入掉电模式，关闭MHCB09P和HLK2401电源，仅P3.3上升沿中断可唤醒
 *    - 增加调试功能预定义，当打开调试功能时，MHCB09P和HLK2401电源保持常开（P5.5初始化为低），且初始化默认串口115200波特率，可以在检测电源后串口输出电压值，关闭时保持电源控制的逻辑不变（初始化为高），不初始化串口，不输出电压值
 * 4. IO口定义及模式：
 *    - 刷机/串口复用口：P3.1(TX1)、P3.0(RX1)（刷机时为下载口，运行时为串口1）
 *    - 输入口（高阻模式）：
 *      P3.2 - 2410s人体检测（下拉，默认低电平，高电平有人/低电平无人，下降沿触发中断）
 *      P3.3 - PIR红外传感器（默认低电平，高电平有人，上升沿触发中断）
 *      P3.4 - LED1状态（低电平亮）
 *      P3.5 - LED2状态（低电平亮）
 *      P1.3 - LED3状态（低电平亮）
 *      P3.6 - Relay1反馈（默认低电平，高电平打开）
 *      P3.7 - Relay2反馈（默认低电平，高电平打开）
 *      P1.4 - Relay3反馈（默认低电平，高电平打开）
 *    - 输出口（推挽输出模式，默认高电平）：
 *      P5.5 - 2410s/HMBC09P供电开关，低电平为打开电源
 *      P5.4 - HMBC09P Key1输出（LED1联动）
 *      P1.7 - HMBC09P Key2输出（LED2联动）
 *      P1.5 - HMBC09P Key3输出（Relay3电压联动）
 **************************************************************************************/

#include <STC8G.h>
#include <stdbool.h>
#include <stdint.h>

// Additional SFR definitions for STC8G
#define _P1ASF 0x9D
SFR(P1ASF, 0x9D);
#define _LVDCR 0xFD
SFR(LVDCR, 0xFD);

/************************* 可配置参数区 *************************/
// 工作模式配置
#define POWER_SAVING_MODE  0       // 1=允许进入省电模式，0=不允许进入省电模式
#define DEBUG_MODE         1       // 1=开启串口输出，电源常开；0=关闭串口，正常电源控制

#define POWER_CTRL_MODE    0       // 0=低电平开启电源；1=高电平开启电源

// 时间参数（单位：ms）
#define DELAY_0_5S         500     // 通用0.5秒延时
#define DELAY_0_05S        50      // Key1/Key2/Key3低脉冲时长
#define TIMER_3S_COUNT     1000    // 3秒计时阈值（1ms中断×3000次）
#define VOLTAGE_THRESHOLD  3000    // 电压阈值（3V）
#define REF_VOLTAGE        1190    // 内部参考电压（1.19V）

// 继电器预设值
#define RELAY3_OPEN_LEVEL  1       // Relay3打开时为高电平

// 调试+串口参数
#define BAUDRATE           115200  // 串口波特率
#define FOSC               24000000// 晶振频率（24MHz）

/************************* IO口定义 *************************/
// 输入口
#define HUMAN_2410S_IN    P32     // 2410s人体检测
#define PIR_IN            P33     // PIR红外传感器
#define LED1_STATUS       P34     // LED1状态（低电平亮）
#define LED2_STATUS       P35     // LED2状态（低电平亮）
#define LED3_STATUS       P13     // LED3状态（低电平亮）
#define RELAY1_FEEDBACK   P36     // Relay1反馈
#define RELAY2_FEEDBACK   P37     // Relay2反馈
#define RELAY3_FEEDBACK   P14     // Relay3反馈

// 输出口
#define POWER_CTRL        P55     // 2410s/HMBC09P供电开关，低电平打开电源
#define KEY1_OUT          P54     // HMBC09P Key1输出
#define KEY2_OUT          P17     // HMBC09P Key2输出
#define KEY3_OUT          P15     // HMBC09P Key3输出

/************************* 全局变量 *************************/
bool system_wakeup_flag = 0;      // 系统唤醒标志
bool voltage_low_flag = 0;        // 低电压标记
bool voltage_high_flag = 0;       // 高电压标记
uint16_t timer_3s_cnt = 0;        // 3秒计时计数器（1ms累加）
bool timer_3s_flag = 0;           // 3秒计时完成标志
bool timer_3s_running = 0;        // 3秒计时器运行标志

/************************* 函数声明 *************************/
void UART1_Init(void);           // 串口初始化
void System_Init(void);          // 系统初始化
void Timer0_Init(void);          // 定时器0初始化（1ms中断）
void LVD_ADC_Init(void);         // LVD+ADC初始化
void Delay_ms(uint16_t ms);      // 毫秒延时
void Enter_PowerDown_Mode(void); // 进入掉电模式
void UART1_Send_Voltage(uint16_t volt);// 串口发送电压
uint16_t Get_VCC_Voltage(void);  // 获取VCC电压
void Detect_Voltage_Status(void);// 检测电压状态
void Output_Key1_Pulse(void);    // Key1输出0.05s脉冲
void Output_Key2_Pulse(void);    // Key2输出0.05s脉冲
void Output_Key3_Pulse(void);    // Key3输出0.05s脉冲
bool Check_LED1_Status(void);    // 检测LED1状态（低电平亮）
bool Check_LED2_Status(void);    // 检测LED2状态（低电平亮）
bool Check_Relay3_Status(void);  // 检测Relay3状态
void Disable_INT1(void);         // 禁用INT1中断
void Enable_INT1(void);          // 启用INT1中断
bool Check_Exit_Condition(void); // 检查掉电条件
void Start_Timer3s(void);        // 启动3秒计时器
void Stop_Timer3s(void);         // 停止3秒计时器
void Reset_Timer3s(void);        // 重置3秒计时器
void Wakeup_Process(void);       // 唤醒后的处理流程

/************************* 主函数 *************************/
void main(void)
{
    // 系统初始化
    System_Init();
    Timer0_Init();
    LVD_ADC_Init();
    
    // 如果开启调试模式，初始化串口
    if(DEBUG_MODE)
    {
        UART1_Init();
    }
    
    // 省电模式
    #if POWER_SAVING_MODE == 1
    // 初始进入掉电模式
    Enter_PowerDown_Mode();
    
    while(1)
    {
        // 仅当P3.3中断唤醒时执行逻辑
        if(system_wakeup_flag)
        {
            system_wakeup_flag = 0;
            Wakeup_Process();
        }
    }
    
    // 非省电模式
    #else
    uint8_t last_pir_state = 0;
    
    while(1)
    {
        // 检测P3.3上升沿（从低到高）
        uint8_t current_pir_state = PIR_IN;
        if(last_pir_state == 0 && current_pir_state == 1)
        {
            // P3.3上升沿触发
            Wakeup_Process();
        }
        last_pir_state = current_pir_state;
        
        // 可以添加小延时减少CPU占用
        Delay_ms(10);
    }
    #endif
}

/************************* 唤醒处理流程（共用） *************************/
void Wakeup_Process(void)
{
    // 省电模式下禁用INT1防重复触发
    #if POWER_SAVING_MODE == 1
    Disable_INT1();
    #endif
    
    // 打开2410s/HMBC09P供电开关
    POWER_CTRL = POWER_CTRL_MODE ? 1 : 0;
    
    // 延时0.5s
    Delay_ms(DELAY_0_5S);
 
    // 如果LED1关闭（灭）→ Key1输出0.05s低脉冲
    if(Check_LED1_Status() == 0)
    {
        Output_Key1_Pulse();
    }

    // 检测电压并标记电压状态
    Detect_Voltage_Status();
    
    // 调试模式下串口输出电压值
    if(DEBUG_MODE)
    {
        UART1_Send_Voltage(Get_VCC_Voltage());
    }
       
    // 启动3秒计时器
    Start_Timer3s();
    
    // 核心业务循环
    while(1)
    {
    // 省电模式
    #if POWER_SAVING_MODE == 1
        // 检测3秒计时完成标志
        if(timer_3s_flag)
        {
    #endif
            timer_3s_flag = 0; // 清除计时完成标志
            Stop_Timer3s();    // 停止计时器
            
            /************************* 逻辑①：有人+LED2关闭 → Key2脉冲 逻辑④：无人+LED2打开 → Key2脉冲 *************************/
            if(HUMAN_2410S_IN == 1 && Check_LED2_Status() == 0)
            {

                Output_Key2_Pulse();
            }
            
            /************************* 逻辑③：电压联动Relay3 → Key3脉冲 *************************/
            if((voltage_low_flag && Check_Relay3_Status() == 0)||(voltage_high_flag && Check_Relay3_Status() == 1))
            {
                Output_Key3_Pulse();
            }

            if(HUMAN_2410S_IN == 0 && Check_LED2_Status() == 1)
            {
                Output_Key2_Pulse();
            }
            // 如果P3.3低且LED1打开 → Key1输出0.05s低脉冲

                
                // 检查掉电条件：P3.2+P3.3都低
            if(Check_Exit_Condition())
                {
                   if(Check_LED1_Status() == 1) Output_Key1_Pulse();//Key1输出0.05s低脉冲
                    // 延时1s
                    Delay_ms(DELAY_0_5S);
                    
                    
                    // 省电模式下恢复INT1中断
                    #if POWER_SAVING_MODE == 1
                    // 关闭2410s/HMBC09P供电开关
                    POWER_CTRL = POWER_CTRL_MODE ? 0 : 1;
                    Enable_INT1();
                    Delay_ms(DELAY_0_5S);
                    Enter_PowerDown_Mode();
                    #endif
                    
                    // 跳出当前循环
                    break;
                
                }
                else
                {
                // 逻辑④不满足：重置并重启3秒计时器
                Reset_Timer3s();
                Start_Timer3s();
                }
        #if POWER_SAVING_MODE == 1
        }
        #endif
        
        // 非计时阶段可执行其他实时检测逻辑
        // 可以添加小延时减少CPU占用
        Delay_ms(10);
    }
}

/************************* 定时器0初始化（1ms中断）*************************/
void Timer0_Init(void)
{
    TMOD &= 0xF0;    // 清空定时器0模式位
    TMOD |= 0x01;    // 定时器0模式1（16位自动重装）
    AUXR |= 0x80;    // 定时器0使用1T模式（不分频，24MHz下1个机器周期=1/24μs）
    TH0 = 0xFF;      // 1ms定时初值（24MHz：(65536 - 24000) = 41536 → 0xFFCC）
    TL0 = 0xCC;      
    ET0 = 1;         // 开启定时器0中断
    TR0 = 0;         // 初始停止定时器0
    EA = 1;          // 开启总中断
}

/************************* 定时器0中断服务函数（1ms一次）*************************/
void Timer0_ISR(void) __interrupt(1)
{
    // 重装初值（1ms）
    TH0 = 0xFF;
    TL0 = 0xCC;
    
    // 仅当计时器运行时累加
    if(timer_3s_running)
    {
        timer_3s_cnt++;
        // 累计3000次=3秒
        if(timer_3s_cnt >= TIMER_3S_COUNT)
        {
            timer_3s_cnt = 0;
            timer_3s_flag = 1; // 置位3秒完成标志
            timer_3s_running = 0; // 停止计时
        }
    }
}

/************************* 3秒计时器控制函数 *************************/
// 启动3秒计时器
void Start_Timer3s(void)
{
    timer_3s_running = true;
    TR0 = 1; // 启动定时器0
}

// 停止3秒计时器
void Stop_Timer3s(void)
{
    timer_3s_running = false;
    TR0 = 0; // 停止定时器0
}

// 重置3秒计时器
void Reset_Timer3s(void)
{
    timer_3s_cnt = 0;
    timer_3s_flag = 0;
    timer_3s_running = false;
}

/************************* 其他函数实现 *************************/
// 串口1初始化（115200波特率）
void UART1_Init(void)
{
    SCON = 0x50;                  
    AUXR |= 0x40; 
    AUXR &= 0xFE; 
    TMOD &= 0x0F;
    TL1 = 0xCC;
    TH1 = 0xFF;
    ET1 = 0;
    TR1 = 1;
    EA = 1;       
}

// 系统初始化
void System_Init(void)
{
    // IO模式配置
    // P3口：P3.2-P3.7高阻输入（人体检测、LED状态、Relay反馈）
    P3M0 &= ~0xFC; 
    P3M1 |= 0xFC;
    
    // P1口：P1.3高阻输入（LED3），P1.4高阻输入（Relay3反馈），P1.5推挽输出（Key3），P1.7推挽输出（Key2）
    P1M0 = (P1M0 & ~0xB0) | 0xA0; // P1.5和P1.7推挽输出
    P1M1 = (P1M1 & ~0xA8) | 0x18; // P1.3和P1.4高阻输入
    
    // P5口：P5.4推挽输出（Key1），P5.5推挽输出（电源控制）
    //P5M0 = (P5M0 & ~0x30) | 0x30; // P5.4和P5.5推挽输出
    //P5M1 &= ~0x30;
        P5M0 |= 0x30; P5M1 &= ~0x30; 
    P5M0 = (P5M0 & ~0x10) | 0x20; P5M1 &= ~0x30; 

    //P5DR &= ~0x10; 

    // 输出口默认电平
    // 根据调试模式设置电源控制引脚初始状态
    if(DEBUG_MODE)
    {
        POWER_CTRL = POWER_CTRL_MODE ? 1 : 0;  // 调试模式：电源常开
    }
    else
    {
        POWER_CTRL = POWER_CTRL_MODE ? 0 : 1;  // 正常模式：电源初始关闭
    }
    
    KEY1_OUT = 1;
    KEY2_OUT = 1;
    KEY3_OUT = 1;
    
    // 仅在省电模式下配置中断
    #if POWER_SAVING_MODE == 1
    // 中断配置
    IT0 = 1;  // INT0下降沿触发
    IT1 = 1;  // INT1上升沿触发
    EX0 = 1;  // 开启INT0
    EX1 = 1;  // 开启INT1
    EA = 1;   // 总中断开启
    #endif
}

// LVD+ADC初始化
void LVD_ADC_Init(void)
{
    P1ASF = 0x00;               
    ADC_CONTR = 0x80;           
    ADC_RES = 0;                
    ADC_RESL = 0;
    Delay_ms(2);                
    ADC_CONTR |= 0x0F;          
    IE2 |= 0x80; 
    LVDCR = 0x00;               
    LVDCR |= (0b100 << 1);      
    LVDCR |= 0x01;              
    PCON &= ~LVDF;              
}

// 毫秒延时函数
void Delay_ms(uint16_t ms)
{
    uint16_t i, j;
    for(i = ms; i > 0; i--)
        for(j = 2475; j > 0; j--);
}

// 进入掉电模式
void Enter_PowerDown_Mode(void)
{
    PCON |= 0x02; 
    NOP();        
}

// 串口发送电压值
void UART1_Send_Voltage(uint16_t volt)
{
    uint8_t buf[16];
    buf[0] = 'V'; buf[1] = 'C'; buf[2] = 'C'; buf[3] = ':';
    buf[4] = volt / 1000 + '0';
    buf[5] = (volt % 1000) / 100 + '0';
    buf[6] = (volt % 100) / 10 + '0';
    buf[7] = volt % 10 + '0';
    buf[8] = 'm'; buf[9] = 'V'; buf[10] = '\r'; buf[11] = '\n'; buf[12] = '\0';
    
    // 串口发送字符串
    uint8_t *p = buf;
    while(*p != '\0')
    {
        SBUF = *p;
        while(!TI);
        TI = 0;
        p++;
    }
}

// 获取VCC电压
uint16_t Get_VCC_Voltage(void)
{
    uint16_t adc_val, voltage;
    ADC_CONTR |= 0x40;          
    while(!(ADC_CONTR & 0x20)); 
    ADC_CONTR &= ~0x20;         
    
    adc_val = (uint16_t)ADC_RES << 4;
    adc_val |= ADC_RESL & 0x0F;
    
    if(adc_val != 0)
    {
        voltage = (uint32_t)REF_VOLTAGE * 4096 / adc_val;
    }
    else
    {
        voltage = 0;
    }
    return voltage;
}

// 检测电压状态
void Detect_Voltage_Status(void)
{
    uint16_t volt = Get_VCC_Voltage();
    if(volt < VOLTAGE_THRESHOLD)
    {
        voltage_low_flag = 1;
        voltage_high_flag = 0;
    }
    else
    {
        voltage_low_flag = 0;
        voltage_high_flag = 1;
    }
}

// Key1输出0.05秒低脉冲
void Output_Key1_Pulse(void)
{
    KEY1_OUT = 0;
    Delay_ms(DELAY_0_05S);
    KEY1_OUT = 1;
}

// Key2输出0.05秒低脉冲
void Output_Key2_Pulse(void)
{
    KEY2_OUT = 0;
    Delay_ms(DELAY_0_05S);
    KEY2_OUT = 1;
}

// Key3输出0.05秒低脉冲
void Output_Key3_Pulse(void)
{
    KEY3_OUT = 0;
    Delay_ms(DELAY_0_05S);
    KEY3_OUT = 1;
}

// 检测LED1状态（低电平亮）
bool Check_LED1_Status(void)
{
    return (LED1_STATUS == 0) ? 1 : 0;  // 返回1表示LED亮，0表示LED灭
}

// 检测LED2状态（低电平亮）
bool Check_LED2_Status(void)
{
    return (LED2_STATUS == 0) ? 1 : 0;  // 返回1表示LED亮，0表示LED灭
}

// 检测Relay3状态
bool Check_Relay3_Status(void)
{
    return (RELAY3_FEEDBACK == RELAY3_OPEN_LEVEL) ? 1 : 0;
}

// 禁用INT1中断
void Disable_INT1(void)
{
    EX1 = 0;
}

// 启用INT1中断
void Enable_INT1(void)
{
    EX1 = 1;
}

// 检查掉电条件
bool Check_Exit_Condition(void)
{
    return (HUMAN_2410S_IN == 0 && PIR_IN == 0) ? true : false;
}

/************************* 中断服务函数 *************************/
// INT1中断（P3.3上升沿）- 仅在省电模式下使用
#if POWER_SAVING_MODE == 1
void INT1_ISR(void) __interrupt(2)
{
    system_wakeup_flag = 1;
}

// INT0中断（P3.2下降沿）- 预留扩展
void INT0_ISR(void) __interrupt(0)
{
    // 预留扩展
}
#endif

// LVD中断
void LVD_ISR(void) __interrupt(26)
{
    if(PCON & LVDF)
    {
        voltage_low_flag = 1;
        PCON &= ~LVDF;
    }
}
