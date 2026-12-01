/*
 * inverter.h
 * ePWM3/ePWM4 逆变器句柄、配置及开环控制接口。
 */

#ifndef APP_APP_LIBRARIES_INVERTER_H_
#define APP_APP_LIBRARIES_INVERTER_H_

#include "DSP2833x_Device.h"
#include "epwm.h"

/* 数组容量属于编译期常量；其余调参集中在句柄的 Config 中。 */
#define INVERTER_SINE_TABLE_POINTS 1000U

typedef enum
{
    INVERTER_MODULATION_UNIPOLAR = 0,        // 普通单极性，同相载波
    INVERTER_MODULATION_UNIPOLAR_DOUBLE_FREQ // 单极性倍频，反相载波
} InverterModulationMode;

typedef struct
{
    float CPUFrequencyHz;      // 与实际系统时钟一致，本字段不修改 PLL
    float PWMFrequencyHz;      // 载波频率，同时作为查表更新频率
    float SineFrequencyHz;     // 应满足 PWMFrequencyHz / 1000
    float ModulationIndex;     // 开环调制度
    float EPWM3DeadTimeUs;     // ePWM3 双沿死区，单位 us
    float EPWM4DeadTimeUs;     // ePWM4 双沿死区，单位 us
    float StartupDelayMs;      // 自动启动等待时间，单位 ms
    float ModulationMax;       // 普通单极性的正负调制限幅
    float DutyMin;             // 倍频模式的占空比下限
    float DutyMax;             // 倍频模式的占空比上限
    InverterModulationMode ModulationMode;
} InverterConfig;

typedef struct
{
    Uint16 TBPRD;
    Uint16 EPWM3DeadTime;       // 已换算的 TBCLK 计数
    Uint16 EPWM4DeadTime;
    Uint16 StartupDelayTicks;  // 已换算的启动等待中断次数
    float FrequencyHz;         // TBPRD 取整后的实际载波频率
    float SineFrequencyHz;     // 实际载波频率 / 查表点数
    InverterModulationMode ModulationMode;
    float ModulationMax;       // 初始化时保存的生效限幅，ISR 不读取待应用配置
    float DutyMin;
    float DutyMax;
} InverterPwmValues;

typedef struct
{
    volatile Uint16 Index;
    volatile Uint16 StartupTicks;
    volatile Uint16 Running;
    volatile Uint16 AutoStart;
    volatile Uint16 Initialized;
} InverterRunState;

typedef struct
{
    InverterConfig Config;     // 待应用配置；修改后须冻结时基并重新初始化
    InverterPwmValues PWM;      // 计算结果及当前生效参数，不应直接修改
    InverterRunState State;    // 前台与中断共享的运行状态
    float SineTable[INVERTER_SINE_TABLE_POINTS];
} InverterController;

/* 默认句柄具有静态存储期，不使用动态内存。 */
InverterController *GetInverterHandle(void);
/* 在时基冻结且中断关闭时调用；返回 1 表示成功，0 表示配置无效并保持关断。
 * 若传入自建句柄，对象须在初始化及中断运行期间始终有效。 */
Uint16 Inverter_Init(InverterController *p);
void Inverter_Disable(InverterController *p);
void Inverter_BackgroundTask(InverterController *p);
interrupt void Inverter_EPWM3_ISR(void);

#endif /* APP_APP_LIBRARIES_INVERTER_H_ */
