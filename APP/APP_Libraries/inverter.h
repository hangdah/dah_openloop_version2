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

/* 模式同时决定表值格式、ePWM4 相位和更新算法，初始化时统一应用。 */
typedef enum
{
    INVERTER_MODULATION_UNIPOLAR = 0,        // 普通单极性，同相载波
    INVERTER_MODULATION_UNIPOLAR_DOUBLE_FREQ // 单极性倍频，反相载波
} InverterModulationMode;

/* 待应用配置：修改后须关闭中断、冻结时基并重新初始化。 */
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
    InverterModulationMode ModulationMode; // 初始化时选择调制方式
} InverterConfig;

/* 已换算的计数、实际频率及生效模式，供运行和调试观察，不直接修改。 */
typedef struct
{
    Uint16 TBPRD;              // 两路共用的增减计数周期值
    Uint16 EPWM3DeadTime;       // 已换算的 TBCLK 计数
    Uint16 EPWM4DeadTime;       // ePWM4 双沿死区的 TBCLK 计数
    Uint16 StartupDelayTicks;  // 已换算的启动等待中断次数
    float FrequencyHz;         // TBPRD 取整后的实际载波频率
    float SineFrequencyHz;     // 实际载波频率 / 查表点数
    InverterModulationMode ModulationMode; // 当前已生效模式
    float ModulationMax;       // 初始化时保存的生效限幅，ISR 不读取待应用配置
    float DutyMin;             // 当前生效的倍频占空比下限
    float DutyMax;             // 当前生效的倍频占空比上限
} InverterPwmValues;

/* 前台与 ISR 共享状态，volatile 保证程序每次实际读取字段值。 */
typedef struct
{
    volatile Uint16 Index; // 下一次更新读取的正弦表位置
    volatile Uint16 StartupTicks; // 等待阶段累计的 ePWM3 中断次数
    volatile Uint16 Running; // 1：允许 ISR 查表更新；0：停止更新
    volatile Uint16 AutoStart; // 1：等待自动启动；停机后清零，不自行恢复
    volatile Uint16 Initialized; // 1：初始化成功；0：未初始化或配置失败
} InverterRunState;

/* 一个逆变桥使用一份句柄，配置、前台和 ISR 共享此对象。 */
typedef struct
{
    InverterConfig Config;     // 待应用配置；修改后须冻结时基并重新初始化
    InverterPwmValues PWM;      // 计算结果及当前生效参数，不应直接修改
    InverterRunState State;    // 前台与中断共享的运行状态
    float SineTable[INVERTER_SINE_TABLE_POINTS]; // 初始化时生成的整周期调制表
} InverterController;

/* 默认句柄具有静态存储期，不使用动态内存。 */
/* 获取当前绑定对象的地址，不执行初始化；默认对象具有静态存储期。 */
InverterController *GetInverterHandle(void);
/* 在时基冻结且中断关闭时调用；返回 1 表示成功，0 表示配置无效并保持关断。
 * 若传入自建句柄，对象须在初始化及中断运行期间始终有效。 */
/* p 为整个运行期间有效的句柄；空指针返回 0，不执行初始化。
 * 成功后输出仍封锁，前台按 StartupDelayTicks 判断何时解封。 */
Uint16 Inverter_Init(InverterController *p);
/* 封锁两路输出并取消 p 的自动启动，不停止时基或中断。
 * p 为空时只封锁硬件，不更新软件状态。 */
void Inverter_Disable(InverterController *p);
/* 在主循环中调用，等待 ISR 计数满足启动条件后解除一次封锁。 */
void Inverter_BackgroundTask(InverterController *p);
/* 硬件零点中断入口，默认每 20 us 执行，主循环不应直接调用。 */
interrupt void Inverter_EPWM3_ISR(void);

#endif /* APP_APP_LIBRARIES_INVERTER_H_ */
