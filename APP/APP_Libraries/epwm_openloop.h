/*
 * epwm_openloop.h
 * ePWM1（Boost）和 ePWM2（LLC）共用的开环句柄与控制接口。
 */

#ifndef APP_APP_LIBRARIES_EPWM_OPENLOOP_H_
#define APP_APP_LIBRARIES_EPWM_OPENLOOP_H_

#include "DSP2833x_Device.h"

typedef enum
{
    EPWM_OPEN_LOOP_1 = 1,
    EPWM_OPEN_LOOP_2 = 2
} EPWMOpenLoopModule;

typedef struct
{
    float CPUFrequencyHz;  // 必须与实际系统时钟一致，不修改 PLL
    float PWMFrequencyHz;  // 开关频率，单位 Hz
    float Duty;            // 初始化占空比给定，不含死区影响
    float DeadTimeUs;      // 上升沿和下降沿使用同一死区，单位 us
} EPWMOpenLoopConfig;

typedef struct
{
    Uint16 TBPRD;
    Uint16 Compare;
    Uint16 DeadTime;       // 已换算的 TBCLK 计数
    float FrequencyHz;     // TBPRD 取整后的实际频率
    float Duty;            // 比较值取整后的占空比，不含死区影响
} EPWMOpenLoopPwmValues;

typedef struct
{
    volatile float Duty;  // 运行时给定：前台采集后更新比较值
    volatile Uint16 Initialized;
    volatile Uint16 Running;
} EPWMOpenLoopRunState;

typedef struct
{
    EPWMOpenLoopModule Module; // 固定硬件归属，不应修改
    EPWMOpenLoopConfig Config; // 初始化参数，修改后须重新初始化
    EPWMOpenLoopPwmValues PWM; // 计算结果，不应直接修改
    EPWMOpenLoopRunState State;
} EPWMOpenLoopController;

/* 两个静态对象分别管理 ePWM1/ePWM2，无动态内存分配。 */
EPWMOpenLoopController *GetEPWM1OpenLoopHandle(void);
EPWMOpenLoopController *GetEPWM2OpenLoopHandle(void);
/* 初始化须在关闭中断、冻结时基后执行；失败返回 0 并保持该路关断。 */
Uint16 EPWMOpenLoop_Init(EPWMOpenLoopController *p);
Uint16 EPWMOpenLoop_Start(EPWMOpenLoopController *p);
void EPWMOpenLoop_Disable(EPWMOpenLoopController *p);
void EPWMOpenLoop_BackgroundTask(EPWMOpenLoopController *p);
/* 占空比须满足 0 < duty < 1，且取整后的比较值位于周期内部。 */
Uint16 EPWMOpenLoop_SetDuty(EPWMOpenLoopController *p, float duty);
/* 保留已有按通道调用的接口，内部使用同一份句柄。 */
Uint16 EPWM1_SetDuty(float duty);
Uint16 EPWM2_SetDuty(float duty);

#endif /* APP_APP_LIBRARIES_EPWM_OPENLOOP_H_ */
