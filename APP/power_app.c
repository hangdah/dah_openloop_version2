/*
 * power_app.c
 *
 * 三级功率级应用入口：系统初始化、ePWM1/2 占空比调节与逆变器调度。
 */

#include "power_app.h"
#include "epwm.h"
#include "inverter.h"
#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"
#include <stdint.h>
#include <string.h>

extern Uint16 RamfuncsLoadStart;                                // 链接文件提供的 Flash 装载起始地址。
extern Uint16 RamfuncsLoadSize;                                 // 链接文件提供的 RAM 函数搬运长度。
extern Uint16 RamfuncsRunStart;                                 // 链接文件提供的 RAM 运行起始地址。

static void MCU_Init(void);
static void Interrupt_Init(void);

/**
 * @brief                    初始化系统和三个功率级，并保持输出封锁。
 * @return                   无。
 * @note                     冻结时基后初始化各级；参数和状态由各自的独立句柄管理。
 * @note                     初始 Config 须在调用前设置，本函数不恢复默认参数；结果见各级 State.Initialized。
 */
void PowerApp_Init(void)
{
    MCU_Init();                                                 // 准备系统时钟和 RAM 运行函数。
    EPWM_TimeBase_Freeze();                                     // 冻结时基，避免配置过程中发波。
    Interrupt_Init();                                           // 重置中断，供逆变器注册 ePWM3 更新中断。

    EPWMOpenLoop_Init(GetEPWM1OpenLoopHandle());                // 读取 Boost 配置并初始化，保持输出封锁。
    EPWMOpenLoop_Init(GetEPWM2OpenLoopHandle());                // 读取 LLC 配置并初始化，保持输出封锁。
    Inverter_Init(GetInverterHandle());                         // 初始化逆变器及正弦表，结果见 State.Initialized。
}

/**
 * @brief                    启动已初始化的 ePWM1/2、全局时基和中断。
 * @return                   无。
 * @note                     逆变器由自身等待逻辑解除封锁。
 * @note                     保留现有 TZ1 配置，外部故障输入通路仍需实测。
 */
void PowerApp_Start(void)
{
    EPWMOpenLoop_Start(GetEPWM1OpenLoopHandle());               // 请求启动 Boost，初始化失败时保持关断。
    EPWMOpenLoop_Start(GetEPWM2OpenLoopHandle());               // 请求启动 LLC，初始化失败时保持关断。

    EPWM_TimeBase_Start();                                      // 启动全局时基，逆变器继续等待延时启动。

    // 清除旧同步事件锁存，再由 ePWM1 发出一次同步脉冲。
    EALLOW;
    EPwm2Regs.TBSTS.bit.SYNCI = 1;
    EPwm3Regs.TBSTS.bit.SYNCI = 1;
    EPwm4Regs.TBSTS.bit.SYNCI = 1;
    EDIS;
    EPWM_SoftwareSync();                                        // 逆变器前台确认同步完成后才允许解除封锁。

    EINT;                                                       // 开放已配置的中断。
    ERTM;                                                       // 允许实时调试。
}

/**
 * @brief                    调度 ePWM1/2 在线占空比更新和逆变器延时启动。
 * @return                   无。
 * @note                     在主循环中持续调用，不执行闭环控制或逐点生成 SPWM。
 */
void PowerApp_BackgroundTask(void)
{
    EPWMOpenLoop_BackgroundTask(GetEPWM1OpenLoopHandle());      // 采集 Boost 的 State.Duty 并检查 Trip 状态。
    EPWMOpenLoop_BackgroundTask(GetEPWM2OpenLoopHandle());      // 采集 LLC 的 State.Duty 并检查 Trip 状态。
    Inverter_BackgroundTask(GetInverterHandle());               // 管理延时启动，逐点查表由 ePWM3 ISR 完成。
}

/**
 * @brief                    初始化系统时钟，并按 Flash 配置搬运 RAM 运行函数。
 * @return                   无。
 */
static void MCU_Init(void)
{
    DINT;                                                       // 禁止 CPU 中断，等待外设和中断入口准备完成。
    InitSysCtrl();

#if POWER_APP_FLASH_ENABLE
    // Flash 构建先复制 RAM 运行函数，再由 InitFlash 配置 Flash 等待周期。
    memcpy((uint16_t *)&RamfuncsRunStart,
           (uint16_t *)&RamfuncsLoadStart,
           (unsigned long)&RamfuncsLoadSize);
    InitFlash();
#endif
}

/**
 * @brief                    初始化 PIE 和 CPU 中断基础设施。
 * @return                   无。
 * @note                     各功率级随后注册自身需要的中断。
 */
static void Interrupt_Init(void)
{
    InitPieCtrl();                                              // 初始化 PIE，清理旧使能和待处理请求。
    IER = 0x0000;                                               // 清除 CPU 中断使能。
    IFR = 0x0000;                                               // 清除 CPU 中断标志。
    InitPieVectTable();                                         // 装载默认 ISR，各功率级随后绑定自身入口。

    // 应答所有 PIE 分组，此处不开放 CPU 全局中断。
    EALLOW;
    PieCtrlRegs.PIEACK.all = 0xFFFF;
    EDIS;
}

