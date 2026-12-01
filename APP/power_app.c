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

extern Uint16 RamfuncsLoadStart;
extern Uint16 RamfuncsLoadSize;
extern Uint16 RamfuncsRunStart;

static void MCU_Init(void);
static void Interrupt_Init(void);

/**
 * @brief 冻结时基后初始化各功率级，各级参数和状态由独立句柄管理。
 */
void PowerApp_Init(void)
{
    MCU_Init();
    EPWM_TimeBase_Freeze();
    Interrupt_Init();

    EPWMOpenLoop_Init(GetEPWM1OpenLoopHandle());
    EPWMOpenLoop_Init(GetEPWM2OpenLoopHandle());
    Inverter_Init(GetInverterHandle());
}

/**
 * @brief 解除 ePWM1/2 封锁并启动时基；逆变器由自身等待逻辑解除封锁。
 * @note 保留现有 TZ1 寄存器配置，外部故障输入通路仍需实测。
 */
void PowerApp_Start(void)
{
    EPWMOpenLoop_Start(GetEPWM1OpenLoopHandle());
    EPWMOpenLoop_Start(GetEPWM2OpenLoopHandle());

    EPWM_TimeBase_Start();
    EINT;
    ERTM;
}

/**
 * @brief 前台统一调度：逆变器启动管理，以及 ePWM1/2 调试占空比更新。
 */
void PowerApp_BackgroundTask(void)
{
    EPWMOpenLoop_BackgroundTask(GetEPWM1OpenLoopHandle());
    EPWMOpenLoop_BackgroundTask(GetEPWM2OpenLoopHandle());
    Inverter_BackgroundTask(GetInverterHandle());
}

/**
 * @brief 初始化系统时钟，并按 Flash 配置复制 RAM 运行函数。
 */
static void MCU_Init(void)
{
    DINT;
    InitSysCtrl();

#if POWER_APP_FLASH_ENABLE
    memcpy((uint16_t *)&RamfuncsRunStart,
           (uint16_t *)&RamfuncsLoadStart,
           (unsigned long)&RamfuncsLoadSize);
    InitFlash();
#endif
}

/**
 * @brief 初始化中断基础设施，各功率级随后注册自身需要的中断。
 */
static void Interrupt_Init(void)
{
    InitPieCtrl();
    IER = 0x0000;
    IFR = 0x0000;
    InitPieVectTable();

    EALLOW;
    PieCtrlRegs.PIEACK.all = 0xFFFF;
    EDIS;
}

