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

/* 链接文件提供 Flash 装载地址、搬运长度和 RAM 运行地址。 */
extern Uint16 RamfuncsLoadStart;
extern Uint16 RamfuncsLoadSize;
extern Uint16 RamfuncsRunStart;

static void MCU_Init(void);
static void Interrupt_Init(void);

/**
 * @brief 冻结时基后初始化各功率级，各级参数和状态由独立句柄管理。
 * @note 启动前的 Config 设置应放在本函数之前，本函数不会恢复默认参数。
 */
void PowerApp_Init(void)
{
    // 先准备时钟和 RAM 运行函数，再冻结时基，避免配置途中发波。
    MCU_Init();
    EPWM_TimeBase_Freeze();
    // 重置中断基础设施，逆变器随后注册 ePWM3 更新中断。
    Interrupt_Init();

    // 各模块读取自身 Config 并换算参数；初始化后仍保持输出封锁。
    EPWMOpenLoop_Init(GetEPWM1OpenLoopHandle());
    EPWMOpenLoop_Init(GetEPWM2OpenLoopHandle());
    // 逆变器还会生成正弦表；各级初始化结果可查看 State.Initialized。
    Inverter_Init(GetInverterHandle());
}

/**
 * @brief 解除 ePWM1/2 封锁并启动时基；逆变器由自身等待逻辑解除封锁。
 * @note 保留现有 TZ1 寄存器配置，外部故障输入通路仍需实测。
 */
void PowerApp_Start(void)
{
    // 仅已成功初始化的通道接受使能请求，失败通道继续保持关断。
    EPWMOpenLoop_Start(GetEPWM1OpenLoopHandle());
    EPWMOpenLoop_Start(GetEPWM2OpenLoopHandle());

    // 统一启动时基；ePWM3/4 仍由逆变器等待逻辑解除封锁。
    EPWM_TimeBase_Start();
    // 开放已配置的中断，并允许实时调试。
    EINT;
    ERTM;
}

/**
 * @brief 前台统一调度：逆变器启动管理，以及 ePWM1/2 调试占空比更新。
 */
void PowerApp_BackgroundTask(void)
{
    // 两路开环任务分别采集 State.Duty，并检查各自的 Trip 标志。
    EPWMOpenLoop_BackgroundTask(GetEPWM1OpenLoopHandle());
    EPWMOpenLoop_BackgroundTask(GetEPWM2OpenLoopHandle());
    // 这里只处理逆变器延时启动，逐点查表由 ePWM3 ISR 完成。
    Inverter_BackgroundTask(GetInverterHandle());
}

/**
 * @brief 初始化系统时钟，并按 Flash 配置复制 RAM 运行函数。
 */
static void MCU_Init(void)
{
    // 在外设和中断入口尚未准备好之前，禁止 CPU 响应中断。
    DINT;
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
 * @brief 初始化中断基础设施，各功率级随后注册自身需要的中断。
 */
static void Interrupt_Init(void)
{
    // 清理 PIE 和 CPU 中断状态，避免带入旧使能或待处理请求。
    InitPieCtrl();
    IER = 0x0000;
    IFR = 0x0000;
    // 先装载默认 ISR，各功率级初始化时再绑定所需中断入口。
    InitPieVectTable();

    // 应答所有 PIE 分组，此处不开放 CPU 全局中断。
    EALLOW;
    PieCtrlRegs.PIEACK.all = 0xFFFF;
    EDIS;
}

