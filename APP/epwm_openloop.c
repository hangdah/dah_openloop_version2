/*
 * epwm_openloop.c
 * ePWM1/ePWM2 的共用开环实现：参数换算、发波使能与在线占空比更新。
 */

#include "epwm_openloop.h"
#include "epwm.h"

/* 默认值在程序装载时建立；重新初始化会使用当前 Config，不会恢复这些初值。 */
static EPWMOpenLoopController epwm1_openloop_controller =
{
    EPWM_OPEN_LOOP_1,
    {150000000.0f, 160000.0f, 0.5f, 0.1f}, // CPU Hz、PWM Hz、占空比、死区 us
    {0},
    {0.0f, 0U, 0U}
};

static EPWMOpenLoopController epwm2_openloop_controller =
{
    EPWM_OPEN_LOOP_2,
    {150000000.0f, 300000.0f, 0.5f, 0.1f}, // CPU Hz、PWM Hz、占空比、死区 us
    {0},
    {0.0f, 0U, 0U}
};

static volatile struct EPWM_REGS *EPWMOpenLoop_GetRegs(EPWMOpenLoopController *p);
static Uint16 EPWMOpenLoop_PWMValues_Init(EPWMOpenLoopController *p);
static Uint16 DutyToCompare(float duty, Uint16 tbprd, Uint16 *compare);
static Uint16 EPWMOpenLoop_ApplyDuty(EPWMOpenLoopController *p, float duty);

/* 获取 Boost 的静态句柄地址，不执行硬件初始化。 */
EPWMOpenLoopController *GetEPWM1OpenLoopHandle(void)
{
    // 返回同一个静态对象，供配置、初始化和前台任务共享。
    return &epwm1_openloop_controller;
}

/* 获取 LLC 的静态句柄地址，不执行硬件初始化。 */
EPWMOpenLoopController *GetEPWM2OpenLoopHandle(void)
{
    // ePWM2 拥有独立配置和状态，不与 ePWM1 共用对象。
    return &epwm2_openloop_controller;
}

/* 硬件访问仅允许 ePWM1/ePWM2，避免误写逆变器使用的 ePWM3/ePWM4。 */
static volatile struct EPWM_REGS *EPWMOpenLoop_GetRegs(EPWMOpenLoopController *p)
{
    // 空句柄或不支持的 Module 均返回空地址，调用方据此拒绝操作。
    if (p == 0)
    {
        return 0;
    }
    // 这里只选择寄存器地址，不修改外设配置。
    switch (p->Module)
    {
        case EPWM_OPEN_LOOP_1: return &EPwm1Regs;
        case EPWM_OPEN_LOOP_2: return &EPwm2Regs;
        default: return 0;
    }
}

/* 读取 p->Config 并初始化该路 ePWM；成功返回 1，失败返回 0，输出仍保持封锁。 */
Uint16 EPWMOpenLoop_Init(EPWMOpenLoopController *p)
{
    volatile struct EPWM_REGS *regs = EPWMOpenLoop_GetRegs(p);

    if (regs == 0)
    {
        return 0U;
    }
    // 先封锁输出并清除旧成功标志，配置校验失败时不会继续启动。
    EPWMOpenLoop_Disable(p);
    p->State.Initialized = 0U;
    // 换算函数在此处实际执行，周期、比较值和死区结果保存在 PWM 中。
    if (EPWMOpenLoop_PWMValues_Init(p) == 0U)
    {
        return 0U;
    }

    // 按硬件归属配置 GPIO、计数模式、AQ、死区模式和 TZ 动作。
    if (p->Module == EPWM_OPEN_LOOP_1)
    {
        EPWM1_Init(p->PWM.TBPRD);
    }
    else
    {
        EPWM2_Init(p->PWM.TBPRD);
    }

    // 底层初始化可能清除 Trip，故再次封锁输出后再装载比较值和死区。
    EALLOW;
    regs->TZFRC.bit.OST = 1;
    regs->CMPA.half.CMPA = p->PWM.Compare;
    regs->CMPB = p->PWM.Compare;
    regs->DBRED = p->PWM.DeadTime;
    regs->DBFED = p->PWM.DeadTime;
    // 本路不产生 ADC SOC 或 ePWM 中断，在线更新由前台完成。
    regs->ETSEL.bit.SOCAEN = 0;
    regs->ETSEL.bit.SOCBEN = 0;
    regs->ETSEL.bit.INTEN = 0;
    EDIS;

    // 初始占空比转为在线给定；只标记初始化成功，不在这里解除封锁。
    p->State.Duty = p->Config.Duty;
    p->State.Initialized = 1U;
    return 1U;
}

/* 周期与死区仅在初始化时换算，在线占空比使用已生效的 TBPRD。 */
/* 内部参数换算：Config 为输入，PWM 为输出；返回 1 成功、0 失败，不写硬件。 */
static Uint16 EPWMOpenLoop_PWMValues_Init(EPWMOpenLoopController *p)
{
    float period;
    float deadTime;
    Uint16 tbprd;
    Uint16 compare;

    // 先检查频率和死区，避免除零及无效参数参与换算。
    if (!(p->Config.CPUFrequencyHz > 0.0f && p->Config.CPUFrequencyHz <= 150000000.0f) ||
        !(p->Config.PWMFrequencyHz > 0.0f &&
          p->Config.PWMFrequencyHz <= p->Config.CPUFrequencyHz / 4.0f) ||
        !(p->Config.DeadTimeUs >= 0.0f))
    {
        return 0U;
    }
    // 底层为不分频的增减计数模式：TBPRD = CPU频率 / (2 × PWM频率)。
    period = p->Config.CPUFrequencyHz / (2.0f * p->Config.PWMFrequencyHz);
    // 将 us 换算成 TBCLK 计数，写整数寄存器前再四舍五入。
    deadTime = p->Config.DeadTimeUs * (p->Config.CPUFrequencyHz / 1000000.0f);
    // 检查周期和死区是否处于本实现支持的硬件计数范围内。
    if (!(period >= 2.0f && period <= 65535.0f) || !(deadTime <= 1023.0f))
    {
        return 0U;
    }
    // 占空比还需检查取整结果，避免比较值落到 0 或 TBPRD 的特殊端点。
    tbprd = (Uint16)(period + 0.5f);
    if (DutyToCompare(p->Config.Duty, tbprd, &compare) == 0U)
    {
        return 0U;
    }

    // 全部校验通过后保存换算结果，实际频率和占空比包含取整影响。
    p->PWM.TBPRD = tbprd;
    p->PWM.Compare = compare;
    p->PWM.DeadTime = (Uint16)(deadTime + 0.5f);
    p->PWM.FrequencyHz = p->Config.CPUFrequencyHz / (2.0f * (float)tbprd);
    p->PWM.Duty = (float)compare / (float)tbprd;
    return 1U;
}

/* 解除已初始化通道的 OST；1 表示提交使能请求，0 表示拒绝。本函数不启动全局时基。 */
Uint16 EPWMOpenLoop_Start(EPWMOpenLoopController *p)
{
    volatile struct EPWM_REGS *regs = EPWMOpenLoop_GetRegs(p);

    if ((regs == 0) || (p->State.Initialized == 0U))
    {
        return 0U;
    }
    // 只清除单次 Trip 锁存；若外部故障仍有效，硬件可能再次关断。
    EALLOW;
    regs->TZCLR.bit.OST = 1;
    EDIS;
    p->State.Running = 1U;
    return 1U;
}

/* 封锁 p 对应的输出，保留参数和时基；恢复输出须显式调用 Start。 */
void EPWMOpenLoop_Disable(EPWMOpenLoopController *p)
{
    volatile struct EPWM_REGS *regs = EPWMOpenLoop_GetRegs(p);

    if (regs == 0)
    {
        return;
    }
    // 软件触发 OST，输出电平由底层 TZCTL 中配置的动作决定。
    EALLOW;
    regs->TZFRC.bit.OST = 1;
    EDIS;
    p->State.Running = 0U;
}

/* 在主循环中调用，同步 Trip 停机状态并应用 State.Duty，不会自动解除封锁。 */
void EPWMOpenLoop_BackgroundTask(EPWMOpenLoopController *p)
{
    volatile struct EPWM_REGS *regs = EPWMOpenLoop_GetRegs(p);

    if ((regs == 0) || (p->State.Initialized == 0U))
    {
        return;
    }
    // 发现运行中 Trip 后清除软件使能标志，保留停机状态。
    if ((p->State.Running != 0U) && (regs->TZFLG.bit.OST != 0U))
    {
        EPWMOpenLoop_Disable(p);
        return;
    }
    /* 只读取调试给定，避免轮询回写覆盖调试器刚提交的新值。 */
    EPWMOpenLoop_ApplyDuty(p, p->State.Duty);
}

/* 设置 p 的在线占空比比例值，例如 0.5f 为 50%；返回 1 成功、0 失败。 */
Uint16 EPWMOpenLoop_SetDuty(EPWMOpenLoopController *p, float duty)
{
    // 先校验并提交比较值，无效输入不会覆盖最近一次有效给定。
    if (EPWMOpenLoop_ApplyDuty(p, duty) == 0U)
    {
        return 0U;
    }
    // 保存在线给定供前台使用；Config.Duty 仍保留为下次初始化的初值。
    p->State.Duty = duty;
    return 1U;
}

/* Boost 的便捷调参接口，返回值与 EPWMOpenLoop_SetDuty 相同。 */
Uint16 EPWM1_SetDuty(float duty)
{
    // 自动取得 Boost 句柄，调用方不必自行传入对象。
    return EPWMOpenLoop_SetDuty(GetEPWM1OpenLoopHandle(), duty);
}

/* LLC 的便捷调参接口，返回值与 EPWMOpenLoop_SetDuty 相同。 */
Uint16 EPWM2_SetDuty(float duty)
{
    // 使用同一套校验和更新流程，只作用于 LLC 通道。
    return EPWMOpenLoop_SetDuty(GetEPWM2OpenLoopHandle(), duty);
}

/* 内部提交函数：更新硬件和 PWM 结果，不回写 State.Duty；返回 1 成功、0 失败。 */
static Uint16 EPWMOpenLoop_ApplyDuty(EPWMOpenLoopController *p, float duty)
{
    Uint16 compare;
    volatile struct EPWM_REGS *regs = EPWMOpenLoop_GetRegs(p);

    // 使用已生效的周期；仅修改 Config 不会在这里改变当前频率。
    if ((regs == 0) || (p->State.Initialized == 0U) ||
        (DutyToCompare(duty, p->PWM.TBPRD, &compare) == 0U))
    {
        return 0U;
    }
    /* 给定落在同一计数档位时不重复写寄存器。 */
    if (compare != p->PWM.Compare)
    {
        // 写入比较影子寄存器，在底层设定的零点或周期点装载生效。
        regs->CMPA.half.CMPA = compare;
        regs->CMPB = compare;
        p->PWM.Compare = compare;
        p->PWM.Duty = (float)compare / (float)p->PWM.TBPRD;
    }
    return 1U;
}

/* 占空比转比较计数；成功返回 1 并写入 *compare，失败返回 0 且不修改输出参数。 */
static Uint16 DutyToCompare(float duty, Uint16 tbprd, Uint16 *compare)
{
    Uint16 value;

    /* 不以普通比较事件处理 0%/100%，非法给定保留最近一次有效输出。 */
    if (!(duty > 0.0f && duty < 1.0f) || tbprd < 2U)
    {
        return 0U;
    }
    // 先四舍五入，再确认比较计数仍位于周期内部。
    value = (Uint16)((float)tbprd * duty + 0.5f);
    if (value == 0U || value >= tbprd)
    {
        return 0U;
    }
    // 仅在全部检查通过后交付换算结果。
    *compare = value;
    return 1U;
}
