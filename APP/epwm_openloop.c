/*
 * epwm_openloop.c
 * ePWM1/ePWM2 的共用开环实现：参数换算、发波使能与在线占空比更新。
 */

#include "epwm_openloop.h"
#include "epwm.h"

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
    {150000000.0f, 300000.0f, 0.5f, 0.1f},
    {0},
    {0.0f, 0U, 0U}
};

static volatile struct EPWM_REGS *EPWMOpenLoop_GetRegs(EPWMOpenLoopController *p);
static Uint16 EPWMOpenLoop_PWMValues_Init(EPWMOpenLoopController *p);
static Uint16 DutyToCompare(float duty, Uint16 tbprd, Uint16 *compare);
static Uint16 EPWMOpenLoop_ApplyDuty(EPWMOpenLoopController *p, float duty);

EPWMOpenLoopController *GetEPWM1OpenLoopHandle(void)
{
    return &epwm1_openloop_controller;
}

EPWMOpenLoopController *GetEPWM2OpenLoopHandle(void)
{
    return &epwm2_openloop_controller;
}

/* 硬件访问仅允许 ePWM1/ePWM2，避免误写逆变器使用的 ePWM3/ePWM4。 */
static volatile struct EPWM_REGS *EPWMOpenLoop_GetRegs(EPWMOpenLoopController *p)
{
    if (p == 0)
    {
        return 0;
    }
    switch (p->Module)
    {
        case EPWM_OPEN_LOOP_1: return &EPwm1Regs;
        case EPWM_OPEN_LOOP_2: return &EPwm2Regs;
        default: return 0;
    }
}

Uint16 EPWMOpenLoop_Init(EPWMOpenLoopController *p)
{
    volatile struct EPWM_REGS *regs = EPWMOpenLoop_GetRegs(p);

    if (regs == 0)
    {
        return 0U;
    }
    EPWMOpenLoop_Disable(p);
    p->State.Initialized = 0U;
    if (EPWMOpenLoop_PWMValues_Init(p) == 0U)
    {
        return 0U;
    }

    if (p->Module == EPWM_OPEN_LOOP_1)
    {
        EPWM1_Init(p->PWM.TBPRD);
    }
    else
    {
        EPWM2_Init(p->PWM.TBPRD);
    }

    EALLOW;
    regs->TZFRC.bit.OST = 1;
    regs->CMPA.half.CMPA = p->PWM.Compare;
    regs->CMPB = p->PWM.Compare;
    regs->DBRED = p->PWM.DeadTime;
    regs->DBFED = p->PWM.DeadTime;
    regs->ETSEL.bit.SOCAEN = 0;
    regs->ETSEL.bit.SOCBEN = 0;
    regs->ETSEL.bit.INTEN = 0;
    EDIS;

    p->State.Duty = p->Config.Duty;
    p->State.Initialized = 1U;
    return 1U;
}

/* 周期与死区仅在初始化时换算，在线占空比使用已生效的 TBPRD。 */
static Uint16 EPWMOpenLoop_PWMValues_Init(EPWMOpenLoopController *p)
{
    float period;
    float deadTime;
    Uint16 tbprd;
    Uint16 compare;

    if (!(p->Config.CPUFrequencyHz > 0.0f && p->Config.CPUFrequencyHz <= 150000000.0f) ||
        !(p->Config.PWMFrequencyHz > 0.0f &&
          p->Config.PWMFrequencyHz <= p->Config.CPUFrequencyHz / 4.0f) ||
        !(p->Config.DeadTimeUs >= 0.0f))
    {
        return 0U;
    }
    period = p->Config.CPUFrequencyHz / (2.0f * p->Config.PWMFrequencyHz);
    deadTime = p->Config.DeadTimeUs * (p->Config.CPUFrequencyHz / 1000000.0f);
    if (!(period >= 2.0f && period <= 65535.0f) || !(deadTime <= 1023.0f))
    {
        return 0U;
    }
    tbprd = (Uint16)(period + 0.5f);
    if (DutyToCompare(p->Config.Duty, tbprd, &compare) == 0U)
    {
        return 0U;
    }

    p->PWM.TBPRD = tbprd;
    p->PWM.Compare = compare;
    p->PWM.DeadTime = (Uint16)(deadTime + 0.5f);
    p->PWM.FrequencyHz = p->Config.CPUFrequencyHz / (2.0f * (float)tbprd);
    p->PWM.Duty = (float)compare / (float)tbprd;
    return 1U;
}

Uint16 EPWMOpenLoop_Start(EPWMOpenLoopController *p)
{
    volatile struct EPWM_REGS *regs = EPWMOpenLoop_GetRegs(p);

    if ((regs == 0) || (p->State.Initialized == 0U))
    {
        return 0U;
    }
    EALLOW;
    regs->TZCLR.bit.OST = 1;
    EDIS;
    p->State.Running = 1U;
    return 1U;
}

void EPWMOpenLoop_Disable(EPWMOpenLoopController *p)
{
    volatile struct EPWM_REGS *regs = EPWMOpenLoop_GetRegs(p);

    if (regs == 0)
    {
        return;
    }
    EALLOW;
    regs->TZFRC.bit.OST = 1;
    EDIS;
    p->State.Running = 0U;
}

void EPWMOpenLoop_BackgroundTask(EPWMOpenLoopController *p)
{
    volatile struct EPWM_REGS *regs = EPWMOpenLoop_GetRegs(p);

    if ((regs == 0) || (p->State.Initialized == 0U))
    {
        return;
    }
    if ((p->State.Running != 0U) && (regs->TZFLG.bit.OST != 0U))
    {
        EPWMOpenLoop_Disable(p);
        return;
    }
    /* 只读取调试给定，避免轮询回写覆盖调试器刚提交的新值。 */
    EPWMOpenLoop_ApplyDuty(p, p->State.Duty);
}

Uint16 EPWMOpenLoop_SetDuty(EPWMOpenLoopController *p, float duty)
{
    if (EPWMOpenLoop_ApplyDuty(p, duty) == 0U)
    {
        return 0U;
    }
    p->State.Duty = duty;
    return 1U;
}

Uint16 EPWM1_SetDuty(float duty)
{
    return EPWMOpenLoop_SetDuty(GetEPWM1OpenLoopHandle(), duty);
}

Uint16 EPWM2_SetDuty(float duty)
{
    return EPWMOpenLoop_SetDuty(GetEPWM2OpenLoopHandle(), duty);
}

static Uint16 EPWMOpenLoop_ApplyDuty(EPWMOpenLoopController *p, float duty)
{
    Uint16 compare;
    volatile struct EPWM_REGS *regs = EPWMOpenLoop_GetRegs(p);

    if ((regs == 0) || (p->State.Initialized == 0U) ||
        (DutyToCompare(duty, p->PWM.TBPRD, &compare) == 0U))
    {
        return 0U;
    }
    /* 给定落在同一计数档位时不重复写寄存器。 */
    if (compare != p->PWM.Compare)
    {
        regs->CMPA.half.CMPA = compare;
        regs->CMPB = compare;
        p->PWM.Compare = compare;
        p->PWM.Duty = (float)compare / (float)p->PWM.TBPRD;
    }
    return 1U;
}

static Uint16 DutyToCompare(float duty, Uint16 tbprd, Uint16 *compare)
{
    Uint16 value;

    /* 不以普通比较事件处理 0%/100%，非法给定保留最近一次有效输出。 */
    if (!(duty > 0.0f && duty < 1.0f) || tbprd < 2U)
    {
        return 0U;
    }
    value = (Uint16)((float)tbprd * duty + 0.5f);
    if (value == 0U || value >= tbprd)
    {
        return 0U;
    }
    *compare = value;
    return 1U;
}
