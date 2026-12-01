/*
 * inverter.c
 * ePWM3/ePWM4 开环逆变器：配置换算、正弦表、启动管理及中断更新。
 */

#include "inverter.h"
#include "DSP2833x_Examples.h"
#include <math.h>

/* AQ 寄存器编码属于硬件常量，不作为用户调参项。 */
#define INVERTER_AQ_FORCE_LOW  1U
#define INVERTER_AQ_FORCE_HIGH 2U

static InverterController inverter_controller =
{
    {
        150000000.0f,  // CPU 时钟，Hz
        50000.0f,      // 载波及查表更新频率，Hz
        50.0f,         // 正弦频率，Hz
        0.78f,         // 调制度
        0.3f,          // ePWM3 死区，us
        5.0f,          // ePWM4 死区，us
        100.0f,        // 启动等待，ms
        0.95f,         // 普通单极性调制限幅
        0.05f,         // 倍频占空比下限
        0.95f,         // 倍频占空比上限
        INVERTER_MODULATION_UNIPOLAR
    },
    {0},
    {0},
    {0}
};

/* 两路固定硬件仅绑定一个当前句柄，ISR 与前台始终使用同一个对象。 */
static InverterController *inverter_handle = &inverter_controller;

static Uint16 Inverter_PWMValues_Init(InverterController *p);
static void Inverter_EPWM3_Init(InverterController *p);
static void Inverter_EPWM4_Init(InverterController *p);
static void Inverter_GenerateSineTable(InverterController *p);
static void Inverter_UpdatePWM(InverterController *p, float modulationValue);

#pragma CODE_SECTION(Inverter_EPWM3_ISR, ".TI.ramfunc")
#pragma CODE_SECTION(Inverter_Disable, ".TI.ramfunc")
#pragma CODE_SECTION(Inverter_UpdatePWM, ".TI.ramfunc")

InverterController *GetInverterHandle(void)
{
    return inverter_handle;
}

Uint16 Inverter_Init(InverterController *p)
{
    if (p == 0)
    {
        return 0U;
    }

    /* 调用方已冻结时基并关闭中断，先封锁输出再应用新配置。 */
    inverter_handle = p;
    Inverter_Disable(p);
    p->State.Initialized = 0U;
    p->State.StartupTicks = 0U;
    p->State.Index = 0U;
    if (Inverter_PWMValues_Init(p) == 0U)
    {
        return 0U;
    }

    Inverter_GenerateSineTable(p);
    Inverter_EPWM3_Init(p);
    Inverter_EPWM4_Init(p);
    Inverter_Disable(p);

    if (p->PWM.ModulationMode == INVERTER_MODULATION_UNIPOLAR)
    {
        Inverter_UpdatePWM(p, 0.0f);
    }
    else
    {
        Inverter_UpdatePWM(p, 0.5f);
    }

    p->State.Initialized = 1U;
    p->State.AutoStart = 1U;
    return 1U;
}

/* 配置只在初始化时换算；ISR 使用已生效参数，避免模式与载波相位不一致。 */
static Uint16 Inverter_PWMValues_Init(InverterController *p)
{
    float period;
    float deadTime3;
    float deadTime4;
    float startupTicks;
    InverterConfig *config = &p->Config;

    if (!(config->CPUFrequencyHz > 0.0f && config->CPUFrequencyHz <= 150000000.0f) ||
        !(config->PWMFrequencyHz > 0.0f && config->PWMFrequencyHz <= config->CPUFrequencyHz / 4.0f) ||
        !(config->SineFrequencyHz > 0.0f && config->SineFrequencyHz <= config->PWMFrequencyHz) ||
        !(config->ModulationMax > 0.0f && config->ModulationMax < 1.0f) ||
        !(config->ModulationIndex >= 0.0f && config->ModulationIndex <= config->ModulationMax) ||
        !(config->DutyMin > 0.0f && config->DutyMin < config->DutyMax && config->DutyMax < 1.0f) ||
        !(config->EPWM3DeadTimeUs >= 0.0f && config->EPWM4DeadTimeUs >= 0.0f) ||
        !(config->StartupDelayMs >= 0.0f))
    {
        return 0U;
    }
    if ((config->ModulationMode != INVERTER_MODULATION_UNIPOLAR) &&
        (config->ModulationMode != INVERTER_MODULATION_UNIPOLAR_DOUBLE_FREQ))
    {
        return 0U;
    }
    /* 固定每次中断前进一步，不隐式改变查表长度或基波频率。 */
    if (fabs(config->PWMFrequencyHz - config->SineFrequencyHz *
             (float)INVERTER_SINE_TABLE_POINTS) > 0.01f)
    {
        return 0U;
    }

    period = config->CPUFrequencyHz / (2.0f * config->PWMFrequencyHz);
    deadTime3 = config->EPWM3DeadTimeUs * (config->CPUFrequencyHz / 1000000.0f);
    deadTime4 = config->EPWM4DeadTimeUs * (config->CPUFrequencyHz / 1000000.0f);
    if (!(period >= 2.0f && period < 65535.0f) ||
        !(deadTime3 <= 1023.0f && deadTime4 <= 1023.0f))
    {
        return 0U;
    }

    p->PWM.TBPRD = (Uint16)(period + 0.5f);
    if (p->PWM.TBPRD == 65535U)
    {
        return 0U;
    }
    p->PWM.FrequencyHz = config->CPUFrequencyHz / (2.0f * (float)p->PWM.TBPRD);
    p->PWM.SineFrequencyHz = p->PWM.FrequencyHz / (float)INVERTER_SINE_TABLE_POINTS;
    startupTicks = config->StartupDelayMs * p->PWM.FrequencyHz / 1000.0f;
    if (!(startupTicks <= 65535.0f))
    {
        return 0U;
    }
    p->PWM.EPWM3DeadTime = (Uint16)(deadTime3 + 0.5f);
    p->PWM.EPWM4DeadTime = (Uint16)(deadTime4 + 0.5f);
    p->PWM.StartupDelayTicks = (Uint16)(startupTicks + 0.5f);
    p->PWM.ModulationMode = config->ModulationMode;
    p->PWM.ModulationMax = config->ModulationMax;
    p->PWM.DutyMin = config->DutyMin;
    p->PWM.DutyMax = config->DutyMax;
    return 1U;
}

/* ePWM3 为逆变主模块，同时提供查表更新中断。 */
static void Inverter_EPWM3_Init(InverterController *p)
{
    EPWM3_Init(p->PWM.TBPRD);

    EALLOW;
    EPwm3Regs.DBRED = p->PWM.EPWM3DeadTime;
    EPwm3Regs.DBFED = p->PWM.EPWM3DeadTime;
    EPwm3Regs.AQSFRC.bit.RLDCSF = 0;
    EPwm3Regs.AQCSFRC.all = 0;
    /* 本工程不使用 ePWM 触发 ADC。 */
    EPwm3Regs.ETSEL.bit.SOCAEN = 0;
    EPwm3Regs.ETSEL.bit.SOCBEN = 0;
    EPwm3Regs.ETSEL.bit.INTEN = 0;
    PieVectTable.EPWM3_INT = &Inverter_EPWM3_ISR;
    EPwm3Regs.ETSEL.bit.INTSEL = ET_CTR_ZERO;
    EPwm3Regs.ETPS.bit.INTPRD = ET_1ST;
    EPwm3Regs.ETCLR.bit.INT = 1;
    EPwm3Regs.ETSEL.bit.INTEN = 1;
    PieCtrlRegs.PIEIER3.bit.INTx3 = 1;
    EDIS;
    IER |= M_INT3;
}

/* ePWM4 为从模块，载波相位与句柄中已生效的调制模式配套。 */
static void Inverter_EPWM4_Init(InverterController *p)
{
    EPWM4_Init(p->PWM.TBPRD);

    EALLOW;
    if (p->PWM.ModulationMode == INVERTER_MODULATION_UNIPOLAR)
    {
        EPwm4Regs.TBPHS.half.TBPHS = 0;
        EPwm4Regs.TBCTL.bit.PHSDIR = TB_UP;
    }
    else
    {
        EPwm4Regs.TBPHS.half.TBPHS = p->PWM.TBPRD;
        EPwm4Regs.TBCTL.bit.PHSDIR = TB_DOWN;
    }
    EPwm4Regs.DBRED = p->PWM.EPWM4DeadTime;
    EPwm4Regs.DBFED = p->PWM.EPWM4DeadTime;
    EPwm4Regs.AQSFRC.bit.RLDCSF = 0;
    EPwm4Regs.AQCSFRC.all = 0;
    EPwm4Regs.ETSEL.bit.SOCAEN = 0;
    EPwm4Regs.ETSEL.bit.SOCBEN = 0;
    EPwm4Regs.ETSEL.bit.INTEN = 0;
    EDIS;
}

void Inverter_Disable(InverterController *p)
{
    EALLOW;
    EPwm3Regs.TZFRC.bit.OST = 1;
    EPwm4Regs.TZFRC.bit.OST = 1;
    EDIS;
    if (p != 0)
    {
        p->State.Running = 0U;
        p->State.AutoStart = 0U;
    }
}

/* 达到等待次数后，从正弦表起点启动；主动停机后不自动重启。 */
void Inverter_BackgroundTask(InverterController *p)
{
    if ((p == 0) || (p->State.Initialized == 0U))
    {
        return;
    }
    if ((p->State.AutoStart != 0U) &&
        (p->State.StartupTicks >= p->PWM.StartupDelayTicks))
    {
        DINT;
        if (p->State.AutoStart != 0U)
        {
            p->State.Index = 0U;
            p->State.AutoStart = 0U;
            EALLOW;
            EPwm3Regs.TZCLR.bit.OST = 1;
            EPwm4Regs.TZCLR.bit.OST = 1;
            EDIS;
            p->State.Running = 1U;
        }
        EINT;
    }
}

interrupt void Inverter_EPWM3_ISR(void)
{
    InverterController *p = inverter_handle;

    if (p->State.Initialized != 0U)
    {
        if ((p->State.AutoStart != 0U) &&
            (p->State.StartupTicks < p->PWM.StartupDelayTicks))
        {
            p->State.StartupTicks++;
        }
        if (p->State.Running != 0U)
        {
            /* 任一路 OST 触发后封锁整个逆变桥，保留停机状态。 */
            if ((EPwm3Regs.TZFLG.bit.OST != 0U) || (EPwm4Regs.TZFLG.bit.OST != 0U))
            {
                Inverter_Disable(p);
            }
            else
            {
                if (p->State.Index >= INVERTER_SINE_TABLE_POINTS)
                {
                    p->State.Index = 0U;
                }
                Inverter_UpdatePWM(p, p->SineTable[p->State.Index]);
                p->State.Index++;
            }
        }
    }
    EPwm3Regs.ETCLR.bit.INT = 1;
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP3;
}

static void Inverter_GenerateSineTable(InverterController *p)
{
    Uint16 i;
    float rad;
    float value;

    for (i = 0U; i < INVERTER_SINE_TABLE_POINTS; i++)
    {
        rad = 2.0f * 3.14159f * (float)i / (float)INVERTER_SINE_TABLE_POINTS;
        value = p->Config.ModulationIndex * (float)sin(rad);
        if (p->PWM.ModulationMode == INVERTER_MODULATION_UNIPOLAR)
        {
            p->SineTable[i] = value;
        }
        else
        {
            /* 倍频表已经含有 0.5 偏置，更新比较值时不再重复添加。 */
            p->SineTable[i] = 0.5f + 0.5f * value;
        }
    }
}

static void Inverter_UpdatePWM(InverterController *p, float modulationValue)
{
    Uint16 compare;

    if (p->PWM.ModulationMode == INVERTER_MODULATION_UNIPOLAR)
    {
        if (modulationValue > p->PWM.ModulationMax)
        {
            modulationValue = p->PWM.ModulationMax;
        }
        else if (modulationValue < -p->PWM.ModulationMax)
        {
            modulationValue = -p->PWM.ModulationMax;
        }
        if (modulationValue >= 0.0f)
        {
            compare = (Uint16)((float)p->PWM.TBPRD * modulationValue);
            EPwm3Regs.CMPA.half.CMPA = compare;
            EPwm4Regs.CMPA.half.CMPA = p->PWM.TBPRD + 1U;
            /* 超周期比较值不产生事件，固定桥臂须显式设置电平。 */
            EPwm4Regs.AQCSFRC.bit.CSFA = INVERTER_AQ_FORCE_HIGH;
        }
        else
        {
            compare = (Uint16)((float)p->PWM.TBPRD * (1.0f + modulationValue));
            EPwm3Regs.CMPA.half.CMPA = compare;
            EPwm4Regs.CMPA.half.CMPA = 0U;
            EPwm4Regs.AQCSFRC.bit.CSFA = INVERTER_AQ_FORCE_LOW;
        }
    }
    else
    {
        if (modulationValue > p->PWM.DutyMax)
        {
            modulationValue = p->PWM.DutyMax;
        }
        else if (modulationValue < p->PWM.DutyMin)
        {
            modulationValue = p->PWM.DutyMin;
        }
        compare = (Uint16)((float)p->PWM.TBPRD * modulationValue);
        EPwm3Regs.CMPA.half.CMPA = compare;
        EPwm4Regs.CMPA.half.CMPA = compare;
    }
}
