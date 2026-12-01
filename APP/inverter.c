/*
 * inverter.c
 *
 * Open-loop inverter initialization adapted from inverter.md.
 * The reference EPWM1/EPWM2 pair maps to EPWM3/EPWM4 here.
 */

#include "inverter.h"
#include "DSP2833x_Examples.h"
#include <math.h>

#define INVERTER_AQ_FORCE_LOW  1U
#define INVERTER_AQ_FORCE_HIGH 2U

InverterSineValues Inverter_Sine;
volatile Uint16 Inverter_StartupTicks = 0U;
volatile Uint16 Inverter_Running = 0U;

static volatile Uint16 inverter_auto_start;

static Uint16 inverter_tbprd;

static void Inverter_EPWM3_Init(void);
static void Inverter_EPWM4_Init(void);
static void Inverter_GenerateSineTable(void);
static void Inverter_UpdatePWM(float modulationValue);

#pragma CODE_SECTION(Inverter_EPWM3_ISR, ".TI.ramfunc")
#pragma CODE_SECTION(Inverter_Disable, ".TI.ramfunc")
#pragma CODE_SECTION(Inverter_UpdatePWM, ".TI.ramfunc")

void Inverter_Init(void)
{
    inverter_tbprd = (Uint16)((float)INVERTER_CPU_FREQ_HZ /
                             (2.0f * (float)INVERTER_PWM_FREQ_HZ));

    Inverter_StartupTicks = 0U;
    Inverter_Running = 0U;
    Inverter_Sine.Index = 0U;
    Inverter_Sine.ModulationIndex = INVERTER_MODULATION_INDEX;
    Inverter_GenerateSineTable();

    Inverter_EPWM3_Init();
    Inverter_EPWM4_Init();
    Inverter_Disable();

#if INVERTER_MODULATION_MODE == INVERTER_MODULATION_UNIPOLAR
    Inverter_UpdatePWM(0.0f);
#elif INVERTER_MODULATION_MODE == INVERTER_MODULATION_UNIPOLAR_DOUBLE_FREQ
    Inverter_UpdatePWM(0.5f);
#else
#error Unsupported INVERTER_MODULATION_MODE
#endif

    inverter_auto_start = 1U;
}

/**
 * @brief Configure inverter EPWM3 and its stage-specific settings.
 */
static void Inverter_EPWM3_Init(void)
{
    Uint16 deadTime;

    deadTime = (Uint16)(INVERTER_EPWM3_DEADTIME_US *
                         ((float)INVERTER_CPU_FREQ_HZ / 1000000.0f) + 0.5f);
    EPWM3_Init(inverter_tbprd);

    EALLOW;
    EPwm3Regs.DBRED = deadTime;
    EPwm3Regs.DBFED = deadTime;
    // Load software-force commands at zero, alongside the compare shadows.
    EPwm3Regs.AQSFRC.bit.RLDCSF = 0;
    EPwm3Regs.AQCSFRC.all = 0;
    // Keep all ADC SOC sources disabled, as required by this project.
    EPwm3Regs.ETSEL.bit.SOCAEN = 0;
    EPwm3Regs.ETSEL.bit.SOCBEN = 0;
    EPwm3Regs.ETSEL.bit.INTEN = 0;
    EDIS;

    // Use the EPWM3 interrupt as the update clock; ADC remains unused.
    EALLOW;
    PieVectTable.EPWM3_INT = &Inverter_EPWM3_ISR;
    EPwm3Regs.ETSEL.bit.INTSEL = ET_CTR_ZERO;
    EPwm3Regs.ETPS.bit.INTPRD = ET_1ST;
    EPwm3Regs.ETCLR.bit.INT = 1;
    EPwm3Regs.ETSEL.bit.INTEN = 1;
    PieCtrlRegs.PIEIER3.bit.INTx3 = 1;
    EDIS;
    IER |= M_INT3;
}

/**
 * @brief Configure inverter EPWM4 and its stage-specific settings.
 */
static void Inverter_EPWM4_Init(void)
{
    Uint16 deadTime;

    deadTime = (Uint16)(INVERTER_EPWM4_DEADTIME_US *
                         ((float)INVERTER_CPU_FREQ_HZ / 1000000.0f) + 0.5f);
    EPWM4_Init(inverter_tbprd);

    EALLOW;
    EPwm4Regs.DBRED = deadTime;
    EPwm4Regs.DBFED = deadTime;
    // Load software-force commands at zero, alongside the compare shadows.
    EPwm4Regs.AQSFRC.bit.RLDCSF = 0;
    EPwm4Regs.AQCSFRC.all = 0;
    // Keep all ADC SOC sources disabled, as required by this project.
    EPwm4Regs.ETSEL.bit.SOCAEN = 0;
    EPwm4Regs.ETSEL.bit.SOCBEN = 0;
    EPwm4Regs.ETSEL.bit.INTEN = 0;
    EDIS;
}

void Inverter_Disable(void)
{
    EALLOW;
    EPwm3Regs.TZFRC.bit.OST = 1;
    EPwm4Regs.TZFRC.bit.OST = 1;
    EDIS;
    Inverter_Running = 0U;
    inverter_auto_start = 0U;
}

/**
 * @brief Release the inverter outputs after 5000 carrier interrupts (100 ms).
 */
void Inverter_BackgroundTask(void)
{
    if ((inverter_auto_start != 0U) &&
        (Inverter_StartupTicks >= INVERTER_AUTO_START_TICKS))
    {
        DINT;
        if (inverter_auto_start != 0U)
        {
            Inverter_Sine.Index = 0U;
            inverter_auto_start = 0U;
            EALLOW;
            EPwm3Regs.TZCLR.bit.OST = 1;
            EPwm4Regs.TZCLR.bit.OST = 1;
            EDIS;
            Inverter_Running = 1U;
        }
        EINT;
    }
}

interrupt void Inverter_EPWM3_ISR(void)
{
    if ((inverter_auto_start != 0U) &&
        (Inverter_StartupTicks < INVERTER_AUTO_START_TICKS))
    {
        Inverter_StartupTicks++;
    }

    if (Inverter_Running != 0U)
    {
        // Latch a running-stage trip; restarting requires explicit reinitialization.
        if ((EPwm3Regs.TZFLG.bit.OST != 0U) || (EPwm4Regs.TZFLG.bit.OST != 0U))
        {
            Inverter_Disable();
        }
        else
        {
            if (Inverter_Sine.Index >= INVERTER_SINE_TABLE_POINTS)
            {
                Inverter_Sine.Index = 0U;
            }
            Inverter_UpdatePWM(Inverter_Sine.SineTable[Inverter_Sine.Index]);
            Inverter_Sine.Index++;
        }
    }

    EPwm3Regs.ETCLR.bit.INT = 1;
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP3;
}

static void Inverter_GenerateSineTable(void)
{
    Uint16 i;
    float rad;
    float value;

    for (i = 0U; i < INVERTER_SINE_TABLE_POINTS; i++)
    {
        rad = 2.0f * 3.14159f * (float)i / (float)INVERTER_SINE_TABLE_POINTS;
        value = Inverter_Sine.ModulationIndex * (float)sin(rad);
#if INVERTER_MODULATION_MODE == INVERTER_MODULATION_UNIPOLAR
        Inverter_Sine.SineTable[i] = value;
#elif INVERTER_MODULATION_MODE == INVERTER_MODULATION_UNIPOLAR_DOUBLE_FREQ
        Inverter_Sine.SineTable[i] = 0.5f + 0.5f * value;
#endif
    }
}

static void Inverter_UpdatePWM(float modulationValue)
{
    Uint16 compare;

#if INVERTER_MODULATION_MODE == INVERTER_MODULATION_UNIPOLAR
    if (modulationValue > INVERTER_MOD_MAX)
    {
        modulationValue = INVERTER_MOD_MAX;
    }
    else if (modulationValue < INVERTER_MOD_MIN)
    {
        modulationValue = INVERTER_MOD_MIN;
    }

    if (modulationValue >= 0.0f)
    {
        compare = (Uint16)((float)inverter_tbprd * modulationValue);
        EPwm3Regs.CMPA.half.CMPA = compare;
        EPwm4Regs.CMPA.half.CMPA = inverter_tbprd + 1U;
        // An out-of-range compare prevents events; explicitly force the static leg.
        EPwm4Regs.AQCSFRC.bit.CSFA = INVERTER_AQ_FORCE_HIGH;
    }
    else
    {
        compare = (Uint16)((float)inverter_tbprd * (1.0f + modulationValue));
        EPwm3Regs.CMPA.half.CMPA = compare;
        EPwm4Regs.CMPA.half.CMPA = 0U;
        EPwm4Regs.AQCSFRC.bit.CSFA = INVERTER_AQ_FORCE_LOW;
    }
#elif INVERTER_MODULATION_MODE == INVERTER_MODULATION_UNIPOLAR_DOUBLE_FREQ
    // The table already contains the 0.5 duty offset; do not add it again.
    if (modulationValue > INVERTER_DUTY_MAX)
    {
        modulationValue = INVERTER_DUTY_MAX;
    }
    else if (modulationValue < INVERTER_DUTY_MIN)
    {
        modulationValue = INVERTER_DUTY_MIN;
    }

    compare = (Uint16)((float)inverter_tbprd * modulationValue);
    EPwm3Regs.CMPA.half.CMPA = compare;
    EPwm4Regs.CMPA.half.CMPA = compare;
#endif
}
