/*
 * epwm_app.c
 *
 * System startup, EPWM1/EPWM2 duty control and EPWM3/EPWM4 inverter startup.
 */

#include "epwm_app.h"
#include "epwm.h"
#include "inverter.h"
#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"
#include <stdint.h>
#include <string.h>

#define CPU_FREQ_HZ 150000000.0f

const EPWMOpenLoopConfig EPWM1_Config = {160000.0f, 0.1f};  // {Freq(Hz), Deadtime(us)}
const EPWMOpenLoopConfig EPWM2_Config = {300000.0f, 0.1f};  // {Freq(Hz), Deadtime(us)}

volatile float EPWM1_Duty = 0.5f;
volatile float EPWM2_Duty = 0.5f;

static Uint16 epwm1_tbprd;
static Uint16 epwm2_tbprd;

extern Uint16 RamfuncsLoadStart;
extern Uint16 RamfuncsLoadSize;
extern Uint16 RamfuncsRunStart;

static void MCU_Init(void);
static void Interrupt_Init(void);
static void EPWM1_OpenLoop_Init(void);
static void EPWM2_OpenLoop_Init(void);
static Uint16 DutyToCompare(float duty, Uint16 tbprd, Uint16 *compare);

/**
 * @brief Initialize open-loop stages and the inverter with their time bases stopped.
 */
void EPWMApp_Init(void)
{
    MCU_Init();
    EPWM_TimeBase_Freeze();
    Interrupt_Init();

    EPWM1_OpenLoop_Init();
    EPWM2_OpenLoop_Init();
    Inverter_Init();
}

/**
 * @brief Release EPWM1/2 trips and start time bases plus the inverter update interrupt.
 * @note External TZ1 events retain their hardware shutdown behavior.
 */
void EPWMApp_Start(void)
{
    EALLOW;
    EPwm1Regs.TZCLR.bit.OST = 1;
    EPwm2Regs.TZCLR.bit.OST = 1;
    EDIS;

    EPWM_TimeBase_Start();
    EINT;
    ERTM;
}

/**
 * @brief Apply debugger duty changes without ADC or timer interrupts.
 */
void EPWMApp_BackgroundTask(void)
{
    Uint16 compare;

    Inverter_BackgroundTask();

    // Read debugger commands without writing them back from the polling loop.
    if (DutyToCompare(EPWM1_Duty, epwm1_tbprd, &compare) != 0U)
    {
        EPwm1A_SetCompare(compare);
        EPwm1B_SetCompare(compare);
    }
    if (DutyToCompare(EPWM2_Duty, epwm2_tbprd, &compare) != 0U)
    {
        EPwm2A_SetCompare(compare);
        EPwm2B_SetCompare(compare);
    }
}

/**
 * @brief Set the EPWM1 duty ratio before dead-band insertion.
 * @return 1 for an accepted duty; 0 leaves the hardware compare values unchanged.
 */
Uint16 EPWM1_SetDuty(float duty)
{
    Uint16 compare;

    if (DutyToCompare(duty, epwm1_tbprd, &compare) == 0U)
    {
        return 0U;
    }

    EPwm1A_SetCompare(compare);
    EPwm1B_SetCompare(compare);
    EPWM1_Duty = duty;
    return 1U;
}

/**
 * @brief Set the EPWM2 duty ratio before dead-band insertion.
 * @return 1 for an accepted duty; 0 leaves the hardware compare values unchanged.
 */
Uint16 EPWM2_SetDuty(float duty)
{
    Uint16 compare;

    if (DutyToCompare(duty, epwm2_tbprd, &compare) == 0U)
    {
        return 0U;
    }

    EPwm2A_SetCompare(compare);
    EPwm2B_SetCompare(compare);
    EPWM2_Duty = duty;
    return 1U;
}

static Uint16 DutyToCompare(float duty, Uint16 tbprd, Uint16 *compare)
{
    Uint16 value;

    // Endpoint duties need separate AQ handling; preserve the last valid output.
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

/**
 * @brief Initialize the DSP core and copy Flash functions to RAM.
 */
static void MCU_Init(void)
{
    DINT;
    InitSysCtrl();

#if EPWM_APP_FLASH_ENABLE
    memcpy((uint16_t *)&RamfuncsRunStart,
           (uint16_t *)&RamfuncsLoadStart,
           (unsigned long)&RamfuncsLoadSize);
    InitFlash();
#endif
}

/**
 * @brief Reset the interrupt infrastructure before stage-specific interrupt setup.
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

/**
 * @brief Load the EPWM1 period, fixed duty and dead-band settings.
 */
static void EPWM1_OpenLoop_Init(void)
{
    Uint16 tbprd;
    Uint16 compare;
    Uint16 deadTime;

    tbprd = (Uint16)(CPU_FREQ_HZ / (2.0f * EPWM1_Config.FrequencyHz) + 0.5f);
    compare = (Uint16)((float)tbprd * EPWM1_Duty + 0.5f);
    epwm1_tbprd = tbprd;
    deadTime = (Uint16)(CPU_FREQ_HZ * 0.000001f * EPWM1_Config.DeadTimeUs + 0.5f);

    EPWM1_Init(tbprd);

    EALLOW;
    EPwm1Regs.TZFRC.bit.OST = 1;
    EPwm1Regs.CMPA.half.CMPA = compare;
    EPwm1Regs.CMPB = compare;
    EPwm1Regs.DBRED = deadTime;
    EPwm1Regs.DBFED = deadTime;
    EPwm1Regs.ETSEL.bit.SOCAEN = 0;
    EPwm1Regs.ETSEL.bit.SOCBEN = 0;
    EPwm1Regs.ETSEL.bit.INTEN = 0;
    EDIS;
}

/**
 * @brief Load the EPWM2 period, fixed duty and dead-band settings.
 */
static void EPWM2_OpenLoop_Init(void)
{
    Uint16 tbprd;
    Uint16 compare;
    Uint16 deadTime;

    tbprd = (Uint16)(CPU_FREQ_HZ / (2.0f * EPWM2_Config.FrequencyHz) + 0.5f);
    compare = (Uint16)((float)tbprd * EPWM2_Duty + 0.5f);
    epwm2_tbprd = tbprd;
    deadTime = (Uint16)(CPU_FREQ_HZ * 0.000001f * EPWM2_Config.DeadTimeUs + 0.5f);

    EPWM2_Init(tbprd);

    EALLOW;
    EPwm2Regs.TZFRC.bit.OST = 1;
    EPwm2Regs.CMPA.half.CMPA = compare;
    EPwm2Regs.CMPB = compare;
    EPwm2Regs.DBRED = deadTime;
    EPwm2Regs.DBFED = deadTime;
    EPwm2Regs.ETSEL.bit.SOCAEN = 0;
    EPwm2Regs.ETSEL.bit.SOCBEN = 0;
    EPwm2Regs.ETSEL.bit.INTEN = 0;
    EDIS;
}
