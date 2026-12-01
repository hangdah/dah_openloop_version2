/*
 * inverter.h
 *
 * EPWM3/EPWM4 open-loop inverter configuration and initialization.
 */

#ifndef APP_APP_LIBRARIES_INVERTER_H_
#define APP_APP_LIBRARIES_INVERTER_H_

#include "DSP2833x_Device.h"
#include "epwm.h"

#define INVERTER_CPU_FREQ_HZ       150000000UL
#define INVERTER_PWM_FREQ_HZ       50000UL
#define INVERTER_SINE_FREQ_HZ      50UL
#define INVERTER_SINE_TABLE_POINTS 1000U
#define INVERTER_MODULATION_INDEX  0.78f
#define INVERTER_EPWM3_DEADTIME_US 0.3f
#define INVERTER_EPWM4_DEADTIME_US 5.0f
#define INVERTER_MOD_MAX           0.95f
#define INVERTER_MOD_MIN          -0.95f
#define INVERTER_DUTY_MAX          0.95f
#define INVERTER_DUTY_MIN          0.05f
#define INVERTER_AUTO_START_TICKS  5000U

#if INVERTER_PWM_FREQ_HZ != (INVERTER_SINE_FREQ_HZ * INVERTER_SINE_TABLE_POINTS)
#error Inverter sine table length must match the PWM update and sine frequencies
#endif

typedef struct
{
    volatile Uint16 Index;
    float ModulationIndex;
    float SineTable[INVERTER_SINE_TABLE_POINTS];
} InverterSineValues;

extern InverterSineValues Inverter_Sine;
extern volatile Uint16 Inverter_StartupTicks;
extern volatile Uint16 Inverter_Running;

// Call with TBCLKSYNC disabled; the inverter outputs remain blocked by OST.
void Inverter_Init(void);
void Inverter_Disable(void);
void Inverter_BackgroundTask(void);
interrupt void Inverter_EPWM3_ISR(void);

#endif /* APP_APP_LIBRARIES_INVERTER_H_ */
