/*
 * epwm_app.h
 *
 * EPWM1 and EPWM2 open-loop application interfaces.
 */

#ifndef APP_APP_LIBRARIES_EPWM_APP_H_
#define APP_APP_LIBRARIES_EPWM_APP_H_

#include "DSP2833x_Device.h"

#ifndef EPWM_APP_FLASH_ENABLE
#define EPWM_APP_FLASH_ENABLE 1
#endif

typedef struct
{
    float FrequencyHz;
    float DeadTimeUs;
} EPWMOpenLoopConfig;

extern const EPWMOpenLoopConfig EPWM1_Config;
extern const EPWMOpenLoopConfig EPWM2_Config;

// Duty ratios are applied by the foreground task; valid values satisfy 0 < duty < 1.
extern volatile float EPWM1_Duty;
extern volatile float EPWM2_Duty;

void EPWMApp_Init(void);
void EPWMApp_Start(void);
void EPWMApp_BackgroundTask(void);
Uint16 EPWM1_SetDuty(float duty);
Uint16 EPWM2_SetDuty(float duty);

#endif /* APP_APP_LIBRARIES_EPWM_APP_H_ */
