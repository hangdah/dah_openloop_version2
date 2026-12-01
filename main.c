/**
 * @file    main.c
 * @brief   Open-loop application entry point for EPWM1 through EPWM4
 * @author  dah
 */

#include "epwm_app.h"

void main(void)
{
    EPWMApp_Init();
    EPWMApp_Start();

    for (;;)
    {
        EPWMApp_BackgroundTask();
    }
}
