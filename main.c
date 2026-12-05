/**
 * @file    main.c
 * @brief   三级功率级开环应用入口，分别使用 ePWM1 至 ePWM4。
 * @author  dah
 */

 /** 
    epwm1A: Boost Low Side Drive
    epwm1B: Boost Gigh Side Drive
    epwm2A: LLC Half Bridge Low Side Drive
    epwm2B: LLC Half Bridge High Side Drive
    epwm3A: HA
    epwm3B: LA
    epwm4A: LB
    epwm4B: HB
 */
#include "power_app.h"

void main(void)
{
    PowerApp_Init();
    PowerApp_Start();

    for (;;)
    {
        PowerApp_BackgroundTask();
    }
}
