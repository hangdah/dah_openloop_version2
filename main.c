/**
 * @file    main.c
 * @brief   三级功率级开环应用入口，分别使用 ePWM1 至 ePWM4。
 * @author  dah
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
