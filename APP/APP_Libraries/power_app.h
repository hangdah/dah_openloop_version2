/*
 * power_app.h
 *
 * 三级功率级应用接口，以及 ePWM1/ePWM2 开环调参接口。
 */

#ifndef APP_APP_LIBRARIES_POWER_APP_H_
#define APP_APP_LIBRARIES_POWER_APP_H_

#include "epwm_openloop.h"

#ifndef POWER_APP_FLASH_ENABLE
#define POWER_APP_FLASH_ENABLE 1
#endif

void PowerApp_Init(void);
void PowerApp_Start(void);
void PowerApp_BackgroundTask(void);

#endif /* APP_APP_LIBRARIES_POWER_APP_H_ */
