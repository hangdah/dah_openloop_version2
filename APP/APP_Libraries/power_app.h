/*
 * power_app.h
 *
 * 三级功率级应用接口，以及 ePWM1/ePWM2 开环调参接口。
 */

#ifndef APP_APP_LIBRARIES_POWER_APP_H_
#define APP_APP_LIBRARIES_POWER_APP_H_

/* 同时提供 ePWM1/2 句柄以及按通道设置占空比的接口。 */
#include "epwm_openloop.h"

/* 1：Flash 启动，复制 RAM 函数并调用 InitFlash；0：RAM 启动。
 * 此选择必须与工程的实际链接布局一致。 */
#ifndef POWER_APP_FLASH_ENABLE
#define POWER_APP_FLASH_ENABLE 1
#endif

/* 初始化系统和三个功率级，保持输出封锁。
 * 如需调整初始 Config，应在调用前设置；各级结果见 State.Initialized。 */
void PowerApp_Init(void);
/* 启动已初始化的 ePWM1/2、全局时基及中断，逆变器按等待条件启动。 */
void PowerApp_Start(void);
/* 在主循环中持续调用，更新 ePWM1/2 在线给定并管理逆变器延时启动。
 * 本函数不执行闭环控制，也不逐点生成 SPWM。 */
void PowerApp_BackgroundTask(void);

#endif /* APP_APP_LIBRARIES_POWER_APP_H_ */
