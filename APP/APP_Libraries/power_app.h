/*
 * power_app.h
 *
 * 三级功率级应用接口，以及 ePWM1/ePWM2 开环调参接口。
 */

#ifndef APP_APP_LIBRARIES_POWER_APP_H_
#define APP_APP_LIBRARIES_POWER_APP_H_

// 同时提供 ePWM1/2 句柄以及按通道设置占空比的接口。
#include "epwm_openloop.h"

/* 1：Flash 启动，复制 RAM 函数并调用 InitFlash；0：RAM 启动。
 * 此选择必须与工程的实际链接布局一致。 */
#ifndef POWER_APP_FLASH_ENABLE
#define POWER_APP_FLASH_ENABLE 1
#endif

/**
 * @brief                    初始化系统和三个功率级，并保持输出封锁。
 * @return                   无。
 * @note                     冻结时基后初始化各级；参数和状态由各自的独立句柄管理。
 * @note                     初始 Config 须在调用前设置，本函数不恢复默认参数；结果见各级 State.Initialized。
 */
void PowerApp_Init(void);

/**
 * @brief                    启动已初始化的 ePWM1/2、全局时基和中断。
 * @return                   无。
 * @note                     逆变器由自身等待逻辑解除封锁。
 * @note                     保留现有 TZ1 配置，外部故障输入通路仍需实测。
 */
void PowerApp_Start(void);

/**
 * @brief                    调度 ePWM1/2 在线占空比更新和逆变器延时启动。
 * @return                   无。
 * @note                     在主循环中持续调用，不执行闭环控制或逐点生成 SPWM。
 */
void PowerApp_BackgroundTask(void);

#endif /* APP_APP_LIBRARIES_POWER_APP_H_ */
