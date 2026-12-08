#ifndef _INT_VL53L1X_H_
#define _INT_VL53L1X_H_

#include "vl53l1_platform.h"
#include "VL53L1X_api.h"
#include "VL53L1X_calibration.h"
#include "FreeRTOS.h"
#include "task.h"

/**
 * @brief 初始化激光测距仪.
 */
void VL53L1X_Init(void);

/**
 * @brief 读取激光测距仪的距离值.
 */
uint16_t int_VL53L1X_GetDistance(void);


#endif
