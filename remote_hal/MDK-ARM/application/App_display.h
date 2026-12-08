#ifndef __APP_DISPLAY__
#define __APP_DISPLAY__

#include"Inf_OLED.h"
#include"int_SI24R1.h"
#include"App_process_data.h"


#define LINE1_BEGIN 40
#define LINE2_BEGIN 5
#define LINE3_BEGIN 5
#define Y0 0
#define Y1 14
#define Y2 26
/**
 * @brief 初始化显示
 * 
 * 
 * 
 */
void App_Display_init(void);

/**
 * @brief 循环执行刷写屏幕
 * 
 * 
 * 
 */
void App_Display_show(void);

#endif



