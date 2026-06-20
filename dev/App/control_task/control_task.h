#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

#include "leader_robotic_arm.h"

/**
 * @brief 初始化控制任务。
 *
 * 初始化机械臂和默认控制量。
 */
void control_task_init(void);

/**
 * @brief 更新控制任务数据。
 *
 * 周期读取机械臂位置，并通过串口发送控制帧。
 */
void control_task_update(void);

#endif
