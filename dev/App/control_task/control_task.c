#include "control_task.h"
#include "main.h"
#include "usart.h"
#include <stdint.h>
#include <string.h>

enum
{
    // 串口通讯帧长度。修改 README 中串口帧协议时，需要同步修改该值和 control_send()。
    CONTROL_TX_FRAME_LEN = 29
};

// 底盘控制量。
typedef struct
{
    float vx;    // 前后速度，单位 m/s。
    float vy;    // 左右平移速度，单位 m/s。
    float vw;    // 左右旋转角速度，单位 rad/s。
} ChassisControl;

// 升降台控制量。
typedef struct
{
    int8_t lift;    // 1 为上升，-1 为下降，0 为保持。
} ElevatorControl;

// 控制任务中的机械臂状态变量
static LeaderRoboticArm robotic_arm;

// 控制任务中的底盘控制状态变量
static ChassisControl chassis;

// 控制任务中的升降台控制状态变量
static ElevatorControl elevator;

static uint8_t tx_frame_1[CONTROL_TX_FRAME_LEN];
static uint8_t tx_frame_2[CONTROL_TX_FRAME_LEN];

static void chassis_update(void)
{
    // F103 版本无摇杆输入，底盘控制量固定为停止。
    chassis.vx = 0.0f;
    chassis.vy = 0.0f;
    chassis.vw = 0.0f;
}

static void elevator_update(void)
{
    // F103 版本无按钮输入，升降台控制量固定为保持。
    elevator.lift = 0;
}

static void control_send(void)
{
    memset(tx_frame_1, 0, sizeof(tx_frame_1));
    memset(tx_frame_2, 0, sizeof(tx_frame_2));

    tx_frame_1[0] = 0xAA;
    memcpy(tx_frame_1 + 1, robotic_arm.pos, sizeof(robotic_arm.pos));
    tx_frame_1[28] = 0x55;

    tx_frame_2[0] = 0xBB;
    memcpy(tx_frame_2 + 1, &robotic_arm.pos[5], sizeof(robotic_arm.pos[5]));
    memcpy(tx_frame_2 + 5, &chassis.vx, sizeof(chassis.vx));
    memcpy(tx_frame_2 + 9, &chassis.vy, sizeof(chassis.vy));
    memcpy(tx_frame_2 + 13, &chassis.vw, sizeof(chassis.vw));
    memcpy(tx_frame_2 + 17, &elevator.lift, sizeof(elevator.lift));
    tx_frame_2[28] = 0x55;

    HAL_UART_Transmit(&huart1, tx_frame_1, sizeof(tx_frame_1), 10);
    HAL_UART_Transmit(&huart1, tx_frame_2, sizeof(tx_frame_2), 10);
}

void control_task_init(void)
{
    // 等待舵机上电启动。
    HAL_Delay(500);
    leader_robotic_arm_init(&robotic_arm);

    chassis.vx = 0.0f;
    chassis.vy = 0.0f;
    chassis.vw = 0.0f;
    elevator.lift = 0;

    HAL_Delay(500);
}

/**
 * @brief 更新控制任务数据。
 *
 * 周期读取机械臂位置，并通过串口发送控制帧。
 */
void control_task_update(void)
{
    leader_robotic_arm_get_pos(&robotic_arm);
    chassis_update();
    elevator_update();
    control_send();
}
