#ifndef ROBOT_SERVO_H
#define ROBOT_SERVO_H
#include <stdbool.h>
#include <stdint.h>
#include "robot_control.h"
#include "servo_config.h"
/* 返回当前档位允许控制的总线 ID。 */
bool RobotServo_IdSelected(RobotMode mode, unsigned id);
#if SERVO_ROBOT_GEAR_ISOLATION
/* ServoBusTask 仅在上档收到当代 PRAD 005 回包时记录开爪基准。 */
bool RobotServo_NeedsGripBaseline(void);
void RobotServo_CaptureGripBaseline(uint16_t position);
/* 抛弃指定轴的积分目标；返回失联前是否已接管，供总线任务决定是否发停止。 */
bool RobotServo_ForgetPosition(unsigned slot);
#endif
/* 返回是否正在驱动在线关节，供 ServoBusTask 推迟非必要查询。 */
bool RobotServo_Process(uint32_t now);
/* 总线将要启动发送时再核对一遍，避免被 RcTask 抢占期间发送上一档的排队目标。 */
bool RobotServo_CanTransmit(uint8_t id, uint32_t now);
#endif
