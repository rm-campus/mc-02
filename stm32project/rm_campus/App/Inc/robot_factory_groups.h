#ifndef ROBOT_FACTORY_GROUPS_H
#define ROBOT_FACTORY_GROUPS_H

#include "robot_control.h"

typedef enum {
    ROBOT_FACTORY_GROUPS_TX_SKIPPED,   /* 遥控状态已变化，尚未发送。 */
    ROBOT_FACTORY_GROUPS_TX_FAILED,    /* UART 准备失败，尚未发送。 */
    ROBOT_FACTORY_GROUPS_TX_OK,        /* 整帧已发送至线路。 */
    ROBOT_FACTORY_GROUPS_TX_UNCERTAIN  /* 已开始发送，整帧是否送达未知。 */
} RobotFactoryGroups_TxResult;

/* 启动首字节前在同一临界区核对档位和代数。返回实际起始 tick，或 UART 准备失败的 tick。 */
typedef RobotFactoryGroups_TxResult (*RobotFactoryGroups_Commit)(
    const char *frame, uint16_t length, RobotMode mode, uint32_t generation, uint32_t *started_ms);

/* 按各轴位置模式计算向内取整的 P 限位，ID 为 001～005。 */
uint16_t RobotFactoryGroups_MinP(unsigned id);
uint16_t RobotFactoryGroups_MaxP(unsigned id);

/* 仅 ServoBusTask 在启动时初始化；初始位置为假定基准，初始化不发送。 */
void RobotFactoryGroups_Reset(void);
/* 夹爪选择了不同的端点：交给状态任务短鸣一次。 */
void RobotFactoryGroups_NotifyGripperTarget(void);
void RobotFactoryGroups_Process(uint32_t now, RobotFactoryGroups_Commit commit);

#endif
