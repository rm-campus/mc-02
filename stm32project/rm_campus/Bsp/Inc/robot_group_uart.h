#ifndef ROBOT_GROUP_UART_H
#define ROBOT_GROUP_UART_H

#include "robot_factory_groups.h"

/* MX_UART7_Init 配置 PE7 和半双工；ServoBusTask 独占发送。 */
void RobotGroupUart_Init(void);
void RobotGroupUart_IRQHandler(void);
RobotFactoryGroups_TxResult RobotGroupUart_Commit(const char *frame, uint16_t length,
                                                RobotMode mode, uint32_t generation,
                                                uint32_t *started_ms);

typedef struct {
    uint8_t value;
    uint32_t at_ms;
} RobotGroupUart_RxByte;

enum { ROBOT_GROUP_SWITCH_TX_TIMEOUT_MS = 3U, ROBOT_GROUP_SWITCH_RX_CAPACITY = 32U };

/* Directed switch transaction. The IRQ hands the line back to the receiver at TC. */
RobotFactoryGroups_TxResult RobotGroupUart_SendSwitch(const char *frame, uint16_t length,
                                                    const RobotControlState *expected, bool query,
                                                    uint32_t deadline_ms,
                                                    uint32_t *completed_ms);
void RobotGroupUart_EndCapture(void);
uint8_t RobotGroupUart_ReadSwitch(RobotGroupUart_RxByte *bytes, uint8_t capacity, bool *fault);

#endif
