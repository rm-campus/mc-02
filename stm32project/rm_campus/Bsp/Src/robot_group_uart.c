#include "robot_group_uart.h"
#include "usart.h"

enum { ROBOT_GROUP_TX_TIMEOUT_MS = 20U };

static volatile RobotGroupUart_RxByte rx_ring[ROBOT_GROUP_SWITCH_RX_CAPACITY];
static volatile uint8_t rx_head, rx_tail;
static volatile bool rx_fault, capture, turnaround, tx_completed;
static volatile uint32_t tx_completed_ms;

static uint32_t lock(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static bool wait_for_flag(uint32_t flag, uint32_t begin_ms, uint32_t timeout_ms)
{
    while ((flag != UART_FLAG_TC || !tx_completed) && !__HAL_UART_GET_FLAG(&huart7, flag)) {
        if (HAL_GetTick() - begin_ms >= timeout_ms) return false;
    }
    return true;
}

static void release_line(void)
{
    /* 接收方向释放开漏总线。 */
    if (HAL_HalfDuplex_EnableReceiver(&huart7) != HAL_OK)
        CLEAR_BIT(huart7.Instance->CR1, USART_CR1_TE | USART_CR1_RE);
}

static void disable_capture(void)
{
    capture = false;
    CLEAR_BIT(huart7.Instance->CR1, USART_CR1_RXNEIE_RXFNEIE);
    CLEAR_BIT(huart7.Instance->CR3, USART_CR3_EIE);
}

static void fail_capture(void)
{
    /* 本次位置帧放弃，保留静默窗口；下一条显式 PRAD 才重新挂接收。 */
    rx_fault = true;
    disable_capture();
}

static void clear_rx_flags(void)
{
    __HAL_UART_SEND_REQ(&huart7, UART_RXDATA_FLUSH_REQUEST);
    __HAL_UART_CLEAR_FLAG(&huart7, UART_CLEAR_PEF | UART_CLEAR_FEF |
                          UART_CLEAR_NEF | UART_CLEAR_OREF);
}

static void finish_switch_tx(void)
{
    /* 接收中断源已提前开启，TC 后立即切换方向。 */
    MODIFY_REG(huart7.Instance->CR1, USART_CR1_TE | USART_CR1_RE | USART_CR1_TCIE, USART_CR1_RE);
    turnaround = false;
    tx_completed_ms = HAL_GetTick();
    tx_completed = true;
}

void RobotGroupUart_IRQHandler(void)
{
    USART_TypeDef *const uart = huart7.Instance;
    uint32_t flags = uart->ISR;
    if (turnaround && (flags & USART_ISR_TC)) {
        finish_switch_tx();
        flags = uart->ISR;
    }
    if (flags & (USART_ISR_PE | USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE)) {
        __HAL_UART_CLEAR_FLAG(&huart7, UART_CLEAR_PEF | UART_CLEAR_FEF |
                             UART_CLEAR_NEF | UART_CLEAR_OREF);
        if (capture) fail_capture();
    }
    if (flags & USART_ISR_RXNE_RXFNE) {
        const uint8_t value = (uint8_t)READ_REG(uart->RDR);
        if (capture) {
            const uint8_t next = (uint8_t)((rx_head + 1U) % ROBOT_GROUP_SWITCH_RX_CAPACITY);
            if (next == rx_tail) {
                fail_capture();
            } else {
                rx_ring[rx_head].value = value;
                rx_ring[rx_head].at_ms = HAL_GetTick();
                rx_head = next;
            }
        }
    }
}

void RobotGroupUart_Init(void)
{
    HAL_NVIC_DisableIRQ(UART7_IRQn);
    turnaround = tx_completed = rx_fault = false;
    rx_head = rx_tail = 0U;
    CLEAR_BIT(huart7.Instance->CR1, USART_CR1_TCIE);
    disable_capture();
    release_line();
    __HAL_UART_SEND_REQ(&huart7, UART_TXDATA_FLUSH_REQUEST);
    clear_rx_flags();
    HAL_NVIC_ClearPendingIRQ(UART7_IRQn);
    HAL_NVIC_EnableIRQ(UART7_IRQn);
}

static RobotFactoryGroups_TxResult send(const char *frame, uint16_t length, RobotMode mode,
                                       uint32_t generation, bool switch_frame, bool query,
                                       uint32_t deadline_ms, uint32_t *started_ms,
                                       uint32_t *completed_ms)
{
    const uint32_t begin_ms = HAL_GetTick();
    uint32_t timeout_ms = switch_frame ? ROBOT_GROUP_SWITCH_TX_TIMEOUT_MS : ROBOT_GROUP_TX_TIMEOUT_MS;
    if (query) {
        const int32_t remaining = (int32_t)(deadline_ms - begin_ms);
        if (remaining <= 0) return ROBOT_FACTORY_GROUPS_TX_SKIPPED;
        if ((uint32_t)remaining < timeout_ms) timeout_ms = (uint32_t)remaining;
    }
    const uint32_t reset_mask = lock();
    disable_capture();
    tx_completed = rx_fault = false;
    rx_head = rx_tail = 0U;
    __set_PRIMASK(reset_mask);
    RobotFactoryGroups_TxResult result = ROBOT_FACTORY_GROUPS_TX_FAILED;
    if (HAL_HalfDuplex_EnableTransmitter(&huart7) == HAL_OK &&
        wait_for_flag(UART_FLAG_TEACK, begin_ms, timeout_ms) &&
        wait_for_flag(UART_FLAG_TXE, begin_ms, timeout_ms)) {
        /* 只保护最新遥控状态校验和首字节提交。 */
        const uint32_t primask = lock();
        const uint32_t now = HAL_GetTick();
        if (now - begin_ms < timeout_ms) {
            const RobotControlState control = RobotControl_Get(now);
            if (control.ready && control.mode == mode && control.generation == generation) {
                __HAL_UART_CLEAR_FLAG(&huart7, UART_CLEAR_TCF);
                WRITE_REG(huart7.Instance->TDR, (uint8_t)frame[0]);
                *started_ms = now;
                result = ROBOT_FACTORY_GROUPS_TX_UNCERTAIN;
            } else {
                result = ROBOT_FACTORY_GROUPS_TX_SKIPPED;
            }
        }
        __set_PRIMASK(primask);
    }

    if (result == ROBOT_FACTORY_GROUPS_TX_UNCERTAIN) {
        /* 首字节已提交给 UART7；继续发完本帧，等待期间遥控任务可抢占。 */
        uint16_t index = 1U;
        for (; index < length; ++index) {
            if (!wait_for_flag(UART_FLAG_TXE, begin_ms, timeout_ms) ||
                HAL_GetTick() - begin_ms >= timeout_ms) break;
            if (switch_frame && index == length - 1U) {
                const uint32_t primask = lock();
                if (HAL_GetTick() - begin_ms >= timeout_ms) {
                    __set_PRIMASK(primask);
                    break;
                }
                if (query) {
                    clear_rx_flags();
                    capture = true;
                    SET_BIT(huart7.Instance->CR3, USART_CR3_EIE);
                    SET_BIT(huart7.Instance->CR1, USART_CR1_RXNEIE_RXFNEIE);
                }
                turnaround = true;
                __HAL_UART_CLEAR_FLAG(&huart7, UART_CLEAR_TCF);
                WRITE_REG(huart7.Instance->TDR, (uint8_t)frame[index]);
                SET_BIT(huart7.Instance->CR1, USART_CR1_TCIE);
                __set_PRIMASK(primask);
            } else {
                WRITE_REG(huart7.Instance->TDR, (uint8_t)frame[index]);
            }
        }
        const bool saw_tc = index == length && wait_for_flag(UART_FLAG_TC, begin_ms, timeout_ms);
        const uint32_t primask = lock();
        if (saw_tc || tx_completed) {
            if (turnaround) finish_switch_tx();
            result = ROBOT_FACTORY_GROUPS_TX_OK;
        } else {
            turnaround = false;
            CLEAR_BIT(huart7.Instance->CR1, USART_CR1_TCIE);
            disable_capture();
            if (switch_frame) {
                __HAL_UART_SEND_REQ(&huart7, UART_TXDATA_FLUSH_REQUEST);
            } else {
                /* MOVE 超时：中止本地尚未完成的传输，下一组从帧头重新发。
                 * 关闭 UE 会丢弃当前操作，保留波特率和半双工配置。 */
                CLEAR_BIT(huart7.Instance->CR1, USART_CR1_UE);
                MODIFY_REG(huart7.Instance->CR1, USART_CR1_TE, USART_CR1_UE | USART_CR1_RE);
            }
        }
        __set_PRIMASK(primask);
    }
    if (!tx_completed) release_line();
    if (completed_ms) *completed_ms = tx_completed ? tx_completed_ms : HAL_GetTick();
    if (result == ROBOT_FACTORY_GROUPS_TX_FAILED) *started_ms = HAL_GetTick();
    return result;
}

RobotFactoryGroups_TxResult RobotGroupUart_Commit(const char *frame, uint16_t length,
                                                RobotMode mode, uint32_t generation,
                                                uint32_t *started_ms)
{
    if (!frame || !length || !started_ms ||
        (mode != ROBOT_DRIVE && mode != ROBOT_ARM && mode != ROBOT_WRIST))
        return ROBOT_FACTORY_GROUPS_TX_SKIPPED;
    return send(frame, length, mode, generation, false, false, 0U, started_ms, NULL);
}

RobotFactoryGroups_TxResult RobotGroupUart_SendSwitch(const char *frame, uint16_t length,
                                                    const RobotControlState *expected, bool query,
                                                    uint32_t deadline_ms,
                                                    uint32_t *completed_ms)
{
    if (!frame || length != sizeof("#000PRAD!") - 1U || !expected || !expected->ready ||
        expected->mode == ROBOT_WAIT || !completed_ms) return ROBOT_FACTORY_GROUPS_TX_SKIPPED;
    uint32_t started_ms;
    return send(frame, length, expected->mode, expected->generation, true, query,
                deadline_ms, &started_ms, completed_ms);
}

void RobotGroupUart_EndCapture(void)
{
    const uint32_t primask = lock();
    disable_capture();
    __set_PRIMASK(primask);
}

uint8_t RobotGroupUart_ReadSwitch(RobotGroupUart_RxByte *bytes, uint8_t capacity, bool *fault)
{
    const uint32_t primask = lock();
    uint8_t count = 0U;
    while (count < capacity && rx_tail != rx_head) {
        bytes[count++] = rx_ring[rx_tail];
        rx_tail = (uint8_t)((rx_tail + 1U) % ROBOT_GROUP_SWITCH_RX_CAPACITY);
    }
    *fault = rx_fault;
    rx_fault = false;
    __set_PRIMASK(primask);
    return count;
}
