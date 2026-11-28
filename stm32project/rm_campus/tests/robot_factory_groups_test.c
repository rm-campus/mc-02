#include "robot_group_uart.h"
#include "servo_config.h"
#include "cmsis_os2.h"
#include "usart.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define AXIS(id) (1U << ((id) - 1U))
#define MIDDLE_AXES (AXIS(2) | AXIS(3))
#define LOWER_AXES (AXIS(1) | AXIS(4) | AXIS(5))
#define FULL_STICK 660
#define FIRST_MOVE_LIMIT_MS 40U
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))

typedef enum { MOVE, STOP, QUERY } Kind;
typedef struct {
    char bytes[64];
    unsigned length, axes, pulse[5], id;
    uint32_t start_ms, last_byte_ms, tc_ms, rx_end_ms;
    RobotMode mode;
    Kind kind;
    bool complete, tc, rx_closed, rx_fault;
} Frame;
typedef struct {
    const char *bytes;
    unsigned delay_ms;
    uint32_t error;
} Reply;
typedef struct {
    Reply reply;
    uint32_t at_ms;
} PendingReply;

static USART_TypeDef uart7 = {.CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE, .ISR = UART_FLAG_TC};
UART_HandleTypeDef huart7 = {.Instance = &uart7};
UART_HandleTypeDef huart5;
static SCB_Type scb;
SCB_Type *SCB = &scb;
static uint8_t *sbus_dma;
static unsigned dma_size, dma_pos;
static struct {
    int l_v, l_h, r_v, r_h, gear;
    uint8_t flags;
} rc;
static uint32_t tick = 1000U, irq_mask, last_sbus_ms;
static unsigned critical_depth, tx_flushes, tx_aborts, stalled_reads, cut_after, tx_attempts, tc_delay_ms;
static unsigned received_bytes, uart_errors;
static bool irq_enabled, hold_txe, hal_busy, preempt_before_start, preempt_after_start;
static Frame frames[768], *transmitting;
static unsigned frame_count;
static Reply answers[5][3];
static unsigned queries[5];
static PendingReply pending[12];
static bool stop_ack;
static const float spans[] = ROBOT_GROUP_SPAN_DEG_BY_ID;

static unsigned channel_raw(int stick)
{
    const int scale = stick < 0 ? 784 : 783;
    const int distance = (abs(stick) * scale + FULL_STICK / 2) / FULL_STICK;
    return (unsigned)(1024 + (stick < 0 ? -distance : distance));
}

static void publish(void)
{
    unsigned channels[16];
    for (unsigned i = 0; i < ARRAY_SIZE(channels); ++i) channels[i] = 1024U;
    channels[0] = channel_raw(rc.r_h);
    channels[1] = channel_raw(rc.l_v);
    channels[2] = channel_raw(rc.r_v);
    channels[3] = channel_raw(rc.l_h);
    channels[8] = rc.gear == ROBOT_SWITCH_UP ? 240U : (rc.gear == ROBOT_SWITCH_DOWN ? 1807U : 1024U);
    uint8_t bytes[25] = {0x0FU};
    bytes[23] = rc.flags;
    for (unsigned i = 0; i < ARRAY_SIZE(channels); ++i)
        for (unsigned b = 0; b < 11U; ++b)
            if (channels[i] & (1U << b)) bytes[1U + (i * 11U + b) / 8U] |= 1U << ((i * 11U + b) % 8U);
    for (unsigned i = 0; i < ARRAY_SIZE(bytes); ++i) {
        sbus_dma[dma_pos++] = bytes[i];
        if (dma_pos == dma_size / 2U || dma_pos == dma_size)
            HAL_UARTEx_RxEventCallback(&huart5, (uint16_t)dma_pos);
        if (dma_pos == dma_size) dma_pos = 0U;
    }
    HAL_UARTEx_RxEventCallback(&huart5, (uint16_t)(dma_pos ? dma_pos : dma_size));
    assert(Fxi6x_Update() == (rc.flags == 0U));
    last_sbus_ms = tick;
}

uint32_t HAL_GetTick(void) { return tick; }
uint32_t __get_PRIMASK(void) { return irq_mask; }
void __disable_irq(void) { irq_mask = 1U; }
void __set_PRIMASK(uint32_t value) { irq_mask = value; }
void test_enter(void) { ++critical_depth; }
void test_exit(void) { assert(critical_depth); --critical_depth; }

osThreadId_t osThreadGetId(void) { return &huart5; }

uint32_t osThreadFlagsSet(osThreadId_t id, uint32_t flags)
{
    assert(id == &huart5 && flags == FXI6X_RX_FLAG);
    return flags;
}

HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart)
{
    assert(uart == &huart5);
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart, uint8_t *data, uint16_t length)
{
    assert(uart == &huart5);
    sbus_dma = data;
    dma_size = length;
    dma_pos = 0U;
    return HAL_OK;
}

void SCB_CleanInvalidateDCache_by_Addr(uint32_t *addr, int32_t length) { (void)addr; (void)length; }
void SCB_InvalidateDCache_by_Addr(uint32_t *addr, int32_t length) { (void)addr; (void)length; }

void HAL_NVIC_DisableIRQ(int irq)
{
    assert(irq == UART7_IRQn);
    irq_enabled = false;
}

void HAL_NVIC_EnableIRQ(int irq)
{
    assert(irq == UART7_IRQn);
    irq_enabled = true;
}

void HAL_NVIC_ClearPendingIRQ(int irq)
{
    assert(irq == UART7_IRQn);
}

HAL_StatusTypeDef HAL_HalfDuplex_EnableReceiver(UART_HandleTypeDef *uart)
{
    assert(uart == &huart7);
    uart7.CR1 = (uart7.CR1 & ~USART_CR1_TE) | USART_CR1_RE;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_HalfDuplex_EnableTransmitter(UART_HandleTypeDef *uart)
{
    assert(uart == &huart7);
    assert((uart7.CR1 & (USART_CR1_TE | USART_CR1_RE)) == USART_CR1_RE);
    ++tx_attempts;
    transmitting = NULL;
    if (hal_busy) return HAL_BUSY;
    uart7.CR1 = (uart7.CR1 & ~USART_CR1_RE) | USART_CR1_TE;
    return HAL_OK;
}

void fixture_uart_clear_bit(uint32_t *reg, uint32_t bits)
{
    if (reg == &uart7.CR1 && (*reg & bits & USART_CR1_UE)) {
        assert(transmitting && transmitting->kind == MOVE && !transmitting->tc);
        ++tx_aborts;
        uart7.ISR = 0U;
    }
    if (reg == &uart7.CR1 && (*reg & bits & USART_CR1_RXNEIE_RXFNEIE)) {
        assert(transmitting && transmitting->kind == QUERY && !transmitting->rx_closed);
        transmitting->rx_closed = true;
        transmitting->rx_end_ms = tick;
    }
    *reg &= ~bits;
}

uint32_t fixture_uart_read(uint32_t *reg)
{
    if (reg == &uart7.RDR) {
        assert(uart7.ISR & USART_ISR_RXNE_RXFNE);
        ++received_bytes;
        uart7.ISR &= ~USART_ISR_RXNE_RXFNE;
    }
    return *reg;
}

void fixture_uart_request(UART_HandleTypeDef *uart, uint32_t request)
{
    assert(uart == &huart7);
    if (request == UART_TXDATA_FLUSH_REQUEST) ++tx_flushes;
    else {
        assert(request == UART_RXDATA_FLUSH_REQUEST);
        uart7.ISR &= ~USART_ISR_RXNE_RXFNE;
    }
}

void fixture_uart_clear(UART_HandleTypeDef *uart, uint32_t flag)
{
    assert(uart == &huart7);
    uart7.ISR &= ~flag;
}

static void pend_reply(Reply reply)
{
    if (!reply.bytes && !reply.error) return;
    for (unsigned i = 0; i < ARRAY_SIZE(pending); ++i) {
        if (!pending[i].reply.bytes && !pending[i].reply.error) {
            pending[i] = (PendingReply){.reply = reply, .at_ms = tick + reply.delay_ms};
            return;
        }
    }
    assert(false);
}

static void deliver_replies(void)
{
    assert(!irq_mask);
    for (unsigned i = 0; i < ARRAY_SIZE(pending); ++i) {
        PendingReply *event = &pending[i];
        if ((int32_t)(tick - event->at_ms) < 0) continue;
        if (event->reply.error && (uart7.CR1 & USART_CR1_RE)) {
            uart7.ISR |= event->reply.error;
            ++uart_errors;
            if (irq_enabled && (uart7.CR3 & USART_CR3_EIE)) {
                assert(transmitting && transmitting->kind == QUERY);
                transmitting->rx_fault = true;
                RobotGroupUart_IRQHandler();
            }
        }
        for (const char *p = event->reply.bytes; p && *p; ++p) {
            if (!(uart7.CR1 & USART_CR1_RE)) continue;
            if (uart7.ISR & USART_ISR_RXNE_RXFNE) uart7.ISR |= USART_ISR_ORE;
            uart7.RDR = (uint8_t)*p;
            uart7.ISR |= USART_ISR_RXNE_RXFNE;
            if (irq_enabled && (uart7.CR1 & USART_CR1_RXNEIE_RXFNEIE))
                RobotGroupUart_IRQHandler();
        }
        event->reply = (Reply){0};
    }
}

static void complete_transfer(void)
{
    Frame *frame = transmitting;
    frame->tc = true;
    frame->tc_ms = tick;
    if (frame->kind == QUERY) {
        const unsigned axis = frame->id - 1U;
        const unsigned attempt = queries[axis]++;
        if (attempt < ARRAY_SIZE(answers[axis])) pend_reply(answers[axis][attempt]);
    } else if (frame->kind == STOP && stop_ack) {
        pend_reply((Reply){.bytes = "#OK!\r\n"});
    }
    uart7.ISR |= UART_FLAG_TC;
    if (irq_enabled && !irq_mask && (uart7.CR1 & USART_CR1_TCIE)) {
        RobotGroupUart_IRQHandler();
        assert(!(uart7.CR1 & USART_CR1_TE) && (uart7.CR1 & USART_CR1_RE));
        deliver_replies(); /* A servo may begin its reply in the same millisecond as TC. */
    }
}

uint32_t fixture_uart_flag(UART_HandleTypeDef *uart, uint32_t flag)
{
    assert(uart == &huart7);
    if (flag == UART_FLAG_TC) {
        if (!transmitting || !transmitting->complete) return uart7.ISR & UART_FLAG_TC;
        const unsigned delay = transmitting->kind == MOVE ? tc_delay_ms : 1U;
        if (!transmitting->tc && tick - transmitting->last_byte_ms >= delay)
            complete_transfer();
        if (!transmitting->tc) ++tick;
        return transmitting->tc;
    }
    if (flag != UART_FLAG_TEACK && flag != UART_FLAG_TXE) return uart7.ISR & flag;
    assert((uart7.CR1 & (USART_CR1_TE | USART_CR1_RE)) == USART_CR1_TE);
    if (flag == UART_FLAG_TEACK) return 1U;
    if (hold_txe || (cut_after && transmitting && transmitting->length >= cut_after)) {
        assert(!irq_mask);
        ++stalled_reads;
        ++tick;
        return 0U;
    }
    if (preempt_before_start ||
        (preempt_after_start && transmitting && transmitting->length == 1U)) {
        assert(!irq_mask && !critical_depth);
        if (preempt_before_start) rc.gear = ROBOT_SWITCH_UP;
        else rc.flags = 0x08U;
        preempt_before_start = preempt_after_start = false;
        publish();
        assert(RobotControl_Get(tick).mode == ROBOT_WAIT);
    }
    return 1U;
}

static unsigned axis_id(const char *command)
{
    assert(memcmp(command, "#00", 3U) == 0 && command[3] >= '1' && command[3] <= '5');
    return (unsigned)(command[3] - '0');
}

static unsigned angular_travel(unsigned id, unsigned degrees)
{
    return (unsigned)((float)degrees * 2000.0f / spans[id - 1U]);
}

static unsigned hard_travel(unsigned id) { return angular_travel(id, 90U); }

static void parse_move(Frame *frame)
{
    assert(frame->length >= 22U);
    assert(memcmp(frame->bytes, "{G0000", 6U) == 0);
    assert((frame->length - 7U) % 15U == 0U);
    assert(frame->mode == ROBOT_ARM || frame->mode == ROBOT_WRIST);
    const unsigned allowed = frame->mode == ROBOT_ARM ? MIDDLE_AXES : LOWER_AXES;
    unsigned prior_id = 0U;
    for (unsigned offset = 6U; offset < frame->length - 1U; offset += 15U) {
        const char *move = frame->bytes + offset;
        const unsigned id = axis_id(move);
        assert(id > prior_id && (allowed & AXIS(id)));
        assert(move[4] == 'P' && memcmp(move + 9U, "T0040!", 6U) == 0);
        unsigned pulse = 0U;
        for (unsigned i = 5U; i <= 8U; ++i) {
            assert(move[i] >= '0' && move[i] <= '9');
            pulse = 10U * pulse + (unsigned)(move[i] - '0');
        }
        assert(pulse >= 1500U - hard_travel(id) && pulse <= 1500U + hard_travel(id));
        frame->pulse[id - 1U] = pulse;
        frame->axes |= AXIS(id);
        prior_id = id;
    }
}

void fixture_uart_write(uint32_t *reg, uint32_t value)
{
    if (reg != &uart7.TDR) {
        *reg = value;
        return;
    }
    assert(value <= 127U && !critical_depth);
    assert((uart7.CR1 & (USART_CR1_UE | USART_CR1_TE | USART_CR1_RE)) ==
           (USART_CR1_UE | USART_CR1_TE));
    if (!transmitting) {
        assert((value == '{' || value == '#') && irq_mask);
        const RobotControlState control = RobotControl_Get(tick);
        assert(control.ready && control.mode != ROBOT_WAIT);
        assert(frame_count < ARRAY_SIZE(frames));
        transmitting = &frames[frame_count++];
        *transmitting = (Frame){.start_ms = tick, .mode = control.mode, .kind = value == '{' ? MOVE : STOP};
    }
    Frame *frame = transmitting;
    assert(frame->length < sizeof(frame->bytes) && !frame->complete);
    frame->bytes[frame->length++] = (char)value;
    uart7.TDR = value;
    if (frame->kind == MOVE && value == '}') {
        assert(!irq_mask);
        frame->complete = true;
        parse_move(frame);
    } else if (frame->kind != MOVE && value == '!') {
        assert(frame->length == 9U);
        frame->id = axis_id(frame->bytes);
        if (memcmp(frame->bytes + 4, "PRAD!", 5U) == 0) frame->kind = QUERY;
        else assert(memcmp(frame->bytes + 4, "PDST!", 5U) == 0);
        frame->complete = true;
    }
    if (frame->complete) frame->last_byte_ms = tick;
}

static void step(bool feed_rc)
{
    if (feed_rc && tick - last_sbus_ms >= 10U) publish();
    deliver_replies();
    RobotFactoryGroups_Process(tick, RobotGroupUart_Commit);
    assert(!irq_mask && !critical_depth);
    assert((uart7.CR1 & (USART_CR1_UE | USART_CR1_TE | USART_CR1_RE)) ==
           (USART_CR1_UE | USART_CR1_RE));
    ++tick;
}

static void run(unsigned duration_ms, bool feed_rc)
{
    const uint32_t start = tick;
    while (tick - start < duration_ms) step(feed_rc);
}

static void pause_controller_until(uint32_t deadline)
{
    while ((int32_t)(tick - deadline) < 0) {
        if (tick - last_sbus_ms >= 10U) publish();
        deliver_replies();
        ++tick;
    }
}

static void gear(int position)
{
    rc.gear = position;
    publish();
}

static void sticks(int l_v, int l_h, int ch1)
{
    rc.l_v = l_v;
    rc.l_h = l_h;
    rc.r_h = ch1;
    publish();
}

static const Frame *last_move(unsigned id)
{
    for (unsigned i = frame_count; i > 0U; --i) {
        const Frame *frame = &frames[i - 1U];
        if (frame->kind == MOVE && frame->tc && (frame->axes & AXIS(id))) return frame;
    }
    assert(false);
    return NULL;
}

static unsigned pulse(unsigned id) { return last_move(id)->pulse[id - 1U]; }

static unsigned count_kind(unsigned start, Kind kind)
{
    unsigned count = 0U;
    for (unsigned i = start; i < frame_count; ++i) count += frames[i].kind == kind;
    return count;
}

static unsigned stop_set(unsigned start, unsigned end)
{
    unsigned result = 0;
    for (unsigned i = start; i < end; ++i) {
        if (frames[i].kind != STOP) continue;
        assert(frames[i].tc && !(result & AXIS(frames[i].id)));
        result |= AXIS(frames[i].id);
    }
    return result;
}

static uint32_t wait_for_mode(RobotMode mode)
{
    assert(RobotControl_Get(tick).mode == ROBOT_WAIT);
    const uint32_t start = tick;
    uint32_t now;
    do {
        now = tick;
        step(true);
        assert(tick - start <= ROBOT_LINK_MIN_MS + ROBOT_SWITCH_STABLE_MS + 10U);
    } while (RobotControl_Get(tick).mode != mode);
    return now;
}

static void near(unsigned actual, unsigned expected, unsigned tolerance)
{
    if ((unsigned)abs((int)actual - (int)expected) > tolerance) {
        fprintf(stderr, "time=%u ms actual P%u, expected P%u +/- %u\n",
                (unsigned)tick, actual, expected, tolerance);
        abort();
    }
}

static void check_max_rate(const Frame *before, const Frame *after, unsigned id)
{
    assert((before->axes & AXIS(id)) && (after->axes & AXIS(id)));
    const float delta = (float)abs((int)after->pulse[id - 1U] - (int)before->pulse[id - 1U]);
    const uint32_t elapsed = after->start_ms - before->start_ms;
    assert(elapsed >= 40U && delta <= 0.030f * 2000.0f * elapsed / spans[id - 1U] + 1.0f);
}

static void check_motion(unsigned start, unsigned axes, unsigned increasing)
{
    assert(frame_count > start);
    for (unsigned i = start; i < frame_count; ++i) {
        const Frame *frame = &frames[i];
        assert(frame->tc && frame->kind == MOVE && frame->axes == axes);
        if (i == start) continue;
        const Frame *prior = &frames[i - 1U];
        for (unsigned id = 1U; id <= 5U; ++id) {
            if (!(axes & AXIS(id))) continue;
            check_max_rate(prior, frame, id);
            assert((increasing & AXIS(id)) ? frame->pulse[id - 1U] > prior->pulse[id - 1U] :
                                             frame->pulse[id - 1U] < prior->pulse[id - 1U]);
        }
    }
}

static void boot_gear(int position)
{
    gear(position);
    run(210U, true);
    assert(frame_count == 0U && RobotControl_Get(tick).ready);
}

static unsigned grip_closed(void)
{
    const unsigned configured = ROBOT_GRIPPER_CLOSED_P;
    const unsigned travel = hard_travel(5U);
    if (configured > 1500U + travel) return 1500U + travel;
    if (configured < 1500U - travel) return 1500U - travel;
    return configured;
}

static const Frame *expect_initial_step(unsigned start, unsigned axes, const unsigned seed[5], unsigned increasing)
{
    const Frame *first = NULL;
    for (unsigned i = start; i < frame_count; ++i) {
        if (frames[i].kind == MOVE) {
            first = &frames[i];
            break;
        }
    }
    if (!first || !first->tc || first->axes != axes) {
        fprintf(stderr, "Expected first move axes=%u from frame %u, observed axes=%u (%u frames, t=%u)\n",
                axes, start, first ? first->axes : 0U, frame_count, (unsigned)tick);
        abort();
    }
    for (unsigned id = 1; id <= 5U; ++id) {
        if (!(axes & AXIS(id))) continue;
        const unsigned actual = first->pulse[id - 1U];
        const int delta = (int)actual - (int)seed[id - 1U];
        assert((increasing & AXIS(id)) ? delta > 0 : delta < 0);
        assert((unsigned)abs(delta) <= (unsigned)(0.6f * 2000.0f / spans[id - 1U] + 1.0f));
    }
    return first;
}

static const Frame *expect_center_step(unsigned start, unsigned axes, unsigned increasing)
{
    const unsigned center[5] = {1500U, 1500U, 1500U, 1500U, 1500U};
    return expect_initial_step(start, axes, center, increasing);
}

static void check_first_move_time(const Frame *first, uint32_t ready_ms)
{
    assert(first->start_ms - ready_ms <= FIRST_MOVE_LIMIT_MS);
}

static void integrate_between_moves(const Frame *prior)
{
    const uint32_t update_ms = prior->start_ms + SERVO_RC_PERIOD_MS;
    const unsigned before = frame_count;
    while ((int32_t)(tick - update_ms) <= 0) step(true);
    assert(tick - prior->start_ms <= SERVO_MOVE_INTERVAL_MS && frame_count == before);
}

static void test_continuous(void)
{
    const bool grip_increases = grip_closed() > 1500U;
    const unsigned closing_axes = grip_increases ? AXIS(5) : 0U;
    rc.r_h = FULL_STICK;
    boot_gear(ROBOT_SWITCH_MIDDLE);
    sticks(FULL_STICK, -FULL_STICK, 0);
    run(1600U, true);
    expect_center_step(0U, MIDDLE_AXES, AXIS(3));
    check_motion(0U, MIDDLE_AXES, AXIS(3));
    near(pulse(2U), 1500U - angular_travel(2U, 48U), angular_travel(2U, 2U));
    near(pulse(3U), 1500U + angular_travel(3U, 48U), angular_travel(3U, 2U));

    const unsigned reversal = frame_count;
    sticks(-FULL_STICK, FULL_STICK, 0);
    run(1600U, true);
    check_motion(reversal - 1U, MIDDLE_AXES, AXIS(2));
    near(pulse(2U), 1500U, angular_travel(2U, 2U));
    near(pulse(3U), 1500U, angular_travel(3U, 2U));

    const unsigned before_switch = frame_count;
    sticks(0, 0, 0);
    gear(ROBOT_SWITCH_DOWN);
    run(220U, true);
    assert(frame_count == before_switch + 2U);
    assert(stop_set(before_switch, frame_count) == MIDDLE_AXES);
    const unsigned start = frame_count;
    sticks(-FULL_STICK, FULL_STICK, FULL_STICK);
    run(1600U, true);
    expect_center_step(start, LOWER_AXES, AXIS(4) | closing_axes);
    check_motion(start, LOWER_AXES, AXIS(4) | closing_axes);
    near(pulse(1U), 1500U - angular_travel(1U, 48U), angular_travel(1U, 2U));
    near(pulse(4U), 1500U + angular_travel(4U, 48U), angular_travel(4U, 2U));
    const unsigned grip_travel = angular_travel(5U, 48U);
    near(pulse(5U), grip_increases ? 1500U + grip_travel : 1500U - grip_travel,
         angular_travel(5U, 2U));

    const unsigned lower_reversal = frame_count;
    sticks(FULL_STICK, -FULL_STICK, -FULL_STICK);
    run(1100U, true);
    check_motion(lower_reversal - 1U, LOWER_AXES, AXIS(1) | (AXIS(5) ^ closing_axes));
    assert(pulse(1U) > 1500U - angular_travel(1U, 20U));
    assert(pulse(4U) < 1500U + angular_travel(4U, 20U));
}

static void test_direct_entry(void)
{
    rc.l_h = FULL_STICK;
    rc.l_v = -FULL_STICK;
    gear(ROBOT_SWITCH_MIDDLE);
    const uint32_t stable_ms = wait_for_mode(ROBOT_ARM);
    run(80U, true);
    const Frame *first = expect_center_step(0U, MIDDLE_AXES, AXIS(2));
    check_first_move_time(first, stable_ms);
    check_motion(0U, MIDDLE_AXES, AXIS(2));

    const unsigned reversal = frame_count;
    sticks(FULL_STICK, -FULL_STICK, 0);
    run(1800U, true);
    check_motion(reversal - 1U, MIDDLE_AXES, AXIS(3));
    assert(pulse(2U) < 1500U - angular_travel(2U, 45U));
    assert(pulse(3U) > 1500U + angular_travel(3U, 45U));

    const unsigned before_center = pulse(2U);
    sticks(0, 0, 0);
    run(20U, true);
    sticks(0, FULL_STICK, 0);
    run(80U, true);
    assert(pulse(2U) > before_center);
}

static void test_cadence(void)
{
    boot_gear(ROBOT_SWITCH_MIDDLE);
    sticks(FULL_STICK, 0, 0);
    run(31U, true);
    assert(frame_count == 1U);
    expect_center_step(0U, AXIS(3), AXIS(3));
    const uint32_t first_ms = frames[0].start_ms;
    pause_controller_until(first_ms + 39U);
    step(true);
    assert(frame_count == 1U);
    pause_controller_until(first_ms + 50U);
    step(true);
    assert(frame_count == 2U);
    check_max_rate(&frames[0], &frames[1], 3U);

    pause_controller_until(first_ms + 150U);
    step(true);
    assert(frame_count == 3U);
    expect_initial_step(2U, AXIS(3), frames[1].pulse, AXIS(3));
}

static void test_limits(void)
{
    boot_gear(ROBOT_SWITCH_MIDDLE);
    sticks(FULL_STICK, FULL_STICK, 0);
    run(3200U, true);
    near(pulse(2U), 1500U + hard_travel(2U), 0U);
    near(pulse(3U), 1500U + hard_travel(3U), 0U);
    const unsigned upper_stop = frame_count;
    run(160U, true);
    assert(frame_count == upper_stop);
    sticks(-FULL_STICK, -FULL_STICK, 0);
    run(6300U, true);
    near(pulse(2U), 1500U - hard_travel(2U), 0U);
    near(pulse(3U), 1500U - hard_travel(3U), 0U);

    sticks(0, 0, 0);
    gear(ROBOT_SWITCH_DOWN);
    run(220U, true);
    sticks(FULL_STICK, FULL_STICK, FULL_STICK);
    run(3200U, true);
    near(pulse(1U), 1500U + hard_travel(1U), 0U);
    near(pulse(4U), 1500U + hard_travel(4U), 0U);
    near(pulse(5U), grip_closed(), 0U);
    const unsigned closed_stop = frame_count;
    run(160U, true);
    assert(frame_count == closed_stop);
    sticks(-FULL_STICK, -FULL_STICK, -FULL_STICK);
    run(6300U, true);
    near(pulse(1U), 1500U - hard_travel(1U), 0U);
    near(pulse(4U), 1500U - hard_travel(4U), 0U);
    near(pulse(5U), 1500U, 0U);
}

static void test_gripper(void)
{
    const unsigned closing_axes = grip_closed() > 1500U ? AXIS(5) : 0U;
    const unsigned opening_axes = AXIS(5) ^ closing_axes;
    rc.r_h = FULL_STICK;
    rc.r_v = -FULL_STICK;
    gear(ROBOT_SWITCH_DOWN);
    const uint32_t entered_ms = wait_for_mode(ROBOT_WRIST);
    run(580U, true);
    const Frame *first = expect_center_step(0U, AXIS(5), closing_axes);
    check_first_move_time(first, entered_ms);
    check_motion(0U, AXIS(5), closing_axes);
    assert(pulse(5U) != 1500U && pulse(5U) != grip_closed());

    integrate_between_moves(last_move(5U));
    const unsigned held = frame_count;
    const unsigned held_pulse = pulse(5U);
    sticks(0, 0, 0);
    run(150U, true);
    rc.r_v = FULL_STICK;
    publish();
    run(150U, true);
    assert(frame_count == held && pulse(5U) == held_pulse);

    /* The smallest decoded CH1 deflection can move one pulse in either direction. */
    for (int stick = 1; stick >= -1; stick -= 2) {
        const unsigned before = frame_count;
        const unsigned previous_pulse = pulse(5U);
        const unsigned increasing = stick > 0 ? closing_axes : opening_axes;
        const uint32_t small_start_ms = tick;
        sticks(0, 0, stick);
        assert(RobotControl_Get(tick).rc.rocker_r_h == stick);
        while (frame_count == before && tick - small_start_ms < 3500U) step(true);
        assert(frame_count == before + 1U);
        check_motion(before - 1U, AXIS(5), increasing);
        near(pulse(5U), increasing ? previous_pulse + 1U : previous_pulse - 1U, 0U);
    }

    const unsigned reversal = frame_count;
    sticks(0, 0, -FULL_STICK);
    run(300U, true);
    check_motion(reversal - 1U, AXIS(5), opening_axes);
    assert(pulse(5U) != 1500U);

    const unsigned before_exit = frame_count;
    gear(ROBOT_SWITCH_UP);
    run(170U, true);
    assert(frame_count == before_exit + 3U && stop_set(before_exit, frame_count) == LOWER_AXES);

    const unsigned offset = angular_travel(5U, 22U);
    const unsigned measured = closing_axes ? 1500U + offset : 1500U - offset;
    const unsigned seed[5] = {1500U, 0U, 0U, 1500U, measured};
    char reply[sizeof("#005P0000!")];
    assert(snprintf(reply, sizeof(reply), "#005P%04u!", measured) == (int)sizeof(reply) - 1);
    for (unsigned attempt = 0U; attempt < 2U; ++attempt) {
        answers[0][attempt] = (Reply){.bytes = "#001P1500!"};
        answers[3][attempt] = (Reply){.bytes = "#004P1500!"};
        answers[4][attempt] = (Reply){.bytes = reply};
    }

    const unsigned reentry = frame_count;
    sticks(0, 0, FULL_STICK);
    gear(ROBOT_SWITCH_DOWN);
    run(150U, true);
    assert(queries[4] == 1U && count_kind(reentry, QUERY) == 3U);
    first = expect_initial_step(reentry, AXIS(5), seed, closing_axes);
    assert(first == &frames[reentry + 3U]);
    check_first_move_time(first, frames[reentry + 2U].rx_end_ms);

    const unsigned before_loss = frame_count;
    rc.flags = 0x08U;
    publish();
    run(110U, true);
    assert(frame_count == before_loss && !RobotControl_Get(tick).ready);
    rc.flags = 0U;
    sticks(0, 0, -FULL_STICK);
    run(160U, true);
    assert(RobotControl_Get(tick).mode == ROBOT_WRIST && queries[4] == 2U);
    assert(count_kind(before_loss, STOP) == 0U && count_kind(before_loss, QUERY) == 3U);
    first = expect_initial_step(before_loss, AXIS(5), seed, opening_axes);
    check_first_move_time(first, frames[before_loss + 2U].rx_end_ms);
}

static void test_gripper_outside(void)
{
    const bool closing_increases = grip_closed() > 1500U;
    const unsigned offset = angular_travel(5U, 8U);
    for (unsigned side = 0U; side < 2U; ++side) {
        const bool beyond_closed = side != 0U;
        const unsigned endpoint = beyond_closed ? grip_closed() : 1500U;
        const bool outside_increases = beyond_closed == closing_increases;
        const unsigned outside = outside_increases ? endpoint + offset : endpoint - offset;
        /* Some configured closed endpoints coincide with the electronic limit. */
        if (outside < 1500U - hard_travel(5U) || outside > 1500U + hard_travel(5U)) continue;
        if (!side) boot_gear(ROBOT_SWITCH_DOWN);

        const unsigned before_exit = frame_count;
        gear(ROBOT_SWITCH_UP);
        run(170U, true);
        assert(frame_count == before_exit + 3U && stop_set(before_exit, frame_count) == LOWER_AXES);

        char reply[sizeof("#005P0000!")];
        assert(snprintf(reply, sizeof(reply), "#005P%04u!", outside) == (int)sizeof(reply) - 1);
        answers[0][side] = (Reply){.bytes = "#001P1500!"};
        answers[3][side] = (Reply){.bytes = "#004P1500!"};
        answers[4][side] = (Reply){.bytes = reply};
        const unsigned reentry = frame_count;
        const int outward = beyond_closed ? FULL_STICK : -FULL_STICK;
        sticks(0, 0, outward);
        gear(ROBOT_SWITCH_DOWN);
        run(200U, true);
        assert(queries[4] == side + 1U && count_kind(reentry, QUERY) == 3U);
        assert(count_kind(reentry, MOVE) == 0U);

        sticks(0, 0, 0);
        run(100U, true);
        assert(count_kind(reentry, MOVE) == 0U);
        const uint32_t pushed_ms = tick;
        sticks(0, 0, -outward);
        run(120U, true);
        const unsigned seed[5] = {0U, 0U, 0U, 0U, outside};
        const unsigned increasing = outside_increases ? 0U : AXIS(5);
        const Frame *first = expect_initial_step(reentry, AXIS(5), seed, increasing);
        check_first_move_time(first, pushed_ms);
        check_motion(reentry + 3U, AXIS(5), increasing);
        assert(outside_increases ? pulse(5U) > endpoint : pulse(5U) < endpoint);

        integrate_between_moves(last_move(5U));
        const unsigned before_hold = frame_count;
        const unsigned before_hold_pulse = pulse(5U);
        sticks(0, 0, outward);
        run(100U, true);
        assert(frame_count == before_hold && pulse(5U) == before_hold_pulse);
    }
}

static void test_gripper_disabled(void)
{
    assert(ROBOT_GRIPPER_CLOSED_P == 0U || ROBOT_GRIPPER_CLOSED_P == 1500U);
    boot_gear(ROBOT_SWITCH_DOWN);
    sticks(0, 0, FULL_STICK);
    run(170U, true);
    sticks(0, 0, -FULL_STICK);
    run(170U, true);
    assert(frame_count == 0U);

    sticks(FULL_STICK, -FULL_STICK, FULL_STICK);
    run(155U, true);
    check_motion(0U, AXIS(1) | AXIS(4), AXIS(1));

    gear(ROBOT_SWITCH_UP);
    const unsigned before_exit = frame_count;
    run(170U, true);
    assert(frame_count == before_exit + 3U && stop_set(before_exit, frame_count) == LOWER_AXES);
    answers[4][0] = (Reply){.bytes = "#005P1620!"};
    const unsigned reentry = frame_count;
    sticks(0, 0, FULL_STICK);
    gear(ROBOT_SWITCH_DOWN);
    run(260U, true);
    assert(queries[4] == 1U && count_kind(reentry, MOVE) == 0U);
}

static void test_switch_success(void)
{
    boot_gear(ROBOT_SWITCH_MIDDLE);
    sticks(FULL_STICK, -FULL_STICK, 0);
    run(245U, true);
    expect_center_step(0U, MIDDLE_AXES, AXIS(3));
    const unsigned prior2 = pulse(2U), prior3 = pulse(3U);
    const unsigned before_lower = frame_count;

    stop_ack = true;
    gear(ROBOT_SWITCH_DOWN);
    run(220U, true);
    assert(count_kind(before_lower, QUERY) == 0U);
    assert(stop_set(before_lower, frame_count) == MIDDLE_AXES);
    const Frame *first = expect_center_step(before_lower, AXIS(1) | AXIS(4), AXIS(1));
    assert(first == &frames[before_lower + 2U]);
    check_first_move_time(first, frames[before_lower + 1U].tc_ms + SERVO_REPLY_TIMEOUT_MS);

    const unsigned before_upper = frame_count;
    gear(ROBOT_SWITCH_UP);
    run(220U, true);
    assert(frame_count == before_upper + 3U && stop_set(before_upper, frame_count) == LOWER_AXES);
    run(260U, true);
    assert(frame_count == before_upper + 3U);

    const unsigned before_middle = frame_count;
    const unsigned measured[5] = {0U, 1488U, 1512U, 0U, 0U};
    assert(prior2 + 15U < measured[1] && prior3 > measured[2] + 15U);
    answers[1][0] = (Reply){.bytes = "#002P1488!\r\n"};
    answers[2][0] = (Reply){.bytes = "#003P1512!", .delay_ms = 2U};
    gear(ROBOT_SWITCH_MIDDLE);
    run(260U, true);
    assert(count_kind(before_middle, STOP) == 0U && queries[1] == 1U && queries[2] == 1U);
    assert(count_kind(before_middle, QUERY) == 2U);
    assert(received_bytes >= strlen("#002P1488!\r\n#003P1512!"));
    first = expect_initial_step(before_middle, MIDDLE_AXES, measured, AXIS(3));
    assert(first == &frames[before_middle + 2U]);
    check_first_move_time(first, frames[before_middle + 1U].rx_end_ms);
}

static void test_switch_fallback(void)
{
    boot_gear(ROBOT_SWITCH_DOWN);
    sticks(FULL_STICK, -FULL_STICK, FULL_STICK);
    run(440U, true);
    const unsigned old4 = pulse(4U);
    const unsigned before_upper = frame_count;
    gear(ROBOT_SWITCH_UP);
    run(180U, true);
    assert(stop_set(before_upper, frame_count) == LOWER_AXES);
    sticks(0, 0, 0);
    gear(ROBOT_SWITCH_MIDDLE);
    run(190U, true);
    const unsigned before_lower = frame_count;

    /* Correct 004 on the wire, but arriving inside the wrong transaction or after the read phase. */
    answers[3][0] = (Reply){.bytes = "#004P1675!", .delay_ms = 75U};
    answers[3][1] = (Reply){.bytes = "#004P1676!", .delay_ms = 65U};
    answers[0][0] = (Reply){.bytes = "#004P1623!"};    /* Wrong ID. */
    answers[0][1] = (Reply){.bytes = "#001P2600!"};    /* Invalid protocol position. */
    answers[0][2] = (Reply){.bytes = "#001P1531!", .delay_ms = 3U};
    answers[4][0] = (Reply){.bytes = "#005P1516!", .error = USART_ISR_FE};
    answers[4][1] = (Reply){.bytes = "junk#005P512!#005P1517!", .delay_ms = 2U}; /* Soft-limit rejection. */
    const unsigned measured[5] = {1531U, 0U, 0U, old4, 1517U};
    rc.l_h = rc.l_v = rc.r_h = 0;
    rc.r_v = FULL_STICK;
    gear(ROBOT_SWITCH_DOWN);
    run(245U, true);

    assert(uart_errors == 1U);
    if (queries[0] != 3U || queries[3] != 3U || queries[4] != 2U) {
        fprintf(stderr, "PRAD counts: 001=%u, 004=%u, 005=%u\n", queries[0], queries[3], queries[4]);
        abort();
    }
    const unsigned first_query = before_lower + 2U;
    assert(count_kind(before_lower, STOP) == 2U && count_kind(before_lower, MOVE) == 0U);
    assert(stop_set(before_lower, first_query) == MIDDLE_AXES);
    assert(frames[before_lower + 1U].start_ms - frames[before_lower].tc_ms >= 20U);
    assert(frames[first_query].start_ms - frames[first_query - 1U].tc_ms >= 20U);
    const uint32_t read_start = frames[first_query].start_ms;
    for (unsigned i = first_query; i < frame_count; ++i) {
        const Frame *query = &frames[i];
        assert(query->kind == QUERY && query->tc && query->rx_closed);
        assert(query->rx_end_ms - query->tc_ms == (query->rx_fault ? 0U : 9U));
        assert(query->rx_end_ms - read_start <= 100U);
        if (i + 1U < frame_count) assert(frames[i + 1U].start_ms - query->tc_ms >= 9U);
    }
    assert(!(uart7.CR1 & USART_CR1_RXNEIE_RXFNEIE) && !(uart7.CR3 & USART_CR3_EIE));
    run(35U, true);
    sticks(FULL_STICK, -FULL_STICK, FULL_STICK);
    run(65U, true);
    expect_initial_step(before_lower, LOWER_AXES, measured, AXIS(1) | AXIS(5));
}

static void test_all_missing(void)
{
    boot_gear(ROBOT_SWITCH_DOWN);
    sticks(FULL_STICK, -FULL_STICK, FULL_STICK);
    run(400U, true);
    const unsigned base[5] = {pulse(1U), 0U, 0U, pulse(4U), pulse(5U)};
    gear(ROBOT_SWITCH_UP);
    run(160U, true);
    const unsigned first = frame_count;
    gear(ROBOT_SWITCH_DOWN);
    run(260U, true);
    assert(queries[0] == 3U && queries[3] == 3U && queries[4] == 3U);
    assert(count_kind(first, STOP) == 0U && count_kind(first, QUERY) == 9U);
    const Frame *last_query = &frames[first + 8U];
    assert(last_query->kind == QUERY && last_query->rx_closed);
    const uint32_t duration = last_query->rx_end_ms - frames[first].start_ms;
    assert(duration <= 100U);
    const Frame *first_move = expect_initial_step(first, LOWER_AXES, base, AXIS(1) | AXIS(5));
    assert(first_move == last_query + 1U);
    check_first_move_time(first_move, last_query->rx_end_ms);
}

static void test_scan_deadline(void)
{
    boot_gear(ROBOT_SWITCH_DOWN);
    sticks(FULL_STICK, 0, 0);
    run(400U, true);
    const unsigned fallback[5] = {pulse(1U), 0U, 0U, 1500U, 1500U};
    gear(ROBOT_SWITCH_UP);
    run(170U, true);
    const unsigned before_lower = frame_count;
    const unsigned before_rx = received_bytes;
    const char late[] = "#001P1670!";
    answers[0][0] = (Reply){.bytes = late, .delay_ms = 12U};

    gear(ROBOT_SWITCH_DOWN);
    for (unsigned i = 0; i < 80U && frame_count == before_lower; ++i) step(true);
    assert(frame_count == before_lower + 1U);
    assert(frames[before_lower].kind == QUERY && frames[before_lower].id == 1U);
    pause_controller_until(frames[before_lower].start_ms + 102U);
    assert(received_bytes == before_rx + sizeof(late) - 1U);
    step(true);
    assert(!(uart7.CR1 & USART_CR1_RXNEIE_RXFNEIE) && !(uart7.CR3 & USART_CR3_EIE));
    run(FIRST_MOVE_LIMIT_MS, true);
    assert(count_kind(before_lower, QUERY) == 1U);
    const Frame *first = expect_initial_step(before_lower, AXIS(1), fallback, AXIS(1));
    check_first_move_time(first, frames[before_lower].rx_end_ms);
}

static void test_fallback_history(void)
{
    boot_gear(ROBOT_SWITCH_MIDDLE);
    sticks(FULL_STICK, FULL_STICK, 0);
    run(370U, true);
    const unsigned last_sent[5] = {0U, pulse(2U), pulse(3U), 0U, 0U};
    gear(ROBOT_SWITCH_UP);
    run(130U, true);
    answers[1][0] = (Reply){.bytes = "#002P1620!"};
    answers[2][0] = (Reply){.bytes = "#003P1380!"};
    const unsigned before_seed = frame_count;
    sticks(0, 0, 0);
    gear(ROBOT_SWITCH_MIDDLE);
    run(210U, true);
    assert(queries[1] == 1U && queries[2] == 1U && count_kind(before_seed, MOVE) == 0U);
    gear(ROBOT_SWITCH_UP);
    run(130U, true);
    const unsigned before_fallback = frame_count;
    sticks(FULL_STICK, FULL_STICK, 0);
    gear(ROBOT_SWITCH_MIDDLE);
    run(230U, true);
    assert(count_kind(before_fallback, QUERY) == 6U);
    const Frame *first = expect_initial_step(before_fallback, MIDDLE_AXES, last_sent, MIDDLE_AXES);
    assert(first == &frames[before_fallback + 6U]);
    check_first_move_time(first, frames[before_fallback + 5U].rx_end_ms);
}
static void test_rapid_switch(void)
{
    boot_gear(ROBOT_SWITCH_MIDDLE);
    sticks(FULL_STICK, FULL_STICK, 0);
    run(170U, true);
    const unsigned before = frame_count;
    const unsigned prior[5] = {0U, pulse(2U), pulse(3U), 0U, 0U};
    gear(ROBOT_SWITCH_DOWN);
    run(10U, true);
    assert(RobotControl_Get(tick).mode == ROBOT_WAIT && frame_count == before);
    gear(ROBOT_SWITCH_MIDDLE);
    const uint32_t reentered_ms = wait_for_mode(ROBOT_ARM);
    run(FIRST_MOVE_LIMIT_MS, true);
    assert(count_kind(before, STOP) == 0U && count_kind(before, QUERY) == 0U);
    const Frame *first = expect_initial_step(before, MIDDLE_AXES, prior, MIDDLE_AXES);
    check_first_move_time(first, reentered_ms);

    const unsigned exit = frame_count;
    gear(ROBOT_SWITCH_DOWN);
    for (unsigned i = 0U; i < 80U && frame_count == exit; ++i) step(true);
    assert(frame_count == exit + 1U);
    assert(frames[exit].kind == STOP);
    gear(ROBOT_SWITCH_UP);
    run(155U, true);
    assert(RobotControl_Get(tick).mode == ROBOT_DRIVE);
    assert(count_kind(exit, QUERY) == 0U && count_kind(exit, MOVE) == 0U);
    assert(stop_set(exit, frame_count) == MIDDLE_AXES);
}

static void test_failsafe(void)
{
    boot_gear(ROBOT_SWITCH_MIDDLE);
    sticks(FULL_STICK, 0, 0);
    run(230U, true);
    const unsigned before_loss = frame_count;
    const unsigned last_sent[5] = {0U, 1500U, pulse(3U), 0U, 0U};
    rc.flags = 0x08U;
    publish();
    run(200U, true);
    assert(frame_count == before_loss && !RobotControl_Get(tick).ready);

    rc.flags = 0U;
    publish();
    run(220U, true);
    assert(count_kind(before_loss, QUERY) == 6U);
    assert(count_kind(before_loss, STOP) == 0U);
    const Frame *first = expect_initial_step(before_loss, AXIS(3), last_sent, AXIS(3));
    assert(first == &frames[before_loss + 6U]);
    check_first_move_time(first, frames[before_loss + 5U].rx_end_ms);
    run(ROBOT_LINK_TIMEOUT_MS + 10U, false);
    const unsigned after_timeout = frame_count;
    run(200U, false);
    assert(!RobotControl_Get(tick).ready && frame_count == after_timeout);
}

static void test_busy(void)
{
    boot_gear(ROBOT_SWITCH_MIDDLE);
    sticks(FULL_STICK, 0, 0);
    hal_busy = true;
    for (unsigned i = 0; i < 35U && !tx_attempts; ++i) step(true);
    assert(tx_attempts == 1U && frame_count == 0U);
    hal_busy = false;
    hold_txe = true;
    run(110U, true);
    assert(frame_count == 0U && stalled_reads >= 20U);
    sticks(0, 0, 0);
    hold_txe = false;
    run(130U, true);
    assert(frame_count == 0U);
    sticks(-FULL_STICK, 0, 0);
    run(45U, true);
    expect_center_step(0U, AXIS(3), 0U);
}

static void test_preemption(void)
{
    boot_gear(ROBOT_SWITCH_MIDDLE);
    sticks(0, FULL_STICK, 0);
    preempt_before_start = true;
    run(170U, true);
    assert(!preempt_before_start && RobotControl_Get(tick).mode == ROBOT_DRIVE);
    assert(count_kind(0U, MOVE) == 0U && stop_set(0U, frame_count) == MIDDLE_AXES);

    sticks(0, 0, 0);
    gear(ROBOT_SWITCH_MIDDLE);
    run(250U, true);
    const unsigned before_start = frame_count;
    sticks(0, FULL_STICK, 0);
    preempt_after_start = true;
    run(180U, true);
    assert(frame_count == before_start + 1U);
    assert(!preempt_after_start && !RobotControl_Get(tick).ready);
    expect_center_step(before_start, AXIS(2), AXIS(2));
}

static const Frame *move_at_next_cadence(const Frame *prior)
{
    const uint32_t deadline = prior->start_ms + SERVO_MOVE_INTERVAL_MS;
    const unsigned next = frame_count;
    assert((int32_t)(tick - deadline) <= 0);
    while ((int32_t)(tick - deadline) < 0) {
        step(true);
        assert(frame_count == next);
    }
    step(true);
    assert(frame_count == next + 1U && frames[next].kind == MOVE);
    assert(frames[next].start_ms == deadline);
    return &frames[next];
}

static void test_uart_fault(void)
{
    boot_gear(ROBOT_SWITCH_DOWN);
    sticks(FULL_STICK, FULL_STICK, FULL_STICK);
    run(100U, true);
    const Frame *sent = last_move(5U);
    assert(sent->axes == LOWER_AXES);
    const unsigned initial_aborts = tx_aborts;
    const unsigned initial_flushes = tx_flushes;
    cut_after = sizeof("{G0000#001P0000T0040!") - 1U;
    const Frame *failed = sent;
    for (unsigned attempt = 0U; attempt < 3U; ++attempt) {
        const Frame *earlier = failed;
        failed = move_at_next_cadence(failed);
        assert(failed->length == cut_after && !failed->complete && !failed->tc);
        assert(memcmp(failed->bytes, "{G0000#001P", 11U) == 0);
        assert(memcmp(failed->bytes + 15U, "T0040!", 6U) == 0);
        assert(tx_aborts == initial_aborts + attempt + 1U);
        if (attempt > 1U) assert(memcmp(failed->bytes, earlier->bytes, cut_after) == 0);
    }
    assert(stalled_reads >= 60U && tx_flushes == initial_flushes);

    cut_after = 0U;
    sticks(-FULL_STICK, 0, -FULL_STICK);
    const unsigned resumed = frame_count;
    const Frame *recovered = move_at_next_cadence(failed);
    assert(recovered == expect_initial_step(resumed, AXIS(1) | AXIS(5), sent->pulse, 0U));
    assert(tx_aborts == initial_aborts + 3U);

    sticks(0, 0, 0);
    run(130U, true);
    assert(frame_count == resumed + 1U);

    sticks(0, -FULL_STICK, 0);
    run(42U, true);
    expect_initial_step(resumed + 1U, AXIS(4), sent->pulse, 0U);
}

static void test_tx_complete(void)
{
    boot_gear(ROBOT_SWITCH_MIDDLE);
    const unsigned initial_aborts = tx_aborts;
    const unsigned initial_flushes = tx_flushes;
    tc_delay_ms = 3U;
    sticks(0, FULL_STICK, 0);
    run(77U, true);
    const Frame *sent = last_move(2U);
    assert(frame_count >= 2U && sent->tc_ms - sent->last_byte_ms == 3U);
    assert(tx_flushes == initial_flushes && tx_aborts == initial_aborts);

    tc_delay_ms = 25U;
    const Frame *failed = move_at_next_cadence(sent);
    assert(failed->complete && !failed->tc && failed->axes == AXIS(2));
    assert(failed->pulse[1] > sent->pulse[1] && tick - failed->last_byte_ms >= 20U);
    assert(tx_aborts == initial_aborts + 1U && tx_flushes == initial_flushes);

    tc_delay_ms = 0U;
    sticks(0, -FULL_STICK, 0);
    const unsigned resumed = frame_count;
    const Frame *recovered = move_at_next_cadence(failed);
    assert(recovered == expect_initial_step(resumed, AXIS(2), sent->pulse, 0U));
    assert(tx_aborts == initial_aborts + 1U);

    tc_delay_ms = 25U;
    sticks(0, FULL_STICK, 0);
    failed = move_at_next_cadence(recovered);
    assert(failed->complete && !failed->tc && tx_aborts == initial_aborts + 2U);

    tc_delay_ms = 0U;
    sticks(0, 0, 0);
    const unsigned before_center = frame_count;
    run(130U, true);
    assert(frame_count == before_center);
    sticks(0, -FULL_STICK, 0);
    run(42U, true);
    expect_initial_step(before_center, AXIS(2), recovered->pulse, 0U);
}

static void test_fault_switch(void)
{
    boot_gear(ROBOT_SWITCH_DOWN);
    sticks(0, 0, FULL_STICK);
    run(115U, true);
    const Frame *sent = last_move(5U);
    assert(sent->axes == AXIS(5));
    tc_delay_ms = 25U;
    const Frame *failed = move_at_next_cadence(sent);
    assert(failed->complete && !failed->tc && failed->axes == AXIS(5));
    assert(failed->pulse[4] > sent->pulse[4] && tx_aborts == 1U);

    tc_delay_ms = 0U;
    const unsigned before_middle = frame_count;
    gear(ROBOT_SWITCH_MIDDLE);
    run(170U, true);
    assert(RobotControl_Get(tick).mode == ROBOT_ARM);
    assert(frame_count == before_middle + 3U);
    assert(stop_set(before_middle, frame_count) == LOWER_AXES);

    const unsigned reentry = frame_count;
    sticks(0, 0, -FULL_STICK);
    gear(ROBOT_SWITCH_DOWN);
    run(260U, true);
    assert(stop_set(reentry, reentry + 2U) == MIDDLE_AXES);
    assert(count_kind(reentry, QUERY) == 9U);
    const Frame *first = expect_initial_step(reentry, AXIS(5), sent->pulse, 0U);
    assert(first == &frames[reentry + 11U]);
    check_first_move_time(first, frames[reentry + 10U].rx_end_ms);
}

static void test_tick_wrap(void)
{
    tick = UINT32_MAX - 277U;
    boot_gear(ROBOT_SWITCH_MIDDLE);
    sticks(-FULL_STICK, 0, 0);
    run(190U, true);
    assert(frame_count >= 4U && frames[0].start_ms > UINT32_MAX - 100U && last_move(3U)->start_ms < 150U);
    expect_center_step(0U, AXIS(3), 0U);
    for (unsigned i = 1U; i < frame_count; ++i) {
        check_max_rate(&frames[i - 1U], &frames[i], 3U);
        assert(frames[i].pulse[2] < frames[i - 1U].pulse[2]);
    }
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    assert(Fxi6x_Init());
    RobotGroupUart_Init();
    RobotFactoryGroups_Reset();
    assert(frame_count == 0U && irq_enabled);
    static const struct {
        const char *name;
        void (*run)(void);
    } cases[] = {
        {"continuous", test_continuous}, {"direct_entry", test_direct_entry}, {"cadence", test_cadence},
        {"limits", test_limits}, {"gripper", test_gripper}, {"gripper_outside", test_gripper_outside},
        {"gripper_disabled", test_gripper_disabled}, {"switch_success", test_switch_success},
        {"switch_fallback", test_switch_fallback}, {"scan_deadline", test_scan_deadline},
        {"all_missing", test_all_missing},
        {"fallback_history", test_fallback_history},
        {"rapid_switch", test_rapid_switch}, {"failsafe", test_failsafe}, {"busy", test_busy},
        {"preemption", test_preemption}, {"uart_fault", test_uart_fault},
        {"tx_complete", test_tx_complete}, {"fault_switch", test_fault_switch}, {"tick_wrap", test_tick_wrap},
    };
    for (unsigned i = 0; i < ARRAY_SIZE(cases); ++i) {
        if (strcmp(argv[1], cases[i].name) == 0) {
            cases[i].run();
            printf("PASS: RobotControlFactoryGroups %s\n", argv[1]);
            return 0;
        }
    }
    return 1;
}
