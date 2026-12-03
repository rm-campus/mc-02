#include "robot_group_switch.h"
#include "robot_group_uart.h"
#include "zp_servo.h"
#include <string.h>

enum {
    REPLY_WINDOW_MS = 9U,
    QUERY_DEADLINE_MS = 100U,
    QUERY_ATTEMPTS = 3U,
    POSITION_REPLY_LENGTH = sizeof("#000P0000!") - 1U,
};

static struct {
    RobotMode mode;
    uint8_t seen, active, stop_pending;
    uint32_t ready_count, generation;

    bool scanning;
    uint32_t scan_since;
    uint8_t query_mask, query_valid, next_axis, attempts[SERVO_COUNT];
    uint16_t measured[SERVO_COUNT];

    bool slot_live, slot_query, slot_matched, slot_fault;
    uint32_t slot_since, slot_end;
    uint8_t slot_axis, frame_length;
    uint16_t slot_position;
    char frame[POSITION_REPLY_LENGTH];
} state;

static uint8_t axis_bit(unsigned axis)
{
    return (uint8_t)(1U << axis);
}

uint8_t RobotGroupSwitch_Mask(RobotMode mode)
{
    const uint8_t gripper = axis_bit(4U); /* 005 共用于三个遥控档。 */
    if (mode == ROBOT_DRIVE) return gripper;
    if (mode == ROBOT_ARM) return axis_bit(1U) | axis_bit(2U) | gripper;
    if (mode == ROBOT_WRIST) return axis_bit(0U) | axis_bit(3U) | gripper;
    return 0U;
}

void RobotGroupSwitch_Reset(void)
{
    memset(&state, 0, sizeof(state));
}

static void cancel_scan(void)
{
    state.scanning = false;
    /* 保留已发事务的静默窗口，旧代回包不能作为新档位置。 */
    if (state.slot_query) RobotGroupUart_EndCapture();
    state.slot_query = false;
}

static void read_position_byte(RobotGroupUart_RxByte byte)
{
    if (byte.at_ms - state.slot_since >= REPLY_WINDOW_MS ||
        byte.at_ms - state.scan_since >= QUERY_DEADLINE_MS) return;

    const char value = (char)byte.value;
    if (value == '#') {
        state.frame[0] = value;
        state.frame_length = 1U;
        return;
    }
    if (state.frame_length == 0U) return;
    if (state.frame_length == POSITION_REPLY_LENGTH) {
        state.frame_length = 0U;
        return;
    }
    state.frame[state.frame_length++] = value;
    if (value != '!') return;

    ZpReply reply;
    const unsigned id = state.slot_axis + 1U;
    if (state.frame_length == POSITION_REPLY_LENGTH &&
        Zp_Parse(state.frame, state.frame_length, &reply) && Zp_Matches(ZP_POSITION, id, &reply) &&
        reply.value >= RobotFactoryGroups_MinP(id) && reply.value <= RobotFactoryGroups_MaxP(id)) {
        if (state.slot_matched && state.slot_position != reply.value) state.slot_fault = true;
        state.slot_position = reply.value;
        state.slot_matched = true;
    }
    state.frame_length = 0U;
}

static bool finish_slot(uint32_t now)
{
    if (!state.slot_live) return true;
    const bool finished = (int32_t)(now - state.slot_end) >= 0;
    if (state.slot_query) {
        if (finished) RobotGroupUart_EndCapture();
        RobotGroupUart_RxByte bytes[ROBOT_GROUP_SWITCH_RX_CAPACITY];
        bool fault;
        const uint8_t count = RobotGroupUart_ReadSwitch(bytes, sizeof(bytes) / sizeof(bytes[0]), &fault);
        state.slot_fault |= fault;
        for (unsigned i = 0U; i < count; ++i) read_position_byte(bytes[i]);
    }
    if (!finished) return false;
    if (state.slot_query && state.slot_matched && !state.slot_fault) {
        state.query_valid |= axis_bit(state.slot_axis);
        state.measured[state.slot_axis] = state.slot_position;
    }
    state.slot_live = false;
    state.slot_query = false;
    return true;
}

static bool send_slot(const RobotControlState *control, unsigned axis, ZpOperation operation)
{
    char frame[sizeof("#000PRAD!")];
    const size_t length = Zp_Build(frame, sizeof(frame), operation, (uint8_t)(axis + 1U), 0U, 0U);
    uint32_t completed_ms;
    const bool query = operation == ZP_POSITION;
    const uint32_t deadline_ms = state.scan_since + QUERY_DEADLINE_MS - REPLY_WINDOW_MS;
    const RobotFactoryGroups_TxResult tx =
        RobotGroupUart_SendSwitch(frame, (uint16_t)length, control, query, deadline_ms, &completed_ms);
    if (tx == ROBOT_FACTORY_GROUPS_TX_SKIPPED) return false;

    /* 即使 TX 不完整，也给总线上可能出现的末尾字节和应答留窗口。 */
    state.slot_since = completed_ms;
    state.slot_end = completed_ms + (query ? REPLY_WINDOW_MS : SERVO_REPLY_TIMEOUT_MS);
    const uint32_t scan_end = state.scan_since + QUERY_DEADLINE_MS;
    if (query && (int32_t)(state.slot_end - scan_end) > 0) state.slot_end = scan_end;
    state.slot_live = true;
    state.slot_query = query && tx == ROBOT_FACTORY_GROUPS_TX_OK;
    state.slot_axis = (uint8_t)axis;
    state.slot_matched = state.slot_fault = false;
    state.frame_length = 0U;
    return true;
}

static int next_query(void)
{
    const uint8_t missing = state.query_mask & (uint8_t)~state.query_valid;
    for (unsigned offset = 0U; offset < SERVO_COUNT; ++offset) {
        const unsigned axis = (state.next_axis + offset) % SERVO_COUNT;
        if ((missing & axis_bit(axis)) && state.attempts[axis] < QUERY_ATTEMPTS) return (int)axis;
    }
    return -1;
}

uint8_t RobotGroupSwitch_Process(uint32_t now, const RobotControlState *control,
                                 const uint16_t last_sent[SERVO_COUNT], uint8_t *seed_mask,
                                 uint16_t seed_p[SERVO_COUNT])
{
    *seed_mask = 0U;
    if (!control->ready || control->ready_count != state.ready_count) {
        /* 真失联或漏看重连时撤销出档待发；恢复后只重新读取新档。 */
        state.ready_count = control->ready_count;
        state.mode = ROBOT_WAIT;
        state.active = state.stop_pending = 0U;
        cancel_scan();
    }
    if (control->generation != state.generation) {
        state.generation = control->generation;
        cancel_scan();
    }
    if (!control->ready || control->mode == ROBOT_WAIT) return 0U;

    const uint8_t selected = RobotGroupSwitch_Mask(control->mode);
    if (control->mode != state.mode) {
        /* 消抖确认变成另一档才停旧档；快速拨回也要完成已锁存的停止。 */
        state.stop_pending |= state.active & (uint8_t)~selected;
        state.active &= selected;
        state.mode = control->mode;
    }
    if (!finish_slot(now)) return 0U;
    if (state.stop_pending) {
        for (unsigned axis = 0U; axis < SERVO_COUNT; ++axis) {
            if (!(state.stop_pending & axis_bit(axis))) continue;
            if (send_slot(control, axis, ZP_STOP)) state.stop_pending &= (uint8_t)~axis_bit(axis);
            break;
        }
        return 0U;
    }

    /* 只给新入档的轴建基准，跨档共用的 005 继续沿用当前位置参考。 */
    const uint8_t entering = selected & (uint8_t)~state.active;
    if (!entering) return state.active;
    if (!state.scanning) {
        state.scanning = true;
        state.scan_since = now;
        state.query_mask = entering & state.seen;
        state.query_valid = state.next_axis = 0U;
        memset(state.attempts, 0, sizeof(state.attempts));
    }
    const int next = next_query();
    const uint32_t elapsed = now - state.scan_since;
    if (next >= 0 && elapsed < QUERY_DEADLINE_MS) {
        /* 预留完整的发送与应答时间，最后一轮也不跨整组截止时间。 */
        if (elapsed + ROBOT_GROUP_SWITCH_TX_TIMEOUT_MS + REPLY_WINDOW_MS <= QUERY_DEADLINE_MS &&
            send_slot(control, (unsigned)next, ZP_POSITION)) {
            ++state.attempts[next];
            state.next_axis = (uint8_t)(((unsigned)next + 1U) % SERVO_COUNT);
        }
        return 0U;
    }

    for (unsigned axis = 0U; axis < SERVO_COUNT; ++axis) {
        const uint8_t bit = axis_bit(axis);
        if (!(entering & bit)) continue;
        seed_p[axis] = !(state.seen & bit) ? ROBOT_GROUP_BOOT_P :
                       (state.query_valid & bit) ? state.measured[axis] : last_sent[axis];
    }
    *seed_mask = entering;
    state.active = selected;
    state.seen |= selected;
    return state.active;
}
