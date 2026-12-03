#include "robot_factory_groups.h"
#include "servo_config.h"

#if ROBOT_FACTORY_GROUPS
#include "robot_group_switch.h"
#include "zp_servo.h"
#include <string.h>

enum {
    RC_FULL_STICK = 660,
    GRIPPER_ID = 5,
    POSITION_MIN_P = 500U,
    POSITION_MAX_P = 2500U,
    MOVE_BYTES = sizeof("#000P0000T0000!") - 1U
};

typedef struct {
    int direction;
    float speed_deg_s;
} Axis;

typedef struct {
    float target;
    uint16_t position;
} AxisMotion;

/* 方向、速度和换算角度表均按总线 ID 排列。 */
static const Axis axes[SERVO_COUNT] = {SERVO_RC_AXIS_TABLE};
static const float spans[] = ROBOT_GROUP_SPAN_DEG_BY_ID;
_Static_assert(sizeof(spans) / sizeof(spans[0]) == SERVO_COUNT, "Configure spans for four arm axes and one gripper");
static const char group_prefix[] = "{G0000";

/* 只由 ServoBusTask 访问。回读可更新运动参考，只有完整 MOVE 更新末次发送记录。 */
static struct {
    AxisMotion motion[SERVO_COUNT];
    uint16_t sent[SERVO_COUNT];
    uint32_t last_update_ms, last_tx_ms, last_tx_failure_ms, retry_delay_ms, generation;
    RobotMode mode;
    int8_t gripper_switch;
    uint16_t gripper_goal;
    bool ready, has_tx, gripper_tx_uncertain;
} state;

static float clamp(float value, float lower, float upper)
{
    if (value < lower) return lower;
    if (value > upper) return upper;
    return value;
}

static uint16_t pulses_for_angle(unsigned id, unsigned degrees)
{
    if (id == 0U || id > SERVO_COUNT || !(spans[id - 1U] > 0.0f)) return 0U;
    const float pulses = (float)(degrees * (POSITION_MAX_P - POSITION_MIN_P)) / spans[id - 1U];
    /* 向内取整，整数命令不越过标称角度。 */
    return (uint16_t)clamp(pulses, 0.0f, ROBOT_GROUP_BOOT_P - POSITION_MIN_P);
}

static unsigned limit_degrees(unsigned id, int direction)
{
    if (id == GRIPPER_ID && direction == ROBOT_GRIPPER_SWITCH_DOWN_P_SIGN &&
        ROBOT_GRIPPER_SWITCH_DOWN_DEG > ROBOT_GROUP_LIMIT_DEG)
        return ROBOT_GRIPPER_SWITCH_DOWN_DEG;
    return ROBOT_GROUP_LIMIT_DEG;
}

uint16_t RobotFactoryGroups_MinP(unsigned id)
{
    return ROBOT_GROUP_BOOT_P - pulses_for_angle(id, limit_degrees(id, -1));
}

uint16_t RobotFactoryGroups_MaxP(unsigned id)
{
    return ROBOT_GROUP_BOOT_P + pulses_for_angle(id, limit_degrees(id, +1));
}

static void seed_axis(unsigned axis, uint16_t position)
{
    state.motion[axis] = (AxisMotion){.target = position, .position = position};
}

static void discard_pending(uint32_t now)
{
    for (unsigned axis = 0; axis < SERVO_COUNT; ++axis) state.motion[axis].target = state.motion[axis].position;
    state.last_update_ms = now;
}

void RobotFactoryGroups_Reset(void)
{
    /* 上电基准仅在实际舵机都预置在该位置时成立。 */
    memset(&state, 0, sizeof(state));
    state.gripper_goal = ROBOT_GROUP_BOOT_P;
    for (unsigned axis = 0; axis < SERVO_COUNT; ++axis) {
        state.sent[axis] = ROBOT_GROUP_BOOT_P;
        seed_axis(axis, ROBOT_GROUP_BOOT_P);
    }
    RobotGroupSwitch_Reset();
}

/* CH10 选择最终端点。只在端点改变时鸣叫，重发不产生新事件。 */
static void select_gripper_target(int8_t switch_d)
{
    if (switch_d == state.gripper_switch) return;
    state.gripper_switch = switch_d;
    int goal = ROBOT_GROUP_BOOT_P;
    if (switch_d == FXI6X_LOW) {
        goal += ROBOT_GRIPPER_SWITCH_DOWN_P_SIGN * (int)pulses_for_angle(GRIPPER_ID, ROBOT_GRIPPER_SWITCH_DOWN_DEG);
    } else if (switch_d != FXI6X_HIGH) {
        return;
    }
    if (goal != state.gripper_goal) {
        state.gripper_goal = (uint16_t)goal;
        RobotFactoryGroups_NotifyGripperTarget();
    }
}

void RobotFactoryGroups_Process(uint32_t now, RobotFactoryGroups_Commit commit)
{
    const RobotControlState control = RobotControl_Get(now);
    if (control.generation != state.generation || control.mode != state.mode || control.ready != state.ready) {
        state.generation = control.generation;
        state.mode = control.mode;
        state.ready = control.ready;
        for (unsigned axis = 0; axis < SERVO_COUNT; ++axis) {
            if (axis != GRIPPER_ID - 1U || !control.ready)
                seed_axis(axis, state.motion[axis].position);
        }
        state.last_update_ms = now;
    }
    if (control.ready && control.mode != ROBOT_WAIT) select_gripper_target(control.rc.switch_d);

    uint16_t seed_p[SERVO_COUNT];
    uint8_t seed_mask = 0U;
    const uint8_t active = RobotGroupSwitch_Process(now, &control, state.sent, &seed_mask, seed_p);
    for (unsigned axis = 0; axis < SERVO_COUNT; ++axis) {
        if (!(seed_mask & (1U << axis))) continue;
        seed_axis(axis, seed_p[axis]);
    }
    /* STOP/PRAD 占线时暂停积分；切回只有 005 的上档也不补算这段时间。 */
    if (seed_mask || !active) state.last_update_ms = now;
    if (!active || !control.ready || !commit) return;

    const uint32_t elapsed = now - state.last_update_ms;
    const bool cooling = now - state.last_tx_failure_ms < state.retry_delay_ms;
    const bool update = !cooling && elapsed >= SERVO_RC_PERIOD_MS;
    /* 保留普通调度抖动下的速度；长延迟或发送失败后只推进一个周期。 */
    const uint32_t step_ms = elapsed > SERVO_RC_MAX_PERIOD_MS || state.retry_delay_ms ? SERVO_RC_PERIOD_MS : elapsed;
    const bool may_send = !cooling && (!state.has_tx || now - state.last_tx_ms >= SERVO_MOVE_INTERVAL_MS);
    if (update) {
        state.last_update_ms = now;
        state.retry_delay_ms = 0U;
    }

    char frame[sizeof(group_prefix) + SERVO_COUNT * MOVE_BYTES + 1U];
    size_t length = sizeof(group_prefix) - 1U;
    memcpy(frame, group_prefix, length);
    uint16_t pulses[SERVO_COUNT];
    uint8_t changed = 0U;
    for (unsigned axis = 0; axis < SERVO_COUNT; ++axis) {
        const unsigned id = axis + 1U;
        const uint8_t bit = (uint8_t)(1U << axis);
        if (!(active & bit) || !(spans[axis] > 0.0f)) continue;
        AxisMotion *motion = &state.motion[axis];
        const uint16_t minimum = RobotFactoryGroups_MinP(id);
        const uint16_t maximum = RobotFactoryGroups_MaxP(id);
        if (motion->position < minimum || motion->position > maximum) continue;

        unsigned move_ms = SERVO_MOVE_INTERVAL_MS;
        if (id == GRIPPER_ID) {
            if (state.gripper_switch != FXI6X_HIGH && state.gripper_switch != FXI6X_LOW) continue;
            /* 原厂位置协议 T0000：一条命令直达选定端点，不经过速度积分。 */
            pulses[axis] = state.gripper_goal;
            move_ms = 0U;
        } else {
            if (!(axes[axis].speed_deg_s > 0.0f)) continue;
            if (update) {
                const float step = axes[axis].speed_deg_s * ((float)step_ms * 0.001f) *
                                   ((POSITION_MAX_P - POSITION_MIN_P) / spans[axis]);
                const int stick = id == 1U || id == 3U ? control.rc.rocker_l_v : control.rc.rocker_l_h;
                const float delta = (float)stick * (float)axes[axis].direction * (step / RC_FULL_STICK);
                motion->target = clamp(motion->target + delta, minimum, maximum);
            }
            pulses[axis] = (uint16_t)(motion->target + 0.5f);
        }
        if (!may_send) continue;
        if (pulses[axis] == motion->position && !(id == GRIPPER_ID && state.gripper_tx_uncertain)) continue;
        const size_t appended = Zp_Build(frame + length, sizeof(frame) - length, ZP_MOVE,
                                        id, pulses[axis], move_ms);
        if (appended == 0U) return;
        length += appended;
        changed |= bit;
    }
    if (changed == 0U) return;
    frame[length++] = '}';
    frame[length] = '\0';

    uint32_t started_ms = now;
    const RobotFactoryGroups_TxResult result = commit(frame, (uint16_t)length, control.mode,
                                                      control.generation, &started_ms);
    if (result == ROBOT_FACTORY_GROUPS_TX_SKIPPED) {
        discard_pending(now);
        return;
    }
    const bool started = result != ROBOT_FACTORY_GROUPS_TX_FAILED;
    if (started) {
        state.has_tx = true;
        state.last_tx_ms = started_ms;
    }
    if (result != ROBOT_FACTORY_GROUPS_TX_OK) {
        /* 残帧可能已经改变夹爪指令。下一次发送最新端点，即使它恰好等于旧缓存。 */
        if (started && (changed & (1U << (GRIPPER_ID - 1U)))) state.gripper_tx_uncertain = true;
        /* 半帧也占本次发送时隙。丢弃目标，到下一时隙再用最新杆量走一步。 */
        state.retry_delay_ms = started ? SERVO_MOVE_INTERVAL_MS : SERVO_RC_PERIOD_MS;
        state.last_tx_failure_ms = started_ms;
        discard_pending(started_ms);
        return;
    }
    if (changed & (1U << (GRIPPER_ID - 1U))) state.gripper_tx_uncertain = false;
    for (unsigned axis = 0; axis < SERVO_COUNT; ++axis) {
        if (!(changed & (1U << axis))) continue;
        state.motion[axis].position = state.sent[axis] = pulses[axis];
    }
}

#endif
