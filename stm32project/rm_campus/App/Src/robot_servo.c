#include "robot_control.h"
#if ROBOT_CONTROL_ENABLE
#include "robot_servo.h"
#include "servo_app.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#if SERVO_FASHIONSTAR_GRIPPER
#include "fs_servo.h"
#endif

/* 此模块只在 ServoBusTask 使用，轴表按总线 ID 排序；掩码始终按设备槽位。 */
typedef struct { int direction; float speed; } Axis;
static const Axis axes[5] = {SERVO_RC_AXIS_TABLE};
static float position[5];
static uint16_t queued_position[5];
static uint8_t initialized, previous_slots;
static uint32_t generation, last_ready_count;
#if SERVO_ROBOT_GEAR_ISOLATION
static uint32_t axis_update[5];
#else
static uint32_t last_update;
#endif
static uint16_t boot_p;
static bool picked_up, have_previous_stick;
static int previous_stick;

bool RobotServo_IdSelected(RobotMode mode, unsigned id)
{
    return (mode == ROBOT_ARM && (id == 2 || id == 3)) ||
           (mode == ROBOT_WRIST && (id == 5 || (!FS_GRIPPER_BENCH_ISOLATION && (id == 1 || id == 4))));
}

bool RobotServo_CanTransmit(uint8_t id, uint32_t now)
{
    RobotControlState latest = RobotControl_Get(now);
    return latest.ready && latest.generation == generation && RobotServo_IdSelected(latest.mode, id);
}

#if SERVO_ROBOT_GEAR_ISOLATION
bool RobotServo_NeedsGripBaseline(void)
{
    return boot_p == 0;
}

void RobotServo_CaptureGripBaseline(uint16_t position)
{
    if (RobotServo_NeedsGripBaseline() && position >= 500U && position <= 2500U) boot_p = position;
}

bool RobotServo_ForgetPosition(unsigned slot)
{
    const ServoConfig *config = Servo_GetConfig(slot);
    if (!config || config->id == 0U || config->id > 5U) return false;
    const uint8_t bit = (uint8_t)(1U << slot);
    const bool was_initialized = (initialized & bit) != 0U;
    const unsigned id = config->id;
    initialized &= (uint8_t)~bit;
    position[id-1U] = 0.0f;
    queued_position[id-1U] = 0U;
    if (id == 5U) {
        picked_up = false;
        have_previous_stick = false;
    }
    return was_initialized;
}
#endif

static bool usable(const ServoState *s, const ServoConfig *c, uint32_t now)
{
    return s->position_seen && s->online && now - s->position_ms < SERVO_POSITION_STALE_MS &&
           s->position >= c->minimum && s->position <= c->maximum;
}

static float motion_elapsed(uint32_t now, uint32_t *last_update_ms)
{
    const uint32_t elapsed = now - *last_update_ms;
    if (elapsed < SERVO_RC_PERIOD_MS) return 0.0f;
    *last_update_ms = now;
    /* 任务延迟时只推进一个有限步长，避免追补期间未发送的动作。 */
    return (elapsed > SERVO_RC_MAX_PERIOD_MS ? SERVO_RC_PERIOD_MS : elapsed) * 0.001f;
}

/* 两个等效接管点分别在 +threshold 和 -threshold。跨零时即使没采到 0 也可接管。 */
static bool crosses(int old, int current, float threshold)
{
    int low = old < current ? old : current;
    int high = old > current ? old : current;
    return (low <= threshold && threshold <= high) || (low <= -threshold && -threshold <= high);
}

static uint16_t gripper_closed_p(uint16_t open_p)
{
#if SERVO_FASHIONSTAR_GRIPPER
    if (open_p < 500U || open_p > 2500U) return 0U;
    const int angle = FsServo_AngleFromPulse(open_p) + FS_GRIPPER_TRAVEL_DDEG;
    return angle >= -1800 && angle <= 1800 ? FsServo_PulseFromAngle(angle) : 0U;
#else
    (void)open_p;
    return ROBOT_GRIPPER_CLOSED_P;
#endif
}

bool RobotServo_Process(uint32_t now)
{
    RobotControlState control = RobotControl_Get(now);
    uint8_t selected = 0;
#if !SERVO_ROBOT_GEAR_ISOLATION
    uint8_t grip_slot = 0;
#endif
    for (unsigned i=0; i<SERVO_COUNT; ++i) {
        const unsigned id = Servo_GetConfig(i)->id;
#if !SERVO_ROBOT_GEAR_ISOLATION
        if (id==5) grip_slot = 1U<<i;
#endif
        if (RobotServo_IdSelected(control.mode,id)) selected |= 1U<<i;
    }
#if SERVO_ROBOT_GEAR_ISOLATION
    if (!control.ready) selected = 0;
#endif
    if (generation != control.generation || previous_slots != selected || last_ready_count != control.ready_count) {
#if SERVO_ROBOT_GEAR_ISOLATION
        memset(position, 0, sizeof(position));
        memset(queued_position, 0, sizeof(queued_position));
        previous_stick = 0;
#else
        const bool interrupted = !control.ready || last_ready_count != control.ready_count;
        Servo_RobotCancelQueuedGrip();
        Servo_RcStopMask(interrupted ? previous_slots : previous_slots & (uint8_t)~grip_slot);
        Servo_RcClearInhibit();
        last_update=now;
#endif
        initialized=0; picked_up=false; have_previous_stick=false;
        generation=control.generation; previous_slots=selected; last_ready_count=control.ready_count;
    }
#if !SERVO_ROBOT_GEAR_ISOLATION
    if (!boot_p) {
        ServoState g;
        if (Servo_CopyState(5,&g) && g.online && g.position_seen && now-g.position_ms<SERVO_POSITION_STALE_MS &&
            g.position>=500 && g.position<=2500) boot_p=g.position;
    }
#endif
    if (!selected) {
        (void)Servo_ControlRelease(SERVO_OWNER_RC);
        return false;
    }
    if (!Servo_ControlClaim(SERVO_OWNER_RC,selected)) return false;
    const uint8_t stops_pending=Servo_RcStopPending();
#if !SERVO_ROBOT_GEAR_ISOLATION
    const float dt = motion_elapsed(now, &last_update);
#endif
    bool motion_requested = false;
    for (unsigned slot=0; slot<SERVO_COUNT; ++slot) {
        const ServoConfig *c=Servo_GetConfig(slot);
        const unsigned id=c->id;
        uint8_t bit=(uint8_t)(1U<<slot);
        if (!(selected&bit) || id==0 || id>5) continue;
#if SERVO_ROBOT_GEAR_ISOLATION
        if (!Servo_RobotHasFreshPosition(slot) || (id==5 && !boot_p)) continue;
#endif
        ServoState s;
        if (!Servo_CopyState(id,&s) || !usable(&s,c,now) || (Servo_RcInhibited()&bit)) {
            if (initialized&bit) {
                if (!(stops_pending&bit)) Servo_RcStopMask(bit);
                initialized&=(uint8_t)~bit;
                if (id==5) { picked_up=false; have_previous_stick=false; }
            }
            continue;
        }
#if SERVO_ROBOT_GEAR_ISOLATION
        /* 一台舵机等待 PDST 时，其余轴继续按遥杆更新最新目标。 */
        if (stops_pending & bit) continue;
#else
        if (stops_pending) continue;
#endif
        float *target=&position[id-1];
        if (!(initialized&bit)) {
            *target=s.position;
#if !SERVO_ROBOT_GEAR_ISOLATION
            if (id==5 && s.target>=c->minimum && s.target<=c->maximum) *target=s.target;
#endif
            queued_position[id-1]=(uint16_t)*target;
            initialized |= bit;
#if SERVO_ROBOT_GEAR_ISOLATION
            /* 用本档回读位置接管，等到下一完整周期才推进目标。 */
            axis_update[id-1] = now;
            continue;
#endif
        }
#if SERVO_ROBOT_GEAR_ISOLATION
        const float dt = motion_elapsed(now, &axis_update[id-1]);
#endif
        /* 模式只用于步长换算。未读到 180° 位置模式时按 270° 换算。 */
        const float span=SERVO_FASHIONSTAR_GRIPPER && id==5 ? 360.0f :
            (s.mode_valid && (s.mode==3U || s.mode==4U) ? 180.0f : 270.0f);
        const float step=axes[id-1].speed*dt*(2000.0f/span);
        if (id==5) {
            const uint16_t closed_p=gripper_closed_p(boot_p);
            if (!boot_p || closed_p<c->minimum || closed_p>c->maximum || boot_p==closed_p) continue;
            int stick=control.rc.rocker_r_v;
            if (!picked_up) {
                float stroke=(float)closed_p-boot_p;
                const float held=*target;
                float threshold=fminf(660.0f,fmaxf(0.0f,(held-boot_p)*660.0f/stroke));
                picked_up=crosses(have_previous_stick?previous_stick:stick,stick,threshold);
                previous_stick=stick; have_previous_stick=true;
                if (!picked_up) continue;
            }
            float goal=boot_p+((float)closed_p-boot_p)*abs(stick)/660.0f;
            motion_requested |= fabsf(goal-*target)>=1.0f;
            if (dt == 0.0f) continue;
            *target+=fminf(step,fmaxf(-step,goal-*target));
        } else {
            const int stick = ((id==1 || id==3) ? control.rc.rocker_l_v : control.rc.rocker_l_h) *
                              axes[id-1].direction;
            motion_requested |= (stick > ROBOT_SERVO_DEFER_POLL_STICK && *target < c->maximum) ||
                                (stick < -ROBOT_SERVO_DEFER_POLL_STICK && *target > c->minimum);
            if (dt == 0.0f) continue;
            *target+=(float)stick*(1.0f/660.0f)*step;
        }
        *target=fminf(c->maximum,fmaxf(c->minimum,*target));
        uint16_t pulse=(uint16_t)lroundf(*target);
        if (pulse!=queued_position[id-1] && Servo_RcMovePulse(id,pulse,SERVO_MOVE_INTERVAL_MS,NULL)==SERVO_QUEUED)
            queued_position[id-1]=pulse;
    }
    return motion_requested;
}
#endif
