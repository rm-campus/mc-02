#ifndef SERVO_CONFIG_H
#define SERVO_CONFIG_H
#include "robot_control_config.h"
/* 调试监测固件上的定向点动。置 0 后 USB 恢复只接受 servo_status。 */
#ifndef SERVO_JOG_TEST_ENABLE
#define SERVO_JOG_TEST_ENABLE SERVO_STATUS_ONLY
#endif
#if (SERVO_JOG_TEST_ENABLE != 0 && SERVO_JOG_TEST_ENABLE != 1) || (SERVO_JOG_TEST_ENABLE && !SERVO_STATUS_ONLY)
#error "Servo jog is only supported in the USB servo monitor profile"
#endif
/* 正对主动输出轴，方向 1 顺时针、2 逆时针。P 增减取决于舵机的位置模式。 */
#ifndef SERVO_JOG_STEP_DEG
#define SERVO_JOG_STEP_DEG 10.0f
#endif
#ifndef SERVO_JOG_MOVE_MS
#define SERVO_JOG_MOVE_MS 500U
#endif
#define SERVO_JOG_TOLERANCE_DEG 1.0f
#define SERVO_JOG_SETTLE_TIMEOUT_MS 1000U
#if SERVO_JOG_MOVE_MS < 1 || SERVO_JOG_MOVE_MS > 9999
#error "Servo jog duration must fit the T field (1..9999 ms)"
#endif
#ifndef SERVO_BUS_ENABLE
#define SERVO_BUS_ENABLE 1
#endif
#ifndef SERVO_USB_DEBUG_ENABLE
#define SERVO_USB_DEBUG_ENABLE (!ROBOT_CONTROL_ENABLE)
#endif
#ifndef SERVO_RC_ENABLE
#define SERVO_RC_ENABLE (!ROBOT_CONTROL_ENABLE && !SERVO_STATUS_ONLY)
#endif
#ifndef SERVO_RC_TELEMETRY_ENABLE
#define SERVO_RC_TELEMETRY_ENABLE (!ROBOT_CONTROL_ENABLE && !SERVO_STATUS_ONLY)
#endif
#if SERVO_STATUS_ONLY && (!SERVO_BUS_ENABLE || !SERVO_USB_DEBUG_ENABLE || SERVO_RC_ENABLE || SERVO_RC_TELEMETRY_ENABLE)
#error "Servo status monitor requires the servo bus and USB monitoring, with RC disabled"
#endif
#if ROBOT_CONTROL_ENABLE && (!SERVO_BUS_ENABLE || SERVO_RC_ENABLE || SERVO_USB_DEBUG_ENABLE || SERVO_RC_TELEMETRY_ENABLE)
#error "Robot mode requires exclusive use of the servo bus"
#endif
#define SERVO_RC_PERIOD_MS 20U
#define SERVO_RC_TELEMETRY_MS 20U
#define SERVO_RC_DEADBAND 60
#define SERVO_RC_CENTER_HOLD_MS 300U
#define SERVO_RC_TIMEOUT_MS 100U
#define SERVO_RC_MAX_PERIOD_MS 50U
/* ID1..5 的摇杆正向对应 P 增加(+1)或减小(-1)，最大协议角速度 deg/s。
 * 原厂动作组预设的 005 由 CH10 直接发送位置端点，跳过本表第五项的方向和速度。 */
#define SERVO_RC_AXIS_TABLE \
    {1, 30.0f}, {1, 30.0f}, {1, 30.0f}, {1, 30.0f}, {1, 30.0f}
#define SERVO_COUNT 5U
#ifndef SERVO_FASHIONSTAR_GRIPPER
#define SERVO_FASHIONSTAR_GRIPPER 0
#endif
#if ROBOT_FACTORY_GROUPS
#if !ROBOT_CONTROL_ENABLE || ROBOT_SERVO_TELEMETRY_ENABLE || SERVO_FASHIONSTAR_GRIPPER || !SERVO_BUS_ENABLE
#error "Factory group TX requires exclusive ownership of UART7 in five-axis robot mode"
#endif
/* 初次接管按上电姿态估计；实际关节须对齐此位置。 */
#define ROBOT_GROUP_BOOT_P 1500U
/* 基本单侧电控限位；仅 005 的下拨目标侧可随配置扩大。 */
#define ROBOT_GROUP_LIMIT_DEG   90U
/* CH10 上拨固定回 P1500；下拨选择相对零位的角度（整度）及 P 方向。
 * 正对输出轴时，模式 1 逆时针对应 P 减小。实物方向相反时只改 SIGN。 */
#ifndef ROBOT_GRIPPER_SWITCH_DOWN_DEG
#define ROBOT_GRIPPER_SWITCH_DOWN_DEG 95U 
#endif
#ifndef ROBOT_GRIPPER_SWITCH_DOWN_P_SIGN
#define ROBOT_GRIPPER_SWITCH_DOWN_P_SIGN (1)
#endif
/* 不自动查询模式。PMOD1/2 对应 270°，PMOD3/4 对应 180°。 */
#ifndef ROBOT_GRIPPER_SPAN_DEG
#define ROBOT_GRIPPER_SPAN_DEG 270U
#endif
#if ROBOT_GRIPPER_SWITCH_DOWN_P_SIGN != -1 && ROBOT_GRIPPER_SWITCH_DOWN_P_SIGN != 1
#error "ROBOT_GRIPPER_SWITCH_DOWN_P_SIGN must be -1 or +1"
#endif
#if ROBOT_GRIPPER_SPAN_DEG != 180 && ROBOT_GRIPPER_SPAN_DEG != 270
#error "ROBOT_GRIPPER_SPAN_DEG must be 180 or 270 degrees"
#endif
#if ROBOT_GRIPPER_SWITCH_DOWN_DEG < 0 || ROBOT_GRIPPER_SWITCH_DOWN_DEG > ROBOT_GRIPPER_SPAN_DEG / 2
#error "ROBOT_GRIPPER_SWITCH_DOWN_DEG exceeds the travel available from the center"
#endif
#ifndef ROBOT_GROUP_ARM_SPANS_DEG
#define ROBOT_GROUP_ARM_SPANS_DEG 270.0f, 270.0f, 270.0f, 270.0f
#endif
#ifdef ROBOT_GROUP_SPAN_DEG_BY_ID
#error "Configure axes 001-004 with ROBOT_GROUP_ARM_SPANS_DEG and axis 005 with ROBOT_GRIPPER_SPAN_DEG"
#endif
#define ROBOT_GROUP_SPAN_DEG_BY_ID {ROBOT_GROUP_ARM_SPANS_DEG, ROBOT_GRIPPER_SPAN_DEG}
#endif
/* 使用逐轴查询/监听的分档预设；纯发送预设有独立的档位门控。 */
#define SERVO_ROBOT_GEAR_ISOLATION (ROBOT_CONTROL_ENABLE && !ROBOT_SERVO_TELEMETRY_ENABLE && !SERVO_FASHIONSTAR_GRIPPER && !ROBOT_FACTORY_GROUPS)
/* 台架监测与普通分档整机默认通过 USB 镜像 UART7 接收；置 0 关闭镜像。 */
#ifndef SERVO_RX_TRACE_ENABLE
#define SERVO_RX_TRACE_ENABLE (SERVO_STATUS_ONLY || SERVO_ROBOT_GEAR_ISOLATION)
#endif
#if (SERVO_RX_TRACE_ENABLE != 0 && SERVO_RX_TRACE_ENABLE != 1) || (SERVO_RX_TRACE_ENABLE && !SERVO_STATUS_ONLY && !SERVO_ROBOT_GEAR_ISOLATION)
#error "Servo RX tracing requires the servo monitor or the gear-isolated robot profile"
#endif
#if SERVO_FASHIONSTAR_GRIPPER && !ROBOT_CONTROL_ENABLE
#error "Fashion Star gripper requires robot control"
#endif
#if SERVO_FASHIONSTAR_GRIPPER
#define SERVO_GRIPPER_MODEL "U25-M"
/* 当前共线台架：测试夹爪时暂停众灵轮询，避免另一协议反复打断二进制接收。 */
#ifndef FS_GRIPPER_BENCH_ISOLATION
#define FS_GRIPPER_BENCH_ISOLATION 1
#endif
/* 空载试验先使用 10° 合拢行程和 2.5 W 指令。机构装好后按实测标定方向及行程。 */
#ifndef FS_GRIPPER_TRAVEL_DDEG
#define FS_GRIPPER_TRAVEL_DDEG 100
#endif
#define FS_GRIPPER_POWER_MW 2500U
#else
#define SERVO_GRIPPER_MODEL "ZP25S"
#define FS_GRIPPER_BENCH_ISOLATION 0
#endif
/* 先逐台配置 ID，再并联。这里只描述设备，不向舵机写 ID/波特率/模式/PID。
 * ID3 肩关节以 P1500 为中心。270° 位置模式下向内取整，90° 对应 666 P。 */
#define SERVO_DEVICE_TABLE \
    {1U, "ZP30", 500U, 2500U}, \
    {2U, "ZP35", 500U, 2500U}, \
    {3U, "ZP45", 834U, 2166U}, \
    {4U, "ZP25S", 500U, 2500U}, \
    {5U, SERVO_GRIPPER_MODEL, 500U, 2500U}
/* 500～2500 是协议范围，装配后仍需按实测机械行程逐轴标定。 */
#define SERVO_QUEUE_SIZE 16U
#define SERVO_RX_RING_SIZE 256U
#define SERVO_TX_TIMEOUT_MS 20U
#define SERVO_REPLY_TIMEOUT_MS 20U
#define SERVO_MODE_REPLY_TIMEOUT_MS 100U
#define SERVO_MODE_PROBE_TIMEOUT_MS 1000U
#define SERVO_POLL_SLOT_MS 10U
#define SERVO_POLL_PERIOD_MS 50U
#define SERVO_METADATA_RETRY_MS 1000U /* UART7 全总线的后台模式/版本补读间隔。 */
#define SERVO_OFFLINE_RETRY_MS 1000U
#define SERVO_FAIL_LIMIT 3U
#if SERVO_ROBOT_GEAR_ISOLATION || ROBOT_FACTORY_GROUPS
/* 普通整机仍每 20 ms 计算目标；每轴 MOVE 最短间隔和遥控帧的名义 T 为 40 ms。 */
#define SERVO_MOVE_INTERVAL_MS 40U
#define SERVO_POSITION_STALE_MS 300U
#else
#define SERVO_MOVE_INTERVAL_MS 20U
#define SERVO_POSITION_STALE_MS (SERVO_FASHIONSTAR_GRIPPER ? 350U : 200U)
#endif
#define SERVO_RECOVERY_QUIET_MS 30U
#define SERVO_BUS_GAP_MS 1U
#define SERVO_TASK_FLAG 1U
#if (SERVO_BUS_ENABLE != 0 && SERVO_BUS_ENABLE != 1) || (SERVO_USB_DEBUG_ENABLE != 0 && SERVO_USB_DEBUG_ENABLE != 1)
#error "Invalid servo enable switch"
#endif
#if (SERVO_RC_ENABLE != 0 && SERVO_RC_ENABLE != 1) || (SERVO_RC_TELEMETRY_ENABLE != 0 && SERVO_RC_TELEMETRY_ENABLE != 1)
#error "Invalid servo RC switch"
#endif
#endif
