/* 复用四轮 CAN 仿真，把真正的 CH9 输入送入整机底盘任务和灯光任务。 */
#define main bench_fixture_main
#define vTaskDelayUntil bench_delay
#define Can_Send bench_send
#define osDelay bench_os_delay
#define Led_SetRGB bench_led
#define HAL_FDCAN_GetRxMessage bench_receive
#include "four_motor_app_test.c"
#undef main
#undef vTaskDelayUntil
#undef Can_Send
#undef osDelay
#undef Led_SetRGB
#undef HAL_FDCAN_GetRxMessage
#include "robot_control.h"

static void frames(void)
{
    Fxi6x_Data rc={.valid=true,.received=true,.last_valid_ms=now,.frame_count=now+1,
        .switch_a=1,.switch_c=now<100?ROBOT_SWITCH_UP:now<200?ROBOT_SWITCH_MIDDLE:ROBOT_SWITCH_DOWN,
        .rocker_l_v=((now>=70 && now<90) || now>=200) ? 330 : ROBOT_CHASSIS_DEADBAND,
        .rocker_l_h=now>=200 ? -330 : 0,
        .rocker_r_h=now%20U==0 ? MECANUM_TURN_DEADBAND : -MECANUM_TURN_DEADBAND};
    if ((now>=90 && now<100) || (now>=200 && !(now>=240 && now<250)))
        rc.rocker_r_h=MECANUM_TURN_DEADBAND+60;
    if(now<=300 && now%10U==0) Fxi6x_OnFrame(&rc);
}

HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *handle, uint32_t fifo,
                                       FDCAN_RxHeaderTypeDef *header, uint8_t *data)
{
    HAL_StatusTypeDef status = bench_receive(handle, fifo, header, data);
    if (now >= 100 && now < 400) {
        /* 换档和下档转向杆回中时，四轮仍有转速。 */
        const uint16_t rpm = (uint16_t)(int16_t)-150;
        data[2] = (uint8_t)(rpm >> 8);
        data[3] = (uint8_t)rpm;
    }
    return status;
}

bool Can_Send(uint32_t id,const uint8_t *bytes,uint8_t size)
{
    assert(id==0x200 && size==8 && !depth);
    ++tx_count;
    for(unsigned i=0;i<4;++i) {
        int16_t current=(int16_t)((uint16_t)bytes[i*2]<<8|bytes[i*2+1]);
        if(now>=70 && now<90) assert((i%2==0)?current>0:current<0);
        else if ((now>=90 && now<100) || (!ROBOT_FACTORY_GROUPS && now>=230 && now<400)) assert(current>0);
        else assert(current==0);
    }
    return true;
}

static void check_chassis_snapshot(void)
{
    CampusMotorDebugSnapshot snapshot;
    Campus_CopyMotorDebug(&snapshot);
    const bool upper = now >= 60 && now < 100;
    const bool wrist = now >= 230 && now < 400;
    const bool enabled = upper || (wrist && !ROBOT_FACTORY_GROUPS);
    unsigned expected_run_id = now >= 60 ? 1U : 0U;
    if (!ROBOT_FACTORY_GROUPS && now >= 230) ++expected_run_id;
    if (wrist) assert(RobotControl_Get(now).mode == ROBOT_WRIST);
    assert(snapshot.active_mask == 0x0F);
    assert(snapshot.mecanum_mode == enabled);
    assert(snapshot.running_mask == (enabled ? 0x0F : 0));
    assert(snapshot.run_id == expected_run_id);
    for (unsigned i=0; i<4; ++i) {
        const CampusMotorWheelSnapshot *wheel = &snapshot.wheel[i];
        assert(wheel->input.robot_drive_enabled == enabled);
        if (now >= 100 && now < 400) assert(fabsf(wheel->input.speed) > 0.5f);
        if (!enabled) {
            assert(wheel->input.lateral_stick == 0 && wheel->input.turn_stick == 0);
            assert(wheel->input.target_rad_s == 0.0f);
            assert(wheel->control.command_raw == 0 && wheel->control.integral_a == 0.0f);
            assert(wheel->control.target == 0.0f && wheel->control.output_a == 0.0f);
        }
        if ((upper && now >= 90) || (enabled && wrist && !(now >= 240 && now < 250)))
            assert(i % 2 == 0 ? wheel->input.target_rad_s > 0.0f : wheel->input.target_rad_s < 0.0f);
        if (enabled && wrist && now >= 240 && now < 250) {
            assert(wheel->input.robot_drive_neutral && wheel->input.target_rad_s == 0.0f);
            assert(wheel->control.output_a * wheel->input.speed < 0.0f);
        }
    }
}

void vTaskDelayUntil(TickType_t *wake,TickType_t delta)
{
    check_chassis_snapshot();
    *wake+=delta;now=*wake;
    if(now==420)longjmp(done,1);
    frames();
    for(rx_slot=0;rx_slot<4;++rx_slot){pending=1;HAL_FDCAN_RxFifo0Callback(&hfdcan1,0);}
}
static bool tone;
static unsigned beeps;
void Buzzer_Set(bool enabled)
{
    tone=enabled;
    if(enabled)++beeps;
}
bool Led_SetRGB(uint8_t r,uint8_t g,uint8_t b)
{
    RobotControlState s=RobotControl_Get(now);
    if(s.mode==ROBOT_WAIT)assert(r && !g && !b);
    if(s.mode==ROBOT_DRIVE)assert(!r && g && !b);
    if(s.mode==ROBOT_ARM)assert(!r && !g && b);
    if(s.mode==ROBOT_WRIST)assert(!r && g && b);
    return true;
}
int32_t osDelay(uint32_t n)
{
    if(now>=50 && now<150)assert(tone);
    if(now>=150)assert(!tone);
    now+=n;
    frames();
    if(now>=420)longjmp(done,1);
    return 0;
}
int main(void)
{
    Campus_Init();
    if(!setjmp(done))Campus_ChassisTask(NULL);
    assert(tx_count==420 && !depth);
    now=0; Fxi6x_OnStreamBreak(); frames();
    if(!setjmp(done))Campus_StatusTask(NULL);
    assert(beeps==1 && !tone && !depth);
    puts(ROBOT_FACTORY_GROUPS ?
         "PASS: factory groups drive and turn in upper gear, zero current in wrist gear with moving wheels" :
         "PASS: standard robot upper drive and wrist turn/braking, 100 ms RC loss, mode LEDs and buzzer");
    return 0;
}
