/* 在 HAL 发送入口检查 UART7，并在打包、接收和发送完成之间注入遥控切档。 */
#define main legacy_servo_main
#define HAL_UART_Transmit_IT fixture_uart_transmit
#define HAL_UART_Abort fixture_uart_abort
#include "servo_test.c"
#undef HAL_UART_Abort
#undef HAL_UART_Transmit_IT
#undef main
#include "robot_control.h"

#define ID_BIT(id) (1U << ((id)-1U))
#define MIDDLE_IDS (ID_BIT(2) | ID_BIT(3))
#define LOWER_IDS (ID_BIT(1) | ID_BIT(4) | ID_BIT(5))

static Fxi6x_Data rc = {.valid=true, .received=true};
static uint32_t wire_generation;
static unsigned position_tx[5], mode_tx[5], move_tx[5], stop_tx[5], injected_switches;
static unsigned last_move_pulse[5], rc_moves_while_peer_stopping;
static bool observe_metadata_order, observe_peer_stop;
static uint32_t first_prad_ms[5], last_move_ms[5];
static unsigned queried;
static bool upper_retired, switch_on_build, switch_on_reply, delay_move_build;

static bool observe_rc_moves, paired_moves;
static unsigned rc_move_count[5], last_rc_p[5], last_wire_p[5];
static uint32_t last_rc_move_ms[5];
static bool expire_during_build;
static unsigned uart_aborts;
static bool latch_error_before_send;
static unsigned frames_before_latch;

int HAL_UART_Abort(UART_HandleTypeDef *uart)
{
    ++uart_aborts;
    return fixture_uart_abort(uart);
}

static RobotControlState frame(int gear)
{
    rc.switch_c=gear;
    rc.last_valid_ms=tick;
    ++rc.frame_count;
    Fxi6x_OnFrame(&rc);
    return RobotControl_Get(tick);
}

/* 检查每个送达 HAL 的帧，包括失败的发送尝试和非运动命令。 */
int HAL_UART_Transmit_IT(UART_HandleTypeDef *h,const uint8_t *p,uint16_t n)
{
    assert(n>=6U && p[0]=='#' && p[1]=='0' && p[2]=='0' && p[3]>='1' && p[3]<='5');
    const unsigned id=(unsigned)(p[3]-'0'), bit=ID_BIT(id), slot=id-1U;
    const bool prad=n==9U && !memcmp(p+4,"PRAD!",5U);
    const bool move=n==15U && p[4]=='P' && p[9]=='T';
    const bool stop=n==9U && !memcmp(p+4,"PDST!",5U);
    const bool mode=n==9U && !memcmp(p+4,"PMOD!",5U);
    const bool metadata=mode || (n==8U && !memcmp(p+4,"PID!",4U)) ||
        (n==9U && !memcmp(p+4,"PVER!",5U));
    const RobotControlState control=RobotControl_Get(tick);
    const unsigned allowed=control.mode==ROBOT_ARM ? MIDDLE_IDS :
        control.mode==ROBOT_WRIST ? LOWER_IDS : control.mode==ROBOT_DRIVE ? ID_BIT(5) : 0U;
    if (!control.ready || !(allowed&bit) || (control.mode==ROBOT_DRIVE && (!prad || upper_retired))) {
        fprintf(stderr,"Illegal UART7 frame at %lu ms in mode %d: %.*s\n",
                (unsigned long)tick,control.mode,n,(const char *)p);
        assert(0);
    }
    if(control.generation!=wire_generation) {
        wire_generation=control.generation;
        queried=0U;
    }
    if(move || (observe_metadata_order && metadata)) {
        const ServoState s=state((uint8_t)id);
        assert((queried&bit) && s.position_seen && s.position_ms>first_prad_ms[slot]);
    }
    const int result=fixture_uart_transmit(h,p,n);
    if(result!=HAL_OK)return result;
    if(prad) {
        if(!(queried&bit))first_prad_ms[slot]=tick;
        queried|=bit;
        ++position_tx[slot];
    }
    if(mode)++mode_tx[slot];
    if(move) {
        assert(sscanf(tx+5,"%4u",&last_move_pulse[slot])==1);
        if(move_tx[slot])assert(tick-last_move_ms[slot]>=40U);
        if(observe_rc_moves) {
            const unsigned pulse=last_move_pulse[slot];
            assert(!strcmp(tx+9,"T0040!"));
            assert(pulse==last_rc_p[slot] && pulse!=last_wire_p[slot]);
            last_wire_p[slot]=pulse;
            const unsigned peer=id==2U ? 2U : 1U;
            paired_moves|=move_tx[peer] && tick-last_move_ms[peer]<40U;
        }
        last_move_ms[slot]=tick;
        ++move_tx[slot];
    }
    if(stop)++stop_tx[slot];
    return result;
}

ServoResult __real_Servo_RcMovePulse(uint8_t,uint16_t,uint16_t,uint32_t *);
ServoResult __wrap_Servo_RcMovePulse(uint8_t id,uint16_t pulse,uint16_t duration,uint32_t *ticket)
{
    const ServoResult result=__real_Servo_RcMovePulse(id,pulse,duration,ticket);
    if(observe_peer_stop && id==1U && result==SERVO_QUEUED) {
        const unsigned stopping=Servo_RcStopPending();
        assert(!(stopping&ID_BIT(1)));
        if(stopping&(ID_BIT(4)|ID_BIT(5)))++rc_moves_while_peer_stopping;
    }
    if(observe_rc_moves) {
        assert((id==2U || id==3U) && result==SERVO_QUEUED);
        const unsigned slot=id-1U;
        if(rc_move_count[slot])assert(tick-last_rc_move_ms[slot]==20U);
        last_rc_move_ms[slot]=tick;
        last_rc_p[slot]=pulse;
        ++rc_move_count[slot];
    }
    return result;
}

size_t __real_Zp_Build(char *,size_t,ZpOperation,uint8_t,uint16_t,uint16_t);
size_t __wrap_Zp_Build(char *out,size_t capacity,ZpOperation op,uint8_t id,uint16_t position,uint16_t time_ms)
{
    const size_t n=__real_Zp_Build(out,capacity,op,id,position,time_ms);
    if(latch_error_before_send && op==ZP_POSITION && id==2U) {
        assert(rx_byte && (uart7_regs.CR3&USART_CR3_EIE));
        latch_error_before_send=false;
        frames_before_latch=tx_count;
        uart7_regs.ISR|=USART_ISR_FE;
        uart7_irq_pending=true;
    }
    if(expire_during_build && op==ZP_MOVE && id==2U) {
        /* 模拟总线任务在发送前被抢占，遥控仍有新帧，位置恰好过期。 */
        expire_during_build=false;
        const uint32_t measured=state(2).position_ms;
        while(tick-measured<SERVO_POSITION_STALE_MS) {
            ++tick;
            if(tick%10U==0)frame(rc.switch_c);
        }
    }
    if(delay_move_build && op==ZP_MOVE && id==2U) {
        delay_move_build=false;
        tick+=7U;
    }
    if(switch_on_build && op==ZP_POSITION && id==3U && !depth && !mask) {
        switch_on_build=false;
        ++injected_switches;
        assert(frame(ROBOT_SWITCH_DOWN).mode==ROBOT_WAIT);
    }
    return n;
}

uint16_t __real_ServoUart_Read(uint8_t *,uint16_t);
uint16_t __wrap_ServoUart_Read(uint8_t *out,uint16_t capacity)
{
    const uint16_t n=__real_ServoUart_Read(out,capacity);
    if(switch_on_reply && n==10U && !memcmp(out,"#003P",5U) && !depth && !mask) {
        switch_on_reply=false;
        ++injected_switches;
        assert(frame(ROBOT_SWITCH_DOWN).mode==ROBOT_WAIT);
    }
    return n;
}

static void operate(unsigned duration)
{
    while(duration--) {
        if(tick%10U==0)frame(rc.switch_c);
        run(1);
    }
}

static void fresh(uint8_t id)
{
    const ServoState s=state(id);
    assert(s.online && tick-s.position_ms<SERVO_POSITION_STALE_MS);
}

static void wait_for_tx(const char *command)
{
    for(unsigned elapsed=0;elapsed<1500U;++elapsed) {
        if(tx_pending && !strcmp(tx,command))return;
        operate(1);
    }
    fprintf(stderr,"No UART7 TX for %s\n",command);
    assert(0);
}

static void assert_targets_clear(unsigned ids)
{
    for(uint8_t id=1;id<=5;++id)
        if(ids&ID_BIT(id))assert(state(id).target==0U);
}

static void test_move_cadence(void)
{
    modes[2]=3U;
    assert(Servo_Init());
    frame(ROBOT_SWITCH_MIDDLE);
    operate(600);
    assert(state(2).mode_valid && state(2).mode==1U);
    assert(state(3).mode_valid && state(3).mode==3U);
    assert(!move_tx[1] && !move_tx[2]);

    observe_rc_moves=true;
    rc.rocker_l_h=rc.rocker_l_v=660;
    operate(1000);
    rc.rocker_l_h=rc.rocker_l_v=0;
    operate(100);
    /* 满杆 1 秒走 30°，两种跨度分别对应 222 P 和 333 P。 */
    assert(paired_moves && positions[1]==1722U && positions[2]==1833U);
    ServoSnapshot snapshot;
    Servo_CopySnapshot(&snapshot);
    assert(snapshot.coalesced>0U && !snapshot.queued);
    for(unsigned slot=1;slot<=2;++slot) {
        assert(rc_move_count[slot]==50U && last_wire_p[slot]==last_rc_p[slot]);
        assert(move_tx[slot]<rc_move_count[slot]);
    }

    const unsigned elbow_moves=move_tx[1], shoulder_moves=move_tx[2];
    const unsigned elbow_queries=position_tx[1], shoulder_queries=position_tx[2];
    operate(1000);
    assert(move_tx[1]==elbow_moves && move_tx[2]==shoulder_moves);
    assert(position_tx[1]-elbow_queries==20U && position_tx[2]-shoulder_queries==20U);
    fresh(2);
    fresh(3);
}

static void test_move_during_query(void)
{
    assert(Servo_Init());
    frame(ROBOT_SWITCH_MIDDLE);
    operate(300);
    fresh(3);
    wait_for_tx("#002PRAD!");
    const unsigned before=tx_count;
    const uint32_t last_read=state(2).position_ms;

    drop_tc=true;
    for(uint16_t pulse=1600; pulse<=1800; pulse+=100) {
        assert(Servo_RcMovePulse(3,pulse,40,NULL)==SERVO_QUEUED);
        operate(3);
        assert(tx_pending && tx_count==before);
    }
    drop_tc=false;
    reply_mask&=~ID_BIT(2);
    operate(6);
    assert(!tx_pending && rx_byte && tx_count==before && state(2).position_ms==last_read);

    positions[1]=1520;
    reply_mask|=ID_BIT(2);
    feed("#002P1520!");
    operate(1);
    assert(state(2).position==1520U && state(2).position_ms>last_read);
    wait_for_tx("#003P1800T0040!");
    assert(move_tx[2]==1U);
    operate(100);
    assert(move_tx[2]==1U && positions[2]==1800U);
}

static void test_local_rejection(void)
{
    assert(Servo_Init());
    frame(ROBOT_SWITCH_MIDDLE);
    operate(600);
    fresh(2);
    uint32_t ticket;
    const unsigned initial_aborts=uart_aborts;
    expire_during_build=true;
    assert(Servo_RcMovePulse(2,1700,40,&ticket)==SERVO_QUEUED);
    for(unsigned i=0;i<100U && expire_during_build;++i)operate(1);
    assert(!expire_during_build && !move_tx[1]);
    assert(state(2).last_ticket==ticket && state(2).last_result==SERVO_OFFLINE);
    assert(uart_aborts==initial_aborts && RobotControl_Get(tick).ready);
    const unsigned sent=tx_count;
    operate(SERVO_RECOVERY_QUIET_MS-1U);
    assert(tx_count>sent);
}

static void test_move_across_generations(void)
{
    assert(Servo_Init());
    frame(ROBOT_SWITCH_MIDDLE);
    operate(300);

    delay_move_build=true;
    assert(Servo_RcMovePulse(2,1700,40,NULL)==SERVO_QUEUED);
    wait_for_tx("#002P1700T0040!");
    assert(!delay_move_build);
    assert(Servo_RcMovePulse(2,1750,40,NULL)==SERVO_QUEUED);
    wait_for_tx("#002P1750T0040!");

    const uint32_t sent_at=tick;
    assert(frame(ROBOT_SWITCH_DOWN).mode==ROBOT_WAIT);
    assert(frame(ROBOT_SWITCH_MIDDLE).mode==ROBOT_WAIT);
    operate(ROBOT_SWITCH_STABLE_MS);
    assert(frame(ROBOT_SWITCH_MIDDLE).mode==ROBOT_ARM);
    wait_for_tx("#002PRAD!");
    run(2);
    assert(tick-sent_at<40U);
    assert(Servo_RcMovePulse(2,1800,40,NULL)==SERVO_QUEUED);
    wait_for_tx("#002P1800T0040!");
}

static void test_position_age(void)
{
    assert(Servo_Init());
    frame(ROBOT_SWITCH_MIDDLE);
    operate(300);
    wait_for_tx("#002PRAD!");
    run(2);
    const uint32_t last_read=state(2).position_ms;
    assert(last_read==tick);
    reply_mask&=~ID_BIT(2);
    for(unsigned elapsed=0;elapsed<299U && state(2).online;++elapsed)operate(1);
    assert(!state(2).online && state(2).failures==3U && tick-last_read<300U);

    reply_mask|=ID_BIT(2);
    wait_for_tx("#002PRAD!");
    run(2);
    assert(state(2).online && state(2).position_ms==tick && !state(2).failures);

    /* 模拟总线任务延迟，遥控继续收帧，不累积回读失败。 */
    const uint32_t recovered_at=tick;
    reply_mask&=~ID_BIT(2);
    while(tick-recovered_at<290U) {
        tick+=10U;
        frame(ROBOT_SWITCH_MIDDLE);
    }
    tick+=8U;
    operate(1);
    assert(state(2).online && !state(2).failures);
    assert(Servo_RcMovePulse(2,1700,40,NULL)==SERVO_QUEUED);
    operate(1);
    assert(tick-state(2).position_ms==300U && !state(2).online && !state(2).failures);
    assert(Servo_RcMovePulse(2,1700,40,NULL)!=SERVO_QUEUED);
    operate(50);
    assert(!move_tx[1]);
}

static void enter_lower_from_upper(void)
{
    positions[4]=1400U;
    assert(Servo_Init());
    frame(ROBOT_SWITCH_UP);
    wait_for_tx("#005PRAD!");
    run(2);
    assert(state(5).position==1400U);
    upper_retired=true;
}

static RobotControlState start_lower_motion(void)
{
    rc.rocker_l_v=250;
    rc.rocker_l_h=-250;
    rc.rocker_r_v=0;
    assert(frame(ROBOT_SWITCH_DOWN).mode==ROBOT_WAIT);
    const uint32_t switched_at=tick;
    for(unsigned elapsed=0;elapsed<150U;++elapsed) {
        operate(1);
        if(state(1).position_ms>switched_at && state(4).position_ms>switched_at &&
           state(5).position_ms>switched_at)break;
    }
    for(uint8_t id=1;id<=5;++id) {
        if(!(LOWER_IDS&ID_BIT(id)))continue;
        fresh(id);
        assert(state(id).position_ms>switched_at);
    }

    const RobotControlState control=RobotControl_Get(tick);
    assert(control.ready && control.mode==ROBOT_WRIST);
    const unsigned grip_moves=move_tx[4];
    operate(10);
    rc.rocker_r_v=660;
    operate(220);
    assert(move_tx[4]>grip_moves);
    return control;
}

static void assert_same_control(RobotControlState initial)
{
    const RobotControlState current=RobotControl_Get(tick);
    assert(current.ready && current.mode==initial.mode &&
           current.generation==initial.generation && current.ready_count==initial.ready_count);
}

static void watch_active_axes(RobotControlState control,unsigned active,unsigned duration)
{
    for(unsigned elapsed=0;elapsed<duration;++elapsed) {
        operate(1);
        assert_same_control(control);
        for(uint8_t id=1;id<=5;++id) {
            if(!(active&ID_BIT(id)))continue;
            fresh(id);
            assert(move_tx[id-1U] && tick-last_move_ms[id-1U]<SERVO_POSITION_STALE_MS);
        }
    }
}

static void test_metadata_fairness(void)
{
    mode_reply_mask=0U;
    observe_metadata_order=true;
    enter_lower_from_upper();

    const RobotControlState first=start_lower_motion();
    watch_active_axes(first,LOWER_IDS,4200U);
    unsigned prior_mode_tx[5];
    memcpy(prior_mode_tx,mode_tx,sizeof(prior_mode_tx));
    for(uint8_t id=1;id<=5;++id) {
        if(!(LOWER_IDS&ID_BIT(id)))continue;
        const ServoState s=state(id);
        assert(s.id_seen && s.version_valid && !s.mode_valid && !s.failures);
        assert(mode_tx[id-1U]>0U && stop_tx[id-1U]==0U);
    }
    assert(position_tx[1]==0U && position_tx[2]==0U);

    rc.rocker_l_v=rc.rocker_l_h=rc.rocker_r_v=0;
    assert(frame(ROBOT_SWITCH_MIDDLE).mode==ROBOT_WAIT);
    operate(150);
    assert(RobotControl_Get(tick).mode==ROBOT_ARM);
    positions[4]=1400U;
    const RobotControlState reentry=start_lower_motion();
    assert(reentry.generation!=first.generation && reentry.ready_count==first.ready_count);
    watch_active_axes(reentry,LOWER_IDS,4200U);
    for(uint8_t id=1;id<=5;++id) {
        if(!(LOWER_IDS&ID_BIT(id)))continue;
        assert(mode_tx[id-1U]>prior_mode_tx[id-1U] && stop_tx[id-1U]==0U);
        assert(!state(id).mode_valid && !state(id).failures);
    }
}

static void test_axis_failures(void)
{
    enter_lower_from_upper();
    const RobotControlState control=start_lower_motion();
    watch_active_axes(control,LOWER_IDS,200U);
    assert(state(4).target!=0U && state(5).target!=0U);
    observe_peer_stop=true;

    /* Keep all sticks held while the first axis, then a second axis, loses feedback. */
    reply_mask&=~ID_BIT(4);
    watch_active_axes(control,ID_BIT(1)|ID_BIT(5),420U);
    assert(!state(4).online && state(4).target==0U && stop_tx[3]==1U);
    assert(Servo_RcMovePulse(4,2100U,SERVO_MOVE_INTERVAL_MS,NULL)!=SERVO_QUEUED);
    const unsigned failed_wrist_moves=move_tx[3];
    const unsigned wrist_queries=position_tx[3];

    reply_mask&=~ID_BIT(5);
    watch_active_axes(control,ID_BIT(1),420U);
    assert(!state(5).online && state(5).target==0U && stop_tx[4]==1U);
    assert(Servo_RcMovePulse(5,2100U,SERVO_MOVE_INTERVAL_MS,NULL)!=SERVO_QUEUED);
    const unsigned failed_grip_moves=move_tx[4];
    const unsigned grip_queries=position_tx[4];

    watch_active_axes(control,ID_BIT(1),1500U);
    assert(position_tx[3]>wrist_queries && position_tx[4]>grip_queries);
    assert(move_tx[3]==failed_wrist_moves && move_tx[4]==failed_grip_moves);
    assert(stop_tx[0]==0U && stop_tx[3]==1U && stop_tx[4]==1U);
    assert(rc_moves_while_peer_stopping>0U && !Servo_RcStopPending());

    /* Reconnect without changing gear or stick; the first MOVE must use the new PRAD. */
    const uint32_t restored_at=tick;
    positions[3]=1850U;
    reply_mask|=ID_BIT(4);
    for(unsigned elapsed=0;elapsed<1500U && move_tx[3]==failed_wrist_moves;++elapsed)
        watch_active_axes(control,ID_BIT(1),1U);
    const ServoState recovered=state(4);
    assert(move_tx[3]==failed_wrist_moves+1U && recovered.online);
    assert(recovered.position_ms>restored_at && recovered.position==1850U && !recovered.failures);
    assert(last_move_pulse[3]<1850U && last_move_pulse[3]>=1830U);
    assert(move_tx[4]==failed_grip_moves && !state(5).online);
    assert(position_tx[1]==0U && position_tx[2]==0U);

    /* SBUS failsafe must invalidate the gear and clear even the healthy axis's queue. */
    assert(Servo_RcMovePulse(1,2100U,SERVO_MOVE_INTERVAL_MS,NULL)==SERVO_QUEUED);
    Servo_RcStopMask(ID_BIT(4));
    assert(Servo_RcStopPending()&ID_BIT(4));
    rc.failsafe=true;
    const RobotControlState lost=frame(ROBOT_SWITCH_DOWN);
    assert(!lost.ready && lost.mode==ROBOT_WAIT && lost.generation!=control.generation);
    const unsigned before=tx_count;
    operate(400);
    assert(tx_count==before && !Servo_RcStopPending());
    assert_targets_clear(LOWER_IDS);
    ServoSnapshot snapshot;
    Servo_CopySnapshot(&snapshot);
    assert(!snapshot.queued);
}

static void test_rx_noise(void)
{
    assert(Servo_Init());
    frame(ROBOT_SWITCH_MIDDLE);
    operate(300);
    rc.rocker_l_h=-250;
    rc.rocker_l_v=250;
    operate(100);
    wait_for_tx("#003PRAD!");
    run(2);
    const RobotControlState control=RobotControl_Get(tick);
    const unsigned before_noise=tx_count;
    const unsigned prior_moves[]={move_tx[1],move_tx[2]};
    ServoSnapshot initial;
    Servo_CopySnapshot(&initial);
    assert(control.ready && control.mode==ROBOT_ARM);
    assert(!tx_pending && initial.device[2].position_ms==tick);
    assert(prior_moves[0] && prior_moves[1]);
    for(unsigned slot=1;slot<=2;++slot) {
        assert(initial.device[slot].online && initial.device[slot].target);
        assert(!initial.device[slot].failures);
    }

    for(unsigned elapsed=0;elapsed<SERVO_POSITION_STALE_MS+60U;++elapsed) {
        if(tick%10U==0)frame(rc.switch_c);
        ++tick;
        bus_step();
        feed("?");
        Servo_Process(tick);
        Campus_UsbProcess();
        assert_same_control(control);
    }
    ServoSnapshot blocked;
    Servo_CopySnapshot(&blocked);
    assert(tx_count==before_noise && blocked.uart.last_rx_ms==tick);
    assert(blocked.rx_quiet_waiting && blocked.rx_quiet_wait_ms>=SERVO_POSITION_STALE_MS);
    assert(blocked.rx_quiet_wait_max_ms>=blocked.rx_quiet_wait_ms);
    for(unsigned slot=1;slot<=2;++slot) {
        const ServoState *s=&blocked.device[slot];
        const uint32_t last_position=initial.device[slot].position_ms;
        assert(!s->online && !s->target && !s->failures);
        assert(s->position_ms==last_position && s->position_age_ms==blocked.now_ms-last_position);
        assert(s->position_age_ms>=SERVO_POSITION_STALE_MS);
    }
    assert(!blocked.device[0].position_seen && blocked.device[0].position_age_ms==UINT32_MAX);

    const uint32_t quiet_at=tick;
    for(unsigned elapsed=0;elapsed<160U;++elapsed) {
        operate(1);
        assert_same_control(control);
    }
    ServoSnapshot resumed;
    Servo_CopySnapshot(&resumed);
    assert(!resumed.rx_quiet_waiting && !resumed.rx_quiet_wait_ms);
    assert(resumed.rx_quiet_wait_max_ms>=blocked.rx_quiet_wait_max_ms);
    for(unsigned slot=1;slot<=2;++slot) {
        assert(resumed.device[slot].online && resumed.device[slot].position_ms>quiet_at);
        assert(resumed.device[slot].position_age_ms<SERVO_POSITION_STALE_MS);
        assert(move_tx[slot]>prior_moves[slot-1U]);
    }
    assert(!position_tx[0] && !position_tx[3] && !position_tx[4]);
}

static ServoSnapshot bus_snapshot(void)
{
    ServoSnapshot s;
    Servo_CopySnapshot(&s);
    return s;
}

static void assert_uart_quiet(uint32_t fault_at,unsigned attempts,unsigned aborts,unsigned sent)
{
    const ServoSnapshot s=bus_snapshot();
    assert(s.uart.quiesced && !s.uart.ready && !s.uart.transmitting);
    assert(s.uart.first_error_ms==fault_at && s.uart_recovery_attempts==attempts);
    assert(uart_aborts==aborts && tx_count==sent && !uart7_irq_enabled);
    assert(!(uart7_regs.CR1&(USART_CR1_TE|USART_CR1_RE|USART_CR1_TCIE|USART_CR1_RXNEIE_RXFNEIE)));
    assert(!(uart7_regs.CR3&USART_CR3_EIE));
}

static void assert_uart_rearmed(unsigned attempts,unsigned aborts,unsigned sent)
{
    const ServoSnapshot s=bus_snapshot();
    assert(s.uart.ready && !s.uart.quiesced && !s.uart.transmitting);
    assert(s.uart_recovery_attempts==attempts && uart_aborts==aborts && tx_count==sent);
    assert(uart7_irq_enabled && !uart7_irq_pending && receive_mode && rx_byte && !tx_pending);
    assert(!(uart7_regs.CR1&USART_CR1_TE) && (uart7_regs.CR1&USART_CR1_RE));
    assert(!(uart7_regs.ISR&(USART_ISR_TC|USART_ISR_RXNE_RXFNE|USART_ISR_FE|USART_ISR_NE|USART_ISR_ORE)));
}

static void test_uart_fault_window(void)
{
    assert(Servo_Init());
    frame(ROBOT_SWITCH_MIDDLE);
    operate(300);
    reply_mask&=~ID_BIT(2);
    wait_for_tx("#002PRAD!");
    operate(2);
    const ServoState previous=state(2);
    feed("#002P17");
    operate(1); /* The owner holds a partial frame; its suffix stays in the RX ring. */
    feed("50");
    const uint32_t fault_at=tick;
    const unsigned sent=tx_count, aborts=uart_aborts, arms=uart7_rx_arms;
    ServoUartStatus before, fault;
    ServoUart_CopyStatus(&before);
    fixture_wire_rx('!',USART_ISR_FE|USART_ISR_ORE);
    ServoUart_CopyStatus(&fault);
    assert(fault.quiesced && !fault.ready && !uart7_irq_enabled);
    assert(fault.errors==before.errors+1U && fault.first_error_ms==fault_at);
    assert(!rx_byte && uart7_rx_arms==arms); /* The errored byte cannot rearm reception. */

    /* Delay the owner independently of the physical fault timestamp. */
    tick+=3U;
    Servo_Process(tick);
    assert_uart_quiet(fault_at,0U,aborts,sent);
    for(unsigned elapsed=4U;elapsed<SERVO_RECOVERY_QUIET_MS;++elapsed) {
        operate(1);
        fixture_wire_rx(0U,USART_ISR_FE|USART_ISR_NE);
        assert_uart_quiet(fault_at,0U,aborts,sent);
    }
    assert(uart7_irq_pending && uart7_rx_arms==arms);
    assert(bus_snapshot().uart.errors==fault.errors);
    assert(state(2).position_ms==previous.position_ms && state(2).replies==previous.replies);
    assert(state(2).online && state(2).failures==previous.failures+1U);

    positions[1]=1850U;
    reply_mask|=ID_BIT(2);
    operate(1);
    assert(tick-fault_at==SERVO_RECOVERY_QUIET_MS);
    assert_uart_rearmed(1U,aborts+1U,sent);
    assert(uart7_rx_arms==arms+1U && bus_snapshot().uart.tx_done_ms==before.tx_done_ms);

    wait_for_tx("#002PRAD!");
    operate(2);
    assert(state(2).position==1850U && state(2).position_ms>fault_at && !state(2).failures);
    assert(bus_snapshot().uart_recovery_attempts==1U && uart_aborts==aborts+1U);
}

static void test_uart_rearm_retry(void)
{
    assert(Servo_Init());
    frame(ROBOT_SWITCH_MIDDLE);
    operate(300);
    rc.rocker_l_h=660;
    for(unsigned elapsed=0U;elapsed<200U;++elapsed) {
        if(tx_pending && strlen(tx)==15U && tx[3]=='2')break;
        operate(1);
    }
    assert(tx_pending && strlen(tx)==15U && tx[3]=='2');
    const unsigned sent=tx_count, aborts=uart_aborts, arms=uart7_rx_arms;
    const unsigned prior_moves=move_tx[1];
    const uint32_t last_tc=bus_snapshot().uart.tx_done_ms;
    drop_tc=true;
    operate(SERVO_TX_TIMEOUT_MS-1U);
    uart7_regs.ISR|=USART_ISR_TC;
    uart7_irq_pending=true;
    operate(1);
    assert(bus_snapshot().uart.transmitting); /* Give a pending hardware TC the deadline tick. */
    operate(1); /* A pending TC with no callback cannot defer the watchdog indefinitely. */
    const uint32_t fault_at=tick;
    assert_uart_quiet(fault_at,0U,aborts,sent);
    assert(!state(2).online && !state(2).target);

    /* An old TC and a byte may have latched while the NVIC line was masked. */
    fixture_wire_rx('!',USART_ISR_FE);
    fixture_uart_dispatch();
    assert(uart7_irq_pending && uart7_rx_arms==arms);
    uart_unavailable=true;
    operate(SERVO_RECOVERY_QUIET_MS-1U);
    assert_uart_quiet(fault_at,0U,aborts,sent);
    operate(1);
    assert_uart_quiet(fault_at,1U,aborts+1U,sent);
    assert(uart7_rx_arms==arms+1U && !uart7_irq_pending);

    fixture_wire_rx(0U,USART_ISR_NE);
    uart_unavailable=false;
    operate(SERVO_RECOVERY_QUIET_MS-1U);
    assert_uart_quiet(fault_at,1U,aborts+1U,sent);
    drop_tc=false;
    positions[1]=1850U;
    operate(1);
    assert_uart_rearmed(2U,aborts+2U,sent);
    assert(tick-fault_at==2U*SERVO_RECOVERY_QUIET_MS && uart7_rx_arms==arms+2U);
    assert(bus_snapshot().uart.tx_done_ms==last_tc);
    for(unsigned elapsed=0U;elapsed<350U && move_tx[1]==prior_moves;++elapsed)operate(1);
    assert(move_tx[1]==prior_moves+1U);
    fresh(2);
    assert(state(2).position==1850U && state(2).position_ms>fault_at);
    assert(last_move_pulse[1]>1850U && last_move_pulse[1]<=1860U);
    assert(bus_snapshot().uart_recovery_attempts==2U);
}

static void test_uart_tc_pending(void)
{
    assert(Servo_Init());
    frame(ROBOT_SWITCH_MIDDLE);
    operate(300);
    wait_for_tx("#002PRAD!");
    const unsigned aborts=uart_aborts, sent=tx_count, replies=state(2).replies;
    drop_tc=true;
    operate(SERVO_TX_TIMEOUT_MS-1U);
    uart7_regs.ISR|=USART_ISR_TC;
    uart7_irq_pending=true;
    operate(1);
    assert(bus_snapshot().uart.transmitting && uart7_irq_pending);
    assert(uart_aborts==aborts && tx_count==sent && !bus_snapshot().uart_recovery_attempts);
    tx_pending=false;
    fixture_uart_dispatch();
    feed("#002P1860!");
    drop_tc=false;
    operate(1);
    assert(state(2).replies==replies+1U && state(2).position==1860U);
    assert(bus_snapshot().uart.ready && uart_aborts==aborts);
}

static void test_uart_pending_rx_error(void)
{
    assert(Servo_Init());
    frame(ROBOT_SWITCH_MIDDLE);
    operate(300);
    const unsigned aborts=uart_aborts;
    latch_error_before_send=true;
    for(unsigned elapsed=0U;elapsed<100U && latch_error_before_send;++elapsed)operate(1);
    assert(!latch_error_before_send && uart7_irq_pending);
    const uint32_t fault_at=tick;
    assert_uart_quiet(fault_at,0U,aborts,frames_before_latch);
    operate(SERVO_RECOVERY_QUIET_MS-1U);
    assert_uart_quiet(fault_at,0U,aborts,frames_before_latch);
    operate(1);
    assert_uart_rearmed(1U,aborts+1U,frames_before_latch);
}

static void test_uart_fault_gear_cut(void)
{
    assert(Servo_Init());
    frame(ROBOT_SWITCH_MIDDLE);
    operate(300);
    reply_mask&=~ID_BIT(2);
    wait_for_tx("#002PRAD!");
    assert(Servo_RcMovePulse(3,1900U,40U,NULL)==SERVO_QUEUED);
    tick+=2U;
    bus_step(); /* TC is pending in the driver; the owner has not consumed it. */
    assert(!tx_pending && rx_byte);
    const uint32_t fault_at=tick;
    const unsigned sent=tx_count, aborts=uart_aborts;
    const unsigned old_elbow=position_tx[1], old_shoulder=position_tx[2];
    fixture_wire_rx(0U,USART_ISR_FE);
    Servo_Process(tick);
    operate(5);
    assert(frame(ROBOT_SWITCH_DOWN).mode==ROBOT_WAIT);
    operate(SERVO_RECOVERY_QUIET_MS-6U);
    assert_uart_quiet(fault_at,0U,aborts,sent);
    assert_targets_clear(MIDDLE_IDS);
    assert(!bus_snapshot().queued && !Servo_RcStopPending());

    operate(1);
    assert_uart_rearmed(1U,aborts+1U,sent);
    operate(160);
    assert(RobotControl_Get(tick).mode==ROBOT_WRIST && position_tx[0] && position_tx[3]);
    assert(position_tx[1]==old_elbow && position_tx[2]==old_shoulder && !move_tx[2]);
    assert(!state(3).target && bus_snapshot().uart_recovery_attempts==1U);
}

static void test_uart_init_failure_wrap(void)
{
    tick=UINT32_MAX-14U;
    const uint32_t fault_at=tick;
    uart_unavailable=true;
    assert(!Servo_Init());
    assert_uart_quiet(fault_at,0U,1U,0U);
    assert(uart7_rx_arms==1U);
    Servo_Process(tick);
    operate(SERVO_RECOVERY_QUIET_MS-1U);
    assert_uart_quiet(fault_at,0U,1U,0U);
    uart_unavailable=false;
    operate(1);
    assert(tick==15U);
    assert_uart_rearmed(1U,2U,0U);
    assert(uart7_rx_arms==2U);
}

static void test_uart_no_reply(bool valid_nul,bool fault_in_guard)
{
    assert(Servo_Init());
    frame(ROBOT_SWITCH_MIDDLE);
    operate(300);
    reply_mask&=~ID_BIT(2);
    wait_for_tx("#002PRAD!");
    operate(2);
    const ServoSnapshot before=bus_snapshot();
    const ServoState previous=state(2);
    const unsigned aborts=uart_aborts, sent=tx_count;
    operate(1);
    const uint32_t nul_at=tick;
    if(valid_nul)fixture_wire_rx(0U,0U);
    Servo_Process(tick);
    assert(bus_snapshot().uart.rx_bytes==before.uart.rx_bytes+(unsigned)valid_nul);
    assert(bus_snapshot().uart.ready && bus_snapshot().uart.errors==before.uart.errors);
    operate(SERVO_REPLY_TIMEOUT_MS-1U);
    assert(state(2).timeouts==previous.timeouts+1U && state(2).failures==previous.failures+1U);

    operate(1);
    const uint32_t late_at=tick;
    const char late_reply[]="#002P1800!";
    feed(late_reply);
    operate(SERVO_RECOVERY_QUIET_MS-2U);
    const ServoSnapshot quiet=bus_snapshot();
    assert(tx_count==sent && quiet.uart.ready && !quiet.uart.quiesced && uart7_irq_enabled);
    assert(uart_aborts==aborts && !quiet.uart_recovery_attempts && quiet.uart.errors==before.uart.errors);
    assert(quiet.uart.rx_bytes==before.uart.rx_bytes+(unsigned)valid_nul+sizeof(late_reply)-1U);
    assert(state(2).position_ms==previous.position_ms && state(2).replies==previous.replies);
#if SERVO_RX_TRACE_ENABLE
    ServoRxTraceBlock trace;
    bool saw_late=false,saw_nul=false;
    while(ServoUart_TakeTrace(&trace)) {
        if(trace.first_ms==nul_at && trace.length==1U && trace.bytes[0]==0U)saw_nul=true;
        if(trace.first_ms==late_at && trace.length==sizeof(late_reply)-1U &&
           !memcmp(trace.bytes,late_reply,trace.length)) {
            assert(!strcmp(trace.last_tx,"#002PRAD!") && trace.tx_done_ms==before.uart.tx_done_ms);
            saw_late=true;
        }
    }
    assert(saw_late && saw_nul==valid_nul);
#else
    (void)nul_at;
    (void)late_at;
#endif
    if(fault_in_guard) {
        /* A physical fault at the end of the passive wait starts its own full window. */
        const uint32_t fault_at=tick;
        fixture_wire_rx(0U,USART_ISR_FE);
        Servo_Process(tick);
        assert_uart_quiet(fault_at,0U,aborts,sent);
        operate(SERVO_RECOVERY_QUIET_MS-1U);
        assert_uart_quiet(fault_at,0U,aborts,sent);
        operate(1);
        assert_uart_rearmed(1U,aborts+1U,sent);
    }
    reply_mask|=ID_BIT(2);
    operate(110);
    fresh(2);
    assert(bus_snapshot().uart_recovery_attempts==(unsigned)fault_in_guard);
    assert(uart_aborts==aborts+(unsigned)fault_in_guard);
}

static void test_scope(void)
{
    assert(Servo_Init());
    Servo_RcStopMask(LOWER_IDS | MIDDLE_IDS);
    run(300);
    assert(tx_count==0U && !Servo_RcStopPending());

    /* 无上档基准直接进入下档，腕轴 004 离线期间 001 继续工作，005 只读。 */
    reply_mask=ID_BIT(1) | ID_BIT(5);
    positions[4]=1700;
    rc.rocker_l_v=660;
    rc.rocker_l_h=-660;
    rc.rocker_r_v=660;
    frame(ROBOT_SWITCH_DOWN);
    for(unsigned i=0;i<12U;++i) {
        operate(150);
        fresh(1);
    }
    assert(position_tx[0]>5U && position_tx[3]>1U && position_tx[4]>5U);
    assert(move_tx[0]>20U && move_tx[3]==0U && move_tx[4]==0U && positions[4]==1700U);

    reply_mask|=ID_BIT(4);
    rc.rocker_r_v=0;
    operate(100);
    rc.rocker_r_v=-660;
    operate(1300);
    assert(move_tx[3]>5U && positions[0]>1500U && positions[3]<1500U);
    (void)Servo_RcMovePulse(5,1800,SERVO_RC_PERIOD_MS,NULL);
    operate(100);
    assert(move_tx[4]==0U && state(5).target==0U);
    rc.rocker_l_v=0;
    rc.rocker_l_h=0;
    const unsigned lower_moves=move_tx[0]+move_tx[3];
    assert(Servo_RcMovePulse(1,2000,SERVO_RC_PERIOD_MS,NULL)==SERVO_QUEUED);
    Servo_RcStopMask(ID_BIT(4));
    assert(Servo_RcStopPending()&ID_BIT(4));
    (void)Servo_Stop(4,NULL);
    (void)Servo_RequestPosition(5,NULL);
    assert(frame(ROBOT_SWITCH_MIDDLE).mode==ROBOT_WAIT);
    const unsigned before=tx_count;
    operate(ROBOT_SWITCH_STABLE_MS-1U);
    assert(tx_count==before && !Servo_RcStopPending());
    assert_targets_clear(LOWER_IDS);

    /* CH2 只控制肩 003。CH4 只控制肘 002，离线的同组设备不阻塞肩。 */
    reply_mask=ID_BIT(3);
    rc.rocker_l_v=-660;
    rc.rocker_l_h=0;
    for(unsigned i=0;i<10U;++i) {
        operate(150);
        fresh(3);
    }
    assert(position_tx[1]>1U && move_tx[1]==0U && positions[2]<1500U);
    assert(move_tx[0]+move_tx[3]==lower_moves && stop_tx[3]==0U);
    rc.rocker_l_v=0;
    rc.rocker_l_h=660;
    const unsigned before_neutral=move_tx[2];
    frame(ROBOT_SWITCH_MIDDLE);
    /* 回中前至多一条肩轴目标还在等待发送，也可能先等离线回读结束。 */
    operate(SERVO_MOVE_INTERVAL_MS+SERVO_REPLY_TIMEOUT_MS+SERVO_RECOVERY_QUIET_MS+2U*SERVO_BUS_GAP_MS);
    const unsigned shoulder_moves=move_tx[2];
    assert(shoulder_moves-before_neutral<=1U);
    reply_mask|=ID_BIT(2);
    operate(1350);
    assert(move_tx[2]==shoulder_moves && move_tx[1]>5U && positions[1]>1500U);

    /* 链路失效后的 WAIT 保持总线静默，且撤销同组挂起的停止。 */
    Servo_RcStopMask(MIDDLE_IDS);
    rc.failsafe=true;
    assert(frame(ROBOT_SWITCH_MIDDLE).mode==ROBOT_WAIT);
    const unsigned before_loss=tx_count;
    run(500);
    assert(tx_count==before_loss && !Servo_RcStopPending());
    assert_targets_clear(MIDDLE_IDS);
}

static void test_grip(void)
{
    reply_mask=ID_BIT(1) | ID_BIT(4);
    positions[4]=1400;
    assert(Servo_Init());
    rc.rocker_r_v=660;
    frame(ROBOT_SWITCH_UP);
    wait_for_tx("#005PRAD!");
    run(2);
    feed("#004P1550!");
    operate(150);
    assert(!state(5).position_seen && !state(4).position_seen && move_tx[4]==0U);

    /* 上档的在途回包跨档后失效。下档回读虽成功，仍不能作为开爪基准。 */
    wait_for_tx("#005PRAD!");
    reply_mask|=ID_BIT(5);
    assert(frame(ROBOT_SWITCH_DOWN).mode==ROBOT_WAIT);
    run(2);
    assert(!state(5).position_seen);
    rc.rocker_r_v=0;
    operate(300);
    assert(state(5).position_seen && state(5).position==1400U);
    rc.rocker_r_v=660;
    operate(400);
    assert(move_tx[4]==0U);

    assert(frame(ROBOT_SWITCH_UP).mode==ROBOT_WAIT);
    const unsigned before_retry=position_tx[4];
    for(unsigned elapsed=0;elapsed<1700U && position_tx[4]==before_retry;++elapsed)operate(1);
    assert(tx_pending && !strcmp(tx,"#005PRAD!") && RobotControl_Get(tick).mode==ROBOT_DRIVE);
    run(2);
    assert(state(5).position_seen && state(5).position==1400U);
    upper_retired=true;
    const unsigned upper_queries=position_tx[4];
    uint32_t mode_ticket;
    (void)Servo_RequestPosition(5,NULL);
    (void)Servo_RequestModeProbe(5,&mode_ticket);
    (void)Servo_Stop(5,NULL);
    (void)Servo_Pause(4,NULL);
    (void)Servo_SetTorque(3,false,NULL);
    (void)Servo_Resume(2,NULL);
    operate(1400);
    assert(position_tx[4]==upper_queries);

    frame(ROBOT_SWITCH_DOWN);
    operate(300);
    assert(move_tx[4]==0U); /* 满杆上电后须先经过零闭合比例。 */
    rc.rocker_r_v=0;
    operate(50);
    rc.rocker_r_v=330;
    operate(3500);
    const uint16_t held=(1400U+ROBOT_GRIPPER_CLOSED_P)/2U;
    assert(positions[4]==held && state(5).target==held);
    assert(Servo_RcMovePulse(5,2200,SERVO_RC_PERIOD_MS,NULL)==SERVO_QUEUED);
    assert(frame(ROBOT_SWITCH_UP).mode==ROBOT_WAIT);
    operate(500);
    assert(positions[4]==held && state(5).target==0U && stop_tx[4]==0U);

    positions[4]=held-100U; /* 实测位置偏离已发送给舵机的夹持目标。 */
    rc.rocker_r_v=0;
    frame(ROBOT_SWITCH_DOWN);
    const unsigned prior_moves=move_tx[4];
    operate(300);
    assert(state(5).position==held-100U && state(5).target==0U && move_tx[4]==prior_moves);
    const int pickup=(held-100U-1400U)*660U/(ROBOT_GRIPPER_CLOSED_P-1400U);
    rc.rocker_r_v=pickup-2;
    operate(150);
    assert(move_tx[4]==prior_moves);
    rc.rocker_r_v=pickup+8;
    operate(300);
    assert(move_tx[4]>prior_moves && positions[4]>held-100U && positions[4]<held);
}

static void test_tc(void)
{
    assert(Servo_Init());
    frame(ROBOT_SWITCH_MIDDLE);
    operate(300);
    fresh(2);
    fresh(3);
    assert(Servo_RcMovePulse(3,1750,SERVO_RC_PERIOD_MS,NULL)==SERVO_QUEUED);
    wait_for_tx("#003P1750T0020!");
    assert(Servo_RcMovePulse(2,1800,SERVO_RC_PERIOD_MS,NULL)==SERVO_QUEUED);
    Servo_RcStopMask(ID_BIT(3));
    assert(frame(ROBOT_SWITCH_DOWN).mode==ROBOT_WAIT);
    const unsigned prior_count=tx_count;
    operate(ROBOT_SWITCH_STABLE_MS-1U);
    assert(tx_count==prior_count && positions[2]==1750U && positions[1]==1500U);
    assert_targets_clear(MIDDLE_IDS);
    assert(!Servo_RcStopPending());

    frame(ROBOT_SWITCH_MIDDLE);
    const unsigned before=moves;
    operate(300);
    assert(moves==before && positions[2]==1750U);
    assert_targets_clear(MIDDLE_IDS);
    const unsigned elbow_queries=position_tx[1], shoulder_queries=position_tx[2];
    for(unsigned elapsed=0;elapsed<1000U;++elapsed) {
        operate(1);
        fresh(2);
        fresh(3);
    }
    assert(position_tx[1]-elbow_queries>=18U && position_tx[1]-elbow_queries<=21U);
    assert(position_tx[2]-shoulder_queries>=18U && position_tx[2]-shoulder_queries<=21U);
    rc.rocker_l_v=660;
    for(unsigned elapsed=0;elapsed<500U && moves==before;++elapsed)operate(1);
    assert(moves>before && positions[2]>1750U && positions[2]<1770U);

    rc.rocker_l_v=0;
    operate(100);
    const uint16_t before_timeout=positions[2];
    const unsigned stops_before_timeout=stop_tx[2];
    drop_move_tc=true;
    assert(Servo_RcMovePulse(3,1800,SERVO_RC_PERIOD_MS,NULL)==SERVO_QUEUED);
    wait_for_tx("#003P1800T0020!");
    assert(frame(ROBOT_SWITCH_DOWN).mode==ROBOT_WAIT);
    operate(5);
    assert(frame(ROBOT_SWITCH_MIDDLE).mode==ROBOT_WAIT);
    operate(500);
    drop_move_tc=false;
    assert(positions[2]==before_timeout && stop_tx[2]==stops_before_timeout);
    assert_targets_clear(MIDDLE_IDS);
    fresh(2);
    fresh(3);

    run(ROBOT_LINK_TIMEOUT_MS);
    assert(RobotControl_Get(tick).mode==ROBOT_WAIT);
    const unsigned lost_tx=tx_count;
    operate(ROBOT_LINK_MIN_MS-1U);
    assert(tx_count==lost_tx);
}

static void test_reply(void)
{
    assert(Servo_Init());
    frame(ROBOT_SWITCH_MIDDLE);
    operate(300);
    fresh(3);
    const uint32_t original_position_ms=state(3).position_ms;
    positions[2]=1820U;
    switch_on_reply=true;
    for(unsigned elapsed=0;elapsed<500U && switch_on_reply;++elapsed)operate(1);
    assert(injected_switches==1U && state(3).position_ms==original_position_ms);
    assert_targets_clear(MIDDLE_IDS);

    /* 快速拨回原档，匹配旧事务的迟到包和错 ID 不能解除本代轴的 PRAD 门槛。 */
    reply_mask&=~ID_BIT(3);
    rc.rocker_l_v=660;
    assert(frame(ROBOT_SWITCH_MIDDLE).mode==ROBOT_WAIT);
    feed("#003P1850!");
    wait_for_tx("#003PRAD!");
    run(2);
    feed("#005P1600!#002P1600!");
    operate(SERVO_REPLY_TIMEOUT_MS+SERVO_RECOVERY_QUIET_MS+5U);
    assert(move_tx[2]==0U && state(3).position_ms==original_position_ms);

    reply_mask|=ID_BIT(3);
    for(unsigned elapsed=0;elapsed<1600U && move_tx[2]==0U;++elapsed)operate(1);
    assert(move_tx[2]>0U && state(3).position==1820U);
    operate(2);
    assert(positions[2]>1820U && positions[2]<1840U);
}

static void test_before_send(void)
{
    assert(Servo_Init());
    frame(ROBOT_SWITCH_MIDDLE);
    operate(300);
    fresh(3);
    const unsigned before=position_tx[2];
    switch_on_build=true;
    for(unsigned elapsed=0;elapsed<500U && switch_on_build;++elapsed)operate(1);
    assert(injected_switches==1U && position_tx[2]==before);
    operate(300);
    assert(position_tx[0]>0U && position_tx[3]>0U && position_tx[4]>0U);
}

static bool assert_trace_lines(void)
{
    bool lost=false;
    for(const char *line=output;*line;) {
        assert(!strncmp(line,"SERVO_RX ",9));
        const char *end=strchr(line,'\n');
        const char *gap=strstr(line," lost=");
        assert(end && gap && gap<end);
        unsigned missing;
        assert(sscanf(gap," lost=%u",&missing)==1);
        lost|=missing>0U;
        line=end+1;
    }
    return lost;
}

static void test_usb_monitor(bool expect_trace)
{
    const uint8_t noise[]={0x00,0xff,'\r','\n','?'};
    usb.ready=true;
    assert(Servo_Init());
    for(unsigned i=0;i<sizeof(noise);++i) {
        assert(rx_byte);
        *rx_byte=noise[i];
        rx_byte=NULL;
        HAL_UART_RxCpltCallback(&huart7);
    }
    run(10);
    assert(tx_count==0U);
    if(expect_trace)
        assert(strstr(output,"seq=0 n=5 first_ms=0 last_ms=0 tx=NA tc_ms=NA dt_ms=NA lost=0 HEX=00 FF 0D 0A 3F ASCII=....?\n"));

    positions[1]=1498;
    frame(ROBOT_SWITCH_MIDDLE);
    operate(300);
    fresh(2);
    fresh(3);
    assert(state(2).position==1498);
    if(expect_trace) {
        const char *query=strstr(output,"tx=#002PRAD! ");
        assert(query);
        const char *reply=strstr(query,"dt_ms=0 lost=0 HEX=23 30 30 32 50 31 34 39 38 21 ASCII=#002P1498!\n");
        assert(reply && reply<strchr(query,'\n'));
    }

    host_input("servo_sta");
    operate(1);
    host_input("tus\r\nservo_test_003_1\nservo_move 003 1800 20\nservo_stop 002\n"
               "servo_torque 003 0\nservo_position_mode 2\nservo_mode_probe 003\nmotor_status\n");
    input("servo_status\nservo_move 002 1700 20\nmotor_status\n");
    operate(500);
    assert(!usb_rx_len && !motor_status_requests && !moves);
    assert(!stop_tx[1] && !stop_tx[2] && !mode_writes[1] && !mode_writes[2]);
    assert(positions[1]==1498 && positions[2]==1500);
    assert(!state(2).last_ticket && !state(3).last_ticket);
    assert_targets_clear(MIDDLE_IDS);
    if(expect_trace)assert(!assert_trace_lines());
    else assert(!output_len);
}

#if SERVO_RX_TRACE_ENABLE
static void test_usb_backpressure(void)
{
    usb.ready=true;
    usb_hold=true;
    assert(Servo_Init());
    frame(ROBOT_SWITCH_MIDDLE);
    operate(300);
    assert(usb_len && !output_len);
    const uint32_t first_ticket=usb_seq;
    const unsigned before_poll_2=position_tx[1], before_poll_3=position_tx[2];
    rc.rocker_l_v=330;
    for(unsigned i=0;i<SERVO_TRACE_BLOCKS+5U;++i) {
        operate(SERVO_POLL_PERIOD_MS);
        fresh(2);
        fresh(3);
    }
    assert(usb_seq==first_ticket && usb_len && !output_len);
    assert(position_tx[1]>before_poll_2 && position_tx[2]>before_poll_3);
    assert(move_tx[2]>20U && positions[2]>1500U && positions[1]==1500U);

    rc.rocker_l_v=0;
    usb_hold=false;
    operate((SERVO_TRACE_BLOCKS+5U)*4U);
    assert(strstr(output,"SERVO_RX seq=0 ")==output && assert_trace_lines());
}
#endif

int main(int argc,char **argv)
{
    assert(argc==2);
    if(!strcmp(argv[1],"move_cadence"))test_move_cadence();
    else if(!strcmp(argv[1],"move_during_query"))test_move_during_query();
    else if(!strcmp(argv[1],"move_generations"))test_move_across_generations();
    else if(!strcmp(argv[1],"local_rejection"))test_local_rejection();
    else if(!strcmp(argv[1],"position_age"))test_position_age();
    else if(!strcmp(argv[1],"metadata_fairness"))test_metadata_fairness();
    else if(!strcmp(argv[1],"axis_failures"))test_axis_failures();
    else if(!strcmp(argv[1],"rx_noise"))test_rx_noise();
    else if(!strcmp(argv[1],"uart_fault_window"))test_uart_fault_window();
    else if(!strcmp(argv[1],"uart_rearm_retry"))test_uart_rearm_retry();
    else if(!strcmp(argv[1],"uart_gear_cut"))test_uart_fault_gear_cut();
    else if(!strcmp(argv[1],"uart_tc_pending"))test_uart_tc_pending();
    else if(!strcmp(argv[1],"uart_rx_pending"))test_uart_pending_rx_error();
    else if(!strcmp(argv[1],"uart_init_wrap"))test_uart_init_failure_wrap();
    else if(!strcmp(argv[1],"uart_no_reply"))test_uart_no_reply(false,false);
    else if(!strcmp(argv[1],"uart_valid_nul"))test_uart_no_reply(true,false);
    else if(!strcmp(argv[1],"uart_fault_after_timeout"))test_uart_no_reply(false,true);
    else if(!strcmp(argv[1],"scope"))test_scope();
    else if(!strcmp(argv[1],"grip"))test_grip();
    else if(!strcmp(argv[1],"tc"))test_tc();
    else if(!strcmp(argv[1],"reply"))test_reply();
    else if(!strcmp(argv[1],"before_send"))test_before_send();
    else if(!strcmp(argv[1],"usb"))test_usb_monitor(true);
    else if(!strcmp(argv[1],"usb_off"))test_usb_monitor(false);
#if SERVO_RX_TRACE_ENABLE
    else if(!strcmp(argv[1],"usb_backpressure"))test_usb_backpressure();
#endif
    else assert(0);
    assert(!depth && !mask);
    printf("PASS: RobotControl UART7 gear %s\n",argv[1]);
    return 0;
}
