#include "servo_app.h"
#include "servo_usb.h"
#include "flash_tasks.h"
#include "usb_app.h"
#include "campus_app.h"
#include "usb_serial.h"
#include "usart.h"
#include "cmsis_os2.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#if SERVO_FASHIONSTAR_GRIPPER
#include "fs_servo.h"
#endif

static USART_TypeDef uart7_regs;
UART_HandleTypeDef huart7={.id=7,.Instance=&uart7_regs},huart5={.id=5};
static bool uart7_irq_enabled=true,uart7_irq_pending;
static unsigned uart7_rx_arms;
static uint32_t tick,mask; static unsigned depth;
static bool receive_mode,tx_pending,drop_tc,drop_move_tc,fail_tx;
static bool uart_unavailable;
static uint8_t *rx_byte;
static char tx[65]; static uint32_t tx_due;
static unsigned tx_count,moves,reply_mask=31;
static unsigned mode_writes[5], mode_reply_mask=31, drop_first_mode_read;
static unsigned mode_reads;
static unsigned field_reply_mask; /* 这些模拟设备使用实物录到的两种回包。 */
static unsigned slow_mode_reply_mask;
static uint32_t slow_reply_due;
static char slow_reply[32];
static uint16_t positions[5]={1500,1500,1500,1500,1500};
static unsigned modes[5]={1,1,1,1,1};
#if SERVO_FASHIONSTAR_GRIPPER
static unsigned fs_moves, fs_holds, fs_queries, fs_misses_after_zp, fs_misses;
#endif
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *);
void Bsp_UnhandledUartError(UART_HandleTypeDef *);
uint32_t HAL_GetTick(void){return tick;}
uint32_t __get_PRIMASK(void){return mask;}
void __disable_irq(void){mask=1;}
void __set_PRIMASK(uint32_t p){mask=p;}
void test_enter(void){++depth;}
void test_exit(void){assert(depth);--depth;}
osThreadId_t osThreadGetId(void){return (void *)1;}
uint32_t osThreadFlagsSet(osThreadId_t t,uint32_t f){(void)t;return f;}
uint32_t osThreadFlagsWait(uint32_t f,uint32_t o,uint32_t n){(void)f;(void)o;(void)n;return 0;}
int32_t osDelay(uint32_t n){(void)n;return 0;}
void HAL_NVIC_EnableIRQ(int irq){assert(irq==UART7_IRQn);uart7_irq_enabled=true;}
void HAL_NVIC_DisableIRQ(int irq){assert(irq==UART7_IRQn);uart7_irq_enabled=false;}
void HAL_NVIC_ClearPendingIRQ(int irq){assert(irq==UART7_IRQn);uart7_irq_pending=false;}
void fixture_uart_request(UART_HandleTypeDef *h,uint32_t request)
{
    assert(h==&huart7);
    if(request&UART_RXDATA_FLUSH_REQUEST) {
        CLEAR_BIT(uart7_regs.ISR,USART_ISR_RXNE_RXFNE);
        uart7_regs.RDR=0U;
    }
}
int HAL_UART_AbortReceive(UART_HandleTypeDef *h)
{
    assert(h==&huart7);
    CLEAR_BIT(uart7_regs.CR1,USART_CR1_RXNEIE_RXFNEIE|USART_CR1_PEIE);
    CLEAR_BIT(uart7_regs.CR3,USART_CR3_EIE|USART_CR3_RXFTIE);
    rx_byte=NULL;
    return HAL_OK;
}
int HAL_UART_Abort(UART_HandleTypeDef *h)
{
    assert(h==&huart7);
    CLEAR_BIT(uart7_regs.CR1,USART_CR1_TCIE|USART_CR1_TXEIE_TXFNFIE);
    CLEAR_BIT(uart7_regs.CR3,USART_CR3_TXFTIE);
    tx_pending=false;
    h->ErrorCode=HAL_UART_ERROR_NONE;
    return HAL_UART_AbortReceive(h);
}
int HAL_HalfDuplex_EnableReceiver(UART_HandleTypeDef *h)
{
    assert(h==&huart7);
    CLEAR_BIT(uart7_regs.CR1,USART_CR1_TE);
    uart7_regs.CR1|=USART_CR1_RE;
    receive_mode=true;
    return HAL_OK;
}
int HAL_HalfDuplex_EnableTransmitter(UART_HandleTypeDef *h)
{
    assert(h==&huart7&&!rx_byte);
    CLEAR_BIT(uart7_regs.CR1,USART_CR1_RE);
    uart7_regs.CR1|=USART_CR1_TE;
    receive_mode=false;
    return HAL_OK;
}
int HAL_UART_Receive_IT(UART_HandleTypeDef *h,uint8_t *p,uint16_t n)
{
    assert(h==&huart7&&receive_mode&&!rx_byte&&n==1);
    ++uart7_rx_arms;
    if(uart_unavailable)return HAL_ERROR;
    h->ErrorCode=HAL_UART_ERROR_NONE;
    uart7_regs.CR1|=USART_CR1_RXNEIE_RXFNEIE|USART_CR1_PEIE;
    uart7_regs.CR3|=USART_CR3_EIE;
    rx_byte=p;
    return HAL_OK;
}
int HAL_UART_Transmit_IT(UART_HandleTypeDef *h,const uint8_t *p,uint16_t n)
{
    assert(h==&huart7&&!receive_mode&&!tx_pending);
#if SERVO_FASHIONSTAR_GRIPPER
    if (p[0]==0x12) {
        assert(n>=6U && n<sizeof(tx));
        memcpy(tx,p,n);tx[n]=0;tx_pending=true;tx_due=tick+2;++tx_count;
        return HAL_OK;
    }
#endif
    assert(n>=2U && n<sizeof(tx) && p[n-1U]=='!');
    assert(!memchr(p,'\r',n) && !memchr(p,'\n',n));
    if(fail_tx && n==15U && p[9]=='T'){fail_tx=false;return HAL_ERROR;} /* Fail the motion, not an intervening due query. */
    CLEAR_BIT(uart7_regs.ISR,USART_ISR_TC);
    uart7_regs.CR1|=USART_CR1_TCIE;
    memcpy(tx,p,n);tx[n]=0;tx_pending=true;tx_due=tick+2;++tx_count;
#if SERVO_STATUS_ONLY && !SERVO_JOG_TEST_ENABLE
    assert(n >= 4 && (!strcmp(tx+4,"PID!") || !strcmp(tx+4,"PVER!") ||
                      !strcmp(tx+4,"PMOD!") || !strcmp(tx+4,"PRAD!")));
#endif
    assert(!strstr(tx,"#255")&&!strstr(tx,"PBD")&&!strstr(tx,"PP"));
    return HAL_OK;
}
#if SERVO_ROBOT_GEAR_ISOLATION
static void fixture_uart_dispatch(void)
{
    if(!uart7_irq_enabled || !uart7_irq_pending || mask)return;
    uart7_irq_pending=false;
    const uint32_t cr1=uart7_regs.CR1, cr3=uart7_regs.CR3, isr=uart7_regs.ISR;
    const bool receive_pending=(isr&USART_ISR_RXNE_RXFNE) && (cr1&USART_CR1_RXNEIE_RXFNEIE);
    uint32_t enabled_errors=0U;
    if(cr1&USART_CR1_PEIE)enabled_errors|=USART_ISR_PE;
    if(cr1&USART_CR1_RXNEIE_RXFNEIE)enabled_errors|=USART_ISR_ORE;
    if(cr3&USART_CR3_EIE)enabled_errors|=USART_ISR_FE|USART_ISR_NE|USART_ISR_ORE;
    const uint32_t rx_errors=isr&enabled_errors;
    if(rx_errors) {
        /* HAL sets ErrorCode before invoking the receive callback for an errored RDR. */
        huart7.ErrorCode|=rx_errors;
        CLEAR_BIT(uart7_regs.ISR,rx_errors);
    }
    if(receive_pending) {
        assert(rx_byte);
        *rx_byte=uart7_regs.RDR;
        rx_byte=NULL;
        CLEAR_BIT(uart7_regs.ISR,USART_ISR_RXNE_RXFNE);
        CLEAR_BIT(uart7_regs.CR1,USART_CR1_RXNEIE_RXFNEIE|USART_CR1_PEIE);
        CLEAR_BIT(uart7_regs.CR3,USART_CR3_EIE);
        HAL_UART_RxCpltCallback(&huart7);
    }
    if(rx_errors) {
        const bool blocking=huart7.ErrorCode&HAL_UART_ERROR_ORE;
        if(blocking)(void)HAL_UART_AbortReceive(&huart7);
        Bsp_UnhandledUartError(&huart7);
        if(!blocking)huart7.ErrorCode=HAL_UART_ERROR_NONE;
    } else if(!receive_pending && (isr&USART_ISR_TC) && (cr1&USART_CR1_TCIE)) {
        CLEAR_BIT(uart7_regs.CR1,USART_CR1_TCIE);
        HAL_UART_TxCpltCallback(&huart7);
    }
}
static void fixture_wire_rx(uint8_t value,uint32_t errors)
{
    if(uart7_regs.ISR&USART_ISR_RXNE_RXFNE)errors|=USART_ISR_ORE;
    else uart7_regs.RDR=value;
    uart7_regs.ISR|=USART_ISR_RXNE_RXFNE|errors;
    uart7_irq_pending=true;
    fixture_uart_dispatch();
}
#endif
static void feed(const char *p)
{
    while(*p && rx_byte) {
#if SERVO_ROBOT_GEAR_ISOLATION
        fixture_wire_rx((uint8_t)*p++,0U);
#else
        *rx_byte=(uint8_t)*p++;rx_byte=NULL;HAL_UART_RxCpltCallback(&huart7);
#endif
    }
}
#if SERVO_FASHIONSTAR_GRIPPER
static unsigned checksum8(const uint8_t *bytes,unsigned size)
{
    unsigned value=0;
    for (unsigned i=0;i<size;++i) value+=bytes[i];
    return value&255U;
}

static void fashionstar_step(const uint8_t *frame)
{
    assert(frame[0]==0x12 && frame[1]==0x4C && frame[4]==5U);
    assert(checksum8(frame,4U+frame[3])==frame[4U+frame[3]]);
    if (fs_misses) {
        assert(frame[2]==0x0A);
        --fs_misses;
        return;
    }
    if (frame[2]==0x08) {
        assert(frame[3]==7U && frame[7]==SERVO_RC_PERIOD_MS && frame[8]==0U);
        assert(((unsigned)frame[9]|((unsigned)frame[10]<<8))==FS_GRIPPER_POWER_MW);
        const unsigned word=(unsigned)frame[5]|((unsigned)frame[6]<<8);
        const int angle=word>=32768U ? (int)word-65536 : (int)word;
        assert(angle>=-1800 && angle<=1800);
        positions[4]=FsServo_PulseFromAngle(angle);
        ++fs_moves; ++moves;
    } else if (frame[2]==0x18) {
        assert(frame[3]==4U && frame[5]==0x11U);
        ++fs_holds;
    } else {
        assert(frame[2]==0x0A && frame[3]==1U);
        ++fs_queries;
        if (!(reply_mask&16U)) return;
        const uint16_t angle=(uint16_t)FsServo_AngleFromPulse(positions[4]);
        uint8_t response[]={0x05,0x1C,0x0A,3U,5U,(uint8_t)angle,(uint8_t)(angle>>8),0};
        response[7]=(uint8_t)checksum8(response,7U);
        for (unsigned i=0;i<sizeof(response);++i) {
            assert(rx_byte);
            *rx_byte=response[i];rx_byte=NULL;HAL_UART_RxCpltCallback(&huart7);
        }
    }
}
#endif
static void bus_step(void)
{
    if(slow_reply[0] && (int32_t)(tick-slow_reply_due)>=0) {
        feed(slow_reply);
        slow_reply[0]=0;
    }
    if(!tx_pending||drop_tc||(drop_move_tc && strlen(tx)==15U && tx[9]=='T')||(int32_t)(tick-tx_due)<0)return;
    tx_pending=false;
#if SERVO_ROBOT_GEAR_ISOLATION
    uart7_regs.ISR|=USART_ISR_TC;
    uart7_irq_pending=true;
    fixture_uart_dispatch();
    if(!uart7_irq_enabled)return;
#else
    HAL_UART_TxCpltCallback(&huart7);
#endif
    assert(receive_mode&&rx_byte);
#if SERVO_FASHIONSTAR_GRIPPER
    if ((uint8_t)tx[0]==0x12) { fashionstar_step((const uint8_t *)tx); return; }
    assert(strncmp(tx,"#005",4)!=0);
    fs_misses=fs_misses_after_zp;
#endif
    unsigned id=0,p=0,ms=0; assert(sscanf(tx,"#%3u",&id)==1&&id>=1&&id<=5);
    if(sscanf(tx,"#%3uP%4uT%4u!",&id,&p,&ms)==3) { positions[id-1]=(uint16_t)p;++moves;return; }
    if(!(reply_mask&(1U<<(id-1))))return;
    char reply[64];
    bool field_format=(field_reply_mask & (1U<<(id-1U)))!=0;
    if(strstr(tx,"PRAD!"))snprintf(reply,sizeof(reply),"#%03uP%04u!",id,positions[id-1]);
    else if(strstr(tx,"PID!"))snprintf(reply,sizeof(reply),"#%03uP!",id);
    else if(strstr(tx,"PVER!"))
        snprintf(reply,sizeof(reply),field_format?"#%03u@ ZL-ZServo_AD_CBM V2.1.16STG!\r\n":"#%03uPV0.97!",id);
    else if(strstr(tx,"PMOD!")) {
        ++mode_reads;
        unsigned bit=1U<<(id-1U);
        if(!(mode_reply_mask&bit))return;
        if(drop_first_mode_read&bit) { drop_first_mode_read&=~bit;return; }
        const char *format=field_format?"#%03uMOD%u!":"#%03uPMOD%u!";
        if(slow_mode_reply_mask&bit) {
            snprintf(slow_reply,sizeof(slow_reply),format,id,modes[id-1]);
            slow_reply_due=tick+300U;
            return;
        }
        snprintf(reply,sizeof(reply),format,id,modes[id-1]);
    } else if(sscanf(tx,"#%3uPMOD%1u!",&id,&p)==2) {
        ++mode_writes[id-1U];
        if(id!=3U)modes[id-1U]=p; /* ID3 accepts the frame but retains a different mode. */
        if(id==2U)return; /* ID2 saves successfully without an ACK. */
        if(id==1U)snprintf(reply,sizeof(reply),"#%03uPMOD%u!",id,p);
        else strcpy(reply,"#OK!");
    }
    else strcpy(reply,"#OK!");
    feed(reply); /* Reply immediately after TC, before owner task runs. */
}

static UsbSerialStatus usb={.session_id=1};
static char usb_frame[1100],output[20000]; static unsigned usb_len,output_len;
static uint32_t usb_due,usb_seq,done_seq; static bool usb_hold;
static uint8_t usb_rx[USB_SERIAL_RX_CAPACITY];
static uint16_t usb_rx_len;
static unsigned motor_status_requests;
void UsbSerial_GetStatus(UsbSerialStatus *out)
{
    *out=usb;
    out->rx_buffered=usb_rx_len;
    out->tx_buffered=(uint16_t)usb_len;
}
UsbSerialResult UsbSerial_Send(const void *p,uint16_t n){return UsbSerial_SendTracked(p,n,NULL);}
UsbSerialResult UsbSerial_SendTracked(const void *p,uint16_t n,UsbSerialTxTicket *t)
{
    if(!usb.ready)return USB_SERIAL_NOT_READY;
    if(usb_len)return USB_SERIAL_BUSY;
    assert(n&&n<sizeof(usb_frame));memcpy(usb_frame,p,n);usb_len=n;usb_due=tick+2;
    ++usb_seq;
    if(t){t->session_id=usb.session_id;t->end_bytes=usb_seq;}
    return USB_SERIAL_OK;
}
UsbSerialTxState UsbSerial_GetTxState(const UsbSerialTxTicket *t)
{return t->session_id!=usb.session_id?USB_TX_DISCONNECTED:(t->end_bytes<=done_seq?USB_TX_COMPLETE:USB_TX_PENDING);}
void UsbSerial_Process(void)
{
    if(usb_len&&!usb_hold&&(int32_t)(tick-usb_due)>=0){
        assert(output_len+usb_len<sizeof(output));memcpy(output+output_len,usb_frame,usb_len);output_len+=usb_len;output[output_len]=0;
        usb_len=0;done_seq=usb_seq;
    }
}
uint16_t UsbSerial_Read(void *p,uint16_t n)
{
    if(!usb.ready || !usb_rx_len)return 0;
    if(n>usb_rx_len)n=usb_rx_len;
    memcpy(p,usb_rx,n);
    usb_rx_len-=n;
    memmove(usb_rx,usb_rx+n,usb_rx_len);
    return n;
}
static inline void host_input(const char *s)
{
    const size_t length=strlen(s);
    assert(length<=sizeof(usb_rx)-usb_rx_len);
    memcpy(usb_rx+usb_rx_len,s,length);
    usb_rx_len+=(uint16_t)length;
}
void MotorStatusUsb_Request(void){++motor_status_requests;}
void MotorStatusUsb_Process(void){}
bool MotorStatusUsb_Busy(void){return false;}
static bool mecanum_mode;
void Campus_CopyMotorDebug(CampusMotorDebugSnapshot *out)
{memset(out,0,sizeof(*out));out->running_mask=1;out->run_id=1;out->input.now_ms=tick;out->mecanum_mode=mecanum_mode;}
static void input(const char *s){Campus_UsbOnReceive((const uint8_t *)s,(uint16_t)strlen(s));}
static void run(unsigned n)
{while(n--){++tick;bus_step();Servo_Process(tick);Campus_UsbProcess();}}
static ServoState state(uint8_t id){ServoState s;assert(Servo_CopyState(id,&s));return s;}

static void protocol(void)
{
    char f[65];ZpReply r;
    assert(Zp_Build(f,sizeof(f),ZP_MOVE,1,500,20)==15&&!strcmp(f,"#001P0500T0020!"));
    assert(!Zp_Build(f,5,ZP_MOVE,1,1500,1000));
    assert(!Zp_Build(f,sizeof(f),ZP_MOVE,255,1500,1000));
    assert(!Zp_Build(f,sizeof(f),ZP_MOVE,1,499,1000));
    assert(Zp_Parse("#001P1500!",10,&r)&&r.value==1500&&Zp_Matches(ZP_POSITION,1,&r));
    assert(!Zp_Matches(ZP_POSITION,2,&r));
    assert(!Zp_Parse("#001P9999!",10,&r));
    assert(!Zp_Parse("#001P15x0!",10,&r));
    for(unsigned mode=1;mode<=8;++mode) {
        const char *modespec[]={"#001PMOD%u!","#001MOD%u!"};
        for(unsigned i=0;i<2;++i) {
            int n=snprintf(f,sizeof(f),modespec[i],mode);
            assert(Zp_Parse(f,(size_t)n,&r)&&Zp_Matches(ZP_MODE,1,&r)&&r.value==mode);
            assert(!Zp_Matches(ZP_MODE,2,&r)&&!Zp_Matches(ZP_POSITION,1,&r));
        }
    }
    const char *banner="#001@ ZL-ZServo_AD_CBM V2.1.16STG!\r\n";
    assert(Zp_Parse(banner,strlen(banner),&r) && !strcmp(r.version,"2.1.16STG"));
    assert(Zp_Matches(ZP_VERSION,1,&r) && !Zp_Matches(ZP_VERSION,3,&r) && !Zp_Matches(ZP_MODE,1,&r));
    assert(Zp_Parse("#003PV0.97!",11,&r) && Zp_Matches(ZP_VERSION,3,&r) && !strcmp(r.version,"0.97"));
    const char *longest="#003PV12345678901234567890123!";
    assert(Zp_Parse(longest,strlen(longest),&r) && strlen(r.version)==sizeof(r.version)-1U);
    const char *invalid[]={"#001X!","#001X1500!","#001MOD0!","#001PMOD9!","#001MOD12!",
        "#255MOD1!","#00AMOD1!","#001@  V2!","#001@ ZL-ZServo x2!","#001@ ZL-ZServo V!",
        "#001@ ZL-ZServo V2 x!","#001PV!","#001@ ZL-ZServo V123456789012345678901234!"};
    for(unsigned i=0;i<sizeof(invalid)/sizeof(invalid[0]);++i)assert(!Zp_Parse(invalid[i],strlen(invalid[i]),&r));
    assert(Zp_Parse("#001PMOD1!",10,&r)&&r.type==ZP_REPLY_MODE);
    assert(Zp_Build(f,sizeof(f),ZP_SET_MODE,1,3,0)==10&&!strcmp(f,"#001PMOD3!"));
    assert(!Zp_Build(f,sizeof(f),ZP_SET_MODE,1,5,0));
    assert(Zp_Matches(ZP_SET_MODE,1,&r)&&!Zp_Matches(ZP_SET_MODE,2,&r));
    assert(Zp_Parse("#OK!",4,&r)&&Zp_Matches(ZP_STOP,1,&r)&&!Zp_Matches(ZP_POSITION,1,&r));
}
int main(void)
{
    protocol();assert(Servo_Init());uint32_t ticket;
    if(SERVO_STATUS_ONLY) {
        usb.ready=true; run(600);
        assert(!moves && !output_len);
        for(unsigned i=0;i<5;++i)positions[i]=(uint16_t)(1200+i*100);
        input("motor_status\nservo_move 001 1500 20\nservo_stop 002\nservo_set_id 001 005\n");
        input("servo_test_001_1\nservo_test_005_2\n");
        input("servo_torque 002 0\nservo_position_mode 1\nservo_mode_probe 001\nclear\nread\n");
        run(150); assert(!moves && !output_len);
        assert(Servo_SetTorque(1,false,&ticket)==SERVO_DISABLED);
        assert(Servo_MovePulse(1,1200,20,&ticket)==SERVO_DISABLED);
        assert(Servo_RequestModes(2,&ticket)==SERVO_DISABLED);
        for(unsigned report=0;report<6;++report) {
            output_len=0;output[0]=0;
            input("servo_sta");input("tus\r\n");run(100);
            assert(strstr(output,"SERVO_STATUS BEGIN") && strstr(output,"SERVO_STATUS END"));
            for(unsigned i=0;i<5;++i) {
                char row[96];
                snprintf(row,sizeof(row),"id=%03u model=%s online=1 position=%u",i+1,Servo_GetConfig(i)->model,positions[i]);
                assert(strstr(output,row) && !mode_writes[i]);
            }
        }
        reply_mask &= ~16U; run(550); output[0]=0;output_len=0;
        input("servo_status\n"); run(30);
        assert(strstr(output,"id=005 model=ZP25S online=0 position=1600"));
        output[0]=0;output_len=0;input("servo_sta");usb.ready=false;run(2);
        ++usb.session_id;usb.ready=true;run(2);input("tus\n");run(20);assert(!output_len);
        puts("PASS: status-only USB and read-only UART, five devices, feedback age, disabled commands and reconnect.");
        return 0;
    }
    if(!SERVO_BUS_ENABLE){run(500);assert(!tx_count&&Servo_MovePulse(1,1500,1000,&ticket)==SERVO_DISABLED);puts("PASS: servo disabled, no bus traffic.");return 0;}
    assert(Servo_MovePulse(1,1500,1000,&ticket)==SERVO_OFFLINE);
    run(600);
    for(unsigned i=1;i<=5;++i){ServoState s=state((uint8_t)i);assert(s.online&&s.position==1500&&s.mode_valid&&s.mode==1&&s.version_valid);}
    assert(moves==0); /* Startup only queried, no movement/config writes. */
    assert(Servo_MovePulse(1,499,1000,&ticket)==SERVO_RANGE);
    assert(Servo_MovePulse(3,833,1000,&ticket)==SERVO_RANGE);
    assert(Servo_MovePulse(3,2167,1000,&ticket)==SERVO_RANGE);
    assert(Servo_MovePulse(1,1500,10000,&ticket)==SERVO_RANGE);
    assert(Servo_RequestPosition(255,&ticket)==SERVO_INVALID);
    assert(Servo_MovePulse(1,1600,1000,&ticket)==SERVO_QUEUED);
    assert(Servo_MovePulse(1,1700,1000,&ticket)==SERVO_QUEUED);
    run(80);assert(moves==1&&state(1).position==1700&&state(1).last_result==SERVO_OK);
    assert(Servo_MovePulse(1,2000,1000,&ticket)==SERVO_QUEUED);
    assert(Servo_Stop(1,&ticket)==SERVO_QUEUED);run(80);assert(moves==1&&state(1).last_result==SERVO_OK);
    reply_mask&=~1U;run(600);assert(!state(1).online&&state(2).online);
    assert(Servo_MovePulse(1,1800,1000,&ticket)==SERVO_OFFLINE);
    reply_mask|=1U;run(1500);assert(state(1).online&&state(1).mode_valid&&moves==1);
    while(tx_pending)run(1);
    feed("noise#999P1500!#001Pxxx0!");run(2);
    ServoSnapshot ss;Servo_CopySnapshot(&ss);assert(ss.malformed>=2);
    char long_frame[300];memset(long_frame,'a',sizeof(long_frame));long_frame[0]='#';long_frame[299]=0;
    while(tx_pending)run(1);
    feed(long_frame);run(50);Servo_CopySnapshot(&ss);assert(ss.uart.overflows>0&&ss.uart.ready);
    fail_tx=true;assert(Servo_MovePulse(1,1750,1000,&ticket)==SERVO_QUEUED);run(80);
    assert(moves==1); /* No automatic replay of a failed motion request. */
    drop_tc=true;assert(Servo_RequestPosition(2,&ticket)==SERVO_QUEUED);run(100);drop_tc=false;run(300);
    Servo_CopySnapshot(&ss);assert(ss.device[1].timeouts>0&&ss.uart.ready);
    run(1000);
    usb.ready=true;
    assert(FlashTasks_AcquireUsb(FLASH_USB_LOG));
    input("servo_sta");input("tus\r\n");run(30);assert(ServoUsb_Busy()&&output_len==0);
    FlashTasks_ReleaseUsb(FLASH_USB_LOG);run(80);
    assert(strstr(output,"SERVO_STATUS BEGIN")&&strstr(output,"SERVO_STATUS END")&&strstr(output,"id=005"));
    assert(!strstr(output,"report_too_large"));
    /* Twelve-column motor telemetry must pause for a complete servo report. */
    mecanum_mode=true;run(20);output_len=0;output[0]=0;run(20);
    assert(strstr(output,"0.000,0.000,0.000,0.000,0.000,0.000,0.000,0.000,0.000,0.000,0.000,0.000\n"));
    input("servo_status\n");run(80);
    const char *report_begin=strstr(output,"SERVO_STATUS BEGIN");
    const char *report_end=strstr(output,"SERVO_STATUS END");
    assert(report_begin&&report_end&&report_end>report_begin);
    assert(!memchr(report_begin,',',(size_t)(report_end-report_begin)));
    assert(strstr(report_end,"0.000,0.000,0.000,0.000,0.000,0.000,0.000,0.000,0.000,0.000,0.000,0.000\n"));
    output_len=0;output[0]=0;
    input("servo_move 001 1500 1000\n");run(100);assert(strstr(output,"SERVO QUEUED")&&state(1).target==1500);
    unsigned before=moves;input("servo_move 001 1500 1000 extra\n");run(50);assert(moves==before&&strstr(output,"SERVO INVALID"));
    usb_hold=true;
    for(unsigned i=0;i<4;++i)input("servo_status\n");
    input("servo_move 001 1900 1000\n");run(5);usb_hold=false;run(100);
    assert(moves==before&&strstr(output,"SERVO BUSY rejected=1"));
    usb_hold=true;input("servo_status\n");run(5);assert(ServoUsb_Busy());
    usb.ready=false;run(1);usb_len=0;++usb.session_id;usb.ready=true;usb_hold=false;output_len=0;output[0]=0;run(20);
    assert(!ServoUsb_Busy()&&!strstr(output,"SERVO_STATUS"));
    usb.ready=false;run(1);
    /* Continuous updates cannot starve feedback or make healthy devices go offline. */
    for(unsigned n=0;n<2000;++n) {
        if(n%20U==0U)for(unsigned id=1;id<=5;++id)
            assert(Servo_MovePulse((uint8_t)id,(uint16_t)(1500+n%100U),100,&ticket)==SERVO_QUEUED);
        run(1);
        for(unsigned id=1;id<=5;++id)assert(state((uint8_t)id).online);
    }
    modes[0]=5;assert(Servo_Init());run(600);
    assert(state(1).online&&Servo_MovePulse(1,1500,1000,&ticket)==SERVO_BAD_MODE);
    modes[0]=1;
    /* The tick counter may wrap while queries and queue deadlines are active. */
    tick=UINT32_MAX-100;assert(Servo_Init());run(600);assert(state(5).online);
    usb.ready=true; ++usb.session_id; output_len=0; output[0]=0;
    modes[0]=2; slow_mode_reply_mask=1U;
    unsigned before_reads=mode_reads;
    input("servo_status\n");run(80);
    assert(mode_reads==before_reads&&state(1).mode==1);
    assert(strstr(output,"mode=1 mode_valid=1 mode_check=CACHED"));
    output_len=0; output[0]=0;
    input("servo_mode_probe 001\n");
    assert(Servo_MovePulse(1,1490,1000,&ticket)==SERVO_BUSY);
    run(500);
    slow_mode_reply_mask=0U;
    assert(strstr(output,"SERVO_MODE_PROBE id=001 result=OK mode=2 window_ms=1000"));
    assert(strstr(output,"first_ms=300")&&strstr(output,"ASCII #001PMOD2!"));
    assert(strstr(output,"HEX 23 30 30 31 50 4D 4F 44 32 21"));
    assert(state(1).mode==2 && mode_writes[0]==0U);
    output_len=0; output[0]=0;
    unsigned before_batch=moves;
    drop_first_mode_read=1U;
    input("servo_position_mode 3\n");
    assert(Servo_MovePulse(1,1490,1000,&ticket)==SERVO_BUSY);
    run(1200);
    assert(strstr(output,"requested_mode=3")&&strstr(output,"mode=1 mode_valid=1 mode_check=BAD_MODE"));
    for(unsigned i=0;i<5;++i)assert(mode_writes[i]==1U);
    assert(moves==before_batch && state(1).mode==3 && state(2).mode==3 && state(3).mode==1);
    output_len=0; output[0]=0;
    mode_reply_mask&=~1U; input("servo_mode_probe 001\n");run(1150);
    assert(strstr(output,"SERVO_MODE_PROBE id=001 result=TIMEOUT mode=0 window_ms=1000 rx_bytes=0"));
    output_len=0; output[0]=0; uart_unavailable=true;
    assert(!Servo_Init());
    input("servo_mode_probe 001\n");run(4200);
    assert(strstr(output,"SERVO_MODE_PROBE id=001 result=TIMEOUT")&&!ServoUsb_Busy());
    puts("PASS: servo protocol, UART7 TC direction/fast replies, startup queries, limits/coalescing/stop, offline/reconnect, overflow/errors/timeouts, USB arbitration/session and tick wrap.");
    return 0;
}
