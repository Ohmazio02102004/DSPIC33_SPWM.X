/*=============================================================================
 *  dsPIC33EP128MC504-I/PT  -  Bộ điều khiển inverter sin (thay thế EG8010)
 *
 *  Trình biên dịch : MPLAB XC16 (link thêm thư viện toán: -lm)
 *  Fosc = 140 MHz (thạch anh 8 MHz + PLL) -> Fcy = 70 MIPS
 *
 *  Điều chế   : SPWM đơn cực 3 mức, 2 chân cầu PWM1 / PWM2 (complementary,
 *               dead-time phần cứng), sóng mang ~20 kHz, DDS 50/60 Hz
 *  Phản hồi   : TFB (AN0), VFB (AN1), IFB (AN2) - ADC 12-bit, 20 kHz/kênh
 *  Bảo vệ     : quá dòng (trong ISR 20 kHz), quá áp, thấp áp, quá nhiệt
 *  SD         : RC0 -> chân SD của 2 IR2110 (mức cao = tắt); firmware tự giữ SD = 1 ngay khi chạy
 *  Truyền thông: Modbus RTU slave (UART1) trên connector phụ nối RB7 (TX) và RB8 (RX)
 *  Cấu trúc   : ISR ADC 20 kHz (đo, bảo vệ quá dòng, DDS + duty) | ISR UART RX |
 *               vòng chính (máy trạng thái 10 ms, PI 50 ms, nhiệt độ 500 ms, LED, Modbus)
 *  An toàn    : SD = 1 và PWM = 0 ngay từ đầu; bẫy (trap) và ngắt lạ cắt PWM rồi reset;
 *               watchdog ~1 s; giám sát xung nhịp (FSCM) nếu USE_FSCM = 1
 *
 *  !!! CHƯA BIÊN DỊCH / CHƯA CHẠY THỬ TRÊN PHẦN CỨNG !!!
 *  Hãy đối chiếu tên thanh ghi và bit cấu hình với datasheet DS70000657 và
 *  file p33EP128MC504.h của XC16 trước khi nạp. Xem README.md.
 *===========================================================================*/

#include <xc.h>
#include <stdint.h>
#include <math.h>
#include "modbus_core.h"

#define FCY 70000000UL
#include <libpic30.h>               /* __delay_ms / __delay_us */

/* USE_FSCM = 1: bật giám sát xung nhịp (nếu thạch anh hỏng -> bẫy OscillatorFail -> cắt PWM + reset).
 * Cả hai chế độ đều CHO PHÉP đổi xung nhịp bằng phần mềm: clock_init() cần điều này để chuyển
 * từ FRC sang thạch anh + PLL. Nếu đặt CSDCMD (cấm đổi xung nhịp) thì lệnh chuyển bị bỏ qua,
 * clock_init() chờ mãi và watchdog reset liên tục.                                      */
#define USE_FSCM            1

/*----------------------------- Configuration bits ---------------------------*/
#pragma config GCP      = OFF
#pragma config GWRP     = OFF
#pragma config FNOSC    = FRC       /* khởi động bằng FRC, chuyển sang PLL bằng phần mềm */
#pragma config IESO     = OFF
#pragma config POSCMD   = XT        /* thạch anh 8 MHz */
#pragma config OSCIOFNC = OFF
#pragma config IOL1WAY  = OFF       /* cho phép mở khóa PPS nhiều lần */
#if USE_FSCM
#pragma config FCKSM    = CSECME    /* đổi xung nhịp bằng phần mềm + giám sát xung nhịp (FSCM) */
#else
#pragma config FCKSM    = CSECMD    /* đổi xung nhịp bằng phần mềm, không giám sát            */
#endif
#pragma config PLLKEN   = ON
#pragma config FWDTEN   = ON        /* watchdog luôn bật */
#pragma config WDTPRE   = PR128
#pragma config WDTPOST  = PS256     /* ~1 s */
#pragma config ICS      = PGD1      /* ICSP trên PGEC1/PGED1 (RB2/RB3) */
#pragma config JTAGEN   = OFF       /* giải phóng RB5..RB9 */
#pragma config PWMLOCK  = OFF       /* cho phép ghi thanh ghi PWM trực tiếp */

/*------------------------------ Gán chân ------------------------------------*/
#define SD_LAT          LATCbits.LATC0      /* ra  : 1 = tắt IR2110            */
#define SD_TRIS         TRISCbits.TRISC0
#define FAN_LAT         LATCbits.LATC1      /* ra  : quạt                      */
#define LED_LAT         LATCbits.LATC3      /* ra  : LED trạng thái            */
#define JP_EN           PORTBbits.RB8       /* vào : SPWMEN (nếu USE_SPWMEN)   */
#define JP_DT0          PORTBbits.RB9       /* vào : chọn dead-time            */
#define JP_DT1          PORTBbits.RB10

/*------------------------- Cấu hình người dùng ------------------------------*/
#define USE_SPWMEN          0       /* 1: chỉ chạy khi RB8 = 1                  */

/* Truyền thông Modbus RTU slave qua UART1 trên connector phụ nối RB7/RB8 (xem README mục 8) */
#define USE_MODBUS          1
#define MB_SLAVE_ADDR       1
#define MB_BAUD             115200UL
#define MB_FRAME_GAP_MS     3u      /* khoảng lặng kết thúc khung (>= 3,5 ký tự)  */
#define MB_UNLOCK_MS        30000UL /* thời gian mở khóa thanh ghi bảo vệ          */
#define MB_UNLOCK_KEY       0xA55Au
#define MB_RS485_DE         0       /* 1: xuất DE/RE trên RB6 (chỉ nếu RB6 có ra connector) */
#define FW_VERSION          0x0102u
#define NTC_OPEN_FAULT      0       /* 1: NTC hở = lỗi quá nhiệt                */

#if USE_SPWMEN && USE_MODBUS
#error "RB8 dùng làm RX của Modbus: đặt USE_SPWMEN = 0 hoặc USE_MODBUS = 0"
#endif

/* Quá dòng bằng phần cứng: comparator 2 (VIN- = C2IN1- = RB0/AN2 = IFB,
 * VIN+ = CVREFIN nội) -> nguồn lỗi PWM (FLTSRC = 01001). PWM1/PWM2 bị ép về
 * 0 từng chu kỳ trong vài trăm ns; ISR thấy cờ CEVT thì cắt hẳn (SD = 1).
 * Mặc định TẮT: chỉ bật sau khi thử trên bàn với 0,65 V trên IFB (README mục 5). */
#define USE_HW_OC_FAULT     0

/* Bộ lọc số của comparator 2 (CM2FLTR, Register 25-6): lọc xung nhiễu rất ngắn trên IFB.
 * CFSEL = 000 : clock lọc = Fp (70 MHz).  CFDIV: 0=1:1, 1=1:2, 2=1:4, 3=1:8, 4=1:16,
 * 5=1:32, 6=1:64, 7=1:128.  Với CFDIV = 3, 1 nhịp lọc = 8/70 MHz = 114 ns.
 * Độ trễ thực = (số nhịp bộ lọc yêu cầu) x (1 nhịp): đo bằng oscilloscope khi thử bàn. */
#define OC_COMP_FILTER      1
#define OC_COMP_FILTER_DIV  3

/* CVREF_SETUP(): cấu hình CVREFIN theo sơ đồ khối CVREF của DS70000657:
 *   - VREFSEL (CVRCON<10>) = 0 : CVREFIN lấy từ mạng điện trở (không phải chân VREF+)
 *   - CVRSS = 0                : nguồn mạng điện trở = AVDD
 *   - CVRR = 1 (dải thấp)      : V = CVR<3:0> / 24 x AVDD   (CVR = 0..15)
 *   - CVR = 5                  : 5/24 x 3,3 V = 0,6875 V  (hơi cao hơn IFB_TRIP = 0,65 V,
 *                                nên ISR bắt quá dòng kéo dài, phần cứng bắt xung nhanh)
 * Các mức dải thấp (AVDD = 3,3 V): CVR=4: 0,55 V ; CVR=5: 0,6875 V ; CVR=6: 0,825 V.
 * Đã đối chiếu Register 25-7 (CVRCON): CVRR = 1 -> CVREFIN = (CVR/24) x CVRSRC ;
 * CVRR = 0 -> CVREFIN = CVRSRC/4 + (CVR/32) x CVRSRC ; VREFSEL = 0 -> mạng điện trở ;
 * CVR1OE/CVR2OE ghi đè TRIS/ANSEL nên để 0 (không xuất ra chân).
 * Có thể ghi đè bằng #define CVREF_SETUP() riêng. */
#ifndef OC_CVR_VALUE
#define OC_CVR_VALUE        5           /* CVR<3:0> (dải thấp: V = CVR/24 x AVDD)  */
#endif
#ifndef OC_REF_COUNTS                   /* ngưỡng comparator tính theo mức ADC 12-bit */
#define OC_REF_COUNTS       ((uint16_t)(((uint32_t)OC_CVR_VALUE * 4095UL) / 24UL))
#endif
#define OC_SELFTEST_MARGIN  100         /* ~0,08 V: IFB lúc nghỉ phải thấp hơn ngưỡng ít nhất chừng này */

#ifndef CVREF_SETUP
#define CVREF_SETUP()                                                         \
    do {                                                                      \
        CVRCONbits.VREFSEL = 0;                                               \
        CVRCONbits.CVRSS   = 0;                                               \
        CVRCONbits.CVRR    = 1;                                               \
        CVRCONbits.CVR     = OC_CVR_VALUE;                                    \
        CVRCONbits.CVR1OE  = 0;                                               \
        CVRCONbits.CVR2OE  = 0;                                               \
        CVRCONbits.CVREN   = 1;                                               \
    } while (0)
#endif

/* Ánh xạ ADC: firmware quét AN0, AN1, AN2 theo thứ tự -> ADC1BUF0, 1, 2.
 * Đặt chỉ số (0 = AN0, 1 = AN1, 2 = AN2) cho từng tín hiệu theo PCB đã chốt. */
#define ADC_IDX_TFB         0       /* AN0 (RA0) = TFB  (PCB đã chốt) */
#define ADC_IDX_VFB         1       /* AN1 (RA1) = VFB                */
#define ADC_IDX_IFB         2       /* AN2 (RB0) = IFB                */

/* Cố định trong code (không dùng jumper RB5/RB6) */
#define FORCE_FREQ_HZ       50      /* tần số ra: 50 hoặc 60                    */
#define FORCE_SOFT          1       /* 1: soft-start chậm (1,5 s), 0: nhanh (0,5 s) */

/* PWM: chu kỳ sóng mang = PWM_PERIOD_TCY chu kỳ lệnh = 3498 / 70 MHz = 49,97 us (20,011 kHz).
 * 3498 chia hết cho 3 để đồng bộ 3 lần kích ADC mỗi chu kỳ PWM.
 *
 * Mô-đun PWM đếm bằng xung nhịp riêng nhanh gấp PWM_CLK_MULT lần FCY: datasheet DS70000657H
 * ghi độ phân giải PWM là TCY/2 (7,14 ns ở 70 MIPS), tức PWM_CLK_MULT = 2. PTPER, PDCx, DTRx
 * (chu kỳ, duty, dead-time) đều tính theo đơn vị này, KHÔNG phải chu kỳ lệnh. Ghi chú trong
 * datasheet cũng nêu 8,32 ns cho chế độ cận cạnh: hãy ĐO tần số sóng mang thực tế; nếu khác
 * 20,011 kHz thì chỉnh PWM_CLK_MULT hoặc công thức PTPER (README mục 5).              */
#define PWM_PERIOD_TCY      3498u
#define PWM_CLK_MULT        2u
#define PWM_PERIOD_CNT      (PWM_PERIOD_TCY * PWM_CLK_MULT)     /* 6996 đơn vị PWM          */
#define HALF_PERIOD         (PWM_PERIOD_CNT / 2u)
#define NS_TO_PWM(ns)       ((uint16_t)(((uint32_t)(ns) * ((FCY / 1000000UL) * PWM_CLK_MULT)) / 1000UL))
#define MIN_ON_EFFECTIVE_NS 800u
#define ADC_TRIG_PR         (PWM_PERIOD_TCY / 3u)   /* 1166 chu kỳ lệnh: 3 trigger/chu kỳ PWM */
#define FS_HZ               ((float)FCY / (float)PWM_PERIOD_TCY)
#define DT_DEFAULT_NS       1000u               /* dead-time mặc định khi khởi động   */

/* Điều chế (Q15: 32767 = 1,0) */
#define M_MAX_Q15           31130u      /* 0,95                                */

/* Mức ADC 12-bit (3,3 V = 4095) - HIỆU CHUẨN LẠI THEO BO THỰC                */
#define VFB_TARGET          1861        /* 1,5 V (mức EG8010 mong đợi)          */
#define VFB_RAMP_END_PCT    94          /* % của VFB_TARGET: kết thúc soft-start */
#define VFB_OV_PCT          125         /* % của VFB_TARGET: quá áp              */
#define VFB_UV_PCT          60          /* % của VFB_TARGET: thấp áp             */
#define VFB_TARGET_MIN      500         /* giới hạn khi đổi qua Modbus           */
#define VFB_TARGET_MAX      2500
#define IFB_TRIP            806         /* 0,65 V (ngưỡng LM393 cũ)             */
#define IFB_TRIP_LIMIT      1000        /* giới hạn trên khi đổi qua Modbus      */
#define OC_FILTER           3           /* số mẫu liên tiếp (3 x 50 us)         */

/* Kiểm tra cấu hình ngay lúc biên dịch */
#if (PWM_PERIOD_TCY % 3u) != 0u
#error "PWM_PERIOD_TCY phải chia hết cho 3 (3 lần kích ADC mỗi chu kỳ PWM)"
#endif
#if PWM_PERIOD_CNT > 65535u
#error "PWM_PERIOD_CNT vượt thanh ghi PTPER 16 bit"
#endif
#if (FORCE_FREQ_HZ != 50) && (FORCE_FREQ_HZ != 60)
#error "FORCE_FREQ_HZ chỉ được là 50 hoặc 60"
#endif
#if (VFB_TARGET < VFB_TARGET_MIN) || (VFB_TARGET > VFB_TARGET_MAX)
#error "VFB_TARGET nằm ngoài [VFB_TARGET_MIN, VFB_TARGET_MAX]"
#endif
#if IFB_TRIP > IFB_TRIP_LIMIT
#error "IFB_TRIP vượt IFB_TRIP_LIMIT"
#endif
#if (ADC_IDX_TFB == ADC_IDX_VFB) || (ADC_IDX_TFB == ADC_IDX_IFB) || (ADC_IDX_VFB == ADC_IDX_IFB)
#error "ADC_IDX_TFB, ADC_IDX_VFB, ADC_IDX_IFB phải khác nhau (0, 1, 2)"
#endif

/* Đo tải CPU của ISR ADC: RB6 = 1 trong ISR (đo độ rộng xung bằng oscilloscope).
 * Mặc định TẮT; chỉ bật nếu RB6 không nối với mạch nào khác.                          */
#define DEBUG_ISR_TIMING    0
#if DEBUG_ISR_TIMING && MB_RS485_DE
#error "RB6 không thể vừa là DE/RE của RS-485 vừa là chân đo thời gian ISR"
#endif
#if DEBUG_ISR_TIMING
#define DBG_ISR_ENTER()     (LATBbits.LATB6 = 1)
#define DBG_ISR_EXIT()      (LATBbits.LATB6 = 0)
#else
#define DBG_ISR_ENTER()     ((void)0)
#define DBG_ISR_EXIT()      ((void)0)
#endif

/* VFB đã chỉnh lưu nhưng vẫn còn gợn 100/120 Hz: lấy trung bình hộp (boxcar)
 * 1000 mẫu = 50 ms. 50 ms chứa số nguyên chu kỳ gợn của cả 100 Hz (5 chu kỳ)
 * lẫn 120 Hz (6 chu kỳ) nên triệt gợn cho cả lưới 50 và 60 Hz.              */
#define VFB_HALF_50HZ   200u    /* 10,0 ms = 1/2 chu kỳ 50 Hz */
#define VFB_HALF_60HZ   167u    /*  8,35 ms = 1/2 chu kỳ 60 Hz */

/* PI điện áp, chạy mỗi lần có giá trị VFB trung bình mới (50 ms), dạng gia số */
#define PI_KP               12
#define PI_KI               8
#define PI_SHIFT            2

/* Thời gian */
#define PRECHARGE_MS        20
#define SS_SLOW_MS          1500
#define SS_FAST_MS          500         /* >= 10 chu kỳ lấy trung bình VFB       */
#define RETRY_DELAY_MS      5000UL
#define MAX_RETRY           5
#define OV_CNT_MAX      8       /* ~80 ms */
#define UV_CNT_MAX      50      /* ~500 ms */
/* Nhiệt độ */
#define NTC_BETA            3950.0f
#define NTC_R25             10000.0f
#define R_TOP_OHM           47000.0f    /* bộ chia trên module                   */
#define R_BOT_OHM           68000.0f
#define R22_OHM             10000.0f    /* điện trở kéo xuống của cầu NTC        */
#define NODE_VSUPPLY        5.0f
#define R_EQ_OHM            ((R22_OHM * (R_TOP_OHM + R_BOT_OHM)) / (R22_OHM + R_TOP_OHM + R_BOT_OHM))
#define OT_TRIP_C10         850         /* 85,0 C                                */
#define OT_CLEAR_C10        700         /* 70,0 C                                */
#define FAN_ON_C10          450
#define FAN_OFF_C10         400

/*------------------------------ Kiểu dữ liệu --------------------------------*/
typedef enum { ST_BOOT = 0, ST_IDLE, ST_PRECHARGE, ST_SOFTSTART, ST_RUN, ST_FAULT } state_t;
typedef enum { FAULT_NONE = 0, FAULT_OC = 2, FAULT_OV = 3, FAULT_UV = 4, FAULT_OT = 5, FAULT_SELFTEST = 6 } fault_t;

/*------------------------------ Biến toàn cục -------------------------------*/
static int16_t           sin_tab[1024];            /* Q15                       */

static volatile uint32_t g_ms;                     /* mốc thời gian ~1 ms       */
static volatile uint8_t  g_run;                    /* 1: ISR cập nhật duty      */
static volatile uint8_t  g_fault;                  /* mã lỗi (do ISR hoặc main) */
static volatile uint16_t g_m_q15;                  /* hệ số điều chế            */
static volatile uint32_t g_phase;                  /* bộ tích pha DDS           */
static volatile uint32_t g_dphase;                 /* gia số pha / mẫu          */

static volatile uint16_t g_ifb_q4, g_tfb_q4;       /* ADC đã lọc, x16           */
static volatile uint16_t g_vfb_avg;                /* VFB trung bình 50 ms      */
static volatile uint8_t  g_vfb_new;                /* 1: có giá trị trung bình mới */

static state_t           g_state;
static uint32_t          g_t_state;
static uint8_t           g_retry;
static int16_t           g_temp_c10;
static uint8_t           g_temp_valid;
static uint8_t           g_dt_sel;
static uint16_t          g_ss_ms;
static uint16_t          g_ss_step;
static int16_t           g_e_prev;
static uint8_t           g_ov_cnt, g_uv_cnt;

/* Tham số chạy (trong RAM; mặc định lấy từ #define, đổi được qua Modbus) */
static volatile uint16_t g_min_pulse_cnt = NS_TO_PWM(DT_DEFAULT_NS + MIN_ON_EFFECTIVE_NS);
static volatile uint16_t g_m_max_q15     = M_MAX_Q15;
static volatile uint16_t g_cfg_freq       = FORCE_FREQ_HZ;
static volatile uint16_t g_cfg_vfb_target = VFB_TARGET;
static volatile uint16_t g_cfg_ifb_trip   = IFB_TRIP;
static volatile uint16_t g_cfg_kp         = PI_KP;
static volatile uint16_t g_cfg_ki         = PI_KI;
static volatile uint16_t g_cfg_ss_ms      = FORCE_SOFT ? SS_SLOW_MS : SS_FAST_MS;
static volatile uint8_t  g_remote_en      = 1;     /* 0: dừng theo lệnh Modbus  */
static volatile uint8_t  g_clear_req      = 0;     /* 1: yêu cầu xóa lỗi        */
static uint32_t          g_unlock_until   = 0;     /* mốc hết hạn mở khóa (ms)  */

/*------------------------------- Tiện ích PWM -------------------------------*/
static inline void pwm_outputs_off(void)            /* H = L = 0               */
{
    IOCON1bits.OVRDAT = 0;  IOCON2bits.OVRDAT = 0;
    IOCON1bits.OVRENH = 1;  IOCON1bits.OVRENL = 1;
    IOCON2bits.OVRENH = 1;  IOCON2bits.OVRENL = 1;
}

static inline void pwm_lowside_on(void)             /* H = 0, L = 1 (nạp bootstrap) */
{
    IOCON1bits.OVRDAT = 1;  IOCON2bits.OVRDAT = 1;  /* bit0 = PWMxL            */
    IOCON1bits.OVRENH = 1;  IOCON1bits.OVRENL = 1;
    IOCON2bits.OVRENH = 1;  IOCON2bits.OVRENL = 1;
}

static void pwm_outputs_enable(void)
{
#if USE_HW_OC_FAULT
    CM2CONbits.CEVT = 0;            /* <--- THÊM DÒNG NÀY: Làm sạch chốt lỗi phần cứng trước khi mở xung */
#endif
    IOCON1bits.OVRENH = 0;
    IOCON1bits.OVRENL = 0;
    IOCON2bits.OVRENH = 0;
    IOCON2bits.OVRENL = 0;
}

static inline void hw_trip(void)                    /* cắt ngay: PWM + SD      */
{
    g_run   = 0;                                    /* dừng ISR ghi duty trước */
    pwm_outputs_off();
    SD_LAT  = 1;
    SD_TRIS = 0;
}

static inline void sd_enable(void)                  /* cho phép IR2110         */
{
    SD_LAT  = 0;
    SD_TRIS = 0;
}

/*------------------- Bẫy (trap) và ngắt không dự kiến -----------------------*/
/* Mọi lỗi nghiêm trọng của CPU/xung nhịp: cắt PWM và SD trước, rồi reset chip.
 * (Mặc định của XC16 chỉ reset; ở đây bảo đảm đầu ra tắt ngay cả khi reset bị trễ.) */
static void fatal_stop(void)
{
    hw_trip();
    __asm__ volatile ("reset");
}

void __attribute__((interrupt, no_auto_psv)) _OscillatorFail(void) { fatal_stop(); }
void __attribute__((interrupt, no_auto_psv)) _AddressError(void)   { fatal_stop(); }
void __attribute__((interrupt, no_auto_psv)) _StackError(void)     { fatal_stop(); }
void __attribute__((interrupt, no_auto_psv)) _MathError(void)      { fatal_stop(); }
void __attribute__((interrupt, no_auto_psv)) _DMACError(void)      { fatal_stop(); }
void __attribute__((interrupt, no_auto_psv)) _DefaultInterrupt(void) { fatal_stop(); }

/*--------------------------------- ADC ISR ----------------------------------*/
/* Chạy 20 kHz: lọc ADC, bảo vệ quá dòng, cập nhật duty SPWM.                  */
void __attribute__((interrupt, no_auto_psv)) _AD1Interrupt(void)
{
    static uint8_t  oc_cnt        = 0;
    static uint8_t  div20         = 0;
    static uint32_t vfb_sum       = 0;
    static uint32_t vfb_prev_half = 0;
    static uint16_t prev_half_n   = 0;
    static uint16_t vfb_n         = 0;
    uint16_t vfb, ifb, tfb;
    uint16_t half_n = (g_cfg_freq == 60u) ? VFB_HALF_60HZ : VFB_HALF_50HZ;
    uint8_t  oc_hit = 0;
    int32_t  t;

    IFS0bits.AD1IF = 0;
    DBG_ISR_ENTER();

    vfb = (&ADC1BUF0)[ADC_IDX_VFB];                 /* chỉ số = thứ tự kênh quét */
    ifb = (&ADC1BUF0)[ADC_IDX_IFB];
    tfb = (&ADC1BUF0)[ADC_IDX_TFB];

    /* VFB: trung bình trượt 2 nửa chu kỳ AC (triệt gợn 100/120 Hz, cập nhật ~10 ms) */
    vfb_sum += vfb;
    if (++vfb_n >= half_n) {
        if (prev_half_n == 0u) {
            g_vfb_avg = (uint16_t)(vfb_sum / half_n);
        } else {
            g_vfb_avg = (uint16_t)((vfb_prev_half + vfb_sum) / ((uint32_t)prev_half_n + half_n));
        }
        vfb_prev_half = vfb_sum;
        prev_half_n   = half_n;
        g_vfb_new     = 1;
        vfb_sum       = 0;
        vfb_n         = 0;
    }

    /* IFB, TFB: lọc thông thấp bậc 1: y += (x - y) / 2^k, lưu dạng Q4 */
    t = g_ifb_q4; t += (((int32_t)ifb << 4) - t) >> 3; g_ifb_q4 = (uint16_t)t;
    t = g_tfb_q4; t += (((int32_t)tfb << 4) - t) >> 9; g_tfb_q4 = (uint16_t)t;

    if (++div20 >= 20) { div20 = 0; g_ms++; }

    /* ---- bảo vệ quá dòng: kết hợp mẫu ADC và chốt phần cứng Comparator 2 ---- */
    if (ifb > g_cfg_ifb_trip) {
        oc_hit = 1;
    }
#if USE_HW_OC_FAULT
    if (CM2CONbits.CEVT) {
        CM2CONbits.CEVT = 0;                        /* luôn xóa chốt sự kiện cho chu kỳ mới */
        oc_hit = 1;
    }
    if (!CM2CONbits.COUT) {
        oc_hit = 1;                                 /* bắt trạng thái quá dòng duy trì mức thấp */
    }
#endif

    if (g_run && oc_hit) {
        if (++oc_cnt >= OC_FILTER) {
            hw_trip();
            if (g_fault == FAULT_NONE) g_fault = FAULT_OC;
            oc_cnt = 0;
        }
    } else {
        oc_cnt = 0;
    }

    /* ---- SPWM đơn cực 3 mức: dA = 0,5 + 0,5.m.s ; dB = 0,5 - 0,5.m.s ---- */
    if (g_run) {
        int32_t sv;
        int16_t delta, dA, dB;

        g_phase += g_dphase;
        sv    = ((int32_t)sin_tab[(uint16_t)(g_phase >> 22)] * (int32_t)g_m_q15) >> 15;
        delta = (int16_t)((sv * (int32_t)HALF_PERIOD) >> 15);

        dA = (int16_t)HALF_PERIOD + delta;
        dB = (int16_t)HALF_PERIOD - delta;

        if (dA < (int16_t)g_min_pulse_cnt) dA = (int16_t)g_min_pulse_cnt;
        if (dB < (int16_t)g_min_pulse_cnt) dB = (int16_t)g_min_pulse_cnt;
        if (dA > (int16_t)(PWM_PERIOD_CNT - g_min_pulse_cnt)) {
            dA = (int16_t)(PWM_PERIOD_CNT - g_min_pulse_cnt);
        }
        if (dB > (int16_t)(PWM_PERIOD_CNT - g_min_pulse_cnt)) {
            dB = (int16_t)(PWM_PERIOD_CNT - g_min_pulse_cnt);
        }
        PDC1 = (uint16_t)dA;
        PDC2 = (uint16_t)dB;
    }

    DBG_ISR_EXIT();
}
/*------------------------------ Khởi tạo phần cứng --------------------------*/
static void clock_init(void)
{
    /* Cần FCKSM cho phép đổi xung nhịp (xem phần Configuration bits). Nếu thạch anh không chạy,
     * các vòng chờ dưới đây không kết thúc và watchdog reset chip lặp lại; chân PWM lúc này
     * vẫn là ngõ vào và điện trở kéo xuống của HIN/LIN giữ IR2110 tắt.                  */
    PLLFBD = 68;                    /* M  = 70                                 */
    CLKDIVbits.PLLPOST = 0;         /* N2 = 2                                  */
    CLKDIVbits.PLLPRE  = 0;         /* N1 = 2  -> 8/2*70/2 = 140 MHz           */

    __builtin_write_OSCCONH(0x03);              /* NOSC = Primary + PLL        */
    __builtin_write_OSCCONL(OSCCON | 0x01);     /* OSWEN                       */
    while (OSCCONbits.COSC != 0x3) ;
    while (OSCCONbits.LOCK != 1) ;
}

static void pins_init(void)
{
    ANSELA = (1u << 0) | (1u << 1);             /* RA0 (TFB), RA1 (VFB)        */
    ANSELB = (1u << 0);                         /* RB0 (IFB)                   */
    ANSELC = 0;

    LATC = 0;
    SD_LAT  = 1;                                /* SD = 1 (tắt IR2110) ngay lập tức      */
    SD_TRIS = 0;                                /* dsPIC chủ động giữ SD, không phụ thuộc pull-up ngoài */
    TRISCbits.TRISC1 = 0;                       /* FAN                         */
    TRISCbits.TRISC3 = 0;                       /* LED                         */

    /* Jumper / cổng mở rộng: kéo lên nội (RB5, RB6 hiện không dùng) */
    CNPUBbits.CNPUB8  = 1;                      /* RB8 = RX Modbus: pull-up nội giữ mức nhàn rỗi khi chưa cắm cáp */
#if USE_MODBUS
    LATBbits.LATB7   = 1;                       /* RB7 = TX Modbus: nhàn rỗi ở mức cao ngay từ đầu */
    TRISBbits.TRISB7 = 0;                       /* (PCB không có điện trở kéo ngoài)               */
#endif
    CNPUBbits.CNPUB9  = 1;
    CNPUBbits.CNPUB10 = 1;
    CNPDBbits.CNPDB4  = 1;                      /* RB4 = FLT32: kéo xuống để lỗi Class B không bị giữ sau reset */
#if DEBUG_ISR_TIMING
    LATBbits.LATB6   = 0;
    TRISBbits.TRISB6 = 0;                       /* chân đo thời gian ISR   */
#endif
}

static void sine_init(void)
{
    uint16_t i;
    for (i = 0; i < 1024; i++) {
        sin_tab[i] = (int16_t)(32767.0f * sinf(6.2831853f * (float)i / 1024.0f));
        ClrWdt();
    }
}

#if USE_HW_OC_FAULT
static void oc_comparator_init(void)
{
    CVREF_SETUP();                  /* ngưỡng CVREFIN ~ 0,6875 V (xem trên)  */
    __delay_us(15);                 /* 1. THÊM: Chờ CVREF ổn định trước khi bật comparator */

    CM2CON = 0;
    CM2CONbits.OPMODE = 0;          /* chế độ comparator                     */
    CM2CONbits.CREF   = 1;          /* VIN+ = CVREFIN nội                    */
    CM2CONbits.CCH    = 0;          /* VIN- = C2IN1- (RB0/AN2 = IFB)         */
    CM2CONbits.CPOL   = 0;          /* COUT = 1 khi VIN+ > VIN- (dòng bình thường) */
    CM2CONbits.COE    = 0;          /* chỉ dùng nội bộ                       */
    CM2CONbits.EVPOL  = 2;          /* sự kiện khi COUT: cao -> thấp (quá dòng) */

#if OC_COMP_FILTER
    CM2FLTR = 0;
    CM2FLTRbits.CFSEL   = 0;        /* clock bộ lọc = Fp                     */
    CM2FLTRbits.CFDIV   = OC_COMP_FILTER_DIV;
    CM2FLTRbits.CFLTREN = 1;        /* bật bộ lọc số                         */
#endif

    CM2CONbits.CON    = 1;          /* Bật Comparator 2                      */
    __delay_us(5);                  /* 2. THÊM: Chờ comparator & bộ lọc số ổn định */
    CM2CONbits.CEVT   = 0;          /* Chuyển xuống đây để xóa cờ chốt lúc khởi động */
}
#endif

static void pwm_init(uint16_t dt_tcy)
{
    PTCON  = 0;
    PTCON2 = 0;                                 /* PCLKDIV = chia 1: xung nhịp PWM = PWM_CLK_MULT x FCY */
    PTPER  = PWM_PERIOD_CNT - 1u;               /* chu kỳ = PTPER + 1 đơn vị (xác nhận bằng đo tần số) */

    PWMCON1 = 0;  PWMCON2 = 0;                  /* edge-aligned, master time base, IUE=0 */
    PWMCON1bits.DTC = 0;  PWMCON2bits.DTC = 0;  /* dead-time dương             */

    PHASE1 = 0;  PHASE2 = 0;
    PDC1 = HALF_PERIOD;  PDC2 = HALF_PERIOD;
    DTR1 = dt_tcy;  ALTDTR1 = dt_tcy;
    DTR2 = dt_tcy;  ALTDTR2 = dt_tcy;

    IOCON1 = 0;  IOCON2 = 0;
    IOCON1bits.PENH = 1;  IOCON1bits.PENL = 1;  IOCON1bits.PMOD = 0;   /* complementary */
    IOCON2bits.PENH = 1;  IOCON2bits.PENL = 1;  IOCON2bits.PMOD = 0;
    pwm_outputs_off();                          /* khởi động ở trạng thái tắt  */

    /* Sau reset, mô-đun PWM giữ lỗi Class B FLT32 (chân RB4) ở chế độ CHỐT: nếu RB4 ở mức cao
     * thì PWMxH/L bị giữ ở giá trị lỗi và PWM không bao giờ chạy (datasheet, mục 16.1.1).
     * FLTMOD có thể đổi bất kỳ trạng thái FLT32; RB4 còn được kéo xuống bằng pull-down nội
     * (pins_init). FLTDAT = 0: PWMxH = PWMxL = 0 khi có lỗi.                            */
    IOCON1bits.FLTDAT = 0;  IOCON2bits.FLTDAT = 0;
    FCLCON1 = 0;            FCLCON2 = 0;
#if USE_HW_OC_FAULT
    /* Phải cấu hình khi PTEN = 0 (ghi chú của FCLCONx). Nguồn lỗi = comparator 2 (thay FLT32),
     * tích cực mức thấp (COUT = 0 <=> IFB > ngưỡng), chế độ theo từng chu kỳ.            */
    FCLCON1bits.FLTSRC = 0x09;  FCLCON1bits.FLTPOL = 1;  FCLCON1bits.FLTMOD = 1;
    FCLCON2bits.FLTSRC = 0x09;  FCLCON2bits.FLTPOL = 1;  FCLCON2bits.FLTMOD = 1;
#else
    FCLCON1bits.FLTMOD = 3;     FCLCON2bits.FLTMOD = 3;     /* tắt đầu vào lỗi (11)  */
#endif

    }

static void set_deadtime(uint16_t dt_tcy)       /* PWM đang bị ép về 0 nên đổi an toàn */
{
    DTR1 = dt_tcy;  ALTDTR1 = dt_tcy;
    DTR2 = dt_tcy;  ALTDTR2 = dt_tcy;
}

static void adc_init(void)
{
    /* Timer3 tạo 3 trigger / chu kỳ PWM; mỗi trigger chuyển đổi 1 kênh */
    T3CON = 0;
    TMR3  = 0;
    PR3   = ADC_TRIG_PR - 1u;
    T3CONbits.TON = 1;

    AD1CON1 = 0;  AD1CON2 = 0;  AD1CON3 = 0x0008;
    AD1CON1bits.AD12B = 1;                      /* 12-bit, 1 kênh S&H          */
    AD1CON1bits.FORM  = 0;                      /* số nguyên                   */
    AD1CON1bits.SSRC  = 0x2;                    /* Timer3 kết thúc lấy mẫu     */
    AD1CON1bits.ASAM  = 1;                      /* tự lấy mẫu lại             */
    AD1CON2bits.VCFG  = 0;                      /* AVDD / AVSS                 */
    AD1CON2bits.CSCNA = 1;                      /* quét AN0, AN1, AN2          */
    AD1CON2bits.SMPI  = 2;                      /* ngắt sau mỗi 3 kênh         */
    AD1CON3bits.ADRC  = 0;
    AD1CON3bits.ADCS  = 8;                      /* Tad = 9 Tcy = 128,6 ns      */
    AD1CHS0 = 0;
    AD1CSSL = 0x0007;
    AD1CSSH = 0;

    IFS0bits.AD1IF = 0;
    IPC3bits.AD1IP = 6;
    IEC0bits.AD1IE = 1;
    AD1CON1bits.ADON = 1;
    __delay_us(20);
}

static void pwm_adc_sync_start(void)
{
    /* Lúc này ADC và Timer3 đã chạy (trong adc_init), PWM đang tắt (PTEN = 0).
     * Thứ tự quét kênh là AN0 (TFB) -> AN1 (VFB) -> AN2 (IFB).
     * Chờ xong 1 vòng quét đầu tiên (AD1IF = 1 ngay sau khi AN2 chuyển đổi xong). */
    IEC0bits.AD1IE = 0;                 /* tạm tắt ngắt trong lúc căn pha */
    IFS0bits.AD1IF = 0;
    while (!IFS0bits.AD1IF) ;
    IFS0bits.AD1IF = 0;

    /* Sau khi AN2 vừa xong, lần tràn tiếp theo của TMR3 (về 0) chính là thời điểm
     * kích mẫu AN0 (TFB). Chờ TMR3 vượt qua ngưỡng tràn để bắt đúng cạnh kích AN0. */
    while (TMR3 < 1000u) ;
    while (TMR3 >= 1000u) ;             /* TMR3 vừa về 0 -> AN0 bắt đầu lấy mẫu */

    /* Đợi thêm 583 Tcy (8,33 us) rồi mới bật PWM (PTMR đếm từ 0):
     * -> AN1 (VFB) sẽ kích mẫu tại 583 Tcy (8,33 us)
     * -> AN2 (IFB) sẽ kích mẫu tại 1749 Tcy (25,00 us - chính giữa chu kỳ PWM)
     * -> AN0 (TFB) sẽ kích mẫu tại 2915 Tcy (41,65 us) */
    while (TMR3 < 583u) ;
    PTCONbits.PTEN = 1;                 /* khóa chốt pha PWM và Timer3 */

    IFS0bits.AD1IF = 0;
    IEC0bits.AD1IE = 1;                 /* bật lại ngắt ADC */
}
/*------------------------------ Hàm phụ trợ ---------------------------------*/
static uint32_t ms_now(void)                        /* đọc 32-bit an toàn      */
{
    uint32_t a, b;
    do { a = g_ms; b = g_ms; } while (a != b);
    return a;
}

static uint16_t adc_of(volatile uint16_t *q4) { return (uint16_t)(*q4 >> 4); }

/*===========================================================================*
 *  Truyền thông Modbus RTU (slave) qua UART1 trên connector phụ nối RB7/RB8
 *  RB7 = TX, RB8 = RX (mức 3,3 V). Giao thức nằm trong
 *  modbus_core.c; ở đây chỉ có phần cứng UART, bản đồ thanh ghi và vòng thăm dò.
 *
 *  Bản đồ thanh ghi (đọc 0x03/0x04, ghi 0x06/0x10; (*) cần mở khóa):
 *    0 STATE       R   0 BOOT, 1 IDLE, 2 PRECHARGE, 3 SOFTSTART, 4 RUN, 5 FAULT
 *    1 FAULT       R   0 không lỗi; 2 OC, 3 OV, 4 UV, 5 OT, 6 SELFTEST
 *    2 M_Q15       R   hệ số điều chế (32767 = 1,0)
 *    3 VFB         R   VFB trung bình 50 ms (mức ADC 12-bit)
 *    4 IFB         R   IFB lọc (mức ADC)
 *    5 TFB         R   TFB lọc (mức ADC)
 *    6 TEMP_C10    R   nhiệt độ x10 độ C (có dấu; -999 = không có cảm biến)
 *    7 FREQ_HZ     RW  50 hoặc 60 (có hiệu lực ở lần khởi động tiếp theo)
 *    8 VFB_TARGET  RW* mục tiêu VFB (mức ADC)
 *    9 IFB_TRIP    RW* ngưỡng quá dòng trong ISR (mức ADC)
 *   10 PI_KP       RW  0..64
 *   11 PI_KI       RW  0..64
 *   12 SS_MS       RW  100..10000 ms (lần khởi động tiếp theo)
 *   13 CMD         RW  ghi 1 = cho phép chạy, 2 = dừng, 3 = xóa lỗi; đọc = đang cho phép
 *   14 UPTIME_LO   R   giây từ lúc bật (16 bit thấp)
 *   15 UPTIME_HI   R   16 bit cao
 *   16 RETRY       R   số lần thử lại hiện tại
 *   17 FW_VERSION  R
 *   18 UNLOCK      RW  ghi MB_UNLOCK_KEY để mở khóa (*) trong 30 s; đọc = giây còn lại
 *  Ghi vào thanh ghi (*) khi đang khóa -> ngoại lệ 4. Tham số chỉ nằm trong RAM.
 *===========================================================================*/
#if USE_MODBUS

#define MB_REG_STATE        0u
#define MB_REG_FAULT        1u
#define MB_REG_M            2u
#define MB_REG_VFB          3u
#define MB_REG_IFB          4u
#define MB_REG_TFB          5u
#define MB_REG_TEMP         6u
#define MB_REG_FREQ         7u
#define MB_REG_VFB_TARGET   8u
#define MB_REG_IFB_TRIP     9u
#define MB_REG_KP           10u
#define MB_REG_KI           11u
#define MB_REG_SS_MS        12u
#define MB_REG_CMD          13u
#define MB_REG_UPTIME_LO    14u
#define MB_REG_UPTIME_HI    15u
#define MB_REG_RETRY        16u
#define MB_REG_FW           17u
#define MB_REG_UNLOCK       18u

#define MB_RX_BUF           64u

static uint8_t           mb_rx[MB_RX_BUF];
static uint8_t           mb_tx[MB_MAX_FRAME];
static volatile uint8_t  mb_rx_len;
static volatile uint8_t  mb_rx_ovf;
static volatile uint16_t mb_rx_last;               /* (uint16_t)g_ms ở byte cuối */

void __attribute__((interrupt, no_auto_psv)) _U1RXInterrupt(void)
{
    IFS0bits.U1RXIF = 0;

    while (U1STAbits.URXDA) {
        uint8_t ferr = U1STAbits.FERR;              /* Phải đọc FERR TRƯỚC khi đọc U1RXREG */
        uint8_t b    = (uint8_t)U1RXREG;            /* Luôn đọc U1RXREG để rút sạch FIFO phần cứng */

        mb_rx_last = (uint16_t)g_ms;                /* Đọc 16-bit thấp trên dsPIC là nguyên tử */

        if (ferr) {
            mb_rx_ovf = 1;                          /* Nhiễu làm sai bit Stop: hủy cả khung này */
        } else if (mb_rx_len < (uint8_t)MB_RX_BUF) {
            mb_rx[mb_rx_len++] = b;
        } else {
            mb_rx_ovf = 1;                          /* Khung dài quá bộ đệm: đánh dấu tràn */
        }
    }
}

static void mb_uart_init(void)
{
    LATBbits.LATB7   = 1;                           /* Giữ mức nghỉ cao (Idle High) trước khi bật UART */
    TRISBbits.TRISB7 = 0;                           /* TX */
    TRISBbits.TRISB8 = 1;                           /* RX (pull-up nội đã bật ở pins_init) */
#if MB_RS485_DE
    LATBbits.LATB6   = 0;
    TRISBbits.TRISB6 = 0;                           /* DE/RE */
#endif

    __builtin_write_OSCCONL(OSCCON & ~(1u << 6));   /* mở khóa PPS            */
    RPOR2bits.RP39R   = 0x01;                       /* U1TX -> RP39 (RB7)     */
    RPINR18bits.U1RXR = 40;                         /* U1RX <- RP40 (RB8)     */
    __builtin_write_OSCCONL(OSCCON | (1u << 6));    /* khóa PPS               */

    U1MODE = 0;
    U1STA  = 0;                                     /* ngắt RX mỗi byte        */
    U1BRG  = (uint16_t)(((FCY + (8UL * MB_BAUD)) / (16UL * MB_BAUD)) - 1UL);   /* làm tròn */

    IFS0bits.U1RXIF = 0;
    IPC2bits.U1RXIP = 4;                            /* thấp hơn ADC (6)        */
    IEC0bits.U1RXIE = 1;
    U1MODEbits.UARTEN = 1;
    U1STAbits.UTXEN   = 1;
}

static void mb_send(const uint8_t *p, uint16_t n)
{
#if MB_RS485_DE
    LATBbits.LATB6 = 1;
    __delay_us(2);
#endif
    while (n--) {
        while (U1STAbits.UTXBF) ;
        U1TXREG = *p++;
    }
#if MB_RS485_DE
    Nop();                                          /* Chờ 1 Tcy để U1TXREG nạp vào U1TSR, kéo TRMT = 0 */
    Nop();
    while (!U1STAbits.TRMT) ;
    __delay_us(2);                                  /* Giữ DE thêm 2 µs cho bit Stop thoát hết khỏi transceiver */
    LATBbits.LATB6 = 0;
#endif
}

static uint8_t mb_unlocked(void)
{
    return ((int32_t)(g_unlock_until - ms_now()) > 0) ? 1u : 0u;
}

static uint8_t mb_read_reg(uint16_t a, uint16_t *v)
{
    uint32_t t;
    int32_t  d;

    switch (a) {
    case MB_REG_STATE:       *v = (uint16_t)g_state;               break;
    case MB_REG_FAULT:       *v = g_fault;                         break;
    case MB_REG_M:           *v = g_m_q15;                         break;
    case MB_REG_VFB:         *v = g_vfb_avg;                       break;
    case MB_REG_IFB:         *v = adc_of(&g_ifb_q4);               break;
    case MB_REG_TFB:         *v = adc_of(&g_tfb_q4);               break;
    case MB_REG_TEMP:        *v = (uint16_t)g_temp_c10;            break;
    case MB_REG_FREQ:        *v = g_cfg_freq;                      break;
    case MB_REG_VFB_TARGET:  *v = g_cfg_vfb_target;                break;
    case MB_REG_IFB_TRIP:    *v = g_cfg_ifb_trip;                  break;
    case MB_REG_KP:          *v = g_cfg_kp;                        break;
    case MB_REG_KI:          *v = g_cfg_ki;                        break;
    case MB_REG_SS_MS:       *v = g_cfg_ss_ms;                     break;
    case MB_REG_CMD:         *v = g_remote_en;                     break;
    case MB_REG_UPTIME_LO:   t = ms_now() / 1000UL; *v = (uint16_t)(t & 0xFFFFu); break;
    case MB_REG_UPTIME_HI:   t = ms_now() / 1000UL; *v = (uint16_t)(t >> 16);     break;
    case MB_REG_RETRY:       *v = g_retry;                         break;
    case MB_REG_FW:          *v = FW_VERSION;                      break;
    case MB_REG_UNLOCK:
        d  = (int32_t)(g_unlock_until - ms_now());
        *v = (d > 0) ? (uint16_t)((d + 999L) / 1000L) : 0u;
        break;
    default:
        return 1;                                   /* địa chỉ không hợp lệ    */
    }
    return 0;
}

static uint8_t mb_write_reg(uint16_t a, uint16_t v, uint8_t commit)
{
    switch (a) {
    case MB_REG_FREQ:
        if (g_state != ST_IDLE && g_state != ST_FAULT) return MB_EXC_DEVICE_FAILURE;
        if (v != 50u && v != 60u) return MB_EXC_ILLEGAL_VALUE;
        if (commit) g_cfg_freq = v;
        return 0;

    case MB_REG_VFB_TARGET:
        if (!mb_unlocked()) return MB_EXC_DEVICE_FAILURE;
        if (v < VFB_TARGET_MIN || v > VFB_TARGET_MAX) return MB_EXC_ILLEGAL_VALUE;
        if (commit) g_cfg_vfb_target = v;
        return 0;

    case MB_REG_IFB_TRIP:
        if (!mb_unlocked()) return MB_EXC_DEVICE_FAILURE;
        if (v < 100u || v > IFB_TRIP_LIMIT) return MB_EXC_ILLEGAL_VALUE;
        if (commit) g_cfg_ifb_trip = v;
        return 0;

    case MB_REG_KP:
        if (v > 64u) return MB_EXC_ILLEGAL_VALUE;
        if (commit) g_cfg_kp = v;
        return 0;

    case MB_REG_KI:
        if (v > 64u) return MB_EXC_ILLEGAL_VALUE;
        if (commit) g_cfg_ki = v;
        return 0;

    case MB_REG_SS_MS:
        if (v < 100u || v > 10000u) return MB_EXC_ILLEGAL_VALUE;
        if (commit) g_cfg_ss_ms = v;
        return 0;

    case MB_REG_CMD:
        if (v < 1u || v > 3u) return MB_EXC_ILLEGAL_VALUE;
        if (commit) {
            if (v == 1u)      g_remote_en = 1;
            else if (v == 2u) g_remote_en = 0;
            else              g_clear_req = 1;
        }
        return 0;

    case MB_REG_UNLOCK:
        if (v != MB_UNLOCK_KEY) return MB_EXC_ILLEGAL_VALUE;
        if (commit) g_unlock_until = ms_now() + MB_UNLOCK_MS;
        return 0;

    default:
        return MB_EXC_ILLEGAL_ADDRESS;              /* chỉ-đọc hoặc không tồn tại */
    }
}

/* Gọi liên tục trong vòng lặp chính: khi bus im lặng >= MB_FRAME_GAP_MS thì xử lý khung. */
static void mb_poll(void)
{
    uint8_t  local[MB_RX_BUF];
    uint8_t  i, len, ovf;
    uint16_t n, last, nowl;
    if (U1STAbits.OERR) {
    U1STAbits.OERR = 0;     /* Giải phóng khóa phần cứng khi bus RS485 bị nhiễu làm tràn FIFO */
}

    if (mb_rx_len == 0u) return;
    last = mb_rx_last;
    nowl = (uint16_t)ms_now();
    if ((uint16_t)(nowl - last) < MB_FRAME_GAP_MS) return;

    IEC0bits.U1RXIE = 0;                            /* khóa ngắt RX khi sao chép */
    if (mb_rx_last != last) {                       /* vừa có byte mới: đợi tiếp */
        IEC0bits.U1RXIE = 1;
        return;
    }
    len = mb_rx_len;
    ovf = mb_rx_ovf;
    for (i = 0; i < len; i++) local[i] = mb_rx[i];
    mb_rx_len = 0;
    mb_rx_ovf = 0;
    IEC0bits.U1RXIE = 1;

    if (ovf) return;                                /* khung quá dài: bỏ        */
    n = mb_process(MB_SLAVE_ADDR, local, len, mb_tx, (uint16_t)sizeof(mb_tx),
                   mb_read_reg, mb_write_reg);
    if (n) mb_send(mb_tx, n);
}
#endif /* USE_MODBUS */

#if USE_HW_OC_FAULT
/* Tự kiểm tra lúc khởi động (PWM chưa chạy, chưa có dòng): IFB phải thấp hơn ngưỡng
 * một khoảng OC_SELFTEST_MARGIN thì comparator 2 mới phải báo COUT = 1 (VIN+ > VIN-).
 * Trả về 0 nếu COUT = 0 (sai cực tính/ngưỡng quá thấp/cấu hình sai) hoặc IFB lúc nghỉ
 * đã gần hoặc vượt ngưỡng (offset, dây sai). Chỉ bắt được ngưỡng quá THẤP hoặc cấu hình
 * sai; KHÔNG bắt được ngưỡng quá cao, nên vẫn phải thử bàn bằng nguồn DC lên IFB.      */
static uint8_t oc_selftest(void)
{
    uint16_t ifb = adc_of(&g_ifb_q4);

    if ((uint16_t)(ifb + OC_SELFTEST_MARGIN) >= OC_REF_COUNTS) return 0;
    return CM2CONbits.COUT ? 1 : 0;
}
#endif

static int16_t ntc_temp_c10(uint16_t adc, uint8_t *valid)
{
    float v_adc, v_node, r, tk;

    if (adc < 20u) { *valid = 0; return -999; }                 /* NTC hở / chưa cắm */
    *valid = 1;
    if (adc >= 4085u) return 1500;                              /* NTC chập: 150,0 °C */

    v_adc  = (float)adc * (3.3f / 4095.0f);
    v_node = v_adc * ((R_TOP_OHM + R_BOT_OHM) / R_BOT_OHM);
    if (v_node >= (NODE_VSUPPLY - 0.05f)) return 1500;
    r  = R_EQ_OHM * (NODE_VSUPPLY - v_node) / v_node;
    tk = 1.0f / (1.0f / 298.15f + logf(r / NTC_R25) / NTC_BETA);
    return (int16_t)((tk - 273.15f) * 10.0f);
}

static void set_frequency(void)
{
    float f = (float)g_cfg_freq;
    g_dphase = (uint32_t)(f * 4294967296.0f / FS_HZ);
}

static void set_state(state_t s, uint32_t now)
{
    g_state   = s;
    g_t_state = now;

    switch (s) {
    case ST_IDLE:
        hw_trip();
        break;

    case ST_PRECHARGE:
        g_run = 0;
        sd_enable();
        pwm_lowside_on();                           /* nạp bootstrap           */
        break;

    case ST_SOFTSTART:
        set_frequency();
        g_ss_ms   = g_cfg_ss_ms;
        g_ss_step = (uint16_t)(((uint32_t)g_m_max_q15 * 10UL) / g_ss_ms);
        g_m_q15   = 0;
        g_phase   = 0;
        PDC1 = HALF_PERIOD;  PDC2 = HALF_PERIOD;
        g_ov_cnt = g_uv_cnt = 0;
        pwm_outputs_off();                          /* bỏ MOSFET phía thấp (đang bật để nạp bootstrap)   */
        __delay_us(5);                              /* > dead-time lớn nhất (3 us): tránh xuyên dòng khi nhả override */
        pwm_outputs_enable();
#if USE_HW_OC_FAULT
        CM2CONbits.CEVT = 0;                        /* xóa sự kiện cũ trước khi chạy */
#endif
        g_run = 1;
        break;

    case ST_RUN:
        g_e_prev = (int16_t)g_cfg_vfb_target - (int16_t)g_vfb_avg;
        g_vfb_new = 0;
        g_ov_cnt = g_uv_cnt = 0;
        break;

    default:
        break;
    }
}

static void enter_fault(uint8_t code, uint32_t now)
{
    hw_trip();
    g_fault = code;
    if (g_retry < 255) g_retry++;
    set_state(ST_FAULT, now);
}

static uint8_t enabled(void)
{
    if (!g_remote_en) return 0;                     /* dừng theo lệnh Modbus   */
#if USE_SPWMEN
    return JP_EN ? 1 : 0;
#else
    return 1;
#endif
}

/*------------------ Tác vụ hướng sự kiện: ổn áp PI & bảo vệ OV/UV ----------*/
static void task_vfb_pi(uint32_t now)
{
    uint16_t vfb, tgt, vfb_ov, vfb_uv;
    int16_t  e;
    int32_t  dm, mn;

    if (!g_vfb_new) return;
    g_vfb_new = 0;

    if (g_state != ST_RUN) return;

    vfb    = g_vfb_avg;
    tgt    = g_cfg_vfb_target;
    vfb_ov = (uint16_t)(((uint32_t)tgt * VFB_OV_PCT) / 100UL);
    vfb_uv = (uint16_t)(((uint32_t)tgt * VFB_UV_PCT) / 100UL);

    e  = (int16_t)tgt - (int16_t)vfb;
    dm = ((int32_t)g_cfg_kp * (e - g_e_prev) + (int32_t)g_cfg_ki * e) >> PI_SHIFT;
    mn = (int32_t)g_m_q15 + dm;

    if (mn < 0)                      mn = 0;
    /* Lưu ý: Nếu bạn đã sửa Lỗi 1, thay M_MAX_Q15 ở dòng dưới bằng g_m_max_q15 */
    if (mn > (int32_t)g_m_max_q15)     mn = g_m_max_q15;
    g_m_q15  = (uint16_t)mn;
    g_e_prev = e;

    if (vfb > vfb_ov) {
        if (++g_ov_cnt >= OV_CNT_MAX) { enter_fault(FAULT_OV, now); return; }
    } else {
        g_ov_cnt = 0;
    }

    if (vfb < vfb_uv) {
        if (++g_uv_cnt >= UV_CNT_MAX) { enter_fault(FAULT_UV, now); return; }
    } else {
        g_uv_cnt = 0;
    }
}
/*------------------------- Tác vụ chu kỳ 10 ms ------------------------------*/
static void task_10ms(uint32_t now)
{
    uint16_t vfb          = g_vfb_avg;
    uint16_t tgt          = g_cfg_vfb_target;
    uint16_t vfb_ramp_end = (uint16_t)(((uint32_t)tgt * VFB_RAMP_END_PCT) / 100UL);
    uint8_t  clear_req    = g_clear_req;
    g_clear_req = 0;                  /* tránh yêu cầu tồn đọng làm bỏ qua thời gian chờ ở lỗi sau */

    /* lỗi do ISR báo (quá dòng) */
    if (g_fault != FAULT_NONE && g_state != ST_FAULT) {
        enter_fault(g_fault, now);
        return;
    }

    if (g_state >= ST_PRECHARGE && g_state <= ST_RUN && !enabled()) {
        set_state(ST_IDLE, now);
        return;
    }

    switch (g_state) {

    case ST_BOOT:
        if ((now - g_t_state) >= 500) {
#if USE_HW_OC_FAULT
            if (!oc_selftest()) {                   /* lỗi cấu hình: khóa hẳn, LED 6 lần */
                g_retry = 255;
                enter_fault(FAULT_SELFTEST, now);
                break;
            }
#endif
            set_state(enabled() ? ST_PRECHARGE : ST_IDLE, now);
        }
        break;

    case ST_IDLE:
        if (enabled()) set_state(ST_PRECHARGE, now);
        break;

    case ST_PRECHARGE:
        if ((now - g_t_state) >= PRECHARGE_MS) set_state(ST_SOFTSTART, now);
        break;

    case ST_SOFTSTART: {
        uint16_t vfb_ov = (uint16_t)(((uint32_t)tgt * VFB_OV_PCT) / 100UL);
        uint16_t vfb_uv = (uint16_t)(((uint32_t)tgt * VFB_UV_PCT) / 100UL);
        uint16_t m_ceil = g_m_max_q15;      /* đổi thành M_MAX_Q15 nếu chưa khai báo g_m_max_q15 */

        if (g_m_q15 + g_ss_step < m_ceil) g_m_q15 += g_ss_step;
        else                               g_m_q15  = m_ceil;

        /* Giám sát quá áp ngay cả trong lúc khởi động mềm */
        if (vfb > vfb_ov) {
            if (++g_ov_cnt >= OV_CNT_MAX) { enter_fault(FAULT_OV, now); break; }
        } else {
            g_ov_cnt = 0;
        }

        /* Chuyển sang vòng kín PI khi đạt 94% mục tiêu HOẶC đã chạm trần điều chế
         * mà điện áp vẫn nằm trên ngưỡng thấp áp (tránh kẹt lỗi UV khi DC bus thấp) */
        if (vfb >= vfb_ramp_end) {
            set_state(ST_RUN, now);
        } else if (g_m_q15 >= m_ceil) {
            if (vfb > vfb_uv) {
                set_state(ST_RUN, now);
            } else if ((now - g_t_state) > (uint32_t)g_ss_ms + 500UL) {
                enter_fault(FAULT_UV, now);
            }
        }
        break;
    }

    case ST_RUN:
        if ((now - g_t_state) > 60000UL) g_retry = 0;   /* chạy ổn định 60 s */
        break;

    case ST_FAULT:
        if (clear_req) {                            /* lệnh xóa lỗi từ Modbus */
            if (g_fault != FAULT_SELFTEST) {        /* tự kiểm tra hỏng: phải tắt nguồn */
                g_retry   = 0;
                g_t_state = now - RETRY_DELAY_MS;   /* bỏ qua thời gian chờ */
            }
        }
        if (g_retry <= MAX_RETRY &&
            enabled() &&                            /* đang bị lệnh dừng thì không tự chạy lại */
            (now - g_t_state) >= RETRY_DELAY_MS &&
            (g_fault != FAULT_OT || (g_temp_valid && g_temp_c10 < OT_CLEAR_C10))) {
            g_fault = FAULT_NONE;
            set_state(ST_PRECHARGE, now);
        }
        break;
    }
}

/*------------------------ Tác vụ chu kỳ 500 ms: nhiệt độ + quạt -------------*/
static void task_temp(uint32_t now)
{
    g_temp_c10 = ntc_temp_c10(adc_of(&g_tfb_q4), &g_temp_valid);
    uint16_t tfb_adc = g_tfb_q4 >> 4;

    if (!g_temp_valid) {
        FAN_LAT = 1;                                    /* không có cảm biến   */
#if NTC_OPEN_FAULT
        if (g_state >= ST_PRECHARGE && g_state <= ST_RUN) enter_fault(FAULT_OT, now);
#endif
        return;
    }

    if (g_temp_c10 >= FAN_ON_C10)       FAN_LAT = 1;
    else if (g_temp_c10 <= FAN_OFF_C10) FAN_LAT = 0;

    if (g_temp_c10 >= OT_TRIP_C10 && g_state >= ST_PRECHARGE && g_state <= ST_RUN) {
        enter_fault(FAULT_OT, now);
    }
}

/*------------------------------ LED trạng thái ------------------------------*/
static void led_update(uint32_t now)
{
    switch (g_state) {
    case ST_RUN:
        LED_LAT = 1;                                    /* sáng liên tục       */
        break;

    case ST_FAULT: {                                    /* N lần chớp, tắt 2 s */
        uint32_t n     = g_fault;
        uint32_t cycle = n * 400UL + 2000UL;
        uint32_t p     = (now - g_t_state) % cycle;
        LED_LAT = (p < n * 400UL) ? ((p % 400UL) < 200UL) : 0;
        break;
    }

    case ST_IDLE:
        LED_LAT = ((now % 2000UL) < 100UL);             /* nháy chậm           */
        break;

    default:
        LED_LAT = ((now % 200UL) < 100UL);              /* nháy nhanh khi khởi động */
        break;
    }
}

/*---------------------------------- main ------------------------------------*/
int main(void)
{
    uint32_t now, t10 = 0, t500 = 0;

    clock_init();

    /* Thứ tự khởi động an toàn (PCB đã chốt, không có linh kiện kéo thêm):
     * giữ SD = 1 và ép PWM1/PWM2 về 0 càng sớm càng tốt, rồi mới làm việc chậm. */
    IOCON3 = 0;                                     /* trả RB10, RB11 về GPIO (đọc jumper dead-time) */
    pins_init();                                    /* SD = 1 ngay, kéo lên nội cho jumper           */
#if USE_HW_OC_FAULT
    oc_comparator_init();
#endif
    pwm_init(NS_TO_PWM(DT_DEFAULT_NS));             /* PWM1/2 ép về 0                                */

    __delay_us(200);                                /* chờ mức kéo lên nội ổn định                   */
    g_dt_sel = (uint8_t)(((JP_DT1 ? 0 : 1) << 1) | (JP_DT0 ? 0 : 1));
    {
        static const uint16_t dt_ns[4] = { 1000, 1500, 2000, 3000 };
        uint16_t sel_dt_ns = dt_ns[g_dt_sel];
        uint32_t m_limit;

        set_deadtime(NS_TO_PWM(sel_dt_ns));
        g_min_pulse_cnt = NS_TO_PWM(sel_dt_ns + MIN_ON_EFFECTIVE_NS);

        m_limit = 32768UL - ((65536UL * (uint32_t)g_min_pulse_cnt) / PWM_PERIOD_CNT);
        g_m_max_q15 = (m_limit < M_MAX_Q15) ? (uint16_t)m_limit : M_MAX_Q15;
    }

    sine_init();
    adc_init();
    pwm_adc_sync_start();
#if USE_MODBUS
    mb_uart_init();
#endif

    set_state(ST_BOOT, ms_now());

    for (;;) {
        ClrWdt();
        now = ms_now();
        
        task_vfb_pi(now);

        if ((now - t10) >= 10)   { t10  = now; task_10ms(now); }
        if ((now - t500) >= 500) { t500 = now; task_temp(now); }
        led_update(now);

#if USE_MODBUS
        mb_poll();
#endif
    }
    return 0;
}
