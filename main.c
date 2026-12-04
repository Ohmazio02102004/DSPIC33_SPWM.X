/*=============================================================================
 *  dsPIC33EP128MC504-I/PT  -  B? ?i?u khi?n inverter sin (thay th? EG8010)
 *
 *  Trình biên d?ch : MPLAB XC16 (link thêm th? vi?n toán: -lm)
 *  Fosc = 140 MHz (th?ch anh 8 MHz + PLL) -> Fcy = 70 MIPS
 *
 *  ?i?u ch?   : SPWM ??n c?c 3 m?c, 2 chân c?u PWM1 / PWM2 (complementary,
 *               dead-time ph?n c?ng), sóng mang ~20 kHz, DDS 50/60 Hz
 *  Ph?n h?i   : TFB (AN0), VFB (AN1), IFB (AN2) - ADC 12-bit, 20 kHz/kênh
 *  B?o v?     : quá dòng (trong ISR 20 kHz), quá áp, th?p áp, quá nhi?t
 *  SD         : RC0 -> chân SD c?a 2 IR2110 (m?c cao = t?t); firmware t? gi? SD = 1 ngay khi ch?y
 *  Truy?n thông: Modbus RTU slave (UART1) trên connector ph? n?i RB7 (TX) và RB8 (RX)
 *  C?u trúc   : ISR ADC 20 kHz (?o, b?o v? quá dòng, DDS + duty) | ISR UART RX |
 *               vòng chính (máy tr?ng thái 10 ms, PI 50 ms, nhi?t ?? 500 ms, LED, Modbus)
 *  An toàn    : SD = 1 và PWM = 0 ngay t? ??u; b?y (trap) và ng?t l? c?t PWM r?i reset;
 *               watchdog ~1 s; giám sát xung nh?p (FSCM) n?u USE_FSCM = 1
 *
 *  !!! CH?A BIÊN D?CH / CH?A CH?Y TH? TRÊN PH?N C?NG !!!
 *  Hãy ??i chi?u tên thanh ghi và bit c?u hình v?i datasheet DS70000657 và
 *  file p33EP128MC504.h c?a XC16 tr??c khi n?p. Xem README.md.
 *===========================================================================*/

#include <xc.h>
#include <stdint.h>
#include <math.h>
#include "modbus_core.h"

#define FCY 70000000UL
#include <libpic30.h>               /* __delay_ms / __delay_us */

/* USE_FSCM = 1: b?t giám sát xung nh?p (n?u th?ch anh h?ng -> b?y OscillatorFail -> c?t PWM + reset).
 * C? hai ch? ?? ??u CHO PHÉP ??i xung nh?p b?ng ph?n m?m: clock_init() c?n ?i?u này ?? chuy?n
 * t? FRC sang th?ch anh + PLL. N?u ??t CSDCMD (c?m ??i xung nh?p) thì l?nh chuy?n b? b? qua,
 * clock_init() ch? mãi và watchdog reset liên t?c.                                      */
#define USE_FSCM            1

/*----------------------------- Configuration bits ---------------------------*/
#pragma config GCP      = OFF
#pragma config GWRP     = OFF
#pragma config FNOSC    = FRC       /* kh?i ??ng b?ng FRC, chuy?n sang PLL b?ng ph?n m?m */
#pragma config IESO     = OFF
#pragma config POSCMD   = XT        /* th?ch anh 8 MHz */
#pragma config OSCIOFNC = OFF
#pragma config IOL1WAY  = OFF       /* cho phép m? khóa PPS nhi?u l?n */
#if USE_FSCM
#pragma config FCKSM    = CSECME    /* ??i xung nh?p b?ng ph?n m?m + giám sát xung nh?p (FSCM) */
#else
#pragma config FCKSM    = CSECMD    /* ??i xung nh?p b?ng ph?n m?m, không giám sát            */
#endif
#pragma config PLLKEN   = ON
#pragma config FWDTEN   = ON        /* watchdog luôn b?t */
#pragma config WDTPRE   = PR128
#pragma config WDTPOST  = PS256     /* ~1 s */
#pragma config ICS      = PGD1      /* ICSP trên PGEC1/PGED1 (RB2/RB3) */
#pragma config JTAGEN   = OFF       /* gi?i phóng RB5..RB9 */
#pragma config PWMLOCK  = OFF       /* cho phép ghi thanh ghi PWM tr?c ti?p */

/*------------------------------ Gán chân ------------------------------------*/
#define SD_LAT          LATCbits.LATC0      /* ra  : 1 = t?t IR2110            */
#define SD_TRIS         TRISCbits.TRISC0
#define FAN_LAT         LATCbits.LATC1      /* ra  : qu?t                      */
#define LED_LAT         LATCbits.LATC3      /* ra  : LED tr?ng thái            */
#define JP_EN           PORTBbits.RB8       /* vào : SPWMEN (n?u USE_SPWMEN)   */
#define JP_DT0          PORTBbits.RB9       /* vào : ch?n dead-time            */
#define JP_DT1          PORTBbits.RB10

/*------------------------- C?u hình ng??i dùng ------------------------------*/
#define USE_SPWMEN          0       /* 1: ch? ch?y khi RB8 = 1                  */

/* Truy?n thông Modbus RTU slave qua UART1 trên connector ph? n?i RB7/RB8 (xem README m?c 8) */
#define USE_MODBUS          1
#define MB_SLAVE_ADDR       1
#define MB_BAUD             115200UL
#define MB_FRAME_GAP_MS     3u      /* kho?ng l?ng k?t thúc khung (>= 3,5 ký t?)  */
#define MB_UNLOCK_MS        30000UL /* th?i gian m? khóa thanh ghi b?o v?          */
#define MB_UNLOCK_KEY       0xA55Au
#define MB_RS485_DE         0       /* 1: xu?t DE/RE trên RB6 (ch? n?u RB6 có ra connector) */
#define FW_VERSION          0x0102u
#define NTC_OPEN_FAULT      0       /* 1: NTC h? = l?i quá nhi?t                */

#if USE_SPWMEN && USE_MODBUS
#error "RB8 dùng làm RX c?a Modbus: ??t USE_SPWMEN = 0 ho?c USE_MODBUS = 0"
#endif

/* Quá dòng b?ng ph?n c?ng: comparator 2 (VIN- = C2IN1- = RB0/AN2 = IFB,
 * VIN+ = CVREFIN n?i) -> ngu?n l?i PWM (FLTSRC = 01001). PWM1/PWM2 b? ép v?
 * 0 t?ng chu k? trong vài tr?m ns; ISR th?y c? CEVT thì c?t h?n (SD = 1).
 * M?c ??nh T?T: ch? b?t sau khi th? trên bàn v?i 0,65 V trên IFB (README m?c 5). */
#define USE_HW_OC_FAULT     0

/* B? l?c s? c?a comparator 2 (CM2FLTR, Register 25-6): l?c xung nhi?u r?t ng?n trên IFB.
 * CFSEL = 000 : clock l?c = Fp (70 MHz).  CFDIV: 0=1:1, 1=1:2, 2=1:4, 3=1:8, 4=1:16,
 * 5=1:32, 6=1:64, 7=1:128.  V?i CFDIV = 3, 1 nh?p l?c = 8/70 MHz = 114 ns.
 * ?? tr? th?c = (s? nh?p b? l?c yêu c?u) x (1 nh?p): ?o b?ng oscilloscope khi th? bàn. */
#define OC_COMP_FILTER      1
#define OC_COMP_FILTER_DIV  3

/* CVREF_SETUP(): c?u hình CVREFIN theo s? ?? kh?i CVREF c?a DS70000657:
 *   - VREFSEL (CVRCON<10>) = 0 : CVREFIN l?y t? m?ng ?i?n tr? (không ph?i chân VREF+)
 *   - CVRSS = 0                : ngu?n m?ng ?i?n tr? = AVDD
 *   - CVRR = 1 (d?i th?p)      : V = CVR<3:0> / 24 x AVDD   (CVR = 0..15)
 *   - CVR = 5                  : 5/24 x 3,3 V = 0,6875 V  (h?i cao h?n IFB_TRIP = 0,65 V,
 *                                nên ISR b?t quá dòng kéo dài, ph?n c?ng b?t xung nhanh)
 * Các m?c d?i th?p (AVDD = 3,3 V): CVR=4: 0,55 V ; CVR=5: 0,6875 V ; CVR=6: 0,825 V.
 * ?ã ??i chi?u Register 25-7 (CVRCON): CVRR = 1 -> CVREFIN = (CVR/24) x CVRSRC ;
 * CVRR = 0 -> CVREFIN = CVRSRC/4 + (CVR/32) x CVRSRC ; VREFSEL = 0 -> m?ng ?i?n tr? ;
 * CVR1OE/CVR2OE ghi ?è TRIS/ANSEL nên ?? 0 (không xu?t ra chân).
 * Có th? ghi ?è b?ng #define CVREF_SETUP() riêng. */
#ifndef OC_CVR_VALUE
#define OC_CVR_VALUE        5           /* CVR<3:0> (d?i th?p: V = CVR/24 x AVDD)  */
#endif
#ifndef OC_REF_COUNTS                   /* ng??ng comparator tính theo m?c ADC 12-bit */
#define OC_REF_COUNTS       ((uint16_t)(((uint32_t)OC_CVR_VALUE * 4095UL) / 24UL))
#endif
#define OC_SELFTEST_MARGIN  100         /* ~0,08 V: IFB lúc ngh? ph?i th?p h?n ng??ng ít nh?t ch?ng này */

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

/* Ánh x? ADC: firmware quét AN0, AN1, AN2 theo th? t? -> ADC1BUF0, 1, 2.
 * ??t ch? s? (0 = AN0, 1 = AN1, 2 = AN2) cho t?ng tín hi?u theo PCB ?ã ch?t. */
#define ADC_IDX_TFB         0       /* AN0 (RA0) = TFB  (PCB ?ã ch?t) */
#define ADC_IDX_VFB         1       /* AN1 (RA1) = VFB                */
#define ADC_IDX_IFB         2       /* AN2 (RB0) = IFB                */

/* C? ??nh trong code (không dùng jumper RB5/RB6) */
#define FORCE_FREQ_HZ       50      /* t?n s? ra: 50 ho?c 60                    */
#define FORCE_SOFT          1       /* 1: soft-start ch?m (1,5 s), 0: nhanh (0,5 s) */

/* PWM: chu k? sóng mang = PWM_PERIOD_TCY chu k? l?nh = 3498 / 70 MHz = 49,97 us (20,011 kHz).
 * 3498 chia h?t cho 3 ?? ??ng b? 3 l?n kích ADC m?i chu k? PWM.
 *
 * Mô-?un PWM ??m b?ng xung nh?p riêng nhanh g?p PWM_CLK_MULT l?n FCY: datasheet DS70000657H
 * ghi ?? phân gi?i PWM là TCY/2 (7,14 ns ? 70 MIPS), t?c PWM_CLK_MULT = 2. PTPER, PDCx, DTRx
 * (chu k?, duty, dead-time) ??u tính theo ??n v? này, KHÔNG ph?i chu k? l?nh. Ghi chú trong
 * datasheet c?ng nêu 8,32 ns cho ch? ?? c?n c?nh: hãy ?O t?n s? sóng mang th?c t?; n?u khác
 * 20,011 kHz thì ch?nh PWM_CLK_MULT ho?c công th?c PTPER (README m?c 5).              */
#define PWM_PERIOD_TCY      3498u
#define PWM_CLK_MULT        2u
#define PWM_PERIOD_CNT      (PWM_PERIOD_TCY * PWM_CLK_MULT)     /* 6996 ??n v? PWM          */
#define HALF_PERIOD         (PWM_PERIOD_CNT / 2u)
#define NS_TO_PWM(ns)       ((uint16_t)(((uint32_t)(ns) * ((FCY / 1000000UL) * PWM_CLK_MULT)) / 1000UL))
#define MIN_ON_EFFECTIVE_NS 800u
#define ADC_TRIG_PR         (PWM_PERIOD_TCY / 3u)   /* 1166 chu k? l?nh: 3 trigger/chu k? PWM */
#define FS_HZ               ((float)FCY / (float)PWM_PERIOD_TCY)
#define DT_DEFAULT_NS       1000u               /* dead-time m?c ??nh khi kh?i ??ng   */

/* ?i?u ch? (Q15: 32767 = 1,0) */
#define M_MAX_Q15           31130u      /* 0,95                                */

/* M?c ADC 12-bit (3,3 V = 4095) - HI?U CHU?N L?I THEO BO TH?C                */
#define VFB_TARGET          1861        /* 1,5 V (m?c EG8010 mong ??i)          */
#define VFB_RAMP_END_PCT    94          /* % c?a VFB_TARGET: k?t thúc soft-start */
#define VFB_OV_PCT          125         /* % c?a VFB_TARGET: quá áp              */
#define VFB_UV_PCT          60          /* % c?a VFB_TARGET: th?p áp             */
#define VFB_TARGET_MIN      500         /* gi?i h?n khi ??i qua Modbus           */
#define VFB_TARGET_MAX      2500
#define IFB_TRIP            806         /* 0,65 V (ng??ng LM393 c?)             */
#define IFB_TRIP_LIMIT      1000        /* gi?i h?n trên khi ??i qua Modbus      */
#define OC_FILTER           3           /* s? m?u liên ti?p (3 x 50 us)         */

/* Ki?m tra c?u hình ngay lúc biên d?ch */
#if (PWM_PERIOD_TCY % 3u) != 0u
#error "PWM_PERIOD_TCY ph?i chia h?t cho 3 (3 l?n kích ADC m?i chu k? PWM)"
#endif
#if PWM_PERIOD_CNT > 65535u
#error "PWM_PERIOD_CNT v??t thanh ghi PTPER 16 bit"
#endif
#if (FORCE_FREQ_HZ != 50) && (FORCE_FREQ_HZ != 60)
#error "FORCE_FREQ_HZ ch? ???c là 50 ho?c 60"
#endif
#if (VFB_TARGET < VFB_TARGET_MIN) || (VFB_TARGET > VFB_TARGET_MAX)
#error "VFB_TARGET n?m ngoài [VFB_TARGET_MIN, VFB_TARGET_MAX]"
#endif
#if IFB_TRIP > IFB_TRIP_LIMIT
#error "IFB_TRIP v??t IFB_TRIP_LIMIT"
#endif
#if (ADC_IDX_TFB == ADC_IDX_VFB) || (ADC_IDX_TFB == ADC_IDX_IFB) || (ADC_IDX_VFB == ADC_IDX_IFB)
#error "ADC_IDX_TFB, ADC_IDX_VFB, ADC_IDX_IFB ph?i khác nhau (0, 1, 2)"
#endif

/* ?o t?i CPU c?a ISR ADC: RB6 = 1 trong ISR (?o ?? r?ng xung b?ng oscilloscope).
 * M?c ??nh T?T; ch? b?t n?u RB6 không n?i v?i m?ch nào khác.                          */
#define DEBUG_ISR_TIMING    0
#if DEBUG_ISR_TIMING && MB_RS485_DE
#error "RB6 không th? v?a là DE/RE c?a RS-485 v?a là chân ?o th?i gian ISR"
#endif
#if DEBUG_ISR_TIMING
#define DBG_ISR_ENTER()     (LATBbits.LATB6 = 1)
#define DBG_ISR_EXIT()      (LATBbits.LATB6 = 0)
#else
#define DBG_ISR_ENTER()     ((void)0)
#define DBG_ISR_EXIT()      ((void)0)
#endif

/* VFB ?ã ch?nh l?u nh?ng v?n còn g?n 100/120 Hz: l?y trung bình h?p (boxcar)
 * 1000 m?u = 50 ms. 50 ms ch?a s? nguyên chu k? g?n c?a c? 100 Hz (5 chu k?)
 * l?n 120 Hz (6 chu k?) nên tri?t g?n cho c? l??i 50 và 60 Hz.              */
#define VFB_HALF_50HZ   200u    /* 10,0 ms = 1/2 chu k? 50 Hz */
#define VFB_HALF_60HZ   167u    /*  8,35 ms = 1/2 chu k? 60 Hz */

/* PI ?i?n áp, ch?y m?i l?n có giá tr? VFB trung bình m?i (50 ms), d?ng gia s? */
#define PI_KP               12
#define PI_KI               8
#define PI_SHIFT            2

/* Th?i gian */
#define PRECHARGE_MS        20
#define SS_SLOW_MS          1500
#define SS_FAST_MS          500         /* >= 10 chu k? l?y trung bình VFB       */
#define RETRY_DELAY_MS      5000UL
#define MAX_RETRY           5
#define OV_CNT_MAX      8       /* ~80 ms */
#define UV_CNT_MAX      50      /* ~500 ms */
/* Nhi?t ?? */
#define NTC_BETA            3950.0f
#define NTC_R25             10000.0f
#define R_TOP_OHM           47000.0f    /* b? chia trên module                   */
#define R_BOT_OHM           68000.0f
#define R22_OHM             10000.0f    /* ?i?n tr? kéo xu?ng c?a c?u NTC        */
#define NODE_VSUPPLY        5.0f
#define R_EQ_OHM            ((R22_OHM * (R_TOP_OHM + R_BOT_OHM)) / (R22_OHM + R_TOP_OHM + R_BOT_OHM))
#define OT_TRIP_C10         850         /* 85,0 C                                */
#define OT_CLEAR_C10        700         /* 70,0 C                                */
#define FAN_ON_C10          450
#define FAN_OFF_C10         400

/*------------------------------ Ki?u d? li?u --------------------------------*/
typedef enum { ST_BOOT = 0, ST_IDLE, ST_PRECHARGE, ST_SOFTSTART, ST_RUN, ST_FAULT } state_t;
typedef enum { FAULT_NONE = 0, FAULT_OC = 2, FAULT_OV = 3, FAULT_UV = 4, FAULT_OT = 5, FAULT_SELFTEST = 6 } fault_t;

/*------------------------------ Bi?n toàn c?c -------------------------------*/
static int16_t           sin_tab[1024];            /* Q15                       */

static volatile uint32_t g_ms;                     /* m?c th?i gian ~1 ms       */
static volatile uint8_t  g_run;                    /* 1: ISR c?p nh?t duty      */
static volatile uint8_t  g_fault;                  /* mã l?i (do ISR ho?c main) */
static volatile uint16_t g_m_q15;                  /* h? s? ?i?u ch?            */
static volatile uint32_t g_phase;                  /* b? tích pha DDS           */
static volatile uint32_t g_dphase;                 /* gia s? pha / m?u          */

static volatile uint16_t g_ifb_q4, g_tfb_q4;       /* ADC ?ã l?c, x16           */
static volatile uint16_t g_vfb_avg;                /* VFB trung bình 50 ms      */
static volatile uint8_t  g_vfb_new;                /* 1: có giá tr? trung bình m?i */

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

/* Tham s? ch?y (trong RAM; m?c ??nh l?y t? #define, ??i ???c qua Modbus) */
static volatile uint16_t g_min_pulse_cnt = NS_TO_PWM(DT_DEFAULT_NS + MIN_ON_EFFECTIVE_NS);
static volatile uint16_t g_m_max_q15     = M_MAX_Q15;
static volatile uint16_t g_cfg_freq       = FORCE_FREQ_HZ;
static volatile uint16_t g_cfg_vfb_target = VFB_TARGET;
static volatile uint16_t g_cfg_ifb_trip   = IFB_TRIP;
static volatile uint16_t g_cfg_kp         = PI_KP;
static volatile uint16_t g_cfg_ki         = PI_KI;
static volatile uint16_t g_cfg_ss_ms      = FORCE_SOFT ? SS_SLOW_MS : SS_FAST_MS;
static volatile uint8_t  g_remote_en      = 1;     /* 0: d?ng theo l?nh Modbus  */
static volatile uint8_t  g_clear_req      = 0;     /* 1: yêu c?u xóa l?i        */
static uint32_t          g_unlock_until   = 0;     /* m?c h?t h?n m? khóa (ms)  */

/*------------------------------- Ti?n ích PWM -------------------------------*/
static inline void pwm_outputs_off(void)            /* H = L = 0               */
{
    IOCON1bits.OVRDAT = 0;  IOCON2bits.OVRDAT = 0;
    IOCON1bits.OVRENH = 1;  IOCON1bits.OVRENL = 1;
    IOCON2bits.OVRENH = 1;  IOCON2bits.OVRENL = 1;
}

static inline void pwm_lowside_on(void)             /* H = 0, L = 1 (n?p bootstrap) */
{
    IOCON1bits.OVRDAT = 1;  IOCON2bits.OVRDAT = 1;  /* bit0 = PWMxL            */
    IOCON1bits.OVRENH = 1;  IOCON1bits.OVRENL = 1;
    IOCON2bits.OVRENH = 1;  IOCON2bits.OVRENL = 1;
}

static void pwm_outputs_enable(void)
{
#if USE_HW_OC_FAULT
    CM2CONbits.CEVT = 0;            /* <--- THÊM DÒNG NÀY: Làm s?ch ch?t l?i ph?n c?ng tr??c khi m? xung */
#endif
    IOCON1bits.OVRENH = 0;
    IOCON1bits.OVRENL = 0;
    IOCON2bits.OVRENH = 0;
    IOCON2bits.OVRENL = 0;
}

static inline void hw_trip(void)                    /* c?t ngay: PWM + SD      */
{
    g_run   = 0;                                    /* d?ng ISR ghi duty tr??c */
    pwm_outputs_off();
    SD_LAT  = 1;
    SD_TRIS = 0;
}

static inline void sd_enable(void)                  /* cho phép IR2110         */
{
    SD_LAT  = 0;
    SD_TRIS = 0;
}

/*------------------- B?y (trap) và ng?t không d? ki?n -----------------------*/
/* M?i l?i nghiêm tr?ng c?a CPU/xung nh?p: c?t PWM và SD tr??c, r?i reset chip.
 * (M?c ??nh c?a XC16 ch? reset; ? ?ây b?o ??m ??u ra t?t ngay c? khi reset b? tr?.) */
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
/* Ch?y 20 kHz: l?c ADC, b?o v? quá dòng, c?p nh?t duty SPWM.                  */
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

    vfb = (&ADC1BUF0)[ADC_IDX_VFB];                 /* ch? s? = th? t? kênh quét */
    ifb = (&ADC1BUF0)[ADC_IDX_IFB];
    tfb = (&ADC1BUF0)[ADC_IDX_TFB];

    /* VFB: trung bình tr??t 2 n?a chu k? AC (tri?t g?n 100/120 Hz, c?p nh?t ~10 ms) */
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

    /* IFB, TFB: l?c thông th?p b?c 1: y += (x - y) / 2^k, l?u d?ng Q4 */
    t = g_ifb_q4; t += (((int32_t)ifb << 4) - t) >> 3; g_ifb_q4 = (uint16_t)t;
    t = g_tfb_q4; t += (((int32_t)tfb << 4) - t) >> 9; g_tfb_q4 = (uint16_t)t;

    if (++div20 >= 20) { div20 = 0; g_ms++; }

    /* ---- b?o v? quá dòng: k?t h?p m?u ADC và ch?t ph?n c?ng Comparator 2 ---- */
    if (ifb > g_cfg_ifb_trip) {
        oc_hit = 1;
    }
#if USE_HW_OC_FAULT
    if (CM2CONbits.CEVT) {
        CM2CONbits.CEVT = 0;                        /* luôn xóa ch?t s? ki?n cho chu k? m?i */
        oc_hit = 1;
    }
    if (!CM2CONbits.COUT) {
        oc_hit = 1;                                 /* b?t tr?ng thái quá dòng duy trì m?c th?p */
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

    /* ---- SPWM ??n c?c 3 m?c: dA = 0,5 + 0,5.m.s ; dB = 0,5 - 0,5.m.s ---- */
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
/*------------------------------ Kh?i t?o ph?n c?ng --------------------------*/
static void clock_init(void)
{
    /* C?n FCKSM cho phép ??i xung nh?p (xem ph?n Configuration bits). N?u th?ch anh không ch?y,
     * các vòng ch? d??i ?ây không k?t thúc và watchdog reset chip l?p l?i; chân PWM lúc này
     * v?n là ngõ vào và ?i?n tr? kéo xu?ng c?a HIN/LIN gi? IR2110 t?t.                  */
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
    SD_LAT  = 1;                                /* SD = 1 (t?t IR2110) ngay l?p t?c      */
    SD_TRIS = 0;                                /* dsPIC ch? ??ng gi? SD, không ph? thu?c pull-up ngoài */
    TRISCbits.TRISC1 = 0;                       /* FAN                         */
    TRISCbits.TRISC3 = 0;                       /* LED                         */

    /* Jumper / c?ng m? r?ng: kéo lên n?i (RB5, RB6 hi?n không dùng) */
    CNPUBbits.CNPUB8  = 1;                      /* RB8 = RX Modbus: pull-up n?i gi? m?c nhàn r?i khi ch?a c?m cáp */
#if USE_MODBUS
    LATBbits.LATB7   = 1;                       /* RB7 = TX Modbus: nhàn r?i ? m?c cao ngay t? ??u */
    TRISBbits.TRISB7 = 0;                       /* (PCB không có ?i?n tr? kéo ngoài)               */
#endif
    CNPUBbits.CNPUB9  = 1;
    CNPUBbits.CNPUB10 = 1;
    CNPDBbits.CNPDB4  = 1;                      /* RB4 = FLT32: kéo xu?ng ?? l?i Class B không b? gi? sau reset */
#if DEBUG_ISR_TIMING
    LATBbits.LATB6   = 0;
    TRISBbits.TRISB6 = 0;                       /* chân ?o th?i gian ISR   */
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
    CVREF_SETUP();                  /* ng??ng CVREFIN ~ 0,6875 V (xem trên)  */
    __delay_us(15);                 /* 1. THÊM: Ch? CVREF ?n ??nh tr??c khi b?t comparator */

    CM2CON = 0;
    CM2CONbits.OPMODE = 0;          /* ch? ?? comparator                     */
    CM2CONbits.CREF   = 1;          /* VIN+ = CVREFIN n?i                    */
    CM2CONbits.CCH    = 0;          /* VIN- = C2IN1- (RB0/AN2 = IFB)         */
    CM2CONbits.CPOL   = 0;          /* COUT = 1 khi VIN+ > VIN- (dòng bình th??ng) */
    CM2CONbits.COE    = 0;          /* ch? dùng n?i b?                       */
    CM2CONbits.EVPOL  = 2;          /* s? ki?n khi COUT: cao -> th?p (quá dòng) */

#if OC_COMP_FILTER
    CM2FLTR = 0;
    CM2FLTRbits.CFSEL   = 0;        /* clock b? l?c = Fp                     */
    CM2FLTRbits.CFDIV   = OC_COMP_FILTER_DIV;
    CM2FLTRbits.CFLTREN = 1;        /* b?t b? l?c s?                         */
#endif

    CM2CONbits.CON    = 1;          /* B?t Comparator 2                      */
    __delay_us(5);                  /* 2. THÊM: Ch? comparator & b? l?c s? ?n ??nh */
    CM2CONbits.CEVT   = 0;          /* Chuy?n xu?ng ?ây ?? xóa c? ch?t lúc kh?i ??ng */
}
#endif

static void pwm_init(uint16_t dt_tcy)
{
    PTCON  = 0;
    PTCON2 = 0;                                 /* PCLKDIV = chia 1: xung nh?p PWM = PWM_CLK_MULT x FCY */
    PTPER  = PWM_PERIOD_CNT - 1u;               /* chu k? = PTPER + 1 ??n v? (xác nh?n b?ng ?o t?n s?) */

    PWMCON1 = 0;  PWMCON2 = 0;                  /* edge-aligned, master time base, IUE=0 */
    PWMCON1bits.DTC = 0;  PWMCON2bits.DTC = 0;  /* dead-time d??ng             */

    PHASE1 = 0;  PHASE2 = 0;
    PDC1 = HALF_PERIOD;  PDC2 = HALF_PERIOD;
    DTR1 = dt_tcy;  ALTDTR1 = dt_tcy;
    DTR2 = dt_tcy;  ALTDTR2 = dt_tcy;

    IOCON1 = 0;  IOCON2 = 0;
    IOCON1bits.PENH = 1;  IOCON1bits.PENL = 1;  IOCON1bits.PMOD = 0;   /* complementary */
    IOCON2bits.PENH = 1;  IOCON2bits.PENL = 1;  IOCON2bits.PMOD = 0;
    pwm_outputs_off();                          /* kh?i ??ng ? tr?ng thái t?t  */

    /* Sau reset, mô-?un PWM gi? l?i Class B FLT32 (chân RB4) ? ch? ?? CH?T: n?u RB4 ? m?c cao
     * thì PWMxH/L b? gi? ? giá tr? l?i và PWM không bao gi? ch?y (datasheet, m?c 16.1.1).
     * FLTMOD có th? ??i b?t k? tr?ng thái FLT32; RB4 còn ???c kéo xu?ng b?ng pull-down n?i
     * (pins_init). FLTDAT = 0: PWMxH = PWMxL = 0 khi có l?i.                            */
    IOCON1bits.FLTDAT = 0;  IOCON2bits.FLTDAT = 0;
    FCLCON1 = 0;            FCLCON2 = 0;
#if USE_HW_OC_FAULT
    /* Ph?i c?u hình khi PTEN = 0 (ghi chú c?a FCLCONx). Ngu?n l?i = comparator 2 (thay FLT32),
     * tích c?c m?c th?p (COUT = 0 <=> IFB > ng??ng), ch? ?? theo t?ng chu k?.            */
    FCLCON1bits.FLTSRC = 0x09;  FCLCON1bits.FLTPOL = 1;  FCLCON1bits.FLTMOD = 1;
    FCLCON2bits.FLTSRC = 0x09;  FCLCON2bits.FLTPOL = 1;  FCLCON2bits.FLTMOD = 1;
#else
    FCLCON1bits.FLTMOD = 3;     FCLCON2bits.FLTMOD = 3;     /* t?t ??u vào l?i (11)  */
#endif

    }

static void set_deadtime(uint16_t dt_tcy)       /* PWM ?ang b? ép v? 0 nên ??i an toàn */
{
    DTR1 = dt_tcy;  ALTDTR1 = dt_tcy;
    DTR2 = dt_tcy;  ALTDTR2 = dt_tcy;
}

static void adc_init(void)
{
    /* Timer3 t?o 3 trigger / chu k? PWM; m?i trigger chuy?n ??i 1 kênh */
    T3CON = 0;
    TMR3  = 0;
    PR3   = ADC_TRIG_PR - 1u;
    T3CONbits.TON = 1;

    AD1CON1 = 0;  AD1CON2 = 0;  AD1CON3 = 0x0008;
    AD1CON1bits.AD12B = 1;                      /* 12-bit, 1 kênh S&H          */
    AD1CON1bits.FORM  = 0;                      /* s? nguyên                   */
    AD1CON1bits.SSRC  = 0x2;                    /* Timer3 k?t thúc l?y m?u     */
    AD1CON1bits.ASAM  = 1;                      /* t? l?y m?u l?i             */
    AD1CON2bits.VCFG  = 0;                      /* AVDD / AVSS                 */
    AD1CON2bits.CSCNA = 1;                      /* quét AN0, AN1, AN2          */
    AD1CON2bits.SMPI  = 2;                      /* ng?t sau m?i 3 kênh         */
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
    /* Lúc này ADC và Timer3 ?ã ch?y (trong adc_init), PWM ?ang t?t (PTEN = 0).
     * Th? t? quét kênh là AN0 (TFB) -> AN1 (VFB) -> AN2 (IFB).
     * Ch? xong 1 vòng quét ??u tiên (AD1IF = 1 ngay sau khi AN2 chuy?n ??i xong). */
    IEC0bits.AD1IE = 0;                 /* t?m t?t ng?t trong lúc c?n pha */
    IFS0bits.AD1IF = 0;
    while (!IFS0bits.AD1IF) ;
    IFS0bits.AD1IF = 0;

    /* Sau khi AN2 v?a xong, l?n tràn ti?p theo c?a TMR3 (v? 0) chính là th?i ?i?m
     * kích m?u AN0 (TFB). Ch? TMR3 v??t qua ng??ng tràn ?? b?t ?úng c?nh kích AN0. */
    while (TMR3 < 1000u) ;
    while (TMR3 >= 1000u) ;             /* TMR3 v?a v? 0 -> AN0 b?t ??u l?y m?u */

    /* ??i thêm 583 Tcy (8,33 us) r?i m?i b?t PWM (PTMR ??m t? 0):
     * -> AN1 (VFB) s? kích m?u t?i 583 Tcy (8,33 us)
     * -> AN2 (IFB) s? kích m?u t?i 1749 Tcy (25,00 us - chính gi?a chu k? PWM)
     * -> AN0 (TFB) s? kích m?u t?i 2915 Tcy (41,65 us) */
    while (TMR3 < 583u) ;
    PTCONbits.PTEN = 1;                 /* khóa ch?t pha PWM và Timer3 */

    IFS0bits.AD1IF = 0;
    IEC0bits.AD1IE = 1;                 /* b?t l?i ng?t ADC */
}
/*------------------------------ Hàm ph? tr? ---------------------------------*/
static uint32_t ms_now(void)                        /* ??c 32-bit an toàn      */
{
    uint32_t a, b;
    do { a = g_ms; b = g_ms; } while (a != b);
    return a;
}

static uint16_t adc_of(volatile uint16_t *q4) { return (uint16_t)(*q4 >> 4); }

/*===========================================================================*
 *  Truy?n thông Modbus RTU (slave) qua UART1 trên connector ph? n?i RB7/RB8
 *  RB7 = TX, RB8 = RX (m?c 3,3 V). Giao th?c n?m trong
 *  modbus_core.c; ? ?ây ch? có ph?n c?ng UART, b?n ?? thanh ghi và vòng th?m dò.
 *
 *  B?n ?? thanh ghi (??c 0x03/0x04, ghi 0x06/0x10; (*) c?n m? khóa):
 *    0 STATE       R   0 BOOT, 1 IDLE, 2 PRECHARGE, 3 SOFTSTART, 4 RUN, 5 FAULT
 *    1 FAULT       R   0 không l?i; 2 OC, 3 OV, 4 UV, 5 OT, 6 SELFTEST
 *    2 M_Q15       R   h? s? ?i?u ch? (32767 = 1,0)
 *    3 VFB         R   VFB trung bình 50 ms (m?c ADC 12-bit)
 *    4 IFB         R   IFB l?c (m?c ADC)
 *    5 TFB         R   TFB l?c (m?c ADC)
 *    6 TEMP_C10    R   nhi?t ?? x10 ?? C (có d?u; -999 = không có c?m bi?n)
 *    7 FREQ_HZ     RW  50 ho?c 60 (có hi?u l?c ? l?n kh?i ??ng ti?p theo)
 *    8 VFB_TARGET  RW* m?c tiêu VFB (m?c ADC)
 *    9 IFB_TRIP    RW* ng??ng quá dòng trong ISR (m?c ADC)
 *   10 PI_KP       RW  0..64
 *   11 PI_KI       RW  0..64
 *   12 SS_MS       RW  100..10000 ms (l?n kh?i ??ng ti?p theo)
 *   13 CMD         RW  ghi 1 = cho phép ch?y, 2 = d?ng, 3 = xóa l?i; ??c = ?ang cho phép
 *   14 UPTIME_LO   R   giây t? lúc b?t (16 bit th?p)
 *   15 UPTIME_HI   R   16 bit cao
 *   16 RETRY       R   s? l?n th? l?i hi?n t?i
 *   17 FW_VERSION  R
 *   18 UNLOCK      RW  ghi MB_UNLOCK_KEY ?? m? khóa (*) trong 30 s; ??c = giây còn l?i
 *  Ghi vào thanh ghi (*) khi ?ang khóa -> ngo?i l? 4. Tham s? ch? n?m trong RAM.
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
static volatile uint16_t mb_rx_last;               /* (uint16_t)g_ms ? byte cu?i */

void __attribute__((interrupt, no_auto_psv)) _U1RXInterrupt(void)
{
    IFS0bits.U1RXIF = 0;

    while (U1STAbits.URXDA) {
        uint8_t ferr = U1STAbits.FERR;              /* Ph?i ??c FERR TR??C khi ??c U1RXREG */
        uint8_t b    = (uint8_t)U1RXREG;            /* Luôn ??c U1RXREG ?? rút s?ch FIFO ph?n c?ng */

        mb_rx_last = (uint16_t)g_ms;                /* ??c 16-bit th?p trên dsPIC là nguyên t? */

        if (ferr) {
            mb_rx_ovf = 1;                          /* Nhi?u làm sai bit Stop: h?y c? khung này */
        } else if (mb_rx_len < (uint8_t)MB_RX_BUF) {
            mb_rx[mb_rx_len++] = b;
        } else {
            mb_rx_ovf = 1;                          /* Khung dài quá b? ??m: ?ánh d?u tràn */
        }
    }
}

static void mb_uart_init(void)
{
    LATBbits.LATB7   = 1;                           /* Gi? m?c ngh? cao (Idle High) tr??c khi b?t UART */
    TRISBbits.TRISB7 = 0;                           /* TX */
    TRISBbits.TRISB8 = 1;                           /* RX (pull-up n?i ?ã b?t ? pins_init) */                        /* RX (pull-up n?i ?ã b?t ? pins_init) */
#if MB_RS485_DE
    LATBbits.LATB6   = 0;
    TRISBbits.TRISB6 = 0;                           /* DE/RE */
#endif

    __builtin_write_OSCCONL(OSCCON & ~(1u << 6));   /* m? khóa PPS            */
    RPOR2bits.RP39R   = 0x01;                       /* U1TX -> RP39 (RB7)     */
    RPINR18bits.U1RXR = 40;                         /* U1RX <- RP40 (RB8)     */
    __builtin_write_OSCCONL(OSCCON | (1u << 6));    /* khóa PPS               */

    U1MODE = 0;
    U1STA  = 0;                                     /* ng?t RX m?i byte        */
    U1BRG  = (uint16_t)(((FCY + (8UL * MB_BAUD)) / (16UL * MB_BAUD)) - 1UL);   /* làm tròn */

    IFS0bits.U1RXIF = 0;
    IPC2bits.U1RXIP = 4;                            /* th?p h?n ADC (6)        */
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
    Nop();                                          /* Ch? 1 Tcy ?? U1TXREG n?p vào U1TSR, kéo TRMT = 0 */
    Nop();
    while (!U1STAbits.TRMT) ;
    __delay_us(2);                                  /* Gi? DE thêm 2 µs cho bit Stop thoát h?t kh?i transceiver */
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
        return 1;                                   /* ??a ch? không h?p l?    */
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
        return MB_EXC_ILLEGAL_ADDRESS;              /* ch?-??c ho?c không t?n t?i */
    }
}

/* G?i liên t?c trong vòng l?p chính: khi bus im l?ng >= MB_FRAME_GAP_MS thì x? lý khung. */
static void mb_poll(void)
{
    uint8_t  local[MB_RX_BUF];
    uint8_t  i, len, ovf;
    uint16_t n, last, nowl;
    if (U1STAbits.OERR) {
    U1STAbits.OERR = 0;     /* Gi?i phóng khóa ph?n c?ng khi bus RS485 b? nhi?u làm tràn FIFO */
}

    if (mb_rx_len == 0u) return;
    last = mb_rx_last;
    nowl = (uint16_t)ms_now();
    if ((uint16_t)(nowl - last) < MB_FRAME_GAP_MS) return;

    IEC0bits.U1RXIE = 0;                            /* khóa ng?t RX khi sao chép */
    if (mb_rx_last != last) {                       /* v?a có byte m?i: ??i ti?p */
        IEC0bits.U1RXIE = 1;
        return;
    }
    len = mb_rx_len;
    ovf = mb_rx_ovf;
    for (i = 0; i < len; i++) local[i] = mb_rx[i];
    mb_rx_len = 0;
    mb_rx_ovf = 0;
    IEC0bits.U1RXIE = 1;

    if (ovf) return;                                /* khung quá dài: b?        */
    n = mb_process(MB_SLAVE_ADDR, local, len, mb_tx, (uint16_t)sizeof(mb_tx),
                   mb_read_reg, mb_write_reg);
    if (n) mb_send(mb_tx, n);
}
#endif /* USE_MODBUS */

#if USE_HW_OC_FAULT
/* T? ki?m tra lúc kh?i ??ng (PWM ch?a ch?y, ch?a có dòng): IFB ph?i th?p h?n ng??ng
 * m?t kho?ng OC_SELFTEST_MARGIN thì comparator 2 m?i ph?i báo COUT = 1 (VIN+ > VIN-).
 * Tr? v? 0 n?u COUT = 0 (sai c?c tính/ng??ng quá th?p/c?u hình sai) ho?c IFB lúc ngh?
 * ?ã g?n ho?c v??t ng??ng (offset, dây sai). Ch? b?t ???c ng??ng quá TH?P ho?c c?u hình
 * sai; KHÔNG b?t ???c ng??ng quá cao, nên v?n ph?i th? bàn b?ng ngu?n DC lên IFB.      */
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

    if (adc < 20u) { *valid = 0; return -999; }                 /* NTC h? / ch?a c?m */
    *valid = 1;
    if (adc >= 4085u) return 1500;                              /* NTC ch?p: 150,0 °C */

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
        pwm_lowside_on();                           /* n?p bootstrap           */
        break;

    case ST_SOFTSTART:
        set_frequency();
        g_ss_ms   = g_cfg_ss_ms;
        g_ss_step = (uint16_t)(((uint32_t)g_m_max_q15 * 10UL) / g_ss_ms);
        g_m_q15   = 0;
        g_phase   = 0;
        PDC1 = HALF_PERIOD;  PDC2 = HALF_PERIOD;
        g_ov_cnt = g_uv_cnt = 0;
        pwm_outputs_off();                          /* b? MOSFET phía th?p (?ang b?t ?? n?p bootstrap)   */
        __delay_us(5);                              /* > dead-time l?n nh?t (3 us): tránh xuyên dòng khi nh? override */
        pwm_outputs_enable();
#if USE_HW_OC_FAULT
        CM2CONbits.CEVT = 0;                        /* xóa s? ki?n c? tr??c khi ch?y */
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
    if (!g_remote_en) return 0;                     /* d?ng theo l?nh Modbus   */
#if USE_SPWMEN
    return JP_EN ? 1 : 0;
#else
    return 1;
#endif
}

/*------------------ Tác v? h??ng s? ki?n: ?n áp PI & b?o v? OV/UV ----------*/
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
    /* L?u ý: N?u b?n ?ã s?a L?i 1, thay M_MAX_Q15 ? dòng d??i b?ng g_m_max_q15 */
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
/*------------------------- Tác v? chu k? 10 ms ------------------------------*/
static void task_10ms(uint32_t now)
{
    uint16_t vfb          = g_vfb_avg;
    uint16_t tgt          = g_cfg_vfb_target;
    uint16_t vfb_ramp_end = (uint16_t)(((uint32_t)tgt * VFB_RAMP_END_PCT) / 100UL);
    uint8_t  clear_req    = g_clear_req;
    g_clear_req = 0;                  /* tránh yêu c?u t?n ??ng làm b? qua th?i gian ch? ? l?i sau */

    /* l?i do ISR báo (quá dòng) */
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
            if (!oc_selftest()) {                   /* l?i c?u hình: khóa h?n, LED 6 l?n */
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
        uint16_t m_ceil = g_m_max_q15;      /* ??i thành M_MAX_Q15 n?u ch?a khai báo g_m_max_q15 */

        if (g_m_q15 + g_ss_step < m_ceil) g_m_q15 += g_ss_step;
        else                               g_m_q15  = m_ceil;

        /* Giám sát quá áp ngay c? trong lúc kh?i ??ng m?m */
        if (vfb > vfb_ov) {
            if (++g_ov_cnt >= OV_CNT_MAX) { enter_fault(FAULT_OV, now); break; }
        } else {
            g_ov_cnt = 0;
        }

        /* Chuy?n sang vòng kín PI khi ??t 94% m?c tiêu HO?C ?ã ch?m tr?n ?i?u ch?
         * mà ?i?n áp v?n n?m trên ng??ng th?p áp (tránh k?t l?i UV khi DC bus th?p) */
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
        if ((now - g_t_state) > 60000UL) g_retry = 0;   /* ch?y ?n ??nh 60 s */
        break;

    case ST_FAULT:
        if (clear_req) {                            /* l?nh xóa l?i t? Modbus */
            if (g_fault != FAULT_SELFTEST) {        /* t? ki?m tra h?ng: ph?i t?t ngu?n */
                g_retry   = 0;
                g_t_state = now - RETRY_DELAY_MS;   /* b? qua th?i gian ch? */
            }
        }
        if (g_retry <= MAX_RETRY &&
            enabled() &&                            /* ?ang b? l?nh d?ng thì không t? ch?y l?i */
            (now - g_t_state) >= RETRY_DELAY_MS &&
            (g_fault != FAULT_OT || (g_temp_valid && g_temp_c10 < OT_CLEAR_C10))) {
            g_fault = FAULT_NONE;
            set_state(ST_PRECHARGE, now);
        }
        break;
    }
}

/*------------------------ Tác v? chu k? 500 ms: nhi?t ?? + qu?t -------------*/
static void task_temp(uint32_t now)
{
    g_temp_c10 = ntc_temp_c10(adc_of(&g_tfb_q4), &g_temp_valid);
    uint16_t tfb_adc = g_tfb_q4 >> 4;

    if (!g_temp_valid) {
        FAN_LAT = 1;                                    /* không có c?m bi?n   */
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

/*------------------------------ LED tr?ng thái ------------------------------*/
static void led_update(uint32_t now)
{
    switch (g_state) {
    case ST_RUN:
        LED_LAT = 1;                                    /* sáng liên t?c       */
        break;

    case ST_FAULT: {                                    /* N l?n ch?p, t?t 2 s */
        uint32_t n     = g_fault;
        uint32_t cycle = n * 400UL + 2000UL;
        uint32_t p     = (now - g_t_state) % cycle;
        LED_LAT = (p < n * 400UL) ? ((p % 400UL) < 200UL) : 0;
        break;
    }

    case ST_IDLE:
        LED_LAT = ((now % 2000UL) < 100UL);             /* nháy ch?m           */
        break;

    default:
        LED_LAT = ((now % 200UL) < 100UL);              /* nháy nhanh khi kh?i ??ng */
        break;
    }
}

/*---------------------------------- main ------------------------------------*/
int main(void)
{
    uint32_t now, t10 = 0, t500 = 0;

    clock_init();

    /* Th? t? kh?i ??ng an toàn (PCB ?ã ch?t, không có linh ki?n kéo thêm):
     * gi? SD = 1 và ép PWM1/PWM2 v? 0 càng s?m càng t?t, r?i m?i làm vi?c ch?m. */
    IOCON3 = 0;                                     /* tr? RB10, RB11 v? GPIO (??c jumper dead-time) */
    pins_init();                                    /* SD = 1 ngay, kéo lên n?i cho jumper           */
#if USE_HW_OC_FAULT
    oc_comparator_init();
#endif
    pwm_init(NS_TO_PWM(DT_DEFAULT_NS));             /* PWM1/2 ép v? 0                                */

    __delay_us(200);                                /* ch? m?c kéo lên n?i ?n ??nh                   */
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