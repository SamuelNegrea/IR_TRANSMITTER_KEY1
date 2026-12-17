/*
 * IR_TRANSMITTER_KEY1
 *
 * MCU: PIC16LF18446 - 20 PIN
 * IDE: MPLAB X
 * COMPILER: XC8
 *
 * FUNZIONAMENTO:
 * - Trasmissione automatica all'accensione
 * - Nessun pulsante
 * - Nessun ricevitore IR
 * - Nessuna EEPROM
 *
 * FRAME:
 * Sender ID = 1
 * Command   = 1
 * Status    = 0
 * Payload   = 0x009 (12 bit bassi)
 * CRC-4     = calcolato con crc4_calculate() = 7 (nibble alto)
 *
 * FRAME = 0x7009
 *
 * CLOCK:
 * HFINTOSC = 32 MHz
 *
 * PWM:
 * PWM6 -> RA1
 * Frequenza = 36.364 kHz
 * Duty cycle = 20%
 *
 * PROTOCOLLO:
 * LSB FIRST
 * Start burst = 1900 us
 * Bit 0 = 600 us
 * Bit 1 = 1200 us
 * Bit space = 600 us
 *
 * FRAME PERIOD:
 * 500 ms start-to-start
 */

#include <xc.h>
#include <stdint.h>

#define _XTAL_FREQ 32000000UL

/* CONFIGURATION */

#pragma config WDTE = OFF

/* FRAME */

#define IR_PAYLOAD         0x009u

/* IR TIMING */

#define IR_START_US        1900u
#define IR_ZERO_US         600u
#define IR_ONE_US          1200u
#define IR_SPACE_US        600u

#define IR_PERIOD_US       500000UL

/* PWM6 */

#define PWM6_PR_VALUE      219u
#define PWM6_DUTY_COUNTS   176u

/* TIMER1 */

static uint32_t timer1_overflows = 0u;

/* FUNCTION PROTOTYPES */

static void clock_init(void);
static void gpio_init(void);
static void pwm6_init(void);
static void timer1_init(void);

static uint16_t timer1_read(void);
static uint32_t timer1_now_us(void);
static void timer1_wait_us(uint16_t duration);

static void pwm_mark(uint16_t duration);
static void pwm_space(uint16_t duration);

static uint8_t crc4_calculate(uint16_t payload12);

static void ir_transmit_frame(uint16_t frame);

/* -------------------------------- */
/* CLOCK                           */
/* -------------------------------- */

static void clock_init(void)
{
    /* HFINTOSC 32 MHz */

    OSCFRQ = 0x06u;
    OSCCON1 = 0x60u;
}

/* -------------------------------- */
/* GPIO                            */
/* -------------------------------- */

static void gpio_init(void)
{
    /* All pins digital */

    ANSELA = 0x00u;
    ANSELB = 0x00u;
    ANSELC = 0x00u;

    /* Only RA1 will be used as output.
       Initially RA1 is input. */

    TRISAbits.TRISA1 = 1;

    LATAbits.LATA1 = 0;

    /* Other ports remain inputs */

    TRISB = 0xFFu;
    TRISC = 0xFFu;
}

/* -------------------------------- */
/* PWM6 INITIALIZATION              */
/* -------------------------------- */

static void pwm6_init(void)
{
    /* Disable PWM6 during configuration */

    PWM6CON = 0x00u;

    /* Select Timer2 for PWM6 */

    CCPTMRS1bits.P6TSEL = 0b01;

    /* PWM period */

    T2PR = PWM6_PR_VALUE;

    /* Duty cycle = 20% */

    PWM6DCH =
        (uint8_t)(PWM6_DUTY_COUNTS >> 2);

    PWM6DCL =
        (uint8_t)((PWM6_DUTY_COUNTS & 0x03u) << 6);

    /* Timer2 clock = FOSC/4 */

    T2CLKCON = 0x01u;

    /* Free-running mode */

    T2HLT = 0x00u;
    T2RST = 0x00u;

    /* Reset Timer2 */

    T2TMR = 0x00u;

    /* Clear Timer2 interrupt flag */

    PIR4bits.TMR2IF = 0;

    /* Start Timer2:
       Prescaler = 1:1
       Postscaler = 1:1 */

    T2CON = 0x80u;

    /* Wait for first Timer2 period */

    while (PIR4bits.TMR2IF == 0)
    {
        ;
    }

    PIR4bits.TMR2IF = 0;

    /* Unlock PPS */

    PPSLOCK = 0x55u;
    PPSLOCK = 0xAAu;

    PPSLOCKbits.PPSLOCKED = 0;

    /* PWM6 output -> RA1 */

    RA1PPS = 0x0Du;

    /* Lock PPS */

    PPSLOCK = 0x55u;
    PPSLOCK = 0xAAu;

    PPSLOCKbits.PPSLOCKED = 1;

    /* Enable PWM6 module */

    PWM6CONbits.EN = 1;

    /* RA1 remains input until first IR burst */

    TRISAbits.TRISA1 = 1;
}

/* -------------------------------- */
/* TIMER1 INITIALIZATION            */
/* -------------------------------- */

static void timer1_init(void)
{
    /* Timer1 clock = FOSC/4 */

    TMR1CLK = 0x01u;

    /* Disable Timer1 gate */

    T1GCON = 0x00u;

    /* Clear Timer1 */

    TMR1H = 0x00u;
    TMR1L = 0x00u;

    /* Clear overflow flag */

    PIR4bits.TMR1IF = 0;

    timer1_overflows = 0u;

    /* T1CON:
       Prescaler = 1:8
       Synchronization = disabled
       RD16 = 1
       Timer1 = ON */

    T1CON = 0x33u;
}

/* -------------------------------- */
/* TIMER1 READ                      */
/* -------------------------------- */

static uint16_t timer1_read(void)
{
    uint8_t low;
    uint8_t high;

    /* Read low byte first */

    low = TMR1L;
    high = TMR1H;

    return ((uint16_t)high << 8) | low;
}

/* -------------------------------- */
/* TIMER1 MICROSECONDS               */
/* -------------------------------- */

static uint32_t timer1_now_us(void)
{
    uint16_t count;

    count = timer1_read();

    /* Check overflow */

    if (PIR4bits.TMR1IF != 0)
    {
        PIR4bits.TMR1IF = 0;

        timer1_overflows++;

        count = timer1_read();
    }

    return
        ((uint32_t)timer1_overflows << 16)
        | (uint32_t)count;
}

/* -------------------------------- */
/* TIMER1 WAIT                      */
/* -------------------------------- */

static void timer1_wait_us(uint16_t duration)
{
    uint32_t start;

    start = timer1_now_us();

    while ((uint32_t)(timer1_now_us() - start) < duration)
    {
        ;
    }
}

/* -------------------------------- */
/* PWM MARK                         */
/* -------------------------------- */

static void pwm_mark(uint16_t duration)
{
    /* Restart PWM period */

    T2TMR = 0x00u;

    /* Enable RA1 output driver */

    TRISAbits.TRISA1 = 0;

    /* Wait for requested mark duration */

    timer1_wait_us(duration);

    /* Disable RA1 output driver */

    TRISAbits.TRISA1 = 1;

    LATAbits.LATA1 = 0;
}

/* -------------------------------- */
/* PWM SPACE                        */
/* -------------------------------- */

static void pwm_space(uint16_t duration)
{
    /* RA1 high impedance */

    TRISAbits.TRISA1 = 1;

    LATAbits.LATA1 = 0;

    timer1_wait_us(duration);
}

/* -------------------------------- */
/* CRC-4                            */
/* -------------------------------- */

static uint8_t crc4_calculate(uint16_t payload12)
{
    uint8_t crc = 0u;
    uint8_t bit_index;
    uint8_t feedback;

    for (bit_index = 0u; bit_index < 12u; bit_index++)
    {
        feedback = (uint8_t)
            ((crc ^ (payload12 >> bit_index)) & 0x01u);

        crc >>= 1;

        if (feedback != 0u)
        {
            crc ^= 0x0Cu;
        }
    }

    return (uint8_t)(crc & 0x0Fu);
}

/* -------------------------------- */
/* IR FRAME TRANSMISSION            */
/* -------------------------------- */

static void ir_transmit_frame(uint16_t frame)
{
    uint8_t i;

    /* START BURST */

    pwm_mark(IR_START_US);

    pwm_space(IR_SPACE_US);

    /* 16 bits, LSB FIRST */

    for (i = 0u; i < 16u; i++)
    {
        if ((frame >> i) & 0x0001u)
        {
            pwm_mark(IR_ONE_US);
        }
        else
        {
            pwm_mark(IR_ZERO_US);
        }

        /* Space between bits */

        if (i < 15u)
        {
            pwm_space(IR_SPACE_US);
        }
    }

    /* Ensure output disabled */

    TRISAbits.TRISA1 = 1;

    LATAbits.LATA1 = 0;
}

/* -------------------------------- */
/* MAIN                             */
/* -------------------------------- */

void main(void)
{
    uint32_t next_frame_start;
    uint16_t frame;

    /* Initialize peripherals */

    clock_init();

    gpio_init();

    timer1_init();

    pwm6_init();

    /* Payload nei 12 bit bassi, CRC-4 nel nibble alto
       (con payload 0x009 il frame vale 0x7009) */

    frame = (uint16_t)(((uint16_t)crc4_calculate(IR_PAYLOAD) << 12)
                       | IR_PAYLOAD);

    /* First frame starts immediately */

    next_frame_start = timer1_now_us();

    while (1)
    {
        /* Wait for scheduled start */

        while ((int32_t)(timer1_now_us() - next_frame_start) < 0)
        {
            ;
        }

        /* Transmit frame */

        ir_transmit_frame(frame);

        /* Schedule next frame:
           500 ms from previous start */

        next_frame_start += IR_PERIOD_US;
    }
}
