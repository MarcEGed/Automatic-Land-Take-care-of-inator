/*
 * File:   main.c
 * Author: sydie
 *
 * Created on May 20, 2026, 9:21 AM
 */


#pragma config FOSC   = HSMP
#pragma config WDTEN  = OFF
#pragma config LVP    = OFF
#pragma config MCLRE  = EXTMCLR
#pragma config BOREN  = OFF
#pragma config PWRTEN = ON

#include <xc.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define _XTAL_FREQ 4000000UL

// pump ON  when moisture <  400
#define MOISTURE_ON_THRESH    400u
// pump OFF when moisture >  450
#define MOISTURE_OFF_THRESH   450u
// light ON  when light   <  300
#define LIGHT_ON_THRESH       300u
// light OFF when light   >  350
#define LIGHT_OFF_THRESH      350u

// prevent fast toggling
#define MIN_DWELL_SECS        5u

typedef enum {
    STATE_IDLE = 0,
    STATE_WATERING = 1,
    STATE_LIGHTING = 2,
    STATE_DUAL = 3
} GreenState_t;

// ---------------------------------------------------------------------------
// Globals
// ---------------------------------------------------------------------------
// ADC CH0 result
volatile uint16_t MOISTURE_RES = 512;
// ADC CH1 result
volatile uint16_t LIGHT_RES = 512;
// ADC CH2 result
volatile uint16_t TEMP_RES = 0;
// which channel is pending
volatile uint8_t ADC_CH = 0;
// both channels sampled flag
volatile uint8_t BOTH_ADC_CH_SAMPLED = 0;

// seconds since power-on (Timer0)
volatile uint32_t TICK_SEC = 0;

// total pump-on seconds (Timer1)
volatile uint32_t PUMP_RUNTIME_S = 0;
// counts 0.5-s ticks (2 = 1 s)
volatile uint8_t TMR1_TICKS = 0;

// set on 'T'/'t' reception
volatile uint8_t UART_RX_FLAG = 0;

// Per-actuator dwell lock (seconds remaining)
volatile uint16_t PUMP_DWELL = 0;
volatile uint16_t LIGHT_DWELL = 0;

volatile uint8_t UART_CMD = 0;

#define LCD_RS   LATCbits.LATC0
#define LCD_EN   LATCbits.LATC1

static void _lcd_nibble(uint8_t nib) {
    LATB = (LATB & 0x0F) | ((nib & 0x0F) << 4); // drive RB7:RB4
    LCD_EN = 1;
    __delay_us(2);
    LCD_EN = 0;
    __delay_us(100); // > 37 s hold
}

static void _lcd_send(uint8_t byte, uint8_t rs) {
    LCD_RS = rs;
    _lcd_nibble(byte >> 4);
    _lcd_nibble(byte & 0x0F);
}

static void lcd_cmd(uint8_t cmd) {
    _lcd_send(cmd, 0);
    if (cmd <= 0x03)
        __delay_ms(5);
    else
        __delay_ms(2);
}

static void lcd_char(char c) {
    _lcd_send((uint8_t) c, 1);
}

static void lcd_init(void) {
    LCD_RS = 0;
    LCD_EN = 0;
    __delay_ms(50); // small power on delay
    _lcd_nibble(0x03);
    __delay_ms(5);
    _lcd_nibble(0x03);
    __delay_ms(1);
    _lcd_nibble(0x03);
    __delay_ms(1);
    _lcd_nibble(0x02);
    __delay_ms(1); // software reset procedure from datasheet
    lcd_cmd(0x28); // 2-line, 58
    lcd_cmd(0x0C); // display on, cursor off, blink off
    lcd_cmd(0x06); // increment cursor, no shift
    lcd_cmd(0x01); // clear display
    __delay_ms(2);
}

static void lcd_goto(uint8_t row, uint8_t col) {
    lcd_cmd(0x80 | ((row ? 0x40 : 0x00) + col));
}

static void lcd_puts(const char *s) {
    while (*s)
        lcd_char(*s++);
}

static void lcd_update(uint16_t moist, uint16_t lux, uint16_t temp_c, GreenState_t st) {
    static const char *const sname[] = {"IDLE    ", "WATERING", "LIGHTING", "DUAL    "};
    char buf[17];

    lcd_goto(0, 0);
    snprintf(buf, sizeof (buf), "M:%-3u L:%-3u T:%-2u", moist, lux, temp_c);
    lcd_puts(buf);

    lcd_goto(1, 0);
    snprintf(buf, sizeof (buf), "%-16s", sname[st]);
    lcd_puts(buf);
}

static void uart_init(void) {
    TRISCbits.TRISC6 = 0;
    TRISCbits.TRISC7 = 1;

    TXSTA1bits.SYNC = 0;
    TXSTA1bits.BRGH = 1;
    TXSTA1bits.TXEN = 1;

    // 8-bit BRG
    BAUDCON1bits.BRG16 = 0;
    // 9615 baud @ 4 MHz
    SPBRG1 = 25;

    RCSTA1bits.SPEN = 1;
    RCSTA1bits.CREN = 1;

    PIE1bits.RC1IE = 1;
}

static void uart_putc(char c) {
    while (!TXSTA1bits.TRMT);
    TXREG1 = (uint8_t) c;
}

static void uart_puts(const char *s) {
    while (*s)
        uart_putc(*s++);
}

static void adc_init(void) {
    ANSELA |= 0x07;

    // Vref+ = Vdd, Vref- = Vss
    ADCON1 = 0x00;
    // ADCON2: right-justify(1), 12 TAD(101), Fosc/32(010) = 0b10101010
    ADCON2 = 0b10101010;
    ADCON0bits.ADON = 1;
}

static void adc_start(uint8_t ch) {
    ADCON0bits.CHS = ch;
    __delay_us(20);
    ADCON0bits.GO = 1;
    PIE1bits.ADIE = 1;
}

// ---------------------------------------------------------------------------
// Timer0 ? 1 Hz tick
//   16-bit, internal clock, prescaler 1:256
//   Fosc/4 = 1 MHz / 256 = 3906.25 Hz ? reload = 65536?3906 = 61630 = 0xF0BE
// ---------------------------------------------------------------------------
#define T0H  0xF0
#define T0L  0xBE

static void timer0_init(void) {
    // 16-bit
    T0CONbits.T08BIT = 0;
    // internal Fosc/4
    T0CONbits.T0CS = 0;
    // prescaler enabled
    T0CONbits.PSA = 0;
    // 1:256
    T0CONbits.T0PS = 0b111;
    TMR0H = T0H;
    TMR0L = T0L;
    INTCONbits.TMR0IE = 1;
    T0CONbits.TMR0ON = 1;
}

// ---------------------------------------------------------------------------
// Timer1 ? pump runtime counter, 0.5 s period (2 overflows = 1 s)
//   16-bit, Fosc/4, prescaler 1:8
//   Fosc/4/8 = 125 000 Hz ? 62500 counts = 0.5 s ? reload = 65536?62500 = 3036 = 0x0BDC
// ---------------------------------------------------------------------------
#define T1H  0x0B
#define T1L  0xDC

static void timer1_init(void) {
    // Fosc/4
    T1CONbits.TMR1CS = 0b00;
    // 1:8
    T1CONbits.T1CKPS = 0b11;
    // 16-bit single read/write
    T1CONbits.RD16 = 1;
    TMR1H = T1H;
    TMR1L = T1L;
    PIE1bits.TMR1IE = 1;
    T1CONbits.TMR1ON = 1;
}

#define PUMP_ON  LATDbits.LATD0
#define LIGHT_ON LATDbits.LATD1

static void pump_set(uint8_t on) {
    PUMP_ON = on ? 1 : 0;
}

static void light_set(uint8_t on) {
    LIGHT_ON = on ? 1 : 0;
}

static GreenState_t sm_update(GreenState_t cur, uint16_t moist, uint16_t lux) {
    uint8_t cur_pump = PUMP_ON;
    uint8_t cur_light = LIGHT_ON;
    uint8_t new_pump = cur_pump;
    uint8_t new_light = cur_light;

    if (PUMP_DWELL == 0) {
        if (!cur_pump && moist < MOISTURE_ON_THRESH) new_pump = 1;
        if (cur_pump && moist > MOISTURE_OFF_THRESH) new_pump = 0;
    }

    if (LIGHT_DWELL == 0) {
        if (!cur_light && lux < LIGHT_ON_THRESH) new_light = 1;
        if (cur_light && lux > LIGHT_OFF_THRESH) new_light = 0;
    }

    if (new_pump != cur_pump) {
        pump_set(new_pump);
        PUMP_DWELL = MIN_DWELL_SECS;
    }
    if (new_light != cur_light) {
        light_set(new_light);
        LIGHT_DWELL = MIN_DWELL_SECS;
    }

    if (new_pump && new_light) return STATE_DUAL;
    if (new_pump) return STATE_WATERING;
    if (new_light) return STATE_LIGHTING;
    return STATE_IDLE;
}

void __interrupt() ISR(void) {
    if (PIR1bits.ADIF && PIE1bits.ADIE) {
        PIR1bits.ADIF = 0;
        uint16_t val = ((uint16_t) ADRESH << 8) | ADRESL;

        if (ADC_CH == 0) {
            MOISTURE_RES = val;
            ADC_CH = 1;
            adc_start(1);
        } else if (ADC_CH == 1) {
            LIGHT_RES = val;
            ADC_CH = 2;
            adc_start(2);
        } else {
            TEMP_RES = val;
            ADC_CH = 0;
            BOTH_ADC_CH_SAMPLED = 1;
            PIE1bits.ADIE = 0;
        }
    }

    if (INTCONbits.TMR0IF && INTCONbits.TMR0IE) {
        INTCONbits.TMR0IF = 0;
        TMR0H = T0H;
        TMR0L = T0L;

        TICK_SEC++;

        ADC_CH = 0;
        adc_start(0);

        if (PUMP_DWELL > 0) PUMP_DWELL--;
        if (LIGHT_DWELL > 0) LIGHT_DWELL--;
    }

    if (PIR1bits.TMR1IF && PIE1bits.TMR1IE) {
        PIR1bits.TMR1IF = 0;
        TMR1H = T1H;
        TMR1L = T1L;

        TMR1_TICKS++;
        if (TMR1_TICKS >= 2) {
            TMR1_TICKS = 0;
            if (PUMP_ON) PUMP_RUNTIME_S++;
        }
    }

    if (PIR1bits.RC1IF && PIE1bits.RC1IE) {
        // Clear framing/overrun errors first (Proteus can trigger these)
        if (RCSTA1bits.FERR || RCSTA1bits.OERR) {
            RCSTA1bits.CREN = 0;
            RCSTA1bits.CREN = 1;
        }
        uint8_t rx = RCREG1;
        UART_CMD = rx;
        UART_RX_FLAG = 1;
    }
}


#define UART_STATUS_MSG "moisture=%u, light=%u, temp=%u'C, state=%s\r\n"

void main(void) {
    ANSELD = 0x00;
    TRISD = 0x00;
    LATD = 0x00;
    ANSELB = 0x00;
    TRISB = 0x0F;
    LATB = 0x00;
    ANSELC = 0x00;
    TRISCbits.TRISC0 = 0;
    TRISCbits.TRISC1 = 0;

    lcd_init();
    uart_init();
    adc_init();
    timer0_init();
    timer1_init();

    RCONbits.IPEN = 0;
    INTCONbits.PEIE = 1;
    INTCONbits.GIE = 1;

    lcd_goto(0, 0);
    lcd_puts("Greenhouse Ctrl");
    uart_puts("Greenhouse Controller Ready\r\n");
    uart_puts("Commands: T S R H ?\r\n");
    __delay_ms(1500);

    ADC_CH = 0;
    adc_start(0);

    GreenState_t state = STATE_IDLE;
    uint32_t last_log = 0;
    char buf[64];
    static const char *const sname[] = {"IDLE", "WATERING", "LIGHTING", "DUAL"};
    uint16_t temp_c = 0;

    while (1) {
        if (BOTH_ADC_CH_SAMPLED) {

            INTCONbits.GIE = 0;
            BOTH_ADC_CH_SAMPLED = 0;
            uint16_t moist = MOISTURE_RES;
            uint16_t lux = LIGHT_RES;
            uint16_t temp_r = TEMP_RES;
            INTCONbits.GIE = 1;

            // LM35: 10mV/C
            temp_c = (uint32_t) temp_r * 500 / 1023;

            state = sm_update(state, moist, lux);
            lcd_update(moist, lux, temp_c, state);

            // UART log every 2 seconds
            if ((TICK_SEC - last_log) >= 2) {
                last_log = TICK_SEC;
                snprintf(buf, sizeof (buf), UART_STATUS_MSG, moist, lux, temp_c, sname[state]);
                uart_puts(buf);
            }
        }

        if (UART_RX_FLAG) {

            INTCONbits.GIE = 0;
            UART_RX_FLAG = 0;
            uint8_t cmd = UART_CMD;
            uint32_t rt = PUMP_RUNTIME_S;
            INTCONbits.GIE = 1;

            switch (cmd) {
                case 'T': case 't':
                    snprintf(buf, sizeof (buf), "pump_runtime=%lu s\r\n", rt);
                    uart_puts(buf);
                    break;

                case 'S': case 's':
                    snprintf(buf, sizeof (buf),
                            UART_STATUS_MSG,
                            MOISTURE_RES, LIGHT_RES, temp_c, sname[state]);
                    uart_puts(buf);
                    break;

                case 'R': case 'r':
                    INTCONbits.GIE = 0;
                    PUMP_RUNTIME_S = 0;
                    INTCONbits.GIE = 1;
                    uart_puts("pump_runtime reset to 0\r\n");
                    break;

                case 'H': case 'h':
                    snprintf(buf, sizeof (buf),
                            "moisture ON<%u> OFF<%u> | light ON<%u> OFF<%u>\r\n",
                            MOISTURE_ON_THRESH, MOISTURE_OFF_THRESH,
                            LIGHT_ON_THRESH, LIGHT_OFF_THRESH);
                    uart_puts(buf);
                    break;

                case '?':
                    uart_puts("T=runtime S=status R=reset H=thresholds\r\n");
                    break;

                default:
                    uart_puts("unknown cmd, send ? for help\r\n");
                    break;
            }
        }
    }
}