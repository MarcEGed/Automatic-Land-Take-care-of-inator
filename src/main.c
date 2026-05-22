/*
 * Project 7 ? Automatic Irrigation / Greenhouse Controller
 *
 * Hardware
 *  - Moisture sensor  : AN0 (RA0)
 *  - Light sensor     : AN1 (RA1)
 *  - Water pump relay : RD0  (active-high)
 *  - Grow-light relay : RD1  (active-high)
 *  - HD44780 LCD 4-bit: RS=RC0, EN=RC1, D4-D7=RB4-RB7
 *  - UART TX/RX       : RC6/RC7  (EUSART1, 9600 baud)
 */

// ---------------------------------------------------------------------------
// Configuration bits
// ---------------------------------------------------------------------------
#pragma config FOSC   = HSMP         //High-speed crystal/resonator
#pragma config WDTEN  = OFF
#pragma config LVP    = OFF
#pragma config MCLRE  = EXTMCLR   //tie MCLR high (10 k to Vdd) in Proteus
#pragma config BOREN  = OFF
#pragma config PWRTEN = ON

#include <xc.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define _XTAL_FREQ 4000000UL

// ---------------------------------------------------------------------------
// Thresholds  (10-bit ADC, 0-1023)
// ---------------------------------------------------------------------------
#define MOISTURE_ON_THRESH    400u  // pump ON  when moisture <  400
#define MOISTURE_OFF_THRESH   450u  // pump OFF when moisture >  450
#define LIGHT_ON_THRESH       300u  // light ON  when light   <  300
#define LIGHT_OFF_THRESH      350u  // light OFF when light   >  350

#define MIN_DWELL_SECS        5u    // prevent fast toggling

// ---------------------------------------------------------------------------
// State machine enum
// ---------------------------------------------------------------------------
typedef enum {
    STATE_IDLE     = 0,
    STATE_WATERING = 1,
    STATE_LIGHTING = 2,
    STATE_DUAL     = 3
} GreenState_t;

// ---------------------------------------------------------------------------
// Globals
// ---------------------------------------------------------------------------
volatile uint16_t g_moisture        = 512;  // ADC CH0 result
volatile uint16_t g_light           = 512;  // ADC CH1 result
volatile uint8_t  g_adc_ch          = 0;    // which channel is pending
volatile uint8_t  g_adc_ready       = 0;    // both channels sampled flag

volatile uint32_t g_tick_sec        = 0;    // seconds since power-on (Timer0)
volatile uint8_t  g_pump_on         = 0;    // mirrors RD0

volatile uint32_t g_pump_runtime_s  = 0;    // total pump-on seconds (Timer1)
volatile uint8_t  g_tmr1_ticks      = 0;    // counts 0.5-s ticks (2 = 1 s)

volatile uint8_t  g_uart_rx_flag    = 0;    // set on 'T'/'t' reception

// Per-actuator dwell lock (seconds remaining)
volatile uint16_t g_pump_dwell      = 0;
volatile uint16_t g_light_dwell     = 0;

volatile uint16_t g_temp = 0;
volatile uint8_t g_uart_cmd = 0;

// ---------------------------------------------------------------------------
// LCD ? HD44780 4-bit
// RS=RC0  EN=RC1  D4-D7=RB4-RB7
// ---------------------------------------------------------------------------
#define LCD_RS   LATCbits.LATC0
#define LCD_EN   LATCbits.LATC1

static void _lcd_nibble(uint8_t nib){
    LATB = (LATB & 0x0F) | ((nib & 0x0F) << 4);  // drive RB7:RB4
    LCD_EN = 1; 
    __delay_us(2);
    LCD_EN = 0;
    __delay_us(100);                  // > 37 µs hold
}

static void _lcd_send(uint8_t byte, uint8_t rs){
    LCD_RS = rs;
    _lcd_nibble(byte >> 4);
    _lcd_nibble(byte & 0x0F);
}

static void lcd_cmd(uint8_t cmd){
    _lcd_send(cmd, 0);
    if (cmd <= 0x03) 
        __delay_ms(5); 
    else 
        __delay_ms(2);
}

static void lcd_char(char c){ 
    _lcd_send((uint8_t)c, 1);
}

static void lcd_init(void){
    LCD_RS = 0; 
    LCD_EN = 0;
    __delay_ms(50);                // small power on delay
    _lcd_nibble(0x03); 
    __delay_ms(5);
    _lcd_nibble(0x03); 
    __delay_ms(1);
    _lcd_nibble(0x03); 
    __delay_ms(1);
    _lcd_nibble(0x02); 
    __delay_ms(1);  // software reset procedure from datasheet
    lcd_cmd(0x28);  // 2-line, 5×8
    lcd_cmd(0x0C);  // display on, cursor off, blink off
    lcd_cmd(0x06);  // increment cursor, no shift
    lcd_cmd(0x01);  // clear display
    __delay_ms(2);
}

static void lcd_goto(uint8_t row, uint8_t col){
    lcd_cmd(0x80 | ((row ? 0x40 : 0x00) + col));
}

static void lcd_puts(const char *s){
    while (*s) 
        lcd_char(*s++);
}

static void lcd_update(uint16_t moist, uint16_t lux, uint16_t temp_c, GreenState_t st){
    static const char *const sname[] = {"IDLE    ","WATERING","LIGHTING","DUAL    "};
    char buf[17];

    lcd_goto(0, 0);
    snprintf(buf, sizeof(buf), "M:%-3u L:%-3u T:%-2u", moist, lux, temp_c);
    lcd_puts(buf);

    lcd_goto(1, 0);
    snprintf(buf, sizeof(buf), "%-16s", sname[st]);
    lcd_puts(buf);
}

// ---------------------------------------------------------------------------
// UART ? EUSART1  9600 8N1  @ 4 MHz
//   BRGH=1, BRG16=0  ?  SPBRG = Fosc/(16×baud)?1 = 25  (0.16 % error)
// ---------------------------------------------------------------------------
static void uart_init(void){
    TRISCbits.TRISC6 = 0;      // TX output
    TRISCbits.TRISC7 = 1;      // RX input

    TXSTA1bits.SYNC  = 0;      // asynchronous
    TXSTA1bits.BRGH  = 1;      // high speed
    TXSTA1bits.TXEN  = 1;      // enable TX

    BAUDCON1bits.BRG16 = 0;    // 8-bit BRG
    SPBRG1 = 25;               // 9615 baud @ 4 MHz

    RCSTA1bits.SPEN  = 1;      // enable serial port (must come after SPBRG)
    RCSTA1bits.CREN  = 1;      // enable RX

    PIE1bits.RC1IE   = 1;      // RX interrupt
}

static void uart_putc(char c){
    while (!TXSTA1bits.TRMT);
    TXREG1 = (uint8_t)c;
}

static void uart_puts(const char *s){
    while (*s) 
        uart_putc(*s++);
}

// ---------------------------------------------------------------------------
// ADC ? 10-bit, Fosc/32, Vdd/Vss ref
//   At 4 MHz: TAD = 1/(4 000 000/32) = 8 µs  ?
// ---------------------------------------------------------------------------
static void adc_init(void){
    TRISA  |= 0x07;   // RA0, RA1, RA2 inputs
    ANSELA |= 0x07;   // RA0, RA1, RA2 analog

    ADCON1 = 0x00;            // Vref+ = Vdd, Vref- = Vss
    // ADCON2: right-justify(1), 12 TAD(101), Fosc/32(010) = 0b10101010
    ADCON2 = 0b10101010;
    ADCON0bits.ADON = 1;
}

static void adc_start(uint8_t ch){
    ADCON0bits.CHS = ch;      // channel select 
    __delay_us(20);           
    ADCON0bits.GO  = 1;
    PIE1bits.ADIE  = 1;       // enable ADC done interrupt
}

// ---------------------------------------------------------------------------
// Timer0 ? 1 Hz tick
//   16-bit, internal clock, prescaler 1:256
//   Fosc/4 = 1 MHz / 256 = 3906.25 Hz ? reload = 65536?3906 = 61630 = 0xF0BE
// ---------------------------------------------------------------------------
#define T0H  0xF0
#define T0L  0xBE

static void timer0_init(void){
    T0CONbits.T08BIT = 0;    // 16-bit
    T0CONbits.T0CS   = 0;    // internal Fosc/4
    T0CONbits.PSA    = 0;    // prescaler enabled
    T0CONbits.T0PS   = 0b111;// 1:256
    TMR0H = T0H;
    TMR0L = T0L;
    INTCONbits.TMR0IE = 1;
    T0CONbits.TMR0ON  = 1;
}

// ---------------------------------------------------------------------------
// Timer1 ? pump runtime counter, 0.5 s period (2 overflows = 1 s)
//   16-bit, Fosc/4, prescaler 1:8
//   Fosc/4/8 = 125 000 Hz ? 62500 counts = 0.5 s ? reload = 65536?62500 = 3036 = 0x0BDC
// ---------------------------------------------------------------------------
#define T1H  0x0B
#define T1L  0xDC

static void timer1_init(void){
    T1CONbits.TMR1CS = 0b00; // Fosc/4
    T1CONbits.T1CKPS = 0b11; // 1:8
    T1CONbits.RD16   = 1;    // 16-bit single read/write
    TMR1H = T1H;
    TMR1L = T1L;
    PIE1bits.TMR1IE  = 1;
    T1CONbits.TMR1ON = 1;
}

// ---------------------------------------------------------------------------
// Actuator I/O helpers
// ---------------------------------------------------------------------------
#define PUMP_OUT  LATDbits.LATD0
#define LIGHT_OUT LATDbits.LATD1

static void pump_set(uint8_t on){
    PUMP_OUT  = on ? 1 : 0;
    g_pump_on = on;
}

static void light_set(uint8_t on){
    LIGHT_OUT = on ? 1 : 0;
}

// ---------------------------------------------------------------------------
// State-machine evaluation (runs in main loop when g_adc_ready)
// ---------------------------------------------------------------------------
static GreenState_t sm_update(GreenState_t cur, uint16_t moist, uint16_t lux){
    uint8_t cur_pump  = PUMP_OUT;
    uint8_t cur_light = LIGHT_OUT;
    uint8_t new_pump  = cur_pump;
    uint8_t new_light = cur_light;

    // ----PUMP CHECK----
    if (g_pump_dwell == 0){
        if (!cur_pump  && moist < MOISTURE_ON_THRESH)  new_pump = 1;
        if ( cur_pump  && moist > MOISTURE_OFF_THRESH) new_pump = 0;
    }

    // ----GROW-LIGHT CHECK----
    if (g_light_dwell == 0){
        if (!cur_light && lux < LIGHT_ON_THRESH)   new_light = 1;
        if ( cur_light && lux > LIGHT_OFF_THRESH)  new_light = 0;
    }

    // ----Apply changes and add dwell timers----
    if (new_pump != cur_pump){
        pump_set(new_pump);
        g_pump_dwell = MIN_DWELL_SECS;
    }
    if (new_light != cur_light){
        light_set(new_light);
        g_light_dwell = MIN_DWELL_SECS;
    }

    // ----Modify state----
    if (new_pump && new_light)  return STATE_DUAL;
    if (new_pump)               return STATE_WATERING;
    if (new_light)              return STATE_LIGHTING;
    return STATE_IDLE;
}

// ---------------------------------------------------------------------------
// ISR (single priority)
// ---------------------------------------------------------------------------
void __interrupt() ISR(void){
    // ---- ADC conversion complete ----
    if (PIR1bits.ADIF && PIE1bits.ADIE) {
        PIR1bits.ADIF = 0;
        uint16_t val = ((uint16_t)ADRESH << 8) | ADRESL;

        if (g_adc_ch == 0) {
            g_moisture = val;
            g_adc_ch   = 1;
            adc_start(1);
        } else if (g_adc_ch == 1) {
            g_light  = val;
            g_adc_ch = 2;
            adc_start(2);
        } else {
            g_temp     = val;
            g_adc_ch   = 0;
            g_adc_ready = 1;
            PIE1bits.ADIE = 0;
        }
    }

    // ---- Timer0 ? 1-second heartbeat ----
    if (INTCONbits.TMR0IF && INTCONbits.TMR0IE) {
        INTCONbits.TMR0IF = 0;
        TMR0H = T0H;                //must write H before L
        TMR0L = T0L;

        g_tick_sec++;

        //Trigger next ADC pair
        g_adc_ch = 0;
        adc_start(0);

        //Count down dwell locks
        if (g_pump_dwell  > 0) g_pump_dwell--;
        if (g_light_dwell > 0) g_light_dwell--;
    }

    // ---- Timer1 ? pump runtime (0.5 s ticks) ----
    if (PIR1bits.TMR1IF && PIE1bits.TMR1IE) {
        PIR1bits.TMR1IF = 0;
        TMR1H = T1H;
        TMR1L = T1L;

        g_tmr1_ticks++;
        if (g_tmr1_ticks >= 2) {    // 2 × 0.5 s = 1 second
            g_tmr1_ticks = 0;
            if (g_pump_on) g_pump_runtime_s++;
        }
    }

    // ---- UART RX ----
    if (PIR1bits.RC1IF && PIE1bits.RC1IE) {
        // Clear framing/overrun errors first (Proteus can trigger these)
        if (RCSTA1bits.FERR || RCSTA1bits.OERR) {
            RCSTA1bits.CREN = 0;
            RCSTA1bits.CREN = 1;
        }
        uint8_t rx = RCREG1;
        g_uart_cmd     = rx;
        g_uart_rx_flag = 1;
    }
}

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------
void main(void){
    // ---- Port directions & analog/digital ----
    ANSELD  = 0x00; TRISD = 0x00; LATD = 0x00;  // RD0=pump, RD1=light
    ANSELB  = 0x00;
    TRISB   = 0x0F; LATB  = 0x00;               // RB7:RB4 LCD data outputs
    ANSELC  = 0x00;
    TRISCbits.TRISC0 = 0;   // LCD RS
    TRISCbits.TRISC1 = 0;   // LCD EN
    // RC6(TX), RC7(RX) direction set inside uart_init

    // ---- Peripheral init ----
    lcd_init();
    uart_init();
    adc_init();
    timer0_init();
    timer1_init();

    // ---- Interrupts ----
    RCONbits.IPEN   = 0;    // compatible (single-priority) interrupt mode
    INTCONbits.PEIE = 1;    // peripheral interrupts
    INTCONbits.GIE  = 1;    // global enable

    // ---- Startup banner ----
    lcd_goto(0, 0); 
    lcd_puts("Greenhouse Ctrl");
    uart_puts("Greenhouse Controller Ready\r\n");
    uart_puts("Commands: T S R H ?\r\n");
    __delay_ms(1500);

    // Kick off first ADC pair
    g_adc_ch = 0;
    adc_start(0);

    // ---- Working variables ----
    GreenState_t state    = STATE_IDLE;
    uint32_t     last_log = 0;
    char         buf[64];
    static const char *const sname[] = {"IDLE","WATERING","LIGHTING","DUAL"};

    // ---- Main loop ----
    while (1){
        // New ADC readings available?
        if (g_adc_ready){
            g_adc_ready = 0;

            INTCONbits.GIE = 0;
            uint16_t moist  = g_moisture;
            uint16_t lux    = g_light;
            uint16_t temp_r = g_temp;        // raw ADC
            INTCONbits.GIE = 1;

            uint16_t temp_c = (uint32_t)temp_r * 500 / 1023;  // LM35: 10mV/°C

            state = sm_update(state, moist, lux);
            lcd_update(moist, lux, temp_c, state);

            // UART log every 2 seconds
            if ((g_tick_sec - last_log) >= 2){
                last_log = g_tick_sec;
                snprintf(buf, sizeof(buf), "moisture=%u,light=%u,temp=%u,state=%s\r\n", moist, lux, temp_c, sname[state]);
                uart_puts(buf);
            }
        }

        // 'T' command ? pump runtime
        if (g_uart_rx_flag) {
        g_uart_rx_flag = 0;

        INTCONbits.GIE = 0;
        uint8_t  cmd = g_uart_cmd;
        uint32_t rt  = g_pump_runtime_s;
        INTCONbits.GIE = 1;

        switch (cmd) {
            case 'T': case 't':
                snprintf(buf, sizeof(buf), "pump_runtime=%lu s\r\n", rt);
                uart_puts(buf);
                break;

            case 'S': case 's':
                snprintf(buf, sizeof(buf),
                         "moisture=%u,light=%u,temp=%u C,state=%s\r\n",
                         g_moisture, g_light, g_temp, sname[state]);
                uart_puts(buf);
                break;

            case 'R': case 'r':
                INTCONbits.GIE = 0;
                g_pump_runtime_s = 0;
                INTCONbits.GIE = 1;
                uart_puts("pump_runtime reset to 0\r\n");
                break;

            case 'H': case 'h':
                snprintf(buf, sizeof(buf),
                         "moisture ON<%u> OFF<%u> | light ON<%u> OFF<%u>\r\n",
                         MOISTURE_ON_THRESH, MOISTURE_OFF_THRESH,
                         LIGHT_ON_THRESH,    LIGHT_OFF_THRESH);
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