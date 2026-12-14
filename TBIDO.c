/*
 * Nhiet ke phong - PIC16F877A DIP-40, thach anh 4 MHz, MPLAB X + XC8.
 * DS18B20 (hoac DS18S20 ghi tren so do), VDD noi +5 V, mot cam bien tren bus.
 *   DQ = RB0 (33), keo len +5 V bang 4.7 kOhm.
 *   LCD 1602 I2C: SCL = RC3 (18), SDA = RC4 (23), VCC = +5 V.
 *   SCL va SDA can tro keo len; dung tro tren module neu da co.
 *   RESET = MCLR (1); TANG = RB1 (34); GIAM = RB2 (35).
 *   Moi nut thuong ho noi xuong GND, moi duong co tro 10 kOhm len +5 V.
 *   Coi active 5 V: RC0 (15) -> tro B -> 2N3904.
 *   LED: RC1 (16) -> tro han dong -> anode LED; cathode -> GND.
 * Ca hai ngo ra bat o muc cao. Nguong duoc giu trong RAM.
 */
#define _XTAL_FREQ 4000000UL
#include <xc.h>
#include <stdint.h>
#include <stdbool.h>

#pragma config FOSC = XT, WDTE = OFF, PWRTE = ON, BOREN = ON
#pragma config LVP = OFF, CPD = OFF, WRT = OFF, CP = OFF

#define DEFAULT_LIMIT_C  35
#define MIN_LIMIT_C       0
#define MAX_LIMIT_C     100
#define HYSTERESIS_C      1
#define KEY_UP_MASK    0x02u   /* RB1 */
#define KEY_DOWN_MASK  0x04u   /* RB2 */
#define BUZZER_MASK    0x01u   /* RC0 */
#define LED_MASK       0x02u   /* RC1 */
#define DQ_INPUT       PORTBbits.RB0
#define DQ_DIRECTION   TRISBbits.TRISB0
#define SCL_INPUT      PORTCbits.RC3
#define SDA_INPUT      PORTCbits.RC4
#define SCL_DIRECTION  TRISCbits.TRISC3
#define SDA_DIRECTION  TRISCbits.TRISC4

/* Backpack PCF8574: P0=RS, P1=RW, P2=E, P3=den nen, P4..P7=D4..D7. */
#define LCD_RS         0x01u
#define LCD_ENABLE     0x04u
#define LCD_BACKLIGHT  0x08u

typedef enum { SENSOR_STARTING, SENSOR_OK, SENSOR_ERROR } sensor_state_t;
static sensor_state_t sensor_state = SENSOR_STARTING;
static uint8_t limit_c = DEFAULT_LIMIT_C;
static int16_t temperature_raw;         /* Don vi 1/16 do C, giu ca dau am. */
static bool alarm_on, screen_dirty = true;
static uint8_t lcd_address;
static char screen[32];                 /* 16 ky tu moi dong. */
static char lcd_drawn[32];

/* 1-Wire. PORTB0 latch luon bang 0. TRIS=1 nha bus cho tro keo len.
 * Khong bat ngat de giu dung cua so lay mau voi thach anh 4 MHz. */
static bool ow_reset(void)
{
    bool present;
    if (!DQ_INPUT) return false;         /* Day DQ dang bi giu thap. */
    DQ_DIRECTION = 0;
    __delay_us(500);
    DQ_DIRECTION = 1;
    __delay_us(64);
    present = !DQ_INPUT;
    __delay_us(420);
    return present && DQ_INPUT;
}

static void ow_write_byte(uint8_t value)
{
    uint8_t n;
    for (n = 0; n < 8; ++n) {
        if (value & 1u) {
            DQ_DIRECTION = 0;
            __delay_us(4);
            DQ_DIRECTION = 1;
            __delay_us(62);
        } else {
            DQ_DIRECTION = 0;
            __delay_us(62);
            DQ_DIRECTION = 1;
            __delay_us(5);
        }
        value >>= 1;
    }
}

static uint8_t ow_read_bit(void)
{
    uint8_t bit_value;
    DQ_DIRECTION = 0;
    __delay_us(2);
    DQ_DIRECTION = 1;
    __delay_us(5);
    bit_value = DQ_INPUT;
    __delay_us(55);
    return bit_value;
}

static uint8_t ow_read_byte(void)
{
    uint8_t n, value = 0;
    for (n = 0; n < 8; ++n) {
        value >>= 1;
        if (ow_read_bit()) value |= 0x80u;
    }
    return value;
}

static uint8_t crc8(const uint8_t *data, uint8_t count)
{
    uint8_t crc = 0, n;
    while (count--) {
        crc ^= *data++;
        for (n = 0; n < 8; ++n)
            crc = (crc & 1u) ? (uint8_t)((crc >> 1) ^ 0x8Cu) : (uint8_t)(crc >> 1);
    }
    return crc;
}

static bool decode_temperature(const uint8_t *s, int16_t *raw)
{
    uint16_t bits;
    uint8_t unused;
    int16_t half_degrees;
    if (crc8(s, 8) != s[8]) return false;
    bits = ((uint16_t)s[1] << 8) | s[0];
    if ((s[4] & 0x9Fu) == 0x1Fu) {
        /* DS18B20: bo cac bit khong xac dinh o do phan giai 9/10/11 bit. */
        unused = (uint8_t)(3u - ((s[4] >> 5) & 3u));
        bits &= (uint16_t)(0xFFFFu << unused);
        *raw = (int16_t)bits;
        return *raw >= -55 * 16 && *raw <= 125 * 16;
    }
    /* DS18S20: byte 4,5 = FFh; COUNT_PER_C = 10h. Moi buoc la 0.5 do C. */
    if (s[4] != 0xFFu || s[5] != 0xFFu || s[7] != 0x10u) return false;
    half_degrees = (int16_t)bits;
    if (half_degrees < -110 || half_degrees > 250) return false;
    *raw = half_degrees * 8;
    return true;
}

static bool sensor_read(int16_t *raw)
{
    uint8_t scratch[9], i;
    if (!ow_read_bit() || !ow_reset()) return false;
    ow_write_byte(0xCC);                 /* Skip ROM: chi mot cam bien tren DQ. */
    ow_write_byte(0xBE);                 /* Read Scratchpad. */
    for (i = 0; i < 9; ++i) scratch[i] = ow_read_byte();
    return decode_temperature(scratch, raw);
}

static void record_reading(bool valid, int16_t raw)
{
    sensor_state_t next = valid ? SENSOR_OK : SENSOR_ERROR;
    if (sensor_state != next || (valid && raw != temperature_raw)) {
        if (valid) temperature_raw = raw;
        sensor_state = next;
        screen_dirty = true;
    }
}

/* Goi moi 10 ms. Trong 800 ms cho chuyen doi, vong lap van quet nut. */
static void sensor_tick(void)
{
    static uint8_t ticks_left;
    static bool converting;
    int16_t raw = 0;
    bool valid;
    if (ticks_left && --ticks_left) return;
    if (converting) {
        valid = sensor_read(&raw);
        record_reading(valid, raw);
        converting = false;
        ticks_left = 20;                 /* Bat dau phep do tiep sau 200 ms. */
    } else if (ow_reset()) {
        ow_write_byte(0xCC);
        ow_write_byte(0x44);             /* Convert T. */
        converting = true;
        ticks_left = 80;
    } else {
        record_reading(false, 0);
        ticks_left = 100;                /* Thu lai sau 1 giay neu rut cam bien. */
    }
}

/* Nhan mot lan = mot buoc. Nhan ca hai cung luc thi cho nha ca hai. */
static void buttons_tick(void)
{
    static uint8_t previous, stable, samples;
    static bool armed = true;
    uint8_t keys = (uint8_t)(~PORTB) & (KEY_UP_MASK | KEY_DOWN_MASK);
    if (keys != previous) {
        previous = keys;
        samples = 1;
    } else if (samples < 3) {
        ++samples;
    }
    if (samples < 3 || keys == stable) return;
    stable = keys;
    if (keys == 0) {
        armed = true;
    } else if (armed) {
        armed = false;
        if (keys == KEY_UP_MASK && limit_c < MAX_LIMIT_C) {
            ++limit_c;
            screen_dirty = true;
        } else if (keys == KEY_DOWN_MASK && limit_c > MIN_LIMIT_C) {
            --limit_c;
            screen_dirty = true;
        }
    }
}

static void update_alarm(void)
{
    int16_t high = (int16_t)limit_c * 16;
    if (sensor_state != SENSOR_OK) alarm_on = false;
    else if (temperature_raw >= high) alarm_on = true;
    else if (temperature_raw <= high - 16 * HYSTERESIS_C) alarm_on = false;
    /* Ghi ca PORTC de latch SCL/SDA luon bang 0 cho ngo ra open-drain. */
    PORTC = alarm_on ? (BUZZER_MASK | LED_MASK) : 0;
}

/* I2C phan mem. TRIS=0 keo xuong; TRIS=1 nha day cho tro keo len +5 V. */
static bool i2c_clock_high(void)
{
    uint8_t tries = 20;
    SCL_DIRECTION = 1;
    do {
        __delay_us(5);
        if (SCL_INPUT) return true;
    } while (--tries);
    return false;
}

static bool i2c_start(void)
{
    SDA_DIRECTION = 1;
    if (!i2c_clock_high() || !SDA_INPUT) return false;
    SDA_DIRECTION = 0;
    __delay_us(5);
    SCL_DIRECTION = 0;
    return true;
}

static bool i2c_stop(void)
{
    bool clock_ok;
    SCL_DIRECTION = 0;
    SDA_DIRECTION = 0;
    __delay_us(5);
    clock_ok = i2c_clock_high();
    SDA_DIRECTION = 1;
    __delay_us(5);
    return clock_ok && SDA_INPUT;
}

/* Neu LCD giu SDA thap sau RESET PIC, phat toi da 9 xung va gui STOP. */
static void i2c_clear_bus(void)
{
    uint8_t pulses;
    SDA_DIRECTION = 1;
    if (!i2c_clock_high() || SDA_INPUT) return;
    for (pulses = 0; pulses < 9 && !SDA_INPUT; ++pulses) {
        SCL_DIRECTION = 0;
        __delay_us(5);
        if (!i2c_clock_high()) break;
    }
    (void)i2c_stop();
}

static bool i2c_put(uint8_t byte_value)
{
    uint8_t bit;
    bool acknowledged;
    for (bit = 0; bit < 8; ++bit) {
        SDA_DIRECTION = (byte_value & 0x80u) != 0;
        __delay_us(5);
        if (!i2c_clock_high()) return false;
        SCL_DIRECTION = 0;
        byte_value <<= 1;
    }
    SDA_DIRECTION = 1;
    __delay_us(5);
    acknowledged = i2c_clock_high() && !SDA_INPUT;
    SCL_DIRECTION = 0;
    return acknowledged;
}

/* count=0 chi tham do dia chi 7-bit. LCD la thiet bi I2C duy nhat tren mach. */
static bool pcf_write(const uint8_t *bytes, uint8_t count)
{
    bool ok;
    if (!i2c_start()) return false;
    ok = i2c_put((uint8_t)(lcd_address << 1));
    while (ok && count != 0) {
        ok = i2c_put(*bytes++);
        --count;
    }
    return i2c_stop() && ok;
}

static bool lcd_send(uint8_t value, uint8_t rs, bool first_nibble_only)
{
    uint8_t b[6];
    b[0] = (value & 0xF0u) | LCD_BACKLIGHT | rs;
    b[1] = b[0] | LCD_ENABLE;
    b[2] = b[0];
    b[3] = (uint8_t)(value << 4) | LCD_BACKLIGHT | rs;
    b[4] = b[3] | LCD_ENABLE;
    b[5] = b[3];
    return pcf_write(b, first_nibble_only ? 3 : 6);
}

static bool lcd_init(void)
{
    uint8_t i, idle = LCD_BACKLIGHT;
    /* Dat E/RW/RS ve 0 truoc, ke ca ngay sau khi chi reset PIC. */
    if (!pcf_write(&idle, 1)) return false;
    __delay_ms(5);
    if (!lcd_send(0x30, 0, true)) return false;
    __delay_ms(5);
    if (!lcd_send(0x30, 0, true)) return false;
    __delay_us(160);
    if (!lcd_send(0x30, 0, true) || !lcd_send(0x20, 0, true)) return false;
    if (!lcd_send(0x28, 0, false) || !lcd_send(0x08, 0, false)
        || !lcd_send(0x01, 0, false)) return false;
    __delay_ms(2);
    if (!lcd_send(0x06, 0, false) || !lcd_send(0x0C, 0, false)) return false;
    for (i = 0; i < 32; ++i) lcd_drawn[i] = ' ';
    return true;
}

static void screen_text(uint8_t pos, const char *s)
{
    while (*s) screen[pos++] = *s++;
}

/* Gia tri 0..125, tra lai vi tri ky tu sau so. */
static uint8_t screen_uint(uint8_t pos, uint8_t value)
{
    if (value >= 100) screen[pos++] = (char)('0' + value / 100u);
    if (value >= 10) screen[pos++] = (char)('0' + (value / 10u) % 10u);
    screen[pos++] = (char)('0' + value % 10u);
    return pos;
}

static void make_screen(void)
{
    uint8_t i, pos;
    uint16_t tenths;
    for (i = 0; i < 32; ++i) screen[i] = ' ';
    if (sensor_state == SENSOR_OK) {
        if (alarm_on) {
            screen_text(0, "T:");
            pos = 2;
        } else {
            screen_text(0, "Nhiet: ");
            pos = 7;
        }
        if (temperature_raw < 0) screen[pos++] = '-';
        tenths = (uint16_t)(temperature_raw < 0 ? -temperature_raw : temperature_raw);
        tenths = (tenths * 10u + 8u) / 16u;
        pos = screen_uint(pos, (uint8_t)(tenths / 10u));
        screen[pos++] = '.';
        screen[pos++] = (char)('0' + tenths % 10u);
        screen[pos++] = (char)0xDF;     /* Ky hieu do cua LCD HD44780. */
        screen[pos] = 'C';
    } else {
        screen_text(0, sensor_state == SENSOR_ERROR ? "Loi cam bien" : "Dang do...");
    }
    if (alarm_on) {
        /* T:125.0 deg C fits columns 0..8, N:100 deg C fits 9..15. */
        screen_text(9, "N:");
        pos = screen_uint(11, limit_c);
        screen[pos++] = (char)0xDF;
        screen[pos] = 'C';
        screen_text(19, "QUA NHIET!");
        return;
    }
    screen_text(16, "Nguong:");
    pos = screen_uint(23, limit_c);
    screen[pos++] = (char)0xDF;
    screen[pos] = 'C';
}

static void display_tick(void)
{
    static bool lcd_online;
    static uint8_t probe, retry, idle_ticks;
    uint8_t pos, row_end, count;
    if (!lcd_online) {
        if (retry && --retry) return;
        if (probe == 0) i2c_clear_bus();
        /* Mot dia chi moi 10 ms. Uu tien 0x27 va 0x3F pho bien. */
        if (probe < 2) lcd_address = probe == 0 ? 0x27u : 0x3Fu;
        else lcd_address = probe < 9 ? (uint8_t)(0x20u + probe - 2u)
                                     : (uint8_t)(0x38u + probe - 9u);
        if (pcf_write((const uint8_t *)0, 0) && lcd_init()) {
            lcd_online = true;
            probe = 0;
            idle_ticks = 0;
        } else if (++probe == 16) {
            probe = 0;
            retry = 100;
        }
        return;
    }
    for (pos = 0; pos < 32 && screen[pos] == lcd_drawn[pos]; ++pos) { }
    if (pos == 32) {
        if (++idle_ticks == 100) {
            idle_ticks = 0;
            lcd_online = pcf_write((const uint8_t *)0, 0);
        }
        return;
    }
    idle_ticks = 0;
    row_end = pos < 16 ? 16 : 32;
    lcd_online = lcd_send((uint8_t)((pos < 16 ? 0x80u : 0xC0u) + (pos & 15u)),
                          0, false);
    /* Moi luot chi gui toi da hai ky tu thay doi, de quet nut thuong xuyen. */
    for (count = 0; lcd_online && count < 2 && pos < row_end; ++count, ++pos) {
        if (screen[pos] == lcd_drawn[pos]) break;
        lcd_online = lcd_send((uint8_t)screen[pos], LCD_RS, false);
        if (lcd_online) lcd_drawn[pos] = screen[pos];
    }
}

void main(void)
{
    INTCON = 0;                          /* Timer2 duoc tham do, khong dung ngat. */
    ADCON1 = 0x06;
    PORTB = 0;
    TRISB = 0xFF;
    PORTC = 0;
    TRISC = (uint8_t)~(BUZZER_MASK | LED_MASK);
    SSPCON = 0;                          /* Nhuong RC3/RC4 cho I2C phan mem. */
    __delay_ms(50);                      /* Cho nguon LCD on dinh. */
    PR2 = 249;
    TMR2 = 0;
    PIR1bits.TMR2IF = 0;
    T2CON = 0x4D;                        /* 4 MHz, prescale 4, postscale 10: 10 ms. */
    for (;;) {
        if (!PIR1bits.TMR2IF) continue;
        PIR1bits.TMR2IF = 0;
        buttons_tick();
        sensor_tick();
        if (screen_dirty) {
            update_alarm();
            make_screen();
            screen_dirty = false;
        }
        display_tick();
    }
}
