#define F_CPU 16000000UL
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay_basic.h>
#include <stdint.h>

// SWIRE pin: PD2 (Arduino Nano D2) - RUNNING AT 3.3V VCC!
#define SWS_BIT  PD2
#define SWS_OUT_LOW()   do { PORTD &= ~(1 << SWS_BIT); DDRD |=  (1 << SWS_BIT); } while (0)
#define SWS_OUT_HIGH()  do { PORTD |=  (1 << SWS_BIT); DDRD |=  (1 << SWS_BIT); } while (0)
#define SWS_IN_PULLUP() do { DDRD  &= ~(1 << SWS_BIT); PORTD |= (1 << SWS_BIT); } while (0)
#define SWS_IN_HIZ()    do { DDRD  &= ~(1 << SWS_BIT); PORTD &= ~(1 << SWS_BIT); } while (0)
#define SWS_READ()      (PIND & (1 << SWS_BIT))

#define LED_ON()    (PORTB |=  (1 << PB5))
#define LED_OFF()   (PORTB &= ~(1 << PB5))
#define LED_TOG()   (PINB  =   (1 << PB5))

// 160-sample 5.33 MHz logic analyzer buffer (3 cycles = 187.5 ns per sample -> 30 us window!)
static uint8_t la_buf[160];

static void uart_init(void) {
    UCSR0A = (1 << U2X0);
    UBRR0H = 0;
    UBRR0L = 34; // 57600 @ 16MHz
    UCSR0B = (1 << RXEN0) | (1 << TXEN0);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

static void uart_tx(uint8_t b) {
    while (!(UCSR0A & (1 << UDRE0)));
    UDR0 = b;
}

static uint8_t uart_rx(void) {
    while (!(UCSR0A & (1 << RXC0)));
    return UDR0;
}

static void delay_ms_exact(uint8_t ms) {
    while (ms--) _delay_loop_2(4000);
}

// Cycle-exact pure-ASM helper: send 10 SWIRE bits at ~1.45 Mbps (spd=0) or ~941 kbps (spd=1)
static void sws_tx_byte_asm(uint8_t spd, uint8_t is_cmd, uint8_t val) {
    if (spd == 0) {
        // ~1.33-1.60 Mbps (48MHz HCLK B91): 0 = 2cyc L / 8cyc H, 1 = 8cyc L / 4cyc H
        uint8_t cnt = 8;
        if (is_cmd) {
            __asm__ __volatile__("cbi %0,2\nnop\nnop\nnop\nnop\nnop\nnop\nsbi %0,2\n" :: "I"(_SFR_IO_ADDR(PORTD)));
        } else {
            __asm__ __volatile__("cbi %0,2\nsbi %0,2\nnop\nnop\nnop\nnop\n" :: "I"(_SFR_IO_ADDR(PORTD)));
        }
        __asm__ __volatile__(
            "1:\n\t"
            "lsl %[v]\n\t"          // 1 cyc
            "brcs 2f\n\t"           // 1 cyc (0) / 2 cyc (1)
            "cbi %[p], 2\n\t"       // 2 cyc LOW (0.125 us)
            "sbi %[p], 2\n\t"       // 2 cyc
            "nop\nnop\nnop\n\t"     // 3 cyc
            "rjmp 3f\n\t"           // 2 cyc -> total HIGH = 2+3+2+3 = 10 cyc? Make 2 nops: HIGH = 8 cyc
            "2:\n\t"
            "cbi %[p], 2\n\t"       // 2 cyc
            "nop\nnop\nnop\nnop\nnop\nnop\n\t" // 6 cyc -> LOW = 8 cyc (0.50 us)
            "sbi %[p], 2\n\t"       // 2 cyc -> HIGH = 2+3 = 5 cyc
            "3:\n\t"
            "dec %[c]\n\t"          // 1 cyc
            "brne 1b\n\t"           // 2 cyc
            : [v] "+r"(val), [c] "+r"(cnt)
            : [p] "I"(_SFR_IO_ADDR(PORTD))
        );
        // Stop bit = 0
        __asm__ __volatile__("cbi %0,2\nsbi %0,2\nnop\nnop\nnop\nnop\n" :: "I"(_SFR_IO_ADDR(PORTD)));
    } else if (spd == 1) {
        // ~941 kbps (24MHz HCLK B91): 0 = 3cyc L / 14cyc H, 1 = 13cyc L / 4cyc H -> EXACT 17 cyc = 1.06us!
        uint8_t cnt = 8;
        if (is_cmd) {
            __asm__ __volatile__("cbi %0,2\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nsbi %0,2\n" :: "I"(_SFR_IO_ADDR(PORTD)));
        } else {
            __asm__ __volatile__("cbi %0,2\nnop\nsbi %0,2\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\n" :: "I"(_SFR_IO_ADDR(PORTD)));
        }
        __asm__ __volatile__(
            "1:\n\t"
            "lsl %[v]\n\t"          // 1 cyc
            "brcs 2f\n\t"           // 1 cyc (0) / 2 cyc (1)
            "cbi %[p], 2\n\t"       // 2 cyc
            "nop\n\t"               // 1 cyc -> LOW = 3 cyc (0.19 us)
            "sbi %[p], 2\n\t"       // 2 cyc
            "nop\nnop\nnop\nnop\nnop\nnop\nnop\n\t" // 7 cyc
            "rjmp 3f\n\t"           // 2 cyc -> HIGH = 2+7+2+3+2 = 16 cyc (~0.87us)
            "2:\n\t"
            "cbi %[p], 2\n\t"       // 2 cyc
            "nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\n\t" // 11 cyc -> LOW = 13 cyc (0.81 us)
            "sbi %[p], 2\n\t"       // 2 cyc -> HIGH = 2+3+3 = 6 cyc? Wait: dec(1)+brne(2)+lsl(1)+brcs(2) = 6 -> HIGH = 6-2 = 4..6 cyc
            "3:\n\t"
            "dec %[c]\n\t"          // 1 cyc
            "brne 1b\n\t"           // 2 cyc
            : [v] "+r"(val), [c] "+r"(cnt)
            : [p] "I"(_SFR_IO_ADDR(PORTD))
        );
        // Stop bit = 0
        __asm__ __volatile__("cbi %0,2\nnop\nsbi %0,2\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\n" :: "I"(_SFR_IO_ADDR(PORTD)));
    } else {
        // Slower speeds: spd=2 (~500k), spd=3 (~200k), spd=4 (~100k), spd=5 (~50k)
        uint8_t n = (spd == 2) ? 2 : (spd == 3 ? 5 : (spd == 4 ? 10 : 18));
        uint16_t word = ((uint16_t)(is_cmd ? 1 : 0) << 9) | ((uint16_t)val << 1);
        for (int8_t i = 9; i >= 0; i--) {
            if ((word >> i) & 1) {
                PORTD &= ~(1 << SWS_BIT);
                _delay_loop_1(n * 4);
                PORTD |=  (1 << SWS_BIT);
                _delay_loop_1(n);
            } else {
                PORTD &= ~(1 << SWS_BIT);
                _delay_loop_1(n);
                PORTD |=  (1 << SWS_BIT);
                _delay_loop_1(n * 4);
            }
        }
    }
}

// 5.33 MHz Logic Analyzer capture: 160 samples @ EXACTLY 3 cycles (187.5 ns) each = 30.0 us!
#define CAP1  "in r16, %[pind]\n\tst X+, r16\n\t"
#define CAP4  CAP1 CAP1 CAP1 CAP1
#define CAP16 CAP4 CAP4 CAP4 CAP4

static void la_capture_160(void) {
    uint8_t *p = la_buf;
    __asm__ __volatile__(
        CAP16 CAP16 CAP16 CAP16 CAP16
        CAP16 CAP16 CAP16 CAP16 CAP16
        : "+x" (p)
        : [pind] "I" (_SFR_IO_ADDR(PIND))
        : "r16", "memory"
    );
}

// EXACT 1-to-1 copy of Telink EVK Firmware_v4.6.bin @ 0x04b0c (swire_sync)!
static void b91_evk_sync(void) {
    cli();
    SWS_OUT_LOW();
    delay_ms_exact(10);
    for (uint8_t i = 0; i < 10; i++) {
        SWS_OUT_HIGH();
        delay_ms_exact(8);
        SWS_OUT_LOW();
        delay_ms_exact(2);
    }
    SWS_OUT_HIGH();
    delay_ms_exact(1);
    SWS_IN_HIZ();
    sei();
}

// Send B91 header (with leading 0xFF CMD) + 1-tick read start pulse + 5.33 MHz LA capture!
static void sws_la_probe(uint8_t spd, const uint8_t *hdr, uint8_t hlen) {
    cli();
    SWS_OUT_HIGH();
    sws_tx_byte_asm(spd, 1, 0xff);
    for (uint8_t i = 0; i < hlen; i++) {
        sws_tx_byte_asm(spd, i == 0 ? 1 : 0, hdr[i]);
    }
    // Start read pulse (short LOW, snap HIGH, release to input+3.3V pullup)
    PORTD &= ~(1 << SWS_BIT);
    if (spd >= 2) _delay_loop_1(spd == 2 ? 2 : 5);
    else __asm__ __volatile__("nop\nnop\n");
    PORTD |=  (1 << SWS_BIT);
    __asm__ __volatile__("nop\n");
    DDRD  &= ~(1 << SWS_BIT); // input + internal 3.3V pull-up!

    // IMMEDIATELY capture 160 samples @ 5.33 MHz (30 us)!
    la_capture_160();

    // End frame cleanly
    DDRD |= (1 << SWS_BIT);
    sws_tx_byte_asm(spd, 1, 0xff);
    SWS_IN_HIZ();
    sei();
}

static void sws_write_frame(uint8_t spd, const uint8_t *hdr, uint8_t hlen) {
    cli();
    SWS_OUT_HIGH();
    sws_tx_byte_asm(spd, 1, 0xff);
    for (uint8_t i = 0; i < hlen; i++) {
        sws_tx_byte_asm(spd, i == 0 ? 1 : 0, hdr[i]);
    }
    sws_tx_byte_asm(spd, 1, 0xff);
    SWS_IN_HIZ();
    sei();
}

int main(void) {
    SWS_IN_HIZ();
    DDRB |= (1 << PB5);
    LED_OFF();
    uart_init();

    for (uint8_t i = 0; i < 6; i++) {
        LED_TOG();
        delay_ms_exact(60);
    }
    LED_OFF();

    uint8_t buf[64];

    for (;;) {
        uint8_t cmd = uart_rx();
        if (cmd == 'P') {
            uart_tx('O'); uart_tx('K'); uart_tx('\n');
        } else if (cmd == 'L') {
            uint8_t hi = SWS_READ() ? 1 : 0;
            if (hi) LED_ON(); else LED_OFF();
            uart_tx(hi ? '1' : '0');
        } else if (cmd == 'S') {
            b91_evk_sync();
            uart_tx('K');
        } else if (cmd == 'W') {
            // Raw frame write: 'W', spd(0..5), hlen(1..64), bytes[hlen]
            uint8_t spd = uart_rx();
            uint8_t hlen = uart_rx();
            if (hlen > 64) hlen = 64;
            for (uint8_t i = 0; i < hlen; i++) buf[i] = uart_rx();
            sws_write_frame(spd, buf, hlen);
            uart_tx('K');
        } else if (cmd == 'Q') {
            // Logic Analyzer probe: 'Q', spd(0..5), hlen(1..16), hdr[hlen] -> returns 20 packed bytes (160 samples @ 5.33 MHz!)
            uint8_t spd = uart_rx();
            uint8_t hlen = uart_rx();
            if (hlen > 16) hlen = 16;
            for (uint8_t i = 0; i < hlen; i++) buf[i] = uart_rx();
            sws_la_probe(spd, buf, hlen);
            // Pack 160 samples (bit PD2) into 20 bytes MSB-first
            for (uint8_t b = 0; b < 20; b++) {
                uint8_t v = 0;
                for (uint8_t k = 0; k < 8; k++) {
                    v <<= 1;
                    if (la_buf[b * 8 + k] & (1 << SWS_BIT)) v |= 1;
                }
                uart_tx(v);
            }
        }
    }
}
