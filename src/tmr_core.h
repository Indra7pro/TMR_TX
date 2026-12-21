/*
 * tmr_core.h - TMR transmitter receive library, portable C core
 *
 * No hardware code in here: it only parses packets and gives you clean values, so it works on
 * ESP32, ESP8266, STM32, AVR, or a PC. Feed it the bytes your radio received (ESP-NOW or nRF24)
 * and read channels back. For ESP32/ESP8266 + RF24 the TMR_RX class (TMR_RX.h) does the radio
 * setup for you and calls this core.
 *
 * Channels are numbered 0..5 (CH1..CH6) and are in microseconds, 1000..2000, centre 1500.
 * Default transmitter profile: CH1 left X, CH2 left Y (rate throttle), CH3 right X, CH4 right Y,
 * CH5/CH6 = buttons (released 2000, pressed 1000).
 */
#ifndef TMR_CORE_H
#define TMR_CORE_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TMR_RX_CHANNELS            6
#define TMR_RX_HEADER              0xAA55u
#define TMR_RX_PACKET_SIZE         20      /* ESP-NOW and nRF24 packet: header, pad, txID, 6 x u16 */
#define TMR_RX_LEGACY_SIZE         8       /* nRF legacy packet: 6 x byte (0-180), 2 x bool */
#define TMR_RX_DEFAULT_TX_ID       12345678UL
#define TMR_RX_DEFAULT_TIMEOUT_MS  300u

#define TMR_US_MIN 1000
#define TMR_US_MID 1500
#define TMR_US_MAX 2000

typedef struct {
    uint16_t ch[TMR_RX_CHANNELS];        /* latest values from the radio */
    uint16_t failsafe[TMR_RX_CHANNELS];  /* returned instead when the link is lost */
    uint32_t tx_id;                      /* accepted transmitter id, 0 = accept any */
    uint32_t timeout_ms;                 /* link is lost after this long without a packet */
    uint32_t last_ms;                    /* time of the last good packet */
    uint32_t good;                       /* good packets received */
    uint32_t bad;                        /* rejected packets (wrong size, header or id) */
    uint32_t rate_start_ms;
    uint16_t rate_count;
    uint16_t rate_hz;
    bool     have_packet;
    bool     fresh;                      /* set on every good packet, cleared by tmr_rx_take_fresh */
} tmr_rx_t;

typedef struct { bool state; } tmr_edge_t;   /* init with {false} */

/* ---- setup ---- */
void tmr_rx_init(tmr_rx_t *rx, uint32_t tx_id, uint32_t timeout_ms);
void tmr_rx_set_failsafe(tmr_rx_t *rx, uint8_t ch, uint16_t us);
void tmr_rx_set_failsafe_all(tmr_rx_t *rx, uint16_t us);

/* ---- feed received bytes (call from your radio code), now_ms = millis() ---- */
bool tmr_rx_feed(tmr_rx_t *rx, const uint8_t *buf, uint16_t len, uint32_t now_ms);          /* 20-byte packet */
bool tmr_rx_feed_legacy(tmr_rx_t *rx, const uint8_t *buf, uint16_t len, uint32_t now_ms);   /* 8-byte packet  */

/* ---- link ---- */
bool     tmr_rx_link_ok(const tmr_rx_t *rx, uint32_t now_ms);
uint32_t tmr_rx_age_ms(const tmr_rx_t *rx, uint32_t now_ms);     /* ms since last packet, 0xFFFFFFFF if none yet */
uint16_t tmr_rx_rate_hz(const tmr_rx_t *rx, uint32_t now_ms);    /* packets per second, 0 if link lost */
bool     tmr_rx_take_fresh(tmr_rx_t *rx);                        /* true once per new packet */

/* ---- reading channels (all return failsafe values when the link is lost) ---- */
uint16_t tmr_rx_us(const tmr_rx_t *rx, uint8_t ch, uint32_t now_ms);                       /* 1000..2000 */
int16_t  tmr_rx_axis(const tmr_rx_t *rx, uint8_t ch, uint32_t now_ms, uint16_t deadband);  /* -500..500, 0 = centre */
int8_t   tmr_rx_percent(const tmr_rx_t *rx, uint8_t ch, uint32_t now_ms, uint16_t deadband); /* -100..100 */
bool     tmr_rx_high(const tmr_rx_t *rx, uint8_t ch, uint32_t now_ms);                     /* value above 1500 */
bool     tmr_rx_low(const tmr_rx_t *rx, uint8_t ch, uint32_t now_ms);                      /* value below 1500 */

/* ---- helpers ---- */
int32_t  tmr_clamp(int32_t x, int32_t lo, int32_t hi);
int32_t  tmr_map(int32_t x, int32_t in_min, int32_t in_max, int32_t out_min, int32_t out_max);
int16_t  tmr_deadband(int16_t v, uint16_t db);              /* -500..500 in; removes the dead zone and rescales to full range */
uint8_t  tmr_us_to_deg(uint16_t us);                        /* 1000..2000 -> 0..180, for servos */
uint16_t tmr_us_to_pwm(uint16_t us, uint16_t pwm_max);      /* 1000..2000 -> 0..pwm_max */
int8_t   tmr_edge_update(tmr_edge_t *e, bool level);        /* +1 rising, -1 falling, 0 no change */

/* motor with two inputs (forward pin, reverse pin): v in -v_max..v_max -> one PWM value on the right pin */
void tmr_motor_cmd(int16_t v, int16_t v_max, uint16_t pwm_max, uint16_t *pwm_fwd, uint16_t *pwm_rev);
/* two-motor mixing: throttle and steer in -range..range -> left and right in -range..range */
void tmr_mix_tank(int16_t throttle, int16_t steer, int16_t range, int16_t *left, int16_t *right);

#ifdef __cplusplus
}
#endif

#endif /* TMR_CORE_H */
