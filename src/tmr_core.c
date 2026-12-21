/* tmr_core.c - see tmr_core.h */
#include "tmr_core.h"

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static int32_t abs32(int32_t v) { return v < 0 ? -v : v; }

void tmr_rx_init(tmr_rx_t *rx, uint32_t tx_id, uint32_t timeout_ms) {
    uint8_t i;
    rx->tx_id = tx_id;
    rx->timeout_ms = timeout_ms ? timeout_ms : TMR_RX_DEFAULT_TIMEOUT_MS;
    rx->last_ms = 0;
    rx->good = 0;
    rx->bad = 0;
    rx->rate_start_ms = 0;
    rx->rate_count = 0;
    rx->rate_hz = 0;
    rx->have_packet = false;
    rx->fresh = false;
    for (i = 0; i < TMR_RX_CHANNELS; i++) {
        rx->ch[i] = TMR_US_MID;
        rx->failsafe[i] = TMR_US_MID;
    }
}

void tmr_rx_set_failsafe(tmr_rx_t *rx, uint8_t ch, uint16_t us) {
    if (ch < TMR_RX_CHANNELS) rx->failsafe[ch] = (uint16_t)tmr_clamp(us, TMR_US_MIN, TMR_US_MAX);
}

void tmr_rx_set_failsafe_all(tmr_rx_t *rx, uint16_t us) {
    uint8_t i;
    for (i = 0; i < TMR_RX_CHANNELS; i++) tmr_rx_set_failsafe(rx, i, us);
}

static void accept(tmr_rx_t *rx, uint32_t now_ms) {
    uint32_t el;
    rx->last_ms = now_ms;
    rx->good++;
    rx->fresh = true;
    if (!rx->have_packet) {
        rx->have_packet = true;
        rx->rate_start_ms = now_ms;
        rx->rate_count = 0;
    }
    rx->rate_count++;
    el = now_ms - rx->rate_start_ms;
    if (el >= 1000) {
        rx->rate_hz = (uint16_t)((rx->rate_count * 1000UL + el / 2) / el);
        rx->rate_count = 0;
        rx->rate_start_ms = now_ms;
    }
}

bool tmr_rx_feed(tmr_rx_t *rx, const uint8_t *buf, uint16_t len, uint32_t now_ms) {
    uint8_t i;
    if (len < TMR_RX_PACKET_SIZE) { rx->bad++; return false; }
    if (rd16(buf) != TMR_RX_HEADER) { rx->bad++; return false; }
    if (rx->tx_id != 0 && rd32(buf + 4) != rx->tx_id) { rx->bad++; return false; }
    for (i = 0; i < TMR_RX_CHANNELS; i++)
        rx->ch[i] = (uint16_t)tmr_clamp(rd16(buf + 8 + 2 * i), TMR_US_MIN, TMR_US_MAX);
    accept(rx, now_ms);
    return true;
}

bool tmr_rx_feed_legacy(tmr_rx_t *rx, const uint8_t *buf, uint16_t len, uint32_t now_ms) {
    uint8_t i;
    if (len < TMR_RX_LEGACY_SIZE) { rx->bad++; return false; }
    for (i = 0; i < TMR_RX_CHANNELS; i++)
        if (buf[i] > 180) { rx->bad++; return false; }
    for (i = 0; i < TMR_RX_CHANNELS; i++)
        rx->ch[i] = (uint16_t)(TMR_US_MIN + ((uint32_t)buf[i] * 1000UL + 90) / 180);
    accept(rx, now_ms);
    return true;
}

bool tmr_rx_link_ok(const tmr_rx_t *rx, uint32_t now_ms) {
    return rx->have_packet && (uint32_t)(now_ms - rx->last_ms) <= rx->timeout_ms;
}

uint32_t tmr_rx_age_ms(const tmr_rx_t *rx, uint32_t now_ms) {
    return rx->have_packet ? (uint32_t)(now_ms - rx->last_ms) : 0xFFFFFFFFUL;
}

uint16_t tmr_rx_rate_hz(const tmr_rx_t *rx, uint32_t now_ms) {
    return tmr_rx_link_ok(rx, now_ms) ? rx->rate_hz : 0;
}

bool tmr_rx_take_fresh(tmr_rx_t *rx) {
    bool f = rx->fresh;
    rx->fresh = false;
    return f;
}

uint16_t tmr_rx_us(const tmr_rx_t *rx, uint8_t ch, uint32_t now_ms) {
    if (ch >= TMR_RX_CHANNELS) return TMR_US_MID;
    return tmr_rx_link_ok(rx, now_ms) ? rx->ch[ch] : rx->failsafe[ch];
}

int16_t tmr_rx_axis(const tmr_rx_t *rx, uint8_t ch, uint32_t now_ms, uint16_t deadband) {
    int32_t v = (int32_t)tmr_rx_us(rx, ch, now_ms) - TMR_US_MID;
    return tmr_deadband((int16_t)tmr_clamp(v, -500, 500), deadband);
}

int8_t tmr_rx_percent(const tmr_rx_t *rx, uint8_t ch, uint32_t now_ms, uint16_t deadband) {
    return (int8_t)(tmr_rx_axis(rx, ch, now_ms, deadband) / 5);
}

bool tmr_rx_high(const tmr_rx_t *rx, uint8_t ch, uint32_t now_ms) { return tmr_rx_us(rx, ch, now_ms) > TMR_US_MID; }
bool tmr_rx_low(const tmr_rx_t *rx, uint8_t ch, uint32_t now_ms)  { return tmr_rx_us(rx, ch, now_ms) < TMR_US_MID; }

int32_t tmr_clamp(int32_t x, int32_t lo, int32_t hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

int32_t tmr_map(int32_t x, int32_t in_min, int32_t in_max, int32_t out_min, int32_t out_max) {
    if (in_max == in_min) return out_min;
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

int16_t tmr_deadband(int16_t v, uint16_t db) {
    int32_t a = abs32(v), out;
    if (db >= 500 || a <= db) return 0;
    out = (a - db) * 500 / (500 - db);
    if (out > 500) out = 500;
    return (int16_t)(v < 0 ? -out : out);
}

uint8_t tmr_us_to_deg(uint16_t us) {
    return (uint8_t)tmr_map(tmr_clamp(us, TMR_US_MIN, TMR_US_MAX), TMR_US_MIN, TMR_US_MAX, 0, 180);
}

uint16_t tmr_us_to_pwm(uint16_t us, uint16_t pwm_max) {
    return (uint16_t)tmr_map(tmr_clamp(us, TMR_US_MIN, TMR_US_MAX), TMR_US_MIN, TMR_US_MAX, 0, pwm_max);
}

int8_t tmr_edge_update(tmr_edge_t *e, bool level) {
    int8_t r = 0;
    if (level && !e->state) r = 1;
    else if (!level && e->state) r = -1;
    e->state = level;
    return r;
}

void tmr_motor_cmd(int16_t v, int16_t v_max, uint16_t pwm_max, uint16_t *pwm_fwd, uint16_t *pwm_rev) {
    int32_t a;
    uint16_t p;
    if (v_max <= 0) { *pwm_fwd = 0; *pwm_rev = 0; return; }
    a = abs32(v);
    if (a > v_max) a = v_max;
    p = (uint16_t)((a * pwm_max) / v_max);
    *pwm_fwd = v > 0 ? p : 0;
    *pwm_rev = v < 0 ? p : 0;
}

void tmr_mix_tank(int16_t throttle, int16_t steer, int16_t range, int16_t *left, int16_t *right) {
    int32_t l = (int32_t)throttle + steer;
    int32_t r = (int32_t)throttle - steer;
    int32_t m = abs32(l) > abs32(r) ? abs32(l) : abs32(r);
    if (m > range && m > 0) {
        l = l * range / m;
        r = r * range / m;
    }
    *left = (int16_t)l;
    *right = (int16_t)r;
}
