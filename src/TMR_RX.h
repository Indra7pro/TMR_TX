/*
 * TMR_RX - receiver for the TMR transmitter (ESP32 and ESP8266, Arduino)
 *
 *   TMR_RX rx;
 *   setup():  rx.beginEspNow(1);                   // or beginNrf(...) / beginNrfLegacy(...)
 *   loop():   rx.update();                         // needed for nRF24, harmless for ESP-NOW
 *             int steer = rx.axis(TMR_CH1);        // -500..500, 0 = centre
 *             if (!rx.linkOk()) { ... }
 *
 * nRF24 modes need the RF24 library: put #include <RF24.h> in your sketch (before or after this header).
 * Without it the nRF24 code is left out and only ESP-NOW is available.
 *
 * Channels are 0..5 (TMR_CH1..TMR_CH6), values 1000..2000 us, centre 1500.
 * The C functions in tmr_core.h (tmr_mix_tank, tmr_motor_cmd, tmr_us_to_deg ...) can be used directly.
 */
#ifndef TMR_RX_H
#define TMR_RX_H

#include <Arduino.h>
#include "tmr_core.h"

#if __has_include(<RF24.h>)
  #define TMR_RX_HAS_NRF 1
  #include <RF24.h>
#endif

#define TMR_CH1 0
#define TMR_CH2 1
#define TMR_CH3 2
#define TMR_CH4 3
#define TMR_CH5 4
#define TMR_CH6 5

#define TMR_NRF_1MBPS   0     /* same numbers as the transmitter menu / RF24 enum */
#define TMR_NRF_2MBPS   1
#define TMR_NRF_250KBPS 2

class TMR_RX {
public:
  TMR_RX();

  /* ---- radio setup (call one of these in setup()) ---- */
  /* ESP-NOW: wifiChannel must match the transmitter profile's WiFi channel. txId 0 = accept any. */
  bool beginEspNow(uint8_t wifiChannel = 1, uint32_t txId = TMR_RX_DEFAULT_TX_ID);

#ifdef TMR_RX_HAS_NRF
  /* nRF24 "new" mode: same channel, data rate and pipe ID as the transmitter's Radio menu */
  bool beginNrf(uint8_t cePin, uint8_t csnPin, uint8_t channel = 76, uint8_t dataRate = TMR_NRF_1MBPS,
                uint16_t pipeId = 1, uint32_t txId = TMR_RX_DEFAULT_TX_ID);
  /* nRF24 legacy mode: receives from the transmitter's "nRF legacy" mode (older projects) */
  bool beginNrfLegacy(uint8_t cePin, uint8_t csnPin, uint8_t channel = 0x2F, uint8_t dataRate = TMR_NRF_250KBPS);
  /* ESP32 only, optional: custom SPI pins. Call before beginNrf / beginNrfLegacy. */
  void setNrfSpiPins(int8_t sck, int8_t miso, int8_t mosi);
#endif

  void update();                         /* call every loop() */

  /* ---- link ---- */
  bool     linkOk();                     /* packets arriving within the timeout */
  uint32_t ageMs();                      /* ms since the last packet */
  uint16_t rateHz();                     /* packets per second */
  bool     newData();                    /* true once per new packet */
  uint32_t goodPackets();
  uint32_t badPackets();
  void     setTimeout(uint32_t ms);      /* default 300 ms */
  void     setFailsafe(uint8_t ch, uint16_t us);   /* value used for ch when the link is lost */
  void     setFailsafeAll(uint16_t us);
  bool     radioOk();                    /* nRF24 chip answers (ESP-NOW: always true) */

  /* ---- reading channels (return failsafe values when the link is lost) ---- */
  uint16_t us(uint8_t ch);               /* 1000..2000 */
  int16_t  axis(uint8_t ch, uint16_t deadband = 20);     /* -500..500 */
  int8_t   percent(uint8_t ch, uint16_t deadband = 20);  /* -100..100 */
  bool     high(uint8_t ch);             /* above 1500 */
  bool     low(uint8_t ch);              /* below 1500 */
  uint8_t  servoDeg(uint8_t ch);         /* 0..180 */
  uint16_t pwm(uint8_t ch, uint16_t pwmMax);   /* 0..pwmMax */

  tmr_rx_t &core() { return _rx; }       /* raw access */

  static TMR_RX *_self;                  /* used by the ESP-NOW callback */

private:
  tmr_rx_t _rx;
  uint8_t _mode;
  uint32_t _timeout;
#ifdef TMR_RX_HAS_NRF
  RF24 *_radio;
  int8_t _sck, _miso, _mosi;
  bool nrfInit(uint8_t ce, uint8_t csn);
#endif
};

#endif /* TMR_RX_H */
