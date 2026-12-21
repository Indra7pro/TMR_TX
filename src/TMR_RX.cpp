#include "TMR_RX.h"

#if defined(ESP32)
  #include <WiFi.h>
  #include <esp_now.h>
  #include <esp_wifi.h>
#elif defined(ESP8266)
  #include <ESP8266WiFi.h>
  #include <espnow.h>
  extern "C" {
    #include <user_interface.h>
  }
#else
  #error "TMR_RX supports ESP32 and ESP8266. For other boards use tmr_core.c / tmr_core.h directly."
#endif

#ifdef TMR_RX_HAS_NRF
  #include <SPI.h>
#endif

enum { MODE_NONE = 0, MODE_ESPNOW, MODE_NRF, MODE_LEGACY };

TMR_RX *TMR_RX::_self = nullptr;

/* ---------- ESP-NOW receive callback ---------- */
#if defined(ESP32)
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    static void onEspNowRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
      (void)info;
  #else
    static void onEspNowRecv(const uint8_t *mac, const uint8_t *data, int len) {
      (void)mac;
  #endif
#else
    static void onEspNowRecv(uint8_t *mac, uint8_t *data, uint8_t len) {
      (void)mac;
#endif
  if (TMR_RX::_self) tmr_rx_feed(&TMR_RX::_self->core(), data, (uint16_t)len, millis());
}

/* ---------- class ---------- */
TMR_RX::TMR_RX() : _mode(MODE_NONE), _timeout(TMR_RX_DEFAULT_TIMEOUT_MS) {
  tmr_rx_init(&_rx, TMR_RX_DEFAULT_TX_ID, _timeout);
#ifdef TMR_RX_HAS_NRF
  _radio = nullptr;
  _sck = _miso = _mosi = -1;
#endif
}

bool TMR_RX::beginEspNow(uint8_t wifiChannel, uint32_t txId) {
  _rx.tx_id = txId;
  _mode = MODE_ESPNOW;
  _self = this;
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
#if defined(ESP32)
  esp_wifi_set_channel(wifiChannel, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) return false;
#else
  wifi_set_channel(wifiChannel);
  if (esp_now_init() != 0) return false;
  esp_now_set_self_role(ESP_NOW_ROLE_SLAVE);
#endif
  esp_now_register_recv_cb(onEspNowRecv);
  return true;
}

#ifdef TMR_RX_HAS_NRF
void TMR_RX::setNrfSpiPins(int8_t sck, int8_t miso, int8_t mosi) {
  _sck = sck; _miso = miso; _mosi = mosi;
}

bool TMR_RX::nrfInit(uint8_t ce, uint8_t csn) {
  if (_radio) { delete _radio; _radio = nullptr; }
  _radio = new RF24(ce, csn);
  bool ok;
#if defined(ESP32)
  if (_sck >= 0) {
    SPI.begin(_sck, _miso, _mosi, -1);
    ok = _radio->begin(&SPI);
  } else {
    ok = _radio->begin();
  }
#else
  ok = _radio->begin();
#endif
  return ok && _radio->isChipConnected();
}

bool TMR_RX::beginNrf(uint8_t cePin, uint8_t csnPin, uint8_t channel, uint8_t dataRate,
                      uint16_t pipeId, uint32_t txId) {
  _rx.tx_id = txId;
  _mode = MODE_NRF;
  if (!nrfInit(cePin, csnPin)) return false;
  _radio->setChannel(channel > 125 ? 125 : channel);
  _radio->setDataRate((rf24_datarate_e)(dataRate > 2 ? 0 : dataRate));
  _radio->setPALevel(RF24_PA_MAX);
  _radio->setAutoAck(true);
  _radio->setCRCLength(RF24_CRC_16);
  _radio->setPayloadSize(TMR_RX_PACKET_SIZE);
  uint8_t addr[5] = {'T', 'M', 'R', (uint8_t)(pipeId >> 8), (uint8_t)(pipeId & 255)};
  _radio->openReadingPipe(1, addr);
  _radio->startListening();
  return true;
}

bool TMR_RX::beginNrfLegacy(uint8_t cePin, uint8_t csnPin, uint8_t channel, uint8_t dataRate) {
  _rx.tx_id = 0;
  _mode = MODE_LEGACY;
  if (!nrfInit(cePin, csnPin)) return false;
  _radio->setChannel(channel > 125 ? 125 : channel);
  _radio->setDataRate((rf24_datarate_e)(dataRate > 2 ? 2 : dataRate));
  _radio->setAutoAck(false);
  /* payload size stays at the library default (32), like the old projects */
  _radio->openReadingPipe(1, (uint64_t)0xE8E8F0F0E1ULL);
  _radio->startListening();
  return true;
}
#endif

void TMR_RX::update() {
#ifdef TMR_RX_HAS_NRF
  if ((_mode == MODE_NRF || _mode == MODE_LEGACY) && _radio) {
    uint8_t buf[32];
    while (_radio->available()) {
      _radio->read(buf, sizeof(buf));
      if (_mode == MODE_NRF) tmr_rx_feed(&_rx, buf, TMR_RX_PACKET_SIZE, millis());
      else                   tmr_rx_feed_legacy(&_rx, buf, TMR_RX_LEGACY_SIZE, millis());
    }
  }
#endif
}

bool TMR_RX::radioOk() {
#ifdef TMR_RX_HAS_NRF
  if (_mode == MODE_NRF || _mode == MODE_LEGACY) return _radio && _radio->isChipConnected();
#endif
  return _mode != MODE_NONE;
}

bool     TMR_RX::linkOk()       { return tmr_rx_link_ok(&_rx, millis()); }
uint32_t TMR_RX::ageMs()        { return tmr_rx_age_ms(&_rx, millis()); }
uint16_t TMR_RX::rateHz()       { return tmr_rx_rate_hz(&_rx, millis()); }
bool     TMR_RX::newData()      { return tmr_rx_take_fresh(&_rx); }
uint32_t TMR_RX::goodPackets()  { return _rx.good; }
uint32_t TMR_RX::badPackets()   { return _rx.bad; }
void     TMR_RX::setTimeout(uint32_t ms) { _timeout = ms; _rx.timeout_ms = ms ? ms : TMR_RX_DEFAULT_TIMEOUT_MS; }
void     TMR_RX::setFailsafe(uint8_t ch, uint16_t v) { tmr_rx_set_failsafe(&_rx, ch, v); }
void     TMR_RX::setFailsafeAll(uint16_t v)          { tmr_rx_set_failsafe_all(&_rx, v); }

uint16_t TMR_RX::us(uint8_t ch)                          { return tmr_rx_us(&_rx, ch, millis()); }
int16_t  TMR_RX::axis(uint8_t ch, uint16_t deadband)     { return tmr_rx_axis(&_rx, ch, millis(), deadband); }
int8_t   TMR_RX::percent(uint8_t ch, uint16_t deadband)  { return tmr_rx_percent(&_rx, ch, millis(), deadband); }
bool     TMR_RX::high(uint8_t ch)                        { return tmr_rx_high(&_rx, ch, millis()); }
bool     TMR_RX::low(uint8_t ch)                         { return tmr_rx_low(&_rx, ch, millis()); }
uint8_t  TMR_RX::servoDeg(uint8_t ch)                    { return tmr_us_to_deg(us(ch)); }
uint16_t TMR_RX::pwm(uint8_t ch, uint16_t pwmMax)        { return tmr_us_to_pwm(us(ch), pwmMax); }
