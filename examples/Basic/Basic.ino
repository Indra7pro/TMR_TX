// TMR_RX basic example: prints every channel and the link status.
// Works on ESP32 and ESP8266. Pick the radio with USE_RADIO.

#define USE_RADIO 0        // 0 = ESP-NOW, 1 = nRF24, 2 = nRF24 legacy (older projects)

#if USE_RADIO != 0
  #include <RF24.h>        // nRF24 modes: include RF24 in your sketch so the IDE adds that library
#endif
#include <TMR_RX.h>

#define NRF_CE  14         // ESP32 default SPI: SCK 18, MISO 19, MOSI 23
#define NRF_CSN 5          // ESP8266 default SPI: SCK 14, MISO 12, MOSI 13

TMR_RX rx;

void setup() {
  Serial.begin(115200);
  rx.setTimeout(300);                 // link lost after 300 ms of silence
  rx.setFailsafeAll(1500);            // centre everything when the link is lost...
  rx.setFailsafe(TMR_CH2, 1000);      // ...but drop CH2 (throttle in the drone profile) to minimum

#if USE_RADIO == 0
  bool ok = rx.beginEspNow(1);                                  // WiFi channel 1, as in the transmitter profile
#elif USE_RADIO == 1
  bool ok = rx.beginNrf(NRF_CE, NRF_CSN, 76, TMR_NRF_1MBPS, 1); // channel, data rate, pipe ID from the Radio menu
#else
  bool ok = rx.beginNrfLegacy(NRF_CE, NRF_CSN);                 // 0x2F, 250 kbps
#endif
  Serial.println(ok ? "receiver ready" : "radio init FAILED");
}

void loop() {
  rx.update();                        // required for nRF24, harmless for ESP-NOW

  static uint32_t t = 0;
  if (millis() - t >= 200) {
    t = millis();
    Serial.printf("%s %3u Hz | CH1:%4u CH2:%4u CH3:%4u CH4:%4u CH5:%4u CH6:%4u | axis LX:%4d RY:%4d | btn5 %s\n",
                  rx.linkOk() ? "LINK OK  " : "NO LINK  ", rx.rateHz(),
                  rx.us(TMR_CH1), rx.us(TMR_CH2), rx.us(TMR_CH3),
                  rx.us(TMR_CH4), rx.us(TMR_CH5), rx.us(TMR_CH6),
                  rx.axis(TMR_CH1), rx.axis(TMR_CH4),
                  rx.low(TMR_CH5) ? "PRESSED" : "released");
  }
}
