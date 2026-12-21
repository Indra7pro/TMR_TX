// Old RC car with two motors on an ESP8266, driven by the TMR transmitter.
//   steering motor on GPIO 16 / 14, drive motor on GPIO 12 / 13 (two-input motor driver)
//   transmitter "Car" profile: left X = steering (CH1), right Y = drive (CH4)

#include <TMR_RX.h>

const int STEER_A = 16, STEER_B = 14;
const int DRIVE_A = 12, DRIVE_B = 13;
const int STEER_LIMIT = 700;           // PWM limit (0-1023) so the steering motor does not cook at its end stops

TMR_RX rx;

void drive(int a, int b, int16_t v, uint16_t limit) {      // v = -500..500
  uint16_t fwd, rev;
  tmr_motor_cmd(v, 500, limit, &fwd, &rev);
  analogWrite(a, fwd);
  analogWrite(b, rev);
}

void setup() {
  Serial.begin(115200);
  const int pins[4] = {STEER_A, STEER_B, DRIVE_A, DRIVE_B};
  for (int p : pins) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  analogWriteRange(1023);
  analogWriteFreq(1000);

  rx.setFailsafeAll(1500);             // everything stops when the link is lost
  Serial.println(rx.beginEspNow(1) ? "ready" : "radio init FAILED");
}

void loop() {
  rx.update();
  drive(STEER_A, STEER_B, rx.axis(TMR_CH1, 40), STEER_LIMIT);
  drive(DRIVE_A, DRIVE_B, rx.axis(TMR_CH4, 40), 1023);

  static uint32_t t = 0;
  if (millis() - t >= 500) {
    t = millis();
    Serial.printf("%s steer %d drive %d\n", rx.linkOk() ? "LINK" : "NO LINK", rx.axis(TMR_CH1, 40), rx.axis(TMR_CH4, 40));
  }
  delay(5);
}
