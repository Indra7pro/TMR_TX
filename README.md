# TMR_RX

Receiver library for the TMR joystick transmitter.

- `src/tmr_core.c` / `tmr_core.h` - portable C core (no hardware code): packet parsing, failsafe, scaling, motor helpers
- `src/TMR_RX.cpp` / `TMR_RX.h` - Arduino wrapper for ESP32 and ESP8266 (ESP-NOW, nRF24, nRF24 legacy)

Install: Arduino IDE -> Sketch -> Include Library -> Add .ZIP Library (or copy the folder into `Documents/Arduino/libraries/`).
Examples: File -> Examples -> TMR_RX.
nRF24 modes need the RF24 library (TMRh20) and `#include <RF24.h>` in your sketch; ESP-NOW needs nothing extra.

For any other board (STM32, AVR) copy `tmr_core.c` and `tmr_core.h` into your project and call
`tmr_rx_init`, then `tmr_rx_feed` with the bytes your radio receives.
