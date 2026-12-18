// Bring-up: bare USB-CDC + PMU-free heartbeat. Same board/flags as ttwr-rev21, none of our code.
#include <Arduino.h>
void setup() { Serial.begin(115200); }
void loop() { Serial.printf("usbmin alive %lu\n", millis()); delay(500); }
