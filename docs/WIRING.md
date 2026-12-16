# GAR Colossus wiring

This guide records the known **signal** connections. Check power wiring and motor polarity on the physical build before applying power; those connections have not been documented here.

## ESP8266 remote

Each tactile switch connects one pin to GND when pressed. The firmware enables `INPUT_PULLUP`; no button goes to a positive supply rail and no external button resistor is needed.

```text
NodeMCU D6 / GPIO12 ──[ FORWARD button ]── GND
NodeMCU D5 / GPIO14 ──[ BACKWARD button ]─ GND
NodeMCU D2 / GPIO4  ──[ LEFT button ]───── GND
NodeMCU D1 / GPIO5  ──[ RIGHT button ]──── GND
```

The module LED on GPIO2 indicates a physical button press. The board LED on GPIO16 indicates recent radio acknowledgements from the car. Both LEDs are already on the NodeMCU board; no external LED is required. Some boards also have a power LED.

## ESP32 car motor signals

The `T` driver controls the left, driver side motors. The `R` driver controls the right, passenger side motors. Each L298N has two channels, one per motor on that side. The exact front and rear motor assignment should be checked on the physical build.

| ESP32 GPIO | L298N module | Input | Side |
| --- | --- | --- | --- |
| 16 | T | IN1 | Left |
| 17 | T | IN2 | Left |
| 18 | T | IN3 | Left |
| 19 | T | IN4 | Left |
| 25 | R | IN1 | Right |
| 26 | R | IN2 | Right |
| 27 | R | IN3 | Right |
| 14 | R | IN4 | Right |

```text
ESP32 GPIO16,17,18,19 ──> L298N T inputs ──> left side motors
ESP32 GPIO25,26,27,14 ──> L298N R inputs ──> right side motors
```

The right side has reversed electrical direction relative to the left; the firmware accounts for it. Keep the existing ENA/ENB jumpers. The ESP32 and motor drivers need a common GND for the input signals to work; verify this on the build. The ESP8266 remote has no signal cable to the car: commands travel over ESP-NOW on Wi-Fi channel 1.

## HC-SR04 reservation

| Sensor signal | ESP32 GPIO | Current firmware |
| --- | --- | --- |
| TRIG | 33 | Disabled |
| ECHO | 32 | Disabled |

The sensor is currently excluded from motor control. If a 5 V HC-SR04 is reconnected, reduce its ECHO signal to 3.3 V before GPIO32. Verify its supply and GND on the physical build before restoring the sensor code. Until then, the car has no obstacle cutoff.
