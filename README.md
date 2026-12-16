# GAR Colossus

GAR Colossus is a four motor robot car controlled by a four button ESP8266 remote over ESP-NOW. The car uses an ESP32 and two L298N motor drivers. Both firmwares are Arduino C++ sketches built with PlatformIO.

| Device | Source | PlatformIO environment | Role |
| --- | --- | --- | --- |
| NodeMCU 1.0 (ESP-12E) | `remote_esp8266/remote_esp8266.ino` | `remote` | Read buttons, send commands, show button and radio status |
| ESP32 Dev Module | `car_esp32/car_esp32.ino` | `car` | Validate commands, drive motors, record and replay a timed route |

`src/main.cpp` selects the appropriate sketch for each PlatformIO environment. See [the wiring guide](docs/WIRING.md) for the known signal connections. The existing `docs/L293D-datasheet.png` describes a different driver; the car uses L298N modules.

## Controls

Each button connects its NodeMCU pin to GND. Inputs use internal pull ups.

| Button | Pin | Alone | With forward | With backward |
| --- | --- | --- | --- | --- |
| Forward | D6 / GPIO12 | Drive forward | — | STOP |
| Backward | D5 / GPIO14 | Drive backward | STOP | — |
| Left | D2 / GPIO4 | Pivot left | Turn left while moving forward | Turn left while reversing |
| Right | D1 / GPIO5 | Pivot right | Turn right while moving forward | Turn right while reversing |

No buttons or any other combination sends STOP. Holding all four buttons for 500 ms requests HOME. Buttons are debounced for 20 ms; the remote sends a command every 50 ms. The module LED on GPIO2 follows the physical button contacts. The board LED on GPIO16 lights when acknowledgements arrive from the car and goes out 500 ms after the last acknowledgement. Both flash twice at startup. A separate power LED, if fitted, stays on while powered. Serial logs use 115200 baud.

## Car behavior and limits

The car starts with all motor outputs off. A STOP command stops them immediately; a 350 ms gap in valid commands also stops them. Forward and backward use duty 255 on both sides, without a speed ramp or straight line trim. Combined turns reduce or stop one side; standalone left and right commands pivot in place. The right motor wiring has the opposite electrical direction, which the firmware handles. PWM is applied to the L298N input pins; the existing ENA/ENB jumpers remain in place.

**The HC-SR04 is disabled in the current firmware.** GPIO33 (TRIG) and GPIO32 (ECHO) are reserved but are not configured or read. There is currently no obstacle protection in any direction, including HOME. A 5 V HC-SR04 ECHO signal must be adapted to 3.3 V before connecting it to the ESP32.

The car accepts a 5 byte command packet only from the configured remote MAC, with the expected length, magic value and command range. Both boards use ESP-NOW on Wi-Fi channel 1, without a router. Commands are broadcast; car acknowledgements go to the configured remote MAC. The magic value checks packet format. It is not secure authentication, and the broadcast traffic is unencrypted.

## Experimental HOME

From power on, the car records applied movement commands and durations in RAM, up to 256 segments or 120 seconds of motion. Holding all four buttons for 500 ms starts a one time inverse replay. Release the buttons after it starts; after STOP has been received for 100 ms, pressing any button cancels the return. A radio timeout also stops it. A power cycle erases the route. After a cancelled return or full recording buffer, restart the car at the desired origin to make HOME available again.

HOME estimates a route from motor run times. It has no position sensing and cannot guarantee arrival at the starting point. Keep the remote powered during replay. Test with the wheels raised first, then in a clear area.

## Build and upload

From this directory, using the installed PlatformIO CLI:

```sh
pio run -e remote
pio run -e car
```

The [firmware workflow](.github/workflows/firmware.yml) runs both builds on pushes to `main`, pull requests, and manual dispatch. It compiles firmware without uploading to hardware.

Before either upload, identify the connected chip and serial port. Both boards have appeared as `/dev/cu.usbserial-0001` at different times, so the port name alone does not identify the board. Once identified, upload only the matching environment:

```sh
pio run -e remote -t upload --upload-port /dev/cu.usbserial-0001
pio run -e car -t upload --upload-port /dev/cu.usbserial-0001
```

The configured remote STA MAC is `84:F3:EB:1E:2B:D4`; the car STA MAC is `CC:DB:A7:97:9B:74`. If either board is replaced, update the peer MAC in the sketches. To test, raise the wheels, check each single button and combined turn, release for STOP, then power off the remote and confirm that the wheels stop. Test HOME with a short route before using it on the floor.
