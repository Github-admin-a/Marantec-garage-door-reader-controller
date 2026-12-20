# marantec-msbus-esp32

ESP32 firmware that connects to the **MS-bus** of a Marantec garage door opener and stands in for the **maveo connect stick**. It reads the door state and position and opens, closes and stops the door. It has its own web page and appears in **Home Assistant** as a garage-door cover via MQTT discovery.

Tested on a **Marantec Comfort 270**. Other Marantec openers with the same "MS bus expansion module" socket will probably work but haven't been tested.

> **Not affiliated with Marantec or maveo.** This is an independent project. Use it at your own risk: it moves a heavy door. Keep the doorway clear while testing, and keep a remote handy.

## Features

- **Door page**: live state, a smoothly animated position, and Open / Stop / Close buttons
- **Home Assistant** (MQTT auto-discovery):
  - `cover` with Open / Stop / Close and a **position slider**
  - Go-to-position with **automatically learned stop leads**, separate for up and down, because the door coasts differently each way
  - Sensors: door state, position, open/closed, moving, full open time, full close time, bus status, WiFi signal, IP address, last event
- **Details**: bus statistics, position calibration (learned automatically at the end stops), and travel timers (last, average, fastest and slowest full open and close)
- **Diagnostics**: capture log with notes and CSV download, live register table, event log, raw test-frame sender
- **Setup**: WiFi and MQTT settings in the browser, so there are no credentials in the code. On first boot, or if WiFi fails, it starts its own `MSBus-Setup` access point
- Updates over WiFi with ArduinoOTA from the Arduino IDE

## Hardware

| Part | Notes |
|---|---|
| ESP32 dev board | DevKitC-style (dual-core ESP32) |
| MAX3485 | 3.3 V RS-485 transceiver (8-pin DIP or module) |
| Buck converter | about 24 V in, 5 V out; powers the ESP32 from the bus |
| 10 kΩ resistor | pull-down on the DE / RE line |
| 100 nF capacitor | MAX3485 decoupling |
| 6P6C (RJ12) plug | the socket's latch is offset, so a standard plug may need filing |

### Opener socket (RJ12 / 6P6C, "Connection for MS bus expansion module")

| Pin | Colour | Idle reading | Use |
|---|---|---|---|
| 1 | brown-white | ~0 V | not used |
| 2 | brown | ~1.8 V | RS-485 **A** |
| 3 | green-white | ~1.5 V | RS-485 **B** |
| 4 | green | 0 V | **ground** |
| 5 | orange-white | up to ~24 V | **power** for the module |
| 6 | orange | ~0 V | not used |

### Wiring

```
Bus pin 5 (power) ──► buck IN+        buck OUT+ (5 V) ──► ESP32 5V
Bus pin 4 (GND)   ──► buck IN-        buck OUT-       ──► ESP32 GND

MAX3485   pin 1 RO  ──► ESP32 GPIO16 (RX)
          pin 2 /RE ─┬─► ESP32 GPIO4  (direction: HIGH = transmit)
          pin 3 DE  ─┘   + 10 kΩ from GPIO4 to GND
          pin 4 DI  ◄── ESP32 GPIO17 (TX)
          pin 5 GND ──► ESP32 GND + bus pin 4
          pin 6 A   ──► bus pin 2
          pin 7 B   ──► bus pin 3
          pin 8 VCC ◄── ESP32 3V3 (100 nF from pin 8 to pin 5)
```

- **Set the buck converter to 5 V before connecting the ESP32.** Bus pin 5 must only go to the buck converter, never to the MAX3485 or an ESP32 pin.
- Don't fit a termination resistor across A/B. If your MAX3485 module has one, remove it.
- **Unplug the maveo stick** while this is connected. Two modules answering the same poll will collide.
- Quick multimeter check, with the ESP32 running and idle: MAX3485 pin 4 (DI) should read about 3.3 V. If it reads 0 V, the TX wire is on the wrong pin and the opener will ignore every command.

## Building

1. Use the Arduino IDE with the **ESP32 Arduino core 2.0.5 or newer**.
2. Install **PubSubClient** by Nick O'Leary from the Library Manager.
3. Open `MSBus_Reader_v1_20/MSBus_Reader_v1_20.ino`. The folder name must match the sketch name.
4. Select your ESP32 board and upload.

## First-time setup

1. On first boot the ESP32 starts an open WiFi access point called **`MSBus-Setup`**. Join it and open `http://192.168.4.1`.
2. Enter your WiFi name and password, a hostname (default `msbus`), and your MQTT broker details. Leave the MQTT fields blank if you don't use MQTT.
3. It restarts and joins your network. Open `http://<hostname>.local`.
4. Unplug the maveo stick, then go to **Diagnostics → Test codes** and turn on **module emulation**. The Open / Stop / Close buttons and the Home Assistant cover only work with emulation on.
5. Do one full open and one full close so the position calibration and travel timers are learned.

## Home Assistant

The device appears automatically under **Settings → Devices & services → MQTT** as "Garage door (MS-bus)".

MQTT topics (`<base>` = `msbus/<hostname>`):

| Topic | Direction | Payload |
|---|---|---|
| `<base>/door/set` | command | `OPEN`, `CLOSE`, `STOP` |
| `<base>/door/setpos` | command | `0`–`100` |
| `<base>/door/cover` | state | `open`, `closed`, `opening`, `closing`, `stopped` |
| `<base>/door/position` | state | `0`–`100` |
| `<base>/door/open_time`, `<base>/door/close_time` | state | seconds (last full trip) |

Position moves (anything other than 0 or 100) need the end stops calibrated first. Each go-to measures how far the door coasted after the stop and refines that direction's stop lead, so it gets more accurate with use. The current leads are shown on the **Details** page.

## How it works

The opener is the bus master: 115200 baud, 5-byte frames `[type][index][d1][d2][crc]`, with CRC-8 poly 0xC5 reflected (0xA3) and init 0x00 over the first four bytes. Every ~16 ms it polls its expansion module with `F5 00 00 00` / `F5 01 00 00` (the index alternates). The module must reply about 1.4 ms after the poll starts:

```
75 <same index> 80 08    idle
75 <same index> 80 28    open   (sent in reply to ~10 consecutive polls)
75 <same index> 80 48    close  (sent in reply to ~10 consecutive polls)
```

There is no separate stop command: sending the direction the door is already moving in stops it, like pressing the remote again. `75` frames sent unsolicited, outside the reply window, are ignored.

Other frames the opener broadcasts:

- `E3 00 <ss> <ee>`: door state. The high nibble of `ss` is 0 stopped, 1 opening, 2 closing, 3 reversing. `ee` is `01` closed, `00` part-open, anything else open.
- `FD 0F`: a signed 16-bit big-endian position counter, only sent while the door moves.
- `FD` and `FE` registers: partly decoded. The Diagnostics page is there to help work out the rest.

## Security

The web page and the MQTT commands have **no authentication**, and the setup access point is open. Anyone who can reach the device on your network can open the door. Keep it on a trusted network or IoT VLAN, don't expose it to the internet, and secure your MQTT broker.

## Licence

Add a licence of your choice (e.g. MIT) as `LICENSE`.
