# ExpressLRS on ESP8266 and ESP32

Turn an **ESP-01S**, **D1 mini** or **ESP32-WROOM-32** into a 2.4 GHz ExpressLRS receiver. The firmware uses the board’s Wi-Fi radio to decode LoRa packets, so you don’t need a separate LoRa chip.

[![The ESP receives commands over the air, sends CRSF channels to the flight controller and relays telemetry back to the radio.](doc/receiver-link.svg)](doc/receiver-link.svg)

> **Experimental · Bench use only.** Tests used a few boards and one ELRS 4.1 transmitter. No board has been tested with a real flight controller or in flight. Remove the propellers before testing.
>
> Telemetry transmits at about **100 mW** by default. The firmware uses undocumented radio registers. Unwanted emissions haven’t been measured. Check your local radio rules.

[Wiring](#schematics) · [Flash](#flashing-the-first-time) · [Bind](#binding) · [Flight controller](#flight-controller-settings) · [Troubleshooting](#if-there-is-no-link) · [Wi-Fi](#web-page) · [Updates](#updating) · [Range](#range)

## Supported modes

Use **ELRS 4.x at 2.4 GHz** with a binding phrase. **We recommend 250 Hz.** The receiver automatically follows the radio’s LoRa rate and telemetry ratio. It also corrects the frequency difference between the two crystals, up to about ±58 ppm.

| Packet rate | Channel settings |
| --- | --- |
| 500, 250, 150 or 50 Hz | 4 channels plus switches in Hybrid or Wide mode |
| 333 Hz Full or 100 Hz Full | 8, 12 or 16 channels |

Outside 16-channel mode, CH15 reports link quality and CH16 reports signal strength. ELRS 3.x, Gemini, F1000, F500, D500 and D250 are unsupported.

## Schematics

Pick your board and open its diagram below. Connect **GND** on both boards and use **3.3 V logic** on one flight controller (FC) UART. The supply voltage depends on the board.

| Board | Flash | Supply | TX → FC RX | RX ← FC TX |
| --- | --- | --- | --- | --- |
| ESP-01S | 1 MB | 3.3 V | TXD (GPIO1) | RXD (GPIO3) |
| D1 mini | 4 MB | 5 V | D8 (GPIO15) | D7 (GPIO13) |
| ESP32-WROOM-32 | 4 MB | 5 V on dev board, 3.3 V on bare module | IO17 | IO16 |

**D1 mini requires a 2.2 kΩ resistor from D8 to GND.** D8 must be low at startup. Never apply 5 V to an ESP-01S or a bare ESP32 module. Disconnect FC power before using USB.

The green wire (FC TX) is optional. Without it, the radio still receives link statistics when telemetry is enabled.

<details>
<summary><strong>ESP-01S</strong> · Regulator and flash button</summary>

[<img src="doc/esp01_connections.png" width="650" alt="ESP-01S regulator, capacitors, UART and GPIO0 flash button">](doc/esp01_connections.png)

- Use a regulator or a 3.3 V FC output rated for at least 300 mA.
- Keep TXD and GPIO2 from being pulled low at startup. Leave CH_PD and RESET unconnected. The three 10 kΩ resistors are only for the older ESP-01.
- Use a button from GPIO0 to GND for the first flash. Only the ESP-01S was tested. Older 512 KB boards won’t work.

</details>

<details>
<summary><strong>D1 mini</strong> · D7, D8 and the pull-down resistor</summary>

[<img src="doc/d1mini_connections.png" width="680" alt="D1 mini showing D8 with a 2.2 kΩ pull-down, D7, G and 5V">](doc/d1mini_connections.png)

The FC can pull D8 high despite the onboard resistor. Fit the extra pull-down. The pins marked TX and RX belong to the USB adapter, so D7 and D8 can stay wired during USB flashing.

</details>

<details>
<summary><strong>ESP32-WROOM-32</strong> · Development board or bare module</summary>

On a development board, connect 5V, GND, IO17 and IO16. For a **bare module**, follow this diagram.

[<img src="doc/esp32_wroom32_connections.png" width="740" alt="Bare WROOM-32 power supply, EN and IO0 connections, flash button and serial adapter">](doc/esp32_wroom32_connections.png)

- Use a 3.3 V regulator rated for at least 500 mA.
- Connect EN to 3.3 V through 10 kΩ and to GND through 1 µF.
- Connect IO0 to 3.3 V through 10 kΩ and to GND through a flash button. Use TXD0, RXD0 and GND for flashing.
- WROVER uses IO16 and IO17 for PSRAM. See the [ESP32 notes and test limits](firmware-classic/README.md).

</details>

### Antenna

Keep wires, batteries and carbon away from the printed antenna. Wires across it can cost 9 dB of signal. **Always attach an antenna before powering up with telemetry enabled.**

<details>
<summary>Optional wire or dipole antenna · Photos for all three boards</summary>

[<img src="doc/esp01_receiver.jpg" width="440" alt="Finished ESP-01S receiver with a regulator on the back and an external antenna">](doc/esp01_receiver.jpg)

1. Remove the printed antenna, leaving the short ANT and GND pads intact.
2. Solder the cable core to ANT and the shield to GND. Check that they don’t touch.
3. Glue the cable down for strain relief.

| ESP-01S | D1 mini | ESP32-WROOM-32 |
| --- | --- | --- |
| [<img src="doc/esp01_antenna.jpg" width="228" alt="ESP-01S antenna pads">](doc/esp01_antenna.jpg) | [<img src="doc/d1mini_antenna.jpg" width="228" alt="D1 mini dipole connection">](doc/d1mini_antenna.jpg) | [<img src="doc/esp32_wroom32_antenna.jpg" width="228" alt="WROOM-32 antenna pads">](doc/esp32_wroom32_antenna.jpg) |

With the ESP-01S antenna end facing up, ANT is on the left and GND on the right. [See the step-by-step photos](https://github.com/RomanLut/hx_espnow_rc/blob/main/doc/rx_esp01_sbus.md#building-steps).

</details>

## Flashing the first time

Open the [firmware installer](https://romanlut.github.io/esp32-s3-elrs-receiver/) in desktop Chrome or Edge. Select your board and follow the connection instructions. The D1 mini and ESP32 development boards use USB. The ESP-01S and bare ESP32 need a USB serial adapter with 3.3 V logic.

<details>
<summary>Build and flash with PlatformIO</summary>

Run the command from the folder shown. Replace `COM3` with your serial port.

| Board | Folder | [PlatformIO](https://platformio.org/) command |
| --- | --- | --- |
| ESP-01S | [firmware-esp8266](firmware-esp8266) | `pio run -e esp01s -t upload --upload-port COM3` |
| D1 mini | [firmware-esp8266](firmware-esp8266) | `pio run -e d1mini -t upload --upload-port COM3` |
| ESP32 | [firmware-classic](firmware-classic) | `pio run -t upload --upload-port COM3` |

</details>

## Binding

1. Power on the unbound receiver. A rapidly blinking LED means Wi-Fi setup is active. **Radio reception and CRSF output pause during setup.**
2. Join `ELRS RX ESP-01S`, `ELRS RX D1 mini` or `ELRS RX ESP32` with password `expresslrs`. Open [10.0.0.1](http://10.0.0.1/) if the page doesn’t appear.
3. Enter the transmitter’s exact binding phrase and select **Save**. You can also enter the UID as six comma-separated numbers. Keep both private.
4. Switch on the radio and select **Restart as receiver** on the page.

## Flight controller settings

1. Enable **Serial RX** on the wired UART. Select **CRSF**, 420000 baud, non-inverted, full duplex.
2. For FC telemetry, enable telemetry on the same UART and discover sensors on the radio.
3. **With propellers removed**, check that the channels respond. Configure the FC’s failsafe, then switch off the radio to test it. Channel frames should stop, link quality should drop to 0% and the FC should enter failsafe.

## If there is no link

The receiver tries the last packet rate first. The chart assumes the radio is still using that rate.

[![Typical startup time is 1–2 seconds at 250 Hz, 500 Hz or 333 Hz Full, 2–6 seconds at 150 Hz or 100 Hz Full, and 3–8 seconds at 50 Hz.](doc/receiver-startup.svg)](doc/receiver-startup.svg)

> At 50 Hz, connecting usually takes **3–8 seconds**, but occasionally takes up to **25 seconds**.
>
> **Change packet rates only on the ground.** Switching rates interrupts channel output for up to 20 seconds at 50 Hz.

| Symptom | What to check |
| --- | --- |
| LED blinks rapidly | Exit Wi-Fi setup. Restart the receiver with the radio on. |
| No radio link | Check the [packet rate and ELRS version](#supported-modes), then verify the binding phrase. |
| Link but no channels | Check the UART wiring and Serial RX. For Model Match, set **Receiver number** to match the radio (0–63). Leave it blank to disable. |
| Unreliable telemetry | Power only one receiver with the same phrase at a time. Simultaneous replies interfere. |

## Web page

To reopen [Wi-Fi setup](#binding), use **WiFi Connectivity → Enable Rx WiFi** in the ExpressLRS Lua script while disarmed. Alternatively, power up without the radio and wait **60 seconds**. On ESP32 you can also hold **BOOT** for one second while disconnected.

After the first link, the receiver keeps searching if the signal drops. Automatic Wi-Fi startup stays disabled until the next power cycle.

<details>
<summary>Receiver settings screenshot</summary>

[<img src="doc/web_page.png" width="260" alt="Receiver settings, firmware update and restart controls">](doc/web_page.png)

</details>

## Updating

Download your board’s file from [Releases](https://github.com/RomanLut/esp32-s3-elrs-receiver/releases) or the [installer](https://romanlut.github.io/esp32-s3-elrs-receiver/). On the [receiver’s web page](#web-page), select the file and press **Update**. Settings are preserved. An interrupted upload leaves the old firmware in place.

| Board | Wi-Fi update file |
| --- | --- |
| ESP-01S | `esp01s-hx-….bin` |
| D1 mini | `d1mini-hx-….bin` |
| ESP32-WROOM-32 | `esp32-hx-….bin` (avoid `-full`) |

## Range

Only the **ESP-01S** was tested on foot. At 250 Hz, the weakest usable signal was about **−102 dBm (±3 dB)**. In a 100 mW walk test from inside a building, 150 Hz reached no farther than 250 Hz. Open-field range is unknown. The D1 mini and ESP32 have only been bench-tested.

After signal loss, the receiver keeps following the hopping sequence. Restarting the transmitter forces a new search, which needs a stronger signal and can take minutes at a distance.

<details>
<summary>Bench results by packet rate and telemetry ratio</summary>

Each cell shows received / sent packets per second. The column headings give the telemetry ratio.

| Rate | ESP-01S · 1:4 | ESP-01S · 1:2 | ESP32 · 1:4 |
| --- | ---: | ---: | ---: |
| 500 Hz | 368 / 375 | 246 / 250 | 369.9 / 375 |
| 333 Hz Full | 240 / 250 | 158 / 167 | 245 / 250 |
| 250 Hz | 186.6 / 187.5 | 124.5 / 125 | 187.4 / 187.5 |
| 150 Hz | 110.7 / 112.5 | 73.7 / 75 | 111.2 / 112.5 |
| 100 Hz Full | 73.5 / 75 | 49.9 / 50 | 74.7 / 75 |
| 50 Hz | 37.4 / 37.5 | 24.9 / 25 | 37.4 / 37.5 |

</details>

## Credits and license

This is a fork of [villimikko/esp32-s3-elrs-receiver](https://github.com/villimikko/esp32-s3-elrs-receiver). (Author is focused on newer S3 and C3 chips, while ESP01S and ESP32-WOOM is what I currently use).

- [ExpressLRS](https://github.com/ExpressLRS/ExpressLRS) (GPL-3.0) provides the protocol.
- [ESP-AnalogRadio](https://github.com/kaboom748/ESP-AnalogRadio) (GPL-3.0) and [ESP8266_2.4GHz_SSB_TRX](https://github.com/SP8ESA/ESP8266_2.4GHz_SSB_TRX) (MIT) contributed ESP8266 sampling, tuning, gain and tone transmission.
- See the [upstream README](README.upstream.md#credits-and-earlier-work) and [NOTICE](firmware-esp8266/NOTICE) for additional credits.

[GPL-3.0](LICENSE). Changes since 25 December 2026 are recorded in the [changelog](CHANGELOG.md) and Git history. This project is independent of ExpressLRS and Semtech. LoRa® is a registered trademark of Semtech Corporation. This project grants no rights to Semtech’s LoRa patents.
