# ExpressLRS receivers on ESP-01S, D1 mini and ESP32-WROOM-32 boards without a LoRa chip

![ESP-01S receiver with a regulator on its back and a wire antenna](doc/esp01_receiver.jpg)

Two-way **ExpressLRS 2.4 GHz receivers, without a LoRa chip**, on three cheap Wi-Fi boards. They receive ELRS 4.x LoRa packets with the board's own Wi-Fi radio, put out **CRSF** for a flight controller and send the flight controller's **telemetry** back to the radio.

| | ESP-01S | D1 mini | ESP32-WROOM-32 |
|---|---|---|---|
| Chip | ESP8266 | ESP8266 | ESP32 |
| Flash needed | 1 MB | 4 MB | 4 MB |
| Supply | 3.3 V, needs a regulator | 5 V, regulator on the board | development board: 5 V. Bare module: 3.3 V, needs a regulator |
| CRSF out / telemetry in | TXD / RXD | D8 / D7 | GPIO17 / GPIO16 |
| Flashing | USB serial adapter and a button | USB plug | development board: USB plug. Bare module: adapter and a button |
| Firmware folder | [firmware-esp8266](firmware-esp8266) | [firmware-esp8266](firmware-esp8266) | [firmware-classic](firmware-classic/README.md) |
| Tested | with a transmitter, on the bench and on foot | with a transmitter, on the bench only | with a transmitter, on the bench only |


**This is a fork of [villimikko/esp32-s3-elrs-receiver](https://github.com/villimikko/esp32-s3-elrs-receiver)**, which made this possible: ELRS on bare ESP32-S3, ESP32, ESP32-C3 and, as a demonstration, ESP8266 chips.
This fork turns the ESP8266 demonstration and the ESP32 receiver, from v0.3.2 of the original, into receivers for a flight controller. The original description is in [README.upstream.md](README.upstream.md).

> **Experimental. Read this before you connect it to anything that flies.**
> - Tested with two or three boards of each kind and one ELRS 4.1 transmitter. **Not tested on any of them: a real flight controller, failsafe in flight, a flight.**
> - It uses the Wi-Fi radio through undocumented registers.
> - With telemetry on, as delivered, it **transmits**, with about 100 mW. The power can be set, from 10 mW to 160 mW (ESP8266) or 130 mW (ESP32). Harmonics and other unwanted emissions have not been measured. Following your local radio rules is up to you.
> - A receiver with a LoRa chip is better in every way: range, tested behaviour, features.

**Contents:** [Supported modes](#supported-modes) · [Schematics](#schematics) · [Antenna](#antenna) · [Flashing](#flashing-the-first-time) ·
[Binding](#binding) · [No link](#if-there-is-no-link) · [Flight controller](#flight-controller-settings) · [Web page](#web-page) · [Updating](#updating) · [Range](#range) · [Credits](#credits-and-license)

## Supported modes

ELRS 4.x, 2.4 GHz. All LoRa packet rates work. The receiver finds the rate by itself, also when you change it while the link is up.

| Packet rate in the radio | Channels | ESP-01S: received of sent, telemetry 1:4 | ESP-01S: received of sent, telemetry 1:2 | ESP32: received of sent, telemetry 1:4 |
|---|---|---|---|---|
| 500 Hz | 4 + switches | 368 of 375 per second | 246 of 250 | 369.9 of 375 |
| 333 Hz Full | 8, 12 or 16 | 240 of 250 | 158 of 167 | 245 of 250 |
| 250 Hz | 4 + switches | 186.6 of 187.5 | 124.5 of 125 | 187.4 of 187.5 |
| 150 Hz | 4 + switches | 110.7 of 112.5 | 73.7 of 75 | 111.2 of 112.5 |
| 100 Hz Full | 8, 12 or 16 | 73.5 of 75 | 49.9 of 50 | 74.7 of 75 |
| 50 Hz | 4 + switches | 37.4 of 37.5 | 24.9 of 25 | 37.4 of 37.5 |
| F1000, F500, D500, D250 | **does not work** | | | |

The numbers were measured beside the transmitter. The D1 mini has the same chip and receiver code as the ESP-01S and receives as well. The F and D rates use FLRC instead of LoRa: that signal is wider than what these chips can sample.

| Setting in the radio | Supported |
|---|---|
| Telemetry ratio | The receiver follows the ratio that the radio sends. Tried on the air: 1:4, and 1:2 on the ESP-01S. ESP32 at 500 Hz: use 1:4 or higher |
| Switch mode, 8-byte rates | Hybrid and Wide |
| Switch mode, Full rates | 8ch, 12ch and 16ch |
| Model Match | yes, see [Web page](#web-page) |
| Binding | by binding phrase only, no bind button |
| Gemini | no |
| ELRS 3.x | no |

On the ESP32 the switch modes and Model Match have not been tried one by one.

Except in 16ch mode, channel 15 carries the link quality and channel 16 the signal strength.

**Time to connect.** From power-on, with the rate used last: usually 1 to 2 seconds at 250 Hz and faster, 2 to 6 seconds at 150 Hz and 100 Hz Full, 3 to 8 seconds at 50 Hz. Now and then it takes longer, up to 25 seconds at 50 Hz.
After a change of the rate the channels stop for about as long, at 50 Hz up to 20 seconds. **Change the rate on the ground only.**

**Failsafe.** When packets stop, the channel frames stop too and the link quality goes to 0 %. The flight controller then has to start its failsafe. Set it up there and test it without propellers.

## Schematics

The same on all boards: **TX (blue) goes to the RX of a flight controller UART, RX (green) to the TX of the same UART.** CRSF, 420000 baud, not inverted, **3.3 V level only**. GND is always connected.

RX can stay open if you need no telemetry from the flight controller. The radio still gets the link statistics, unless you switch telemetry off on the web page: then the receiver never transmits.

**Pull-up resistors: none on TX or RX, on any board.** The firmware switches on the chip's own pull-up on RX, and TX is an output. Some pins also decide how the chip starts at power-on (boot or strapping pins). **Of the pins used here only D8 of the D1 mini is one, and it needs a pull-down resistor:**

| Board | Pin | Boot pin | At power-on |
|---|---|---|---|
| ESP-01S | TXD (GPIO1) | no | must not be held low. The RX of a flight controller that has power does not do that |
| ESP-01S | RXD (GPIO3) | no | any level |
| D1 mini | D8 (GPIO15), TX | **yes** | **must be low: 2.2k to GND** |
| D1 mini | D7 (GPIO13), RX | no | any level |
| ESP32-WROOM-32 | IO17, IO16 | no | any level |

The boot pins of the ESP8266 are GPIO0, 2 and 15, those of the ESP32 are IO0, 2, 5, 12 and 15.

### ESP-01S

![ESP-01S: regulator, capacitors, serial lines and flash button](doc/esp01_connections.png)

| ESP-01S pin | In the diagram | Connect to |
|---|---|---|
| VCC | magenta | 3.3 V from the regulator. **Never 5 V** |
| GND | black | GND of the flight controller |
| TXD (GPIO1) | blue, TX | RX of the flight controller |
| RXD (GPIO3) | green, RX | TX of the flight controller |
| GPIO0 | orange | Button to GND, for the first flashing only |
| GPIO2 | no wire | Nothing. It must not be pulled to GND at power-on |
| CH_PD, RESET | R2 to R4 | ESP-01S: nothing. The older ESP-01 needs the three 10k resistors as drawn |

- 5 V destroys the board. It draws up to about 170 mA in short peaks. If your flight controller has a 3.3 V output for at least 300 mA, you can use that and skip the regulator.
- The board needs 1 MB of flash. Every ESP-01S has that and so do black ESP-01 boards; blue ESP-01 boards often have only 512 KB and do not work. Only the ESP-01S has been tested.

### D1 mini

![D1 mini: D7 is RX, D8 is TX, supply on 5V and G](doc/d1mini_connections.png)

| D1 mini pin | In the diagram | Connect to |
|---|---|---|
| 5V | red | 5 V from the flight controller. The board has its own 3.3 V regulator |
| G | black | GND of the flight controller |
| D8 (GPIO15) | blue, TX | RX of the flight controller, and 2.2k to GND |
| D7 (GPIO13) | green, RX | TX of the flight controller |

- **D8 has to be low at power-on, or the chip does not start. Never put a pull-up resistor on it.** The board has 12k to GND, enough while nothing is connected. The pull-up inside the RX of a flight controller (typically 30k to 50k) can lift D8 to 0.9 V, and
  the chip takes only up to 0.8 V as low. With 2.2k from D8 to GND it stays below 0.3 V. This is calculated and not yet tried with a flight controller.
- The pins marked TX and RX are not used: they are wired to the USB chip. So for flashing over USB the wires on D7 and D8 can stay. Only disconnect the 5 V of the flight controller.
- Do not supply the board from USB and from the flight controller at the same time.

### ESP32-WROOM-32

![Bare ESP32-WROOM-32 module: regulator, capacitors, resistors on EN and IO0, serial lines and flash button](doc/esp32_wroom32_connections.png)

| ESP32 pin | In the diagram | Connect to |
|---|---|---|
| 3V3 | magenta | 3.3 V from a regulator for at least 500 mA. **Never 5 V** |
| GND | black | GND of the flight controller |
| IO17 | blue, TX | RX of the flight controller |
| IO16 | green, RX | TX of the flight controller |
| EN | magenta | 10k to 3.3 V and 1 µF to GND. Without them the module may not start |
| IO0 | orange | 10k to 3.3 V, and a button to GND for the first flashing |
| TXD0, RXD0 | dashed | USB serial adapter, for the first flashing. Connect its GND too |

- **On a development board** all of this is already there, also the button (BOOT). Connect only 5V, GND, 17 and 16. Not from USB and the flight controller at the same time.
- The diagram for the bare module follows Espressif's guidelines. It has not been built; the tests were done with a development board.
- Leave IO12 open. If it is high at power-on, the module does not start.
- TXD0 and RXD0 carry CRSF a second time. Do not use them for the flight controller: at power-on the chip prints text there at another speed.
- On modules with PSRAM (ESP32-WROVER) IO16 and IO17 are in use. Only the WROOM-32 has been tried.

## Antenna

The antenna printed on the board works, but it is small and easily covered by wires, battery or carbon. **Keep everything away from it:** wires lying across it can cost 9 dB, which is about two thirds of the range. For more range, replace it with a wire or dipole antenna:

1. Remove the printed antenna, but leave the two short pads next to the metal can or chip: ANT and GND.
2. Solder the core of the antenna cable to ANT and its shield to GND. The two must not touch.
3. Glue the cable down.

I have not measured yet how much it helps with this firmware. **Do not run the receiver without any antenna while telemetry is on.**

**ESP-01S:** with the antenna end up, ANT is the left pad and GND the right one. The photo at the top of this page shows the whole receiver. Pictures of the steps are on the [ESP-NOW page](https://github.com/RomanLut/hx_espnow_rc/blob/main/doc/rx_esp01_sbus.md#building-steps).

![ESP-01S with the printed antenna removed and an antenna cable soldered to the ANT and GND pads](doc/esp01_antenna.jpg)

**D1 mini:** the other way round. With the antenna end up, GND is the left pad and ANT the right one. In the sketch, blue are the pads that stay and green is the start of the printed antenna, which goes.

![D1 mini with a dipole antenna: the cable is soldered to the GND and ANT pads in place of the printed antenna](doc/d1mini_antenna.jpg)

**ESP32-WROOM-32 module:**

![ESP32-WROOM-32 module with the printed antenna removed and an antenna cable soldered to the ANT and GND pads](doc/esp32_wroom32_antenna.jpg)

## Flashing the first time

**From the browser, without installing anything: [flashing page](https://romanlut.github.io/esp32-s3-elrs-receiver/).** It needs Chrome or Edge on a computer, and tells how to connect each board. Files for other tools are in [releases](https://github.com/RomanLut/esp32-s3-elrs-receiver/releases).

### From the sources

You need [PlatformIO](https://platformio.org/). Replace COM3 with your port.

| Board | Commands |
|---|---|
| ESP-01S | `cd firmware-esp8266` and `pio run -e esp01s -t upload --upload-port COM3` |
| D1 mini | `cd firmware-esp8266` and `pio run -e d1mini -t upload --upload-port COM3` |
| ESP32-WROOM-32 | `cd firmware-classic` and `pio run -t upload --upload-port COM3` |

**D1 mini and ESP32 development board:** connect the USB plug and run the commands. If the upload to an ESP32 does not start, hold the BOOT button until it does.

**ESP-01S and bare ESP32 module:** you need a USB serial adapter with 3.3 V levels, or a USB adapter made for the ESP-01.

1. Connect adapter TX to RXD (RXD0), adapter RX to TXD (TXD0), and GND. Supply 3.3 V. The 3.3 V pin of many adapters is too weak; the regulator in the schematics, fed with 5 V, is a safe choice.
2. Hold the button (GPIO0 to GND) while you switch the power on, then let go.
3. Run the commands.
4. Switch the power off and on again, without the button.

Notes:

- If the upload breaks off with an error, try again or add a lower `upload_speed` to `platformio.ini`.
- Do not build the ESP8266 and the ESP32 firmware at the same time. PlatformIO keeps a different esptool for each in the same place, and one of the two builds then fails.
- ESP32: the first build downloads ESP-IDF and takes several minutes. On Windows use the PlatformIO terminal, PowerShell or cmd, not Git Bash: Espressif's tools refuse to install from there.
- ESP-01S with arduino-cli and the ESP8266 core 3.1.2, only for boards with 4 MB of flash:

  ```
  arduino-cli compile -b esp8266:esp8266:generic:xtal=160,eesz=4M,ip=lm2f,mmu=4816 firmware-esp8266
  arduino-cli upload  -b esp8266:esp8266:generic:xtal=160,eesz=4M,ip=lm2f,mmu=4816 -p COM3 firmware-esp8266
  ```

## Binding

Binding uses the phrase that your transmitter was built with.

1. Switch the receiver on. Without a binding it sets up its Wi-Fi network at once. Connect to it and visit the [web page](#web-page).
2. Type the binding phrase and press **Save**. The page then shows the UID made from it. Keep both private.
3. Press **Restart as receiver**. From now on it starts as a receiver every time.

## If there is no link

- The radio needs ELRS 4.x and one of the [LoRa packet rates](#supported-modes), not an F or D rate.
- The binding phrase has to be exactly that of the transmitter.
- While its Wi-Fi network is on (the LED blinks quickly) the receiver does not listen. Restart it with the radio switched on.
- A link, but no channels: with Model Match the [receiver number](#web-page) has to be the same as in the radio.
- Switch on only one receiver with the same phrase at a time. Two would answer at the same moment and disturb each other's telemetry.

## Flight controller settings

- Set the UART to serial receiver (Serial RX), protocol **CRSF**, not inverted, no half duplex.
- Turn telemetry on, so that the flight controller sends CRSF telemetry on the same UART.
- Set up the failsafe and test it with the radio switched off, **without propellers**.
- On the radio, look for new sensors (Discover).

The newest CRSF frame of every type goes to the radio: at 250 Hz and ratio 1:4 about 300 bytes per second, at other rates in proportion. Settings and messages from the radio's Lua script do not reach the flight controller. The signal strength is a rough
estimate and the signal-to-noise ratio is not measured (0).

## Web page

All settings and the firmware update are on a web page, much as with ExpressLRS. The receiver sets up its own Wi-Fi network: connect to it with a phone or a computer and visit the page.

<img src="doc/web_page.png" width="300" alt="Web page of the receiver: binding phrase, Wi-Fi time, receiver number, telemetry, home network, firmware update and restart">

The receiver sets up the network

- when no transmitter was found for **60 seconds** after power-on. The time can be changed on the page;
- when the radio asks for it: ExpressLRS Lua script, **WiFi Connectivity**, **Enable Rx WiFi**. Not while armed;
- at once when the receiver is not bound;
- ESP32 only: when the BOOT button is held for a second while there is no link.

Once the receiver has had a link, it never starts Wi-Fi by itself until the next power-on. A link that is lost in flight is searched for as long as it takes.

1. Connect to the Wi-Fi network of the receiver: **ELRS RX ESP-01S**, **ELRS RX D1 mini** or **ELRS RX ESP32**, password **expresslrs**. The LED on the board blinks quickly.
2. Open **http://10.0.0.1**. Many phones show the page by themselves.
3. When you are done, press **Restart as receiver** or switch the power off and on.

**While Wi-Fi is on there is no link and no CRSF output.** Switch the radio on before the 60 seconds are over, or restart the receiver afterwards.

| Setting | Does |
|---|---|
| Binding phrase | the phrase of your transmitter. Six numbers with commas between them are taken as the UID itself |
| Start Wi-Fi after | 20 seconds or more. Empty: only the radio starts Wi-Fi. **Then a receiver that finds no link can only be reached by flashing it again**, or on the ESP32 with the BOOT button |
| Receiver number | for Model Match, 0 to 63, the same as in the radio. With another number no channels come out |
| Telemetry | off: the receiver never transmits as a receiver, only for this page |
| Telemetry power | 10, 25, 50, 100 or 160 mW; on the ESP32 the last one is 130 mW. 100 mW as delivered. The highest setting is all that the chip gives, and more than many countries allow. The range of the channels does not depend on it |
| Home network | the receiver joins your network instead, at http://elrs_rx.local. If that fails for 30 seconds it sets up its own |

The five settings give about 9, 13, 17, 20 and 22 dBm on the ESP-01S and D1 mini, and 10, 14, 17, 20 and 21 dBm on the ESP32. Boards differ by 2 dB either way, and a poor one can be 4 to 7 dB weaker. The figures come from a comparison with the boards' own Wi-Fi frames, not from a power meter.

`python3 tools/crsf.py PORT` shows the channels on a computer. With `--telemetry` it also sends made-up telemetry, as a flight controller would. Connect the adapter's RX to the TX of the receiver, its TX to the RX, and GND.
It has to manage 420000 baud, which the CP2102 cannot. An ESP32 development board shows the channels on its own USB port. On the D1 mini that takes the test firmware: environment `d1mini_bench` in PlatformIO.

## Updating

On the web page: choose the file **of your board** and press **Update**. The settings stay. If the upload breaks off, the old firmware stays.

| Board | File |
|---|---|
| ESP-01S | `esp01s-hx-….bin` |
| D1 mini | `d1mini-hx-….bin` |
| ESP32-WROOM-32 | `esp32-hx-….bin`, not the one with `-full` |

The files are in [releases](https://github.com/RomanLut/esp32-s3-elrs-receiver/releases) and on the [flashing page](https://romanlut.github.io/esp32-s3-elrs-receiver/). Built from the sources, the file is `build/pio/build/BOARD/firmware.bin` in the firmware folder, with `esp01s`, `d1mini` or `esp32` for BOARD.
The web page of the receiver shows its version at the top.

- **The page cannot tell the files for ESP-01S and D1 mini apart.** With the wrong one the receiver uses other pins and does not find its settings.
- **ESP-01S and D1 mini: keep the power on for 20 seconds after "Updated".** If the power fails before that, the board may need a new first flashing.
- The ESP32 keeps the old firmware in the other half of its flash until the new one has arrived undamaged. An update over Wi-Fi has not been tried on it, only the same code through the serial port.
- The D1 mini and the ESP32 development board can also be updated over USB, as for the first flashing. On the flashing page do not erase the device then, or the settings are lost.

ESP-01S from a firmware without the web page, once over the serial port, without the button. Needs Python with pyserial:

```
python3 tools/update.py COM3 firmware-esp8266/build/pio/build/esp01s/firmware.bin
```

## Range

Measured with the ESP-01S. The range of the D1 mini and the ESP32 is not known.

- The weakest usable signal at 250 Hz is about -102 dBm (±3), a few dB worse than a receiver with a LoRa chip.
- By calculation each step from 500 to 250 to 150 to 50 Hz needs about 3 dB less signal. **On a walk out of a building at 100 mW, 150 Hz held no further than 250 Hz**, so do not count on it. Range in open terrain has not been measured.
- A lost link comes back by itself, because the receiver keeps following the hop sequence. If the **radio** was switched off and on, the receiver has to search from the start. That needs a stronger signal and, far away, can take minutes.

## Credits and license

- [villimikko/esp32-s3-elrs-receiver](https://github.com/villimikko/esp32-s3-elrs-receiver): the original project, including the first ESP8266 decoder and telemetry replies.
- [ExpressLRS](https://github.com/ExpressLRS/ExpressLRS) (GPL-3.0): the protocol.
- [ESP-AnalogRadio](https://github.com/kaboom748/ESP-AnalogRadio) (GPL-3.0) and [ESP8266_2.4GHz_SSB_TRX](https://github.com/SP8ESA/ESP8266_2.4GHz_SSB_TRX) (MIT): raw samples, tuning, gain and tone transmit on the ESP8266.
- All other sources are listed in [README.upstream.md](README.upstream.md#credits-and-earlier-work) and [firmware-esp8266/NOTICE](firmware-esp8266/NOTICE).

GPL-3.0, see [LICENSE](LICENSE). Changed from the original since 25 December 2026; the changes are in [CHANGELOG.md](CHANGELOG.md) and the git history. Not affiliated with ExpressLRS or Semtech. LoRa® is a registered trademark of Semtech Corporation, and parts of LoRa are covered by its patents;
this project can't grant rights to them.
