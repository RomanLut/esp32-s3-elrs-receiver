# ExpressLRS receiver on an ESP-01S

![ESP-01S receiver with a regulator on its back and a wire antenna](doc/esp01_receiver.jpg)

An ESP-01S board (ESP8266) as a two-way **ExpressLRS 2.4 GHz receiver, without a LoRa chip**. It receives ELRS 4.x LoRa packets with the ESP8266's own Wi-Fi radio, puts out
**CRSF** for a flight controller and sends the flight controller's **telemetry** back to the radio.

**This is a fork of [villimikko/esp32-s3-elrs-receiver](https://github.com/villimikko/esp32-s3-elrs-receiver)**, which made this possible: ELRS on bare ESP32-S3, ESP32, ESP32-C3 and, as a demonstration, ESP8266 chips.
This fork turns the ESP8266 demonstration, from v0.3.2 of the original, into a receiver. The firmware for the other chips is unchanged; the original description is in
[README.upstream.md](README.upstream.md).

**New: the same receiver for an ordinary ESP32 board (ESP32-WROOM-32)**. All six LoRa rates and telemetry work with a real transmitter on the bench; range and flights are not tested: see [firmware-classic](firmware-classic/README.md). The rest of this page is about the ESP-01S.

> **Experimental. Read this before you connect it to anything that flies.**
> - Tested on one ESP-01S with one ELRS 4.1 transmitter on the bench and on foot. **Not tested: a real flight controller, failsafe in flight, a flight.**
> - It uses the radio of the ESP8266 through undocumented registers.
> - With telemetry on, as delivered, it **transmits with about 100 mW** (estimated). Harmonics and other unwanted emissions have not been measured. Following your local radio rules is up to you.
> - A receiver with a LoRa chip is better in every way: range, tested behaviour, features.

**Contents:** [Supported modes](#supported-modes) · [Wiring](#wiring) · [Voltage regulator](#adding-the-33-v-regulator) · [Antenna](#antenna) · [Flashing](#flashing-the-first-time) ·
[Binding](#binding) · [Flight controller](#flight-controller-settings) · [Web page](#web-page) · [Updating](#updating) · [Range](#range) · [Credits](#credits-and-license)

## Supported modes

ELRS 4.x, 2.4 GHz. All LoRa packet rates work. The receiver finds the rate by itself, also when you change it while the link is up.

| Packet rate in the radio | Works | Channels | Received of sent, telemetry 1:4 | Received of sent, telemetry 1:2 |
|---|---|---|---|---|
| 500 Hz | yes | 4 + switches | 368 of 375 per second | 246 of 250 |
| 333 Hz Full | yes | 8, 12 or 16 | 240 of 250 | 158 of 167 |
| 250 Hz | yes | 4 + switches | 186.6 of 187.5 | 124.5 of 125 |
| 150 Hz | yes | 4 + switches | 110.7 of 112.5 | 73.7 of 75 |
| 100 Hz Full | yes | 8, 12 or 16 | 73.5 of 75 | 49.9 of 50 |
| 50 Hz | yes | 4 + switches | 37.4 of 37.5 | 24.9 of 25 |
| F1000, F500, D500, D250 | **no** | | | |

The F and D rates use FLRC instead of LoRa. That signal is wider than what the ESP8266 can sample. The numbers were measured beside the transmitter (10 mW, in a closed metal case).

| Setting in the radio | Supported |
|---|---|
| Telemetry ratio | The receiver follows the ratio that the radio sends. Tried on the air: 1:2 and 1:4 |
| Switch mode, 8-byte rates | Hybrid and Wide |
| Switch mode, Full rates | 8ch, 12ch and 16ch |
| Model Match | yes, see [Web page](#web-page) |
| Binding | by binding phrase only, no bind button |
| Gemini | no |
| ELRS 3.x | no |

Except in 16ch mode, channel 15 carries the link quality and channel 16 the signal strength.

**Time to connect.** From power-on, with the rate used last: mostly 1.1 s at 333 Hz Full, 1.4 s at 250 Hz, 2.7 s at 150 and 50 Hz; the longest were 7 s at 150 Hz and 9 s at 50 Hz. After a change of the
rate: 1 to 4 s at 250 Hz and faster, up to 7 s at 150 and 100 Hz, up to 16 s at 50 Hz. **Change the rate on the ground only.**

**Failsafe.** When packets stop, the channel frames stop too and the link quality goes to 0 %. The flight controller then has to start its failsafe. Set it up there and test it without propellers.

## Wiring

![Connection diagram: regulator, capacitors, ESP-01S, serial lines and flash button](doc/esp01_connections.png)

** The channels come out as CRSF on TX.

| ESP-01S pin | In the diagram | Connect to |
|---|---|---|
| VCC | magenta | 3.3 V from the regulator. **Never 5 V** |
| GND | black | GND of the flight controller |
| TXD (GPIO1) | blue, TX | RX of a flight controller UART: CRSF, 420000 baud, not inverted |
| RXD (GPIO3) | green, RX | TX of the same UART, for telemetry. 3.3 V level only |
| GPIO0 | orange | Button to GND, for the first flashing only |
| GPIO2 | no wire | Nothing. It must not be pulled to GND at power-on |
| CH_PD, RESET | R2 to R4 | ESP-01S: nothing. The older ESP-01 needs the three 10k resistors as drawn |

RXD can stay open if you need no telemetry from the flight controller. The radio still gets the link statistics, unless you switch telemetry off on the web page: then the receiver never transmits.

The board needs 1 MB of flash. Every ESP-01S has that and so do black ESP-01 boards; blue ESP-01 boards often have only 512 KB and do not work. Only the ESP-01S has been tested.

## Adding the 3.3 V regulator

The ESP-01S needs 3.3 V, and 5 V destroys it. It draws up to about 170 mA in short peaks. If your flight controller has a 3.3 V output for at least 300 mA, you can use that and skip the regulator. Otherwise put one between the 5 V output and the board.

## Antenna

The antenna on the board works, but it is small and easily covered by wires, battery or carbon. For more range, replace it with a wire or dipole antenna as in the photo: cut off the printed antenna, leaving its two small pads,
solder the antenna cable there and glue it down. Pictures of these steps are on the [ESP-NOW page](https://github.com/RomanLut/hx_espnow_rc/blob/main/doc/rx_esp01_sbus.md#building-steps). I have not measured yet how much it helps with this firmware.

Do not run the receiver without any antenna while telemetry is on.

## Flashing the first time

You need a USB serial adapter with 3.3 V levels, or a USB adapter made for the ESP-01, and [PlatformIO](https://platformio.org/).

1. Connect adapter TX to RXD, adapter RX to TXD, and GND. Supply 3.3 V. The 3.3 V pin of many adapters is too weak for the ESP-01S; the regulator above, fed with 5 V, is a safe choice.
2. Hold the button (GPIO0 to GND) while you switch the power on, then let go.
3. Build and flash:

   ```
   cd firmware-esp8266
   pio run -e esp01s -t upload --upload-port COM3
   ```
4. Switch the power off and on again, without the button.

With arduino-cli and the ESP8266 core 3.1.2, for boards with 4 MB of flash:

```
arduino-cli compile -b esp8266:esp8266:generic:xtal=160,eesz=4M,ip=lm2f,mmu=4816 firmware-esp8266
arduino-cli upload  -b esp8266:esp8266:generic:xtal=160,eesz=4M,ip=lm2f,mmu=4816 -p COM3 firmware-esp8266
```

## Binding

Binding uses the phrase that your transmitter was built with.

1. Switch the receiver on. Without a binding it opens its [web page](#web-page) at once.
2. Type the binding phrase and press **Save**. The page then shows the UID made from it. Keep both private.
3. Press **Restart as receiver**. From now on it starts as a receiver every time.

## Flight controller settings

- Set the UART to serial receiver (Serial RX), protocol **CRSF**, not inverted, no half duplex.
- Turn telemetry on, so that the flight controller sends CRSF telemetry on the same UART.
- Set up the failsafe and test it with the radio switched off, **without propellers**.
- On the radio, look for new sensors (Discover).

The newest CRSF frame of every type goes to the radio: at 250 Hz and ratio 1:4 about 300 bytes per second, at other rates in proportion. Settings and messages from the radio's Lua script do not reach the flight controller. The signal strength is a rough
estimate and the signal-to-noise ratio is not measured (0).

## Web page

All settings and the firmware update are on a web page, much as with ExpressLRS. It opens

- when no transmitter was found for **60 seconds** after power-on. The time can be changed on the page;
- when the radio asks for it: ExpressLRS Lua script, **WiFi Connectivity**, **Enable Rx WiFi**. Not while armed;
- at once when the receiver is not bound.

Once the receiver has had a link, the page never opens by itself until the next power-on. A link that is lost in flight is searched for as long as it takes.

1. Join the Wi-Fi network **ELRS RX ESP-01S**, password **expresslrs**. The LED of the ESP-01S blinks quickly.
2. Open **http://10.0.0.1**. Many phones show the page by themselves.
3. When you are done, press **Restart as receiver** or switch the power off and on.

**While the page is open there is no link and no CRSF output.** Switch the radio on before the 60 seconds are over, or restart the receiver afterwards.

| Setting | Does |
|---|---|
| Binding phrase | the phrase of your transmitter. Six numbers with commas between them are taken as the UID itself |
| Start Wi-Fi after | 20 seconds or more. Empty: only the radio opens the page. **Then a receiver that finds no link can only be reached with the flash button** |
| Receiver number | for Model Match, 0 to 63, the same as in the radio. With another number no channels come out |
| Telemetry | off: the receiver never transmits as a receiver, only for this page |
| Home network | the receiver joins your network instead, at http://elrs_rx.local. If that fails for 30 seconds it opens its own |

`python3 tools/crsf.py PORT` shows the channels on a computer. With `--telemetry` it also sends made-up telemetry, as a flight controller would.

## Updating

On the web page: choose `firmware-esp8266/build/pio/build/esp01s/firmware.bin` and press **Update**. The settings stay. **Keep the power on for 20 seconds after "Updated".** If the power fails before that, the board may need the button and a new first flashing.
If the upload breaks off, the old firmware stays.

From a firmware without the web page, once over the serial port, without the button. Needs Python with pyserial:

```
python3 tools/update.py COM3 firmware-esp8266/build/pio/build/esp01s/firmware.bin
```

## Range

- The weakest usable signal at 250 Hz is about -102 dBm (±3), a few dB worse than a receiver with a LoRa chip.
- By calculation each step from 500 to 250 to 150 to 50 Hz needs about 3 dB less signal. **On a walk out of a building at 100 mW, 150 Hz held no further than 250 Hz**, so do not count on it. Range in open terrain has not been measured.
- A lost link comes back by itself, because the receiver keeps following the hop sequence. If the **radio** was switched off and on, the receiver has to search from the start. That needs a stronger signal and, far away, can take minutes.
- One hour on the bench at 150 Hz, telemetry 1:4: the link was never lost, the longest gap between channel frames was 54 ms, and all 134856 telemetry replies were on time.

## Credits and license

- [villimikko/esp32-s3-elrs-receiver](https://github.com/villimikko/esp32-s3-elrs-receiver): the original project, including the first ESP8266 decoder and telemetry replies.
- [ExpressLRS](https://github.com/ExpressLRS/ExpressLRS) (GPL-3.0): the protocol.
- [ESP-AnalogRadio](https://github.com/kaboom748/ESP-AnalogRadio) (GPL-3.0) and [ESP8266_2.4GHz_SSB_TRX](https://github.com/SP8ESA/ESP8266_2.4GHz_SSB_TRX) (MIT): raw samples, tuning, gain and tone transmit on the ESP8266.
- All other sources are listed in [README.upstream.md](README.upstream.md#credits-and-earlier-work) and [firmware-esp8266/NOTICE](firmware-esp8266/NOTICE).

GPL-3.0, see [LICENSE](LICENSE). Changed from the original since 25 December 2026; the changes are in the git history. Not affiliated with ExpressLRS or Semtech. LoRa® is a registered trademark of Semtech Corporation, and parts of LoRa are covered by its patents;
this project can't grant rights to them.
