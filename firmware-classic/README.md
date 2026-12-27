# ExpressLRS receiver on a classic ESP32

An ordinary ESP32 board (ESP32-WROOM-32, 4 MB of flash) as a two-way **ExpressLRS 2.4 GHz receiver, without a LoRa chip**, like the [ESP-01S receiver](../README.md): **CRSF** for a flight
controller, **telemetry** back to the radio, settings and firmware updates on a web page.

> **Experimental, and newer than the ESP-01S receiver. Do not fly with it.**
> - Tested with one board and one ELRS 4.1 transmitter, on the same desk. **Not tested: range, a real flight controller, failsafe, long runs, a flight.** See [What was tested](#what-was-tested).
> - With telemetry on, as delivered, it transmits. The power and unwanted emissions have not been measured. Following your local radio rules is up to you.
> - A receiver with a LoRa chip is better in every way.

This is the PlatformIO build. The same folder built with `idf.py` is still the original project's receiver, described in [README.upstream.md](../README.upstream.md).

## Supported modes

ELRS 4.x, 2.4 GHz, all LoRa packet rates. The receiver finds the rate by itself, also when you change it while the link is up. **Change the rate on the ground only:** the channels stop meanwhile.

| Packet rate in the radio | CRSF frames of packets sent, telemetry 1:4 | Radio's link quality, receiver to radio | Without channels after a change to this rate |
|---|---|---|---|
| 500 Hz | 369.9 of 375 per second | 99 % | 0.7 s |
| 333 Hz Full | 245 of 250 | 97 % | 1.0 s |
| 250 Hz | 187.4 of 187.5 | 100 % | 2.6 s |
| 150 Hz | 111.2 of 112.5 | 100 % | 2.3 s |
| 100 Hz Full | 74.7 of 75 | 99 % | 6.4 s |
| 50 Hz | 37.4 of 37.5 | 91 % | 9.7 s |

Measured for 20 seconds at each rate, 0.3 m from a transmitter of 100 mW. The times without channels are from one change each and vary by several seconds.

Hybrid and Wide switches, 8, 12 and 16 channels in the Full modes, Model Match and the other telemetry ratios are meant to work as on the ESP-01S. Not supported: the F and D rates (FLRC), Gemini, ELRS 3.x.

At 500 Hz there is time for a packet and a reply in the next slot only while packets arrive clearly. With a weak signal each reply costs the packet before it, and at a telemetry ratio of 1:2 the receiver
answers only every second time. Use 1:4 or higher at 500 Hz.

**Only one receiver with the same binding may have telemetry on.** Two of them answer at the same moment and garble each other's telemetry.

## Wiring

| Pin | Connect to |
|---|---|
| GPIO17 | RX of a flight controller UART: CRSF, 420000 baud, not inverted |
| GPIO16 | TX of the same UART, for telemetry |
| GPIO1 (TX0), GPIO3 (RX0) | the same output and input a second time. Most boards connect these pins to their USB plug, so a computer can listen, if the USB chip can do 420000 baud: the **CP2102** cannot |
| 5V, GND | supply from the flight controller, if the board has its own 3.3 V regulator. A bare module needs 3.3 V |

- The pins take **3.3 V only**.
- At power-on the chip prints a short text on GPIO1 at another speed. Use GPIO17 for the flight controller.
- On modules with PSRAM (ESP32-WROVER) GPIO16 and 17 are in use. Only the WROOM-32 has been tried.
- Telemetry from the flight controller can come in on either port, but connect only one flight controller.

The LED on GPIO2, if the board has one: steady with a link, slow blinking while searching, quick blinking while the web page is open.

## Flashing

With [PlatformIO](https://platformio.org/) and the board on USB:

```
cd firmware-classic
pio run -t upload --upload-port COM3
```

- The first build downloads ESP-IDF and takes several minutes.
- If the upload does not start, hold the BOOT button until it does.
- On Windows use the PlatformIO terminal, PowerShell or cmd, not Git Bash: Espressif's tools refuse to install from there.
- Do not build this and the ESP-01S firmware at the same time. PlatformIO keeps a different esptool for each in the same place, and one of the two builds then fails.

## Binding and web page

1. Without a binding the receiver opens its own Wi-Fi network at once: **ELRS RX ESP32**, password **expresslrs**.
2. Open **http://10.0.0.1**, type your binding phrase and press **Save**.
3. Press **Restart as receiver**.

The page opens again

- when no transmitter was found for 60 seconds after power-on. The time can be changed, or left empty;
- when the radio asks for it: ExpressLRS Lua script, **WiFi Connectivity**, **Enable Rx WiFi**. Not while armed;
- when the **BOOT button is held for a second** while there is no link.

Once the receiver has had a link, the page does not open by itself until the next power-on. After a crash it does not open by itself either. **While the page is open there is no link and no CRSF output.**
The settings are the same as on the ESP-01S: see [Web page](../README.md#web-page).

**Updating:** choose `firmware-classic/build/pio/build/esp32/firmware.bin` on the page. The new firmware goes into the unused half of the flash and is started only if all of it arrived undamaged; otherwise
the old one stays.

## Flight controller

Serial receiver, protocol CRSF, not inverted, telemetry on. **When packets stop, the channel frames stop too** and the link quality goes to 0 %: the flight controller has to start its failsafe. Set it up
there and test it without propellers. `python3 tools/crsf.py PORT` shows the channels on a computer. For boards with a CP2102 there is the bench build: `python3 tools/crsf.py PORT 60 --bench`.

## What was tested

| | How | Result |
|---|---|---|
| Receiver loop, all six rates | on a PC, with a made-up transmitter and noise | finds the link, follows it, answers on time, finds it again after 5 seconds without a signal, follows a change of the rate |
| Decoder | on a PC, packets in noise | decoded at a signal-to-noise ratio of -6 dB: 95 % (150 Hz), at -2 dB: 96 % (250 Hz), at +2 dB: 93 % (500 Hz) |
| Recording and filtering | on a board | 4294 recordings in 15 seconds, none late |
| Link, channels and replies, all six rates | on a board, transmitter on the same desk, 1:4 | see the table under [Supported modes](#supported-modes). The channels follow the sticks |
| Change of the packet rate while linked | on a board, through all six rates | the receiver follows by itself |
| Telemetry | on a board, made-up flight controller values | arrives at the radio and at its Bluetooth output |
| Web page, settings, update | on a board, through the serial port | all correct; damaged and foreign files are refused |
| Binding on the web page | on a board, over Wi-Fi | works. An update over Wi-Fi has not been tried |
| Return after a lost link | on a board, transmitter off for 10 seconds, once, at 150 Hz | link back about 3 seconds after the transmitter was on again |
| Failsafe: channel frames stop, link quality 0 % | only on a PC | **not checked at the output of a board** |
| CRSF on GPIO16 and 17, BOOT button, Enable Rx WiFi, range, hours of running | | **not tested** |

The signal strength in dBm is worked out from the noise of the antenna and may be several dB off.

## For development

- `pio run -e esp32_bench -t upload` builds the same receiver with text commands at 921600 baud on the USB port and CRSF on GPIO16 and 17 only. The commands are in [bench.h](main/targets/esp32/crsf/bench.h).
  `RUN 10` reports a link of 10 seconds, `LOG` its last events, `SPEED` the CPU cycles of the decoder's inner parts.
- `sh tests/run.sh` runs the PC tests. `python3 tests/classic_web_board.py PORT firmware.bin` tests the web page and an update on a board with the bench build. It overwrites the settings.
- [link.h](main/targets/esp32/crsf/link.h) is the receiver without any hardware, [receiver.h](main/targets/esp32/crsf/receiver.h) the chip's side of it, [web.h](main/targets/esp32/crsf/web.h) the web page,
  [stream.h](main/targets/esp32/stream.h) the recording, [long_lora.h](main/elrs/long_lora.h) the decoder and [long_fft.h](main/elrs/long_fft.h) its Fourier transform. CRSF, telemetry and the page itself come from [firmware-esp8266](../firmware-esp8266).

### Speed

What has to be done between two packets decides which rates work. The ESP32 has no vector instructions (only the ESP32-S3 does). Used instead:

- the chip's capture memory records by itself, while both cores filter: assembly for the multiply-accumulate unit;
- the Fourier transform does two steps in one, in assembly for the floating-point unit: 1116 cycles for 32 values and 5831 for 128, against 1972 and 10350 with esp-dsp;
- everything between two packets runs from RAM, not from the flash;
- before a reply core 1 filters the end of the recording alone, so that core 0 has the time to set up the transmitter (about 0.4 ms);
- a clear packet is accepted without its redundancy once the checksum fits.

Credits and license: see the [main page](../README.md#credits-and-license) and [NOTICE](NOTICE).
