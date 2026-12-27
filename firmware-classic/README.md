# ExpressLRS receiver on a classic ESP32

An ordinary ESP32 board (ESP32-WROOM-32, 4 MB of flash) as a two-way **ExpressLRS 2.4 GHz receiver, without a LoRa chip**: **CRSF** for a flight
controller, **telemetry** back to the radio, settings and firmware updates on a web page.

**[The main page](../README.md) tells how to build and use it**, together with the ESP-01S and the D1 mini: [schematics](../README.md#schematics), [flashing](../README.md#flashing-the-first-time), [binding](../README.md#binding),
[flight controller](../README.md#flight-controller-settings), [web page](../README.md#web-page), [updating](../README.md#updating). This page has only what is special about the ESP32.

> **Experimental, and newer than the ESP-01S receiver. Do not fly with it.**
> - Tested with two boards and one ELRS 4.1 transmitter, on the same desk. **Not tested: range, a real flight controller, failsafe, long runs, a flight.** See [What was tested](#what-was-tested).
> - With telemetry on, as delivered, it transmits with about 100 mW. The [web page](../README.md#web-page) sets the power, from 10 to 130 mW. Harmonics and other unwanted emissions have not been measured. Following your local radio rules is up to you.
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

Measured for 20 seconds at each rate, 0.3 m from a transmitter of 100 mW. The times without channels are from one change each and vary by several seconds, at 50 Hz up to 20.

Time to connect after a start, on the second board at the same place, telemetry 1:4:

| Packet rate | Starts | Usual (median) | Longest |
|---|---|---|---|
| 500 Hz | 11 | 1.0 s | 2.3 s |
| 333 Hz Full | 8 | 1.9 s | 2.9 s |
| 250 Hz | 8 | 1.6 s | 4.2 s |
| 150 Hz | 13 | 3.3 s | 7.1 s |
| 100 Hz Full | 8 | 5.5 s | 18.3 s |
| 50 Hz | 17 | 5.5 s | 8.7 s |

Hybrid and Wide switches, 8, 12 and 16 channels in the Full modes, Model Match and the other telemetry ratios are meant to work as on the ESP-01S.

At 500 Hz there is time for a packet and a reply in the next slot only while packets arrive clearly. With a weak signal each reply costs the packet before it, and at a telemetry ratio of 1:2 the receiver
answers only every second time. Use 1:4 or higher at 500 Hz.

## Pins

| Pin | Use |
|---|---|
| GPIO17 | CRSF out, 420000 baud, not inverted |
| GPIO16 | CRSF telemetry in |
| GPIO1 (TX0), GPIO3 (RX0) | the same output and input a second time. Most boards connect these pins to their USB plug, so a computer can listen, if the USB chip can do 420000 baud: the **CP2102** cannot |
| GPIO0 | BOOT button: held for a second while there is no link, it opens the web page |
| GPIO2 | LED, if the board has one: steady with a link, slow blinking while searching, quick blinking while the web page is open |

Telemetry from the flight controller can come in on either port, but connect only one flight controller. After a crash the web page does not open by itself.

## What was tested

| | How | Result |
|---|---|---|
| Receiver loop, all six rates | on a PC, with a made-up transmitter and noise | finds the link, follows it, answers on time, finds it again after 5 seconds without a signal, follows a change of the rate |
| Decoder | on a PC, packets in noise | decoded at a signal-to-noise ratio of -6 dB: 95 % (150 Hz), at -2 dB: 96 % (250 Hz), at +2 dB: 93 % (500 Hz) |
| Recording and filtering | on a board | 4294 recordings in 15 seconds, none late |
| Link, channels and replies, all six rates | on two boards, transmitter on the same desk, 1:4 | see the table under [Supported modes](#supported-modes). The channels follow the sticks |
| Change of the packet rate while linked | on two boards, through all six rates | the receiver follows by itself |
| Telemetry | on a board, made-up flight controller values | arrives at the radio and at its Bluetooth output |
| Telemetry power | on two boards, compared with their own Wi-Fi frames by an SDR receiver | 10, 14, 17, 20 and 21 dBm for 10, 25, 50, 100 and 130 mW, give or take 2 dB. Link quality at the radio 100 at 10, 100 and 130 mW (150 Hz, same desk) |
| Web page, settings, update | on two boards, through the serial port | all correct; damaged and foreign files are refused |
| Binding on the web page | on a board, over Wi-Fi | works. An update over Wi-Fi has not been tried |
| Return after a lost link | on a board, transmitter off for 10 seconds, once, at 150 Hz | link back about 3 seconds after the transmitter was on again |
| Failsafe: channel frames stop, link quality 0 % | only on a PC | **not checked at the output of a board** |
| CRSF on GPIO16 and 17, BOOT button, Enable Rx WiFi, range, hours of running | | **not tested** |

The signal strength in dBm is worked out from the noise of the antenna and may be several dB off.

## For development

- `pio run -e esp32_bench -t upload` builds the same receiver with text commands at 921600 baud on the USB port and CRSF on GPIO16 and 17 only. The commands are in [bench.h](main/targets/esp32/crsf/bench.h).
  `RUN 10` reports a link of 10 seconds, `LOG` its last events (`LOGS pFZ` before it: only these kinds), `SPEED` the CPU cycles of the decoder's inner parts.
- `python3 tools/crsf.py PORT 60 --bench` shows the channels with the bench build, also over a CP2102.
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
