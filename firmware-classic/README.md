# ExpressLRS receiver on a classic ESP32

An ordinary ESP32 board (ESP32-WROOM-32, 4 MB of flash) as a two-way **ExpressLRS 2.4 GHz receiver, without a LoRa chip**: **CRSF** for a flight
controller, **telemetry** back to the radio, settings and firmware updates on a web page.

**[The main page](../README.md) tells how to build and use it**, together with the ESP-01S and the D1 mini: [schematics](../README.md#schematics), [flashing](../README.md#flashing-the-first-time), [binding](../README.md#binding),
[flight controller](../README.md#flight-controller-settings), [web page](../README.md#web-page), [updating](../README.md#updating). This page has only what is special about the ESP32.

> **Experimental, and newer than the ESP-01S receiver. Do not fly with it.**
> - Tested with a few boards and one ELRS 4.1 transmitter, on the same desk. **Not tested: range, a real flight controller, a flight, hours of running, an update over Wi-Fi, the BOOT button, Enable Rx WiFi, the output on GPIO17 and input on GPIO16.**
> - **Failsafe has only been tried on a PC, not at the output of a board.** Channel frames should stop and the link quality go to 0 %. Check it without propellers.
> - With telemetry on, as delivered, it transmits with about 100 mW. The [web page](../README.md#web-page) sets the power, from 10 to 130 mW. Harmonics and other unwanted emissions have not been measured. Following your local radio rules is up to you.
> - A receiver with a LoRa chip is better in every way.

This is the PlatformIO build. The same folder built with `idf.py` is still the original project's receiver, described in [README.upstream.md](../README.upstream.md).

## Supported modes

ELRS 4.x, 2.4 GHz, all LoRa packet rates. The receiver finds the rate by itself, also when you change it while the link is up. **Change the rate on the ground only:** the channels stop meanwhile.

| Packet rate in the radio | CRSF frames of packets sent, telemetry 1:4 | Radio's link quality, receiver to radio |
|---|---|---|
| 500 Hz | 369.9 of 375 per second | 99 % |
| 333 Hz Full | 245 of 250 | 97 % |
| 250 Hz | 187.4 of 187.5 | 100 % |
| 150 Hz | 111.2 of 112.5 | 100 % |
| 100 Hz Full | 74.7 of 75 | 99 % |
| 50 Hz | 37.4 of 37.5 | 91 % |

Measured 0.3 m from a transmitter of 100 mW. How long it takes to connect is on the [main page](../README.md#supported-modes).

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

The signal strength in dBm is worked out from the noise of the antenna and may be several dB off.

## For development

- `pio run -e esp32_bench -t upload` builds the same receiver with text commands at 921600 baud on the USB port and CRSF on GPIO16 and 17 only. The commands are in [bench.h](main/targets/esp32/crsf/bench.h).
  `RUN 10` reports a link of 10 seconds, `LOG` its last events (`LOGS pFZ` before it: only these kinds), `NOISE 68` the noise on every channel, `SPEED` the CPU cycles of the decoder's inner parts.
- `python3 tools/crsf.py PORT 60 --bench` shows the channels with the bench build, also over a CP2102.
- `sh tests/run.sh` runs the PC tests. There the decoder gets 93 to 96 % of the packets at a signal-to-noise ratio of -6 dB at 150 Hz, -2 dB at 250 Hz and +2 dB at 500 Hz. `python3 tests/classic_web_board.py PORT firmware.bin` tests the web page and an update on a board with the bench build. It overwrites the settings.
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
