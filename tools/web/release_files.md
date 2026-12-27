### Files

The easiest way to flash is [from the browser](https://romanlut.github.io/esp32-s3-elrs-receiver/). It flashes the latest release.

| Board | Update on the web page of the receiver | First flashing with esptool |
|---|---|---|
| ESP-01S | `esp01s-*.bin` | the same file at `0x0` |
| D1 mini | `d1mini-*.bin` | the same file at `0x0` |
| ESP32-WROOM-32 | `esp32-*.bin`, not the one with `-full` | `esp32-*-full.bin` at `0x0`. It erases the settings |

Do not mix up the files for ESP-01S and D1 mini: the receiver cannot tell them apart. `web-flasher-*.zip` is the page for flashing from the browser.

Licensed under GPL-3.0. The sources are in this release.
