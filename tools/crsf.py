#!/usr/bin/env python3
"""Shows the CRSF output of a receiver (420000 baud): python3 tools/crsf.py PORT [seconds]. Needs pyserial.
--stop: leave the ESP8266 receiver's CRSF mode afterwards, so that it takes commands again at 921600 baud."""
import sys
import time

import serial


def crc8(data):
    crc = 0
    for x in data:
        crc ^= x
        for _ in range(8):
            crc = (crc << 1 ^ 0xD5) & 255 if crc & 128 else crc << 1
    return crc


class Parser:
    """Frame borders from the length byte and the checksum; after a bad one the search goes on at the next byte."""

    def __init__(self):
        self.data, self.good, self.skipped = b"", 0, 0

    def feed(self, data):
        self.data += data
        while len(self.data) >= 2:
            size = self.data[1] + 2
            if self.data[0] != 0xC8 or not 4 <= size <= 64:
                self.data, self.skipped = self.data[1:], self.skipped + 1
                continue
            if len(self.data) < size:
                return
            frame = self.data[:size]
            if crc8(frame[2:-1]) != frame[-1]:
                self.data, self.skipped = self.data[1:], self.skipped + 1
                continue
            self.data, self.good = self.data[size:], self.good + 1
            yield frame[2], frame[3:-1]


def channels(contents):
    bits = int.from_bytes(contents, "little")
    return [bits >> 11 * i & 2047 for i in range(16)]


def us(value):
    return round((value - 992) * 5 / 8 + 1500)


def signed(x):
    return x - 256 if x > 127 else x


def main():
    args = [a for a in sys.argv[1:] if a != "--stop"]
    port = serial.Serial()
    port.port, port.baudrate, port.timeout, port.dtr, port.rts = args[0], 420000, 0.02, False, False
    port.open()
    seconds = float(args[1]) if len(args) > 1 else 1e9
    parser, start, shown, last = Parser(), time.time(), time.time(), None
    count, link, chan, low, high, gap = 0, None, None, [9999] * 16, [0] * 16, 0
    try:
        while time.time() - start < seconds:
            for kind, contents in parser.feed(port.read(4096 if port.in_waiting > 4096 else port.in_waiting or 1)):
                if kind == 0x16 and len(contents) == 22:
                    now, count, chan = time.time(), count + 1, channels(contents)
                    gap, last = max(gap, now - last) if last else 0, now
                    low, high = [min(a, b) for a, b in zip(low, chan)], [max(a, b) for a, b in zip(high, chan)]
                elif kind == 0x14 and len(contents) == 10:
                    link = contents
            now = time.time()
            if now - shown >= 1:
                text = " ".join(str(us(c)) for c in chan) if chan and count else "no channels"
                if link:
                    text += f" | lq {link[2]} rssi -{link[0]} rate {link[5]} power {link[6]}"
                print(f"{count / (now - shown):5.0f}/s {text}", flush=True)
                shown, count = now, 0
    except KeyboardInterrupt:
        pass
    print(f"frames good={parser.good} bytes skipped={parser.skipped} longest gap={gap * 1000:.0f} ms (as seen by this computer)")
    if high[0]:
        print("range:", " ".join(f"{us(a)}-{us(b)}" for a, b in zip(low, high)))
    if "--stop" in sys.argv:
        for _ in range(20):
            port.write(b"STOP\n" * 3)
            time.sleep(0.05)
    port.close()


if __name__ == "__main__":
    main()
