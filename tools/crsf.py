#!/usr/bin/env python3
"""Shows the CRSF output of a receiver (420000 baud): python3 tools/crsf.py PORT [seconds]. Needs pyserial.
--bench: (only the esp32_bench firmware) 921600 baud, for USB chips that cannot do 420000, such as the CP2102. Needs the seconds.
--telemetry: play a flight controller too, with made-up battery, GPS, attitude, height and flight mode values that change slowly.
--stop: (only the esp01s_bench firmware) leave the ESP8266 receiver's CRSF mode afterwards, so that it takes commands again at 921600 baud."""
import struct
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


def frame(kind, contents):
    body = bytes([kind]) + contents
    return bytes([0xC8, len(body) + 1]) + body + bytes([crc8(body)])


def telemetry(step):
    """The next made-up frame. Position 10 N 20 E, nothing real."""
    t = step // 5
    volts, amps, used, left = 160 - t // 5 % 40, 50 + t % 20, t % 5000, 99 - t // 5 % 90
    return [
        lambda: frame(0x08, struct.pack(">HH", volts, amps) + used.to_bytes(3, "big") + bytes([left])),
        lambda: frame(0x02, struct.pack(">iiHHHB", 100000000 + t, 200000000 + t, 100 + t % 50, t * 100 % 36000, 1000 + t % 100, 7 + t // 10 % 10)),
        lambda: frame(0x1E, struct.pack(">hhh", t * 100 % 3000, -(t * 50 % 3000), t * 200 % 31000)),
        lambda: frame(0x09, struct.pack(">H", 10000 + t % 1000)),
        lambda: frame(0x21, [b"ANGL", b"HOR", b"ACRO"][t // 50 % 3] + b"\0"),
    ][step % 5]()


def signed(x):
    return x - 256 if x > 127 else x


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    port = serial.Serial()
    port.port, port.baudrate, port.timeout, port.dtr, port.rts = args[0], 921600 if "--bench" in sys.argv else 420000, 0.02, False, False
    port.open()
    seconds = float(args[1]) if len(args) > 1 else 1e9
    if "--bench" in sys.argv:
        port.write(b"\nCRSF %d\n" % seconds)
    parser, start, shown, last = Parser(), time.time(), time.time(), None
    send, step, next_send = "--telemetry" in sys.argv, 0, time.time()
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
            if send and now >= next_send:
                port.write(telemetry(step))
                step, next_send = step + 1, max(next_send + 0.02, now)          # 50 frames per second, 10 of each kind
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
