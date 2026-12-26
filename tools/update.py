#!/usr/bin/env python3
"""New firmware for the ESP8266 receiver over its serial line: python3 tools/update.py PORT firmware.bin. Needs pyserial.
Only while the firmware on the board still takes commands: the ones before the web page, and esp01s_bench. After that the web page does it.
Works from the command mode and from the CRSF mode. The receiver restarts by itself; nothing to unplug.
Keep the power on until UPDATED appears: the last step copies the program inside the flash."""
import hashlib
import sys
import time

import serial


def open_port(name, baud):
    port = serial.Serial()
    port.port, port.baudrate, port.timeout, port.dtr, port.rts = name, baud, 0.05, False, False
    port.open()
    return port


def wait(port, words, seconds):
    data, end = b"", time.time() + seconds
    while time.time() < end:
        data += port.read(4096)
        for word in words:
            if word in data:
                return data
    return data


def main():
    name, image = sys.argv[1], open(sys.argv[2], "rb").read()
    if len(image) < 1024 or image[0] != 0xE9 or int.from_bytes(image[4:8], "little") >> 20 != 0x401:      # start address: in the ESP8266's instruction memory
        sys.exit("this is not a program for the ESP8266")
    port = open_port(name, 420000)
    for _ in range(20):                                       # leaves the CRSF mode, if it is on
        port.write(b"STOP\n" * 3)
        time.sleep(0.05)
    port.close()
    port = open_port(name, 921600)
    time.sleep(0.3)
    port.write(b"\n")
    port.reset_input_buffer()
    port.write(b"UPDATE %d %s\n" % (len(image), hashlib.md5(image).hexdigest().encode()))
    answer = wait(port, [b"blocks of 1024\n", b"ERR", b"bound |"], 5)
    if b"blocks of 1024" not in answer:
        sys.exit("no answer to UPDATE: " + answer.decode("latin1").strip()[-200:])
    for at in range(0, len(image), 1024):
        port.write(image[at:at + 1024])
        answer = wait(port, [b".", b"ERR"], 5)
        if b"." not in answer:
            sys.exit("stopped at %d: %s" % (at, answer.decode("latin1").strip()))
    if b"READY" not in answer:                                # it can come together with the last dot
        answer += wait(port, [b"READY", b"ERR"], 20)
    answer += wait(port, [b"\n"], 1)
    print("".join(c for c in answer.decode("latin1") if " " <= c <= "~" or c == "\n").strip())
    if b"READY" not in answer:
        if b"OK updated" not in answer:
            sys.exit("no READY after the restart")
        print("No READY: right for the firmware with the web page, which sends no text")
    print("UPDATED")


if __name__ == "__main__":
    main()
