#!/usr/bin/env python3
"""Tests the web page of the classic ESP32 receiver on a real board with the bench firmware (env esp32_bench), through its USB serial port.
Usage: classic_web_board.py PORT [firmware.bin]     With a file it also tests the update, which installs that file. Settings of the board are overwritten, the binding ends up removed."""
import json, re, sys, time
import serial

def restart():
    s.rts = True; time.sleep(.1); s.reset_input_buffer(); s.rts = False; return wait(b'READY', 5)

def wait(end, seconds):
    got = b''; stop = time.time() + seconds
    while time.time() < stop and not (end in got and got.endswith(b'\n')): got += s.read(4096)
    return got.decode('latin1')

def web(method, path, body=b'', page=True, more=''):
    head = f'{method} {path} HTTP/1.1\r\nHost: 10.0.0.1\r\nContent-Length: {len(body)}\r\n' + ('X-Page: 1\r\n' if page else '') + more + '\r\n'
    data = head.encode() + body; s.reset_input_buffer(); s.write(b'HTTP %d\n' % len(data)); s.timeout = 15
    for i in range(0, len(data), 120):
        if s.read(1) != b'.': sys.exit(f'FAILED  {path}: the board stopped at byte {i}')
        s.write(data[i:i + 120])
    got = b''
    while True:
        l = s.readline()
        if not re.fullmatch(rb'=\d+\n', l): sys.exit(f'FAILED  {path}: no answer, {l!r}')
        if l == b'=0\n': break
        got += s.read(int(l[1:]))
    s.timeout = .05; top, _, rest = got.partition(b'\r\n\r\n')
    if not top: return 0, '', ''
    if b'chunked' in top:
        out = b''
        while rest:
            size, _, rest = rest.partition(b'\r\n'); k = int(size, 16); out += rest[:k]; rest = rest[k + 2:]
            if not k: break
        rest = out
    return int(top.split()[1]), rest.decode(), top.decode()

def check(ok, text):
    global bad; bad += not ok; print('ok     ' if ok else 'FAILED ', text)

bad = 0; s = serial.Serial(); s.port = sys.argv[1]; s.baudrate = 921600; s.timeout = .05; s.dtr = s.rts = False; s.open(); FORM = 'Content-Type: application/x-www-form-urlencoded\r\n'
def config(): return json.loads(web('GET', '/config')[1])
def save(text): return web('POST', '/config', text.encode(), more=FORM)[:2]
def open_page(): restart(); s.write(b'WIFI\n'); wait(b'READY', 5); time.sleep(1.5)
restart(); s.write(b'BIND -\n'); wait(b'OK', 2); open_page()
c, text, _ = web('GET', '/'); check(c == 200 and '<title>ELRS receiver ESP32</title>' in text and '</html>' in text[-20:] or 'q.send(x)' in text, f'the page, {len(text)} bytes')
check(config()['bound'] is False, 'not bound at first')
c, _, top = web('GET', '/generate_204'); check(c == 302 and 'http://10.0.0.1/' in top, 'any other address leads to the page')
c, _, _ = web('POST', '/config', b'phrase=x&after=60', page=False); check(c == 403 and not config()['bound'], 'a form of another web page is refused')
c, text = save('phrase=test+phrase+%26+1&model=5&after=&tlm=0'); a = config()
check(c == 200 and a['bound'] and a['model'] == 5 and a['after'] == 60 and not a['tlm'], f'settings are kept, a new phrase turns the way back on: {text}')
import hashlib
check(a['uid'] == ','.join(map(str, hashlib.md5(b'-DMY_BINDING_PHRASE="test phrase & 1"').digest()[:6])), 'the UID is the one of ExpressLRS')
for wrong in ('model=64&after=60', 'model=x&after=60', 'model=&after=5', 'model=&after=70000'): check(save(wrong + '&phrase=&tlm=1')[0] == 400 and config() == a, f'refused: {wrong}')
save('phrase=1,2,3,4,5,6&model=&after=30&tlm=1'); a = config(); check(a['uid'] == '1,2,3,4,5,6' and a['model'] == -1 and a['after'] == 30 and a['tlm'], 'a UID in numbers')
c, _, _ = web('POST', '/home', b'ssid=&pass=', more=FORM); check(c == 200, 'no home network')
for k in range(25):
    c, text, _ = web('GET', '/networks')
    if c == 200: break
    time.sleep(.3)
check(c == 200 and isinstance(json.loads(text), list), f'networks around: {len(json.loads(text)) if c == 200 else 0}')
for name, data in (('random bytes', bytes(range(256)) * 300), ('a small file', b'\xe9' * 1000), ('nothing', b'')):
    c, text, _ = web('POST', '/update', data); check(c == 400 and text, f'an update with {name} is refused: {text}')
if len(sys.argv) > 2:
    f = open(sys.argv[2], 'rb').read(); broken = bytearray(f); broken[len(f) // 2] ^= 1
    c, text, _ = web('POST', '/update', bytes(broken)); check(c == 400 and text, f'an update with one wrong bit is refused: {text}')
    c, text, _ = web('POST', '/update', f); check(c == 200, f'an update of {len(f)} bytes: {text}'); text = wait(b'READY', 8); check('READY' in text, 'it starts')
    open_page(); check(config()['uid'] == '1,2,3,4,5,6', 'the settings are still there')
save('phrase=&model=&after=60&tlm=1'); c, _, _ = web('POST', '/reboot'); check(c == 200 and 'READY' in wait(b'READY', 5), 'restarts as a receiver')
s.write(b'BIND -\n'); wait(b'OK', 2); print('no errors' if not bad else f'{bad} errors'); sys.exit(bad > 0)
