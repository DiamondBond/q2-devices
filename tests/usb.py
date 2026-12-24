#!/usr/bin/env python3
"""The whole app against a USB keyboard made of software: a USB/IP device on the kernel's virtual host
(vhci-hcd), as root. tests/usb.py COMMAND… It uses the app's real paths in /tmp."""
import glob, os, socket, struct, subprocess, sys, threading, time

SOCK = '/tmp/q2-devices.keyboard'
KEYS = bytes.fromhex('05010906a101050719e029e715002501750195088102750895018101190029651500256575089506 8100c0')
MEDIA = bytes.fromhex('050c0901a1018503 1900 2a3c02 1500 263c02 7510 9501 8100c0')
DEVICE = bytes.fromhex('120100020000004009120100000100000001')


def interface(n, sub, proto, ep, desc):
    return (bytes([9, 4, n, 0, 1, 3, sub, proto, 0, 9, 0x21, 0x11, 1, 0, 1, 0x22]) + struct.pack('<H', len(desc))
            + bytes([7, 5, ep, 3, 8, 0, 4]))


BODY = interface(0, 1, 1, 0x81, KEYS) + interface(1, 0, 0, 0x82, MEDIA)
CONFIG = bytes([9, 2]) + struct.pack('<H', 9 + len(BODY)) + bytes([2, 1, 0, 0xa0, 50]) + BODY


class Keyboard(threading.Thread):
    def __init__(self, s):
        super().__init__(daemon=True)
        self.s, self.waiting, self.lock, self.protocol = s, {}, threading.Lock(), None

    def answer(self, seq, data=b'', status=0, n=None):
        self.s.sendall(struct.pack('>5I', 3, seq, 0, 0, 0) + struct.pack('>iiiii', status, len(data) if n is None else n, 0, 0, 0)
                       + bytes(8) + data)

    def read(self, n):
        b = b''
        while len(b) < n:
            c = self.s.recv(n - len(b))
            if not c:
                raise EOFError
            b += c
        return b

    def run(self):
        try:
            while True:
                h = self.read(48)
                cmd, seq, _, into, ep = struct.unpack('>5I', h[:20])
                if cmd == 2:
                    gone = struct.unpack('>I', h[20:24])[0]
                    with self.lock:
                        found = [e for e, q in self.waiting.items() if q == gone]
                        for e in found:
                            del self.waiting[e]
                        self.s.sendall(struct.pack('>5Ii', 4, seq, 0, 0, 0, -104 if found else 0) + bytes(24))
                    continue
                length, setup = struct.unpack('>I', h[24:28])[0], h[40:]
                if not into:
                    self.read(length)
                if ep:
                    with self.lock:
                        self.waiting[ep] = seq
                    continue
                kind, req, value, index, _ = struct.unpack('<BBHHH', setup)
                data = b''
                if req == 6:
                    data = {0x100: DEVICE, 0x200: CONFIG, 0x300: b'\4\3\t\4', 0x2200: [KEYS, MEDIA][index & 1]}.get(value & 0xff00)
                if req == 0x0b and kind == 0x21:
                    self.protocol = value
                with self.lock:
                    if data is None:
                        self.answer(seq, status=-32)
                    else:
                        self.answer(seq, data[:length] if into else b'', n=None if into else length)
        except (EOFError, OSError):
            pass

    def send(self, ep, data):
        for _ in range(200):
            with self.lock:
                if ep in self.waiting:
                    return self.answer(self.waiting.pop(ep), data)
            time.sleep(.02)
        raise SystemExit(f'FAILED: nothing reads endpoint {ep}')


def until(what, test):
    for _ in range(400):
        if test():
            return print('ok:', what)
        time.sleep(.02)
    raise SystemExit(f'FAILED: {what}')


def plug():
    ours, theirs = socket.socketpair()
    k = Keyboard(ours)
    k.start()
    with open('/sys/devices/platform/vhci_hcd.0/attach', 'w') as f:
        f.write(f'0 {theirs.fileno()} 65538 2')
    theirs.close()
    return k


if os.path.exists(SOCK):
    os.unlink(SOCK)
s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
s.bind(SOCK)
s.setblocking(False)
state = [None]


def down(*usages):
    try:
        while True:
            state[0] = bytes.fromhex(s.recv(100).decode()[2:])
    except BlockingIOError:
        pass
    return state[0] is not None and {i for i in range(256) if state[0][i // 8] >> i % 8 & 1} == set(usages)


app = subprocess.Popen(sys.argv[1:])
try:
    time.sleep(1)
    for turn in ('plugged in while running', 'plugged in again'):
        k = plug()
        until(turn, lambda: k.protocol == 1 and {1, 2} <= set(k.waiting))
        k.send(1, b'\2\0\4\0\0\0\0\0')
        until('Shift+A', lambda: down(0xe1, 4))
        k.send(2, b'\3\xcd\0')
        k.send(1, bytes(8))
        until('let go', lambda: down())
        k.send(1, b'\0\0\5\0\0\0\0\0')
        until('B', lambda: down(5))
        with open('/sys/devices/platform/vhci_hcd.0/detach', 'w') as f:
            f.write('0')
        until('unplugged: let go', lambda: down())
        time.sleep(1)
    app.terminate()
    assert app.wait(5) == 0
finally:
    if app.poll() is None:
        app.kill()
    os.unlink(SOCK)
