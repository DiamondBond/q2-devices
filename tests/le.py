#!/usr/bin/env python3
"""The whole app against a stand-in for bluetoothd: an LE keyboard on a private D-Bus, its keys read
back from the socket an app binds. tests/le.py COMMAND… (the app, or qemu and the app); needs
dbus-daemon and python's dbus-next. It uses the app's real paths in /tmp, so not on a running Q2."""
import asyncio, os, socket, subprocess, sys, tempfile
from dbus_next import Message, MessageType, Variant as V
from dbus_next.aio import MessageBus

DEV = '/org/bluez/hci0/dev_AA_BB_CC_DD_EE_FF'
MOUSE = '/org/bluez/hci0/dev_11_22_33_44_55_66'
SOCK = '/tmp/q2-devices.keyboard'
TAIL = '-0000-1000-8000-00805f9b34fb'
# report 1 the keys, report 2 media
MAP = bytes.fromhex('05010906a101 8501 050719e029e71500250175019508 8102 7508950181 01 1900 2965 1500 2565 7508 9506 8100 c0'
                    '050c0901a101 8502 1500 26ff03 1900 2aff03 7510 9501 8100 c0')
SVC, CHAR, DESC = (f'org.bluez.Gatt{x}1' for x in ('Service', 'Characteristic', 'Descriptor'))


def char(n, uuid, notify=False):
    return {CHAR: {'UUID': V('s', uuid + TAIL), 'Service': V('o', DEV + '/s1'),
                   'Flags': V('as', ['read', 'notify'] if notify else ['read'])}}


class Bluez:
    def __init__(self):
        self.up, self.notify, self.reads, self.fail = True, set(), 0, 0

    def objects(self):
        def device(up, icon):
            return {'org.bluez.Device1': {
                'Address': V('s', 'AA:BB:CC:DD:EE:FF'), 'AddressType': V('s', 'random'), 'Icon': V('s', icon),
                'Paired': V('b', True), 'Connected': V('b', up), 'ServicesResolved': V('b', up),
                'UUIDs': V('as', ['00001800' + TAIL, '00001812' + TAIL])}}
        o = {}
        if self.up:  # descriptors first: the real reply is in no order
            o[DEV + '/s1/c2/d1'] = {DESC: {'UUID': V('s', '00002902' + TAIL)}}
            o[DEV + '/s1/c2/d2'] = {DESC: {'UUID': V('s', '00002908' + TAIL)}}
            o[DEV + '/s1/c3/d2'] = {DESC: {'UUID': V('s', '00002908' + TAIL)}}
            o[DEV + '/s1/c4/d2'] = {DESC: {'UUID': V('s', '00002908' + TAIL)}}
            o[DEV + '/s1/c1'] = char(1, '00002a4b')
            o[DEV + '/s1/c2'] = char(2, '00002a4d', True)
            o[DEV + '/s1/c3'] = char(3, '00002a4d', True)
            o[DEV + '/s1/c4'] = char(4, '00002a4d')  # the lights: an output report
            o[DEV + '/s1'] = {SVC: {'UUID': V('s', '00001812' + TAIL)}}
            o[DEV + '/s0'] = {SVC: {'UUID': V('s', '0000180f' + TAIL)}}
        o[MOUSE] = device(True, 'input-mouse')
        o[DEV] = device(self.up, 'input-keyboard')
        return o

    def handle(self, m):
        if m.message_type != MessageType.METHOD_CALL:
            return None
        if m.member == 'GetManagedObjects':
            return Message.new_method_return(m, 'a{oa{sa{sv}}}', [self.objects()])
        if m.member == 'ReadValue':
            self.reads += 1
            if self.fail:
                self.fail -= 1
                return Message.new_error(m, 'org.bluez.Error.Failed', 'not now')
            v = {'/c1': MAP, '2/d2': b'\1\1', '3/d2': b'\2\1'}
            return Message.new_method_return(m, 'ay', [next(b for k, b in v.items() if m.path.endswith(k))])
        if m.member == 'StartNotify':
            self.notify.add(m.path)
        if m.member == 'StopNotify':
            self.notify.discard(m.path)
        if m.member in ('StartNotify', 'StopNotify'):
            return Message.new_method_return(m)
        return None


async def until(what, test, s=10):
    for _ in range(int(s * 50)):
        if test():
            return print('ok:', what)
        await asyncio.sleep(.02)
    raise SystemExit(f'FAILED: {what}')


async def main(command):
    d = tempfile.mkdtemp()
    conf = f'{d}/bus.conf'
    with open(conf, 'w') as f:
        f.write(f'<busconfig><type>system</type><listen>unix:path={d}/bus</listen><auth>EXTERNAL</auth>'
                '<policy context="default"><allow user="*"/><allow own="*"/><allow send_type="method_call"/>'
                '<allow send_destination="*"/><allow eavesdrop="true"/></policy></busconfig>')
    daemon = subprocess.Popen(['dbus-daemon', '--config-file', conf, '--nofork'])
    address = f'unix:path={d}/bus'
    app = None
    try:
        while not os.path.exists(f'{d}/bus'):
            await asyncio.sleep(.02)
        z, bus = Bluez(), await MessageBus(bus_address=address).connect()
        bus.add_message_handler(z.handle)
        other = await MessageBus(bus_address=address).connect()
        if os.path.exists(SOCK):
            os.unlink(SOCK)
        s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        s.bind(SOCK)
        s.setblocking(False)
        got = []

        def last():
            try:
                while True:
                    got.append(s.recv(100))
            except BlockingIOError:
                pass
            return bytes.fromhex(got[-1].decode()[2:]) if got else b''

        def down(*usages):
            k = last()
            return len(k) == 32 and {i for i in range(256) if k[i // 8] >> i % 8 & 1} == set(usages)

        async def changed(frm, path, iface, **props):
            await frm.send(Message(message_type=MessageType.SIGNAL, path=path, member='PropertiesChanged',
                                   interface='org.freedesktop.DBus.Properties', signature='sa{sv}as',
                                   destination=None if frm is bus else app_name,
                                   body=[iface, props, []]))

        def key(frm, c, data):
            return changed(frm, f'{DEV}/s1/{c}', CHAR, Value=V('ay', data))

        env = dict(os.environ, DBUS_SYSTEM_BUS_ADDRESS=address)
        app = subprocess.Popen(command, env=env)
        await asyncio.sleep(.5)  # before bluetoothd is there
        before = set((await other.call(names())).body[0])
        z.fail = 1  # and the first read fails
        await bus.request_name('org.bluez')
        await until('both input reports asked for, after a failed read',
                    lambda: z.notify == {DEV + '/s1/c2', DEV + '/s1/c3'}, 15)
        app_name = next(iter(before - {bus.unique_name, other.unique_name, 'org.freedesktop.DBus'}))
        await key(bus, 'c2', b'\2\0\4\0\0\0\0\0')
        await until('Shift+A', lambda: down(0xe1, 4))
        n = len(got)
        await asyncio.sleep(1.2)
        last()
        assert len(got) - n >= 2, 'a held key is sent again'
        await key(bus, 'c3', b'\xcd\0')
        await key(bus, 'c2', bytes(8))
        await until('let go', lambda: down())
        await key(other, 'c2', b'\0\0\5\0\0\0\0\0')
        await asyncio.sleep(.3)
        assert down(), "another program's signal was taken as the keyboard's"
        await key(bus, 'c2', b'\0\0\6\0\0\0\0\0')
        await until('C', lambda: down(6))
        z.up = False
        z.notify.clear()
        await changed(bus, DEV, 'org.bluez.Device1', Connected=V('b', False))
        await until('a disconnect lets go', lambda: down())
        reads = z.reads
        await asyncio.sleep(.6)
        assert z.reads == reads, 'an absent keyboard was read'
        z.up = True
        await changed(bus, DEV, 'org.bluez.Device1', Connected=V('b', True))
        await changed(bus, DEV, 'org.bluez.Device1', ServicesResolved=V('b', True))
        await until('read again when it is back', lambda: len(z.notify) == 2)
        await key(bus, 'c2', b'\0\0\7\0\0\0\0\0')
        await until('D', lambda: down(7))
        app.terminate()
        await until('stopping lets go and stops the reports', lambda: down() and not z.notify)
        assert app.wait(5) == 0
    finally:
        if app and app.poll() is None:
            app.kill()
        daemon.terminate()
        if os.path.exists(SOCK):
            os.unlink(SOCK)


def names():
    return Message(destination='org.freedesktop.DBus', path='/org/freedesktop/DBus',
                   interface='org.freedesktop.DBus', member='ListNames')


asyncio.run(main(sys.argv[1:]))
