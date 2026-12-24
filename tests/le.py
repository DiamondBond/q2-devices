"""Private bus fixture for the app's BlueZ client. Run under dbus-run-session."""
import os
import socket
import struct
import subprocess
import sys
import tempfile
import time

from gi.repository import Gio, GLib

V = GLib.Variant
BLUEZ = 'org.bluez'
OM = 'org.freedesktop.DBus.ObjectManager'
PROP = 'org.freedesktop.DBus.Properties'
ADAPTER, DEV, SVC, CHAR, DESC = ['org.bluez.' + s + '1' for s in
                                  ['Adapter', 'Device', 'GattService', 'GattCharacteristic', 'GattDescriptor']]
adapter = '/org/bluez/hci0'
device = adapter + '/dev_11_22_33_44_55_66'
service = device + '/service0001'
report_map = service + '/char0002'
report = service + '/char0003'
other = service + '/char0006'
broken = service + '/char0008'
# Two report IDs. Number 5 is a Consumer Control array. ID 6 is an output.
layout = bytes.fromhex('05 0c 09 01 a1 01 85 05 15 00 26 ff 03 19 00 2a ff 03 75 10 95 01 81 00 85 06 91 00 c0')


def uuid(short):
    return V('s', '0000' + short + '-0000-1000-8000-00805f9b34fb')


# Children first to make any dependence on ObjectManager order visible.
props = dict(Paired=V('b', True), Bonded=V('b', False), Connected=V('b', True),
             ServicesResolved=V('b', True), Blocked=V('b', False), Address=V('s', '11:22:33:44:55:66'))
objects = {
    broken + '/desc0009': {DESC: dict(UUID=uuid('2908'), Characteristic=V('o', broken))},
    report + '/desc0004': {DESC: dict(UUID=uuid('2908'), Characteristic=V('o', report))},
    other + '/desc0007': {DESC: dict(UUID=uuid('2908'), Characteristic=V('o', other))},
    broken: {CHAR: dict(UUID=uuid('2a4d'), Service=V('o', service))},
    report: {CHAR: dict(UUID=uuid('2a4d'), Service=V('o', service))},
    other: {CHAR: dict(UUID=uuid('2a4d'), Service=V('o', service))},
    report_map: {CHAR: dict(UUID=uuid('2a4b'), Service=V('o', service))},
    service: {SVC: dict(UUID=uuid('1812'), Device=V('o', device))},
    device: {DEV: props},
    adapter: {ADAPTER: dict(Discovering=V('b', False))},
}

methods = {
    OM: [('GetManagedObjects', '', 'a{oa{sa{sv}}}')],
    ADAPTER: [('SetDiscoveryFilter', 'a{sv}', ''), ('StartDiscovery', '', ''), ('StopDiscovery', '', '')],
    CHAR: [('ReadValue', 'a{sv}', 'ay'), ('StartNotify', '', ''), ('StopNotify', '', '')],
    DESC: [('ReadValue', 'a{sv}', 'ay')],
}
calls = []
delayed = []


def handle(bus, sender, path, iface, method, args, invocation):
    calls.append((path, method, args.unpack()))
    if method == 'GetManagedObjects':
        invocation.return_value(V('(a{oa{sa{sv}}})', (objects,)))
    elif method == 'ReadValue':
        if path.startswith(broken + '/'):
            invocation.return_dbus_error('org.bluez.Error.Failed', 'unreadable descriptor')
            return
        if path == report_map and delay:
            delayed.append(invocation)
            return
        value = layout if path == report_map else (b'\x05\x01' if path.startswith(report + '/') else b'\x06\x02')
        invocation.return_value(V('(ay)', (value,)))
    else:
        invocation.return_value(V('()', ()))


def register(path, iface):
    xml = '<node><interface name="' + iface + '">'
    for name, inp, out in methods[iface]:
        xml += '<method name="' + name + '">'
        for arg, direction in [(inp, 'in'), (out, 'out')]:
            if arg:
                xml += f'<arg type="{arg}" direction="{direction}"/>'
        xml += '</method>'
    info = Gio.DBusNodeInfo.new_for_xml(xml + '</interface></node>')
    bus.register_object(path, info.interfaces[0], handle, None, None)


def changed(path, iface, **values):
    if iface != CHAR:
        objects[path][iface].update(values)
    bus.emit_signal(None, path, PROP, 'PropertiesChanged', V('(sa{sv}as)', (iface, values, [])))


def count(method):
    return sum(m == method for _, m, _ in calls)


def wait(condition, timeout=4):
    end = time.monotonic() + timeout
    while not condition():
        assert child.poll() is None, child.returncode
        assert time.monotonic() < end, (calls, events)
        while GLib.MainContext.default().iteration(False):
            pass
        try:
            raw = os.read(child.stdout.fileno(), 1024)
            for _, _, kind, key, pressed in struct.iter_unpack('<IIHHi', raw):
                if kind == 1:
                    events.append((key, pressed))
        except BlockingIOError:
            pass
        time.sleep(.005)


bus = Gio.bus_get_sync(Gio.BusType.SESSION)
bus.call_sync('org.freedesktop.DBus', '/org/freedesktop/DBus', 'org.freedesktop.DBus', 'RequestName',
              V('(su)', (BLUEZ, 4)), None, 0, 1000, None)
register('/', OM)
for path, ifaces in objects.items():
    for iface in ifaces:
        if iface in methods:
            register(path, iface)
delay = False
events = []
env = dict(os.environ, DBUS_SYSTEM_BUS_ADDRESS=os.environ['DBUS_SESSION_BUS_ADDRESS'], G_DEBUG='fatal-criticals')
work = tempfile.TemporaryDirectory()
command = [os.path.abspath(a) if a.startswith('./') else a for a in sys.argv[1:]]
child = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, cwd=work.name, env=env)
os.set_blocking(child.stdout.fileno(), False)
try:
    wait(lambda: count('GetManagedObjects') == 1)
    changed(adapter, ADAPTER, Discovering=V('b', True))
    wait(lambda: count('StartDiscovery'))
    assert not count('ReadValue')
    assert next(a[0] for _, m, a in calls if m == 'SetDiscoveryFilter') == {
        'Transport': 'le', 'UUIDs': [uuid('1812').unpack()], 'DuplicateData': False}
    changed(device, DEV, Bonded=V('b', True))
    wait(lambda: count('StartNotify') == 1 and count('ReadValue') == 4)
    assert all(p == report for p, m, _ in calls if m == 'StartNotify')
    changed(other, CHAR, Value=V('ay', b'\xb5\0'))
    changed(report, CHAR, Value=V('ay', b'\xb5'))
    changed(report, CHAR, Value=V('ay', b'\xcd\0'))
    wait(lambda: events)
    assert events == [(108, 1)]
    changed(device, DEV, Connected=V('b', False))
    changed(report, CHAR, Value=V('ay', b'\xb5\0'))
    wait(lambda: len(events) == 2 and count('StopNotify'))
    assert events == [(108, 1), (108, 0)]
    delay = True
    changed(device, DEV, Connected=V('b', True))
    wait(lambda: delayed)
    changed(device, DEV, Paired=V('b', False))
    delayed[0].return_value(V('(ay)', (layout,)))
    delay = False
    changed(device, DEV, Paired=V('b', True))
    wait(lambda: count('StartNotify') >= 2)
    changed(report, CHAR, Value=V('ay', b'\xb6\0'))
    wait(lambda: len(events) >= 3)
    changed(device, DEV, Blocked=V('b', True))
    wait(lambda: len(events) >= 4)
    assert events[2:] == [(165, 1), (165, 0)]
    # A keyboard on the same input characteristic after a fresh service discovery.
    layout = bytes.fromhex('05 01 09 06 a1 01 85 05 05 07 19 e0 29 e7 15 00 25 01 75 01 95 08 81 02 '
                           '95 01 75 08 81 01 95 06 26 ff 00 19 00 2a ff 00 81 00 c0')
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as edit:
        edit.bind(os.path.join(work.name, 'typing.sock'))
        edit.settimeout(2)
        changed(device, DEV, Blocked=V('b', False))
        wait(lambda: count('StartNotify') == 3 and count('ReadValue') == 13)
        for shift, key in [(2, 0x14), (0, 0x1f), (0, 0x2c), (2, 0x13), (0, 0x12), (0, 7)]:
            changed(report, CHAR, Value=V('ay', bytes([shift, 0, key]) + bytes(5)))
            changed(report, CHAR, Value=V('ay', bytes(8)))
        assert b''.join(edit.recv(2) for _ in range(6)) == b'Q2 Pod'
    changed(report, CHAR, Notifying=V('b', False))
    wait(lambda: count('StopNotify') == 3)
    changed(device, DEV, Connected=V('b', False))
    wait(lambda: count('StopDiscovery'), 10)
    # A new inventory during the same underlying scan must not start another discovery.
    before = count('GetManagedObjects')
    changed(device, DEV, Paired=V('b', False))
    wait(lambda: count('GetManagedObjects') > before)
    assert count('StartDiscovery') == 1 and count('StartNotify') == 3 and len(events) == 4
    print('LE scan, report references, media keys, typing, disconnect and unpair passed')
finally:
    child.stdin.close()
    work.cleanup()
    if child.wait(timeout=4):
        raise RuntimeError(child.returncode)
