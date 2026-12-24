# Devices

Use a USB or Bluetooth keyboard, a 2.4 GHz keyboard receiver, a Bluetooth media remote or a controller with [Q2 Pod](https://github.com/DiamondBond/q2-pod). Navigate the player, type into search boxes or play a card game with the sticks and triggers.

Install **Devices** from **Library → App Store** on the Shanling Q2, or unzip `devices.zip` at the card's root (it holds one folder, `.devices`). The App Store also installs Devices with games that need it. Navigation needs Q2 Pod 1.9.6 or later. Typing needs **Q2 Pod 2.0.9 or later**.

Open **Library → Apps → Devices** to check connections and look up controls. On firmware with typing support, **Try Typing** opens a blank text field. Enter or Escape returns to the list. Devices discards the text.

## USB keyboards and receivers

1. Connect a keyboard or its paired 2.4 GHz receiver through a USB-C OTG adapter. Pair the keyboard with its receiver first if needed.
2. With Bluetooth off, open **Library → Apps → Devices** to start USB input. With Bluetooth on, Devices starts automatically.
3. Once **USB Keyboard** shows **Connected**, use Up and Down to scroll. You can leave the page and keep using the keyboard. If you switch Bluetooth off, reopen Devices to resume USB input.

The connection indicator shows that the Q2 has detected the keyboard or receiver. If a receiver appears connected but no keys work, check the keyboard's power and receiver pairing.

## Bluetooth

Devices reads Bluetooth Classic HID and Bluetooth LE HID over GATT. For LE it uses the Q2's BlueZ service to read the device's Report Map and subscribe to its input reports.

- **Keyboards** use the same controls as USB keyboards.
- **Media remotes**, including ring and steering-wheel buttons, can send playback and menu keys.
- **Controllers** include Xbox One S and Xbox Wireless, DualShock 4 and DualSense in their standard Bluetooth mode, and other gamepads and joysticks that describe their buttons and axes.

### Pairing

1. Turn on Bluetooth in **System settings → Wireless → Bluetooth**.
2. Put the device in pairing mode. On an Xbox controller, turn it on and hold the pair button on its top until the Xbox button flashes fast.
3. Choose **Scan now**, then select the device in the list and follow any pairing prompt. Devices adds an eight-second LE scan for devices advertising the HID service.

If the device doesn't reconnect when you turn it on, select it again in the Bluetooth list. Unpair it from the same page to forget it.

## Controls

| Keyboard | In menus | In a text field on Q2 Pod 2.0.9 or later |
| --- | --- | --- |
| Up / Down or Page Up / Page Down | Turn the wheel | Go to the beginning / end |
| Left / Right | Previous / Next | Move the cursor |
| Enter | Centre | Done |
| Escape | Return | Cancel |
| Backspace | Return | Delete backwards |
| Space | Play/Pause | Type a space |
| Home / End | | Go to the beginning / end |

Open the on-screen keyboard to type. Devices uses a US layout for printable ASCII, with Shift, Caps Lock and keypad digits. Holding a character, Backspace or a cursor key repeats it. Ctrl, Alt and system-key shortcuts are ignored.

| Xbox controller | Does |
| --- | --- |
| D-pad up/down, left stick up/down | Turns the wheel; held, it keeps turning |
| A | Centre |
| B, View | Return |
| Y, Menu | Play/Pause |
| D-pad left/right, LB/RB, left stick left/right | Previous / Next |

On DualShock 4 and DualSense, Cross is A, Circle is B, Square is X and Triangle is Y. L1 and R1 are LB and RB. Share or Create acts as View, Options as Menu and PS as the Xbox button.

Other gamepads default to buttons 1 to 10 as A, B, X, Y, LB, RB, View, Menu, LS and RS. Devices reads four-way and eight-way hats or separate D-pad directions, and takes the first two axes as the left stick. The `buttons` file below can override these defaults, including the Sony layouts.

| Remote | Does |
| --- | --- |
| Play/Pause, Play, Pause | Play/Pause |
| Next, Previous | Next, Previous |
| Menu Select, Menu Escape or Back | Centre, Return |
| Menu Up / Down, Left / Right | Wheel, Previous / Next |

A button held is the Q2's button held, so a long press does what it does on the Q2. A remote's volume keys do nothing: the Q2 changes the volume with its wheel, and has no volume key a program can press.

## A gamepad's buttons

To set up another gamepad, edit `.q2/apps/devices/buttons` on the card. If Q2 Pod hasn’t moved Devices yet, use `.devices/buttons`. Write one line per gamepad with its name as the Bluetooth list shows it, `=`, then the buttons in order, each one of `A B X Y LB RB View Menu Xbox LS RS Up Down Left Right`, or `-` for none. Buttons after the line's last word keep their places above. Devices reads the line when the gamepad connects, and an update leaves the file.

```
Bluetooth Gamepad=B A Y X LB RB - - View Menu LS RS Xbox
```

makes button 1 B, 2 A, 3 Y and 4 X, 7 and 8 nothing, and 13 the Xbox button, Return in a game.

## Limits

- One USB keyboard or receiver and one Bluetooth input device can work together. Disconnect the current device before switching to another of the same type.
- USB support is for standard HID keyboards and keyboard receivers, including their media keys. A receiver that needs proprietary software on the host may not work.
- LE input needs a paired, bonded and connected device with a readable HID Report Map and input Report References. Devices uses the Q2's own pairing and connection controls.
- While Devices runs, the Q2's Bluetooth uses L2CAP's basic mode on every link (`disable_ertm` on), as an Xbox controller drops the link when it is offered the enhanced mode. Headphones and phones play as before, but a phone or car may lose AVRCP browsing; track info, play controls and audio are unaffected. Devices puts the setting back when it stops, and a restart of the Q2 does too.
- Only Bluetooth devices paired with the Q2 are read.
- A device paired before Devices was installed works too. Classic uses the layout saved when it paired.

## For game authors

A card game reads the controller itself by binding a datagram socket at `/tmp/q2-devices.pad`. While it does, Devices presses none of the Q2's controls except the Xbox button, which is Return (held, it leaves the game, as Return's hold does), and sends each controller report as one line:

```
p BUTTONS LX LY RX RY LT RT
```

- `BUTTONS`, in hex: A 1, B 2, X 4, Y 8, LB 10, RB 20, View 40, Menu 80, Xbox 100, LS 200, RS 400, D-pad up 800, down 1000, left 2000, right 4000.
- `LX LY RX RY`: the sticks, -32768 to 32767 from centre, x rising to the right and y rising down.
- `LT RT`: the triggers, 0 to 1023.
- A disconnect sends `p 0 0 0 0 0 0 0`.
- Another gamepad's line has its buttons as above, its hat as the D-pad, its X, Y, Z, Rx, Ry and Rz axes, in the order its layout lists them, as `LX LY RX RY LT RT`, and Brake and Accelerator as `LT` and `RT`.

Once the socket is closed (the game ended), Devices drives the Q2 again. A remote is not sent to the game: its keys stay the Q2's.

A game's own input never reaches Q2 Pod, so while a game reads the controller, Devices touches `/tmp/q2-addon.seen` at most every 2 seconds; Q2 Pod takes a new time on it as input, and doesn't end the game as idle.

Put `needs=devices` in the game's `q2app`: the App Store then installs Devices with the game. Devices runs while Bluetooth is on, whether a game is running or not.

## Building

`make` builds `dist/devices.zip` with clang and ld.lld for the Q2 (mipsel, glibc 2.28), against the Q2 sysroot in `~/.cache/q2/sysroot` (`make SYSROOT=…`). Install pkg-config and the GLib development headers for `gio-2.0`. The app loads the Q2's own GIO library at runtime. Classic still works if that library is absent.

| Command | Does |
| --- | --- |
| `make` | Builds `dist/.devices/` and `dist/devices.zip`, the card app |
| `make check` | Builds `tests/check.c` for this computer and runs it under ASan and UBSan, and checks `run`'s syntax |
| `make check-le` | Runs the LE client against a simulated BlueZ service on a private bus. Requires `dbus-run-session` and Python 3 with PyGObject |
| `make clean` | Removes `build/` and `dist/` |

`q2-devices -v` prints controller reports and their mappings. Keyboard reports and typed text stay out of the log. `-n` prints Bluetooth mappings without sending input or claiming USB interfaces.

The code is C11, formatted with clang-format (`.clang-format`). `src/crt-q2.c` is kept as it came.

## Credits

The Xbox decoder, the button mapping, the wheel finger and the game feed are Carbon-66's, written for Q2 Pod as q2pad.

The USB keyboard driver and receiver tests are adapted from [Lampson's keyboard contribution](https://github.com/DiamondBond/q2-devices/pull/1).

## Licence

GPL-3.0-only. `src/crt-q2.c` is GPL-2.0-or-later, from q2-groovebox.
