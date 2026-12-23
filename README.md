# Devices

Bluetooth controllers and media remotes for [Q2 Pod](https://github.com/DiamondBond/q2-pod): an Xbox controller turns the Q2's wheel and presses its buttons, a remote plays, pauses and skips, and card games can read the whole controller.

A card app for the Shanling Q2, with no row of its own. It needs Q2 Pod 1.9.6 or later. Install it from Q2 Pod's App Store, or unzip `devices.zip` at the card's root (it holds one folder, `.devices`). A game that needs it brings it along: the App Store installs Devices with the game. Q2 Pod starts it when Bluetooth turns on and stops it when Bluetooth turns off.

## Devices

- **Xbox One S and Xbox Wireless controllers** over Bluetooth Classic.
- **Media remotes** that send Play/Pause, Next and Previous: Bluetooth Classic remotes, ring and steering-wheel buttons, and keyboards' media keys.
- **Other gamepads and joysticks** over Bluetooth Classic, read by the layout they describe.

Typing keyboards, and controllers that describe no gamepad or joystick, aren't read. Bluetooth LE devices can't work: the Q2's kernel has no uhid, the way in for them, so a controller that connects over LE only isn't read either.

## Pairing

1. Turn on Bluetooth in **System settings → Bluetooth**.
2. Put the device in pairing mode. On an Xbox controller, turn it on and hold the pair button on its top until the Xbox button flashes fast.
3. Choose it in the Bluetooth list.

The device then connects by itself each time it turns on while the Q2's Bluetooth is on. Unpair it from the same page to forget it.

## Controls

| Xbox controller | Does |
| --- | --- |
| D-pad up/down, left stick up/down | Turns the wheel; held, it keeps turning |
| A | Centre |
| B, View | Return |
| Y, Menu | Play/Pause |
| D-pad left/right, LB/RB, left stick left/right | Previous / Next |

Another gamepad works as an Xbox controller, its buttons 1 to 10 as A, B, X, Y, LB, RB, View, Menu, LS and RS, its hat as the D-pad and its first two axes as the left stick. `buttons`, below, changes its buttons.

| Remote | Does |
| --- | --- |
| Play/Pause, Play, Pause | Play/Pause |
| Next, Previous | Next, Previous |

A button held is the Q2's button held, so a long press does what it does on the Q2. A remote's volume keys do nothing: the Q2 changes the volume with its wheel, and has no volume key a program can press.

## A gamepad's buttons

To set up another gamepad, edit `.q2/apps/devices/buttons` on the card. If Q2 Pod hasn’t moved Devices yet, use `.devices/buttons`. Write one line per gamepad with its name as the Bluetooth list shows it, `=`, then the buttons in order, each one of `A B X Y LB RB View Menu Xbox LS RS Up Down Left Right`, or `-` for none. Buttons after the line's last word keep their places above. Devices reads the line when the gamepad connects, and an update leaves the file.

```
Bluetooth Gamepad=B A Y X LB RB - - View Menu LS RS Xbox
```

makes button 1 B, 2 A, 3 Y and 4 X, 7 and 8 nothing, and 13 the Xbox button, Return in a game.

## Limits

- One device at a time: a second that connects takes the first's place.
- Bluetooth Classic only (above).
- While Devices runs, the Q2's Bluetooth uses L2CAP's basic mode on every link (`disable_ertm` on), as an Xbox controller drops the link when it is offered the enhanced mode. Headphones and phones play as before, but a phone or car may lose AVRCP browsing; track info, play controls and audio are unaffected. Devices puts the setting back when it stops, and a restart of the Q2 does too.
- Only a device paired with the Q2 is read.
- Devices reads a remote's or another gamepad's buttons from the layout it describes when it pairs, as the Q2 keeps it. One paired before Devices was installed works too.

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

`make` builds `dist/devices.zip` with clang and ld.lld for the Q2 (mipsel, glibc 2.28), against the Q2 sysroot in `~/.cache/q2/sysroot` (`make SYSROOT=…`).

| Command | Does |
| --- | --- |
| `make` | Builds `dist/.devices/` and `dist/devices.zip`, the card app |
| `make check` | Builds `tests/check.c` for this computer and runs it under ASan and UBSan, and checks `run`'s syntax |
| `make clean` | Removes `build/` and `dist/` |

`q2-devices -v` prints each report and what it maps to; `-n` prints only and presses nothing.

The code is C11, formatted with clang-format (`.clang-format`). `src/crt-q2.c` is kept as it came.

## Credits

The Xbox decoder, the button mapping, the wheel finger and the game feed are Carbon-66's, written for Q2 Pod as q2pad.

## Licence

GPL-3.0-only. `src/crt-q2.c` is GPL-2.0-or-later, from q2-groovebox.
