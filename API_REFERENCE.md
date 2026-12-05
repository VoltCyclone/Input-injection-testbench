# Mouse Bridge Device API Reference

> Consolidated protocol documentation for KMBox B+, Ferrum One, and MAKCU
> mouse bridge devices. Compiled from official sources and device testing.

---

## Device Overview

| | KMBox B+ | Ferrum One | MAKCU |
|---|---|---|---|
| **Default baud** | 2,000,000 | 115,200 (Legacy API) | 115,200 |
| **Baud range** | Fixed | up to 3,000,000 via `km.baud()` | V4: 115,200 or 4,000,000 only |
| **Protocol** | ASCII | ASCII (KMBox-compatible) | ASCII + MAK_API binary (V4), V2 binary (V3.x) |
| **`km.version()`** | `kmbox: ...` | `kmbox: Ferrum` (Software API), `kmbox: 2.0.0 Aug 31 2020 21:49:51` (Legacy API) | `km.MAKCU` |
| **Max poll rate** | 1 kHz | 8 kHz | Varies (bInterval) |
| **Pass-through** | `km.transform()` | not listed | `km.bypass()` |
| **Bézier curves** | No | No | Yes |
| **Absolute move** | No | No | Yes (`km.moveto`) |
| **Button locking** | No | Yes (`km.lock_m*`, `km.catch_xy`) | Yes |
| **Axis streaming** | No | Callbacks (`km.buttons`, `km.axes`, `km.keys`) | Yes |
| **Raw HID frame** | No | No | Yes (`km.mo`) |

**Ferrum One** accepts the KMBox text commands. A direct serial connection
to the board is the Ferrum **Legacy API** (no command echo, 115,200 baud at
power-up). The **Software API** is a virtual COM port provided by the Ferrum
Windows app; it echoes commands and ends replies with `>>> `. See section 3.

---

## 1. ASCII Protocol (All Devices)

### Transport

- **Serial**: 8N1, no flow control
- **TX** (host → device): `km.command(args)\r\n`. Ferrum accepts any mix
  of `\r`/`\n` and recommends `\n` or `\r\n`; the MAKCU spec asks for
  "a line ending" and the MAKCU Python library sends `\r\n`. This tool
  sends `\r\n` to every device.
- **RX** (device → host): `[<echo>\r\n] [<result>\r\n] >>> `

The reply ends with the four bytes `>>> ` and **no line terminator**. The
next reply's first line follows the space directly, so a line reader sees
`>>> ERR` or `>>> km.move(1,1)`. Parse the prompt at the start of a line as
soon as its four bytes arrive and strip it before looking at the rest.

| Device / mode | Setter (e.g. `km.move`) | Query (e.g. `km.version()`) | Error |
|---|---|---|---|
| MAKCU, echo off (V4.039+ default) | nothing | `<result>\r\n>>> ` | `ERR\r\n>>> ` |
| MAKCU, echo on | `<cmd>\r\n>>> ` | `<cmd>\r\n<result>\r\n>>> ` | `<cmd>\r\nERR\r\n>>> ` |
| Ferrum Software API (echo on) | `<cmd>\r\n>>> ` | `<cmd>\r\n<result>\r\n>>> ` | invalid lines get no reply |
| Ferrum Legacy API / `km.echo(0)` | nothing | `<result>\r\n` | invalid lines get no reply |
| KMBox B+ (no spec checked here) | `<cmd>\r\n>>> ` | `<cmd>\r\n<result>\r\n>>> ` | — |

MAKCU `km.version()` is never echoed on V4.039+, even with echo on; V27/V29
echo the query line first. Ferrum callbacks end with `>>> ` even with echo
off (section 3).

### 1.1 Mouse Movement

#### `km.move(dx, dy)`

Relative mouse move.

| Param | Type | Range | Description |
|-------|------|-------|-------------|
| `dx` | int | KMBox/Ferrum -127 to 127; MAKCU V4 -32768 to 32767 | Horizontal delta (pixels) |
| `dy` | int | as `dx` | Vertical delta (pixels) |

```
TX: km.move(10,-3)\r\n
RX: km.move(10,-3)\r\n>>>             (echo on; ">>> " has no line ending)
RX: (nothing)                          (MAKCU echo off, Ferrum Legacy API)
```

**Devices**: KMBox ✓ Ferrum ✓ MAKCU ✓

#### `km.move(dx, dy, segments)`

Segmented move — firmware interpolates the delta across N USB HID frames.

| Param | Type | Range | Description |
|-------|------|-------|-------------|
| `dx` | int | -127 to 127 | Total horizontal delta |
| `dy` | int | -127 to 127 | Total vertical delta |
| `segments` | int | 1–512 | Number of interpolation steps |

```
TX: km.move(100,50,8)\r\n
```

**Devices**: KMBox ✓ Ferrum ✓ MAKCU ✓ (MAKCU supports up to 512 segments)

#### `km.move(dx, dy, segments, cx1, cy1, cx2, cy2)`

Cubic Bézier curve move. Control points define the curve shape; the firmware
interpolates through the Bézier path over N segments.

| Param | Type | Description |
|-------|------|-------------|
| `cx1, cy1` | int | First control point |
| `cx2, cy2` | int | Second control point |

```
TX: km.move(100,50,8,40,25,80,10)\r\n
```

**Devices**: MAKCU ✓ (KMBox/Ferrum: unknown)

#### `km.moveto(x, y [, segments [, cx1, cy1, cx2, cy2]])`

Absolute move. Device internally computes the required delta from current
position. Requires `km.screen(w, h)` to be configured first.

```
TX: km.moveto(640,360)\r\n
TX: km.moveto(100,50,8,40,25,80,10)\r\n
```

**Devices**: MAKCU only

### 1.2 Mouse Buttons

#### `km.left(state)` / `km.right(state)` / `km.middle(state)` / `km.side1(state)` / `km.side2(state)`

Individual button control.

| State | Description |
|-------|-------------|
| 0 | Release (sends USB frame) |
| 1 | Press down |
| 2 | Silent release — sets internal state to 0 without sending a USB frame |

**GET** (no args): Returns lock state: 0=none, 1=raw locked, 2=injected locked, 3=both.

```
TX: km.left(1)\r\n        # press left button
TX: km.left()\r\n          # query
RX: 0\r\n>>>                # MAKCU echo off; with echo on the query line comes first
```

**Devices**: KMBox ✓ Ferrum ✓ MAKCU ✓

#### `km.click(button [, count [, delay_ms]])`

Schedule mouse click(s) with optional count and inter-click delay.

| Param | Type | Description |
|-------|------|-------------|
| `button` | int | Button number (1=left, 2=right, 3=middle, 4=side1, 5=side2) |
| `count` | int | Number of clicks (optional) |
| `delay_ms` | int | Inter-click delay in ms (optional; default: random 35–75ms) |

```
TX: km.click(1,3)\r\n     # triple left-click with random timing
```

**Devices**: KMBox ✓ Ferrum ✓ MAKCU ✓

#### `km.turbo(button [, delay_ms])`

Enable rapid-fire mode for a held button. Delay is auto-rounded to the
mouse endpoint's bInterval for USB synchronization.

| Param | Description |
|-------|-------------|
| `turbo()` | Query active turbo settings |
| `turbo(btn)` | Enable turbo with random 35–75ms delay |
| `turbo(btn, ms)` | Enable turbo with specific delay |
| `turbo(btn, 0)` | Disable turbo for specific button |
| `turbo(0)` | Disable all turbo |

**Devices**: MAKCU only

### 1.3 Scroll & Axes

#### `km.wheel(delta)`

Scroll wheel.

| Param | Type | Description |
|-------|------|-------------|
| `delta` | int | Scroll steps. **MAKCU V4**: -32768..32767 (legacy firmware clamps to ±1). **Ferrum**: clamped to -128..127 |

**Devices**: KMBox ✓ Ferrum ✓ MAKCU ✓

#### `km.pan(steps)` / `km.tilt(steps)`

Horizontal pan and tilt scroll axes.

**Devices**: MAKCU only

#### `km.mo(buttons, x, y, wheel, pan, tilt)`

Send a complete raw HID mouse frame in one command.

| Param | Type | Description |
|-------|------|-------------|
| `buttons` | u8 | Button bitmask (bit0=left, bit1=right, bit2=middle, ...) |
| `x, y` | int | Movement deltas (one-shot) |
| `wheel, pan, tilt` | int | Scroll values (one-shot) |

`mo(0)` clears all state. Button mask is **stateful** (persists); x/y/wheel/pan/tilt are one-shots.

```
TX: km.mo(1,10,5,0,0,0)\r\n   # left button down + move (10,5)
```

**Devices**: MAKCU only

### 1.4 Advanced Mouse (MAKCU Only)

#### `km.silent(x, y)`

Move to absolute position then perform a silent left click.

#### `km.getpos()`

Returns current pointer position.

```
RX: km.getpos(123,456)\r\n>>> 
```

#### `km.screen(w, h)`

Set virtual screen dimensions (required for `moveto` and `getpos`).

```
TX: km.screen(1920,1080)\r\n
```

#### `km.lock_<target>(state)`

Lock a button or axis. Target is part of the command name.

| Buttons | Axes (full) | Axes (directional) |
|---------|-------------|-------------------|
| `ml` (left) | `mx` | `mx+`, `mx-` |
| `mm` (middle) | `my` | `my+`, `my-` |
| `mr` (right) | `mw` | `mw+`, `mw-` |
| `ms1` (side1) | | |
| `ms2` (side2) | | |

State: `1`=lock, `0`=unlock. GET returns current state.

```
TX: km.lock_mx(1)\r\n      # lock all X-axis movement
TX: km.lock_ml(1)\r\n      # lock left button
TX: km.lock_mw+(1)\r\n     # lock positive scroll only
```

#### `km.catch_<target>(mode)`

Legacy MAKCU firmware only; V4 does not support `km.catch_*`. (Ferrum's
`km.catch_xy` is a different command, see section 3.)

Enable catch on a locked **button** (not axes). Requires the corresponding
`km.lock_<target>` to be set first.

| Mode | Description |
|------|-------------|
| 0 | Auto catch |
| 1 | Manual catch |

#### `km.remap_button(src, dst)`

Remap physical mouse buttons. Auto-clears conflicting mappings.
Both directions can be mapped simultaneously (swap).

| Value | Button |
|-------|--------|
| 0 | Reset all |
| 1 | Left |
| 2 | Right |
| 3 | Middle |
| 4 | Side1 |
| 5 | Side2 |

```
TX: km.remap_button(1,2)\r\n    # swap left→right
TX: km.remap_button(0)\r\n      # reset all
```

#### `km.remap_axis(inv_x, inv_y, swap)`

Remap physical axes. Each flag is 0 or 1.

```
TX: km.remap_axis(0,1,0)\r\n    # invert Y only
TX: km.remap_axis(0)\r\n        # reset all
```

#### `km.invert_x(state)` / `km.invert_y(state)` / `km.swap_xy(state)`

Individual axis inversion and swap controls. Physical input only.

### 1.5 Pass-through Control

#### `km.transform(sx, sy, enable)` — KMBox / Ferrum

Controls physical mouse input pass-through on KMBox. Ferrum's command list
does not include it (Ferrum accepts and ignores unknown `km.` commands), so
this tool does not send it to Ferrum.

| Configuration | Effect |
|---------------|--------|
| `km.transform(0, 0, 1)` | Block physical mouse |
| `km.transform(256, 256, 0)` | Restore full pass-through |

**Devices**: KMBox ✓ Ferrum ✗

#### `km.bypass(mode)` — MAKCU

Controls USB endpoint pass-through on MAKCU.

| Mode | Effect |
|------|--------|
| 0 | Off (restore USB write, disable telemetry) |
| 1 | Mouse bypass (enables `km.mouse(1,1)`, disables USB write) |
| 2 | Keyboard bypass (enables `km.keyboard(1,1)`, disables USB write) |

**Devices**: MAKCU only

### 1.6 Keyboard Commands

#### `km.down(key)` / `km.up(key)`

Key down / key up. Key can be a HID code (0–255) or a quoted string name.

```
TX: km.down('shift')\r\n
TX: km.up("ctrl")\r\n
TX: km.down(4)\r\n            # HID code 4 = 'a'
```

#### `km.press(key [, hold_ms [, rand_ms]])`

Press and release a key.

| Param | Default | Description |
|-------|---------|-------------|
| `hold_ms` | random 35–75ms | Hold duration |
| `rand_ms` | 0 | Randomization added to hold_ms |

Duration is auto-rounded to the keyboard's bInterval for USB synchronization.

```
TX: km.press('a')\r\n          # random 35-75ms hold
TX: km.press('d', 50)\r\n      # exactly 50ms hold
TX: km.press('d', 50, 10)\r\n  # 50ms + random 0-10ms
```

**Devices**: KMBox ✓ Ferrum ✓ MAKCU ✓

#### `km.string("text")`

Type an ASCII string with automatic Shift handling.

| Constraint | Value |
|------------|-------|
| Max length | 256 characters |
| Hold time | Random 35–75ms per character |
| Inter-char delay | 10ms |

```
TX: km.string("Hello World!")\r\n
```

**Devices**: MAKCU only

#### `km.init()`

Release all pressed keys and clear keyboard state.

#### `km.isdown(key)`

Query key state. Returns `0`=up, `1`=down.

#### `km.disable(key1, key2, ...)` / `km.disable(key, mode)`

Block keys from passing through to the host.

```
TX: km.disable('a','c','f')\r\n     # disable multiple keys
TX: km.disable('a', 0)\r\n          # re-enable 'a'
TX: km.disable()\r\n                 # list disabled keys
```

#### `km.mask(key, mode)` / `km.remap(source, target)`

Key masking and remapping. `remap(src, 0)` clears.

### 1.7 Key Reference

Single-character letters are **case-sensitive** (`'a'` types lowercase, `'A'` types uppercase with auto-Shift).
Multi-character names are **case-insensitive** (`'f1'`, `'F1'`, `'ctrl'`, `'CTRL'` all work).

| Category | Keys |
|----------|------|
| **Letters** | `'a'`–`'z'` (HID 4–29) |
| **Numbers** | `'0'`–`'9'` (HID 30–39) |
| **Control** | `'enter'`/`'return'`, `'escape'`/`'esc'`, `'backspace'`/`'back'`, `'tab'`, `'space'` |
| **Symbols** | `'minus'`, `'equals'`, `'leftbracket'`, `'rightbracket'`, `'backslash'`, `'semicolon'`, `'quote'`, `'grave'`, `'comma'`, `'period'`, `'slash'`, `'capslock'` |
| **Function** | `'f1'`–`'f12'` (HID 58–69) |
| **Navigation** | `'insert'`, `'home'`, `'pageup'`, `'delete'`, `'end'`, `'pagedown'`, `'right'`, `'left'`, `'down'`, `'up'` |
| **Modifiers** | `'ctrl'`/`'leftctrl'`, `'shift'`/`'leftshift'`, `'alt'`/`'leftalt'`, `'win'`/`'gui'`/`'cmd'`, and right variants (`'rctrl'`, `'rshift'`, `'ralt'`, `'rgui'`) |
| **Numpad** | `'kp0'`–`'kp9'`, `'kpdivide'`, `'kpmultiply'`, `'kpminus'`, `'kpplus'`, `'kpenter'`, `'kpperiod'` |

Generic names (`'ctrl'`, `'shift'`, `'alt'`, `'gui'`) default to the **left** variant.

### 1.8 Streaming (MAKCU Only)

#### `km.mouse(mode, period_ms)`

Stream mouse data as 8-byte binary frames.

| Mode | Description |
|------|-------------|
| 1 | Raw (physical input before remapping) |
| 2 | Constructed frame (after remapping/masking) |
| 0 | Disable streaming |

Period: 1–1000ms. Streaming output: `km.mouse<8 bytes>\r\n>>> ` (legacy firmware).

#### `km.buttons(mode, period_ms)`

Stream button state as 1-byte bitmask.

Output on MAKCU V4 (modes 1 and 2): `km.` + mask byte + `\r\n`, no prompt.
Mode 3 sends the bare mask byte. The mask byte can be `0x0A` or `0x0D`, so
read it before splitting lines. (Ferrum sends the same with a trailing
`>>> `, section 3.)

#### `km.axis(mode, period_ms)`

Stream axis data. Output format: `raw(x,y,w)` or `mut(x,y,w)`.

#### `km.keyboard(mode, period_ms)`

Stream keyboard data. Output format: `keyboard(raw,shift,'h')` or
`keyboard(constructed,ctrl,shift,'a')`.

### 1.9 System Commands

| Command | Description | Devices |
|---------|-------------|---------|
| `km.info()` | System info (MAC, temp, RAM, FW, CPU, uptime) | All |
| `km.version()` | Firmware version string | All |
| `km.device()` | Primary device: `(keyboard)`, `(mouse)`, `(none)` | MAKCU |
| `km.reboot()` | Reboot (responds then reboots) | All |
| `km.help()` | List available commands | All |

### 1.10 Configuration Commands

#### `km.baud(rate)`

Change UART baud rate. Applies immediately; host must reopen serial at new speed.

| Param | Range |
|-------|-------|
| rate | 115,200 – 4,000,000 |
| 0 | Reset to default (115,200) |

**Devices**: MAKCU (KMBox/Ferrum: fixed baud)

#### `km.echo(0|1)`

Suppress (`0`) or enable (`1`) setter echo ACKs.

**Devices**: MAKCU only

#### `km.release(timer_ms)`

Auto-release monitoring. When timer expires, releases any active locks,
buttons, or keys that remain held. Persistent across reboots.

| Param | Range |
|-------|-------|
| timer_ms | 500–300,000 (5 minutes) |
| 0 | Disable |

**Devices**: MAKCU only

#### `km.serial("text")`

Get/set attached device serial number. Change is persistent across firmware updates.
MAKCU does not allow changing serial numbers for devices that don't have one.

**Devices**: MAKCU only

#### `km.hs(0|1)`

USB high-speed compatibility mode (persistent).

**Devices**: MAKCU only

#### `km.led(target, mode [, times, delay_ms])`

LED control.

| Target | Description |
|--------|-------------|
| 1 | Device LED |
| 2 | Host LED (via UART) |

| Mode | Description |
|------|-------------|
| 0 | Off |
| 1 | On |
| times, delay_ms | Flash N times at delay_ms interval |

**Devices**: MAKCU only

#### `km.log(level)`

Log verbosity 0–5. Persists for 3 power cycles, then auto-disables.

**Devices**: MAKCU only

#### `km.fault()`

Returns stored parse fault info (MAC, endpoint, interface, reason, raw HID
descriptor bytes). Useful for debugging devices that fail to enumerate.

**Devices**: MAKCU only

---

## 2. MAKCU Binary Protocols

MAKCU accepts text and binary frames on the same port. This tool uses the
text API by default (every MAKCU firmware accepts it). Select a binary
format with `--wire mak-api` (V4) or `--wire v2` (legacy V3.x firmware).

### 2.1 V4 MAK_API (current firmware)

Source: makcu.com/api/versions, "MAK_API binary reference (V4, DE AD framed)".

```
DE AD | LEN:u16 LE | CMD:u8 | PAYLOAD[LEN]        LEN counts the payload only
```

| Reply | Bytes |
|---|---|
| SET accepted | none |
| SET/GET rejected | `DE AD 01 00 <CMD> FF` |
| GET result | `DE AD <LEN> <CMD> <RESULT[LEN]>` |

Commands this tool sends:

| CMD | Name | Payload | Example |
|---|---|---|---|
| `0x11` | LEFT | state:u8 (0/1) | `DE AD 01 00 11 01` left down |
| `0x12` | RIGHT | state:u8 | `DE AD 01 00 12 00` |
| `0x13` | MIDDLE | state:u8 | `DE AD 01 00 13 01` |
| `0x14` | SIDE1 | state:u8 | `DE AD 01 00 14 01` |
| `0x15` | SIDE2 | state:u8 | `DE AD 01 00 15 00` |
| `0x18` | MOVE | x:i16 y:i16 | `DE AD 04 00 18 0A 00 FB FF` move(10,-5) |
| `0x19` | WHEEL | delta:i16 | `DE AD 02 00 19 FF FF` wheel(-1) |

Device-to-host frames `0x53` and `0x75` are input-change stream events.
For INTERPOLATE (`0x1F`) a GET result of `FF` means AUTO, not a rejection.

### 2.2 Baud rate (MAKCU)

V4 accepts only **115,200** (power-up rate) and **4,000,000**. The rate is
not persisted. Switch with the legacy set-baud frame (V4.039 and later, and
V3 firmware) or `km.baud(rate)` (V4.073 and later). Send it at the current
rate, then reopen the port at the new rate.

```
[0xDE] [0xAD] [05 00] [0xA5] [baud_rate:u32 LE]     LEN=5 counts the command byte

DE AD 05 00 A5 00 C2 01 00      115,200
DE AD 05 00 A5 00 09 3D 00      4,000,000
```

### 2.3 Legacy V2 binary (V3.x firmware)

Source: makcu.com/en/api, "V2 API (Binary)". V4 firmware does not
implement these opcodes, and the two opcode spaces differ (`0x18` is V4
MOVE but V2 wheel). `0x50` is ASCII `P`, so this tool only parses `0x50`
frames in `--wire v2` mode.

```
TX:         [0x50] [CMD] [LEN_LO] [LEN_HI] [PAYLOAD...]
RX setter:  [0x50] [CMD] [01 00] [0x00 = OK | 0x01 = ERR]
RX getter:  [0x50] [CMD] [LEN_LO] [LEN_HI] [data...]
```

| CMD | ASCII equivalent | Payload |
|-----|------------------|---------|
| `0x08` | `km.left(state)` | state:u8 (0 release, 1 down, 2 silent release) |
| `0x11` | `km.right(state)` | state:u8 |
| `0x0A` | `km.middle(state)` | state:u8 |
| `0x12` | `km.side1(state)` | state:u8 |
| `0x13` | `km.side2(state)` | state:u8 |
| `0x0D` | `km.move(dx,dy[,segments[,cx1,cy1]])` | x:i16 y:i16 segments:u8 cx1:i8 cy1:i8 |
| `0x18` | `km.wheel(delta)` | delta:i8 |
| `0xB1` | `km.baud(rate)` | rate:u32 LE (persistent on V3) |

This tool sends move as `50 0D 07 00 <x> <y> 01 00 00` (one segment, no
control points).

```
TX: 50 08 01 00 01      left down
RX: 50 08 01 00 00      OK

TX: 50 B1 00 00         GET baud
RX: 50 B1 04 00 00 C2 01 00      115,200
```

---

## 3. Ferrum

Source: ferrumllc.github.io/software_api (KM API, Legacy API).

### 3.1 Two ways to connect

| | Legacy API | Software API |
|---|---|---|
| Port | the board's own serial port (CP210x) | virtual COM port from the Ferrum app (Windows) |
| Baud | 115,200 at power-up; `km.baud(rate)` | not applicable |
| Echo | off | on by default (reset to on when the port closes) |
| `km.version()` | `kmbox: 2.0.0 Aug 31 2020 21:49:51` | `kmbox: Ferrum` |

This tool opens serial ports directly, so it starts in Legacy API mode and
switches to Software API framing when `km.version()` answers
`kmbox: Ferrum` (or when a command prompt arrives).

### 3.2 Replies

- Echo on: `<line>\r\n`, then the result and `\r\n` if there is one, then
  `>>> ` with no line terminator.
- Echo off (`km.echo(0)`, Legacy API): a setter sends nothing; a query sends
  `<result>\r\n` and no prompt.
- Lines that do not parse get no reply. Unsupported `km.` commands are
  accepted, echoed (when echo is on) and ignored. There is no `ERR` reply.

### 3.3 Callbacks

Callbacks always end with `>>> `, even with echo off. The tool reports
them as callbacks and does not count their prompt as a command reply.

```
km.<mask byte>\r\n>>>          km.buttons(1); mask bits 0..4 = left, right, middle, side1, side2
Axes(x, y, scroll)\r\n>>>      km.axes(1)
Keys(4, 5)\r\n>>>              km.keys(1)
```

### 3.4 `km.catch_xy([duration[, include_sw_input]])`

Sums mouse X/Y over the last `duration` ms (default 1000, values above 1000
act as 1000). `include_sw_input` is `true` or `false` (any case). Reply:
`(x, y)`, e.g.

```
TX: km.catch_xy(10, true)\r\n
RX: km.catch_xy(10, true)\r\n(500, -500)\r\n>>>      (echo on)
RX: (500, -500)\r\n                                    (echo off)
```

`proto_fmt_ferrum_catch_xy()` and `proto_parse_ferrum_xy()` implement both
sides.

### 3.5 Baud (Legacy API only)

`km.baud(rate)\r\n` changes the rate immediately with no reply; reopen the
port at the new rate. The rate resets to 115,200 at power-up. The spec
recommends not going above 3,000,000, which is also the CP2102N's limit;
the tool refuses higher rates for Ferrum.

---

## 4. Connecting (what this tool does)

On connect the tool sends `km.version()\r\n` and reads the reply:

| Reply line | Identified as |
|---|---|
| `km.MAKCU` | MAKCU |
| `kmbox: Ferrum` | Ferrum, Software API |
| other `kmbox: ...` | KMBox B+, or Ferrum Legacy API |

It probes the device's power-up rate first, then the requested rate, and for
MAKCU the other of 115,200 and 4,000,000 (the MAKCU spec says to probe
both). If the device answers at a rate other than the requested one, the
tool sends the switch command (MAKCU frame `DE AD 05 00 A5 <u32>`, Ferrum
`km.baud(rate)`), waits 20 ms, reopens at the requested rate and probes
again; if nothing answers it goes back to the rate that worked. A MAKCU rate
other than 115,200 or 4,000,000 is opened as asked, with a warning. The
result is shown in the status line and the debug log.

OK/ERR statistics count one per completed reply (not per line). A device
with echo off sends nothing for `km.move`, so its OK count stays at zero.

### Wire examples

```
Relative move, text (all devices)
  Host → Device:  km.move(10,-3)\r\n                 (16 bytes)
  Device → Host:  km.move(10,-3)\r\n>>>              (echo on)

Relative move, MAKCU MAK_API
  Host → Device:  DE AD 04 00 18 0A 00 FD FF         (9 bytes)
  Device → Host:  nothing (accepted SET)

Two errors in a row, MAKCU
  Device → Host:  ERR\r\n>>> ERR\r\n>>>
  Read as:        ERR, prompt, ERR, prompt  →  2 error replies
```

---

## 5. Sources

| Source | URL |
|--------|-----|
| MAKCU API (V4 text API, legacy text and V2 binary) | https://www.makcu.com/en/api |
| MAKCU versions and MAK_API binary reference | https://makcu.com/api/versions |
| MAKCU Python library (wire behaviour of a real client) | PyPI `makcu` 2.3.1 (makcu-py-lib, third party) |
| Ferrum KM API and Legacy API | https://ferrumllc.github.io/software_api.html |
| Ferrum Developer Docs | https://ferrumllc.github.io/ |
