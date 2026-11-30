# LoRa servo release: Raspberry Pi 3 → Raspberry Pi Pico

A Raspberry Pi 3 sends **release** commands over LoRa to a Raspberry Pi Pico, which turns an
MG995 360° (continuous rotation) servo. Each side has an E32 LoRa module in transparent mode (mode 0) at 9600 8N1.

```
 Raspberry Pi 3                                           Raspberry Pi Pico
 transmitter_pi3 ── UART ── E32 )))  LoRa  ((( E32 ── UART ── lora_receiver ── PWM ──> MG995
 (dashboard: keys L / R,                                     (receiver_pico.c)
  link state, servo position)
```

- **Release left** (`L`): the servo turns **45° clockwise**.
- **Release right** (`R`): the servo turns **45° counter-clockwise**.
- **Heartbeat**: every 2 s the Pi sends a ping. The Pico answers with the servo position,
  so the Pi's screen always shows whether the receiver is reachable (**LINK OK / UNSTABLE /
  LOST**), the round-trip time, and where the servo is.

Each command is a single byte. The Pico answers every command with 2 bytes.

| File | Runs on | What it does |
|------|---------|--------------|
| `receiver_pico.c`, `receiver_logic.c/.h` | Pico | **Receiver** firmware (`lora_receiver.uf2`): E32 + servo. |
| `Transmitter/transmitter_pi3.cpp`, `link_master.cpp/.hpp` | Pi 3 | **Transmitter**: dashboard, commands, heartbeat. |
| `common/release_protocol.h` | both | The protocol bytes. Both programs include it, so they always agree. |
| `common/e32_settings.h` | both | Decodes the E32 settings for the startup self-check. |
| `tests/` | PC | Unit tests, receiver simulator and end-to-end test. No hardware needed. |
| `test_pico.c`, `Transmitter/test_pi3.cpp` | Pico, Pi 3 | Diagnostics: wiring, module settings, radio link. [Details](#diagnostics-test_pico-and-test_pi3) |
| `test_2_pico.c`, `test_pin_in_pico.c` | Pico | Hold mode 3 / toggle M0-M1, for checking wires with a multimeter. |
| `test_servo_pico.c` | Pico | The servo alone: turns clockwise, then back, forever. [Details](#testing-the-servo-test_servo_pico) |
| `Transmitter/test_connection.cpp` | Pi 3 | Quick check: reads the Pi module's settings once. |

`notes.md` has the debugging notes from the first bring-up (why the two sides might not
talk). The earlier ping-pong programs (`node_a.c`, `node_b.c`, `node_b_pi3.cpp`) were
replaced by this system; they're still in the git history.

---

## Protocol

Defined in `common/release_protocol.h`.

The Pi is the master. It sends one request, then waits for the answer or a timeout before it
sends the next one. The Pico only talks when asked, so the two radios never transmit at the
same time.

**Pi → Pico, 1 byte** (sent alone, so it is one LoRa packet):

| Byte | Command | Pico does |
|------|---------|-----------|
| `A5` | PING (heartbeat) | nothing, just answers |
| `D1` | RELEASE LEFT | turns 45° clockwise |
| `DE` | RELEASE RIGHT | turns 45° counter-clockwise |

**Pico → Pi, 2 bytes: `[code, position]`**

| Code | Meaning |
|------|---------|
| `E0` | answer to PING |
| `E1` / `E2` | RELEASE LEFT / RIGHT done, servo moved |
| `E5` / `E6` | RELEASE LEFT / RIGHT received, but the servo was already at the end of its travel |

**Position** is the servo angle in degrees, measured **clockwise**, from 0 to 180. 90 is the
center, where the servo starts at power-up. The 360° servo can't measure its angle, so this is
the Pico's **estimate**: the sum of the turns it made since power-up. Example: `E1 87` = "left done, servo at 135°",
which is 45° clockwise of center.

The steps are relative and stop at the ends: from the center, two lefts reach 180° and a third
one answers `E5` without moving. From there, four rights go 135 → 90 → 45 → 0.

**Safety rules built into the protocol:**

- The command bytes are ≥ `0x80`, so they are never ASCII text. If a Linux console sends boot
  messages through an E32 by mistake (see `notes.md`), that text can't trigger a release. The
  command bytes also avoid the E32 configuration bytes (`C0`–`CF`).
- The three command bytes differ from each other in at least 4 bits. One corrupted bit can't
  turn a ping into a release.
- The Pico only accepts a packet that is **exactly one** known command byte. Longer packets
  are ignored, such as the diagnostics' `01 00 00 00` or `C1 C1 C1`.
- A release command is **never repeated automatically**. If its answer is lost, a repeat would
  turn the servo another 45°. The Pi says "NO ANSWER" instead, and the next heartbeat shows
  the real position.

---

## Raspberry Pi Pico: the receiver

### Wiring

**E32**

| E32 pin | Pico pin |
|---------|----------|
| RXD | GP0 / UART0 TX (pin 1) |
| TXD | GP1 / UART0 RX (pin 2) |
| M0  | GP2 (pin 4) |
| M1  | GP3 (pin 5) |
| AUX | **GP8** (pin 11) |
| VCC | VSYS (pin 39), preferred, or 3V3 (pin 36) |
| GND | GND (e.g. pin 38) |

AUX is on GP8, like in `test_pico`, `test_2_pico` and `test_pin_in_pico`. (The old
`node_a.c` used GP4.) To use another pin, change `PIN_AUX` at the top of `receiver_pico.c`.

**MG995 servo**

| Servo wire | Connect to |
|------------|------------|
| Orange (signal) | GP15 (pin 20) |
| Red (+)         | external 5–6 V supply, **not** the Pico |
| Brown (−)       | external supply GND **and** Pico GND |

- The MG995 can draw well over 1 A when it starts moving or stalls. That is far too much for
  the Pico's VSYS/3V3 and can brown out both the Pico and the E32. Use a separate 5–6 V
  supply that can give at least 2 A.
- **The grounds must be shared** (supply GND ↔ Pico GND). Without that, the servo ignores
  the signal or jitters.
- A 470–1000 µF capacitor across the servo supply, close to the servo, absorbs the current
  spikes.
- The Pico's 3.3 V signal drives the MG995 fine in most cases. If the servo jitters, use a
  3.3 → 5 V level shifter on the signal line.
- This firmware is for the **MG995 360°** (continuous rotation). That version can't go to
  an angle: the pulse width sets its speed and direction. See [Servo settings](#servo-settings).

### Servo settings

The MG995 360° can't go to an angle. The pulse width sets its **speed and direction**, and one
pulse width, the **neutral**, stops it. So a release turns the servo like this:

1. Spin pulse (neutral ± `SERVO_SPIN_US`) for the time a 45° turn takes at that speed.
2. Neutral pulse for `SERVO_STOP_MS`.
3. No pulses at all, so the servo stays still even if the neutral is slightly off.

A timer interrupt ends the spin, so the timing is right even while the Pico talks to the
radio. The Pico counts the turns to estimate the position. It can't see where the horn really
is, so **put the horn at its center before you power the Pico**. The estimate drifts a little
with every turn. If it gets off, power-cycle the Pico with the horn at the center.

The defaults are in `receiver_logic.h`:

| Setting | Default | Meaning |
|---------|---------|---------|
| `SERVO_STEP_DEG` | 45 | How far one release command turns the servo |
| `SERVO_START_DEG` | 90 | Position at power-up (center) |
| `SERVO_MIN_DEG` / `SERVO_MAX_DEG` | 0 / 180 | The servo never turns past these (estimated) |
| `SERVO_NEUTRAL_US` | 1500 | Pulse at which the servo stands still |
| `SERVO_SPIN_US` | 200 | Spin pulse = neutral ± this. Bigger = faster |
| `SERVO_MS_PER_TURN` | 2000 | Time one full turn takes at that speed (45° = 1/8 of it) |
| `SERVO_STOP_MS` | 200 | Neutral pulse after a turn, before the pulses stop |
| `SERVO_CW_IS_LONGER_PULSE` | 0 | 0: a pulse shorter than neutral turns clockwise. 1: longer |

The neutral, speed and turn time differ from one servo to another. Set them in this line near
the top of `CMakeLists.txt`, and check them with `test_servo_pico` (below). Both
`lora_receiver` and `test_servo_pico` use it:

```cmake
set(SERVO_SETTINGS SERVO_NEUTRAL_US=1500 SERVO_SPIN_US=200 SERVO_MS_PER_TURN=2000 SERVO_CW_IS_LONGER_PULSE=0)
```

### Testing the servo: `test_servo_pico`

`test_servo_pico.uf2` drives the servo alone, with no E32. Wire the servo as above. It turns
`TURN_DEG` (45°) clockwise, waits 1.5 s, turns back counter-clockwise, and repeats. The USB
serial shows each move and the LED is on while the servo spins. To change how far it turns,
edit `TURN_DEG` at the top of `test_servo_pico.c` and rebuild.

To check the settings, edit `SERVO_SETTINGS` in `CMakeLists.txt`, rebuild and watch:

- **Turn time.** Set `TURN_DEG` to 360 and mark the horn. Each turn must end on the mark.
  If both go past it, lower `SERVO_MS_PER_TURN`. If both stop short, raise it.
- **Neutral.** If one direction goes past the mark and the other stops short, the neutral is
  a little off. Move `SERVO_NEUTRAL_US` 5–10 µs toward the pulse of the slower direction
  (the USB log shows both pulses).
- **Direction.** The first move must be clockwise, looking at the horn from the front. If it
  isn't, change `SERVO_CW_IS_LONGER_PULSE`.

### Build

Requirements: `cmake`, `make` and the ARM toolchain:

```bash
sudo apt install cmake gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib
```

The build uses the Pico SDK in `pico-sdk/` inside this folder. The folder is in
`.gitignore`, so a fresh clone needs to download it once (version 2.3.1 is the one tested):

```bash
git clone -b 2.3.1 --depth 1 https://github.com/raspberrypi/pico-sdk.git
git -C pico-sdk submodule update --init lib/tinyusb   # needed for USB printf
```

`CMakeLists.txt` finds it automatically, so you don't need `export PICO_SDK_PATH`. (To use
another copy, pass `-DPICO_SDK_PATH=/path/to/sdk` to `cmake` or set the environment variable.)

```bash
mkdir -p build && cd build
cmake ..
make
```

You should now have `lora_receiver.uf2` inside `build/`, plus the diagnostics `test_pico.uf2`,
`test_2_pico.uf2` and `test_pin_in_pico.uf2`. The first build also downloads and builds
`picotool`, so it needs internet.

### Flash

1. Hold the **BOOTSEL** button and plug the Pico into USB.
2. A drive called `RPI-RP2` appears.
3. Copy the `.uf2` file onto it:
   ```bash
   cp lora_receiver.uf2 /media/$USER/RPI-RP2/
   ```
4. The Pico reboots and runs the firmware.

### What the receiver does

At power-up:

1. The servo gets no pulses, so it doesn't move. The Pico assumes the horn is at the
   center (90°).
2. The Pico checks its E32: it switches to mode 3 for a moment and reads the settings. This
   proves the Pico ↔ E32 wiring.
3. It goes back to mode 0 and listens.

The firmware doesn't wait for a USB terminal, so it starts immediately on any power supply.

**The on-board LED:**

- **On** during the startup check.
- **Fast blinking for 2 s** after the check: the E32 didn't answer. The firmware listens
  anyway; run `test_pico` to find out why.
- **A short flash for every command received.** A steady flash every ~2 s means the Pi's
  heartbeat is getting through.

### USB log

The log goes over USB serial, usually `/dev/ttyACM0`:

```bash
screen /dev/ttyACM0 115200       # exit: Ctrl+A, then K, then Y
minicom -D /dev/ttyACM0 -b 115200   # exit: Ctrl+A, then X
```

The baud rate doesn't matter for USB serial. If you get *Permission denied*, run
`sudo usermod -aG dialout $USER` and log out and back in.

The startup report is usually printed before the terminal is open, so press **`s`** to print
the status again. Press **`v`** to also log every heartbeat.

```
---------- Receiver status ----------
  E32 (checked at boot): OK, addr 0x0000, ch 0x17, air 2.4k, UART 9600 8N1, FEC on, transparent
  Servo     : GP15, 360 deg, at 90 deg (center) - estimated, counted from power-up
  Step      : 45 deg (spin 250 ms), travel 0..180 deg
  Calibrated: neutral 1500 us, spin +-200 us, 2000 ms per turn, CW = shorter pulse
  Heartbeats: 152 received, last command 0.8 s ago
  Moves     : 0   Ignored packets: 0
  Keys: s = status, v = log heartbeats (off)
-------------------------------------
[   41.3 s] RX D1 RELEASE LEFT -> moved 90 -> 135 deg (45 deg CW of center), spin 250 ms, reply E1 87
```

---

## Raspberry Pi 3: the transmitter

`transmitter_pi3` runs on the Pi itself. It uses `/dev/serial0` for the E32's UART and the
Linux GPIO character device (`/dev/gpiochip0`) for M0, M1 and AUX.

Requirements: Raspberry Pi OS Bullseye or newer (Linux 5.10+ for the GPIO v2 API).

### Wiring

TX and RX cross over:

| E32 pin | Pi pin                 |
|---------|------------------------|
| RXD     | GPIO14 / TXD (pin 8)   |
| TXD     | GPIO15 / RXD (pin 10)  |
| M0      | GPIO23 (pin 16)        |
| M1      | GPIO24 (pin 18)        |
| AUX     | GPIO25 (pin 22)        |
| VCC     | 5V (pin 2 or 4)        |
| GND     | GND (pin 6)            |

The Pi and the E32 must share a ground.

### Configure the serial port (once)

By default the Pi 3 is not ready for this:

- `/dev/serial0` is the *mini UART*, because Bluetooth uses the main UART. The mini UART's
  baud rate follows the CPU clock.
- A Linux login console often runs on `/dev/serial0`. It reads the bytes coming from the E32
  and sends boot messages to it, which the E32 then transmits over the air.

1. Turn off the serial console and turn on the serial hardware:
   ```bash
   sudo raspi-config
   ```
   *Interface Options → Serial Port*:
   - "Login shell accessible over serial?" → **No**
   - "Serial port hardware enabled?" → **Yes**

2. Give the GPIO header the main UART. Edit `/boot/firmware/config.txt`
   (`/boot/config.txt` on Bullseye and older) and make sure it has these lines:
   ```
   enable_uart=1
   dtoverlay=disable-bt
   ```
   Then stop the Bluetooth modem service, which would otherwise use that UART:
   ```bash
   sudo systemctl disable hciuart
   ```
   This turns Bluetooth off. If you need Bluetooth, skip this step: the mini UART works
   with `enable_uart=1`, but it's less reliable.

3. Let your user open the serial port and the GPIO chip. The default user is usually
   already in both groups.
   ```bash
   sudo usermod -aG dialout,gpio $USER
   ```

4. Reboot, then check:
   ```bash
   ls -l /dev/serial0          # should point to ttyAMA0
   cat /proc/cmdline           # must NOT contain console=serial0 / ttyS0 / ttyAMA0
   sudo fuser -v /dev/serial0  # nothing else should have the port open
   groups                      # should list dialout and gpio
   ```
   `test_pi3` checks the first three for you (step [0]).

### Build

`Transmitter/` is a separate CMake project for the Pi; it doesn't need the Pico SDK. It
includes `../common/`, so clone the whole repository on the Pi. If you only copy files,
copy both `Transmitter/` and `common/`.

```bash
sudo apt install cmake g++
cd Transmitter
mkdir -p build && cd build
cmake ..
make
```

This gives you `transmitter_pi3`, the diagnostics `test_pi3` and `test_connection`, and the
unit test `test_link_master` (run it with `ctest`).

### Run

```bash
./transmitter_pi3
```

```
LoRa release transmitter   port /dev/serial0   14:02:31
------------------------------------------------------------------------------
 Local E32   OK  addr 0x0000, ch 0x17, air 2.4k, UART 9600 8N1, FEC on, transparent
 Receiver    * LINK OK   last answer 0.4 s ago, RTT 560 ms
 Heartbeat   every 2.0 s, timeout 1.5 s, 152/153 answered (99%), 0 missed in a row
 Servo       135 deg (45 deg CW of center)
 Command     ready

 [L] release LEFT (45 deg CW)   [R] release RIGHT (45 deg CCW)   [Q] quit

 Log
 14:02:20  LINK OK: the receiver answers
 14:02:27  Sent release LEFT (0xD1)
 14:02:28  release LEFT DONE: servo at 135 deg (45 deg CW of center), RTT 560 ms
```

**Keys:** `L` release left, `R` release right, `Q` (or Ctrl+C) quit. While a command waits for
its answer, another key press is refused with "Busy". When you quit, the last log lines stay
on the screen.

**Local E32** is checked once at startup. The program reads the Pi's own module settings in
mode 3. If this line says FAIL, the problem is on the Pi side; run `test_pi3`.

**Receiver**, from the heartbeat:

| State | Meaning |
|-------|---------|
| `WAITING` | No answer yet since the program started. |
| `LINK OK` | The last request was answered. |
| `LINK UNSTABLE` | 1 or 2 requests in a row went unanswered. The link is weak or there was interference. |
| `LINK LOST` | 3 requests in a row went unanswered (`--lost-after`). With the defaults this happens 6–8 s after the receiver goes silent. The servo line then shows the *last known* position. |

The state goes back to `LINK OK` with the first answer.

**Command messages:**

| Message | Meaning |
|---------|---------|
| `release LEFT DONE: servo at …` | The Pico moved the servo and confirmed. |
| `… received, but the servo is already at the end of its travel` | Confirmed, but not moved (already at 0° or 180°). |
| `… NO ANSWER after 1500 ms …` | No confirmation. The command may or may not have run, and it is **not** repeated. Look at the servo position on the next heartbeat before pressing again. |
| `Late answer: release LEFT DID run …` | The confirmation arrived after the timeout. If this happens often, raise `--timeout`. |
| `Warning: link LOST, sending anyway.` | You pressed a key while the link is lost. The command is still sent. |

**Options:**

```
  -p, --port DEVICE   serial port wired to the E32 (default /dev/serial0)
  -P, --period MS     heartbeat period (default 2000)
  -t, --timeout MS    how long to wait for an answer (default 1500)
  -n, --lost-after N  unanswered requests in a row before LINK LOST (default 3)
      --no-gpio       don't touch M0/M1/AUX (M0/M1 wired to GND, or the PC simulator)
      --plain         one log line per event instead of the dashboard
  -v, --verbose       also log every heartbeat
```

A round trip takes about 0.5–0.6 s at the factory air rate of 2.4k. If you lower the air rate,
raise `--timeout` and `--period` to match.

**Plain mode** is for logs and scripts. It is used automatically when stdin or stdout isn't
a terminal. It prints one line per event and reads one command per line: `l`/`left`,
`r`/`right`, `s`/`status`, `q`/`quit`.

```bash
./transmitter_pi3 --plain -v | tee release.log
```

Only one program can hold the GPIO pins at a time. Stop `transmitter_pi3` before you run
`test_pi3` or `test_connection`. Otherwise they report *Device or resource busy*.

**Safety off the Pi:** on a machine that isn't a Raspberry Pi, `transmitter_pi3` refuses to
touch GPIO pins unless you pass `--no-gpio`.

---

## Testing without hardware

`tests/` builds everything for the PC and tests both sides:

```bash
cmake -S tests -B build-tests
cmake --build build-tests
ctest --test-dir build-tests --output-on-failure
```

| Test | What it covers |
|------|----------------|
| `receiver_logic`, `receiver_logic_alt` | The Pico's `receiver_logic.c`, built for the PC with the default settings and again with `SERVO_CW_IS_LONGER_PULSE=1`, a 60° step and another servo calibration. Covers each command, the travel limits, LIMIT answers, spin pulses and times, and that every byte or packet other than a valid command is ignored. |
| `link_master` | The transmitter's logic: heartbeat timing, matching answers to requests, timeouts, OK → UNSTABLE → LOST → OK, refusing a second command, never repeating a command, late answers, junk on the line. Also checks the protocol rules (no ASCII, ≥ 4 bits apart). |
| `end_to_end` | `transmitter_pi3` (the real program, `--no-gpio`) talking to `sim_receiver` through a pseudo-terminal. See below. |

`sim_receiver` simulates the Pico, both E32 modules and the radio delay. It runs the same
`receiver_logic.c` as the firmware. The end-to-end test drives both programs through these
scenarios:

- Left and right down to both ends of travel.
- A second command while the first is still pending.
- Junk bytes on the radio.
- A lost confirmation: the command must run exactly once.
- The receiver going out of range (UNSTABLE → LOST), and a command sent while LOST.
- The receiver coming back.
- A link slower than the timeout (late answers).
- A receiver reboot.
- The full-screen dashboard on a real terminal.

To try the dashboard on a PC without any hardware:

```bash
./build-tests/sim_receiver            # prints e.g. "PTY /dev/pts/3"; type mute / unmute / reboot here
./build-tests/transmitter/transmitter_pi3 --no-gpio --port /dev/pts/3    # in a second terminal
```

These tests can't check the radio, the wiring or the servo itself. For the hardware, use the
diagnostics below and the bring-up order that follows.

### Bring-up order on the hardware

1. Check the servo settings with `test_servo_pico` (see
   [Testing the servo](#testing-the-servo-test_servo_pico)).
2. Run `test_pico` on the Pico and `test_pi3` on the Pi at the same time. Both summaries
   must be all OK, and step [4] must show the `+1000` replies.
3. Put the servo horn at its center, then flash `lora_receiver.uf2`. Open the USB log and press `s`: the E32 line must say OK.
4. Run `./transmitter_pi3` on the Pi. You should see `LINK OK` within a few seconds, and the
   Pico's LED should flash every 2 s.
5. With the servo horn free to move, press `L`. Check that it turns clockwise; if not, see
   [Servo settings](#servo-settings). Then press `R` to bring it back to the center.

---

## Diagnostics: `test_pico` and `test_pi3`

`lora_receiver` and `transmitter_pi3` can only tell you that the receiver doesn't answer, not
*why*. The two diagnostics check each part of the chain, one step at a time:

- `test_pico` runs on the Pico.
- `test_pi3` is its Pi version.

Both use the same step numbers, so you can compare the two outputs side by side. They use the
same wiring as the receiver and the transmitter.

### What `test_pico` does

Flash `test_pico.uf2` and open the USB terminal. The program waits until the terminal is
open, then runs:

| Step | What it does | What a failure means |
|------|--------------|----------------------|
| **[1] AUX on GP8** | Switches GP8 to a **pull-down** and checks that AUX still reads high. With a pull-down, AUX only reads high if the module really drives it. | GP8 isn't connected to AUX, the module has no power, or AUX is set to open-drain. The test switches to a pull-up and carries on. |
| **[2] Mode 3** (M0=1, M1=1) | Sends `C1 C1 C1` and reads the 6-byte settings answer. It decodes address, UART, air rate, channel, transmission mode, IO drive, FEC and TX power, then sends `C3 C3 C3` to read the model (frequency band). | No answer: the Pico isn't talking to its E32 (TX/RX swapped, M0/M1, VCC/GND). It also flags settings that break the link: a UART other than 9600 8N1, or *fixed transmission* mode, which swallows the first 3 bytes of every message (a 1-byte command would never arrive). |
| **[3] Mode 0** (M0=0, M1=0) | Sends `C1 C1 C1` again. In mode 0 the module transmits those bytes over the air instead of answering, so it **must stay silent**. | It still answers with the settings: the module is stuck in mode 3, so M0/M1 aren't reaching it (the E32 pulls them high when they're unconnected). |
| **Summary** | One OK/FAIL line each for AUX, Pico ↔ E32, settings and M0/M1. | |
| **[4] Radio test** | Every 3 s sends a 4-byte number (`01 00 00 00`, `02 00 00 00`, …) and prints in hex every byte that arrives. A reply equal to *sent + 1000* is marked `<-- reply from test_pi3, link works!`. | See [Reading the radio test](#reading-the-radio-test). |

Press `r` in the terminal to run steps [1]–[3] again (useful after fixing a wire).

The settings are compared against the factory default, `C0 00 00 1A 17 44`:
address `0x0000`, 9600 8N1, 2.4 kbps air rate, channel `0x17` (433 MHz), transparent mode.
The two modules must agree on **address, air rate, channel, FEC and model byte**.

### What `test_pi3` does

It runs the same steps [1]–[4] through the Pi's pins. It also adds one Pi-only step at the
start:

- **[0] Serial port**: shows where `/dev/serial0` points (`ttyAMA0` = main UART, good;
  `ttyS0` = mini UART). It fails if a login console is on the port (`/proc/cmdline`), or if
  another program has the port open (for example a getty, or a forgotten `transmitter_pi3`).
  Run it with `sudo` to also see programs owned by other users.

In step [4] the Pi doesn't send numbers. Instead it **answers** every 4-byte number with
*number + 1000*, and prints every byte it receives. So `test_pico` on one side and `test_pi3`
on the other test the whole round trip, with a hex dump on both ends.

```bash
cd Transmitter/build
./test_pi3                  # checks [0]-[3], then radio test [4]; r + Enter re-runs the checks
./test_pi3 --checks-only    # checks only; exit code 0 = everything OK
./test_pi3 --port /dev/ttyAMA0
```

A healthy Pi with a factory-default module ends its checks with:
```
---------- Summary ----------
  Serial port     : OK
  AUX wire        : OK
  Pi <-> E32      : OK
  Settings        : OK
  M0/M1 wires     : OK
-----------------------------
```

`test_connection` is a smaller, older check. It only does what step [2] does, without the
decoding of every field.

### Running both together

1. Flash `test_pico.uf2` and open its USB terminal.
2. On the Pi, stop `transmitter_pi3` and run `./test_pi3`.
3. Make sure both summaries are all OK, and that both step [2] outputs show the same
   address, air rate, channel, FEC and model byte.
4. Watch step [4]. When the link works, the two sides show:

   Pico (`test_pico`):
   ```
   [   21.0 s] TX 4 -> 04 00 00 00
   [   21.6 s] RX (4 bytes): EC 03 00 00  = 1004  <-- reply from test_pi3, link works!
   ```
   Pi (`test_pi3`):
   ```
   [   12.3 s] RX (4 bytes): 04 00 00 00  = 4
   [   12.4 s] TX 1004 -> EC 03 00 00
   ```

One side's step [3] sends `C1 C1 C1` over the air. If the other side is already in step [4],
it receives those 3 bytes, which proves that direction of the link works. `test_pi3` marks
them `<-- the Pico's step [3] sent over the air`. The reverse can also happen: one side's
step [3] picks up the other side's radio traffic and reports *Unclear*. Re-run the checks
with `r`.

### Reading the radio test

| What you see | What it means |
|--------------|---------------|
| Pi prints `RX … = N` and the Pico prints the `+1000` reply | The link works both ways. If `lora_receiver`/`transmitter_pi3` still fail, the problem is in those programs. |
| Pi prints `RX`, the Pico never gets a reply | Pico → Pi works, Pi → Pico doesn't. Check the Pi's TX wire (pin 8 → E32 RXD) and AUX. |
| Pi prints nothing | Pico → Pi doesn't work. Compare both step [2] outputs (channel, air rate, address, model), check the antennas, and keep the modules more than 1 m apart. |
| Random bytes instead of `04 00 00 00` | The UART speed is wrong. See step [0] and *Configure the serial port*. |

### Fixing the summary

| FAIL line | Fix |
|-----------|-----|
| Serial port (Pi only) | [Configure the serial port](#configure-the-serial-port-once), then reboot. |
| AUX wire | Check the AUX wire (GP8 on the Pico / pin 22 on the Pi) and the module's power. |
| Pico ↔ E32 / Pi ↔ E32 | Swap TXD/RXD, check M0/M1, VCC and the shared GND. On the Pi, fix any step [0] failure first. |
| Settings | The module isn't 9600 8N1, or is in fixed transmission mode. Write the factory settings back: in mode 3, send `C0 00 00 1A 17 44`. These tools don't do that. |
| M0/M1 wires | Check the M0/M1 wires (GP2/GP3 on the Pico, pins 16/18 on the Pi). |
