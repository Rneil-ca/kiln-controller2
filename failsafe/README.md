# Failsafe unit: a Pico that switches the kiln's main power

A Raspberry Pi Pico running MicroPython sits between the mains and the kiln
and is connected to the controller (the Raspberry Pi) by a serial cable. The
controller can only ever tell it to switch **off**. Only the **ON button on the
Pico** switches the power on.

The Pico has **its own thermocouple** (a MAX31855 wired to the Pico, sharing
nothing with the controller). It switches the power off by itself at a fixed
**1260 °C (2300 °F)**, whatever the controller says, and it reports what it reads
to the controller every 2 seconds. The controller uses that reading as its
**second thermocouple** (`temperature2`): logged, graphed, and compared with
the first thermocouple.

## What it does

| Event | Result |
| --- | --- |
| ON button, controller has answered "on" in the last 4.5 s, thermocouple reads a valid temperature below 1260 °C | power on |
| ON button, controller silent or says "off", or thermocouple missing, faulty or at 1260 °C | refused (OFF LED blinks) |
| Pico thermocouple at or above 1260 °C for 3 reads in a row (0.75 s) | power off, whatever the controller says |
| No valid thermocouple reading for 5 s (open, shorted, wire broken, chip dead) | power off |
| OFF button (held = stays off) | power off at once |
| Controller answers or sends "off" | power off at once |
| 5 statuses in a row unanswered (10 s) | power off |
| Anything goes wrong inside the Pico | power off, board resets (5 s hardware watchdog) |
| Pico boots or resets | power off |

Every 2 seconds the Pico sends its status (`on`/`off`). The controller answers
`on` or `off`. The controller answers `off` when:

* a firing or a tune has ended (completed, failed, aborted or stopped), which
  includes the two thermocouples disagreeing by more than
  `thermocouple_max_difference`,
* its control loop has stalled or its watchdog has tripped,
* the process is stopping.

After it has asked for off, it keeps answering `off` until the Pico reports it
really is off, then answers `on` again, so you can press ON for the next firing.

The controller also ends a firing when the Pico reports the power off or goes
silent, and refuses to start a firing (or a tune) while the power is off, or
for a schedule that reaches the Pico's 1260 °C limit (it would be cut in the
middle of the firing), or before the Pico has reported a temperature.
The Pico tells the controller why it last switched off (`button`, `pi`,
`link`, `hot` or `tc`), which goes in the alert and the abort reason. A
10 s silence from the Pico is an alert (`failsafe_link_lost`); the power being
switched off during a firing is `failsafe_power_off`.

## Consequences to know about

* **Automatic restart after a power cut cannot resume unattended**: after a cut
  only the ON button restores the power. The restart waits for it (until the
  restart window ends).
* A **user Stop also cuts the power** (set `failsafe_cut_power_on_stop = False`
  to keep it on after a Stop).
* Power is **off after any reboot** of the Pico or the controller.
* **A firing can never go above 1260 °C (2300 °F)**: that limit is in the Pico's
  firmware (`TC_MAX_C`) and the controller cannot change it. Change it only by
  editing and re-flashing the Pico, and keep `failsafe_max_temp_c` in
  `config.py` equal to it. A kiln fired to a higher cone needs a different limit.
* The Pico's thermocouple is a **second, independent over-temperature cutoff**:
  it works if the controller crashes, hangs, mis-reads its own thermocouple or
  is cut off from the Pico. It opens the main contactor even if the heating
  relay is stuck on. It still only protects as far as its thermocouple is in the
  right place and the contactor opens. Put its probe in a **different place**
  from the first, not beside it, and test the contactor. Keep a mechanical
  high-limit controller or kiln sitter in the circuit as well.
* **Accuracy**: the Pico reads the MAX31855's own linearised value (about
  ±2 °C up to 700 °C and ±4 °C above, per the datasheet). The controller's first
  thermocouple uses the library's NIST correction, so the two differ by a few
  degrees even in the same spot. The probes also sit in different places, so
  allow for that in `thermocouple_max_difference` (default 100 °F).
* **No thermocouple, no power**: with `TC_ENABLED = True` (the default) the Pico
  refuses to switch on until its thermocouple reads. Set `TC_ENABLED = False` in
  the Pico file (and `failsafe_thermocouple = False` in `config.py`) to run the
  Pico without one: then there is no 1260 °C limit.
* The Pico's reading replaces `spi_cs2`: with `failsafe_thermocouple = True`
  a second thermocouple wired to the controller is ignored.

## Wiring (Pico, default pins in `failsafe/pico/main.py`)

| Pico | Goes to |
| --- | --- |
| GP0 (UART0 TX, pin 1) | Pi GPIO15 / RXD (pin 10) |
| GP1 (UART0 RX, pin 2) | Pi GPIO14 / TXD (pin 8) |
| GND | Pi GND (pin 6): **common ground is required** |
| GP10 | ON button to GND |
| GP11 | OFF button to GND (normally open) |
| GP12 | ON LED, through a resistor, to GND |
| GP13 | OFF LED, through a resistor, to GND |
| GP15 | relay input (see below) |
| GP16 (SPI0 RX) | MAX31855 DO |
| GP17 | MAX31855 CS |
| GP18 (SPI0 SCK) | MAX31855 CLK |
| 3V3 / GND | MAX31855 VIN / GND |

GP19 (SPI0 TX) is left unused. Use a MAX31855 breakout for the thermocouple
type you have (type K is the common one), and a thermocouple probe of that
type, with the wires the right way round. Use **its own** probe, not one shared
with the controller's MAX31855 (two chips on one junction load it and can
read wrong). Keep the thermocouple wires short and away from the mains.

Both are 3.3 V logic: never connect a 5 V signal to either board.

Relay: use a relay or relay module that is **off** with its input low, with a
**pull-down resistor (about 10 kΩ) on GP15** so it is off while the Pico is
booting or unpowered. Use a **normally open** contact, so loss of power or a
broken wire means off. Set `RELAY_ACTIVE_HIGH = False` for a module that
switches on a low input (and pull that input *up*). The relay switches a
contactor rated for the kiln's load. The relay and contactor wiring, and the
rating of both, must be done by a qualified electrician.

## Install

1. Flash MicroPython on the Pico (https://micropython.org/download/RPI_PICO/).
2. Copy `failsafe/pico/main.py` to the Pico as `main.py` (Thonny, or
   `mpremote cp failsafe/pico/main.py :main.py`).
3. On the Pi: `sudo raspi-config` → Interface Options → Serial Port → login shell
   **No**, serial hardware **Yes**. Reboot.
4. `config.py`: `failsafe_enabled = True` (the other `failsafe_*` settings have
   defaults). `pip install pyserial` if it is not installed (it is in
   `pyproject.toml`).
5. Restart the controller service.

## Bench test (do this before connecting the contactor)

1. Put an LED with a resistor in place of the relay, on GP15.
2. Power the Pico, connect the serial wires.
3. Without the controller running, `python failsafe/bench.py /dev/serial0`.
4. Check each row of the table above:
   * press ON → LED on and the bench script shows `power=on`;
   * `--off-after 20` → power goes off, ON works again afterwards;
   * `--silent-after 20` → power goes off about 10 s later;
   * unplug a serial wire → off in 10 s; OFF button → off at once;
   * ON with the script stopped → refused, OFF LED blinks;
   * the bench script prints the Pico's thermocouple reading in the status.
     Warm the probe: it should follow. Unplug a probe wire: the reading is `OC`,
     ON is refused, and with the power on it goes off after 5 s;
   * to check the 1260 °C cut without a kiln, temporarily set `TC_MAX_C = 40`
     in the Pico file and warm the probe in your hand (put it back to 1260
     after).
5. Then connect the real relay, with the kiln empty, and repeat.

Nothing here has been run on real Pico hardware yet. The firmware is tested
on a PC against a simulated clock and wire (`Test/test_failsafe_*.py`), and
cross-compiled with `mpy-cross`, so do the bench test above.

## Settings (`config.py`)

| Setting | Default | |
| --- | --- | --- |
| `failsafe_enabled` | `False` | turn the whole feature on |
| `failsafe_serial_port` | `/dev/serial0` | |
| `failsafe_baud` | `115200` | must match `BAUD` in the Pico file |
| `failsafe_link_timeout_seconds` | `10` | how long without a status before the controller ends a firing |
| `failsafe_cut_power_on_stop` | `True` | a Stop button also cuts the power |
| `failsafe_thermocouple` | `True` | the Pico's thermocouple is the second thermocouple (`temperature2`). `False` if the Pico has none |
| `failsafe_max_temp_c` | `1260` | the Pico's limit, °C, only used to refuse a schedule that reaches it |

## Protocol

One line per frame, 115200 8N1.
`$PICO,<on|off>,<seq>,<temp>,<why>*<CS>` from the Pico, where `temp` is the
thermocouple in °C with 2 decimals, or `OC`, `SCG`, `SCV` (open, shorted to
ground, shorted to supply), `ERR` (not a valid reading), `NONE` (none yet) or
`NA` (no thermocouple fitted), and `why` is why the power last went off
(`none`, `button`, `pi`, `link`, `hot`, `tc`).
`$PI,<on|off>,<seq>*<CS>` from the controller. `CS` is the XOR of the bytes
between `$` and `*`, as two upper case hex digits. A reply carries the
sequence number of the status it answers; an `off` is obeyed with any sequence
number; an `on` counts only as the reply to the outstanding status. Anything
else (noise, a TX wired to RX, replays) looks like silence, and silence means off.
