# Kiln failsafe unit: Raspberry Pi Pico, MicroPython.
#
# Switches the main power of the kiln. The ONLY way to switch it on is the
# ON button on this unit. It switches it off when
#   - the OFF button is pressed,
#   - the kiln controller (the Raspberry Pi) answers "off" or sends "off",
#   - 5 status messages in a row (10 seconds) get no answer,
#   - its own thermocouple reads TC_MAX_C (1260 C) or more,
#   - its own thermocouple gives no valid reading for 5 seconds,
#   - anything at all goes wrong in this program.
#
# It has its own thermocouple (a MAX31855 breakout on SPI0, nothing shared
# with the controller) and reports the reading in every status. The limit
# is fixed here and the controller cannot change it. ON is refused while the
# thermocouple is missing, faulty or at the limit.
#
# Copy this file to the Pico as main.py. See failsafe/README.md.
#
# Protocol (one frame per line, 115200 8N1), identical to lib/failsafe.py:
#   $PICO,<on|off>,<seq>,<temp>,<why>*<CS>   this unit -> controller, every 2 s
#   $PI,<on|off>,<seq>*<CS>                   controller -> this unit, the answer
# temp: degrees C with 2 decimals, or OC / SCG / SCV / ERR / NONE / NA when
# there is no valid reading. why: why the power last went off (none, button,
# pi, link, hot, tc).
# CS = XOR of the bytes between $ and *, two upper case hex digits.

import time

# ---- wiring and timing: change here, nowhere else ----------------------

PIN_UART_TX = 0  # GP0, to the Pi's RX (GPIO15, pin 10)
PIN_UART_RX = 1  # GP1, to the Pi's TX (GPIO14, pin 8)
PIN_BTN_ON = 10  # GP10, button to GND (internal pull-up)
PIN_BTN_OFF = 11  # GP11, button to GND (internal pull-up)
PIN_LED_ON = 12  # GP12, via a resistor, lit while the power is on
PIN_LED_OFF = 13  # GP13, via a resistor, lit while the power is off
PIN_RELAY = 15  # GP15, drives the relay that switches the main power
TC_ENABLED = True  # False: no thermocouple fitted, no limit, reports NA
PIN_TC_SCK = 18  # GP18, SPI0 SCK to the MAX31855 CLK
PIN_TC_MISO = 16  # GP16, SPI0 RX to the MAX31855 DO
PIN_TC_CS = 17  # GP17, to the MAX31855 CS  (GP19, SPI0 TX, is left unused)
RELAY_ACTIVE_HIGH = True  # False for a relay board that switches on a low input
BAUD = 115200

STATUS_PERIOD_MS = 2000  # a status goes out every 2 seconds
MAX_UNANSWERED = 5  # this many statuses in a row without answer: power off
REPLY_TIMEOUT_MS = 500  # a status is "unanswered" this long after it was sent
LINK_TIMEOUT_MS = 10000  # and never more than this long since the last answer
LINK_FRESH_MS = 4500  # the ON button needs an answer this recent
LOCKOUT_MS = 2500  # no switching on this long after switching off (see README)
DEBOUNCE_MS = 50
REFUSE_BLINK_MS = 900  # the OFF led blinks this long when ON is refused
WDT_MS = 5000  # hardware watchdog: a hung program resets the Pico
MAX_LINE = 80

TC_MAX_C = 1260  # FIXED over-temperature limit, degrees C
TC_HOT_READS = 3  # this many reads in a row at the limit: power off
TC_PERIOD_MS = 250  # the thermocouple is read this often
TC_STALE_MS = 5000  # no valid reading for this long: power off
TC_ON_FRESH_MS = 2000  # ON needs a valid reading this recent
TC_REPORT_FRESH_MS = 1500  # a status reports a reading only if this recent
TC_MIN_C = -100  # outside these two a reading is garbage, not a temperature
TC_MAX_VALID_C = 1800
TC_MEDIAN = 5  # a status reports the median of the last 5 valid reads

# ---- protocol -----------------------------------------------------------


def checksum(body):
    value = 0
    for byte in body:
        value ^= byte
    return value


def encode_frame(sender, state, seq, extras=()):
    body = "%s,%s,%d" % (sender, state, seq)
    for extra in extras:
        body += "," + extra
    return ("$%s*%02X\n" % (body, checksum(body.encode()))).encode()


def parse_frame(line):
    """-> (sender, state, seq) or None. never raises."""
    try:
        line = line.strip()
        if not line.startswith(b"$"):
            return None
        star = line.rfind(b"*")
        if star < 0:
            return None
        body = line[1:star]
        given = line[star + 1 :].decode()
        if len(given) != 2:
            return None
        for char in given:
            if char not in "0123456789ABCDEF":
                return None
        if int(given, 16) != checksum(body):
            return None
        parts = body.decode().split(",")
        if len(parts) < 3 or not parts[2].isdigit():
            return None
        sender, state, seq = parts[0], parts[1], int(parts[2])
        if sender not in ("PICO", "PI") or state not in ("on", "off"):
            return None
        # a status carries the thermocouple reading and the reason for the
        # last power off as two more fields, nothing else has any
        if len(parts) != (5 if sender == "PICO" else 3):
            return None
        if seq < 0 or seq > 65535:
            return None
        return sender, state, seq
    except Exception:
        return None


# ---- the thermocouple ---------------------------------------------------


def decode_max31855(raw):
    """4 bytes from a MAX31855 -> (temperature C, None) or (None, code)
    with code OC (open), SCG (shorted to ground), SCV (shorted to supply)
    or ERR (the word cannot be a MAX31855 reading: no chip, no wire)."""
    try:
        word = int.from_bytes(raw, "big")
        if len(raw) != 4 or word == 0 or word == 0xFFFFFFFF:
            return None, "ERR"  # a floating or stuck data line
        if word & 0x00020008:
            return None, "ERR"  # reserved bits, always 0 in a real reading
        if word & 0x10000:
            for bit, code in ((1, "OC"), (2, "SCG"), (4, "SCV")):
                if word & bit:
                    return None, code
            return None, "ERR"
        value = (word >> 18) & 0x3FFF
        if value & 0x2000:
            value -= 0x4000
        temp = value * 0.25
        if temp < TC_MIN_C or temp > TC_MAX_VALID_C:
            return None, "ERR"
        return temp, None
    except Exception:
        return None, "ERR"


# ---- the unit -----------------------------------------------------------


class Button:
    """debounced press detector for an input that reads True while pressed"""

    def __init__(self):
        self.pressed = False  # debounced level
        self._raw = False
        self._since = None  # set by the first update
        self._armed = False  # set once the button has been seen released

    def update(self, raw, now):
        """-> True once, on the debounced transition to pressed. A button
        that was already down when the unit started (stuck, shorted, held)
        is never a press: it has to be seen released first."""
        if self._since is None:
            self._since = now
        if raw != self._raw:
            self._raw = raw
            self._since = now
            return False
        if raw != self.pressed and time.ticks_diff(now, self._since) >= DEBOUNCE_MS:
            self.pressed = raw
            return raw and self._armed
        if not raw and time.ticks_diff(now, self._since) >= DEBOUNCE_MS:
            self._armed = True
        return False


class FailsafeUnit:
    """all the behaviour, with the hardware handed in so it can be tested:

    uart:        any(), read(), write(bytes)
    relay_write: function(bool), True switches the main power on
    leds_write:  function(on_led, off_led)
    tc_read:     function() -> the 4 bytes of a MAX31855, or None for a unit
                 without a thermocouple (no limit then, and ON is not gated)
    """

    def __init__(self, uart, relay_write, leds_write, now, log=print, tc_read=None):
        self.uart = uart
        self.tc_read = tc_read  # function() -> 4 raw bytes, None: no thermocouple
        self.relay_write = relay_write
        self.leds_write = leds_write
        self.log = log
        self.power_on = False
        self.btn_on = Button()
        self.btn_off = Button()
        self._buf = b""
        self._seq = 0
        self._outstanding = (
            None  # [seq, sent_at, counted_as_missed] of the last status, until answered
        )
        self._unanswered = 0
        self._permit = False  # the last answer was "on"
        self._last_answer = None  # when the last valid answer arrived
        self._next_status = now
        self._lockout_until = now
        self._refuse_until = now
        self._tc_next = now
        self._tc_recent = []  # last valid reads
        self._tc_last_good = None  # when the last valid read was
        self._tc_code = "NONE"  # why there is no valid read, if there is none
        self._hot = 0  # reads in a row at or over the limit
        self.why = "none"  # why the power last went off
        # the very first thing, whatever happened before: power off
        self.relay_write(False)
        self._show(now)

    # -- actions --

    def switch_off(self, why, now, code="pi"):
        """power off, immediately and always. relay first, the rest after"""
        self.relay_write(False)
        if self.power_on:
            self.log("POWER OFF: " + why)
            self.power_on = False
            self.why = code
            self._lockout_until = time.ticks_add(now, LOCKOUT_MS)
            self.send_status(now)  # tell the controller now, not in 2 s

    def try_switch_on(self, now):
        fresh = self._last_answer is not None and (
            time.ticks_diff(now, self._last_answer) <= LINK_FRESH_MS
        )
        locked = time.ticks_diff(now, self._lockout_until) < 0
        if self.power_on:
            return
        if (
            not (self._permit and fresh)
            or locked
            or self.btn_off.pressed
            or not self._tc_ok(now)
        ):
            # the controller has not said "on" lately, or the power was
            # only just switched off: refuse, and say so with the led
            self.log("ON refused")
            self._refuse_until = time.ticks_add(now, REFUSE_BLINK_MS)
            return
        self._unanswered = 0
        self.power_on = True
        self.why = "none"
        self.relay_write(True)
        self.log("POWER ON")
        self.send_status(now)

    def send_status(self, now):
        self._seq = (self._seq % 65535) + 1  # 1..65535, 0 is reserved for commands
        state = "on" if self.power_on else "off"
        self.uart.write(
            encode_frame("PICO", state, self._seq, (self.tc_field(now), self.why))
        )
        self._outstanding = [self._seq, now, False]
        self._next_status = time.ticks_add(now, STATUS_PERIOD_MS)

    # -- the thermocouple --

    def _tc_poll(self, now):
        """read it, keep the books, and cut the power if it reads too hot
        or has stopped giving readings. this limit is fixed and does not
        depend on the controller in any way"""
        if self.tc_read is None or time.ticks_diff(now, self._tc_next) < 0:
            return
        self._tc_next = time.ticks_add(now, TC_PERIOD_MS)
        try:
            temp, code = decode_max31855(self.tc_read())
        except Exception:
            temp, code = None, "ERR"
        if temp is None:
            self._tc_code = code
            self._hot = 0
        else:
            self._tc_code = None
            self._tc_last_good = now
            self._tc_recent.append(temp)
            if len(self._tc_recent) > TC_MEDIAN:
                del self._tc_recent[0]
            self._hot = self._hot + 1 if temp >= TC_MAX_C else 0
        if not self.power_on:
            return
        if self._hot >= TC_HOT_READS:
            self.switch_off(
                "over temperature, %d C" % int(self._tc_recent[-1]), now, "hot"
            )
        elif self._tc_last_good is None or (
            time.ticks_diff(now, self._tc_last_good) >= TC_STALE_MS
        ):
            self.switch_off(
                "no thermocouple reading for %d s" % (TC_STALE_MS // 1000), now, "tc"
            )

    def _tc_ok(self, now):
        """may the power be switched on, as far as the thermocouple goes"""
        if self.tc_read is None:
            return True
        return (
            self._tc_last_good is not None
            and time.ticks_diff(now, self._tc_last_good) <= TC_ON_FRESH_MS
            and self._hot == 0
            and self._tc_recent[-1] < TC_MAX_C
        )

    def tc_field(self, now):
        """what a status reports: the temperature, or why there is none"""
        if self.tc_read is None:
            return "NA"
        if self._tc_last_good is not None and (
            time.ticks_diff(now, self._tc_last_good) <= TC_REPORT_FRESH_MS
        ):
            ordered = sorted(self._tc_recent)
            return "%.2f" % ordered[len(ordered) // 2]
        return self._tc_code or "ERR"

    # -- input --

    def _handle_line(self, line, now):
        frame = parse_frame(line)
        if frame is None or frame[0] != "PI":
            return
        _, state, seq = frame
        if state == "off":
            # a command, valid whatever its sequence number. it also
            # proves the controller is there
            self._permit = False
            self._answered(now)
            self.switch_off("controller said off", now, "pi")
            return
        # "on" only counts as the answer to the status that is outstanding
        if self._outstanding is not None and seq == self._outstanding[0]:
            self._permit = True
            self._answered(now)

    def _answered(self, now):
        self._outstanding = None
        self._unanswered = 0
        self._last_answer = now

    def _read(self, now):
        if self.uart.any():
            data = self.uart.read()
            if data:
                self._buf += data
        while b"\n" in self._buf:
            line, _, self._buf = self._buf.partition(b"\n")
            self._handle_line(line, now)
        if len(self._buf) > MAX_LINE:
            self._buf = b""  # no newline in sight: line noise

    # -- the loop body --

    def poll(self, now, on_pressed, off_pressed):
        """call every few milliseconds with the raw button levels"""
        on_edge = self.btn_on.update(on_pressed, now)
        self.btn_off.update(off_pressed, now)

        # OFF wins over everything and also holds the power off while held
        if self.btn_off.pressed or off_pressed:
            self.switch_off("OFF button", now, "button")
        self._read(now)
        self._tc_poll(now)

        if (
            self._outstanding is not None
            and not self._outstanding[2]
            and time.ticks_diff(now, self._outstanding[1]) >= REPLY_TIMEOUT_MS
        ):
            # counted once. a late answer is still accepted and clears it
            self._outstanding[2] = True
            self._unanswered += 1
        if self.power_on:
            if self._unanswered >= MAX_UNANSWERED:
                self.switch_off(
                    "%d statuses unanswered" % self._unanswered, now, "link"
                )
            elif (
                self._last_answer is None
                or time.ticks_diff(now, self._last_answer) >= LINK_TIMEOUT_MS
            ):
                self.switch_off(
                    "no answer for %d s" % (LINK_TIMEOUT_MS // 1000), now, "link"
                )

        if on_edge and not off_pressed:
            self.try_switch_on(now)

        if time.ticks_diff(now, self._next_status) >= 0:
            self.send_status(now)

        # the relay follows power_on on every pass, so a glitch cannot
        # leave it in a state this program does not know about
        self.relay_write(self.power_on)
        self._show(now)

    def _show(self, now):
        blink = time.ticks_diff(self._refuse_until, now) > 0
        off_led = (not self.power_on) and (not blink or (now // 150) % 2 == 0)
        self.leds_write(self.power_on, off_led)


# ---- hardware -----------------------------------------------------------


def main():
    from machine import Pin, SPI, UART, WDT
    import machine

    # first, before anything else can fail: the relay is off
    relay_off = 0 if RELAY_ACTIVE_HIGH else 1
    relay = Pin(PIN_RELAY, Pin.OUT, value=relay_off)

    def relay_write(on):
        relay.value((1 if on else 0) if RELAY_ACTIVE_HIGH else (0 if on else 1))

    try:
        uart = UART(
            0, baudrate=BAUD, tx=Pin(PIN_UART_TX), rx=Pin(PIN_UART_RX), timeout=0
        )
        btn_on = Pin(PIN_BTN_ON, Pin.IN, Pin.PULL_UP)
        btn_off = Pin(PIN_BTN_OFF, Pin.IN, Pin.PULL_UP)
        led_on = Pin(PIN_LED_ON, Pin.OUT, value=0)
        led_off = Pin(PIN_LED_OFF, Pin.OUT, value=1)

        def leds_write(on, off):
            led_on.value(1 if on else 0)
            led_off.value(1 if off else 0)

        tc_read = None
        if TC_ENABLED:
            tc_cs = Pin(PIN_TC_CS, Pin.OUT, value=1)
            tc_spi = SPI(
                0,
                baudrate=1000000,
                polarity=0,
                phase=0,
                sck=Pin(PIN_TC_SCK),
                miso=Pin(PIN_TC_MISO),
            )

            def tc_read():
                tc_cs.value(0)
                try:
                    return tc_spi.read(4)
                finally:
                    tc_cs.value(1)

        unit = FailsafeUnit(
            uart, relay_write, leds_write, time.ticks_ms(), tc_read=tc_read
        )
        wdt = WDT(timeout=WDT_MS)
        while True:
            wdt.feed()
            # buttons pull to ground: pressed reads 0
            unit.poll(time.ticks_ms(), btn_on.value() == 0, btn_off.value() == 0)
            time.sleep_ms(5)
    except BaseException as error:
        relay_write(False)
        print("FAILSAFE UNIT STOPPED, power off:", repr(error))
        if isinstance(error, Exception):
            time.sleep_ms(200)
            machine.reset()
        raise  # Ctrl-C at the REPL: power stays off


if __name__ == "__main__":
    main()
