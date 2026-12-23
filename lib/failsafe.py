"""Serial link to the failsafe unit: a Raspberry Pi Pico that switches the
kiln's main power (see failsafe/README.md).

The Pico sends its status ("on" or "off", the state of its main power
relay) every 2 seconds. This module answers every status with "on" (the
controller is fine, power may stay on) or "off" (cut the power). The Pico
also cuts the power by itself when 5 statuses in a row go unanswered, so
this controller stopping, hanging or being unplugged all end the same way.

Wire format, one frame per line, 115200 8N1:

    $PICO,<on|off>,<seq>,<temp>,<why>*<CS>   Pico -> controller   status
    $PI,<on|off>,<seq>*<CS>                  controller -> Pico   reply / command

temp is the reading of the Pico's own thermocouple in degrees C (the Pico
cuts the power by itself at 1260 C), or OC / SCG / SCV / ERR / NONE / NA when
it has none. The controller uses it as its second thermocouple. why says why
the power last went off: none, button, pi, link, hot or tc.

CS is the XOR of every byte between "$" and "*" as two upper case hex
digits. A reply carries the sequence number of the status it answers.
Frames that fail the checksum, name the wrong sender or carry a stale
sequence number are ignored, so line noise or a TX wired back to RX can
only ever look like silence, and silence means power off.

"Off" is sticky. request_off() (a firing finished or failed) makes every
reply "off" until the Pico reports that it really is off. Only then does
the controller go back to answering "on", which is what lets the operator
switch the power on again with the button on the Pico. Nothing in this
module, or anywhere else on the controller, can switch the power on.
"""

import logging
import threading
import time

log = logging.getLogger(__name__)

SENDER_PICO = "PICO"
SENDER_PI = "PI"


def checksum(body):
    """XOR of the bytes of a frame body (the text between $ and *)"""
    value = 0
    for byte in body.encode("ascii"):
        value ^= byte
    return value


def encode_frame(sender, state, seq, extras=()):
    """-> bytes, e.g. b'$PI,on,7*2F\\n'"""
    body = "%s,%s,%d" % (sender, state, seq)
    for extra in extras:
        body += "," + extra
    return ("$%s*%02X\n" % (body, checksum(body))).encode("ascii")


def _parse(line):
    """-> (sender, state, seq, extras) or None. never raises."""
    try:
        text = line.decode("ascii").strip()
        if not text.startswith("$") or "*" not in text:
            return None
        body, _, given = text[1:].rpartition("*")
        if len(given) != 2 or any(c not in "0123456789ABCDEF" for c in given):
            return None
        if int(given, 16) != checksum(body):
            return None
        parts = body.split(",")
        if len(parts) < 3:
            return None
        sender, state, seq = parts[:3]
        if sender not in (SENDER_PICO, SENDER_PI) or state not in ("on", "off"):
            return None
        # only a status has more fields: the reading and the reason
        if len(parts) != (5 if sender == SENDER_PICO else 3):
            return None
        if not (seq.isascii() and seq.isdigit()):
            return None
        seq = int(seq)
        if not 0 <= seq <= 65535:
            return None
        return sender, state, seq, parts[3:]
    except (UnicodeError, ValueError):
        return None


def parse_frame(line):
    """-> (sender, state, seq), or None for anything that is not a valid
    frame. never raises."""
    frame = _parse(line)
    return None if frame is None else frame[:3]


TC_FAULTS = ("OC", "SCG", "SCV", "ERR", "NONE", "NA")
WHY = ("none", "button", "pi", "link", "hot", "tc")
TC_RANGE_C = (-100.0, 1800.0)


def parse_reading(field):
    """the temperature field of a status -> (celsius, None) or (None, code)"""
    if field in TC_FAULTS:
        return None, field
    try:
        if not (
            field.isascii() and field.replace("-", "", 1).replace(".", "", 1).isdigit()
        ):
            return None, "ERR"
        value = float(field)
    except ValueError:
        return None, "ERR"
    if not TC_RANGE_C[0] <= value <= TC_RANGE_C[1]:
        return None, "ERR"
    return value, None


class FailsafeLink(threading.Thread):
    """answers the failsafe unit and tracks what it reports.

    healthy: optional callable returning (ok, reason). while it says not
    ok every reply is "off". an exception counts as not ok. the oven uses
    it to make a stalled control loop stop answering "on".

    serial_factory: callable returning an open serial-like object
    (read(n), write(b), in_waiting, close()). default opens the port with
    pyserial. injectable so tests need no hardware.
    """

    MAX_FRAME = 80  # bytes; longer than any frame, so line noise cannot grow the buffer

    def __init__(
        self,
        port="/dev/serial0",
        baud=115200,
        link_timeout=10.0,
        healthy=None,
        serial_factory=None,
        clock=time.monotonic,
        reconnect_delay=5.0,
    ):
        threading.Thread.__init__(self)
        self.daemon = True
        self.port = port
        self.baud = baud
        self.link_timeout = float(link_timeout)
        self.healthy = healthy
        self.clock = clock
        self.reconnect_delay = reconnect_delay
        self._serial_factory = serial_factory or self._open_pyserial
        self._ser = None
        self._next_open = 0.0
        self._rx = b""
        self._io_lock = threading.Lock()
        self._lock = threading.Lock()
        self._latch = None  # reason the power must be cut, until the Pico reports off
        self._push_off = False  # an unsolicited "off" is waiting to be sent
        self._pico_state = None
        self._pico_why = None
        self._tc_temp = None  # the Pico's thermocouple, celsius
        self._tc_fault = None  # why there is no reading, if there is none
        self._tc_good_at = None
        # called as on_thermocouple(celsius or None, fault or None) for
        # every status, outside the lock
        self.on_thermocouple = None
        self._last_rx = None
        self._stopping = threading.Event()

    # ---- what the controller asks of the link -------------------------

    def request_off(self, reason="requested", flush=False):
        """cut the main power. never blocks on the serial port (it is
        called with oven locks held, from the watchdog thread and while
        the process exits): it records the request and the link thread
        sends it within 0.1 s. flush=True sends it from the calling
        thread, for the last moments of the process."""
        with self._lock:
            if self._latch is None:
                log.warning("failsafe: cutting main power: %s" % (reason))
            self._latch = reason or "requested"
            self._push_off = True
        if flush:
            self._send_pending_off()

    def release(self):
        """forget a request_off() whose reason turned out not to apply
        (a restart that failed). does not switch anything on."""
        with self._lock:
            self._latch = None
            self._push_off = False

    def link_ok(self):
        """the failsafe unit has been heard from within link_timeout"""
        with self._lock:
            last = self._last_rx
        return last is not None and (self.clock() - last) <= self.link_timeout

    def power(self):
        """ "on", "off", or None before the first status"""
        with self._lock:
            return self._pico_state

    def latched(self):
        with self._lock:
            return self._latch

    def permit(self):
        """(ok, reason): may a firing run? needs the unit to be heard, its
        power on, and nothing pending that cuts it"""
        if not self.link_ok():
            return False, "no contact with the failsafe unit"
        if self.power() != "on":
            return False, "main power is off, press ON on the failsafe unit"
        latch = self.latched()
        if latch is not None:
            return False, "main power is being cut (%s)" % (latch)
        ok, why = self._health()
        if not ok:
            return False, why
        return True, None

    def thermocouple(self):
        """-> (the last valid reading in celsius or None, the fault of the
        latest status or None, seconds since that valid reading or None if
        there never was one)"""
        with self._lock:
            good = self._tc_good_at
            age = None if good is None else self.clock() - good
            return self._tc_temp, self._tc_fault, age

    def snapshot(self):
        """state for the status page"""
        with self._lock:
            last = self._last_rx
            return {
                "link": last is not None and (self.clock() - last) <= self.link_timeout,
                "power": self._pico_state,
                "cutting": self._latch,
                "why": self._pico_why,
                "tc_fault": self._tc_fault,
            }

    # ---- internals ----------------------------------------------------

    def _health(self):
        if self.healthy is None:
            return True, None
        try:
            ok, why = self.healthy()
        except Exception:
            log.error("failsafe: health check failed", exc_info=True)
            return False, "health check failed"
        return bool(ok), why

    def _reply_state(self):
        ok, why = self._health()
        with self._lock:
            if self._latch is None and not ok:
                # a controller that is not healthy does not keep the power
                # on. sticky like any other request_off()
                log.error("failsafe: cutting main power: %s" % (why))
                self._latch = why or "controller not healthy"
            return "off" if self._latch is not None else "on"

    def _open_pyserial(self):
        import serial  # only needed when the failsafe unit is enabled

        return serial.Serial(self.port, self.baud, timeout=0.1, write_timeout=1)

    def _open(self):
        if self.clock() < self._next_open:
            return False
        try:
            self._ser = self._serial_factory()
            self._rx = b""
            log.info("failsafe: opened %s" % (self.port))
            return True
        except Exception as e:
            self._ser = None
            self._next_open = self.clock() + self.reconnect_delay
            log.error("failsafe: cannot open %s: %s" % (self.port, e))
            return False

    def _close(self):
        with self._io_lock:
            try:
                if self._ser is not None:
                    self._ser.close()
            except Exception:
                pass
            self._ser = None
        self._next_open = self.clock() + self.reconnect_delay

    def _write(self, frame):
        with self._io_lock:
            if self._ser is None:
                return False
            try:
                self._ser.write(frame)
                return True
            except Exception as e:
                log.error("failsafe: write failed: %s" % (e))
                ser, self._ser = self._ser, None
                try:
                    ser.close()
                except Exception:
                    pass
                self._next_open = self.clock() + self.reconnect_delay
                return False

    def _send_pending_off(self):
        with self._lock:
            pending, self._push_off = self._push_off, False
        if pending:
            # seq 0: not an answer to anything, just a command. the Pico
            # obeys any valid "off" whatever its sequence number
            self._write(encode_frame(SENDER_PI, "off", 0))

    def _on_line(self, line):
        frame = _parse(line)
        if frame is None or frame[0] != SENDER_PICO:
            return
        _, state, seq, extras = frame
        temp, fault = parse_reading(extras[0])
        why = extras[1] if extras[1] in WHY else None
        with self._lock:
            self._pico_state = state
            self._pico_why = why
            self._last_rx = self.clock()
            self._tc_fault = fault
            if temp is not None:
                self._tc_temp = temp
                self._tc_good_at = self._last_rx
        callback = self.on_thermocouple
        if callback is not None:
            try:
                callback(temp, fault)
            except Exception:
                log.error("failsafe: thermocouple callback failed", exc_info=True)
        reply = self._reply_state()
        self._write(encode_frame(SENDER_PI, reply, seq))
        if state == "off":
            with self._lock:
                # the Pico confirms it is off, so a request to cut the
                # power has been carried out. from the next status on the
                # answer is "on" again and the operator can switch on.
                if self._latch is not None:
                    log.info("failsafe: main power is off (%s)" % (self._latch))
                self._latch = None

    def step(self):
        """one pass: send anything urgent, read what arrived, answer it.
        run() calls this forever; tests call it directly."""
        if self._ser is None and not self._open():
            return
        self._send_pending_off()
        try:
            waiting = getattr(self._ser, "in_waiting", 0)
            chunk = self._ser.read(waiting if waiting else 1)
        except Exception as e:
            log.error("failsafe: read failed: %s" % (e))
            self._close()
            return
        if not chunk:
            return
        self._rx += chunk
        while b"\n" in self._rx:
            line, _, self._rx = self._rx.partition(b"\n")
            self._on_line(line)
        if len(self._rx) > self.MAX_FRAME:
            self._rx = b""

    def stop(self):
        self._stopping.set()

    def run(self):
        while not self._stopping.is_set():
            try:
                self.step()
            except Exception:
                log.error("failsafe: link error", exc_info=True)
                time.sleep(0.5)
            if self._ser is None:
                time.sleep(0.2)
