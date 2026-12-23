#!/usr/bin/env python3
"""Bench test for the failsafe unit, with no kiln controller running.

Plays the part of the controller on a serial port so the Pico can be tried
on its own (with an LED on the relay pin, never the real contactor first).

    python failsafe/bench.py /dev/ttyACM0           # a USB cable to the Pico's
                                                      # UART via an adapter
    python failsafe/bench.py /dev/serial0 --off-after 60
    python failsafe/bench.py /dev/serial0 --silent-after 30

Needs pyserial. Prints what the Pico reports and what it was told.
"""

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "lib"))
from failsafe import FailsafeLink  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("port")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--off-after", type=float, help="seconds, then answer 'off'")
    parser.add_argument(
        "--silent-after", type=float, help="seconds, then stop answering"
    )
    args = parser.parse_args()

    link = FailsafeLink(port=args.port, baud=args.baud)
    link.start()
    began = time.monotonic()
    silenced = off_sent = False
    last = None
    try:
        while True:
            elapsed = time.monotonic() - began
            if (
                args.off_after is not None
                and elapsed >= args.off_after
                and not off_sent
            ):
                print("%6.1fs  request_off" % (elapsed))
                link.request_off("bench")
                off_sent = True
            if (
                args.silent_after is not None
                and elapsed >= args.silent_after
                and not silenced
            ):
                print(
                    "%6.1fs  going silent (the unit should cut the power in ~10 s)"
                    % (elapsed)
                )
                link.stop()
                silenced = True
            temp, fault, _ = link.thermocouple()
            snap = link.snapshot()
            now = (link.link_ok(), link.power(), link.latched(), temp, fault, snap["why"])
            if now != last:
                print(
                    "%6.1fs  link=%s unit power=%s cutting=%s  tc=%s fault=%s last off: %s"
                    % ((elapsed,) + now)
                )
                last = now
            time.sleep(0.2)
    except KeyboardInterrupt:
        link.stop()


if __name__ == "__main__":
    main()
