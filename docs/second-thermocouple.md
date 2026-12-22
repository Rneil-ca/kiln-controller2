Second thermocouple (optional cross-check)
==========================================

A single thermocouple cannot tell you when it is wrong. A loose junction,
drift, or a probe that has slid out of the kiln all read as a perfectly
plausible temperature, and the controller keeps heating on it. A second
thermocouple in a different spot catches that: if the two disagree by more
than a limit you choose, the firing is aborted.

The first thermocouple still does all the controlling. The second one only
watches.

Wiring
------

Use a second breakout board of the same type (MAX31855 or MAX31856). It
shares the SPI wires with the first one (clock, MISO, MOSI, power, ground).
Only the chip select (CS) wire is its own: connect it to a free GPIO pin.

Config
------

In `config.py`, set the pin the second CS is wired to (next to `spi_cs`):

    spi_cs2 = board.D5

and choose how far apart the two may read, in your display scale
(`temp_scale`):

    thermocouple_max_difference = 100

Pick a value wide enough that a normal ramp does not trip it. The probes sit
in different places in the kiln and will not agree exactly. Watch
`temperature2` against `temperature` over a few firings before tightening it.

| setting | meaning |
| --- | --- |
| `spi_cs2` | chip select pin of the second thermocouple. Not set = feature off. |
| `thermocouple_max_difference` | abort if the two differ by more than this many degrees. `0` = do not compare, only watch the second one's health. |
| `ignore_tc_mismatch` | log and alert, but keep firing. |
| `thermocouple_type_2` | MAX31856 only: thermocouple type of the second one, if different from `thermocouple_type`. |

What stops a firing
-------------------

- The two readings differ by more than `thermocouple_max_difference`
  (alert `tc_mismatch`).
- The second thermocouple has no valid reading for
  `emergency_stale_reading_seconds`, or reports too many read errors
  (alert `tc_failure`, same `ignore_tc_*` switches as the first one). A
  second sensor that has gone quiet can no longer vouch for the first.
- Either thermocouple reaches `emergency_shutoff_temp`.

A run will not start, and an automatic restart will not resume, until both
thermocouples have produced a reading.

Notes
-----

- `thermocouple_offset` calibrates the first thermocouple only. Readings
  are compared as the sensors report them.
- The second reading is available as `temperature2` in the status sent over
  the websocket and API.
- It is recorded with every sample in `db/firings.db` (column `temp2`), so the
  overview graph's second line is rebuilt from the database when the page is
  reloaded or reconnects. A database from an earlier version gets the column
  added in place; existing firings are kept. Firings made without a second
  thermocouple simply have no second line. The CSV export does not include it.
- A mismatch only stops the controller. It cannot cut power if the relay is
  stuck closed, so keep an independent hardware over-temperature cutoff.
