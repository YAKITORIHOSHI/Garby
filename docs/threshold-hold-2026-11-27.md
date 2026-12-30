# Automatic disposal after ten seconds at threshold

On November 27 the owner asked for bin, gas and weight to each remain at their
trigger for 10 seconds before GARBY dispatches automatically. The bin level was
also to be checked every three seconds, with at least three confirming reads.
An armed robot at Base can dispatch with its app and monitor closed.

## What the previous software did

At 19:44:51 the Pi received the bin-level alarm from the executor. The next log
line showed the dispatch blocker as **GARBY stopped on the way**. The saved place
was `IN_TRANSIT` with source `RETURNING`, written at 16:54:31 by the Pi's clock.
The phone emergency stop ended the return at 16:56:07 in the long hallway.
Release at 16:56:22 left GARBY idle without a completed return. The Pi shut
down at 16:56:46. A bin alarm can sound in this state, and automatic dispatch
waits for an armed robot at Base. This is the same route policy for gas and
weight. [Log excerpt](../artifacts/threshold-hold-2026-11-27/evidence/field-threshold-log.txt)

Before this change, three quick echoes, three quick gas reports or two weight
conversions could qualify a sensor. Claude's `hold10` work copy added an executor
timer. A reproduced case showed that the Pi can continue reporting a full bin
through repeated no-echo reports and keep `GAS=1` when gas has fallen from 700 to
640. Both flags remained high at the ten-second mark. They describe alarm
hysteresis, so elapsed time on those flags could not establish a measured hold.

## Measurement and dispatch

| Source | Evidence for the 10 s span |
| --- | --- |
| Bin level | Fresh echoes at 40 cm or closer. The Pi selects one for confirmation at least 3 s after the previous check. It requires at least three checks and an echo at least 10 s after the first. At an exact three-second cadence, that is the 12 s check. A far or missing echo on any report breaks the streak. |
| Gas | One channel at 700 or higher throughout, or overlapping evidence from all three at MQ4 400, MQ135 500 and MQ137 400 or higher. These are the board's reported units. Heater warm-up ends before any acquisition can enter the span. |
| Weight | Raw HX711 conversions at or above 4.00 kg throughout. The executor measures between conversions and clears the streak on a lower or invalid sample or a gap over 1 s. |

The Pi applies the echo cadence to incoming UART reports. The sensor board's
own firmware is outside this tree. Both bin and gas use the existing eight-second
per-sensor serial liveness window. A reading below the trigger, an invalid reading
or an expired stream breaks the affected qualification. Each span ends at a
real acquisition, so polling or resending the last reading cannot complete it.

`SENSOR` carries `Q=<bin><gas>` to the executor at the GATT write. `US` and `GAS`
retain their alarm hysteresis, including the bounded full-bin no-echo hold.
The S3 relays the frame with its existing session and age checks. Alarms can
sound wherever GARBY is, including with the stop latched. The executor
rechecks qualification, recency of the Pi's offer and the usual gates
before dispatching from Base after the 4 s warning.

## Deployment

The matching Pi and executor sources use `HOLD10-20261127`. The Pi service runs
the full `RasPi/` directory directly from this tree after its next start.
**MCU upload requirement is Executor only**, for the complete `MAIN_EXECUTOR_CODE`
sketch. The earlier `STARTUP-20261127` executor changes are included in that
sketch. The last read-only check observed the Pi running `STARTUP-20261127` and
the bridge reporting `RUNSTART-20261123`. The executor had not reported its build.

[Deployment and acceptance](../DEPLOYMENT_AND_ACCEPTANCE.md#ten-second-automatic-disposal-thresholds--2026-11-27) ·
[Verification and hashes](../artifacts/threshold-hold-2026-11-27/VERIFICATION.md)
