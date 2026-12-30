# VL53L1X status and Continue run on the phone — 2026-11-30

The published Android app at tag `most-latest` points to `80a556d`, version code 9.
That revision predates VL53L1X display support. In the newer working source, Map hid the
sensor row when fresh readings and a status field were both absent. Activity listed
the MCU parts without a VL53L1X row. The Android fix shows the sensor status on both
screens and displays a live distance from a fresh map reading. [Published Android release](https://github.com/YAKITORIHOSHI/Garby-Mobile-App/releases/tag/most-latest)

Home previously selected **Release stop** whenever an emergency stop was confirmed.
Home now uses the executor's stop confirmation and the Pi's `canContinue` field to
offer **Continue run** for a resumable route. The phone rechecks permission at
confirmation and submission. A Continue request follows `commands/operator` through
the Pi's existing operator relay to the executor's RAM checkpoint. The controller
acknowledgement confirms the action. Fresh heading and clearance govern movement.

## Robot telemetry and deployment

The executor reports `[TOF:1:...]`. The S3 forwards validated reports over Bluetooth,
and the Pi expires them after 1.6 seconds. `operator.frontRangeState` carries ready,
fault or off even when there is no LiDAR map frame. The phone uses **Not reported**
or **No recent report** when it lacks current status. A fresh **Unavailable** report
means the executor has no usable current front reading.

The Pi now checks the reported firmware against `TOF-20261130` on both controllers.
Its previous expected IDs were from before the ToF work. A live reading needs the
earlier `TOF-20261130` integration in both full sketches and `RasPi/`, plus an
updated Android app. The published robot tag `latest` is `680bc31`, build
`RUNSTART-20261123`. [Published robot release](https://github.com/YAKITORIHOSHI/Garby/releases/tag/latest)

For this follow-up, deploy the complete `RasPi/` directory for the startup diagnostic
change. **MCU upload requirement is None.** If an older build remains installed, the
earlier front-range integration requires **Both** complete sketches,
`BLE_Receiver-Final` and `MAIN_EXECUTOR_CODE`. The installed revisions and physical
sensor readings were unverified. [Deployment and acceptance](../DEPLOYMENT_AND_ACCEPTANCE.md)

## Verification

The startup build-ID test reproduced the mismatch before the edit. All 57 scoped
Pi checks passed. They exercise ready, fault and off reports through the Pi's
parser, report expiry, disconnect and map encoding. The real Pi relay rejects Continue
without a saved route and keeps the stop latched until the matching executor ACK.
All 27 cross-repository Firebase contract tests passed.
Android tests separately reproduced the two display defects and verified the fix
in the external app checkout. Robot logs and source hashes are under
`artifacts/verification/2026-11-30-front-range-and-continue/`.
