# Automatic disposal and load-cell investigation

GARBY requests the normal outbound route while idle at its remembered Base
after three valid upper-bin echoes at **40 cm or closer** or two consecutive
calibrated load readings at **4.00 kg or above**. A shorter echo distance
means the trash surface is closer to the bin sensor. Either trigger is
independent of the other sensor. Emergency Stop retains authority during the
entire route. Confirmed Release requires a deliberate new Start.

## What can explain the combined-load reading

- The previous filter gave an old reading 65% weight. Moving from 2.6 kg to a
  true 4.0 kg produced about 3.09 kg on the first update. A stable input should
  have converged to its measured value. The Pi publishes displays at a lower
  cadence than the converter, so capture raw counts to tell how long an
  under-reading lasts.
- The executor also subtracted 0.010 kg after the tare. A calibrated 4.00 kg
  conversion therefore became 3.99 kg before the motion trigger. The new
  calculation is `(raw counts - empty-bin counts) / counts per kg`. The
  display median reaches 4.00 kg on the second 4.00 kg conversion. One
  subthreshold conversion immediately withdraws load confirmation.
- If the reported 3.1 kg persists after settling, the filter and 10 g bias
  cannot account for the full discrepancy. Check for load bypassing the cell
  through a bin edge, platform stop or frame contact, for off-centre binding,
  and for ADC clipping. The HX711 reports its signed 24-bit endpoints when its
  input saturates. The executor treats such samples as unavailable. [Load-cell
  manufacturer mounting guidance](https://www.hbkworld.com/en/knowledge/resource-center/articles/load-application-in-load-cells) ·
  [Avia HX711 datasheet](https://www.mouser.com/pdfdocs/HX711datasheet.pdf)

### Commissioning the installed scale

1. Isolate motor motion and keep Emergency Stop latched for weight measurements.
   Verify the cell's marked rating covers the combined bin, platform and test
   mass. Start with the empty bin and its normal liner installed. Use
   `GARBY_LOAD_CELL_DIAGNOSTICS=1` in the executor build to log the raw counts,
   tare counts, converted kg and median to the executor USB console once per second.
2. Record settled counts for empty, a 1.4 kg bag, a 2.6 kg bag, both together
   and an independently weighed reference near 4.00 kg. Repeat the combined
   and reference loads centred and off-centre. Record empty again after unloading.
3. Compare the combined count change above empty with the sum of the two
   individual changes. If it is additive and repeatable but the kilograms are
   consistently off, set `LOAD_CELL_COUNTS_PER_KG` to
   `(reference counts - empty-bin counts) / reference kg` and recheck the
   other points. If the increments depend on placement or plateau, correct
   the mechanical load path or converter range before changing the calibration
   factor. The existing 100,000 counts/kg value is retained pending measurements.
4. Default boot tare assumes an empty bin. After commissioning, a repeatable
   measured zero can be placed in `LOAD_CELL_EMPTY_COUNTS` for loaded restarts.
   Then verify below, at and above 4 kg with a reference scale and exercise a
   supervised dispatch under the normal motion checks.

## Gas research

**Recommended use for this build** is independent fill and weight dispatch with
gas readings for observation. A confirmed atmospheric hazard should notify
school facilities and keep the robot out of service in that area. The
references below apply to measured concentrations. The source tree has neither
the serial sensor-board firmware nor calibration records that would establish
what its reported values mean. The dashboard's displayed bands are not validated
alarm points.

| Sensor | Evidence and appropriate use |
| --- | --- |
| MQ-4, methane | Winsen lists a 300–10,000 ppm methane detection range under its test conditions. With a calibrated methane detector, **5,000 ppm CH₄ is 10% of the methane lower explosive limit**, an OSHA confined-space hazard reference. Use that as an alarm reference and follow the site's response procedure. Dispatching ordinary GARBY equipment into a potentially flammable atmosphere is inappropriate. [Winsen MQ-4 manual](https://www.winsen-sensor.com/d/files/mq-4-%28ver1_6%29---manual.pdf) · [NIOSH and OSHA methane reference](https://www.osha.gov/sites/default/files/publications/OSHA3843.pdf) · [OSHA hazardous-location equipment](https://www.osha.gov/laws-regs/regulations/standardnumber/1910/1910.307) |
| MQ137, ammonia | Winsen lists 5–500 ppm NH₃ and sensitivity to other amines. For calibrated ammonia in occupied air, NIOSH's occupational references are **25 ppm averaged over up to 10 hours** and **35 ppm averaged over 15 minutes**. Use gas-specific measured exposure and the site's response procedure. A bin-headspace reading does not establish exposure at breathing height. [Winsen MQ137 manual](https://www.winsen-sensor.com/d/files/manual/mq137.pdf) · [NIOSH ammonia exposure references](https://www.cdc.gov/niosh/ershdb/emergencyresponsecard_29750013.html) |
| MQ135, broad response | Winsen documents response to a range of gases including ammonia and benzene-series vapours. There is no universal air-quality ppm value for its output. If used as an odor indicator, evaluate a sustained, repeatable change from a measured baseline against actual bin conditions and common interferents. [Winsen MQ135 manual](https://www.winsen-sensor.com/d/files/manual/mq135.pdf) · [One-year sensor drift study](https://www.nature.com/articles/s41597-025-05993-8) |

For a future odor-based service request, first check board units, heater
conditioning, temperature and humidity response, then compare its recordings
against an appropriate calibrated reference. Establish a clean-bin baseline
and test ordinary waste, moisture and cleaning-product interference in the
installation. Choose a sustained threshold that discriminates those field
events. MQ135 and MQ137 both respond to ammonia, so a count of elevated
channels is weak evidence of independent hazards. Research on household
waste also finds multiple odor compounds and temperature effects. [OSHA
monitor calibration guidance](https://www.osha.gov/publications/shib093013) ·
[Residential waste-bin emissions study](https://www.sciencedirect.com/science/article/pii/S0304389424000578)

## Verification

Software evidence, source and binary hashes, and deployment status are recorded
with this change. [Verification manifest](verification/2026-11-23-automatic-disposal/change-manifest.md)
