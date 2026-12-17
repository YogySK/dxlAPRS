# dxlAPRS Fork — Changes & Future Work

This fork (`YogySK/dxlAPRS`) adds extended JSON output fields for the YogyTracker ecosystem.

## Completed Changes

### Extended JSON Output (sondeaprs.c/sondeaprs.h)
- **EXTDATA struct**: Added `fstate`, `bk`, `tmphum`, `ozonExtV`, `mesok`, `ozonInstType`, `ozonInstNum`, `imetTi`, `imetTp`, `imetTu`, `dewp`
- **wrcsv JSON**: All EXTDATA fields emitted in appropriate nested objects (`ptu{}`, `aux{}`, top-level)
- **All decoder reset blocks** updated with new field initialization

### RS41 (existing support, enhanced)
- `fstate`: the raw low byte of the 0x79 status flags, not an enumeration. Bit 0 = in flight, bit 1 = descent, so 0 = ground, 1 = ascent, 3 = descent; other bits can be set as well, so consumers must test bits 0 and 1.
- `bk` (burst-kill armed)
- `tmphum` → `ptu.th` (humidity sensor temperature)
- `ptu.h` humidity: RH2 by default, limited to 0..100; `ptu.hraw` (value before limiting) only when it is outside 0..100 after rounding to 0.1. See "RS41 Humidity" below
- `cal` (calibration percent)
- RS41 never emits `hrms`/`vrms` (sondemod passes -1/0 for it). Those keys come only from the RS92 GPS solution.

### RS92 (sondemod.c)
- `mesok` → top-level `"mesok":0|1` (sensor heating status)
- `hrms`/`vrms` (GPS RMS errors in m, from the RS92 pseudorange solution)

### iMET (sondemod.c)
- Ozone instrument ID: `aux.otyp`, `aux.onum` (uncommented from existing code)
- Extended PTU: `ptu.ti`, `ptu.tp`, `ptu.tu` (type 0x04 handler added)

### C34/C50 (sondemod.c)
- Dew point: `ptu.dewp` (case '\007' handler added)

### M20 (sondemod.c)
- **Temperature**: NTC thermistor decoding at bytes 0x04-0x05 (with header offset 16)
  - Same Steinhart-Hart coefficients as M10 (EPCOS B57540G0502)
  - Scale/range extracted from upper bits of 16-bit ADC value
- **Battery voltage**: byte 0x26, val × 3.3/255
- GPS satellite count confirmed NOT available in M20 frame

### DFM (sondemod.c)
- **Temperature**: NTC thermistor decoding from CFG block measurement channels
  - CONTEXTDFM6 extended with `meas24[9]`, `cfgchk24[9]`, `raw16[9]`, `sn_ch`
  - fl24 custom float format decoder (4-bit exponent + 20-bit mantissa)
  - B-parameter Steinhart-Hart: T = 1/(p0 + p1·ln(R) + p2·ln(R)² + p3·ln(R)³) - 273.15
  - Supports DFM-06 (Rf=220kΩ), DFM-09 (Rf=220kΩ), DFM-17 (Rf=332kΩ)
  - P-sensor variant detection (DFM-09P, DFM-17P: shifted measurement indices)
- **Battery voltage**: raw16 at conf_id 5 (or 7 for P-type) / 1000.0 V (DFM-09+)

### sdrtst Noise Metric Output (sdrtest.c)
- `showrssi()` now appends `:medmed` (smoothed FM noise level) after the dB/db suffix
- Output changed from `67.0dB 1` to `67.0dB:0.80 1`
- `medmed` is an exponential moving average of `sqsum` (per-block FM noise variance), α=0.1
- Enables YogyFeeder to display accurate squelch threshold bar: threshold = `squelchPct × 0.16` (same as sdrtst's `lev = sq*32/200`)

### RS41 Multi-GNSS Frames (sondemod.c)
New-format RS41 (firmware 02.07.01 = 0x50DD, RSM415/RSM425) launched from a Vaisala MW51 station with multi-GNSS enabled sends blocks 0x82/0x83/0x96 instead of 0x7B/0x7C/0x7D. Before this change sondemod skipped them, so such sondes came out with serial/PTU only: lat/long 0 and a 1970 or stale time.
- **0x82** (exactly 0x26 data bytes): ECEF position/velocity at +0 through the same `posrs41()` as 0x7B; UTC date/time at +18 via `rs41date()` (ported from OE5DXL sondemod 1.37m). Also sets `pc->hp` for ozone like 0x7B.
- **0x83** (exactly 0x29 data bytes): `sat` = number of non-zero 4-bit status nibbles at +25..+40 (layout as in rs1729 rs41mod, at most 32). OE5DXL 1.37m's 32-bit window at +18 is not used. 0x83 carries 4 per-constellation C/N0 bytes (+0..+3) but no per-SV signal level, so `satdb` is not emitted for these frames.
- **0x96** (authentication tag): its CRC is checked; the tag itself is a keyed MAC and cannot be decoded. Its presence is reported as `"auth":1` (see below).
- **`posrs41()` no longer reads the satellite count.** The 0x7B branch reads its own byte at +18. Otherwise a 0x82 frame would report the year's low byte as `sat` (234 in 2026).
- **`"leaps":0`** when the printed time came from 0x82 (already UTC). Classic 0x7C-timed frames keep `"leaps":18`. dxlAPRS-SHUE adds `leaps` to the time, so 18 on a UTC time would be stamped 18 s late. The flag is kept per sonde, like the time itself: a frame that loses its 0x82 repeats the previous 0x82 time and still says 0. No `tref` field was added.
- No satellite-count send gate (unchanged fork behaviour): serial/PTU still go out when 0x82 is missing or invalid.
- Out-of-range altitude (outside -500..50000 m) still zeroes the position, as for 0x7B.
- Classic frames: JSON and `-v` output unchanged.

### RS41 Multi-GNSS: extra GNSS fields (sondemod.c, sondeaprs.c)
Frames that carry a CRC-good 0x82 or 0x83 block (exact lengths as above) get new JSON keys after `leaps`. Frames without them, i.e. every classic frame, are byte-identical in JSON and `-v` output.
```
"gnss":{"vdop":0.70,"hdop":0.54,"tdop":0.45,"q32":18,"q33":1,"mux":"110513",
        "n":{"gps":10,"gal":11,"glo":0,"bds":9},"cno":{"gps":38,"gal":35,"bds":38},
        "sv":"G05:7,G11:7,...,E03:5,...,C45:7"},"auth":1,"gnssmode":"0701"
```
- From 0x82 (only when 0x82 is in the frame):
  - `vdop`/`hdop`/`tdop`: +26/+28/+30, u16 LE × 0.01, printed exactly with 2 decimals. These are the vertical, horizontal and time DOP of an unweighted single-clock solution over exactly the SVs flagged in 0x83. Checked against broadcast-ephemeris geometry: within ±1 count in 98.7/100/98.7 % of the 1117 frames of a private new-format recording; two public Y2642669 frames exactly 0.77/0.49/0.44. PDOP = √(V²+H²) and GDOP = √(PDOP²+T²) can be derived.
  - `q32`, `q33`: raw bytes +32 and +33. Their meaning is not confirmed: +32 behaves like an accuracy figure, and +33 is only *possibly* speed accuracy in 0.1 m/s. Consumers must not label them.
  - `mux`: raw hex of +35..+37, a multiplexed slot (+35 looks like a page id).
  - +25 (centiseconds) is only validated (< 100). It is 0 in every frame seen, so `time` keeps whole seconds; `-v` appends `.cc` when it is non-zero and ` cs?` when it is invalid.
  - +34 is reserved (always 0) and not emitted.
- From 0x83 (only when 0x83 is in the frame):
  - `n`: used SVs per system, from the 168-bit mask at +4..+24 (bit n of byte j = flat index 8(j−4)+n+1). It uses Vaisala's split: 1–32 GPS (G01–32), 33–72 Galileo (E01–40), 73–104 GLONASS (R01–32, inferred gap, never set so far), 105–168 BeiDou (C01–64). rs1729 labels only 33–68 as Galileo; no SV seen so far falls in 69–104, so both splits give the same result on real data.
  - `cno`: +0..+3 = GPS, Galileo, GLONASS, BeiDou, probably the average C/N0 of the used SVs in dB-Hz. 0xFF (system off) is omitted.
  - `sv`: the used SVs in flat-index order, each with the raw 4-bit value of its slot (slot i = i-th set mask bit, low nibble first). It is not a dB value. Values 4..7 and 8..11 have been seen; the meaning is open (possibly two 2-bit fields). An SV past the 32nd slot is listed without a value. The flat indices and values equal rs1729 `--sat` SVids on all 1117 frames of the private recording.
  - `popc`: total mask popcount, only when it differs from `sat` (the non-zero nibble count). It has not differed on any real frame seen.
- `auth`: 1 when the frame also had a CRC-good 0x96.
- `gnssmode`: hex of calibration bytes 0x318/0x319 (subframe 0x31), once that subframe has been received. The calibration reads `07 01` on every new-format sonde seen and `00 00` on classic-mode sondes (including fw 20701 ones); the key itself only appears on 0x82/0x83 frames, so classic sondes never get it.
- `-v` adds ` DOP(V/H/T):0.77/0.49/0.44` after the 0x82 UTC time.
- Implementation: `decoders41()` fills a per-frame `struct sondeaprs_GNSSX` and points `sondeaprs_pgnssx` at it only around its own `senddata()` call. `wrcsv()` appends the keys only while that pointer is set, so other sonde types cannot pick up stale values.

### RS41 Humidity: RH2 by default, `-H` for the old formula (sondemod.c, sondeaprs.c)
The old RS41 humidity read too high because it left out the pressure correction of the sensor model. Against rs1729 `rs41mod --ptu2` (RH2) on 958 PTU frames of a private new-format RS41-SGP recording (8–14 km) it was +3.4 %RH on average (+2.6 to +4.7). RH2 is now the default for every RS41 (classic and multi-GNSS frames, SG/SGP/SGM).
- **Model** (DF9DQ ra-firmware `rs41metrology.c`, which the old formula also came from; the same model as rs1729 `--ptu2`):
  - capacitance C from the two reference capacitors (cal 0x45/0x49) and normalised: Cp = (C/C0 − 1)·k (cal 0x75/0x79);
  - pressure correction: Cp −= Σj Btj(Tp)·(bj·p/(1+bj·p) − bj·Cp^j/(1+bj)), j = 0..2, p in bar, bj at cal 0x2A6 (3 floats), Btj = cubic in Tp with coefficients at cal 0x2BA (3×4 floats);
  - RH at the sensor = 7×6 polynomial in Cp and Tp = (Trh − 20)/180 (cal 0x7D), with Trh = sensor temperature plus its calibration polynomial (cal 0x135);
  - RH = RH at the sensor × es(Trh)/es(T), with es the Hyland–Wexler (1983) saturation pressure over water.
- **Differences from the old formula:** the old formula had no pressure correction, which explains most of the bias. It also took es at the sensor temperature without its calibration polynomial, and applied the ra-firmware "correction magic" to the temperature (effect below 0.01 K).
- **Pressure:**
  - RS41-SGP: the measured pressure.
  - RS41-SG/SGM, or SGP before its pressure calibration is complete: from the GNSS altitude of the same frame, as rs1729 does (issue #63). The 0x7A PTU block comes before 0x7B/0x82, so `rs41framealt()` looks ahead with the same block walk.
  - Altitude → pressure: U.S. Standard Atmosphere 1976 layers (0/11/20/32/47 km). The approximation, as in rs1729:
    - the WGS84 ellipsoid height is used as geopotential height. Geoid about +45 m in central Europe (≈ −0.5 % pressure low down); geometric vs geopotential height ≈ 20 m at 11 km and 140 m at 30 km (up to ≈ 2 %);
    - the real atmosphere is not the standard one: several % off. On the recording above the derived pressure was +3.3 % (+2.1 to +3.6 %) off the measured one.
  - The effect on RH2 is small: on the same 958 frames, RH2 with the altitude-derived pressure differs from RH2 with the measured pressure by +0.03 %RH on average (at most 0.05). What matters is that the correction is applied, not the exact pressure.
  - Frame without its own position (bad 0x7B/0x82 CRC, or no fix): the last altitude of this sonde is used if it is at most 30 frames old. Only a frame at least as new as the saved one replaces it, so a late, out-of-order frame uses its own altitude but does not move the saved one back. Otherwise there is no pressure: the correction is skipped and rs1729's empirical term (T + 40)/12 is added below −40 °C. rs1729 itself drops the PTU of a frame with a bad block, so these frames have no rs1729 counterpart.
- **Availability:** RH2 needs the calibration subframes of the old formula (3, 4 and 7–20, i.e. up to 0x14) plus 0x2A–0x2E (42–46). rs1729 needs 3–19 (up to 0x13) and 42–46 for RH2; sondemod also waits for 0x14 through the sensor-temperature check it shares with the old formula. In a sequential cycle 0x14 follows 0x13 directly, so this costs one frame at most (one cycle if exactly that frame is lost). After switch-on, humidity therefore appears only once subframes 42–46 have arrived (≈ 25 s later than with the old formula in a sequential cycle).
- **Output (also fixes defect B8, "RH emitted only for 0.1 < RH ≤ 100"):**
  - JSON `ptu.h` is limited to 0..100 (as rs1729 does) and rounded to 0.1 (half away from zero, in double precision). The old output cut it to 0.1 instead.
  - 0 ≤ h ≤ 0.1 is now written too.
  - New key `ptu.hraw`: the value before limiting, rounded the same way, only when that rounded value is outside 0..100 (e.g. `"h":100.0,"hraw":104.0`). So `hraw` is always below 0 or above 100: a raw 100.02 gives `"h":100.0` without `hraw`, and a raw −0.03 gives `"h":0.0` without `hraw`. Before, values above 100 were dropped from the JSON.
  - No value is output when it is NaN or outside ±1000, or when the sensor temperature Trh comes out below 100 K (only possible with a corrupt 0x135 polynomial; it would otherwise give 0 %RH).
  - APRS beacon and CSV keep their filters (0.1 < h ≤ 100), so they now carry 100 for supersaturated readings and still skip 0.
  - `-v` prints the limited value. `ptu.th` is unchanged: the sensor temperature without its calibration polynomial, as before.
- **`-H`** restores the old formula. With it, JSON and `-v` output are byte-identical to fork master 863336c. This was checked on the 1117-frame recording, on a copy patched to RS41-SG, on the public real fixtures and on every test case.
- **Validation** (local; the private recording is not in the repository, only these aggregates):
  - Against rs1729 a696210 `--ptu2` (patched only to print 4 decimals), 958 frames: full-precision difference −0.003 %RH mean, sd 0.002, max |Δ| 0.006 (by band: 8–10 km −0.006, 10–12 km −0.002, 12–14 km −0.001). The JSON (0.1 steps) gives mean |Δ| 0.024, max 0.055, and equals rs1729's own `"humidity"` in 931 of 958 frames (the others by 0.1).
  - Same recording patched to RS41-SG (pressure from altitude in both decoders): max |Δ| 0.006.
  - All other JSON keys and the `-v` output (RH column masked) are byte-identical to 863336c on the recording, the SG copy, the public real fixtures and every test case.
  - `tests/rs41-multignss` has two synthetic 64-frame cases (classic RS41-SG with the pressure from the altitude, new-format SGP with measured pressure) whose calibration was invented for the test (its README lists the origin of every value). There sondemod agrees with rs1729 `--ptu2` within 0.005 %RH before limiting on all 36 RH2 frames. They also cover the altitude fallback, frames without any pressure, the limits and `hraw`.
- **Licences:** dxlAPRS is GPL-2.0-or-later. rs1729/RS is GPL-3.0, so no code was taken from it; it was only run as the reference. ra-firmware is BSD-3-Clause (Copyright (c) 2017, einergehtnochrein). The RH2 code was written for this fork from the published method (sources in the comment above `rs41satvp()`).

### YogyFeeder Pipeline (separate repo)
- `satdb[]` per-satellite signal levels: parsed, forwarded to YogyTracker
- `xdata[]` raw auxiliary frames: parsed (xdata, xdata1, xdata2), forwarded
- All new fields: heatingOk, dewPoint, imetExtPtu, ozone instrumentType/Number

## Future Work

### RS41 Multi-GNSS: deliberately not included
- **Per-block continue after a bad block CRC ("C2")**: the walk still stops at the first bad CRC, as before and as in rs1729. A bad 0x96 (the first block in new-format frames) therefore loses the whole frame, and a bad 0x82 also loses the 0x83 satellite count. Continuing past a known (type, length) block would recover these, but it also changes classic frames that contain a bad block, so it needs the IQ replay gate first.
- **TOA (OE5DXL 1.37m)**: the time-of-arrival feature for locating encrypted RS41-SGM sondes is not ported.
- **Rest of OE5DXL 1.37m**: no sondeudp/sdrtst DSP changes, no DFM layout latch, no iMet serial change, no `sats>0` send gate.
- **GNSS SV list**: done, see `gnss.sv` above. The Galileo range is 33–72 (E01–40), not "33–68", and BeiDou is 105–168 (C01–64). Still open: what the 4-bit per-SV value means (it is not a dB level), and whether the DOP words lag or use a subset during fast descent (one public descent frame reads 8–15 % above the used-set geometry).
- **Not decoded on purpose**: the 0x96 tag (a keyed MAC), and the configuration/status items (firmware, 9-character subtype, QFE, subframe 0x32 health values, 0x79 error log, heater PWM). Those change classic output and need their own switch.
- **`gpsok`/`tok` flags**: a frame whose 0x82 is missing or bad still repeats the previous time, with lat/long 0 and unset alt/speed/dir/climb, exactly like a classic frame without 0x7B/0x7C.

### RS41 Humidity: open
- **RS41-SGM short PTU block 0x7F**, used in cryptoMode 1–2 (C4), is still not decoded, so those SGMs have no humidity at all. RH2 would apply unchanged, with the pressure taken from the altitude.
- **Ozone partial pressure** (C6) still uses sondemod's own crude altitude → pressure formula even on RS41-SGP. It could use the measured pressure, or `isapres()`.
- **Sensor temperature in the JSON:** `ptu.th` stays uncorrected for compatibility. The corrected value (Trh) is not emitted.
- **The empirical no-pressure term** (from rs1729) applies only when no altitude has been seen for 30 frames. It is a rough stand-in for the pressure correction.

### DFM Humidity
DFM radiosondes have humidity sensors but do NOT transmit calibration coefficients. The factory calibration is stored on EEPROM and only available to GRAW ground station software. No open-source decoder can decode DFM humidity from the radio telemetry alone.

### M20 GPS Satellites
Confirmed not present in the M20 frame structure. Unlike M10 which has satellite count at byte 0x1E, the M20 frame does not include this field.

### MEISEI PTU Enhancement
The MEISEI/IMS100 decoder may have additional PTU fields that could be extracted. Low priority.
