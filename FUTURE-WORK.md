# dxlAPRS Fork — Changes & Future Work

This fork (`YogySK/dxlAPRS`) adds extended JSON output fields for the YogyTracker ecosystem.

## Completed Changes

### Extended JSON Output (sondeaprs.c/sondeaprs.h)
- **EXTDATA struct**: Added `fstate`, `bk`, `tmphum`, `ozonExtV`, `mesok`, `ozonInstType`, `ozonInstNum`, `imetTi`, `imetTp`, `imetTu`, `dewp`
- **wrcsv JSON**: All EXTDATA fields emitted in appropriate nested objects (`ptu{}`, `aux{}`, top-level)
- **All decoder reset blocks** updated with new field initialization

### RS41 (existing support, enhanced)
- `fstate` (flight state: 0=ground, 1=flight, 2=descent)
- `bk` (burst-kill armed)
- `tmphum` → `ptu.th` (humidity sensor temperature)
- `cal` (calibration percent)
- `hrms`/`vrms` (GPS RMS errors)

### RS92 (sondemod.c)
- `mesok` → top-level `"mesok":0|1` (sensor heating status)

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
- **0x83** (exactly 0x29 data bytes): `sat` = number of non-zero 4-bit status nibbles at +25..+40 (layout as in rs1729 rs41mod, at most 32). OE5DXL 1.37m's 32-bit window at +18 is not used. 0x83 has no signal levels, so `satdb` is not emitted for these frames.
- **0x96** (authentication tag) stays skipped; its CRC is still checked.
- **`posrs41()` no longer reads the satellite count.** The 0x7B branch reads its own byte at +18. Otherwise a 0x82 frame would report the year's low byte as `sat` (234 in 2026).
- **`"leaps":0`** when the printed time came from 0x82 (already UTC). Classic 0x7C-timed frames keep `"leaps":18`. dxlAPRS-SHUE adds `leaps` to the time, so 18 on a UTC time would be stamped 18 s late. The flag is kept per sonde, like the time itself: a frame that loses its 0x82 repeats the previous 0x82 time and still says 0. No `tref` field was added.
- No satellite-count send gate (unchanged fork behaviour): serial/PTU still go out when 0x82 is missing or invalid.
- Out-of-range altitude (outside -500..50000 m) still zeroes the position, as for 0x7B.
- Classic frames: JSON and `-v` output unchanged.

### YogyFeeder Pipeline (separate repo)
- `satdb[]` per-satellite signal levels: parsed, forwarded to YogyTracker
- `xdata[]` raw auxiliary frames: parsed (xdata, xdata1, xdata2), forwarded
- All new fields: heatingOk, dewPoint, imetExtPtu, ozone instrumentType/Number

## Future Work

### RS41 Multi-GNSS: deliberately not included
- **Per-block continue after a bad block CRC ("C2")**: the walk still stops at the first bad CRC, as before and as in rs1729. A bad 0x96 (the first block in new-format frames) therefore loses the whole frame, and a bad 0x82 also loses the 0x83 satellite count. Continuing past a known (type, length) block would recover these, but it also changes classic frames that contain a bad block, so it needs the IQ replay gate first.
- **TOA (OE5DXL 1.37m)**: the time-of-arrival feature for locating encrypted RS41-SGM sondes is not ported.
- **Rest of OE5DXL 1.37m**: no sondeudp/sdrtst DSP changes, no DFM layout latch, no iMet serial change, no `sats>0` send gate.
- **GNSS PRN list**: 0x83's mask (+4..+24, bit n of byte j = SV 8j+n+1; 1-32 GPS, 33-68 Galileo per rs1729) could feed a per-PRN list later. It has no signal levels.
- **`gpsok`/`tok` flags**: a frame whose 0x82 is missing or bad still repeats the previous time, with lat/long 0 and unset alt/speed/dir/climb, exactly like a classic frame without 0x7B/0x7C.

### DFM Humidity
DFM radiosondes have humidity sensors but do NOT transmit calibration coefficients. The factory calibration is stored on EEPROM and only available to GRAW ground station software. No open-source decoder can decode DFM humidity from the radio telemetry alone.

### M20 GPS Satellites
Confirmed not present in the M20 frame structure. Unlike M10 which has satellite count at byte 0x1E, the M20 frame does not include this field.

### MEISEI PTU Enhancement
The MEISEI/IMS100 decoder may have additional PTU fields that could be extracted. Low priority.
