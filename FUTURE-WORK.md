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

### sdrtst Burst AFC (bafc.c, sdr.c, sdrtest.c) — `-b`
- New opt-in AFC for FM sondes, designed for ~1 s bursts (RS41) and short bursts (M10/M20) as well as
  continuous sondes; details, options and output formats in `doc/BURST-AFC.md`
- `-b 1` all `f` lines (except token `b0`), `-b 2` only lines with token `b1` (pilot); suffix `v` = event lines
- Without `-b` sdrtst is bit-exact with the previous binary (classic AFC, DDS grid, all outputs) and runs
  the unchanged classic channel loop (same CPU)
- Exact-Hz 32-bit NCO on burst-AFC lines (no DDS-grid floor), AFC column = window ±kHz
- One frequency estimate per burst from a wide "analysis tap" of the IF filter (acquires anywhere in
  the window from one burst), NCO moves only between bursts, holds through silence, stationary CW
  spurs learned and masked, analysis-tap images blacklisted, stationary non-sonde emitters released
- Each channel owns its window: a sonde in the adjacent channel or a stronger one just outside the window
  neither captures nor blocks the AFC
- Two sondes in one window: the one nearer the channel's home wins (unless > 6 dB weaker), also when
  the other one was on the air first; a sonde's own tones are never learned as spur lines (lines must
  be present in single blocks most of the time, not only when the detector is OFF)
- Freezes on dead input (an rtl_tcp bridge's stall filler, zeros) or a collapsed noise level and resumes
  with the loop state it had when real IQ returns
- sdrcfg tokens `b0|b1`, `h<±Hz>` (learned home), `t<L|S|C>` (class hint); old binaries ignore them
- `-v`: `<rssi>dB:<medmed> <kHz>/<Hz><I|A|L|H>`; watermark `a` in real kHz (sondeudp/sondemod unchanged)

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

### DFM Humidity
DFM radiosondes have humidity sensors but do NOT transmit calibration coefficients. The factory calibration is stored on EEPROM and only available to GRAW ground station software. No open-source decoder can decode DFM humidity from the radio telemetry alone.

### M20 GPS Satellites
Confirmed not present in the M20 frame structure. Unlike M10 which has satellite count at byte 0x1E, the M20 frame does not include this field.

### MEISEI PTU Enhancement
The MEISEI/IMS100 decoder may have additional PTU fields that could be extracted. Low priority.

### Burst AFC, later steps (after v1)
- Decoder confirmation: sondeudp reports the residual offset of every CRC-valid frame (`-X`), sdrtst
  fences its estimator with it, learns the sonde type for certain and drops non-sonde FSK bursters
- sondeudp frame-locked DC canceller (independent of the AFC)
- Station LO learning from RS41 locks and automatic `--ppm` in the bridge; per-channel home learning
  (`h` token) in YogyFeeder
- Bounded drift extrapolation during HOLD (only if field data show a benefit)
- Burst detector as "signal present" status / squelch for parked scanner slots; spectrum export
- Check the M10/M20 spectrum and deviation on a recording (sets the shape-gate margins)
- Measure the `-b` CPU on the R5C (Cortex-A55); on x86 `-b 1` is about 1.15 x the classic binary at
  2.048 MS/s with 5 channels
- miri_tcp_bridge: report device stalls explicitly (sdrtst now detects the repeated-sample filler)
