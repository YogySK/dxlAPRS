# Burst AFC for sdrtst (`-b`)

Fork addition (YogySK/dxlAPRS, branch `burst-afc`). Source: `src/bafc.c`, `src/bafc.h`, plus the fine
NCO and the analysis tap in `src/sdr.c` and the options/reporting in `src/sdrtest.c`.

Owner requirement (2026-12-16): the AFC must track sonde drift (temperature, battery, altitude) fully
automatically, also for ~1 s bursts (RS41), never lock onto noise or narrow CW spurs, re-acquire on its
own after signal loss, and need no per-sonde manual tuning.

Without `-b` nothing changes: sdrtst is bit-exact with the previous binary at every sample rate
(the classic AFC, the DDS grid and all outputs).

## Enabling

| Option | Effect |
|---|---|
| no `-b` (or `-b 0`) | classic AFC everywhere (default) |
| `-b 1` | burst AFC on every `f` line, except lines with the token `b0` |
| `-b 2` | burst AFC only on `f` lines with the token `b1` (pilot mode) |
| suffix `v` (`-b 1v`, `-b 2v`) | one `BAFC …` event line per evaluated burst, NCO move, learned line etc. on stderr (bench and debugging, not for production) |

On a burst-AFC line:

- the NCO runs in exact Hz (32-bit phase): there is no DDS-grid floor any more (at 10 MS/s the
  classic channel centre sits up to −4.88 kHz below the nominal, e.g. −2.305 kHz for 403.505);
- the AFC column of the line is the **window ±W in kHz** (0 = exact NCO, no AFC; at most 200);
- `-F` (classic AFC speed) does not apply;
- the channel is never put to sleep by `-Z` (the AFC watches the IF, not the squelch); squelch and
  mute still act on the audio as before.

## sdrcfg line

```
f <MHz> <AFC> <squelch%> <lowpass%> <IF>[+fir] [b0|b1] [h<±Hz>] [t<L|S|C>]
```

- `b0` / `b1`: per-line burst AFC off/on (see `-b 1` / `-b 2`). Soft-reloadable: rollback of one
  channel needs no restart.
- `h<±Hz>`: home offset, the AFC start value and the value it slowly returns to after 20 min of
  silence. Meant to be written only by an automatic learner (YogyFeeder), never typed per sonde.
- `t<L|S|C>`: class hint (long bursts RS41, short bursts M10/M20, continuous DFM/RS92/LMS6/MRZ/
  Meisei/iMet) used until 5 bursts have been classified. With `tC` a continuous sonde is evaluated
  every 0.5 s from the start (cold start mid-flight: first decode after ~1 s instead of ~2 s).
- Old binaries stop parsing after `<IF>[+fir]`, so the tokens can be written before deployment.
- AFC state is kept per channel **frequency** (pool of 64), so reordering or reloading the file does
  not move AFC state to another channel. An entry no longer configured is kept for 10 min.

Example: `f 403.500 10 0 0 12000 b1 tS`.

## Reporting

- `-v` (once per second): classic line `<rssi>dB:<medmed> <steps>`, burst line
  `<rssi>dB:<medmed> <kHz>/<Hz><S>`, e.g. `-71.20dB:15.40 2/2150L`: `<kHz>` = round(AFC/1000)
  (an old parser reading one integer still gets real kHz), `<Hz>` the exact correction, `<S>` the
  state: `I` idle, `A` acquire (jumped, waiting for confirmation), `L` locked, `H` hold.
- Watermark field `'a'`: low 16 bits = AFC in real kHz (classic: steps), high 16 bits = the window
  (classic: the step range). sondeudp's `(+a/w)` display and sondemod's `sdr.afc`/`mafc` are therefore
  in kHz without any change there.
- Events (`v` suffix), all `BAFC <channel Hz> n=<output sample index> <type> key=value…`:
  - `cfg W= m= fa= N= bin= blk= g= Hfa= home=` (after a configuration change)
  - `eval st= cls= dur= snr= obw= pk= e= abs= acc=0|1 [rej=G2…G6] afc= [rate=]`: one per burst
    (or per 0.5 s segment of a continuous signal). `snr` = hump SNR in dB, `obw` = 80 % occupied
    bandwidth, `pk` = 3-bin share, `e` = offset from the NCO, `abs` = estimate relative to the
    nominal, `rate` = drift in kHz/min (Theil-Sen over 60 s). Rejections: G2 duration, G3 SNR,
    G4 shape (OBW/3-bin share), G5 window, G6 blacklisted jump target.
  - `nco afc= st= why=acquire|rejump|confirm|track|relock|outliers|revert|home`
  - `line f= hw= snr=` / `line- f=`: stationary narrow line learned / forgotten (`f` relative to the
    nominal)
  - `blacklist f= s=`, `ignore …`, `hold afc=`, `idle afc=`, `static f= …`, `static- f= …`
  - Bench only: env `BAFC_SHAPE=<blocks>` prints the measured/analytic idle noise shape once.

## How it works (short)

1. **Fine NCO.** 32-bit phase accumulator in the 9 mixer loops. Classic lines use `(df+afc) << 21`,
   which reproduces the old 11-bit table index sequence exactly (bit-exact).
2. **Analysis tap.** For a burst-AFC line the IF IIR run of each output sample is split into m
   sub-runs (same IIR state sequence, so the decoder audio is unchanged) and the IIR output is taken
   after each, at f_a = m·r. The fractional part of each split point (up to one input sample of
   timing jitter when iqrate/(m·r) is not an integer) is removed by linear interpolation toward the
   next IIR output, whose increment g·(r3 − r2) is known from the filter state; without it the
   jitter raised the noise floor near the band edge by up to +8 dB. f_a ≥ 2.25·(2W + 6 kHz) and |H(f_a)|² ≤ −50 dB (m ≤ 10). Examples: 2.048 MS/s, r 20 k,
   W 10 → m 3 (60 kS/s, N 256, 234 Hz bins); W 18 → m 5 (100 kS/s, N 512); 10 MS/s, r 25 k:
   m 10 (250 kS/s, N 1024) for any W up to 52 kHz. Per-bin SNR is position-invariant over ±0.45·f_a, so a sonde
   anywhere in the window is measured from one burst.
3. **Noise model.** Analytic IIR noise shape including the tap aliases (measured within ±0.3 dB over
   the whole analysis band at both rates), N0 from the 30th percentile of a 64-block EMA spectrum,
   slow ±2 dB adaptation in quiet periods.
4. **Lines.** Stationary narrow lines (CW spurs) are learned in blocks without a burst in progress
   (never inside the tracked sonde's hump) and masked everywhere, images ±f_a included. A strong
   unmapped spur that keeps the detector ON for 5 s without an accepted evaluation is learned from
   ON blocks too (deadlock guard).
5. **Bursts.** ON/OFF segmentation on the trimmed mean per-bin SNR of the window (or of the locked
   hump), fragments within 25 ms merged. One estimate per burst: centroid of the strongest hump in
   the accumulated per-bin SNR spectrum over 2 × OBW80 (≥ 9 kHz), CW-like lines (> 30× the local
   median) clipped, masked lines filled from their mirror about the NCO.
6. **Gates.** Duration ≥ 25 ms, hump SNR ≥ 0 dB (−3 dB when tracking), OBW80 2–30 kHz, 3-bin share
   ≤ 0.8 (CW ≈ 1), inside the window (+0.5 kHz when acquiring, + the lock band when confirming or
   tracking; the NCO itself never leaves ±W), not blacklisted.
7. **Loop.** IDLE → (accepted burst) jump to the estimate → ACQUIRE → the next burst confirms →
   LOCKED (α 0.5 per burst for bursty, 0.3 per 0.5 s for continuous signals) → no accepted burst for
   5 s → HOLD (frozen; any accepted burst re-acquires; after 20 min slow return to home). The NCO
   moves only after a burst has ended or at a segment boundary of a continuous signal: never inside a
   frame, never on noise. An unconfirmed jump is reverted and blacklisted for 120 s (analysis-tap
   images). In ACQUIRE a clearly weaker burst elsewhere (−3 dB) does not displace the jump target.
   A continuous lock that stays within ±1 dB / ±100 Hz (30 s means) for 20 min is released as a
   stationary emitter and masked until its level changes by 3 dB.
8. **Class.** From the burst durations: S < 0.35 s ≤ L < 1.2 s ≤ C (lock band ±1500/±800/±1000 Hz).

Constants are fixed in `bafc.c` (one bench tuning pass, documented at each constant). The only
per-channel number is the window W.

## Recommended windows

| Channel type | W with the station LO corrected | W while the LO error is unknown |
|---|---|---|
| RS41, DFM, iMet | 6 kHz | 14 kHz |
| M10, M20, LMS6, MRZ, unknown | 10 kHz | 18 kHz |
| 10 MS/s pilot (one wide channel) | — | 25 kHz (m is 10 for any W ≤ 54, so a wider window costs nothing) |

Two channels of one sdrtst must not overlap: |f_i − f_j| ≥ W_i + W_j.

## Known limits

- Very strong sources (≳ 50 dB per bin above the noise, i.e. a sonde within a few km) can leave an
  analysis-tap image strong enough to survive confirmation; IQ-imbalance images of strong sondes in
  mirror channels are decodable and not an AFC matter.
- A strong stationary CW inside the hump of a wide (±4 kHz deviation) M10/M20-like sonde biases the
  lock by up to ~0.8 kHz (inside its ±1.5 kHz lock band); for RS41 the same case stays ≤ 70 Hz.
- A non-sonde FSK burster inside the window can be acquired (decoder/CRC confirmation is a later
  step).
- The centroid carries the frame's data bias (RS41: about −20…−40 Hz).

Bench evidence and the full acceptance results: commit message of the commit that added this file.
