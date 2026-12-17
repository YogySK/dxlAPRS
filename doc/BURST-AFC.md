# Burst AFC for sdrtst (`-b`)

Fork addition (YogySK/dxlAPRS, branch `burst-afc`). Source: `src/bafc.c`, `src/bafc.h`, plus the fine
NCO and the analysis tap in `src/sdr.c` and the options/reporting in `src/sdrtest.c`.

Owner requirement (2026-12-16): the AFC must track sonde drift (temperature, battery, altitude) fully
automatically, also for ~1 s bursts (RS41), never lock onto noise or narrow CW spurs, re-acquire on its
own after signal loss, and need no per-sonde manual tuning.

Without `-b` nothing changes: sdrtst is bit-exact with the previous binary at every sample rate
(the classic AFC, the DDS grid and all outputs), and the legacy channel loop is the previous code, so it
also costs the same CPU. Burst-AFC channels run in their own functions (`finechannels()` in `sdr.c`).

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
  - `nco afc= st= why=acquire|rejump|confirm|track|relock|outliers|prefer|revert|home`
  - `feval …`: like `eval`, for a burst of another sonde in the window seen by the second detector
    while LOCKED (step 5); `prefer abs= snr= locked= home=`: the home preference takes it (step 8);
    `noprefer f= s=`: a preference jump was not confirmed
  - `line f= hw= snr=` / `line- f=`: stationary narrow line learned / forgotten (`f` relative to the
    nominal)
  - `blacklist f= s=`, `ignore …`, `hold afc=`, `idle afc=`, `static f= …`, `static- f= …`
  - `vl= vr=` at the end of an `eval`: the estimate's region was cut toward a neighbouring hump (see
    step 6 below; ±99999 = not cut on that side)
  - `freeze in=dead|collapsed st= afc=` / `thaw frozen=<s> st= afc=`: dead or collapsed input (step 9);
    `rebase frozen=` / `rebased n0=`: a collapse that lasted 30 s was taken as a real level step
  - Bench only: env `BAFC_SHAPE=<blocks>` prints the measured/analytic idle noise shape once.

## How it works (short)

1. **Fine NCO.** A burst-AFC line runs its own copy of the mixer and IF IIR (the same filters as the
   classic code) with a 32-bit phase accumulator indexing a 2048-entry table, one function call per
   channel per IQ block. Classic lines run the unchanged classic loop.
2. **Analysis tap.** For a burst-AFC line the IF IIR run of each output sample is cut m times
   (same IIR state sequence, so the decoder audio is unchanged) and the IIR output is taken after
   each cut, at f_a = m·r; the taps go to `bafc.c` once per IQ block. The fractional part of each cut
   (up to one input sample of timing jitter when iqrate/(m·r) is not an integer) is removed by linear
   interpolation toward the next IIR output, whose increment g·(r3 − r2) is known from the filter
   state; without it the jitter raised the noise floor near the band edge by up to +8 dB. f_a ≥ 2.25·(2W + 6 kHz) and |H(f_a)|² ≤ −50 dB (m ≤ 10). Examples: 2.048 MS/s, r 20 k,
   W 10 → m 3 (60 kS/s, N 256, 234 Hz bins); W 18 → m 5 (100 kS/s, N 512); 10 MS/s, r 25 k:
   m 10 (250 kS/s, N 1024) for any W up to 52 kHz. Per-bin SNR is position-invariant over ±0.45·f_a, so a sonde
   anywhere in the window is measured from one burst.
3. **Noise model.** Analytic IIR noise shape including the tap aliases (measured within ±0.3 dB over
   the whole analysis band at both rates), N0 from the 30th percentile of a 64-block EMA spectrum,
   slow ±2 dB adaptation in quiet periods.
4. **Lines.** Stationary narrow lines (CW spurs) are learned in blocks without a burst in progress
   anywhere in the window (never inside the tracked sonde's hump) and masked everywhere, images
   ±f_a included. A line must also be **present in single blocks** (power > 1.5 × the noise level)
   in ≥ 80 % of *all* blocks over ~2 s, ON or OFF: a CW of ≥ +5 dB per bin is at 0.83–1.0, a sonde
   tone at most its duty (RS41 ≤ 0.69). This keeps a sonde's own tones out of the map also when the
   detector does not see that sonde (outside the window, its preamble tones trimmed away, or
   locked elsewhere); a learned line is kept only while it stays ≥ 75 % present, so anything
   bursty learned by mistake is forgotten after 60 s. Lines are learned only within ±(W + 2 kHz)
   of the nominal, where OFF is actually observed. A strong unmapped spur that keeps the detector ON
   for 5 s without an accepted evaluation is learned from ON blocks too (deadlock guard), but only if
   it is hot in ≥ 97 % of them (a stationary CW; the tones of a neighbour sonde whose bursts fill the
   gaps of the wanted one are not).
5. **Bursts.** ON/OFF segmentation on the trimmed mean per-bin SNR of the window (or of the locked
   hump), never beyond ±(W + 2 kHz), fragments within 25 ms merged. While LOCKED a second detector
   watches the whole window: the line map learns only while both are OFF, and its bursts are
   evaluated as another sonde (outside the locked hump, acquisition gates) for the home preference.
   One estimate per burst: centroid of the picked hump in the accumulated per-bin SNR spectrum over
   2 × OBW80 (≥ 9 kHz), CW-like lines (> 30× the local median) clipped, masked lines filled from their
   mirror about the NCO.
6. **Spectral ownership.** A channel owns its window ±W. The hump pick takes the highest local
   maximum of the 3 kHz boxcar spectrum that lies in the window (+ the G5 margin) and stands out by
   ≥ 20 % of its height (topographic prominence), so the skirt of a stronger hump outside the window
   never wins. Centroid, OBW80 and hump SNR stop at the valley toward a neighbouring hump (another
   prominent maximum ≥ 15 % of the picked one, ≥ 3.5 kHz away, valley ≤ 40 % of the lower peak); a
   sonde's own structure is no neighbour (RS41: two boxcar peaks ±1.1 kHz over a 0.70 dip). Toward a
   hump beyond the window with no such valley the region ends where that hump starts to dominate
   (> 1.5 × the picked peak), at the latest at the window edge.
7. **Gates.** Duration ≥ 25 ms, hump SNR ≥ 0 dB (−3 dB when tracking), OBW80 2–16 kHz (real sondes:
   RS41 5 kHz, M20-like ±4 kHz FSK ≤ 9.4 kHz), 3-bin share ≤ 0.8 (CW ≈ 1), inside the window
   (+0.5 kHz when acquiring, + the lock band when confirming or tracking; the NCO itself never leaves
   ±W), not blacklisted.
8. **Loop.** IDLE → (accepted burst) jump to the estimate → ACQUIRE → the next burst confirms →
   LOCKED (α 0.5 per burst for bursty, 0.3 per 0.5 s for continuous signals) → no accepted burst for
   5 s → HOLD (frozen; any accepted burst re-acquires; after 20 min slow return to home). The NCO
   moves only after a burst has ended or at a segment boundary of a continuous signal: never inside a
   frame, never on noise. An unconfirmed jump is reverted and blacklisted for 120 s (analysis-tap
   images). In ACQUIRE a clearly weaker burst elsewhere (−3 dB) does not displace the jump target.
   **Home preference** (two sondes in one window): the channel's home (nominal + `h`) is the prior
   for the sonde it is meant for. A sonde ≥ 3 kHz nearer home than the locked one and not more than
   6 dB weaker, seen twice within 10 s (estimates within 1 kHz), takes the AFC (`prefer`, then
   ACQUIRE as usual); if it is not confirmed the AFC returns to the lock without a blacklist entry
   and does not prefer that frequency again for 30 s. In ACQUIRE a burst elsewhere does not re-jump
   away from a target that is clearly nearer home, and when overlapping bursts put a stronger hump
   (≤ 6 dB) clearly farther from home, a hump at the target still confirms it. Otherwise the first
   sonde keeps the lock.
   A continuous lock that stays within ±1 dB / ±100 Hz (30 s means) for 20 min is released as a
   stationary emitter and masked until its level changes by 3 dB.
9. **Dead or collapsed input.** `sdr.c` flags an IQ block whose samples repeat (≥ 90 % of every 8th
   pair equal: an rtl_tcp bridge's pacing filler during a device stall, or zeros). Such blocks, and
   blocks whose mean per-bin power falls below −8 dB of the learned noise level, are frozen: nothing
   is learned (noise level, lines, noise shape), a burst cut by the stall is dropped, nothing is
   evaluated and the loop clock stops, so every timer, hold and blacklist entry resumes where it was
   when real IQ returns. A collapse that is not a dead input and lasts 30 s is taken as a real level
   step (gain change): the noise level is relearned (~0.8 s) and operation continues.
10. **Class.** From the burst durations: S < 0.35 s ≤ L < 1.2 s ≤ C (lock band ±1500/±800/±1000 Hz).

Constants are fixed in `bafc.c` (one bench tuning pass, documented at each constant). The only
per-channel number is the window W.

## Recommended windows

| Channel type | W with the station LO corrected | W while the LO error is unknown |
|---|---|---|
| RS41, DFM, iMet | 6 kHz | 14 kHz |
| M10, M20, LMS6, MRZ, unknown | 10 kHz | 18 kHz |
| 10 MS/s pilot (one wide channel) | — | 25 kHz (m is 10 for any W ≤ 54, so a wider window costs nothing) |

Two channels of one sdrtst must not overlap: |f_i − f_j| ≥ W_i + W_j. At that spacing two sondes on
their nominal frequencies stay separate (each channel looks at its window + 2 kHz only); a neighbour
nearer than about 8 kHz to the wanted sonde (RS41) cannot be separated by any spectral estimate.

## CPU

x86-64 (WSL, gcc 12 -O2), 2.048 MS/s, 5 channels W 10, squelch 0 (burst-AFC channels never sleep):
`-b 1` costs about 1.17 × the classic binary (fine NCO and tap about +4 %, analysis about +12 %, of it ~1 %
for the second detector while LOCKED); without `-b` the cost is unchanged. 10 MS/s, one channel W 25:
about 1.04 ×. Not yet measured on the R5C (Cortex-A55).

## Known limits

- Very strong sources (≳ 50 dB per bin above the noise, i.e. a sonde within a few km) can leave an
  analysis-tap image strong enough to survive confirmation; IQ-imbalance images of strong sondes in
  mirror channels are decodable and not an AFC matter.
- A strong stationary CW inside the hump of a wide (±4 kHz deviation) M10/M20-like sonde biases the
  lock by up to ~0.8 kHz (inside its ±1.5 kHz lock band); for RS41 the same case stays ≤ 70 Hz.
- A non-sonde FSK burster inside the window can be acquired (decoder/CRC confirmation is a later
  step).
- Two sondes in one window: the one nearer home wins (see step 8). A sonde locked more than 3 kHz
  from home therefore gives way to another one nearer home that is at most 6 dB weaker; with the
  station LO uncorrected and no learned `h`, "nearer home" is judged on the received frequency.
  While the first sonde holds the lock the newcomer's first 2 bursts are not centred (2–3 frames).
- A sonde is not followed outside ±W (spectral ownership). On the 10 MS/s pilot use W 25: with
  W 14 a sonde 15–21 kHz from the channel stays where the wide IF happens to decode it, while the
  classic ±97 kHz step AFC follows it.
- A continuous sonde (or RS41 extended frames, ~93 % duty) is as "present" as a CW; its tones are
  kept out of the line map only by the OFF gating and the line-width test, so one at the edge of
  ±(W + 2 kHz) that the detector does not see may still get lines learned.
- The centroid carries the frame's data bias (RS41: about −20…−40 Hz).
- A stronger sonde just outside the window (or in the adjacent channel, nearer than its nominal)
  biases the estimate of the wanted one inward by up to about 1.5 kHz (the region ends where the
  stronger hump dominates); decoding is not affected on the bench.
- After a real drop of the noise level by more than 8 dB (gain change) the AFC is frozen for 30 s
  before it relearns the level.
- A dead input that is not constant (e.g. a stalled source sending low-level garbage) is caught only
  by the −8 dB collapse test.

Bench evidence and the full acceptance results: commit message of the commit that added this file.
