# RS41 multi-GNSS and humidity output test

Regression test for the JSON keys that `sondemod` adds to new-format RS41 frames (firmware 0x50DD, blocks 0x82/0x83/0x96): `gnss`, `auth` and `gnssmode`. It also covers the RS41 humidity (RH2 by default, the old formula with `-H`). FUTURE-WORK.md describes the fields and the humidity model.

```
make -C src OUT=$PWD/out-test/ prepare $PWD/out-test/sondemod     # or any other build of this tree
python3 tests/rs41-multignss/run.py out-test/sondemod
```

Linux or WSL with Python 3 is enough; the script needs no other packages. Each `frames/*.hex` file is one case. A fresh `sondemod -o <port> -j <file> -p 2 -v` receives each frame as one 520-byte UDP datagram, the way sondeudp sends them. The script then checks five things:

1. The JSON lines and the `-v` output must equal `golden/<case>.jsonl` and `golden/<case>.stdout` byte for byte. The UDP source port is masked.
2. On every line, `gnss`, `auth` and `gnssmode` must equal what the script decodes from the frame bytes on its own: the block walk with CRC check, the 0x82 tail, the 0x83 mask, nibbles and C/N0, and calibration subframe 0x31. Frames without a CRC-good 0x82/0x83 must not carry these keys.
3. Fixed values: Y2642669 reports DOP V/H/T 0.77/0.49/0.44, and Y2743564 reports 0.77/0.54/0.49.
4. Humidity, for the cases that have a `frames/<case>.rh2ref` file. That file holds, per frame, the RH2 value and the value before limiting from rs1729 `rs41mod --rawhex --ptu2` (a696210, with a local patch that only prints them to 4 decimals). `ptu.h` must be on exactly those frames and equal the reference within 0.06 (it is rounded to 0.1). `ptu.hraw` must be there, equal to the value before limiting within 0.06, when that value rounded to 0.1 is outside 0..100, and must be missing otherwise (within 0.01 of the rounding boundary either is accepted).
5. The `-H` switch: a second run with `-H` must equal `golden/<case>.H.jsonl` and `.H.stdout` where those exist, otherwise the normal golden. The `.H` goldens were written with `--update-legacy` by fork master 863336c, i.e. the output before RH2. So `-H` restores the old output byte for byte, and it changes nothing for cases without RS41 humidity.

The goldens of the two classic cases (`syn_classic_*`) were produced by fork master 3d79d88, before these fields existed, so a pass also shows that classic output is unchanged. None of the older cases carries humidity, so RH2 left their goldens unchanged. `--update` rewrites the normal goldens from the given binary. `--update-legacy` writes the `.H` goldens of the humidity cases from the given binary run without `-H`; use a build of 863336c for that. Review the diff before committing it.

## Frames

| file | origin |
|---|---|
| `Y2642669_6586_6674.hex` | real, public: two off-air frames of Y2642669 (Sofia, 2026-11-03), from armel/uv-k1-k5v3-firmware-custom PR #769 |
| `Y2743564_6149.hex` | real, public: one frame of Y2743564 in fast descent (2026-11-01), from sgoudelis/ground-station `rs41gnss.hex` |
| `syn_*.hex` | synthetic, made by an independent RS41 frame builder with valid RS parity and CRCs; not a real sonde. Their 0x82 tail and C/N0 bytes are arbitrary, for example DOP 197.12 |
| `syn_rh2_*.hex` | synthetic, same builder, with a full PTU calibration cycle. No value comes from a real sonde's calibration. The reference resistors and capacitors are the values documented in DF9DQ ra-firmware `rs41private.h` (BSD-3-Clause), the Taylor coefficients of both temperature sensors are quadratic fits to the IEC 60751 Pt1000 curve, and everything else (correction polynomials, the 7×6 humidity matrix, the pressure-correction vectors, the pressure matrix) was invented for this test. The `.hex` header lists every value and its origin. The measurements follow a synthetic profile |

The synthetic new-format cases cover these situations:
- more than 32 used SVs (`popc`, and SVs past slot 32 listed without a value);
- a mask that disagrees with the nibbles;
- no 0x96 block;
- a bad 0x82, which drops all new keys;
- a bad 0x83, which leaves only the 0x82 keys;
- a 60-frame sequence with a full calibration cycle (`gnssmode` from frame 2038 on) and non-zero centiseconds (`-v` prints `.cc`).

The two humidity cases (64 frames each; the `.hex` headers list the frames):
- `syn_rh2_classic_sg_seq64`: classic RS41-SG, so the pressure comes from the GNSS altitude. It covers:
  - frames with no position at all, so no pressure;
  - a bad 0x7B and a 0x7B without fix, where the previous frame's altitude is used;
  - raw RH above 100 and below 0, RH below 0.1, and raw RH just above 100 and just below 0 (both round to the limit, so no `hraw`);
  - frames where only the old formula has humidity (calibration subframes 0x2A–0x2E not yet received).
- `syn_rh2_new_sgp_seq64`: new-format RS41-SGP with measured pressure, descending. It covers raw RH above 100, RH just below 100, RH 0.5, and a bad 0x82.

For the frames where rs1729 has no value, the reference comes from a twin frame that carries the position sondemod uses. rs1729 has no value when a frame has a bad block (it then drops the PTU) or a 0x7B without fix.
