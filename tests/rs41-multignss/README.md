# RS41 multi-GNSS output test

Regression test for the JSON keys that `sondemod` adds to new-format RS41 frames (firmware 0x50DD, blocks 0x82/0x83/0x96): `gnss`, `auth` and `gnssmode`. FUTURE-WORK.md describes the fields.

```
make -C src OUT=$PWD/out-test/ prepare $PWD/out-test/sondemod     # or any other build of this tree
python3 tests/rs41-multignss/run.py out-test/sondemod
```

Linux or WSL with Python 3 is enough; the script needs no other packages. Each `frames/*.hex` file is one case. A fresh `sondemod -o <port> -j <file> -p 2 -v` receives each frame as one 520-byte UDP datagram, the way sondeudp sends them. The script then checks three things:

1. The JSON lines and the `-v` output must equal `golden/<case>.jsonl` and `golden/<case>.stdout` byte for byte. The UDP source port is masked.
2. On every line, `gnss`, `auth` and `gnssmode` must equal what the script decodes from the frame bytes on its own: the block walk with CRC check, the 0x82 tail, the 0x83 mask, nibbles and C/N0, and calibration subframe 0x31. Frames without a CRC-good 0x82/0x83 must not carry these keys.
3. Fixed values: Y2642669 reports DOP V/H/T 0.77/0.49/0.44, and Y2743564 reports 0.77/0.54/0.49.

The goldens of the two classic cases (`syn_classic_*`) were produced by fork master 3d79d88, before these fields existed, so a pass also shows that classic output is unchanged. `--update` rewrites every golden from the given binary. Review the diff before committing it.

## Frames

| file | origin |
|---|---|
| `Y2642669_6586_6674.hex` | real, public: two off-air frames of Y2642669 (Sofia, 2026-11-03), from armel/uv-k1-k5v3-firmware-custom PR #769 |
| `Y2743564_6149.hex` | real, public: one frame of Y2743564 in fast descent (2026-11-01), from sgoudelis/ground-station `rs41gnss.hex` |
| `syn_*.hex` | synthetic, made by an independent RS41 frame builder with valid RS parity and CRCs; not a real sonde. Their 0x82 tail and C/N0 bytes are arbitrary, for example DOP 197.12 |

The synthetic new-format cases cover these situations:
- more than 32 used SVs (`popc`, and SVs past slot 32 listed without a value);
- a mask that disagrees with the nibbles;
- no 0x96 block;
- a bad 0x82, which drops all new keys;
- a bad 0x83, which leaves only the 0x82 keys;
- a 60-frame sequence with a full calibration cycle (`gnssmode` from frame 2038 on) and non-zero centiseconds (`-v` prints `.cc`).
