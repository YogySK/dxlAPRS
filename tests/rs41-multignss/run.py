#!/usr/bin/env python3
"""Regression test for sondemod's RS41 multi-GNSS output (blocks 0x82/0x83/0x96) and RS41 humidity (RH2, -H).

usage:  python3 tests/rs41-multignss/run.py <path/to/sondemod> [--update | --update-legacy]

Every frames/*.hex file is one case. A fresh "sondemod -o <port> -j <file> -p 2 -v" receives each frame
as one 520-byte UDP datagram (zero padded, no sdrtst trailer), the way sondeudp hands RS41 frames over.
Checks per case:
  1. the JSON lines equal golden/<case>.jsonl byte for byte, and the -v output equals
     golden/<case>.stdout (UDP source port masked);
  2. on every JSON line, "gnss", "auth" and "gnssmode" equal what this script decodes from the frame
     bytes on its own (block walk with CRC check, 0x82 tail, 0x83 mask/nibbles/C/N0, calibration
     subframe 0x31), and they are absent when the frame has no CRC-good 0x82/0x83 block;
  3. literal values: Y2642669 reports VDOP/HDOP/TDOP 0.77/0.49/0.44 (equal to the broadcast-ephemeris
     geometry of its used-SV set), Y2743564 0.77/0.54/0.49.
  4. humidity: for a case with frames/<case>.rh2ref (rs1729 rs41mod --ptu2 RH2 per frame and the value before
     limiting, 4 decimals), "ptu.h" is on exactly those frames and equals the reference within 0.06 (it is
     rounded to 0.1). "ptu.hraw" must be there, equal to the value before limiting within 0.06, when that value
     rounded to 0.1 is outside 0..100, and must be missing when it is inside (values within 0.01 of the rounding
     boundary at -0.05/100.05 accept both).
  5. switch -H (old humidity formula): the run with -H must equal golden/<case>.H.jsonl/.H.stdout where those
     exist (written by --update-legacy from fork master 863336c, i.e. the output before RH2), else the default
     golden. So -H gives the old output byte for byte and changes nothing where there is no RS41 humidity.
The classic goldens were produced by fork master 3d79d88 (before the multi-GNSS fields), so check 1 also
proves that classic output did not change. --update rewrites the default goldens from the given binary;
--update-legacy writes the .H goldens of the humidity cases from the given binary run WITHOUT -H (use a build
of 863336c). Review the diff before committing it. Needs Linux (or WSL) and Python 3 only.
"""
import json
import os
import re
import socket
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
FRAMES = os.path.join(HERE, "frames")
GOLDEN = os.path.join(HERE, "golden")

LITERAL = {  # (serial, frame) -> expected gnss values
    ("Y2642669", 6586): {"vdop": 0.77, "hdop": 0.49, "tdop": 0.44, "sat": 30},
    ("Y2642669", 6674): {"vdop": 0.77, "hdop": 0.49, "tdop": 0.44, "sat": 30},
    ("Y2743564", 6149): {"vdop": 0.77, "hdop": 0.54, "tdop": 0.49, "sat": 29},
}
SYSNAMES = ("gps", "gal", "glo", "bds")
SYSCH = "GERC"
SYSBASE = (0, 32, 72, 104)  # Vaisala split: G 1-32, E 33-72, R 73-104, C 105-168


def crc16(data):
    r = 0xFFFF
    for b in data:
        r ^= b << 8
        for _ in range(8):
            r = ((r << 1) ^ 0x1021) & 0xFFFF if r & 0x8000 else (r << 1) & 0xFFFF
    return r


def blocks(fr):
    """Block walk from 0x39 like sondemod: stops at the first bad CRC or at 0x76."""
    out = {}
    p = 0x39
    while p + 4 < len(fr):
        t, n = fr[p], fr[p + 1]
        d = p + 2
        if d + n + 2 > len(fr):
            break
        data = fr[d:d + n]
        if (fr[d + n] | fr[d + n + 1] << 8) != crc16(data):
            break
        out.setdefault(t, data)
        if t == 0x76:
            break
        p = d + n + 2
    return out


def sysof(idx):
    return 0 if idx <= 32 else 1 if idx <= 72 else 2 if idx <= 104 else 3


def expected_gnss(bl, cal):
    """-> dict of the keys the JSON line must carry (empty for frames without 0x82/0x83)."""
    b82 = bl.get(0x82) if len(bl.get(0x82, b"")) == 0x26 else None
    b83 = bl.get(0x83) if len(bl.get(0x83, b"")) == 0x29 else None
    if b82 is None and b83 is None:
        return {}
    g = {}
    if b82 is not None:
        for k, off in (("vdop", 26), ("hdop", 28), ("tdop", 30)):
            g[k] = (b82[off] | b82[off + 1] << 8) / 100.0
        g["q32"], g["q33"], g["mux"] = b82[32], b82[33], b82[35:38].hex()
    if b83 is not None:
        svs = [8 * j + n + 1 for j in range(21) for n in range(8) if b83[4 + j] >> n & 1]
        cnt = [0, 0, 0, 0]
        for i in svs:
            cnt[sysof(i)] += 1
        g["n"] = dict(zip(SYSNAMES, cnt))
        cno = {SYSNAMES[k]: b83[k] for k in range(4) if b83[k] != 0xFF}
        if cno:
            g["cno"] = cno
        nib = [b83[25 + k // 2] >> (4 * (k % 2)) & 15 for k in range(32)]
        if svs:
            g["sv"] = ",".join("%s%02d" % (SYSCH[sysof(i)], i - SYSBASE[sysof(i)]) + (":%d" % nib[k] if k < 32 else "")
                               for k, i in enumerate(svs))
        nz = sum(1 for v in nib if v)
        if len(svs) != nz:
            g["popc"] = len(svs)
    out = {"gnss": g}
    if 0x96 in bl:
        out["auth"] = 1
    if 49 in cal:
        out["gnssmode"] = cal[49][8:10].hex()
    return out


def read_frames(path):
    fr = []
    for line in open(path, encoding="ascii"):
        line = line.strip()
        if line and not line.startswith("#"):
            fr.append(bytes.fromhex(line.split()[0]))
    return fr


def read_rh2ref(path):
    """frames/<case>.rh2ref: 'frame rh2 pressure rh2_before_limiting' lines -> {frame: (rh2, rh2_before_limiting)}"""
    ref = {}
    for line in open(path, encoding="ascii"):
        line = line.strip()
        if line and not line.startswith("#"):
            v = line.split()
            ref[int(v[0])] = (float(v[1]), float(v[3]))
    return ref


def check_humidity(name, lines, ref, fails):
    """check 4: "ptu.h"/"ptu.hraw" against the rs1729 RH2 reference -> number of lines with "h" """
    n = 0
    for l in lines:
        j = json.loads(l)
        fn, ptu = j.get("up"), j.get("ptu", {})
        if "h" not in ptu:
            if fn in ref:
                fails.append("%s #%s: no humidity, rs1729 RH2 %.4f" % (name, fn, ref[fn][0]))
            continue
        n += 1
        if fn not in ref:
            fails.append("%s #%s: humidity %s without rs1729 RH2 reference" % (name, fn, ptu["h"]))
            continue
        r, u = ref[fn]
        if abs(ptu["h"] - r) > 0.06:
            fails.append("%s #%s: h %s, rs1729 RH2 %.4f" % (name, fn, ptu["h"], r))
        raw = ptu.get("hraw")
        if min(abs(u + 0.05), abs(u - 100.05)) <= 0.01:
            want = None                                  # at the rounding boundary: either is fine
        else:
            want = u < -0.05 or u > 100.05
        if raw is not None and (abs(raw - u) > 0.06 or 0.0 <= raw <= 100.0):
            fails.append("%s #%s: hraw %s, rs1729 RH2 before limiting %.4f" % (name, fn, raw, u))
        elif want is not None and want != (raw is not None):
            fails.append("%s #%s: hraw %s, rs1729 RH2 before limiting %.4f (%s)" % (
                name, fn, raw, u, "missing" if want else "unexpected"))
    return n


def run_case(sondemod, frames, extra=()):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    tmpd = tempfile.mkdtemp(prefix="rs41mg_")
    jfn = os.path.join(tmpd, "out.json")
    fo = open(os.path.join(tmpd, "stdout"), "wb")
    fe = open(os.path.join(tmpd, "stderr"), "wb")
    proc = subprocess.Popen([sondemod, "-o", str(port), "-j", jfn, "-p", "2", "-v"] + list(extra), cwd=tmpd,
                            stdout=fo, stderr=fe)
    time.sleep(0.5)
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    for f in frames:
        tx.sendto(f[:520] + bytes(max(0, 520 - len(f))), ("127.0.0.1", port))
        time.sleep(0.05)
    tx.close()
    time.sleep(0.8)
    proc.terminate()
    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()
    fo.close()
    fe.close()
    # files, not pipes: with 64 frames the -v output can fill a pipe and stall sondemod (lost datagrams)
    out = open(os.path.join(tmpd, "stdout"), "rb").read()
    err = open(os.path.join(tmpd, "stderr"), "rb").read()
    lines = open(jfn, encoding="latin-1").read().splitlines() if os.path.exists(jfn) else []
    stdout = re.sub(r"UDP:127\.0\.0\.1:\d+", "UDP:127.0.0.1:PORT", out.decode("latin-1"))
    san = [l for l in err.decode("latin-1").splitlines() if "runtime error" in l or "Sanitizer" in l]
    return lines, stdout, san


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    sondemod, update = os.path.abspath(sys.argv[1]), "--update" in sys.argv[2:]
    update_legacy = "--update-legacy" in sys.argv[2:]
    fails = []
    total = 0
    for name in sorted(f[:-4] for f in os.listdir(FRAMES) if f.endswith(".hex")):
        frames = read_frames(os.path.join(FRAMES, name + ".hex"))
        refpath = os.path.join(FRAMES, name + ".rh2ref")
        gjh, gsh = os.path.join(GOLDEN, name + ".H.jsonl"), os.path.join(GOLDEN, name + ".H.stdout")
        if update_legacy:
            if os.path.exists(refpath):
                lines, stdout, san = run_case(sondemod, frames)
                open(gjh, "w", encoding="latin-1", newline="\n").write("".join(l + "\n" for l in lines))
                open(gsh, "w", encoding="latin-1", newline="\n").write(stdout)
                print("%-32s legacy goldens written (%d JSON lines)" % (name, len(lines)))
            continue
        lines, stdout, san = run_case(sondemod, frames)
        gj, gs = os.path.join(GOLDEN, name + ".jsonl"), os.path.join(GOLDEN, name + ".stdout")
        if update:
            os.makedirs(GOLDEN, exist_ok=True)
            open(gj, "w", encoding="latin-1", newline="\n").write("".join(l + "\n" for l in lines))
            open(gs, "w", encoding="latin-1", newline="\n").write(stdout)
        # 1. goldens
        want = [l.rstrip("\r") for l in open(gj, encoding="latin-1").read().splitlines()] if os.path.exists(gj) else None
        if want != lines:
            fails.append("%s: JSON differs from golden (%s vs %s lines)" % (name, len(lines), None if want is None else len(want)))
        wants = open(gs, encoding="latin-1").read().replace("\r\n", "\n") if os.path.exists(gs) else None
        if wants != stdout:
            fails.append("%s: -v output differs from golden" % name)
        # 2. independent decode, per serial: calibration subframes as sondemod keeps them (first copy wins)
        cal = {}
        exp = {}
        for f in frames:
            bl = blocks(f)
            b79 = bl.get(0x79)
            if b79 is None or len(b79) < 40:
                continue
            ser = b79[2:10].decode("latin-1")
            fn = b79[0] | b79[1] << 8
            c = cal.setdefault(ser, {})
            if b79[23] <= 50 and b79[23] not in c:
                c[b79[23]] = b79[24:40]
            exp[(ser, fn)] = expected_gnss(bl, c)
        n_g = 0
        for l in lines:
            total += 1
            j = json.loads(l)
            key = (j.get("id"), j.get("up"))
            e = exp.get(key)
            if e is None:
                fails.append("%s: JSON for unknown frame %s" % (name, key))
                continue
            got = {k: j[k] for k in ("gnss", "auth", "gnssmode") if k in j}
            if got != e:
                fails.append("%s #%s: got %s, decoded %s" % (name, key[1], json.dumps(got)[:300], json.dumps(e)[:300]))
            if "gnss" in j:
                n_g += 1
                if "vdop" in j["gnss"] and not re.search(r'"vdop":\d+\.\d\d,"hdop":\d+\.\d\d,"tdop":\d+\.\d\d,', l):
                    fails.append("%s #%s: DOP not printed with exactly 2 decimals" % (name, key[1]))
            # 3. literal values
            lit = LITERAL.get(key)
            if lit is not None:
                g = j.get("gnss", {})
                for k in ("vdop", "hdop", "tdop"):
                    if g.get(k) != lit[k]:
                        fails.append("%s #%s: %s %s != %s" % (name, key[1], k, g.get(k), lit[k]))
                if j.get("sat") != lit["sat"] or j.get("leaps") != 0:
                    fails.append("%s #%s: sat %s leaps %s" % (name, key[1], j.get("sat"), j.get("leaps")))
        # 4. humidity against the rs1729 reference
        n_h = check_humidity(name, lines, read_rh2ref(refpath), fails) if os.path.exists(refpath) else 0
        # 5. -H: old humidity formula, output as before RH2
        lines_h, stdout_h, san_h = run_case(sondemod, frames, ("-H",))
        san += san_h
        legacy = os.path.exists(gjh)
        if legacy:
            want_h = [l.rstrip("\r") for l in open(gjh, encoding="latin-1").read().splitlines()]
            want_hs = open(gsh, encoding="latin-1").read().replace("\r\n", "\n") if os.path.exists(gsh) else None
        else:
            want_h, want_hs = want, wants
        if lines_h != want_h:
            fails.append("%s: -H JSON differs from %s" % (name, "the legacy golden" if legacy else "the golden"))
        if stdout_h != want_hs:
            fails.append("%s: -H -v output differs from %s" % (name, "the legacy golden" if legacy else "the golden"))
        print("%-32s frames %3d  json %3d  with gnss %3d  with h %3d%s" % (name, len(frames), len(lines), n_g, n_h,
                                                                        "  sanitizer lines %d (stderr)" % len(san) if san else ""))
        for l in sorted(set(san))[:3]:
            print("    " + l[:160])
    for f in fails:
        print("FAIL", f)
    if update_legacy:
        return 0
    print("%s: %d JSON lines checked, %d failures%s" % ("PASS" if not fails else "FAIL", total, len(fails),
                                                        " (goldens rewritten)" if update else ""))
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
