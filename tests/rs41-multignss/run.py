#!/usr/bin/env python3
"""Regression test for sondemod's RS41 multi-GNSS output (blocks 0x82/0x83/0x96).

usage:  python3 tests/rs41-multignss/run.py <path/to/sondemod> [--update]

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
The classic goldens were produced by fork master 3d79d88 (before the multi-GNSS fields), so check 1 also
proves that classic output did not change. --update rewrites the goldens from the given binary; review the
diff before committing it. Needs Linux (or WSL) and Python 3 only.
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


def run_case(sondemod, frames):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    tmpd = tempfile.mkdtemp(prefix="rs41mg_")
    jfn = os.path.join(tmpd, "out.json")
    proc = subprocess.Popen([sondemod, "-o", str(port), "-j", jfn, "-p", "2", "-v"], cwd=tmpd,
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    time.sleep(0.5)
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    for f in frames:
        tx.sendto(f[:520] + bytes(max(0, 520 - len(f))), ("127.0.0.1", port))
        time.sleep(0.05)
    tx.close()
    time.sleep(0.8)
    proc.terminate()
    try:
        out, err = proc.communicate(timeout=10)
    except subprocess.TimeoutExpired:
        proc.kill()
        out, err = proc.communicate()
    lines = open(jfn, encoding="latin-1").read().splitlines() if os.path.exists(jfn) else []
    stdout = re.sub(r"UDP:127\.0\.0\.1:\d+", "UDP:127.0.0.1:PORT", out.decode("latin-1"))
    san = [l for l in err.decode("latin-1").splitlines() if "runtime error" in l or "Sanitizer" in l]
    return lines, stdout, san


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    sondemod, update = os.path.abspath(sys.argv[1]), "--update" in sys.argv[2:]
    fails = []
    total = 0
    for name in sorted(f[:-4] for f in os.listdir(FRAMES) if f.endswith(".hex")):
        frames = read_frames(os.path.join(FRAMES, name + ".hex"))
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
        print("%-32s frames %3d  json %3d  with gnss %3d%s" % (name, len(frames), len(lines), n_g,
                                                             "  sanitizer lines %d (stderr)" % len(san) if san else ""))
        for l in sorted(set(san))[:3]:
            print("    " + l[:160])
    for f in fails:
        print("FAIL", f)
    print("%s: %d JSON lines checked, %d failures%s" % ("PASS" if not fails else "FAIL", total, len(fails),
                                                        " (goldens rewritten)" if update else ""))
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
