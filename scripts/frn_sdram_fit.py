#!/usr/bin/env python3
"""Fit FRN_SDRAM_PROFILE cycle costs to builds with measured silicon times.

Input: a text file, one build per line:
    <label> <silicon_seconds> <path to qemu stderr log with the [sdram-cfg] lines>
The first line is the reference build. Every other build is compared to it as a
DELTA (counts minus reference counts vs seconds minus reference seconds), so boot
work and fixed overhead cancel and only the benchmark difference is fitted.

It first fits a FLAT model (one cost per read, one per write, no open-row effect), then
for every simulated geometry it grid-searches the four per-access costs
(read hit, read miss, write hit, write miss, in CPU cycles at 192 MHz) over
physically plausible ranges and reports the best fit and its per-build error.
A geometry that fits every delta with sane costs is the candidate; one that
cannot is ruled out. With few builds the costs are underdetermined: trust the
geometry ranking more than the exact constants.

Usage: frn_sdram_fit.py builds.txt [--mhz 192]
"""
import re
import sys

CFG_RE = re.compile(r"\[sdram-cfg\]\s+(.+?)\s+rd_hit=(\d+) rd_miss=(\d+) wr_hit=(\d+) wr_miss=(\d+)")

RD_HIT = range(1, 21)
RD_MISS = range(10, 81, 2)
WR_HIT = range(0, 21)
WR_MISS = range(0, 81, 4)


def load(path):
    cfgs = {}
    with open(path, errors="replace") as f:
        for line in f:
            m = CFG_RE.search(line)
            if m:
                cfgs[m.group(1)] = tuple(int(m.group(i)) for i in range(2, 6))
    if not cfgs:
        sys.exit(f"{path}: no [sdram-cfg] lines (was FRN_SDRAM_PROFILE=1 set and did qemu exit cleanly?)")
    return cfgs


def main():
    args = sys.argv[1:]
    mhz = 192.0
    if "--mhz" in args:
        i = args.index("--mhz")
        mhz = float(args[i + 1])
        del args[i:i + 2]
    if len(args) != 1:
        sys.exit(__doc__)
    builds = []
    with open(args[0]) as f:
        for line in f:
            line = line.split("#", 1)[0].strip()
            if line:
                label, secs, path = line.split(None, 2)
                builds.append((label, float(secs), load(path)))
    if len(builds) < 3:
        sys.exit("need a reference build plus at least two others")
    ref_label, ref_s, ref_c = builds[0]
    names = list(ref_c)
    print(f"reference: {ref_label} ({ref_s:.3f} s); fitting {len(builds) - 1} deltas at {mhz:g} MHz\n")
    results = []
    for name in names:
        deltas = []
        for label, secs, c in builds[1:]:
            d = [a - b for a, b in zip(c[name], ref_c[name])]
            deltas.append((label, secs - ref_s, d))
        best = None
        for rh in RD_HIT:
            for rm in RD_MISS:
                if rm < rh:
                    continue
                for wh in WR_HIT:
                    for wm in WR_MISS:
                        if wm < wh:
                            continue
                        err = 0.0
                        for _, ds, d in deltas:
                            est = (rh * d[0] + rm * d[1] + wh * d[2] + wm * d[3]) / (mhz * 1e6)
                            err += ((est - ds) / max(abs(ds), 0.05)) ** 2
                        if best is None or err < best[0]:
                            best = (err, rh, rm, wh, wm)
        results.append((best, name, deltas))
    # Flat model: no open-row effect, one cost per read and one per write (geometry-independent,
    # so the totals of any simulated geometry serve). Two parameters: well determined by 3+ builds.
    flat = None
    any_cfg = names[0]
    fdeltas = []
    for label, secs, c in builds[1:]:
        d = [a - b for a, b in zip(c[any_cfg], ref_c[any_cfg])]
        fdeltas.append((label, secs - ref_s, d[0] + d[1], d[2] + d[3]))
    for r in range(1, 201):
        for w in range(0, 201):
            err = 0.0
            for _, ds, nr, nw in fdeltas:
                est = (r * nr + w * nw) / (mhz * 1e6)
                err += ((est - ds) / max(abs(ds), 0.05)) ** 2
            if flat is None or err < flat[0]:
                flat = (err, r, w)
    err, r, w = flat
    print(f"{'FLAT (no geometry)':20s} rms rel err {(err / len(fdeltas)) ** 0.5 * 100:6.1f}%   read={r} write={w} cyc")
    for label, ds, nr, nw in fdeltas:
        print(f"    {label:18s} silicon {ds:+8.3f} s   model {(r * nr + w * nw) / (mhz * 1e6):+8.3f} s")
    print()
    results.sort(key=lambda r: r[0][0])
    for (err, rh, rm, wh, wm), name, deltas in results:
        rms = (err / len(deltas)) ** 0.5 * 100
        print(f"{name:20s} rms rel err {rms:6.1f}%   rd_hit={rh} rd_miss={rm} wr_hit={wh} wr_miss={wm} cyc")
        for label, ds, d in deltas:
            est = (rh * d[0] + rm * d[1] + wh * d[2] + wm * d[3]) / (mhz * 1e6)
            print(f"    {label:18s} silicon {ds:+8.3f} s   model {est:+8.3f} s")
    print("\nCosts are underdetermined with few builds; rank geometries by error, then confirm with a new build.")


if __name__ == "__main__":
    main()
