#!/usr/bin/env python3
"""Convert a node's 3-mic recording (rec_<node>_..._all.wav) to CSV: one row per audio sample.

    python3 wav2csv.py recA_A_20261201_190243_all.wav            # -> recA_A_20261201_190243_all.csv
    python3 wav2csv.py a_all.wav b_all.wav c_all.wav             # several files
    python3 wav2csv.py a_all.wav -o out.csv                      # chosen output name (one file)

Columns: sample, t_s (seconds from start), t_fuse (fusion-clock time, if the .json is next to the
WAV), mic1, mic2, mic3 (raw int16 values).  Standard library + numpy only.
"""
import argparse
import csv
import json
import os
import sys
import wave

import numpy as np


def convert(path, out=None):
    with wave.open(path, "rb") as w:
        ch, sw, fs, n = w.getnchannels(), w.getsampwidth(), w.getframerate(), w.getnframes()
        raw = w.readframes(n)
    if sw != 2:
        sys.exit(f"{path}: need 16-bit PCM")
    x = np.frombuffer(raw, dtype="<i2").reshape(-1, ch)
    t0 = None
    side = os.path.splitext(path)[0] + ".json"
    if os.path.exists(side):
        with open(side) as f:
            t0 = json.load(f).get("t_first_fuse")
    out = out or os.path.splitext(path)[0] + ".csv"
    head = ["sample", "t_s"] + (["t_fuse"] if t0 is not None else []) + [f"mic{i + 1}" for i in range(ch)]
    with open(out, "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(head)
        for k in range(0, len(x), 50000):
            blk = x[k:k + 50000]
            idx = np.arange(k, k + len(blk))
            ts = idx / fs
            rows = []
            for j in range(len(blk)):
                r = [int(idx[j]), f"{ts[j]:.6f}"]
                if t0 is not None:
                    r.append(f"{t0 + ts[j]:.6f}")
                r += [int(v) for v in blk[j]]
                rows.append(r)
            wr.writerows(rows)
    print(f"{path}: {len(x)} samples, {ch} mics, {fs} Hz -> {out}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="+")
    ap.add_argument("-o", "--out")
    a = ap.parse_args()
    if a.out and len(a.files) > 1:
        sys.exit("-o works with a single input file")
    for p in a.files:
        convert(p, a.out)
