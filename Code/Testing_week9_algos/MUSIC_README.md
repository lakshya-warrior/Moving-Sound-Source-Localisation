# Testing_week9_algos = Testing_week9 + MUSIC

A copy of `Testing_week9` with one extra DOA algorithm, **MUSIC**, next to GCC-PHAT and SRP-PHAT.
Everything else is unchanged.

Use it with `--method music`:

```bash
uv run locate.py node --name A --port ... --method music --send <fuse-IP>:5005
uv run locate.py sim --traj circle --method music --web
uv run locate.py bench --quick          # gcc, srp, music, combined on identical audio
uv run locate.py bench --methods gcc,srp,music
```

## How it works (dsp.py, `ArrayModel.music*`)
Per frequency bin the 3x3 mic covariance R(f) is built from the same Welch-averaged spectra GCC/SRP use.
Its principal eigenvector is the signal subspace (one source, so the noise subspace has dimension 2).
d(theta, f) = 1 - |a^H v|^2 / 3 is how far the steering vector is from that subspace. Per-bin pseudo-spectrum
eps/(d+eps) is averaged over the coherence-weighted bins. Like SRP, a few elevations are scanned so a
raised speaker doesn't shift the azimuth. With 3 mics MUSIC resolves one source only.

## What changed vs Testing_week9
- `dsp.py`: `music_table / music_curve / music / music_snapshot`; `method="music"` in `StreamingDOA`
  (SRP/GCC are no longer run when only music is selected). `combined` is unchanged (SRP + GCC).
- `config.py`: `MUSIC_EPS`, `MUSIC_MIN_COHERENCE`.
- `locate.py`, `bench.py`: `music` added to the method lists.
- `tests/test_dsp.py`: music added to the direction and elevated-source tests; the "bad method" test now uses "bogus".
- Not changed: protocol, fusion, dashboard. The per-algorithm `alg` message still carries only gcc/srp, so the
  Algorithms page shows nothing for MUSIC; the bearing itself (used = "music") is fused and shown as usual.

## Update: all three work together, dashboard, study
- **Combined = SRP + GCC + MUSIC** (`dsp.StreamingDOA._decide3`). SRP is still the primary bearing; GCC and MUSIC vote.
  All agree -> `used = srp+gcc+music`. One disagrees and SRP is clearly peaked -> SRP with a wider sigma (`srp+gcc*`).
  GCC and MUSIC agree against a weak SRP -> their circular mean (`gcc+music`). SRP not ok -> GCC / MUSIC step in
  if SRP is at least weakly peaked at the same direction. `config.COMBINED_USE_MUSIC = False` gives the week 9 rule back.
  Cost: about 4x the CPU of the old combined (about 85 ms per second of one node's audio on a laptop core, 8 %).
- **Messages:** `alg` now has `music` as well as `gcc` and `srp`; `diag` carries the MUSIC curve (`protocol.py`).
  A week 9 fuse laptop rejects these (unknown key), so run this folder on every laptop.
- **Dashboard:** Algorithms page has a MUSIC tab / card / fix / bearings / stability row; Node page has a MUSIC polar plot next to SRP's;
  MUSIC has its own colour; the descriptions and Q&A mention it.
- **study.py:** new study `algos` (also part of the default run): the same recorded audio through gcc, srp, music and
  combined; bearing error per node, valid %, position error, per-point winner, CPU. Output `study/study.md`,
  `algos.csv`, `algos_per_point.csv`, `algos.png`.
  `uv run study.py sessions/<folder> --only algos`
