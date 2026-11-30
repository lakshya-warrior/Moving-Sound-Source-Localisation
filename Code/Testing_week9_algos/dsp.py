"""
Direction of arrival for one 3-mic node: GCC-PHAT (baseline), SRP-PHAT, MUSIC and a combined estimator,
run continuously on short overlapping sub-frames.

SIGN CONVENTION (verified by tests/test_dsp.py)
  Far-field plane wave from unit direction u (array -> source).  Mic k at p_k hears the wave at
  t_k = t0 - u.p_k / c  (the mic nearer the source hears it first).  For a pair (i, j)
      tau_ij = t_i - t_j = -u.(p_i - p_j) / c
  Cross spectrum S_ij = X_i conj(X_j) = |S| exp(-j w tau_ij), so the GCC peak sits at lag tau_ij
  and steering with exp(+j w tau_ij(theta)) aligns all pairs at the true theta.

PIPELINE per node
  chunks -> StreamingDOA.push() -> sub-frames (FRAME samples, Hann, hop FRAME_HOP)
         -> rFFT of the 3 channels, calibration phase correction, band FMIN..FMAX
         -> cross spectra of the 3 pairs, kept for the last K sub-frames (WINDOW_S)
  every UPDATE_S: sum cross spectra of the active sub-frames (Welch), PHAT-normalise,
  weight bins by inter-mic coherence, then
     GCC-PHAT: per-pair peak lag -> least-squares plane-wave direction
     SRP-PHAT: sum over pairs of the steered phase-transformed cross spectra on an angle grid
  Uncertainty comes from the scatter of single-sub-frame estimates inside the window.
"""
import math

import numpy as np

import config

PAIRS = [(0, 1), (0, 2), (1, 2)]


def unit(deg):
    r = math.radians(deg)
    return np.array([math.cos(r), math.sin(r)])


def angdiff(a, b):
    """Signed smallest difference a-b in degrees, in [-180, 180)."""
    return (a - b + 180.0) % 360.0 - 180.0


def circ_mean_std(angles_deg, w=None):
    """Weighted circular mean and circular standard deviation (deg)."""
    a = np.radians(np.asarray(angles_deg, float))
    w = np.ones_like(a) if w is None else np.asarray(w, float)
    z = np.sum(w * np.exp(1j * a)) / max(np.sum(w), 1e-12)
    R = min(abs(z), 1.0)
    std = math.degrees(math.sqrt(max(0.0, -2.0 * math.log(max(R, 1e-9)))))
    return math.degrees(np.angle(z)), std


class ArrayModel:
    """Geometry + precomputed steering tables for one node (all in the node frame)."""

    def __init__(self, mics, fs=config.FS, c=config.C, cal=(0, 0, 0), nfft=config.FRAME,
                 fmin=config.FMIN, fmax=config.FMAX, grid_deg=config.SRP_GRID_DEG,
                 gcc_interp=config.GCC_INTERP, elevations_deg=config.SRP_ELEVATIONS_DEG):
        self.P = np.asarray(mics, float)
        if self.P.shape != (3, 2):
            raise ValueError("need exactly 3 mic positions (x, y)")
        self.fs, self.c, self.nfft = float(fs), float(c), int(nfft)
        D = np.array([self.P[i] - self.P[j] for i, j in PAIRS])        # (3, 2)
        if abs(np.linalg.det(D[:2])) < 1e-6:
            raise ValueError("mics are collinear: a 3-mic node needs a triangle for 360 deg DOA")
        self.D = D
        self.maxlag = np.linalg.norm(D, axis=1) / self.c                 # s, per pair
        f = np.fft.rfftfreq(self.nfft, 1.0 / self.fs)
        self.band = np.nonzero((f >= fmin) & (f <= min(fmax, 0.49 * self.fs)))[0]
        self.f = f[self.band]
        self.w = 2 * np.pi * self.f
        self.window = np.hanning(self.nfft).astype(np.float32)
        self.set_cal(cal)

        # SRP steering table E[e, a, p, k] = exp(+j w_k tau_p(theta_a, phi_e)).
        # A source above or below the mic plane (elevation phi) shortens every in-plane delay by
        # cos(phi).  Scanning only phi = 0 makes SRP pick a wrong azimuth for such a source (a
        # speaker on a table, nodes on the floor), so it scans a few elevations and keeps, for each
        # azimuth, the best one.  GCC's least-squares fit is already immune to this.
        self.grid_deg = float(grid_deg)
        self.grid = np.arange(0.0, 360.0, self.grid_deg)
        self.elev = np.radians(np.asarray(elevations_deg, float))
        U = np.stack([np.cos(np.radians(self.grid)), np.sin(np.radians(self.grid))], axis=1)
        self.tau_grid = -(U @ D.T) / self.c                                # (ngrid, 3), in-plane
        tau = np.cos(self.elev)[:, None, None] * self.tau_grid[None]       # (nel, ngrid, 3)
        E = np.exp(1j * tau[..., None] * self.w[None, None, None, :])
        self.E = E.reshape(len(self.elev) * len(self.grid), -1).astype(np.complex64)

        # GCC lag tables: physical limit + 1 sample margin, step 1/interp sample
        self.lags = []
        self.Elag = []
        for p in range(3):
            ms = int(math.ceil(gcc_interp * (self.maxlag[p] * self.fs + 1.0)))
            lag = np.arange(-ms, ms + 1) / (gcc_interp * self.fs)
            self.lags.append(lag)
            self.Elag.append(np.exp(1j * lag[:, None] * self.w[None, :]).astype(np.complex64))

    def set_cal(self, cal):
        cal = np.asarray(cal, float)
        if cal.shape != (3,) or not np.all(np.isfinite(cal)) or np.any(np.abs(cal) > 64):
            raise ValueError(f"bad calibration {cal}")
        self.cal = cal
        # channel k is late by cal[k] samples -> advance it: X_k * exp(+j w cal_k / fs)
        self.cal_phase = np.exp(1j * self.w[None, :] * (cal[:, None] / self.fs)).astype(np.complex64)

    def tau_of(self, bearing_deg):
        return -(self.D @ unit(bearing_deg)) / self.c

    # ---------- spectra ----------
    def spectra(self, x):
        """x (nfft, 3) -> calibrated in-band spectra (3, nb)."""
        xw = (x - x.mean(axis=0)) * self.window[:, None]
        X = np.fft.rfft(xw, axis=0).T[:, self.band]
        return (X * self.cal_phase).astype(np.complex64)

    @staticmethod
    def cross(X):
        return np.stack([X[i] * np.conj(X[j]) for i, j in PAIRS])        # (3, nb)

    def phat(self, S, weight=None):
        """PHAT-normalised (and optionally weighted) cross spectra and their normaliser."""
        G = S / (np.abs(S) + 1e-12)
        if weight is not None:
            G = G * weight
            norm = 3.0 * float(np.sum(weight))
        else:
            norm = 3.0 * G.shape[1]
        return G, max(norm, 1e-9)

    # ---------- SRP-PHAT ----------
    def srp(self, G, norm):
        """Normalised SRP curve over the azimuth grid (best elevation per azimuth):
        1 = all pairs perfectly coherent at that angle."""
        p = (self.E @ G.reshape(-1)).real / norm
        return p.reshape(len(self.elev), len(self.grid)).max(axis=0)

    def srp_peak(self, curve, side_deg=25.0):
        n = len(curve)
        k = int(np.argmax(curve))
        y0, y1, y2 = curve[(k - 1) % n], curve[k], curve[(k + 1) % n]
        den = y0 - 2 * y1 + y2
        d = 0.5 * (y0 - y2) / den if den < -1e-12 else 0.0
        d = max(-0.5, min(0.5, d))
        peak_deg = (self.grid[k] + d * self.grid_deg) % 360.0
        peak_val = y1 - 0.25 * (y0 - y2) * d
        far = np.abs(angdiff(self.grid, peak_deg)) > side_deg
        side = float(curve[far].max()) if np.any(far) else -1.0
        # curvature -> half-power-ish width, a shape diagnostic
        curv = -den / (self.grid_deg ** 2) if den < 0 else 1e-9
        return peak_deg, float(peak_val), side, float(curv)

    # ---------- GCC-PHAT ----------
    def gcc_curves(self, G):
        return [(self.Elag[p] @ G[p]).real for p in range(3)]

    def gcc_lags(self, G, limit=True):
        """Sub-sample peak lag (s) of each pair. limit=True restricts to the physical range+1smp."""
        taus = []
        for p, cc in enumerate(self.gcc_curves(G)):
            k = int(np.argmax(cc))
            if 0 < k < len(cc) - 1:
                y0, y1, y2 = cc[k - 1], cc[k], cc[k + 1]
                den = y0 - 2 * y1 + y2
                d = 0.5 * (y0 - y2) / den if den < -1e-12 else 0.0
            else:
                d = 0.0
            step = self.lags[p][1] - self.lags[p][0]
            taus.append(self.lags[p][k] + d * step)
        return np.array(taus)

    def gcc_ls(self, taus):
        """Plane-wave least squares: u.(p_i-p_j) = -c tau_ij.  Returns (bearing, |u|, resid_smp)."""
        b = -self.c * taus
        u, *_ = np.linalg.lstsq(self.D, b, rcond=None)
        resid = float(np.linalg.norm(self.D @ u - b) / self.c * self.fs)
        return math.degrees(math.atan2(u[1], u[0])) % 360.0, float(np.linalg.norm(u)), resid

    # ---------- MUSIC (added in Testing_week9_algos) ----------
    # Narrowband MUSIC in every frequency bin, combined incoherently over the band.
    #   R(f)  = 3x3 spatial covariance of the 3 mics (from the same Welch-averaged spectra GCC/SRP use)
    #   v(f)  = principal eigenvector = signal subspace (one source -> noise subspace has dimension 2)
    #   a(theta, f) = steering vector, a_k = exp(+j w u(theta).p_k / c)   (same sign convention as srp())
    #   d(theta, f) = 1 - |a^H v|^2 / 3     distance of a(theta) from the signal subspace (0 = on it)
    # Per-bin MUSIC pseudo-spectrum 1/d, bounded as eps/(d+eps) so one perfect bin cannot dominate,
    # then averaged over the (coherence-weighted) bins.  Like SRP it scans a few elevations and keeps
    # the best one per azimuth.  Output is in (0, 1]: 1 = every bin's signal subspace sits exactly on
    # a(theta).  With only 3 mics there is a single noise-subspace pair, so MUSIC resolves ONE source.
    def music_table(self):
        if getattr(self, "_A", None) is None:
            U = np.stack([np.cos(np.radians(self.grid)), np.sin(np.radians(self.grid))], axis=1)   # (ng, 2)
            ph = (U @ self.P.T) / self.c                                                           # (ng, 3)
            ph = np.cos(self.elev)[:, None, None] * ph[None]                                       # (ne, ng, 3)
            A = np.exp(1j * ph[..., None] * self.w[None, None, None, :])                           # (ne, ng, 3, nb)
            A = np.conj(A.reshape(-1, 3, len(self.w))).astype(np.complex64)                        # conj(a): a^H v
            self._A = np.ascontiguousarray(A.transpose(1, 0, 2))                                   # (3, ne*ng, nb)
        return self._A

    def music_curve(self, v, weight=None, eps=config.MUSIC_EPS, elev_step=1):
        """v (3, nb): unit-norm signal-subspace vector per bin -> MUSIC curve over the azimuth grid.
        elev_step > 1 scans only every n-th elevation (used for the cheap per-sub-frame estimates)."""
        A = self.music_table()
        ne = len(self.elev)
        if elev_step > 1:
            A = A.reshape(3, ne, len(self.grid), -1)[:, ::elev_step].reshape(3, -1, A.shape[2])
            ne = len(range(0, ne, elev_step))
        v = v.astype(np.complex64)
        z = A[0] * v[0] + A[1] * v[1] + A[2] * v[2]                                    # a^H v, (ne*ng, nb)
        proj = (z.real ** 2 + z.imag ** 2) * (1.0 / 3.0)
        m = eps / (np.clip(1.0 - proj, 0.0, 1.0) + eps)
        if weight is not None and float(np.sum(weight)) > 0:
            c = (m @ weight) / float(np.sum(weight))
        else:
            c = m.mean(axis=1)
        return c.reshape(ne, len(self.grid)).max(axis=0)

    def music(self, S, P, weight=None):
        """Window MUSIC curve from summed cross spectra S (3 pairs, nb) and powers P (3 mics, nb)."""
        nb = S.shape[1]
        R = np.zeros((nb, 3, 3), np.complex128)
        for k in range(3):
            R[:, k, k] = P[k]
        for p, (i, j) in enumerate(PAIRS):                       # S_ij = X_i conj(X_j) = R_ij
            R[:, i, j] = S[p]
            R[:, j, i] = np.conj(S[p])
        R /= (np.trace(R, axis1=1, axis2=2).real[:, None, None] + 1e-12)
        _, V = np.linalg.eigh(R)                                  # ascending eigenvalues
        return self.music_curve(V[:, :, -1].T, weight)

    def music_snapshot(self, X):
        """Single sub-frame (rank-1 covariance): the signal subspace is the spectrum itself."""
        v = X / (np.linalg.norm(X, axis=0, keepdims=True) + 1e-12)
        return self.music_curve(v, elev_step=4)


class Estimate(dict):
    """dict with attribute access; one per update of a node."""
    __getattr__ = dict.get


class StreamingDOA:
    """Feed chunks with push(); poll() returns new Estimates (node-local bearings).

    Holds only the last K sub-frames' cross spectra, so memory/CPU per update is constant."""

    def __init__(self, mics, cal=(0, 0, 0), fs=config.FS, c=config.C, method=config.METHOD,
                 frame=config.FRAME, hop=config.FRAME_HOP, window_s=config.WINDOW_S,
                 update_s=config.UPDATE_S, weighting=config.WEIGHTING, keep_curves=False, **kw):
        if method not in ("gcc", "srp", "music", "combined"):
            raise ValueError("method must be gcc, srp, music or combined")
        if not (16 <= hop <= frame):
            raise ValueError("need 16 <= hop <= frame")
        self.m = ArrayModel(mics, fs=fs, c=c, cal=cal, nfft=frame, **kw)
        self.fs, self.frame, self.hop = float(fs), int(frame), int(hop)
        self.method, self.weighting, self.keep_curves = method, weighting, keep_curves
        # MUSIC runs on its own (method="music") and, if config.COMBINED_USE_MUSIC, inside "combined"
        self.use_music = method == "music" or (method == "combined" and config.COMBINED_USE_MUSIC)
        self.K = max(1, int(round((window_s * fs - frame) / hop)) + 1)     # sub-frames per window
        self.every = max(1, int(round(update_s * fs / hop)))
        cap = frame + hop * 4 + 8192
        self.buf = np.zeros((cap, 3), np.float32)
        self.ok = np.zeros(cap, bool)
        self.n0 = None            # global sample index of buf[0]
        self.fill = 0             # valid length of buf
        self.next_sf = None       # global start index of the next sub-frame
        self.subs = []            # recent sub-frame records (dicts)
        self.since = 0
        self.noise_rms = None
        self.min_rms = config.MIN_RMS
        self.rise = 10 ** (1.0 / (10.0 * self.fs / hop) / 10.0)          # +1 dB per 10 s
        self.out = []
        self.stats = dict(subframes=0, active=0, gap_frames=0, updates=0)
        self.last = None

    # ------------------------------------------------------------------ input
    def reset(self):
        self.n0 = None
        self.fill = 0
        self.next_sf = None
        self.subs = []
        self.since = 0

    def push(self, x, first_idx):
        """x (n, 3) samples whose first sample has global index first_idx.  Gaps (missing chunks)
        are filled with zeros and marked invalid, which keeps the timeline exact."""
        x = np.asarray(x, np.float32)
        n = len(x)
        if self.n0 is None:
            self.n0, self.fill, self.next_sf = first_idx, 0, first_idx
        end = self.n0 + self.fill
        if first_idx < end:                       # overlap / old data: keep only the new part
            cut = end - first_idx
            if cut >= n:
                return
            x, first_idx, n = x[cut:], end, n - cut
        gap = first_idx - end
        if gap > self.K * self.hop + self.frame:  # long outage: start over
            self.reset()
            self.n0, self.fill, self.next_sf = first_idx, 0, first_idx
            gap = 0
        need = self.fill + gap + n
        if need > len(self.buf):
            self._compact()
            need = self.fill + gap + n
            if need > len(self.buf):
                nb = np.zeros((need * 2, 3), np.float32)
                no = np.zeros(need * 2, bool)
                nb[:self.fill], no[:self.fill] = self.buf[:self.fill], self.ok[:self.fill]
                self.buf, self.ok = nb, no
        if gap:
            self.buf[self.fill:self.fill + gap] = 0
            self.ok[self.fill:self.fill + gap] = False
            self.fill += gap
        self.buf[self.fill:self.fill + n] = x
        self.ok[self.fill:self.fill + n] = True
        self.fill += n
        self._run()

    def _compact(self):
        drop = self.next_sf - self.n0
        if drop > 0:
            keep = self.fill - drop
            self.buf[:keep] = self.buf[drop:self.fill]
            self.ok[:keep] = self.ok[drop:self.fill]
            self.n0 += drop
            self.fill = keep

    # ------------------------------------------------------------------ processing
    def _run(self):
        while self.next_sf + self.frame <= self.n0 + self.fill:
            s = self.next_sf - self.n0
            self._subframe(self.buf[s:s + self.frame], bool(self.ok[s:s + self.frame].all()), self.next_sf)
            self.next_sf += self.hop
            self.since += 1
            if self.since >= self.every and self.subs:
                self.since = 0
                self.out.append(self._window())
        if self.next_sf - self.n0 > len(self.buf) // 2:
            self._compact()

    def _subframe(self, x, ok, start):
        self.stats["subframes"] += 1
        rec = dict(start=start, ok=ok, active=False)
        if not ok:
            self.stats["gap_frames"] += 1
        else:
            xc = x - x.mean(axis=0)
            rms_ch = np.sqrt(np.mean(xc.astype(np.float64) ** 2, axis=0))
            rms = float(np.mean(rms_ch))
            # Noise floor (minimum tracking, slow rise) is only used for the reported SNR: a source
            # that plays continuously would be learned as noise, so it must not gate activity.
            if self.noise_rms is None:
                self.noise_rms = rms
            elif rms < self.noise_rms:
                self.noise_rms = 0.8 * self.noise_rms + 0.2 * rms
            else:
                self.noise_rms = min(self.noise_rms * self.rise, rms)
            thr = self.min_rms
            rec.update(rms=rms, rms_ch=rms_ch, peak=float(np.abs(x).max()),
                       clip=float(np.mean(np.abs(x) >= 32767)))
            if rms > thr:
                X = self.m.spectra(xc)
                S = ArrayModel.cross(X)
                P = (np.abs(X) ** 2).astype(np.float32)
                rec.update(active=True, S=S, P=P, energy=rms * rms)
                G, norm = self.m.phat(S)
                if self.method in ("srp", "combined"):
                    rec["srp_b"] = self.m.srp_peak(self.m.srp(G, norm))[0]
                if self.method in ("gcc", "combined"):
                    b, un, rs = self.m.gcc_ls(self.m.gcc_lags(G))
                    rec["gcc_b"] = b if 0.6 < un < 1.4 else None
                if self.use_music:
                    rec["music_b"] = self.m.srp_peak(self.m.music_snapshot(X))[0]
                self.stats["active"] += 1
        self.subs.append(rec)
        if len(self.subs) > self.K:
            del self.subs[0]

    def _weights(self, act):
        """Per-bin weight. 'coherence': |gamma|^2-based ML-like weight from the Welch averages of
        the active sub-frames; falls back to plain PHAT when too few sub-frames are averaged."""
        if self.weighting != "coherence" or len(act) < 3:
            return None
        Ssum = sum(r["S"] for r in act)
        Psum = sum(r["P"] for r in act)
        msc = np.empty_like(Ssum.real)
        for p, (i, j) in enumerate(PAIRS):
            msc[p] = np.abs(Ssum[p]) ** 2 / (Psum[i] * Psum[j] + 1e-12)
        bias = 1.0 / len(act)
        g = np.clip((msc.mean(axis=0) - bias) / (1 - bias), 0.0, 0.98)
        w = g / (1.0 - g)                                                   # GCC-ML style
        if not np.any(w > 0):
            return None
        return (w / w.max()).astype(np.float32)

    def _window(self):
        m = self.m
        act = [r for r in self.subs if r["active"]]
        e = Estimate(t_idx=None, valid=False, n_active=len(act), n_sub=len(self.subs),
                     method=self.method, reason="")
        okrec = [r for r in self.subs if r["ok"] and "rms" in r]
        e["rms"] = max((r["rms"] for r in okrec), default=0.0)
        e["rms_ch"] = okrec[-1]["rms_ch"] if okrec else np.zeros(3)
        e["clip"] = max((r["clip"] for r in okrec), default=0.0)
        e["noise_rms"] = self.noise_rms or 0.0
        e["snr_db"] = 20 * math.log10(max(e["rms"], 1e-9) / max(e["noise_rms"], 1e-9)) if okrec else 0.0
        # time stamp: energy-weighted centre of the active sub-frames (or the window centre)
        if act:
            en = np.array([r["energy"] for r in act])
            cen = np.array([r["start"] + self.frame / 2 for r in act], float)
            e["t_idx"] = float(np.sum(en * cen) / en.sum())
        elif self.subs:
            e["t_idx"] = float(self.subs[-1]["start"] + self.frame / 2 - (len(self.subs) - 1) * self.hop / 2)
        self.stats["updates"] += 1
        if len(act) < config.MIN_ACTIVE:
            e["reason"] = "quiet" if okrec else "no data"
            self.last = e
            return e

        en = np.array([r["energy"] for r in act])
        S = sum(r["S"] * (1.0 / math.sqrt(r["energy"])) for r in act)      # loud frames count, but not 100x
        wbin = self._weights(act)
        G, norm = m.phat(S, wbin)
        e["G"], e["norm"] = (G, norm) if self.keep_curves else (None, None)

        res = {}
        if self.use_music:
            P = sum(r["P"] * (1.0 / math.sqrt(r["energy"])) for r in act)
            curve = m.music(S, P, wbin)
            b, coh, side, curv = m.srp_peak(curve)
            sub = [r["music_b"] for r in act]
            _, spread = circ_mean_std(sub, en)
            sig = self._sigma(spread, len(act), coh)
            ok = coh >= config.MUSIC_MIN_COHERENCE and (side <= 0 or coh / max(side, 1e-9) >= config.SRP_MIN_PEAK_RATIO)
            res["music"] = dict(b=b, sigma=sig, ok=ok and sig <= config.SIGMA_MAX_DEG, coh=coh, side=side,
                                spread=spread)
            if self.keep_curves:
                e["music_curve"] = curve
        if self.method in ("srp", "combined"):
            curve = m.srp(G, norm)
            b, coh, side, curv = m.srp_peak(curve)
            sub = [r["srp_b"] for r in act]
            _, spread = circ_mean_std(sub, en)
            sig = self._sigma(spread, len(act), coh)
            ok = coh >= config.SRP_MIN_COHERENCE and (side <= 0 or coh / max(side, 1e-9) >= config.SRP_MIN_PEAK_RATIO)
            res["srp"] = dict(b=b, sigma=sig, ok=ok and sig <= config.SIGMA_MAX_DEG, coh=coh, side=side,
                              spread=spread)
            if self.keep_curves:
                e["srp_curve"] = curve
        if self.method in ("gcc", "combined"):
            taus = m.gcc_lags(G)
            b, un, rs = m.gcc_ls(taus)
            sub = [r["gcc_b"] for r in act if r.get("gcc_b") is not None]
            spread = circ_mean_std(sub)[1] if len(sub) >= 2 else 60.0
            sig = self._sigma(spread, max(len(sub), 1), None)
            if rs > 0.3:                                      # pairs disagree -> less trust
                sig = math.hypot(sig, 8.0 * rs)
            ok = 0.6 < un < 1.4 and rs <= config.GCC_MAX_RESID and len(sub) >= max(1, len(act) // 2)
            res["gcc"] = dict(b=b, sigma=sig, ok=ok and sig <= config.SIGMA_MAX_DEG, norm_u=un, resid=rs,
                              taus=taus, spread=spread)
            if self.keep_curves:
                e["gcc_curves"] = m.gcc_curves(G)
        e["res"] = res
        self._decide(e, res)
        self.last = e
        return e

    @staticmethod
    def _sigma(spread, n, coh):
        """1-sigma bearing uncertainty (deg) of the window estimate.  The window averages n
        half-overlapping sub-frames, so roughly n/2 independent looks."""
        if n >= 3:
            s = spread / math.sqrt(max(1.0, n / 2.0))
        else:
            s = 15.0 * (1.0 - (coh if coh is not None else 0.3)) + 3.0
        if coh is not None and coh < 0.3:
            s *= 0.3 / max(coh, 0.05)
        return max(config.SIGMA_FLOOR_DEG, s)

    def _decide(self, e, res):
        """Pick / fuse the per-method results (see README 'combined estimator')."""
        e["gcc"] = res.get("gcc")
        e["srp"] = res.get("srp")
        e["music"] = res.get("music")
        if self.method in ("gcc", "srp", "music"):
            r = res[self.method]
            if r["ok"]:
                e.update(valid=True, bearing=r["b"], sigma=r["sigma"], used=self.method)
            else:
                e["reason"] = f"{self.method} unreliable"
            return
        # All estimators see the SAME cross spectra, so their errors are strongly correlated and
        # averaging them would not reduce the error (it only mixes in the extra noise).  SRP is
        # the primary estimate (it maximises the joint coherence of all pairs, GCC picks each
        # pair's peak independently and breaks first under noise/reverb); GCC and MUSIC are
        # consistency checks that adjust SRP's confidence, and fallbacks when SRP alone is not decisive.
        g, s, mu = res["gcc"], res["srp"], res.get("music")
        if mu is not None:
            self._decide3(e, g, s, mu)
        else:
            self._decide2(e, g, s)
        if e.get("valid") and e["sigma"] > config.SIGMA_MAX_DEG:
            e.update(valid=False, reason="sigma too large")

    @staticmethod
    def _decide2(e, g, s):
        """SRP + GCC (the week 9 rule)."""
        if s["ok"] and g["ok"]:
            d = angdiff(g["b"], s["b"])
            tol = max(3.0 * math.hypot(g["sigma"], s["sigma"]), 6.0)
            if abs(d) <= tol:
                e.update(valid=True, bearing=s["b"], sigma=s["sigma"], used="srp+gcc")
            elif s["coh"] >= 2 * config.SRP_MIN_COHERENCE:
                # disagreement: keep the clearly peaked SRP, widen sigma to admit the conflict
                e.update(valid=True, bearing=s["b"], sigma=max(s["sigma"], abs(d) / 3), used="srp*")
            else:
                e["reason"] = f"gcc/srp disagree by {d:.0f} deg"
        elif s["ok"]:
            e.update(valid=True, bearing=s["b"], sigma=s["sigma"], used="srp")
        elif g["ok"] and s["coh"] >= config.SRP_MIN_COHERENCE * 0.5 and \
                abs(angdiff(g["b"], s["b"])) < max(10.0, 3 * g["sigma"]):
            e.update(valid=True, bearing=g["b"], sigma=g["sigma"] * 1.5, used="gcc")
        else:
            e["reason"] = "srp+gcc unreliable"

    @staticmethod
    def _decide3(e, g, s, mu):
        """SRP + GCC + MUSIC.  SRP stays primary; GCC and MUSIC vote.

        - SRP ok: every other ok estimator within tolerance of SRP agrees ("srp+gcc+music").
          If some disagree: a clearly peaked SRP is kept with a wider sigma ("srp*"); otherwise, when
          GCC and MUSIC agree with each other against SRP, their circular mean is used ("gcc+music").
        - SRP not ok: GCC and/or MUSIC step in only if SRP is at least weakly peaked at the same
          direction (as in the two-algorithm rule), with their sigma inflated."""
        def tol(a, b):
            return max(3.0 * math.hypot(a["sigma"], b["sigma"]), 6.0)

        others = [(n, r) for n, r in (("gcc", g), ("music", mu)) if r["ok"]]
        if s["ok"]:
            agree = [(n, r) for n, r in others if abs(angdiff(r["b"], s["b"])) <= tol(r, s)]
            bad = [(n, r) for n, r in others if (n, r) not in agree]
            if not bad:
                e.update(valid=True, bearing=s["b"], sigma=s["sigma"], used="+".join(["srp"] + [n for n, _ in agree]))
                return
            worst = max(abs(angdiff(r["b"], s["b"])) for _, r in bad)
            if len(bad) == 2 and abs(angdiff(g["b"], mu["b"])) <= tol(g, mu) and s["coh"] < 2 * config.SRP_MIN_COHERENCE:
                b, _ = circ_mean_std([g["b"], mu["b"]])
                e.update(valid=True, bearing=b, sigma=max(g["sigma"], mu["sigma"]) * 1.2, used="gcc+music")
            elif s["coh"] >= 2 * config.SRP_MIN_COHERENCE or agree:
                e.update(valid=True, bearing=s["b"], sigma=max(s["sigma"], worst / 3),
                         used="+".join(["srp"] + [n for n, _ in agree]) + "*")
            else:
                e["reason"] = f"gcc/srp/music disagree by {worst:.0f} deg"
            return
        weak = s["coh"] >= config.SRP_MIN_COHERENCE * 0.5
        near = [(n, r) for n, r in others if weak and abs(angdiff(r["b"], s["b"])) < max(10.0, 3 * r["sigma"])]
        if len(near) == 2 and abs(angdiff(g["b"], mu["b"])) <= tol(g, mu):
            b, _ = circ_mean_std([g["b"], mu["b"]])
            e.update(valid=True, bearing=b, sigma=max(g["sigma"], mu["sigma"]) * 1.2, used="gcc+music")
        elif near:
            n, r = min(near, key=lambda t: t[1]["sigma"])
            e.update(valid=True, bearing=r["b"], sigma=r["sigma"] * 1.5, used=n)
        else:
            e["reason"] = "srp+gcc+music unreliable"

    def poll(self):
        out, self.out = self.out, []
        return out


# ---------------------------------------------------------------------- batch helpers
def analyse_block(x, mics, cal=(0, 0, 0), fs=config.FS, **kw):
    """Run the streaming estimator over a whole recording, return its Estimates."""
    d = StreamingDOA(mics, cal=cal, fs=fs, **kw)
    d.push(x, 0)
    return d.poll()


def welch_cross(x, model, min_rms=config.MIN_RMS, hop=None):
    """Sum of cross spectra of all loud sub-frames of a recording (for calibration/diagnostics)."""
    hop = hop or model.nfft // 2
    S, n = None, 0
    for s in range(0, len(x) - model.nfft + 1, hop):
        f = x[s:s + model.nfft]
        fc = f - f.mean(axis=0)
        rms = float(np.sqrt(np.mean(fc ** 2)))
        if rms <= min_rms:
            continue
        Sx = ArrayModel.cross(model.spectra(fc)) / rms
        S = Sx if S is None else S + Sx
        n += 1
    return S, n


def calibrate(x, mics, known_deg, fs=config.FS, c=config.C, frac=True):
    """Known source direction (node-local deg) -> per-channel delays cal[k] in samples.
    x is one recording, or a list of gap-free pieces of one.
    Uses the raw recording (cal = 0) and a wide lag search so offsets of several samples are found.
    Returns (cal list or None, report text, raw dict with the measured and predicted pair delays,
    which combine_calibrations() uses)."""
    m = ArrayModel(mics, fs=fs, c=c, cal=(0, 0, 0))
    S, n = None, 0
    for seg in (x if isinstance(x, (list, tuple)) else [x]):   # list = gap-free pieces
        Sp, k = welch_cross(np.asarray(seg, np.float64), m)
        if Sp is not None:
            S, n = (Sp if S is None else S + Sp), n + k
    if S is None or n < 10:
        if S is not None:
            return None, f"only {n} loud sub-frames (need >= 10): louder sound, or fix the USB link", None
        return None, "no loud sub-frames (too quiet? lower MIN_RMS or play louder)", None
    G, _ = m.phat(S)
    pred = m.tau_of(known_deg)
    wide = 12.0 / fs
    meas = []
    for p in range(3):                                  # pairs (0,1), (0,2), (1,2)
        L = int((m.maxlag[p] + wide) * fs * 32)
        lag = np.arange(-L, L + 1) / (32 * fs)
        cc = (np.exp(1j * lag[:, None] * m.w[None, :]) @ G[p]).real
        meas.append(lag[int(np.argmax(cc))])
    d = [0.0] + [float((pred[p] - meas[p]) * fs) for p in (0, 1)]
    if not frac:
        d = [float(round(v)) for v in d]
    lines = [f"known source {known_deg:.1f} deg (node-local), {n} loud sub-frames"]
    for p, k in ((0, 1), (1, 2)):
        lines.append(f"  ch0-ch{k}: predicted {pred[p]*fs:+6.2f} smp, measured {meas[p]*fs:+6.2f} smp"
                     f" -> channel {k} delay {d[k]:+.2f} smp")
    return d, "\n".join(lines), dict(angle=known_deg, d=d, n=n, meas=[float(v * fs) for v in meas],
                                      pred=[float(v * fs) for v in pred])


def combine_calibrations(results, frac=True):
    """Several single-angle calibrations -> mean offsets, their spread and a report dict.

    Averaging opposite angles (0/180, 90/270) cancels a misplaced or raised speaker to first
    order.  An angle whose offsets disagree with the others by more than 0.5 sample (an echo
    picked as the peak, speaker on the wrong mark) is dropped while >= 3 angles remain - one
    such angle is what produced spreads of 2.5 samples.  A spread above ~0.2 sample after that
    means the mic coordinates in config.py are probably wrong."""
    rows = [r for r in results if r]
    dropped = []
    while len(rows) >= 3:
        D = np.array([r["d"] for r in rows], float)
        dev = []
        for k in range(len(rows)):
            others = np.median(np.delete(D, k, axis=0), axis=0)
            dev.append(float(np.abs(D[k] - others).max()))
        k = int(np.argmax(dev))
        if dev[k] <= 0.5:
            break
        dropped.append(rows[k]["angle"])
        rows = rows[:k] + rows[k + 1:]
    D = np.array([r["d"] for r in rows], float)
    cal = D.mean(axis=0)
    spread = D.std(axis=0) if len(D) > 1 else np.zeros(3)
    if not frac:
        cal = np.round(cal)
    return [float(round(v, 3)) for v in cal], spread, dict(dropped=dropped, angles=[r["angle"] for r in rows])


def port_offset_scan(S_sum, model, ks=range(-4, 5)):
    """SRP peak coherence when Mic3 (I2S1) is shifted by k samples. The true inter-port offset gives
    the most coherent, geometry-consistent direction.  Returns [(k, coherence, bearing)]."""
    out = []
    for k in ks:
        ph = np.exp(1j * model.w * (k / model.fs)).astype(np.complex64)
        S = S_sum.copy()
        S[1] = S[1] * np.conj(ph)                     # pair (0,2): X0 conj(X2*ph)
        S[2] = S[2] * np.conj(ph)                     # pair (1,2)
        G, norm = model.phat(S)
        b, coh, _, _ = model.srp_peak(model.srp(G, norm))
        out.append((k, coh, b))
    return out
