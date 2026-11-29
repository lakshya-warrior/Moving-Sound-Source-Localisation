"""
End-to-end simulation of the whole system in virtual time, and the benchmark scenario matrix.

For every node: simulated audio -> 256-sample chunks -> StreamingDOA (exactly the code the real
node runs) -> measurement messages with capture timestamps, clock-sync error, processing time,
network latency, random loss and outages -> FusionEngine (exactly the code the fuse process runs).
"""
import time

import numpy as np

import config
import dsp
import fusion
import protocol
import sim


def _pct(a, q):
    return float(np.percentile(a, q)) if len(a) else float("nan")


def render_scene(names, traj, secs, signal="noise", snr_db=20.0, reverb_order=1, beta=0.5,
                 hw_offsets=None, seed=0, start_jitter=0.3, nodes=None, height=0.0):
    """Audio for every node.  Each node starts recording at its own (unknown to fusion) time."""
    nodes = nodes or config.NODES
    rng = np.random.default_rng(seed)
    sig = sim.emission_signal(signal, secs + 1.0, rng=rng)
    out = {}
    for n in names:
        t0 = float(rng.uniform(0, start_jitter))
        off = (hw_offsets or {}).get(n, (0, 0, 0))
        x = sim.render_node(nodes[n], traj, secs, sig, snr_db=snr_db, reverb_order=reverb_order,
                            beta=beta, offsets=off, t0=t0, rng=rng, height=height)
        out[n] = (x, t0)
    return out


def node_messages(name, x, t0, method, cal=(0, 0, 0), seed=0, clock_err_s=0.0, latency=(0.02, 0.02),
                  drop=0.0, outages=(), nodes=None, min_rms=None, diag=False, **doa_kw):
    """Run one node's streaming DOA over its audio; returns list of (recv_time, msg) and stats."""
    nodes = nodes or config.NODES
    cfg = nodes[name]
    rng = np.random.default_rng(seed + 1000 * (ord(name[0]) - 64))
    if diag:
        doa_kw["keep_curves"] = True
    d = dsp.StreamingDOA(cfg["mics"], cal=cal, method=method, **doa_kw)
    next_diag = -1.0
    if min_rms is not None:
        d.min_rms = min_rms
    fs = d.fs
    serial_lat = protocol_frame_time(fs)
    msgs, proc = [], []
    seq = 0
    for s in range(0, len(x) - config.CHUNK + 1, config.CHUNK):
        tic = time.perf_counter()
        d.push(x[s:s + config.CHUNK], s)
        ests = d.poll()
        dt = time.perf_counter() - tic
        t_avail = t0 + (s + config.CHUNK) / fs + serial_lat
        for e in ests:
            proc.append(dt / max(len(ests), 1))
            if e["t_idx"] is None:
                continue
            t_meas = t0 + e["t_idx"] / fs                    # true capture time
            send = t_avail + 0.002          # fixed processing delay keeps runs reproducible;
                                            # the measured CPU time is reported separately
            recv = send + max(0.001, rng.normal(*latency))
            seq += 1
            if rng.random() < drop or any(a <= t_meas <= b for a, b in outages):
                continue
            m = dict(v=config.MSG_VERSION, type="meas", node=name, seq=seq, t=t_meas + clock_err_s,
                     age=send - t_meas, synced=True, valid=bool(e.get("valid")),
                     snr_db=round(float(e.get("snr_db", 0.0)), 1), rms=round(float(e.get("rms", 0.0)), 1),
                     reason=e.get("reason", ""), method=method, fps=round(fs / config.CHUNK, 1), lost=0)
            if m["valid"]:
                m.update(local=float(e["bearing"]), bearing=fusion.world_bearing(cfg, e["bearing"]),
                         sigma=float(e["sigma"]), used=e.get("used"))
            alg = protocol.alg_fields(e)
            if alg:
                m["alg"] = alg
            if diag and t_meas >= next_diag:
                next_diag = t_meas + config.DIAG_PERIOD_S
                dm = dict(v=config.MSG_VERSION, type="diag", node=name, seq=seq, t=m["t"], valid=m["valid"],
                          local=m.get("local"), snr_db=m["snr_db"], used=m.get("used"))
                dm.update(protocol.diag_fields(e, d.m))
                dm["cal"] = [round(float(v), 3) for v in d.m.cal]
                msgs.append((recv, dm))
            m["_true_t"] = t_meas
            m["_est"] = e
            msgs.append((recv, m))
    return msgs, dict(proc_ms=1000 * np.array(proc), updates=len(proc))


def protocol_frame_time(fs):
    import protocol
    return protocol.frame_len(config.CHUNK) * 10.0 / config.BAUD


def run_fusion(msgs_by_node, names, traj, secs, step=0.02, nodes=None, start=0.0):
    """Drive FusionEngine in virtual time; collect track/fix errors against the true trajectory."""
    nodes = nodes or config.NODES
    eng = fusion.FusionEngine(names, nodes=nodes)
    allm = sorted((r, i, m) for n in names for i, (r, m) in enumerate(msgs_by_node[n]))
    k = 0
    now = start
    rt_err, filt_err, covered, cov_ok, steps, vel_err = [], [], 0, [], 0, []
    lat = [r - m["t"] for r, _, m in allm if m["valid"]]
    while now < secs:
        while k < len(allm) and allm[k][0] <= now:
            eng.add(allm[k][2], allm[k][0])
            k += 1
        eng.step(now)
        if now > 1.0:
            steps += 1
            tr = eng.trk
            if tr.active and tr.state in (tr.CONFIRMED, tr.COASTING):
                covered += 1
                pnow, cnow = tr.predicted(now)
                truth = traj(np.array(now))
                rt_err.append(float(np.linalg.norm(pnow - truth)))
                filt_err.append(float(np.linalg.norm(tr.x[:2] - traj(np.array(tr.t)))))
                # 2-sigma consistency of the reported covariance
                dd = pnow - truth
                cov_ok.append(float(dd @ np.linalg.solve(cnow + np.eye(2) * 1e-6, dd)) <= 5.99)
                h = 0.05
                vt = (traj(np.array(tr.t + h)) - traj(np.array(tr.t - h))) / (2 * h)
                vel_err.append(float(np.linalg.norm(tr.x[2:] - vt)))
        now += step
    fix_err = [float(np.linalg.norm(p - traj(np.array(t)))) for t, p, _, _ in eng.fixes]
    return dict(rt_err=np.array(rt_err), filt_err=np.array(filt_err), coverage=covered / max(steps, 1),
                cov_ok=float(np.mean(cov_ok)) if cov_ok else float("nan"), fix_err=np.array(fix_err),
                vel_err=np.array(vel_err), latency=np.array(lat), engine=eng)


def bearing_errors(msgs, cfg, traj):
    e, s = [], []
    for _, m in msgs:
        if m.get("type") == "meas" and m["valid"]:
            tb = sim.true_bearing(cfg, traj(np.array(m["_true_t"])))
            e.append(abs(dsp.angdiff(m["bearing"], float(tb))))
            s.append(m["sigma"])
    return np.array(e), np.array(s)


def scenario(name, names, traj, secs=12.0, signal="noise", snr_db=20.0, reverb_order=1, beta=0.5,
             hw_offsets=None, cal=None, methods=("gcc", "srp", "music", "combined"), drop=0.0, outages=None,
             latency=(0.03, 0.015), clock_err_ms=3.0, seed=1, nodes=None, quiet=False):
    """Run one scenario for every method on identical audio.  Returns {method: metrics}."""
    nodes = nodes or config.NODES
    audio = render_scene(names, traj, secs, signal, snr_db, reverb_order, beta, hw_offsets, seed, nodes=nodes)
    rng = np.random.default_rng(seed + 7)
    clock = {n: rng.normal(0, clock_err_ms / 1000.0) for n in names}
    out = {}
    for meth in methods:
        msgs, bstats, proc = {}, {}, []
        for n in names:
            x, t0 = audio[n]
            c = (cal or {}).get(n, (0, 0, 0))
            msgs[n], st = node_messages(n, x, t0, meth, cal=c, seed=seed, clock_err_s=clock[n],
                                        latency=latency, drop=drop, outages=(outages or {}).get(n, ()),
                                        nodes=nodes, min_rms=10.0)
            proc.append(st["proc_ms"])
            bstats[n] = bearing_errors(msgs[n], nodes[n], traj)
        fr = run_fusion(msgs, names, traj, secs, nodes=nodes)
        be = np.concatenate([bstats[n][0] for n in names]) if names else np.array([])
        bs = np.concatenate([bstats[n][1] for n in names]) if names else np.array([])
        n_upd = sum(len(msgs[n]) for n in names)
        n_val = sum(1 for n in names for _, m in msgs[n] if m["valid"])
        out[meth] = dict(
            scenario=name, method=meth,
            ang_med=_pct(be, 50), ang_rmse=float(np.sqrt(np.mean(be ** 2))) if len(be) else float("nan"),
            ang_p95=_pct(be, 95), valid=n_val / max(n_upd, 1),
            sigma_cov=float(np.mean(be <= 2 * bs)) if len(be) else float("nan"),
            fix_med=_pct(fr["fix_err"], 50), fix_p95=_pct(fr["fix_err"], 95), n_fix=len(fr["fix_err"]),
            trk_rmse=float(np.sqrt(np.mean(fr["rt_err"] ** 2))) if len(fr["rt_err"]) else float("nan"),
            trk_med=_pct(fr["rt_err"], 50), trk_p95=_pct(fr["rt_err"], 95),
            filt_med=_pct(fr["filt_err"], 50), vel_med=_pct(fr["vel_err"], 50),
            coverage=fr["coverage"], cov2s=fr["cov_ok"],
            rate=n_val / max(secs, 1e-9) / max(len(names), 1),
            latency_med=_pct(fr["latency"], 50), proc_ms=_pct(np.concatenate(proc), 50),
            proc_p95=_pct(np.concatenate(proc), 95))
        if not quiet:
            print(fmt_row(out[meth]), flush=True)
    return out


HEAD = (f"{'scenario':26s} {'method':8s} | {'ang med':>7s} {'rmse':>6s} {'p95':>6s} {'valid':>5s} {'2sig':>5s} |"
        f" {'fix med':>7s} {'p95':>6s} | {'trk rmse':>8s} {'med':>6s} {'p95':>6s} {'cover':>5s} {'2sig':>5s} {'vel':>5s} |"
        f" {'Hz/nd':>5s} {'lat':>5s} {'cpu':>5s}")


def fmt_row(r):
    def f(v, w=6, p=2):
        return f"{v:{w}.{p}f}" if v == v else f"{'-':>{w}s}"
    return (f"{r['scenario']:26s} {r['method']:8s} | {f(r['ang_med'],7,1)} {f(r['ang_rmse'],6,1)} {f(r['ang_p95'],6,1)}"
            f" {f(100*r['valid'],5,0)} {f(100*r['sigma_cov'],5,0)} | {f(r['fix_med'],7)} {f(r['fix_p95'])} |"
            f" {f(r['trk_rmse'],8)} {f(r['trk_med'])} {f(r['trk_p95'])} {f(100*r['coverage'],5,0)}"
            f" {f(100*r['cov2s'],5,0)} {f(r['vel_med'],5)} | {f(r['rate'],5,1)} {f(1000*r['latency_med'],5,0)}"
            f" {f(r['proc_ms'],5,2)}")


def scenarios(quick=False):
    """The benchmark matrix (name, kwargs).  All use fixed seeds."""
    ABC = ["A", "B", "C"]
    cen = (0.0, 1.6)
    S = []
    S.append(("static centre", dict(names=ABC, traj=sim.trajectory("static", point=(0.3, 1.5)))))
    S.append(("static near A (0.7 m)", dict(names=ABC, traj=sim.trajectory("static", point=(0.5, 0.45)))))
    S.append(("static far corner", dict(names=ABC, traj=sim.trajectory("static", point=(2.4, -0.6)))))
    S.append(("line 0.5 m/s", dict(names=ABC, traj=sim.trajectory("line", 0.5, p0=(-1.6, 1.2), p1=(1.8, 1.8)))))
    S.append(("zigzag 0.7 m/s (turns)", dict(names=ABC, traj=sim.trajectory("zigzag", 0.7, center=cen, size=1.3))))
    S.append(("circle 0.6 m/s", dict(names=ABC, traj=sim.trajectory("circle", 0.6, center=cen, size=0.9))))
    S.append(("tour room 0.6 m/s", dict(names=ABC, traj=sim.trajectory("tour", 0.6), secs=16.0)))
    for snr in (10, 3, -3):
        S.append((f"circle SNR {snr:+d} dB@1m", dict(names=ABC, snr_db=snr,
                                                    traj=sim.trajectory("circle", 0.6, center=cen, size=0.9))))
    S.append(("speech bursts 8 dB", dict(names=ABC, signal="speech", snr_db=8,
                                         traj=sim.trajectory("ellipse", 0.5, center=cen, size=1.0))))
    S.append(("harmonic (voice-like)", dict(names=ABC, signal="harmonic",
                                            traj=sim.trajectory("ellipse", 0.5, center=cen, size=1.0))))
    S.append(("strong reverb b=0.75 o=2", dict(names=ABC, reverb_order=2, beta=0.75,
                                               traj=sim.trajectory("circle", 0.6, center=cen, size=0.9))))
    off = {"A": (0, 0, 1), "B": (0, 0, -1), "C": (0, 0, 2)}
    S.append(("I2S offset, uncalibrated", dict(names=ABC, hw_offsets=off,
                                               traj=sim.trajectory("circle", 0.6, center=cen, size=0.9))))
    S.append(("I2S offset, calibrated", dict(names=ABC, hw_offsets=off, cal=off,
                                             traj=sim.trajectory("circle", 0.6, center=cen, size=0.9))))
    S.append(("cal error 0.4 smp", dict(names=ABC, hw_offsets={"A": (0, 0.4, 0), "B": (0, -0.4, 0.4), "C": (0, 0.4, -0.4)},
                                        traj=sim.trajectory("circle", 0.6, center=cen, size=0.9))))
    S.append(("30% loss + B outage 5-9s", dict(names=ABC, drop=0.3, outages={"B": [(5.0, 9.0)]}, latency=(0.08, 0.04),
                                               traj=sim.trajectory("circle", 0.6, center=cen, size=0.9))))
    S.append(("clock err 30 ms + lat 150", dict(names=ABC, clock_err_ms=30.0, latency=(0.15, 0.05),
                                                traj=sim.trajectory("circle", 0.6, center=cen, size=0.9))))
    S.append(("2 nodes A,B only", dict(names=["A", "B"], traj=sim.trajectory("circle", 0.6, center=cen, size=0.9))))
    S.append(("A,B, src near A-B line", dict(names=["A", "B"], traj=sim.trajectory("line", 0.3, p0=(-1.3, 2.0),
                                                                                   p1=(-0.4, 0.4)))))
    if quick:
        keep = {"static centre", "zigzag 0.7 m/s (turns)", "circle SNR +3 dB@1m", "30% loss + B outage 5-9s"}
        S = [s for s in S if s[0] in keep]
    return S


def run_bench(quick=False, methods=("gcc", "srp", "music", "combined"), only=None):
    print(HEAD)
    print("-" * len(HEAD))
    rows = []
    t = time.time()
    for name, kw in scenarios(quick):
        if only and only.lower() not in name.lower():
            continue
        kw = dict(kw)
        kw.setdefault("secs", 12.0)
        res = scenario(name, methods=methods, **kw)
        rows += list(res.values())
    print(f"\n{len(rows)} runs in {time.time() - t:.0f} s")
    return rows
