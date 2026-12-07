"""
Roll / fin-tab response fit for the AFS Flight Data Viewer.

Fits the roll model the flight software uses (roll_params.h, roll_control.h) to a log with tab
deflections, the same way as AFS_Matlab/FinTabSim/afs_fit_roll_test.m:

    roll_accel = B_DELTA*qbar*tab - B_P*(qbar/V)*p + B_0*qbar          [deg/s^2]

    held tab ->  p_ss = RATE_PER_DEG_PER_MPS * V * (tab - TRIM_DEG)      RATE = B_DELTA/B_P
                 tau  = V / (B_P*qbar)                                   TRIM = -B_0/B_DELTA

1. Rows (roll_test == 1, or any time range) resampled to 300 Hz per contiguous stretch; roll
   acceleration from a Savitzky-Golay derivative of the roll rate (33 ms).
2. Equation error: linear least squares, scanning the servo delay and first-order lag.
3. Output error (final values): the three constants whose simulated roll rate best matches the
   measured one (no differentiation, so gyro noise doesn't bias them).
4. Checks, each a fit of one parameter against speed / dynamic pressure: per-doublet L_delta vs qbar,
   damping vs qbar/V, bias vs qbar, the time constant vs speed, and the steady roll rate of each
   held tab step vs speed and tab angle.

The Qt window (RollFitView) is at the bottom; flight_viewer.py hosts it in a tool window.
"""
from __future__ import annotations

import csv
import datetime
import math
import os

import numpy as np
from scipy.ndimage import uniform_filter1d
from scipy.optimize import least_squares
from scipy.signal import lfilter

HERE = os.path.dirname(os.path.abspath(__file__))
ROLL_PARAMS_H = os.path.normpath(os.path.join(HERE, "..", "Code", "MainSoftware", "Main", "roll_params.h"))

FS = 300.0                 # resampling rate, Hz
SG_MS = 33.0               # Savitzky-Golay derivative window
GAP_S = 0.05               # a gap longer than this starts a new stretch
DELAYS_MS = np.arange(0, 82, 2)
LAGS_MS = (0, 10, 20, 30, 40)
RATE_COLS = ("roll_rate_dps", "q_dps")
R_AIR, T_STD = 287.05, 288.15


# ----------------------------------------------------------------------------------------------
# Selecting the rows
# ----------------------------------------------------------------------------------------------
class Selection:
    """Arrays of the usable rows and where they came from."""

    def __init__(self, t, p, V, q, tab, group, what, notes):
        self.t, self.p, self.V, self.q, self.tab, self.group = t, p, V, q, tab, group
        self.what, self.notes = what, notes


def select_rows(ds, mode, span=None, min_qbar=50.0, min_speed=5.0):
    """mode 'rolltest' (roll_test == 1) or 'range' (span = (t0, t1)). Raises ValueError with a reason."""
    df = ds.df
    notes = []
    rate_col = next((c for c in RATE_COLS if c in df), None)
    missing = [n for n, ok in (("roll_rate_dps", rate_col), ("tab_deg", "tab_deg" in df),
                               ("speed_mps", "speed_mps" in df)) if not ok]
    if missing:
        raise ValueError(f"{ds.label} has no {', '.join(missing)} column. This needs a nav log "
                         "(nav_NNN.csv) with tab deflections.")
    if rate_col != "roll_rate_dps":
        notes.append(f"roll rate from {rate_col}")
    t = ds.time
    p, V, tab = ds.array(rate_col), ds.array("speed_mps"), ds.array("tab_deg")
    if "qbar_pa" in df:
        q = ds.array("qbar_pa")
    elif "pressure_mbar" in df:
        q = 0.5 * ds.array("pressure_mbar") * 100 / (R_AIR * T_STD) * V ** 2
        notes.append("qbar from pressure_mbar and speed (15 °C air), no qbar_pa column")
    else:
        q = 0.5 * 1.2 * V ** 2
        notes.append("qbar from speed with 1.2 kg/m³ air, no qbar_pa column")
    use = np.isfinite(t) & np.isfinite(p) & np.isfinite(V) & np.isfinite(q) & np.isfinite(tab)
    use &= (q > min_qbar) & (V > min_speed)
    if mode == "rolltest":
        if "roll_test" not in df:
            raise ValueError(f"{ds.label} has no roll_test column. Pick a time range instead.")
        use &= ds.array("roll_test") == 1
        what = "roll-test rows (roll_test = 1)"
    else:
        a, b = span if span else (-math.inf, math.inf)
        use &= (t >= a) & (t <= b)
        what = ("rows " + (f"{a:.2f} → {b:.2f} s" if math.isfinite(a) and math.isfinite(b) else "of the whole file"))
    group = ds.array("doublet") if "doublet" in df else None
    if group is not None and not np.any(group[use] > 0):
        group = None
    n = int(use.sum())
    if n < 50:
        hint = (" Did the roll test run (roll_test = 1 rows)? Otherwise pick a time range with tab moves."
                if mode == "rolltest" else " Widen the range or lower the minimum qbar.")
        raise ValueError(f"Only {n} usable rows ({what}, qbar > {min_qbar:g} Pa, speed > {min_speed:g} m/s).{hint}")
    if np.ptp(tab[use]) == 0:
        raise ValueError(f"The tab never moves in the {what}: nothing to fit.")
    return Selection(t[use], p[use], V[use], q[use], tab[use], None if group is None else group[use], what, notes)


# ----------------------------------------------------------------------------------------------
# Resampling, derivative, servo model
# ----------------------------------------------------------------------------------------------
def _prev_interp(t_src, x_src, t_new, before=None):
    i = np.searchsorted(t_src, t_new, "right") - 1
    out = x_src[np.clip(i, 0, len(x_src) - 1)].astype(float)
    if before is not None:
        out[i < 0] = before
    return out


def resample(sel, fs=FS, sg_ms=SG_MS):
    m = max(1, round(sg_ms * 1e-3 * fs / 2))
    k = np.arange(-m, m + 1)
    c = k / np.sum(k ** 2) * fs                     # quadratic SG first-derivative coefficients
    t = sel.t
    brk = np.r_[0, np.flatnonzero(np.diff(t) > GAP_S) + 1, len(t)]
    G = []
    for s0, s1 in zip(brk[:-1], brk[1:]):
        r = slice(s0, s1)
        if s1 - s0 < 4 * m or t[s1 - 1] - t[s0] < 4 * m / fs:
            continue
        tg = np.arange(t[s0], t[s1 - 1], 1 / fs)
        if len(tg) < 4 * m:
            continue
        g = dict(t=tg, p=np.interp(tg, t[r], sel.p[r]), V=np.interp(tg, t[r], sel.V[r]),
                 q=np.interp(tg, t[r], sel.q[r]), tab=_prev_interp(t[r], sel.tab[r], tg))
        g["dbl"] = _prev_interp(t[r], sel.group[r], tg) if sel.group is not None else \
            np.floor((tg - tg[0]) / 1.0) + 1 + 1000 * len(G)          # 1 s windows without doublets
        g["alpha"] = np.correlate(g["p"], c, "same")                    # alpha[n] = sum_k c_k p[n+k]
        valid = np.zeros(len(tg), bool)
        valid[m:len(tg) - m] = True
        g["valid"] = valid
        G.append(g)
    if not G:
        raise ValueError("The selected rows are too short to fit (each stretch needs ~0.15 s).")
    return G, 2 * m + 1


def tab_eff(g, delay_ms, lag_ms):
    """Effective tab angle: the command delayed, then a first-order lag."""
    d = _prev_interp(g["t"], g["tab"], g["t"] - delay_ms * 1e-3, before=g["tab"][0])
    if lag_ms > 0:
        a = math.exp(-(g["t"][1] - g["t"][0]) / (lag_ms * 1e-3))
        d, _ = lfilter([1 - a], [1, -a], d, zi=[a * d[0]])
    return d


def _sm(x, w):
    return uniform_filter1d(np.asarray(x, float), w, mode="nearest")


def _regressors(G, delay, lag, w):
    X, y = [], []
    for g in G:
        de, ps, v = _sm(tab_eff(g, delay, lag), w), _sm(g["p"], w), g["valid"]
        X.append(np.column_stack([g["q"][v] * de[v], -(g["q"][v] / g["V"][v]) * ps[v], g["q"][v]]))
        y.append(g["alpha"][v])
    return np.vstack(X), np.concatenate(y)


def simulate(G, dEff, b):
    """Roll rate from p' = bD*q*d - bP*(q/V)*p + b0*q, exact over each sample, from the measured p0."""
    out = []
    for g, d in zip(G, dEff):
        dt = g["t"][1] - g["t"][0]
        a = b[1] * g["q"] / g["V"]
        u = b[0] * g["q"] * d + b[2] * g["q"]
        e = np.exp(-a * dt)
        ss = np.where(a > 1e-9, u / np.where(a > 1e-9, a, 1), 0.0)
        e_l, ss_l, u_l, a_l = e.tolist(), ss.tolist(), u.tolist(), a.tolist()
        pp = [float(g["p"][0])]
        x = pp[0]
        for k in range(len(e_l) - 1):
            if a_l[k] > 1e-9:
                x = x * e_l[k] + (1 - e_l[k]) * ss_l[k]
            else:
                x = x + u_l[k] * dt
            pp.append(x)
        out.append(np.array(pp))
    return out


def _r2(y, yhat):
    ss = np.sum((y - np.mean(y)) ** 2)
    return float(1 - np.sum((y - yhat) ** 2) / ss) if ss > 0 else float("nan")


def line_fit(x, y, through_zero=False):
    """Least-squares line. Returns dict slope, intercept, slope_se, r2, n."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    ok = np.isfinite(x) & np.isfinite(y)
    x, y = x[ok], y[ok]
    n = len(x)
    out = dict(slope=float("nan"), intercept=0.0, slope_se=float("nan"), r2=float("nan"), n=n)
    if n < (1 if through_zero else 2) or not np.any(x):
        return out
    if through_zero:
        s = float(np.sum(x * y) / np.sum(x * x))
        res = y - s * x
        dof = max(n - 1, 1)
        out.update(slope=s, slope_se=float(math.sqrt(np.sum(res ** 2) / dof / np.sum(x * x))) if n > 1 else float("nan"),
                   r2=float(1 - np.sum(res ** 2) / np.sum(y ** 2)) if np.any(y) else float("nan"))
    else:
        A = np.column_stack([x, np.ones(n)])
        (s, c), *_ = np.linalg.lstsq(A, y, rcond=None)
        res = y - (s * x + c)
        sxx = np.sum((x - x.mean()) ** 2)
        out.update(slope=float(s), intercept=float(c),
                   slope_se=float(math.sqrt(np.sum(res ** 2) / max(n - 2, 1) / sxx)) if n > 2 and sxx > 0 else float("nan"),
                   r2=_r2(y, s * x + c))
    return out


# ----------------------------------------------------------------------------------------------
# The fit
# ----------------------------------------------------------------------------------------------
def fit_roll(sel, delays_ms=DELAYS_MS, lags_ms=LAGS_MS, progress=None):
    G, w = resample(sel)
    # 1. equation error, scanning servo delay and lag
    best = None
    total = len(delays_ms) * len(lags_ms)
    for i, d in enumerate(delays_ms):
        for lag in lags_ms:
            X, y = _regressors(G, d, lag, w)
            b, *_ = np.linalg.lstsq(X, y, rcond=None)
            rss = float(np.sum((y - X @ b) ** 2))
            if best is None or rss < best["rss"]:
                best = dict(rss=rss, b=b, delay=float(d), lag=float(lag), r2=_r2(y, X @ b))
        if progress:
            progress((i + 1) * len(lags_ms) / total)
    bEE = best["b"]
    # 2. output error. The equation error trades servo delay against lag (both look like "later"), so
    #    the output-error fit is repeated along that ridge (delay + lag ~ constant) and the best kept.
    pm = np.concatenate([g["p"] for g in G])
    scale = np.abs(bEE) + 1e-3

    def oe_fit(delay, lag, z0):
        dEff = [tab_eff(g, delay, lag) for g in G]

        def resid(z):
            b = z * scale
            if b[1] <= 0:
                return np.full(len(pm), 1e6)
            return np.concatenate(simulate(G, dEff, b)) - pm

        sol = least_squares(resid, z0, x_scale="jac", method="lm", max_nfev=200)
        return float(np.sum(sol.fun ** 2)), sol.x, dEff

    z0 = bEE / scale
    if bEE[1] <= 0:
        z0[1] = 1.0
    ridge = best["delay"] + best["lag"]
    cands = sorted({(float(max(0.0, ridge - lag + dd)), float(lag)) for lag in lags_ms for dd in (-6, -3, 0, 3, 6)})
    oe = None
    for i, (d, lag) in enumerate(cands):
        cost, z, dEff = oe_fit(d, lag, oe["z"] if oe else z0)
        if oe is None or cost < oe["cost"]:
            oe = dict(cost=cost, z=z, dEff=dEff, delay=d, lag=lag)
        if progress:
            progress(1.0 + (i + 1) / len(cands))
    b, dEff = oe["z"] * scale, oe["dEff"]
    pSim = simulate(G, dEff, b)
    r2rate = _r2(pm, np.concatenate(pSim))
    best["delay"], best["lag"] = oe["delay"], oe["lag"]

    R = dict(bDelta=float(b[0]), bP=float(b[1]), b0=float(b[2]), delayMs=best["delay"], lagMs=best["lag"],
             r2Accel=best["r2"], r2Rate=r2rate, ee=dict(bDelta=float(bEE[0]), bP=float(bEE[1]), b0=float(bEE[2])),
             what=sel.what, notes=list(sel.notes), nRows=len(sel.t),
             V=(float(sel.V.min()), float(sel.V.max())), qbar=(float(sel.q.min()), float(sel.q.max())))
    R["K"] = R["bDelta"] / R["bP"]
    R["trim"] = -R["b0"] / R["bDelta"] if R["bDelta"] else float("nan")
    R["rho"] = float(np.median(2 * sel.q / sel.V ** 2))      # air density seen in the data, for tau(V)

    # 3. per-doublet (or per 1 s window) local fits
    D = []
    for g, de in zip(G, dEff):
        des, ps = _sm(de, w), _sm(g["p"], w)
        for k in np.unique(g["dbl"][g["valid"]]):
            r = g["valid"] & (g["dbl"] == k)
            if r.sum() < 0.5 * FS or len(np.unique(g["tab"][r])) < 2:
                continue
            Xd = np.column_stack([des[r], ps[r], np.ones(int(r.sum()))])
            L, *_ = np.linalg.lstsq(Xd, g["alpha"][r], rcond=None)
            D.append(dict(group=int(k) if sel.group is not None else len(D) + 1, L_delta=float(L[0]),
                          L_p=float(L[1]), L_0=float(L[2]), qbar_pa=float(g["q"][r].mean()),
                          speed_mps=float(g["V"][r].mean()), q_over_V=float((g["q"][r] / g["V"][r]).mean()),
                          amp_deg=float(np.max(np.abs(g["tab"][r]))), tau_s=float(-1 / L[1]) if L[1] < 0 else float("nan")))
    R["doublets"] = D
    R["grouping"] = "doublet" if sel.group is not None else "1 s window"

    # 4. steady roll rate of each held tab step
    S = []
    for g in G:
        edges = np.r_[0, np.flatnonzero(np.diff(g["tab"]) != 0) + 1, len(g["tab"])]
        for e0, e1 in zip(edges[:-1], edges[1:]):
            tab = float(g["tab"][e0])
            if tab == 0 or e1 - e0 < 0.15 * FS:
                continue
            Vm, qm = float(g["V"][e0:e1].mean()), float(g["q"][e0:e1].mean())
            tau = Vm / (R["bP"] * qm)
            dur = (e1 - e0) / FS
            if dur < 3 * tau + (R["delayMs"] + R["lagMs"]) * 1e-3:
                continue
            tail = slice(e0 + int(round(0.6 * (e1 - e0))), e1)
            pt, Vt = float(g["p"][tail].mean()), float(g["V"][tail].mean())
            S.append(dict(t_s=float(g["t"][e0]), tab_deg=tab, speed_mps=Vt, qbar_pa=float(g["q"][tail].mean()),
                          rate_dps=pt, rate_per_mps=pt / Vt, tau_model_s=tau, duration_s=dur,
                          K=pt / (Vt * (tab - R["trim"])) if tab != R["trim"] else float("nan")))
    R["steps"] = S

    # 5. one fit per parameter, from the points above
    Dv = {k: np.array([d[k] for d in D]) for k in ("L_delta", "L_p", "L_0", "qbar_pa", "q_over_V", "speed_mps", "tau_s")} \
        if D else None
    R["param_fits"] = pf = {}
    if Dv is not None:
        pf["L_delta"] = line_fit(Dv["qbar_pa"], Dv["L_delta"], through_zero=True)
        pf["L_delta_free"] = line_fit(Dv["qbar_pa"], Dv["L_delta"])
        pf["damping"] = line_fit(Dv["q_over_V"], -Dv["L_p"], through_zero=True)
        pf["L_0"] = line_fit(Dv["qbar_pa"], Dv["L_0"], through_zero=True)
        ok = np.isfinite(Dv["tau_s"]) & (Dv["tau_s"] > 0)
        # tau = 2/(B_P*rho*V) -> 1/tau linear in V through 0
        pf["inv_tau"] = line_fit(Dv["speed_mps"][ok], 1 / Dv["tau_s"][ok], through_zero=True)
    if S:
        Sv = {k: np.array([s[k] for s in S]) for k in ("tab_deg", "speed_mps", "rate_per_mps", "K")}
        pf["rate_vs_tab"] = line_fit(Sv["tab_deg"], Sv["rate_per_mps"])        # p/V = K*tab - K*trim
        pf["K_vs_speed"] = line_fit(Sv["speed_mps"], Sv["K"])                  # flat expected
        pf["K_median"] = float(np.nanmedian(Sv["K"]))
    R["G"], R["pSim"], R["dEff"] = G, pSim, dEff
    return R


# ----------------------------------------------------------------------------------------------
# Text, CSV and roll_params.h output
# ----------------------------------------------------------------------------------------------
def fmt(x, digits=4):
    return "—" if x is None or not np.isfinite(x) else f"{x:.{digits}g}"


def params_table(R):
    """[(name, value, unit, meaning)] in the order the firmware cares about."""
    rows = [
        ("ROLL_FIT_RATE_PER_DEG_PER_MPS", R["K"], "(deg/s)/(deg·m/s)",
         "steady roll rate per deg of tab per m/s (= B_DELTA/B_P); what the controller and roll test use"),
        ("ROLL_FIT_TRIM_DEG", R["trim"], "deg", "tab angle that cancels the built-in roll (= -B_0/B_DELTA)"),
        ("ROLL_FIT_B_DELTA", R["bDelta"], "(deg/s²)/(deg·Pa)", "tab effectiveness"),
        ("ROLL_FIT_B_P", R["bP"], "m²/kg", "roll damping: (1/s) per (Pa per m/s)"),
        ("ROLL_FIT_B_0", R["b0"], "(deg/s²)/Pa", "built-in roll (fin cant, motor)"),
        ("ROLL_FIT_SERVO_DELAY_MS", R["delayMs"], "ms", f"command to tab delay (+ {R['lagMs']:g} ms first-order lag)"),
        ("servo_lag_ms", R["lagMs"], "ms", "first-order servo lag (informational)"),
        ("ROLL_FIT_R2", R["r2Rate"], "", "share of the roll rate the model explains"),
        ("r2_roll_accel", R["r2Accel"], "", "share of the roll acceleration explained (equation error)"),
        ("ROLL_FIT_DOUBLETS", len(R["doublets"]), "", f"{R['grouping']}s used"),
        ("air_density", R["rho"], "kg/m³", "median 2·qbar/V² in the data (for tau vs speed)"),
    ]
    return rows


def report(R, source):
    pf = R["param_fits"]
    K, trim, bD, bP, b0 = R["K"], R["trim"], R["bDelta"], R["bP"], R["b0"]
    L = []
    a = L.append
    a(f"Roll / fin-tab fit: {source}")
    a(f"  {R['nRows']} {R['what']}, {len(R['doublets'])} {R['grouping']}s, {len(R['steps'])} steady tab steps")
    a(f"  speed {R['V'][0]:.0f}..{R['V'][1]:.0f} m/s, qbar {R['qbar'][0]:.0f}..{R['qbar'][1]:.0f} Pa")
    for n in R["notes"]:
        a(f"  note: {n}")
    a(f"  servo: delay {R['delayMs']:g} ms, lag {R['lagMs']:g} ms (best fit)")
    a("")
    a("FOR THE FIRMWARE (roll_params.h)")
    a(f"  {'':34s} {'fit':>12s} {'eq. error':>12s}")
    ee = R["ee"]
    for name, v, vee in (("RATE_PER_DEG_PER_MPS", K, ee["bDelta"] / ee["bP"]),
                         ("TRIM_DEG", trim, -ee["b0"] / ee["bDelta"]),
                         ("B_DELTA  (deg/s²)/(deg·Pa)", bD, ee["bDelta"]),
                         ("B_P      m²/kg", bP, ee["bP"]),
                         ("B_0      (deg/s²)/Pa", b0, ee["b0"])):
        a(f"  {name:34s} {fmt(v):>12s} {fmt(vee):>12s}")
    a(f"  model explains {100 * R['r2Rate']:.1f}% of the roll rate, {100 * R['r2Accel']:.1f}% of the roll acceleration")
    a("")
    a("EQUATIONS (deg, deg/s, m/s, Pa; tab = tab_deg, the same on all four tabs)")
    a(f"  roll acceleration   p' = {fmt(bD)}·qbar·tab − {fmt(bP)}·(qbar/V)·p + {fmt(b0)}·qbar")
    a(f"  steady roll rate    p_ss(V, tab) = {fmt(K)} · V · (tab − {fmt(trim)})")
    a(f"  time constant       tau = V / ({fmt(bP)}·qbar)  ≈ {fmt(2 / (bP * R['rho']))} / V  s  (air {R['rho']:.3f} kg/m³)")
    a(f"  step response       p(t) = p_ss + (p0 − p_ss)·exp(−(t − {R['delayMs'] / 1000:g} s)/tau)")
    a(f"  tab for a rate      tab = p_wanted / ({fmt(K)} · V) + {fmt(trim)}")
    a(f"  positive tab_deg gives {'positive' if bD > 0 else 'negative'} roll_rate_dps")
    a("")
    a("PARAMETER FITS FROM THE TEST POINTS (each should agree with the model above)")
    if "L_delta" in pf:
        f, ff = pf["L_delta"], pf["L_delta_free"]
        a(f"  tab effectiveness   L_delta = {fmt(f['slope'])}·qbar   (R² {fmt(f['r2'], 3)}, n {f['n']}; "
          f"model B_DELTA {fmt(bD)})")
        a(f"                      free line: {fmt(ff['slope'])}·qbar {ff['intercept']:+.3g}  (should pass near 0)")
        f = pf["damping"]
        a(f"  roll damping        −L_p = {fmt(f['slope'])}·qbar/V   (R² {fmt(f['r2'], 3)}; model B_P {fmt(bP)})")
        f = pf["L_0"]
        a(f"  built-in roll       L_0 = {fmt(f['slope'])}·qbar   (model B_0 {fmt(b0)})")
        f = pf["inv_tau"]
        if np.isfinite(f["slope"]):
            a(f"  time constant       tau = 1/({fmt(f['slope'])}·V)   (model 1/({fmt(bP * R['rho'] / 2)}·V))")
    else:
        a(f"  (no {R['grouping']} had enough tab movement for a local fit)")
    if "rate_vs_tab" in pf:
        f = pf["rate_vs_tab"]
        trim_s = -f["intercept"] / f["slope"] if f["slope"] else float("nan")
        a(f"  steady rate / V     p_ss/V = {fmt(f['slope'])}·tab {f['intercept']:+.3g}  → K {fmt(f['slope'])}, "
          f"trim {fmt(trim_s)} deg  (R² {fmt(f['r2'], 3)}, {f['n']} steps)")
        f = pf["K_vs_speed"]
        a(f"  K vs speed          K = {fmt(pf['K_median'])} (median); trend {f['slope']:+.3g} ± {fmt(f['slope_se'], 2)} per m/s "
          f"({k_trend_verdict(f)})")
    else:
        a("  (no tab step was held long enough to reach a steady roll rate)")
    a("")
    a("WHAT THAT MEANS")
    for V in (80, 50, 30):
        a(f"  at {V} m/s: 1° of tab → {abs(K) * V:.0f} deg/s;  tau {V / (bP * 0.5 * R['rho'] * V * V) * 1000:.0f} ms;  "
          f"180 deg/s needs {180 / (abs(K) * V):.2f}° of tab")
    warn = []
    if R["r2Rate"] < 0.8:
        warn.append(f"the model explains only {100 * R['r2Rate']:.0f}% of the roll rate")
    if len(R["doublets"]) < 2:
        warn.append(f"only {len(R['doublets'])} {R['grouping']}(s)")
    if warn:
        a("")
        a("WARNING: weak fit (" + "; ".join(warn) + "). Check the plots before flying the controller.")
    return "\n".join(L)


def k_trend_verdict(f):
    """Is the steady-rate constant the same at every speed (what the 1/V schedule assumes)?"""
    if f["n"] < 5 or not np.isfinite(f["slope_se"]):
        return f"too few steps ({f['n']}) to judge a trend"
    if abs(f["slope"]) < 3 * f["slope_se"]:
        return "flat: one K fits every speed"
    return "NOT flat: K changes with speed, the 1/V schedule is only approximate"


def _cfloat(x):
    s = f"{x:.6g}"
    if not any(ch in s for ch in ".eEn"):
        s += ".0"
    return s + "f"


def roll_params_header(R, source):
    now = datetime.datetime.now().strftime("%Y-%m-%d %H:%M")
    return f"""/**
 * roll_params.h - The rocket's measured roll response, used by the roll test and the roll controller.
 *
 * WRITTEN BY the CSV Viewer's roll / fin-tab fit (Tools > Roll / tab fit; same method as
 * AFS_Matlab/FinTabSim/afs_fit_roll_test.m). Rebuild the firmware after updating it.
 *
 * Model (all four tabs at the same angle tab_deg; roll rate p in deg/s about the nose axis):
 *     roll_accel = B_DELTA*qbar*tab_deg - B_P*(qbar/V)*p + B_0*qbar        [deg/s^2]
 * so at a held tab angle the roll rate settles at
 *     p = RATE_PER_DEG_PER_MPS * V * (tab_deg - TRIM_DEG)
 */
#pragma once

// true: fitted from a flight log (the tab direction is known from the sign of B_DELTA)
constexpr bool        ROLL_FIT_MEASURED = true;
constexpr const char* ROLL_FIT_SOURCE   = "{source}, fitted {now}";

constexpr float ROLL_FIT_B_DELTA  = {_cfloat(R['bDelta'])};   // (deg/s^2) per (deg of tab * Pa)
constexpr float ROLL_FIT_B_P      = {_cfloat(R['bP'])};   // m^2/kg, roll damping: (1/s) per (Pa / (m/s))
constexpr float ROLL_FIT_B_0      = {_cfloat(R['b0'])};   // (deg/s^2) per Pa, built-in roll (fin cant)

// Derived (what the controller and the roll test use)
constexpr float ROLL_FIT_RATE_PER_DEG_PER_MPS = {_cfloat(R['K'])};   // = B_DELTA/B_P: steady roll rate, (deg/s) per deg of tab per m/s
constexpr float ROLL_FIT_TRIM_DEG             = {_cfloat(R['trim'])};   // = -B_0/B_DELTA: tab angle that cancels the built-in roll

// Fit quality (informational)
constexpr float ROLL_FIT_SERVO_DELAY_MS = {_cfloat(R['delayMs'])};   // best-fit delay from commanded to effective tab angle (+ {R['lagMs']:g} ms lag)
constexpr float ROLL_FIT_R2             = {_cfloat(R['r2Rate'])};   // share of the roll rate the model explains
constexpr int   ROLL_FIT_DOUBLETS       = {len(R['doublets'])};      // doublets used
"""


def write_csv(R, path):
    """Parameters to path; test points (doublets and steady steps) to <path>_points.csv. Returns both paths."""
    with open(path, "w", newline="", encoding="utf-8-sig") as fh:   # BOM: Excel reads the units right
        w = csv.writer(fh)
        w.writerow(["parameter", "value", "unit", "meaning"])
        for name, v, unit, meaning in params_table(R):
            w.writerow([name, f"{v:.6g}" if isinstance(v, float) else v, unit, meaning])
        pf = R["param_fits"]
        for key, label in (("L_delta", "fit L_delta = a*qbar"), ("damping", "fit -L_p = a*qbar/V"),
                           ("L_0", "fit L_0 = a*qbar"), ("inv_tau", "fit 1/tau = a*V"),
                           ("rate_vs_tab", "fit p_ss/V = a*tab + b"), ("K_vs_speed", "fit K = a*V + b")):
            if key in pf:
                f = pf[key]
                w.writerow([label, f"{f['slope']:.6g}", f"b={f['intercept']:.6g}",
                            f"slope_se={f['slope_se']:.3g} r2={f['r2']:.4g} n={f['n']}"])
    base, ext = os.path.splitext(path)
    pts = f"{base}_points{ext or '.csv'}"
    cols = ["kind", "group", "t_s", "speed_mps", "qbar_pa", "q_over_V", "tab_deg", "amp_deg", "L_delta", "L_p", "L_0",
            "tau_s", "rate_dps", "rate_per_mps", "K", "tau_model_s", "duration_s"]
    with open(pts, "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.DictWriter(fh, fieldnames=cols, extrasaction="ignore")
        w.writeheader()
        for d in R["doublets"]:
            w.writerow({"kind": R["grouping"], **{k: (f"{v:.6g}" if isinstance(v, float) else v) for k, v in d.items()}})
        for s in R["steps"]:
            w.writerow({"kind": "steady step", **{k: (f"{v:.6g}" if isinstance(v, float) else v) for k, v in s.items()}})
    return path, pts


# ----------------------------------------------------------------------------------------------
# Window
# ----------------------------------------------------------------------------------------------
import pyqtgraph as pg  # noqa: E402
from pyqtgraph.Qt import QtCore, QtGui, QtWidgets  # noqa: E402

Qt = QtCore.Qt
RANGES = [("rolltest", "Roll-test rows (roll_test = 1)"), ("crop", "Crop range"),
          ("visible", "Visible range"), ("ab", "A–B range"), ("all", "Whole file")]


class RollFitView(QtWidgets.QWidget):
    def __init__(self, main, parent=None):
        super().__init__(parent)
        self.main = main
        self.R = None
        self.source = ""
        self._refit_timer = QtCore.QTimer(self)
        self._refit_timer.setSingleShot(True)
        self._refit_timer.setInterval(500)
        self._refit_timer.timeout.connect(self.refit)

        outer = QtWidgets.QVBoxLayout(self)
        bar = QtWidgets.QHBoxLayout()
        self.ds_combo = QtWidgets.QComboBox()
        self.range_combo = QtWidgets.QComboBox()
        for key, label in RANGES:
            self.range_combo.addItem(label, key)
        self.qmin = QtWidgets.QDoubleSpinBox()
        self.qmin.setRange(0, 5000)
        self.qmin.setValue(50)
        self.qmin.setSuffix(" Pa")
        self.qmin.setToolTip("Rows below this dynamic pressure are ignored (the tabs do little there)")
        self.fit_btn = QtWidgets.QPushButton("Fit")
        self.fit_btn.clicked.connect(self.refit)
        for w, label in ((self.ds_combo, "File"), (self.range_combo, "Rows"), (self.qmin, "Min qbar")):
            bar.addWidget(QtWidgets.QLabel(label))
            bar.addWidget(w, 1 if w is not self.qmin else 0)
        bar.addWidget(self.fit_btn)
        outer.addLayout(bar)
        self.status = QtWidgets.QLabel()
        self.status.setWordWrap(True)
        outer.addWidget(self.status)

        split = QtWidgets.QSplitter(Qt.Orientation.Horizontal)
        self.glw = pg.GraphicsLayoutWidget()
        split.addWidget(self.glw)
        self.tabs = QtWidgets.QTabWidget()
        split.addWidget(self.tabs)
        split.setStretchFactor(0, 3)
        split.setStretchFactor(1, 2)
        split.setSizes([950, 560])
        outer.addWidget(split, 1)

        mono = QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont)
        self.table = QtWidgets.QTableWidget(0, 4)
        self.table.setHorizontalHeaderLabels(["Parameter", "Value", "Unit", "Meaning"])
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.horizontalHeader().setSectionResizeMode(3, QtWidgets.QHeaderView.ResizeMode.Stretch)
        self.tabs.addTab(self.table, "Results")
        self.report = QtWidgets.QPlainTextEdit()
        self.report.setReadOnly(True)
        self.report.setFont(mono)
        self.report.setLineWrapMode(QtWidgets.QPlainTextEdit.LineWrapMode.NoWrap)
        self.tabs.addTab(self.report, "Equations && report")
        self.header = QtWidgets.QPlainTextEdit()
        self.header.setReadOnly(True)
        self.header.setFont(mono)
        self.header.setLineWrapMode(QtWidgets.QPlainTextEdit.LineWrapMode.NoWrap)
        self.tabs.addTab(self.header, "roll_params.h")
        self.tabs.addTab(self._build_calc(), "Calculator")

        btns = QtWidgets.QHBoxLayout()
        self._out_buttons = []
        for text, fn, tip in (("Copy report", self.copy_report, "Copy the text report"),
                              ("Save report…", self.save_report, "Save the text report (.txt)"),
                              ("Save CSV…", self.save_csv, "Parameters to one CSV, the test points to a second one "
                                                         "(<name>_points.csv)"),
                              ("Save roll_params.h…", self.save_header,
                               "Write the firmware's roll_params.h (asks where; defaults to the firmware folder)")):
            b = QtWidgets.QPushButton(text)
            b.setToolTip(tip)
            b.clicked.connect(fn)
            btns.addWidget(b)
            self._out_buttons.append(b)
        btns.addStretch(1)
        outer.addLayout(btns)

        self._build_plots()
        self._fill_datasets()
        self.ds_combo.currentIndexChanged.connect(self._inputs_changed)
        self.range_combo.currentIndexChanged.connect(self._inputs_changed)
        self.qmin.valueChanged.connect(lambda *_: self._refit_timer.start())
        listen = getattr(parent, "listen", None)
        if listen:
            listen(main.files_changed, self._files_changed)
            listen(main.view_changed, self._view_changed)
            listen(main.ab_changed, self._view_changed)
        self.refit()

    # ---- inputs -----------------------------------------------------------------------------
    def _fill_datasets(self):
        cur = self.ds_combo.currentData()
        self.ds_combo.blockSignals(True)
        self.ds_combo.clear()
        best, best_rows = None, -1
        for ds in self.main.datasets.values():
            if "tab_deg" not in ds.df:
                continue
            self.ds_combo.addItem(ds.label, ds.id)
            rows = int(np.sum(ds.array("roll_test") == 1)) if "roll_test" in ds.df else 0
            if rows > best_rows:
                best, best_rows = ds.id, rows
        i = self.ds_combo.findData(cur if cur is not None else best)
        self.ds_combo.setCurrentIndex(max(0, i))
        self.ds_combo.blockSignals(False)
        self._pick_range()

    def _pick_range(self):
        """Roll-test rows when the file has them, else the crop / whole file."""
        ds = self.main.datasets.get(self.ds_combo.currentData())
        if ds is None:
            return
        has_test = "roll_test" in ds.df and np.any(ds.array("roll_test") == 1)
        key = "rolltest" if has_test else ("crop" if self.main.crop else "all")
        self.range_combo.blockSignals(True)
        self.range_combo.setCurrentIndex(self.range_combo.findData(key))
        self.range_combo.blockSignals(False)

    def _files_changed(self):
        ids = [self.ds_combo.itemData(i) for i in range(self.ds_combo.count())]
        self._fill_datasets()
        if ids != [self.ds_combo.itemData(i) for i in range(self.ds_combo.count())]:
            self._refit_timer.start()

    def _inputs_changed(self, *_):
        if self.sender() is self.ds_combo:
            self._pick_range()
        self.refit()

    def _view_changed(self):
        if self.range_combo.currentData() in ("crop", "visible", "ab") and self.isVisible():
            self._refit_timer.start()

    def _span(self):
        key = self.range_combo.currentData()
        m = self.main
        if key == "crop":
            return m.crop or (-math.inf, math.inf)
        if key == "visible":
            return m.x_range() or (-math.inf, math.inf)
        if key == "ab":
            return tuple(sorted(m.t_ab.values())) if m.measure_on else None
        return (-math.inf, math.inf)

    # ---- fit --------------------------------------------------------------------------------
    def refit(self):
        ds = self.main.datasets.get(self.ds_combo.currentData())
        self.R = None
        if ds is None:
            self._show_error("Open a nav log (nav_NNN.csv) with a tab_deg column first.")
            return
        key = self.range_combo.currentData()
        span = self._span()
        if key == "ab" and span is None:
            self._show_error("Turn on the A/B cursors (M) in the graphs and put them around the tab moves.")
            return
        try:
            QtWidgets.QApplication.setOverrideCursor(Qt.CursorShape.WaitCursor)
            sel = select_rows(ds, "rolltest" if key == "rolltest" else "range", span, self.qmin.value())
            self.R = fit_roll(sel)
        except ValueError as exc:
            self._show_error(str(exc))
            return
        except Exception as exc:   # numerical trouble shouldn't close the window
            self._show_error(f"Fit failed: {exc}")
            return
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()
        self.source = ds.name
        R = self.R
        weak = R["r2Rate"] < 0.8 or len(R["doublets"]) < 2
        self.status.setText(
            f"<b>{ds.label}</b>: {R['nRows']} {R['what']}, {len(R['doublets'])} {R['grouping']}s, "
            f"{len(R['steps'])} steady steps · model explains <b>{100 * R['r2Rate']:.1f}%</b> of the roll rate"
            + (" · <span style='color:#e34948'>weak fit, check the plots</span>" if weak else ""))
        self._fill_outputs()
        self._draw()
        self._calc()

    def _show_error(self, msg):
        self.status.setText(f"<span style='color:#e34948'>{msg}</span>")
        for p in self.plots.values():
            p.clear()
        self.table.setRowCount(0)
        self.report.setPlainText("")
        self.header.setPlainText("")
        for b in self._out_buttons:
            b.setEnabled(False)
        self._calc()

    def _fill_outputs(self):
        R = self.R
        rows = params_table(R)
        self.table.setRowCount(len(rows))
        for i, (name, v, unit, meaning) in enumerate(rows):
            for j, text in enumerate((name, fmt(v, 5) if isinstance(v, float) else str(v), unit, meaning)):
                it = QtWidgets.QTableWidgetItem(text)
                if j == 0 and name.startswith("ROLL_FIT_"):
                    f = it.font()
                    f.setBold(name in ("ROLL_FIT_RATE_PER_DEG_PER_MPS", "ROLL_FIT_TRIM_DEG"))
                    it.setFont(f)
                self.table.setItem(i, j, it)
        self.table.resizeColumnsToContents()
        self.report.setPlainText(report(R, self.source))
        self.header.setPlainText(roll_params_header(R, self.source))
        for b in self._out_buttons:
            b.setEnabled(True)

    # ---- plots ------------------------------------------------------------------------------
    def _build_plots(self):
        g = self.glw
        self.plots = {}

        def add(key, row, col, title, xl, yl, colspan=1):
            p = g.addPlot(row=row, col=col, colspan=colspan)
            p.showGrid(x=True, y=True, alpha=0.15)
            p.setLabel("bottom", xl)
            p.setLabel("left", yl)
            p.setTitle(title, size="9pt")
            p.addLegend(offset=(6, 4), labelTextSize="8pt")
            self.plots[key] = p
            return p

        add("rate", 0, 0, "Roll rate: measured vs fitted model", "t (s)", "roll rate (deg/s)", colspan=3)
        tab = add("tab", 1, 0, "Tab angle", "t (s)", "tab (deg)", colspan=3)
        tab.setXLink(self.plots["rate"])
        add("Ld", 2, 0, "Tab effectiveness", "qbar (Pa)", "L_δ ((deg/s²)/deg)")
        add("Lp", 2, 1, "Roll damping", "qbar / V (Pa·s/m)", "−L_p (1/s)")
        add("L0", 2, 2, "Built-in roll", "qbar (Pa)", "L_0 (deg/s²)")
        add("map", 3, 0, "Roll rate per degree of tab vs speed", "speed (m/s)", "p_ss / (δ − trim) ((deg/s)/deg)")
        add("pv", 3, 1, "Steady rate per m/s vs tab angle", "tab (deg)", "p_ss / V ((deg/s)/(m/s))")
        add("tau", 3, 2, "Time constant vs speed", "speed (m/s)", "tau (s)")
        g.ci.layout.setRowStretchFactor(0, 3)
        g.ci.layout.setRowStretchFactor(1, 2)
        g.ci.layout.setRowStretchFactor(2, 4)
        g.ci.layout.setRowStretchFactor(3, 4)

    def _colors(self):
        th = getattr(self.main, "theme", None) or {"bg": "#fcfcfb", "fg": "#0b0b0b", "fg2": "#52514e",
                                                   "series": ["#2a78d6", "#eb6834", "#1baf7a", "#eda100",
                                                              "#e87ba4", "#008300", "#6250d6", "#e34948"]}
        return th

    def _draw(self):
        R, th = self.R, self._colors()
        S = th["series"]
        self.glw.setBackground(th["bg"])
        for p in self.plots.values():
            p.clear()
            for ax in ("left", "bottom"):
                p.getAxis(ax).setPen(th["fg2"])
                p.getAxis(ax).setTextPen(th["fg2"])
            if p.legend is not None:
                p.legend.setLabelTextColor(th["fg"])
                bg = QtGui.QColor(th["bg"])
                bg.setAlpha(200)
                p.legend.setBrush(pg.mkBrush(bg))
        meas_pen = pg.mkPen(th["fg2"], width=1)
        pts = dict(symbol="o", symbolSize=8, pen=None, symbolPen=pg.mkPen(th["bg"], width=1))

        # time histories (stretches joined with gaps)
        def joined(key):
            return np.concatenate([np.r_[g[key], np.nan] for g in R["G"]])
        t = np.concatenate([np.r_[g["t"], g["t"][-1]] for g in R["G"]])
        self.plots["rate"].plot(t, joined("p"), pen=meas_pen, name="measured", connect="finite")
        self.plots["rate"].plot(t, np.concatenate([np.r_[s, np.nan] for s in R["pSim"]]),
                                pen=pg.mkPen(S[0], width=2), name=f"model (R² {R['r2Rate']:.3f})", connect="finite")
        self.plots["tab"].plot(t, joined("tab"), pen=pg.mkPen(S[1], width=1.5), name="commanded", connect="finite")
        self.plots["tab"].plot(t, np.concatenate([np.r_[d, np.nan] for d in R["dEff"]]),
                               pen=pg.mkPen(S[1], width=1, style=Qt.PenStyle.DashLine),
                               name=f"effective (+{R['delayMs']:g} ms, lag {R['lagMs']:g} ms)", connect="finite")
        self.plots["rate"].setTitle(
            f"Roll rate: measured vs model   p' = {fmt(R['bDelta'])}·q·δ − {fmt(R['bP'])}·(q/V)·p + {fmt(R['b0'])}·q",
            size="9pt")

        D, St, pf = R["doublets"], R["steps"], R["param_fits"]

        def arr(lst, k):
            return np.array([d[k] for d in lst], float)

        def line(plot, xs, slope, icpt, color, name, style=Qt.PenStyle.SolidLine):
            plot.plot(xs, slope * xs + icpt, pen=pg.mkPen(color, width=2, style=style), name=name)

        grp = R["grouping"]
        if D:
            q, qv, V = arr(D, "qbar_pa"), arr(D, "q_over_V"), arr(D, "speed_mps")
            qq = np.linspace(0, q.max() * 1.1, 20)
            p = self.plots["Ld"]
            p.plot(q, arr(D, "L_delta"), symbolBrush=S[0], name=f"per {grp}", **pts)
            f = pf["L_delta"]
            line(p, qq, f["slope"], 0, S[0], f"points: {fmt(f['slope'])}·q (R² {fmt(f['r2'], 3)})")
            line(p, qq, R["bDelta"], 0, th["fg2"], f"model B_δ {fmt(R['bDelta'])}", Qt.PenStyle.DashLine)
            p.setTitle(f"Tab effect.  L_δ = {fmt(f['slope'])}·qbar", size="9pt")
            p = self.plots["Lp"]
            xx = np.linspace(0, qv.max() * 1.1, 20)
            p.plot(qv, -arr(D, "L_p"), symbolBrush=S[2], name=f"per {grp}", **pts)
            f = pf["damping"]
            line(p, xx, f["slope"], 0, S[2], f"points: {fmt(f['slope'])}·q/V")
            line(p, xx, R["bP"], 0, th["fg2"], f"model B_p {fmt(R['bP'])}", Qt.PenStyle.DashLine)
            p.setTitle(f"Damping  −L_p = {fmt(f['slope'])}·qbar/V", size="9pt")
            p = self.plots["L0"]
            p.plot(q, arr(D, "L_0"), symbolBrush=S[3], name=f"per {grp}", **pts)
            f = pf["L_0"]
            line(p, qq, f["slope"], 0, S[3], f"points: {fmt(f['slope'])}·q")
            line(p, qq, R["b0"], 0, th["fg2"], f"model B_0 {fmt(R['b0'])}", Qt.PenStyle.DashLine)
            p.setTitle(f"Built-in roll  L_0 = {fmt(f['slope'])}·qbar", size="9pt")
            p = self.plots["tau"]
            tau = arr(D, "tau_s")
            ok = np.isfinite(tau) & (tau > 0)
            p.plot(V[ok], tau[ok], symbolBrush=S[6], name=f"per {grp}", **pts)
            vv = np.linspace(max(1.0, R["V"][0] * 0.8), R["V"][1] * 1.1, 60)
            model = 2 / (R["bP"] * R["rho"] * vv)
            p.plot(vv, model, pen=pg.mkPen(S[6], width=2), name=f"model {fmt(2 / (R['bP'] * R['rho']))}/V")
            p.setTitle(f"Time constant  tau ≈ {fmt(2 / (R['bP'] * R['rho']))}/V  s", size="9pt")
            p.setYRange(0, float(np.nanmax(np.r_[tau[ok], model[vv > R['V'][0]]])) * 1.15, padding=0)

        # speed dependence: roll rate per degree of tab (from trim) should be K*V, one line for every angle
        p = self.plots["map"]
        vv = np.linspace(0, R["V"][1] * 1.15, 40)
        K, trim = R["K"], R["trim"]
        p.plot(vv, K * vv, pen=pg.mkPen(S[5], width=2), name=f"model {fmt(K)}·V")
        p.setTitle(f"Rate per deg of tab   p_ss/(δ − trim) = {fmt(K)}·V", size="9pt")
        if St:
            tabs = arr(St, "tab_deg")
            p.plot(arr(St, "speed_mps"), arr(St, "rate_dps") / (tabs - trim), symbolBrush=S[5],
                   name="measured steps", **pts)
            pv = self.plots["pv"]
            pv.plot(tabs, arr(St, "rate_per_mps"), symbolBrush=S[4], name="measured steps", **pts)
            xs = np.linspace(min(tabs.min(), 0) * 1.2 - 0.5, max(tabs.max(), 0) * 1.2 + 0.5, 20)
            f = pf["rate_vs_tab"]
            line(pv, xs, f["slope"], f["intercept"], S[4], f"points: {fmt(f['slope'])}·δ {f['intercept']:+.3g}")
            line(pv, xs, K, -K * trim, th["fg2"], f"model K {fmt(K)}, trim {fmt(trim)}", Qt.PenStyle.DashLine)
            pv.setTitle(f"Angle  p_ss/V = {fmt(f['slope'])}·δ {f['intercept']:+.3g}", size="9pt")
        else:
            self.plots["pv"].setTitle("Angle: no tab step was held long enough", size="9pt")
        for p in self.plots.values():
            p.enableAutoRange()
        if D:
            self.plots["tau"].enableAutoRange(axis="x")

    # ---- calculator -------------------------------------------------------------------------
    def _build_calc(self):
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)
        form = QtWidgets.QFormLayout()
        self.c_speed = QtWidgets.QDoubleSpinBox()
        self.c_speed.setRange(1, 1000)
        self.c_speed.setValue(60)
        self.c_speed.setSuffix(" m/s")
        self.c_tab = QtWidgets.QDoubleSpinBox()
        self.c_tab.setRange(-30, 30)
        self.c_tab.setDecimals(2)
        self.c_tab.setSingleStep(0.25)
        self.c_tab.setValue(1.0)
        self.c_tab.setSuffix(" °")
        self.c_rate = QtWidgets.QDoubleSpinBox()
        self.c_rate.setRange(-5000, 5000)
        self.c_rate.setValue(180)
        self.c_rate.setSuffix(" deg/s")
        self.c_rho = QtWidgets.QDoubleSpinBox()
        self.c_rho.setRange(0.05, 2.0)
        self.c_rho.setDecimals(3)
        self.c_rho.setSingleStep(0.01)
        self.c_rho.setValue(1.15)
        self.c_rho.setSuffix(" kg/m³")
        self.c_rho.setToolTip("Air density for qbar = ½·ρ·V² (set from the data after each fit)")
        form.addRow("Speed", self.c_speed)
        form.addRow("Tab angle", self.c_tab)
        form.addRow("Wanted roll rate", self.c_rate)
        form.addRow("Air density", self.c_rho)
        lay.addLayout(form)
        self.c_out = QtWidgets.QLabel()
        self.c_out.setTextFormat(Qt.TextFormat.RichText)
        self.c_out.setWordWrap(True)
        self.c_out.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        lay.addWidget(self.c_out)
        lay.addStretch(1)
        for sp in (self.c_speed, self.c_tab, self.c_rate, self.c_rho):
            sp.valueChanged.connect(self._calc)
        return w

    def _calc(self, *_):
        R = self.R
        if R is None:
            self.c_out.setText("Fit a log first.")
            return
        if self.sender() is None and np.isfinite(R["rho"]):
            self.c_rho.blockSignals(True)
            self.c_rho.setValue(R["rho"])
            self.c_rho.blockSignals(False)
        V, d, want, rho = self.c_speed.value(), self.c_tab.value(), self.c_rate.value(), self.c_rho.value()
        K, trim, bP = R["K"], R["trim"], R["bP"]
        q = 0.5 * rho * V * V
        pss = K * V * (d - trim)
        tau = V / (bP * q)
        need = want / (K * V) + trim
        lag = (R["delayMs"] + R["lagMs"]) / 1000
        out = V < R["V"][0] or V > R["V"][1]
        self.c_out.setText(
            f"<p>At <b>{V:g} m/s</b> (qbar {q:.0f} Pa):</p>"
            f"<p>Tab <b>{d:g}°</b> held → steady roll rate <b>{pss:+.0f} deg/s</b><br>"
            f"&nbsp;&nbsp;reached with time constant tau = <b>{tau * 1000:.0f} ms</b> after ~{lag * 1000:.0f} ms of servo "
            f"delay/lag: 63% at {(lag + tau) * 1000:.0f} ms, 95% at {(lag + 3 * tau) * 1000:.0f} ms</p>"
            f"<p>For <b>{want:+g} deg/s</b> you need a tab of <b>{need:+.2f}°</b></p>"
            f"<p>Roll rate per degree of tab here: <b>{abs(K) * V:.0f} deg/s per °</b></p>"
            + (f"<p style='color:#e34948'>{V:g} m/s is outside the tested {R['V'][0]:.0f}–{R['V'][1]:.0f} m/s: "
               "this is an extrapolation.</p>" if out else "")
            + "<p style='color:gray'>p_ss = K·V·(δ − trim), tau = V/(B_p·qbar), δ = p/(K·V) + trim</p>")

    # ---- output -----------------------------------------------------------------------------
    def _default_path(self, suffix):
        ds = self.main.datasets.get(self.ds_combo.currentData())
        base = os.path.splitext(ds.path)[0] if ds else os.path.join(HERE, "roll_fit")
        return base + suffix

    def copy_report(self):
        QtWidgets.QApplication.clipboard().setText(self.report.toPlainText() + "\n\n" + self.header.toPlainText())
        self.status.setText(self.status.text().split(" · copied")[0] + " · copied report and roll_params.h")

    def save_report(self):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save roll fit report",
                                                        self._default_path("_roll_fit.txt"), "Text (*.txt)")
        if path:
            with open(path, "w", encoding="utf-8") as fh:
                fh.write(self.report.toPlainText() + "\n\n" + "=" * 70 + "\n" + self.header.toPlainText())
            self._saved(path)

    def save_csv(self):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save roll fit CSV",
                                                        self._default_path("_roll_fit.csv"), "CSV (*.csv)")
        if path:
            a, b = write_csv(self.R, path)
            self._saved(f"{a} and {os.path.basename(b)}")

    def save_header(self):
        R = self.R
        if R["r2Rate"] < 0.8 or len(R["doublets"]) < 2:
            ok = QtWidgets.QMessageBox.question(
                self, "Weak fit", f"The model explains only {100 * R['r2Rate']:.0f}% of the roll rate "
                f"({len(R['doublets'])} {R['grouping']}s). Write roll_params.h anyway?")
            if ok != QtWidgets.QMessageBox.StandardButton.Yes:
                return
        start = ROLL_PARAMS_H if os.path.isdir(os.path.dirname(ROLL_PARAMS_H)) else self._default_path("_roll_params.h")
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save roll_params.h", start, "C++ header (*.h)")
        if path:
            with open(path, "w", encoding="utf-8", newline="\n") as fh:
                fh.write(self.header.toPlainText())
            self._saved(path + (" — rebuild the firmware to use it" if os.path.basename(path) == "roll_params.h" else ""))

    def _saved(self, what):
        self.status.setText(self.status.text().split(" · saved")[0] + f" · saved {what}")
