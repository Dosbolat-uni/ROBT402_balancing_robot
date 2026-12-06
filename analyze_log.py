"""Summarise balance_robot CSV logs for tuning and the report (Experiments 1-3).

Usage:  python3 tools/analyze_log.py balance_log.csv [more.csv ...]
Per ARMED run: duration, how it ended, tilt mean/std/peak-to-peak, rate noise, mean |u|, % saturated,
left-right command difference, speed noise, distance drifted, dominant wobble frequency;
then a per-second profile of the longest run.
"""
import csv, os, sys, math, statistics as st

def load(path):
    rows = []
    with open(path, newline='') as f:
        for r in csv.DictReader(f):
            rows.append((float(r['time_s']), r['state'], float(r['theta_deg']), float(r['theta_dot_dps']),
                         float(r['v_mps']), float(r['x_m']), float(r['u_bal']), float(r['u_left']),
                         float(r['u_right']), float(r['period_ms'])))
    return rows

def dom_freq(t, y):
    n = len(y)
    if n < 200: return float('nan')
    m = st.mean(y); dt = (t[-1] - t[0]) / (n - 1)
    best = (0, 0)
    step = max(1, n // 4000)
    for k in range(1, 300):
        f = k / (n * dt)
        if f > 20: break
        re = im = 0.0
        for i in range(0, n, step):
            a = 2 * math.pi * f * i * dt
            re += (y[i] - m) * math.cos(a); im += (y[i] - m) * math.sin(a)
        best = max(best, (math.hypot(re, im), f))
    return best[1]

for path in sys.argv[1:]:
    rows = load(path)
    print("=" * 100)
    if len(rows) < 2:
        print(os.path.basename(path), "- empty log"); continue
    print(os.path.basename(path), "rows", len(rows), "duration %.1f s" % (rows[-1][0] - rows[0][0]))
    per = [r[9] for r in rows[1:]]
    print("loop period %.3f ms (%.3f..%.3f), >7.5 ms: %d" % (st.mean(per), min(per), max(per), sum(p > 7.5 for p in per)))
    segs = []
    for r in rows:
        if not segs or segs[-1][0] != r[1]:
            segs.append([r[1], []])
        segs[-1][1].append(r)
    states = {}
    for s, w in segs:
        states.setdefault(s, [0, 0.0]); states[s][0] += 1; states[s][1] += w[-1][0] - w[0][0]
    print("states:", {k: "%dx %.1fs" % (v[0], v[1]) for k, v in states.items()})
    print(" #  dur_s  end    th_mean th_std th_pp  rate_std  |u|mean u_sat%  uL-uR   v_std  x_drift  f_dom  flips/s"
          "  x_pp first/last 10 s [cm]")
    print("    (u_sat% = share of steps with |u_bal| at the 100% limit; flips/s = left motor reversals per second,"
          " > ~3/s means gearbox chatter)")
    armed = [(i, w) for i, (s, w) in enumerate(segs) if s == 'ARMED']
    for k, (i, w) in enumerate(armed):
        t = [r[0] for r in w]; th = [r[2] for r in w]; rate = [r[3] for r in w]; v = [r[4] for r in w]
        x = [r[5] for r in w]; u = [r[6] for r in w]; uL = [r[7] for r in w]; uR = [r[8] for r in w]
        dur = t[-1] - t[0]
        end = segs[i + 1][0] if i + 1 < len(segs) else 'end'
        sat = 100 * sum(abs(a) >= 99.5 for a in u) / len(u)      # umax is 100 (was 89.9: counted 90% as saturated)
        # exclude the last 0.3 s (the fall itself) from the "quality" numbers
        cut = [j for j in range(len(t)) if t[j] < t[-1] - 0.3] or list(range(len(t)))
        thq = [th[j] for j in cut]
        flips = sum(1 for j in range(1, len(uL)) if uL[j] != 0 and uL[j - 1] != 0 and (uL[j] > 0) != (uL[j - 1] > 0))
        # slow drift swing: peak-to-peak distance from the hold point, first vs last 10 s (growing = kv too low)
        xa = [x[j] for j in cut if t[j] - t[0] < 10]
        xb = [x[j] for j in cut if t[j] > t[cut[-1]] - 10]
        xpp = "%5.1f / %5.1f" % (100 * (max(xa) - min(xa)), 100 * (max(xb) - min(xb))) if dur > 20 else "   -"
        print("%2d %6.1f %-6s %+6.2f %6.2f %6.2f %8.1f %8.1f %6.1f %+7.2f %7.3f %+7.2f %6.2f %7.1f   %s" % (
            k, dur, end[:6], st.mean(thq), st.pstdev(thq), max(thq) - min(thq), st.pstdev(rate),
            st.mean(abs(a) for a in u), sat, st.mean(uL) - st.mean(uR), st.pstdev(v), x[-1] - x[0],
            dom_freq([t[j] for j in cut], thq) if dur > 3 else float('nan'), flips / max(dur, 1e-3), xpp))
    # longest armed run: detailed profile
    if armed:
        i, w = max(armed, key=lambda a: a[1][-1][0] - a[1][0][0])
        print("\nlongest ARMED run: %.1f s - per-second profile" % (w[-1][0] - w[0][0]))
        print(" sec th_mean th_pp  rate_pp  u_mean  u_pp  |u|>60%%  v_mean  x")
        t0 = w[0][0]
        for s in range(int(w[-1][0] - t0) + 1):
            b = [r for r in w if s <= r[0] - t0 < s + 1]
            if not b: continue
            th = [r[2] for r in b]; ra = [r[3] for r in b]; u = [r[6] for r in b]; v = [r[4] for r in b]
            print(" %3d %+6.2f %5.2f %7.1f %+7.1f %5.1f %6.0f %+7.3f %+6.2f" % (
                s, st.mean(th), max(th) - min(th), max(ra) - min(ra), st.mean(u), max(u) - min(u),
                100 * sum(abs(a) > 60 for a in u) / len(u), st.mean(v), b[-1][5]))
            if s > 60: print("   ..."); break

