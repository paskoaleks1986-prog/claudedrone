import numpy as np
imu = np.genfromtxt("/data/drone_media/sim/worm_records/tilt_step_1khz_20261228-2000.imu.csv", delimiter=",", names=True)
cmd = np.genfromtxt("/data/drone_media/sim/worm_records/tilt_step_1khz_20261228-2000.cmd.csv", delimiter=",", names=True)
t = imu["t"]; grid = np.arange(t[0], t[-1], 0.001)
hold = lambda v: v[np.clip(np.searchsorted(cmd["t"], grid, side="right") - 1, 0, len(v) - 1)]
thr = hold(cmd["thrust"])
def lp1(c, d, tau, s0):
    k = int(round(d / 0.001)); cc = np.concatenate([np.full(k, c[0]), c[:len(c) - k]]) if k else c
    a = 1 - np.exp(-0.001 / tau); out = np.empty_like(cc); s = s0
    for i in range(len(cc)): s += a * (cc[i] - s); out[i] = s
    return out
def lp2(c, d, wn, z, s0):
    k = int(round(d / 0.001)); cc = np.concatenate([np.full(k, c[0]), c[:len(c) - k]]) if k else c
    out = np.empty_like(cc); x = s0; v = 0.0
    for i in range(len(cc)):
        v += (wn * wn * (cc[i] - x) - 2 * z * wn * v) * 0.001; x += v * 0.001; out[i] = x
    return out
for ax, sg in (("roll", 1.0), ("pitch", -1.0)):
    c = hold(cmd[ax]); y = sg * np.interp(grid, t, imu[ax])
    edges = [e for e in np.where(np.abs(np.diff(c)) > np.radians(4))[0]
             if thr[e] > 0.25 and thr[e + 800] > 0.25 and abs(y[e]) < np.radians(20)]
    wins = [(e - 150, e + 850) for e in edges]
    def score(model):
        tot = 0.0; n = 0
        for a, b in wins:
            m = model(c[a:b], y[a]); r = y[a:b] - m; r = r - r[:150].mean(); tot += (r ** 2).sum(); n += b - a
        return np.degrees(np.sqrt(tot / n))
    print(f"\n{ax}: ступенек в полёте {len(edges)} (размеры ° {sorted(set(np.round(np.degrees([c[e+1]-c[e] for e in edges])).astype(int)))})")
    b1 = min((score(lambda cc, s0: lp1(cc, d, tau, s0)), d, tau) for d in np.arange(0.04, 0.161, 0.01) for tau in np.arange(0.08, 0.261, 0.015))
    b1 = min((score(lambda cc, s0: lp1(cc, d, tau, s0)), d, tau) for d in np.arange(b1[1] - 0.008, b1[1] + 0.009, 0.002) for tau in np.arange(b1[2] - 0.012, b1[2] + 0.013, 0.003))
    print("  задержка + 1-й порядок: задержка %.3f с, τ %.3f с, остаток %.3f°" % (b1[1], b1[2], b1[0]))
    print("  числа среды (0.085 с, 0.174 с): остаток %.3f°" % score(lambda cc, s0: lp1(cc, 0.085, 0.174, s0)))
    b2 = min((score(lambda cc, s0: lp2(cc, d, wn, z, s0)), d, wn, z) for d in np.arange(0.0, 0.101, 0.01) for wn in np.arange(5, 15.1, 1) for z in np.arange(0.5, 1.01, 0.1))
    b2 = min((score(lambda cc, s0: lp2(cc, d, wn, z, s0)), d, wn, z) for d in np.arange(max(0, b2[1] - 0.008), b2[1] + 0.009, 0.004) for wn in np.arange(b2[2] - 0.8, b2[2] + 0.81, 0.2) for z in np.arange(b2[3] - 0.08, b2[3] + 0.081, 0.02))
    print("  задержка + 2-й порядок: задержка %.3f с, собств. частота %.1f рад/с, демпфирование %.2f, остаток %.3f°" % (b2[1], b2[2], b2[3], b2[0]))
    def marks(sig):
        rows = []
        for e in edges:
            step = c[e + 1] - c[e]
            if np.any(np.abs(np.diff(c[e + 1:e + 850])) > np.radians(2)): continue
            prog = (sig[e:e + 850] - sig[e]) / step
            rows.append((np.argmax(prog >= 0.1), np.argmax(prog >= 0.5), np.argmax(prog >= 0.9), (prog.max() - 1) * 100, prog[600:].mean()))
        return np.array(rows)
    r = marks(y)
    print("  стенд, %d ступенек без смены команды 0.85 с: до 10 %% — %.0f мс (%.0f…%.0f); до 50 %% — %.0f (%.0f…%.0f); до 90 %% — %.0f (%.0f…%.0f); выброс %.1f %% (до %.1f); установившееся/ступенька %.2f" % (
        len(r), np.median(r[:,0]), r[:,0].min(), r[:,0].max(), np.median(r[:,1]), r[:,1].min(), r[:,1].max(), np.median(r[:,2]), r[:,2].min(), r[:,2].max(), np.median(r[:,3]), r[:,3].max(), np.median(r[:,4])))
    m = np.zeros_like(y)
    full = lp1(c, 0.085, 0.174, y[0]); r = marks(full)
    print("  среда на тех же командах: до 10 %% — %.0f мс; до 50 %% — %.0f; до 90 %% — %.0f; выброса нет" % tuple(np.median(r[:, :3], axis=0)))
    # фаза на частоте раскачки показа (период 2.4 с): запаздывание модели
    for name, (d, tau) in (("1-й порядок, подгонка", (b1[1], b1[2])), ("среда", (0.085, 0.174))):
        w = 2 * np.pi / 2.4; print("  %s: отставание на периоде 2.4 с — %.0f мс" % (name, (d + np.arctan(w * tau) / w) * 1000))
    d, wn, z = b2[1:]; w = 2 * np.pi / 2.4
    print("  2-й порядок, подгонка: отставание на периоде 2.4 с — %.0f мс" % ((d + np.arctan2(2 * z * wn * w, wn * wn - w * w) / w) * 1000))
