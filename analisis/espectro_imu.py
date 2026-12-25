"""Espectro de la IMU durante el movimiento en las corridas del experimento (no mueve el robot).
Uso: python3 analisis/espectro_imu.py"""
import csv, json, glob, collections
from pathlib import Path
import numpy as np

RAIZ = Path(__file__).resolve().parent.parent
SES = RAIZ / "01_controladores/experimento_final/sesion_1"
plan = list(csv.DictReader(open(RAIZ / "protocolo/plan_experimento_s1.csv")))
F = np.arange(4, 35.01, 0.5); FS = 100.0; N = 128

def psd(x):                                              # Welch: ventanas Hann de 1,28 s, 50 % de solape
    w = np.hanning(N); P = []
    for i in range(0, len(x) - N + 1, N // 2):
        s = x[i:i + N] - x[i:i + N].mean(0)
        P.append(np.abs(np.fft.rfft(s * w[:, None], 512, axis=0)) ** 2 * 2 / (FS * (w ** 2).sum()))
    f = np.fft.rfftfreq(512, 1 / FS)
    return np.stack([np.interp(F, f, np.mean(P, 0)[:, j]) for j in range(3)], 1)

res = []
for r in plan:
    d = SES / r["id"]
    if not (d / "resumen.json").exists(): continue
    dur = json.load(open(d / "resumen.json"))["trayectoria"]["duracion_s"]
    a = np.array([[float(v) for v in list(l.values())[:4]] for l in csv.DictReader(open(d / "imu.csv")) if l["t_s"]])
    a = a[(a[:, 0] >= 0) & (a[:, 0] <= dur)]
    t = np.arange(a[0, 0], a[-1, 0], 1 / FS)
    if len(t) < N: continue
    res.append((r, psd(np.stack([np.interp(t, a[:, 0], a[:, j]) for j in (1, 2, 3)], 1))))

def informe(nombre, sel):
    P = np.mean([p for r, p in res if sel(r)], 0); n = sum(sel(r) for r, _ in res)
    xy = P[:, 0] + P[:, 1]; z = P[:, 2]
    fr = lambda s, lo, hi: 100 * s[(F >= lo) & (F <= hi)].sum() / s.sum()
    top = lambda s: ", ".join(f"{F[i]:g}" for i in sorted([i for i in range(1, len(F) - 1) if s[i] > s[i-1] and s[i] >= s[i+1]], key=lambda i: -s[i])[:3])
    print(f"{nombre:18s} n={n:2d} XY picos {top(xy):16s} 17-22 Hz {fr(xy,17,22):4.1f}% | Z picos {top(z):16s} | Z/total {100*z.sum()/(z.sum()+xy.sum()):4.1f}%")
    return xy, z

todo = informe("todas", lambda r: True)
for m in ("cerrado", "mpc_sin_imu", "mpc_imu"): informe(m, lambda r: r["modo"] == m)
for v in ("100", "200", "300", "450"): informe(f"{v} mm/s", lambda r: r["v_mm_s"] == v)
np.savetxt(RAIZ / "analisis/espectro_imu.csv", np.c_[F, todo[0], todo[1]], delimiter=",", header="f_hz,psd_xy,psd_z", comments="", fmt="%.6g")
print("\nXY y Z por Hz:"); print(" ".join(f"{f:g}:{a:.3f}/{b:.3f}" for f, a, b in zip(F[::2], todo[0][::2], todo[1][::2])))
