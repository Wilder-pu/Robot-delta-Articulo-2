"""Análisis de imu_efector.py. Uso: python3 analizar_imu_efector.py DIR
Transferencia efector/base: H(f) = aceleración IMU / aceleración de la FK de encoders, por ajuste de senos.
Modelo: H = g · (1 + 2jζr) / (1 − r² + 2jζr) · e^(−j2πfτ), r = f/fn."""
import json, sys
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares

d = Path(sys.argv[1])
imu = np.loadtxt(d / "imu.csv", delimiter=",", skiprows=1)
fk = np.loadtxt(d / "fk.csv", delimiter=",", skiprows=1)
marcas = json.loads((d / "marcas.json").read_text())
res = dict(reposo={}, H={})

for m in marcas:
    if not m["nombre"].startswith("reposo"):
        continue
    q = imu[(imu[:, 0] >= m["t0"]) & (imu[:, 0] <= m["t1"])]
    dt = np.diff(q[:, 0])
    y = q[:, 1:] - q[:, 1:].mean(0)
    fs = 1 / np.median(dt)
    F = np.fft.rfftfreq(len(y), 1 / fs); P = np.abs(np.fft.rfft(y, axis=0)) ** 2
    res["reposo"][m["nombre"]] = dict(std=y.std(0).round(4).tolist(), media=q[:, 1:].mean(0).round(4).tolist(),
                                      hz=round(float(fs), 1), dt_max_ms=round(float(dt.max() * 1000), 1),
                                      repetidas=round(float(np.mean(np.all(np.diff(q[:, 1:], axis=0) == 0, axis=1))), 2),
                                      pico_espectral_hz=[round(float(F[1 + np.argmax(P[1:, k])]), 1) for k in range(3)])
    print(m["nombre"], res["reposo"][m["nombre"]])


def fasor(t, y, f):
    M = np.c_[np.cos(2 * np.pi * f * t), np.sin(2 * np.pi * f * t), np.ones_like(t)]
    c = np.linalg.lstsq(M, y, rcond=None)[0]
    r = y - M @ c
    return c[0] - 1j * c[1], r.std(0)


print("\neje   f  A_fk(m/s²)  |H|   fase°   residuo  cruzados")
for m in marcas:
    if m["nombre"] != "seno":
        continue
    f, k = m["f"], m["eje"]
    a, b = m["t0"] + 2.5 / f, m["t0"] + (max(12, round(2 * f)) - 2.5) / f
    qi = imu[(imu[:, 0] >= a) & (imu[:, 0] <= b)]
    qe = fk[(fk[:, 0] >= a) & (fk[:, 0] <= b)]
    Xi, ri = fasor(qi[:, 0] - a, qi[:, 1:], f)
    Xe, _ = fasor(qe[:, 0] - a, qe[:, 1:] / 1000, f)
    Ae = -(2 * np.pi * f) ** 2 * Xe
    H = Xi[k] / Ae[k]
    cr = np.abs(np.delete(Xi, k)) / abs(Ae[k])
    res["H"].setdefault("xyz"[k], []).append((f, H.real, H.imag, abs(Ae[k])))
    print(f" {'xyz'[k]} {f:4d}  {abs(Ae[k]):6.2f}   {abs(H):5.2f}  {np.degrees(np.angle(H)):+6.0f}   {ri[k] / (abs(Xi[k]) / 2 ** .5):5.2f}   {cr.round(2)}")

print()
for eje, v in res["H"].items():
    f, hr, hi, _ = np.array(v).T
    H = hr + 1j * hi

    def modelo(p):
        g, fn, z, tau = p
        r = f / fn
        return g * (1 + 2j * z * r) / (1 - r * r + 2j * z * r) * np.exp(-2j * np.pi * f * tau)

    def err(p):
        e = (modelo(p) - H) / np.maximum(np.abs(H), 0.5)
        return np.r_[e.real, e.imag]

    mejores = [least_squares(err, (1, f0, z0, 0.02), bounds=([0.5, 3, 0.005, 0], [1.5, 80, 1.0, 0.08])) for f0 in (8, 12, 16, 22, 30, 45) for z0 in (0.05, 0.3)]
    s = min(mejores, key=lambda s: s.cost)
    g, fn, z, tau = s.x
    rms = float(np.sqrt(np.mean(np.abs(modelo(s.x) - H) ** 2)))
    res[f"ajuste_{eje}"] = dict(g=g, fn_hz=fn, zeta=z, tau_s=tau, error_rms=rms)
    print(f"eje {eje}: ganancia {g:.2f}  fn {fn:.1f} Hz  zeta {z:.3f}  retardo {tau * 1000:.0f} ms  (error rms de H {rms:.2f})")

print("\ngolpes: decaimiento libre (frecuencia dominante y amortiguamiento de un seno amortiguado)")
libres = []
for m in marcas:
    if m["nombre"] != "golpe":
        continue
    k = m["eje"]
    q = imu[(imu[:, 0] >= m["t_fin"] + 0.06) & (imu[:, 0] <= m["t_fin"] + 1.0)]
    t, y = q[:, 0] - q[0, 0], q[:, 1 + k]

    def err(p):
        A, B, fn, z, o = p
        w = 2 * np.pi * fn
        return np.exp(-z * w * t) * (A * np.cos(w * np.sqrt(1 - z * z) * t) + B * np.sin(w * np.sqrt(1 - z * z) * t)) + o - y

    s = min((least_squares(err, (y[0], 0, f0, 0.05, 0), bounds=([-50, -50, 3, 0.003, -1], [50, 50, 45, 0.7, 1])) for f0 in (6, 9, 12, 15, 20, 28)), key=lambda s: s.cost)
    r2 = 1 - np.sum(s.fun ** 2) / np.sum((y - y.mean()) ** 2)
    libres.append(dict(eje="xyz"[k], fn_hz=float(s.x[2]), zeta=float(s.x[3]), r2=float(r2), pico=float(np.abs(y).max())))
    print(f" {'xyz'[k]}: fn {s.x[2]:5.1f} Hz  zeta {s.x[3]:.3f}  R² {r2:.2f}  pico {np.abs(y).max():.2f} m/s²")
res["golpes"] = libres
(d / "analisis.json").write_text(json.dumps(res, indent=1))
