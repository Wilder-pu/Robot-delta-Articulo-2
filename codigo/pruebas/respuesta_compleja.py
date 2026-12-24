"""H(f) = encoder / pulsos emitidos (compleja), de vib_03: pulsos = c - e, muestreados en el mismo instante. Uso: DIR"""
import csv, sys
from pathlib import Path
import numpy as np
D = Path(sys.argv[1]); m = np.genfromtxt(D / "muestras.csv", delimiter=",", names=True); filas = []
for k in (1, 2, 3):
    for f in np.unique(m["f_hz"]):
        s = m[(m["motor"] == k) & (m["f_hz"] == f)]; t, y, u = s["t_s"], s["c"], s["c"] - s["e"]
        i = (t > 3 / f) & (t < t[-1] - 3 / f); w = 2 * np.pi * f
        M = np.c_[np.sin(w * t[i]), np.cos(w * t[i]), np.ones(i.sum())]
        a, b = np.linalg.lstsq(M, y[i], rcond=None)[0][:2]; c, d = np.linalg.lstsq(M, u[i], rcond=None)[0][:2]
        H = (a + 1j * b) / (c + 1j * d); filas.append((k, f, round(float(abs(H)), 3), round(float(np.degrees(np.angle(H))), 1), int(i.sum())))
with open(D / "respuesta_compleja.csv", "w", newline="") as fo:
    w_ = csv.writer(fo); w_.writerow(("motor", "f_hz", "modulo", "fase_deg", "muestras")); w_.writerows(filas)
for f in sorted({x[1] for x in filas}):
    print(int(f), "  ".join(f"{x[2]:.2f}/{x[3]:+.0f}" for x in filas if x[1] == f))
