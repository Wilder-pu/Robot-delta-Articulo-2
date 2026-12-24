"""Parte del movimiento del efector que la IMU ve y los encoders no: (a_IMU - a_FK) en banda, integrada dos veces a mm.
La FK de encoders se retrasa 20 ms (retardo de la IMU) antes de restar. Uso: imu_observable.py DIR_CORRIDA..."""
import glob, json, sys
import numpy as np

FS = 200.0


def banda(x, lo, hi, orden=0):
    n = len(x)
    F = np.fft.rfftfreq(2 * n, 1 / FS)
    X = np.fft.rfft(x, 2 * n, axis=0)
    w = 2j * np.pi * np.where(F > 0, F, 1)
    X *= (w ** orden)[:, None]
    X[(F < lo) | (F > hi)] = 0
    return np.fft.irfft(X, 2 * n, axis=0)[:n]


def analizar(d, lo, hi):
    r = json.load(open(d + "/resumen.json"))
    s = np.genfromtxt(d + "/seguimiento.csv", delimiter=",", names=True); m = np.genfromtxt(d + "/imu.csv", delimiter=",", names=True)
    dur = r["trayectoria"]["duracion_s"]
    t = np.arange(0, dur, 1 / FS)
    P = np.stack([np.interp(t - 0.020, s["t_s"], s[f"enc_{x}_mm"]) for x in "xyz"], 1)
    ok = ~np.isnan(m["t_s"])
    A = np.stack([np.interp(t, m["t_s"][ok], m[f"a{x}_m_s2"][ok]) for x in "xyz"], 1) * 1000
    Pf = P - np.linspace(P[0], P[-1], len(P))
    res = A - banda(Pf, 0, 60, 2)
    d_mm = banda(res, lo, hi, -2)
    k = slice(int(0.1 * FS), -int(0.1 * FS))
    return float(np.sqrt(np.mean(np.sum(d_mm[k] ** 2, 1)))), float(np.sqrt(np.mean(np.sum(d_mm[k][:, :2] ** 2, 1))))


if __name__ == "__main__":
    R = {}
    for base in sys.argv[1:]:
        for f in sorted(glob.glob(base + "/*/resumen.json")):
            d = f[:-len("/resumen.json")]; r = json.load(open(f))
            v = int(r["trayectoria"]["velocidad_mm_s"])
            R.setdefault(v, []).append([*analizar(d, 4, 35), *analizar(d, 8, 35)])
    for v, x in sorted(R.items()):
        x = np.mean(x, 0)
        print(f"{v} mm/s: banda 4-35 Hz {x[0]:.3f} mm (XY {x[1]:.3f}) · banda 8-35 Hz {x[2]:.3f} mm (XY {x[3]:.3f})")
