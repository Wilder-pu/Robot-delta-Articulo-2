"""¿La IMU acierta lo que ve la cámara? Desviación transversal a la trayectoria (mm) a lo largo del recorrido:
cámara frente a FK de encoders, y frente a FK + desviación vista por la IMU (4–35 Hz). Uso: imu_vs_camara.py DIR..."""
import glob, json, sys
import numpy as np
import imu_observable as O


def transversal(P, R):
    A, B = R[:-1], R[1:]; AB = B - A; L = np.sqrt((AB ** 2).sum(1)); ok = L > 1e-4
    A, AB, L = A[ok], AB[ok], L[ok]; s0 = np.r_[0, np.cumsum(L)][:-1]
    u = np.clip(((P[:, None] - A) * AB).sum(2) / L ** 2, 0, 1)
    Q = A + u[..., None] * AB
    k = np.argmin(((P[:, None] - Q) ** 2).sum(2), 1); i = np.arange(len(P))
    n = np.c_[-AB[k, 1], AB[k, 0]] / L[k, None]
    return s0[k] + u[i, k] * L[k], ((P - Q[i, k]) * n).sum(1)


out = []
for base in sys.argv[1:]:
    for f in sorted(glob.glob(base + "/*/resumen.json")):
        d = f[:-len("/resumen.json")]; r = json.load(open(f)); dur = r["trayectoria"]["duracion_s"]
        ref = np.genfromtxt(d + "/referencia.csv", delimiter=",", names=True); R = np.c_[ref["x_mm"], ref["y_mm"]]
        s = np.genfromtxt(d + "/seguimiento.csv", delimiter=",", names=True); m = np.genfromtxt(d + "/imu.csv", delimiter=",", names=True)
        cam = np.genfromtxt(d + "/camara.csv", delimiter=",", names=True)
        tc = cam["t_unix_s"] - r["inicio_referencia_unix_s"] - 0.18                  # latencia de la cámara
        xy = np.c_[cam["x_mm"], cam["y_mm"]]
        k = np.isfinite(xy[:, 0]) & (tc > 0.3) & (tc < dur)
        sc, nc = transversal(xy[k], R)
        t = np.arange(0, dur, 1 / O.FS)
        P = np.stack([np.interp(t, s["t_s"], s[f"enc_{x}_mm"]) for x in "xyz"], 1)
        ok = ~np.isnan(m["t_s"])
        A = np.stack([np.interp(t + 0.020, m["t_s"][ok], m[f"a{x}_m_s2"][ok]) for x in "xyz"], 1) * 1000
        res = A - O.banda(P - np.linspace(P[0], P[-1], len(P)), 0, 60, 2)
        D = O.banda(res, 4, 35, -2)
        fila = [d.split("/")[-1]]
        for X in (P, P + D):
            se, ne = transversal(X[:, :2], R)
            orden = np.argsort(se)
            dif = nc - np.interp(sc, se[orden], ne[orden])
            fila.append(float(np.std(dif)))
        out.append(fila)
a = np.array([x[1:] for x in out])
print(f"{len(a)} corridas · diferencia con la cámara: solo encoders {a[:, 0].mean():.3f} mm · encoders + IMU {a[:, 1].mean():.3f} mm · IMU mejora en {int((a[:, 1] < a[:, 0]).sum())} corridas")
