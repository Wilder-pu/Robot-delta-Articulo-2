"""Siguiente corrección del aprendizaje por repetición a partir de una corrida.
u_{k+1} = Q[u_k − γ·e_k], e = efector − referencia original; Q = paso bajo de fase cero a FC Hz.
efector = FK de encoders            (--sin-imu)
efector = FK + desviación vista por la IMU (doble integral de a_IMU − a_FK, 4 Hz a FC)   (por defecto)
Uso: python3 ilc_imu.py CORRIDA --salida u.npz [--previa u_k.npz] [--sin-imu]"""
import argparse
import json
import numpy as np
import imu_observable as O

GAMMA, FC, RETARDO_IMU = 0.6, 10.0, 0.020

ap = argparse.ArgumentParser()
ap.add_argument("corrida"); ap.add_argument("--salida", required=True); ap.add_argument("--previa"); ap.add_argument("--sin-imu", action="store_true")
a = ap.parse_args()
d = a.corrida.rstrip("/")
r = json.load(open(d + "/resumen.json"))
s = np.genfromtxt(d + "/seguimiento.csv", delimiter=",", names=True)
m = np.genfromtxt(d + "/imu.csv", delimiter=",", names=True)
dur = r["trayectoria"]["duracion_s"]
t = np.arange(0, dur + 0.2, 1 / O.FS)
col = lambda pref, tt: np.stack([np.interp(tt, s["t_s"], s[f"{pref}_{x}_mm"]) for x in "xyz"], 1)
e = col("enc", t) - col("ref", t)
if not a.sin_imu:
    ok = ~np.isnan(m["t_s"])
    A = np.stack([np.interp(t + RETARDO_IMU, m["t_s"][ok], m[f"a{x}_m_s2"][ok]) for x in "xyz"], 1) * 1000
    P = col("enc", t)
    res = A - O.banda(P - np.linspace(P[0], P[-1], len(P)), 0, 60, 2)
    e = e + O.banda(res, 4.0, FC, -2)
u = np.zeros_like(e)
if a.previa:
    z = np.load(a.previa)
    u = np.stack([np.interp(t, z["t"], z["u"][:, k], left=0, right=0) for k in range(3)], 1)
nuevo = u - GAMMA * e
F = np.fft.rfftfreq(2 * len(t), 1 / O.FS)
espejo = np.r_[nuevo, nuevo[::-1]]
nuevo = np.fft.irfft(np.fft.rfft(espejo, axis=0) * (1 / (1 + (F / FC) ** 8))[:, None], len(espejo), axis=0)[:len(t)]
rampa = np.clip(np.minimum(t, t[-1] - t) / 0.08, 0, 1)
nuevo *= rampa[:, None]
if np.abs(nuevo).max() > 4.0:
    raise SystemExit(f"corrección de {np.abs(nuevo).max():.1f} mm: demasiado grande, revisar")
np.savez(a.salida, t=t, u=nuevo)
print(f"corrección: rms {np.sqrt((nuevo ** 2).sum(1).mean()):.3f} mm, máx {np.abs(nuevo).max():.2f} mm")
