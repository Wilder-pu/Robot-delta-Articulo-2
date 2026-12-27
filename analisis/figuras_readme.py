"""Figuras ilustrativas del README: una réplica (sesión 1, réplica 1) a 450 mm/s. Uso: python3 analisis/figuras_readme.py"""
import csv
from pathlib import Path
import numpy as np, pandas as pd
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt

RAIZ = Path(__file__).resolve().parent.parent
EXP = RAIZ / "01_controladores/experimento_final/sesion_1"; OUT = RAIZ / "analisis/salida"
MODOS = {"cerrado": ("PD/PI", "#257de0"), "mpc_sin_imu": ("MPC + PD/PI", "#f47230"), "mpc_imu": ("MPC + PD/PI + IMU", "#00b894")}
FIG = {"circulo_R50": "Círculo", "cuadrado_100": "Cuadrado", "hexagono_100": "Hexágono", "estrella_R50": "Estrella"}
plan = [r for r in csv.DictReader(open(RAIZ / "protocolo/plan_experimento_s1.csv")) if r["replica"] == "1" and r["v_mm_s"] == "450"]
ids = {(r["figura"], r["modo"]): r["id"] for r in plan}
seg = {k: pd.read_csv(EXP / i / "seguimiento.csv") for k, i in ids.items()}

fig, ejes = plt.subplots(2, 2, figsize=(8, 8.4), dpi=150)
for ax, (f, nombre) in zip(ejes.flat, FIG.items()):
    ref = seg[f, "cerrado"]; ax.plot(ref.ref_x_mm, ref.ref_y_mm, color="#999999", lw=3, label="Referencia")
    for m, (n, c) in MODOS.items(): ax.plot(seg[f, m].enc_x_mm, seg[f, m].enc_y_mm, color=c, lw=1, label=n)
    ax.set_title(nombre); ax.set_aspect("equal"); ax.set_xlabel("X (mm)"); ax.set_ylabel("Y (mm)"); ax.spines[["top", "right"]].set_visible(False)
h, l = ejes[0, 0].get_legend_handles_labels(); fig.legend(h, l, loc="lower center", ncol=4, frameon=False)
fig.tight_layout(rect=(0, .04, 1, 1)); fig.savefig(OUT / "trayectorias_450.png"); plt.close()

plt.figure(figsize=(8, 3.6), dpi=150)
for m, (n, c) in MODOS.items():
    s = seg["circulo_R50", m]
    e = np.linalg.norm(s[["enc_x_mm", "enc_y_mm", "enc_z_mm"]].values - s[["ref_x_mm", "ref_y_mm", "ref_z_mm"]].values, axis=1)
    plt.plot(s.t_s, e, color=c, lw=1.5, label=n)
ax = plt.gca(); ax.spines[["top", "right"]].set_visible(False); ax.grid(axis="y", color="#e5e5e5"); ax.set_ylim(0)
plt.xlabel("Tiempo (s)"); plt.ylabel("Error temporal (mm)"); plt.title("Círculo a 450 mm/s"); plt.legend(frameon=False)
plt.tight_layout(); plt.savefig(OUT / "error_tiempo_450.png"); plt.close()
