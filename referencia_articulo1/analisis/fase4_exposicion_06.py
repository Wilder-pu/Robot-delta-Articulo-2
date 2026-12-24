"""Prueba 06: exposición automática frente a fija (6 ms) en la misma sesión. Salida: salida/RESULTADOS_06_exposicion.md y fig_06_exposicion.png
Mide: redondez del círculo (cámara y encoders), cuadros sin detección y traslación media cámara−FK (para ver si el corrimiento XY depende de la exposición)."""
import glob, json
from pathlib import Path
import numpy as np, pandas as pd
from scipy import stats
RAIZ = Path(__file__).resolve().parents[1]; S = RAIZ / "analisis/salida"
def redondez(X, Y):
    p = np.linalg.lstsq(np.c_[2 * X, 2 * Y, np.ones_like(X)], X ** 2 + Y ** 2, rcond=None)[0]; R = np.sqrt(p[2] + p[0] ** 2 + p[1] ** 2)
    return np.sqrt(np.mean((np.hypot(X - p[0], Y - p[1]) - R) ** 2)), p[0], p[1], R
rows = []
for d in sorted(glob.glob(str(RAIZ / "06_exposicion_auto_vs_fija/sesion_1/P06_???"))):
    d = Path(d); c = json.load(open(d / "corrida.json"))
    if c["estado"] != "completo": continue
    r = json.load(open(d / "resumen.json")); ep = r["inicio_referencia_unix_s"]
    dur = np.genfromtxt(d / "referencia.csv", delimiter=",", names=True)["t_s"][-1]
    cam = np.genfromtxt(d / "camara.csv", delimiter=",", names=True); tc = cam["t_unix_s"] - ep
    seg = np.genfromtxt(d / "seguimiento.csv", delimiter=",", names=True)
    ven = (tc >= 0) & (tc <= dur); ok = np.isfinite(cam["x_mm"]) & ven; m = (seg["t_s"] >= 0) & (seg["t_s"] <= dur)
    rc, cx, cy, Rc = redondez(cam["x_mm"][ok], cam["y_mm"][ok]); re, ex, ey, Re = redondez(seg["enc_x_mm"][m], seg["enc_y_mm"][m])
    rows.append(dict(id=d.name, v=float(c["v_mm_s"]), expo="automática" if int(c["exp_100us"]) == 0 else "fija 6 ms", redondez_camara=rc, redondez_encoders=re,
                     centro_dx=cx - ex, centro_dy=cy - ey, radio_dif=Rc - Re, sin_deteccion_pct=100 * (1 - ok.sum() / ven.sum())))
df = pd.DataFrame(rows); df.to_csv(S / "fase4_06_por_corrida.csv", index=False)
g = df.groupby(["v", "expo"]).agg(n=("id", "size"), redondez_cam=("redondez_camara", "mean"), redondez_enc=("redondez_encoders", "mean"), sin_det_pct=("sin_deteccion_pct", "mean"),
                                  dx=("centro_dx", "mean"), dy=("centro_dy", "mean"), dR=("radio_dif", "mean")).round(3)
md = ["# Prueba 06 — exposición automática frente a fija (círculo R50, cerrado, 2 vueltas, misma sesión)\n", g.to_markdown(), "",
      "dx, dy: diferencia entre el centro del círculo visto por la cámara y por los encoders (traslación cámara–robot, mm); dR: diferencia de radio.\n"]
for v in sorted(df.v.unique()):
    a = df[(df.v == v) & (df.expo == "automática")].redondez_camara; b = df[(df.v == v) & (df.expo == "fija 6 ms")].redondez_camara
    md.append(f"- {v:g} mm/s: redondez por cámara automática {a.mean():.2f} mm, fija {b.mean():.2f} mm (n = {len(a)} + {len(b)}; Mann–Whitney p = {stats.mannwhitneyu(a, b).pvalue:.2f}; con n = 3 el mínimo es 0,10).")
a = df[df.expo == "automática"].redondez_camara; b = df[df.expo == "fija 6 ms"].redondez_camara
md.append(f"- Todas las velocidades juntas: automática {a.mean():.2f} mm (n = {len(a)}), fija {b.mean():.2f} mm (n = {len(b)}); Mann–Whitney p = {stats.mannwhitneyu(a, b).pvalue:.3g}.")
for col, nom in (("centro_dx", "dx"), ("centro_dy", "dy")):
    x = df[df.expo == "automática"][col]; y = df[df.expo == "fija 6 ms"][col]
    md.append(f"- Traslación {nom}: automática {x.mean():+.2f} mm, fija {y.mean():+.2f} mm (diferencia {y.mean()-x.mean():+.2f} mm).")
(S / "RESULTADOS_06_exposicion.md").write_text("\n".join(md)); print("\n".join(md))
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
fig, ax = plt.subplots(figsize=(5.5, 3.8))
for e, col in (("automática", "#c0392b"), ("fija 6 ms", "#1f6fb4")):
    x = df[df.expo == e].groupby("v").redondez_camara; ax.errorbar(x.mean().index, x.mean().values, yerr=[x.mean() - x.min(), x.max() - x.mean()], fmt="o-", color=col, capsize=3, label=f"cámara, exposición {e}")
x = df.groupby("v").redondez_encoders.mean(); ax.plot(x.index, x.values, "s--", color="gray", label="encoders")
ax.set_xlabel("velocidad (mm/s)"); ax.set_ylabel("redondez del círculo, mm RMS"); ax.grid(alpha=.3); ax.legend(fontsize=8); fig.tight_layout(); fig.savefig(S / "figuras/fig_06_exposicion.png", dpi=150)
