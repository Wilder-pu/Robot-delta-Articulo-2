"""Prueba 05: ¿la brecha cámara–encoders depende de la exposición? Salida: salida/RESULTADOS_05_exposicion.md y fig_05_exposicion.png"""
import glob, json
from pathlib import Path
import numpy as np, pandas as pd
from scipy import stats
RAIZ = Path(__file__).resolve().parents[1]; S = RAIZ / "analisis/salida"
def redondez(X, Y):
    p = np.linalg.lstsq(np.c_[2 * X, 2 * Y, np.ones_like(X)], X ** 2 + Y ** 2, rcond=None)[0]; R = np.sqrt(p[2] + p[0] ** 2 + p[1] ** 2)
    return np.sqrt(np.mean((np.hypot(X - p[0], Y - p[1]) - R) ** 2))
rows = []
for d in sorted(glob.glob(str(RAIZ / "05_brecha_exposicion/sesion_1/P05_???"))):
    d = Path(d); c = json.load(open(d / "corrida.json"))
    if c["estado"] != "completo": continue
    r = json.load(open(d / "resumen.json")); ep = r["inicio_referencia_unix_s"]
    dur = np.genfromtxt(d / "referencia.csv", delimiter=",", names=True)["t_s"][-1]
    cam = np.genfromtxt(d / "camara.csv", delimiter=",", names=True); tc = cam["t_unix_s"] - ep
    seg = np.genfromtxt(d / "seguimiento.csv", delimiter=",", names=True)
    ven = (tc >= 0) & (tc <= dur); ok = np.isfinite(cam["x_mm"]) & ven; m = (seg["t_s"] >= 0) & (seg["t_s"] <= dur)
    rows.append(dict(id=d.name, v=float(c["v_mm_s"]), exp_ms=int(c["exp_100us"]) / 10, redondez_camara=redondez(cam["x_mm"][ok], cam["y_mm"][ok]), redondez_encoders=redondez(seg["enc_x_mm"][m], seg["enc_y_mm"][m]),
                     sin_deteccion_pct=100 * (1 - ok.sum() / ven.sum())))
df = pd.DataFrame(rows); df.to_csv(S / "fase4_05_por_corrida.csv", index=False)
g = df.groupby(["v", "exp_ms"]).agg(n=("id", "size"), cam=("redondez_camara", "mean"), enc=("redondez_encoders", "mean"), sin_det=("sin_deteccion_pct", "mean")).round(3)
md = ["# Prueba 05 — exposición fija (círculo R50, cerrado, 3 vueltas)\n", g.to_markdown(), ""]
for v in sorted(df.v.unique()):
    a = df[(df.v == v) & (df.exp_ms == 6)].redondez_camara; b = df[(df.v == v) & (df.exp_ms == 2)].redondez_camara
    md.append(f"- {v:g} mm/s: redondez por cámara 6 ms = {a.mean():.2f} mm, 2 ms = {b.mean():.2f} mm (n = {len(a)} + {len(b)}; Mann–Whitney p = {stats.mannwhitneyu(a, b).pvalue:.2f}, con n = 3 el mínimo es 0,10).")
(S / "RESULTADOS_05_exposicion.md").write_text("\n".join(md)); print("\n".join(md))
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
fig, ax = plt.subplots(figsize=(5.5, 3.8))
for e, col in ((6, "#1f6fb4"), (2, "#e08a00")):
    x = df[df.exp_ms == e].groupby("v").redondez_camara; ax.errorbar(x.mean().index, x.mean().values, yerr=[x.mean() - x.min(), x.max() - x.mean()], fmt="o-", color=col, capsize=3, label=f"cámara, exposición {e} ms")
x = df.groupby("v").redondez_encoders.mean(); ax.plot(x.index, x.values, "s--", color="gray", label="encoders")
ax.set_xlabel("velocidad (mm/s)"); ax.set_ylabel("redondez del círculo, mm RMS"); ax.grid(alpha=.3); ax.legend(fontsize=8); fig.tight_layout(); fig.savefig(S / "figuras/fig_05_exposicion.png", dpi=150)
