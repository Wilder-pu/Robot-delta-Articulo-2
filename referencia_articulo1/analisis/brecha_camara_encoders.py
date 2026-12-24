"""Diagnóstico de la brecha cámara–encoders (Fase 3). Salida: salida/RESULTADOS_BRECHA.md
1) Residuo cámara − FK (retardo ajustado por corrida), por modo y velocidad.
2) Redondez del círculo (residuo radial tras ajustar centro y radio) vista por la cámara y por los encoders.
3) Cuadros sin detección por velocidad y figura."""
import glob, json
from pathlib import Path
import numpy as np, pandas as pd
RAIZ = Path(__file__).resolve().parents[1]; S = RAIZ / "analisis/salida"; MD = []
md = lambda s="": MD.append(s)
def tabla(df): return df.to_markdown()
R1, R2, R4 = [], [], []
for d in sorted(glob.glob(str(RAIZ / "01_figuras_abierto_vs_cerrado/sesion_*/S?_???"))):
    d = Path(d)
    if not d.is_dir(): continue
    c = json.load(open(d / "corrida.json"))
    if c["estado"] != "completo" or c["excluida"]: continue
    r = json.load(open(d / "resumen.json")); ep = r["inicio_referencia_unix_s"]
    ref = np.genfromtxt(d / "referencia.csv", delimiter=",", names=True); dur = ref["t_s"][-1]
    cam = np.genfromtxt(d / "camara.csv", delimiter=",", names=True); tc = cam["t_unix_s"] - ep
    seg = np.genfromtxt(d / "seguimiento.csv", delimiter=",", names=True)
    ven = (tc >= 0) & (tc <= dur); ok = np.isfinite(cam["x_mm"]) & ven; v = float(c["v_mm_s"]); modo = c["modo"]
    R4.append(dict(figura=c["figura"], v=v, malos=int(ven.sum() - ok.sum()), n=int(ven.sum())))
    if ok.sum() < 20: continue
    tf, fx, fy = seg["t_s"], seg["enc_x_mm"], seg["enc_y_mm"]; mejor = None
    for lag in np.arange(-0.1, 0.4, 0.005):
        e = np.sqrt(np.mean((cam["x_mm"][ok] - np.interp(tc[ok] - lag, tf, fx)) ** 2 + (cam["y_mm"][ok] - np.interp(tc[ok] - lag, tf, fy)) ** 2))
        if mejor is None or e < mejor[1]: mejor = (lag, e)
    lag = mejor[0]; x = np.interp(tc[ok] - lag, tf, fx); y = np.interp(tc[ok] - lag, tf, fy)
    rx = cam["x_mm"][ok] - x; ry = cam["y_mm"][ok] - y
    x2, y2 = np.interp(tc[ok] - lag + .02, tf, fx), np.interp(tc[ok] - lag + .02, tf, fy); x1, y1 = np.interp(tc[ok] - lag - .02, tf, fx), np.interp(tc[ok] - lag - .02, tf, fy)
    n = np.hypot(x2 - x1, y2 - y1) + 1e-9; tx, ty = (x2 - x1) / n, (y2 - y1) / n
    R1.append(dict(modo=modo, v=v, sesion=int(c["sesion"]), lag_s=lag, resid_rms_mm=mejor[1], resid_sin_traslacion_mm=np.sqrt(np.mean((rx - rx.mean()) ** 2 + (ry - ry.mean()) ** 2)),
                   a_lo_largo_mm=(rx * tx + ry * ty).std(), transversal_mm=(-rx * ty + ry * tx).std()))
    if c["figura"] == "circulo_R50":
        def redondez(X, Y):
            p = np.linalg.lstsq(np.c_[2 * X, 2 * Y, np.ones_like(X)], X ** 2 + Y ** 2, rcond=None)[0]; Rr = np.sqrt(p[2] + p[0] ** 2 + p[1] ** 2)
            return np.sqrt(np.mean((np.hypot(X - p[0], Y - p[1]) - Rr) ** 2))
        m = (seg["t_s"] >= 0) & (seg["t_s"] <= dur)
        R2.append(dict(modo=modo, v=v, redondez_camara_mm=redondez(cam["x_mm"][ok], cam["y_mm"][ok]), redondez_encoders_mm=redondez(seg["enc_x_mm"][m], seg["enc_y_mm"][m])))
md("# Diagnóstico de la brecha cámara–encoders (generado por brecha_camara_encoders.py)\n")
md("## 1. Residuo cámara − cinemática directa (retardo ajustado por corrida; media por modo y velocidad, mm)\n")
md(tabla(pd.DataFrame(R1).groupby(["modo", "v"])[["lag_s", "resid_rms_mm", "resid_sin_traslacion_mm", "a_lo_largo_mm", "transversal_mm"]].mean().round(3))); md()
md("## 2. Redondez del círculo (mm RMS tras ajustar centro y radio)\n")
md(tabla(pd.DataFrame(R2).groupby(["modo", "v"]).mean().round(3))); md()
d4 = pd.DataFrame(R4); g = d4.groupby("v")[["malos", "n"]].sum(); g["sin_deteccion_%"] = (100 * g.malos / g.n).round(1)
md("## 3. Cuadros sin detección durante el movimiento (Fase 3)\n"); md(tabla(g)); md()
g = d4.groupby("figura")[["malos", "n"]].sum(); g["sin_deteccion_%"] = (100 * g.malos / g.n).round(1); md(tabla(g))
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
COL = {"abierto": "#c0392b", "cerrado": "#1f6fb4"}
a = pd.DataFrame(R1).groupby(["modo", "v"])[["resid_rms_mm", "a_lo_largo_mm", "transversal_mm"]].mean().reset_index()
b = pd.DataFrame(R2).groupby(["modo", "v"]).mean().reset_index()
fig, ax = plt.subplots(1, 2, figsize=(10, 3.8))
for m in ("abierto", "cerrado"):
    x = a[a.modo == m]; ax[0].plot(x.v, x.resid_rms_mm, "o-", color=COL[m], label=f"{m}: total"); ax[0].plot(x.v, x.a_lo_largo_mm, "s--", color=COL[m], alpha=.55, label=f"{m}: a lo largo de la trayectoria")
    y = b[b.modo == m]; ax[1].plot(y.v, y.redondez_camara_mm, "o-", color=COL[m], label=f"{m}: cámara"); ax[1].plot(y.v, y.redondez_encoders_mm, "s--", color=COL[m], alpha=.55, label=f"{m}: encoders")
ax[0].set_title("Residuo cámara − encoders (cinemática directa)"); ax[0].set_ylabel("mm RMS"); ax[1].set_title("Redondez del círculo R50"); ax[1].set_ylabel("residuo radial, mm RMS")
for k in (0, 1): ax[k].set_xlabel("velocidad (mm/s)"); ax[k].grid(alpha=.3); ax[k].legend(fontsize=7)
fig.tight_layout(); (S / "figuras").mkdir(exist_ok=True); fig.savefig(S / "figuras/fig_diagnostico_brecha.png", dpi=150); plt.close(fig)
(S / "RESULTADOS_BRECHA.md").write_text("\n".join(MD)); print("\n".join(MD))
