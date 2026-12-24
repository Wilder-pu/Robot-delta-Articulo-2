#!/usr/bin/env python3
"""Estadística y figuras de la Fase 4 (pruebas 02, 03 y 04) y figuras 1, 2 y 8 de la Fase 3.
Salida: analisis/salida/RESULTADOS_FASE4.md, tablas CSV y analisis/salida/figuras/fig*.png"""
import json, glob, pathlib, numpy as np, pandas as pd, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
from scipy import stats
RAIZ = pathlib.Path(__file__).resolve().parents[1]; S = RAIZ / "analisis" / "salida"; F = S / "figuras"; F.mkdir(parents=True, exist_ok=True)
COL = {"abierto": "#c0392b", "cerrado": "#1f6fb2"}; rng = np.random.default_rng(20261221)
MD = []
def md(s=""): MD.append(s)
def tabla(df): return df.to_markdown(index=False, floatfmt=".3g")
def boot_ic(x, f=np.mean, n=4000):
    x = np.asarray(x, float); x = x[np.isfinite(x)]
    if len(x) < 2: return (np.nan, np.nan)
    b = [f(rng.choice(x, len(x))) for _ in range(n)]; return tuple(np.percentile(b, [2.5, 97.5]))
def mw(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float); a, b = a[np.isfinite(a)], b[np.isfinite(b)]
    u, p = stats.mannwhitneyu(a, b, alternative="two-sided"); return u, p, 1 - 2 * u / (len(a) * len(b))   # r de rangos biserial (>0: a < b... ver texto)

def cargar(base, patron):
    f = []
    for d in sorted(glob.glob(str(RAIZ / base / patron))):
        d = pathlib.Path(d); c = json.loads((d / "corrida.json").read_text()) if (d / "corrida.json").exists() else {}
        if c.get("estado") != "completo": continue
        a = json.loads((d / "analisis_fase4.json").read_text()); f.append((d, c, a))
    return f

# ============ 02: 20 vueltas ============
md("# Resultados de la Fase 4 y figuras adicionales (generado por fase4_estadistica.py)\n")
md("## Prueba 02 — 20 vueltas seguidas (círculo R50)\n")
R2 = cargar("02_pasos_perdidos_y_deriva/sesion_1", "P02_*"); filas = []; curvas = {}
for d, c, a in R2:
    V = pd.read_csv(d / "vueltas.csv"); m, v = c["modo"], int(float(c["v_mm_s"]))
    filas.append(dict(id=d.name, modo=m, v=v, deriva_M1=a["deriva_e1_cuentas_por_vuelta"], deriva_M2=a["deriva_e2_cuentas_por_vuelta"], deriva_M3=a["deriva_e3_cuentas_por_vuelta"],
                      e2_final=a["e2_cuentas_vuelta20"], desp_cam_mm=float(np.hypot(a["desplazamiento_total_cam_x_mm"], a["desplazamiento_total_cam_y_mm"])),
                      desp_fk_mm=float(np.hypot(a["desplazamiento_total_fk_x_mm"], a["desplazamiento_total_fk_y_mm"])), deteccion=a["deteccion_fraccion"]))
    curvas.setdefault((m, v), []).append(V)
T2 = pd.DataFrame(filas); T2.to_csv(S / "fase4_02_por_corrida.csv", index=False)
res = []
for m in ("abierto", "cerrado"):
    g = T2[T2.modo == m]
    res.append(dict(modo=m, n=len(g), deriva_M2_media=g.deriva_M2.mean(), deriva_M2_IC95=f"[{boot_ic(g.deriva_M2)[0]:.2f}, {boot_ic(g.deriva_M2)[1]:.2f}]",
                    desp_FK_mm=g.desp_fk_mm.mean(), desp_cam_mm=g.desp_cam_mm.mean(), desp_cam_IC95=f"[{boot_ic(g.desp_cam_mm)[0]:.2f}, {boot_ic(g.desp_cam_mm)[1]:.2f}]"))
md(tabla(pd.DataFrame(res))); md()
for col, nom in (("deriva_M2", "deriva del M2 (cuentas/vuelta)"), ("desp_cam_mm", "desplazamiento de la cámara en 20 vueltas (mm)"), ("desp_fk_mm", "desplazamiento por encoders en 20 vueltas (mm)")):
    u, p, r = mw(T2[T2.modo == "abierto"][col], T2[T2.modo == "cerrado"][col]); md(f"- Mann–Whitney abierto vs cerrado, {nom}: U = {u:.0f}, p = {p:.3g} (n = 6 + 6; r biserial = {r:+.2f}).")
for m in ("abierto", "cerrado"):
    g = T2[T2.modo == m]; u, p, _ = mw(g[g.v == 300].deriva_M2, g[g.v == 450].deriva_M2); md(f"- Efecto de la velocidad (300 vs 450 mm/s), deriva del M2 en {m}: p = {p:.3g} (n = 3 + 3).")
md("\nCon n = 3 por celda el contraste mínimo posible de Mann–Whitney es p = 0,10 (dos colas): las comparaciones entre velocidades son solo descriptivas.\n")
fig, ax = plt.subplots(2, 3, figsize=(12, 6.4), sharex=True)
for j, k in enumerate(("e1", "e2", "e3")):
    for (m, v), L in curvas.items():
        A = np.array([x[k].values for x in L]); mu = A.mean(0); B = A - A[:, :1]; mb = B.mean(0)   # fila 2: respecto de la vuelta 0 (pasos perdidos acumulados)
        ax[0, j].plot(L[0].vuelta, mu, color=COL[m], ls="-" if v == 300 else "--", label=f"{m} {v} mm/s"); ax[0, j].fill_between(L[0].vuelta, A.min(0), A.max(0), color=COL[m], alpha=.12)
        ax[1, j].plot(L[0].vuelta, mb, color=COL[m], ls="-" if v == 300 else "--"); ax[1, j].fill_between(L[0].vuelta, B.min(0), B.max(0), color=COL[m], alpha=.12)
    ax[0, j].set_title(f"Motor {j+1}"); ax[1, j].set_xlabel("vuelta"); ax[0, j].grid(alpha=.3); ax[1, j].grid(alpha=.3)
ax[0, 0].set_ylabel("error pasos–encoder (cuentas)"); ax[1, 0].set_ylabel("pasos perdidos acumulados\n(respecto de la vuelta 0, cuentas)"); ax[0, 0].legend(fontsize=7)
fig.tight_layout(); fig.savefig(F / "fig_02_pasos_perdidos_vs_vueltas.png", dpi=150); plt.close(fig)

# ============ 03: estrés de velocidad ============
md("\n## Prueba 03 — estrés de velocidad (círculo R50, 5 vueltas)\n")
R3 = cargar("03_estres_velocidad/sesion_1", "P03_*"); filas = []
for d, c, a in R3:
    e = a["e_max_abs_cuentas"]; filas.append(dict(id=d.name, modo=c["modo"], v=int(float(c["v_mm_s"])), replica=int(c["replica"]), emax=max(e), emax_M1=e[0], emax_M2=e[1], emax_M3=e[2],
        deriva_M2=a["deriva_e2_cuentas_por_vuelta"], deteccion=a["deteccion_fraccion"], desp_cam_mm=float(np.hypot(a["desplazamiento_total_cam_x_mm"], a["desplazamiento_total_cam_y_mm"])) if "desplazamiento_total_cam_x_mm" in a else np.nan))
T3 = pd.DataFrame(filas); T3.to_csv(S / "fase4_03_por_corrida.csv", index=False)
g = T3.groupby(["modo", "v"]).agg(n=("emax", "size"), emax_media=("emax", "mean"), emax_max=("emax", "max"), M2_max=("emax_M2", "max"), deteccion_min=("deteccion", "min")).reset_index()
md(tabla(g)); md()
for m in ("abierto", "cerrado"):
    x = T3[T3.modo == m]; rho, p = stats.spearmanr(x.v, x.emax); lr = stats.linregress(x.v, x.emax)
    ci = stats.t.ppf(.975, len(x) - 2) * lr.stderr
    md(f"- {m}: Spearman error máximo vs velocidad ρ = {rho:+.2f} (p = {p:.3g}); pendiente de la recta = {lr.slope*100:+.2f} ± {ci*100:.2f} cuentas por cada 100 mm/s (IC95; n = {len(x)}).")
u, p, r = mw(T3[T3.modo == "abierto"].emax, T3[T3.modo == "cerrado"].emax); md(f"- Error máximo, abierto vs cerrado: Mann–Whitney p = {p:.3g}; medianas {T3[T3.modo=='abierto'].emax.median():.0f} vs {T3[T3.modo=='cerrado'].emax.median():.0f} cuentas.")
md(f"- Ninguna de las {len(T3)} corridas superó el umbral de 200 cuentas (máximo {T3.emax.max():.0f}): **no se alcanzó el límite de pérdida de pasos hasta 900 mm/s (13 800 pasos/s)**. Seis corridas a 950 mm/s no se ejecutaron (referencia fuera del margen del controlador).")
fig, ax = plt.subplots(1, 2, figsize=(10, 3.8))
for m in ("abierto", "cerrado"):
    x = T3[T3.modo == m]; ax[0].scatter(x.v + (8 if m == "cerrado" else -8), x.emax, s=14, color=COL[m], alpha=.7, label=m)
    mm = x.groupby("v").emax.mean(); ax[0].plot(mm.index, mm.values, color=COL[m])
    dm = x.groupby("v").deteccion.mean(); ax[1].plot(dm.index, dm.values * 100, "o-", color=COL[m], label=m)
ax[0].axhline(200, color="k", ls=":", lw=1); ax[0].text(505, 190, "umbral de seguridad 200", fontsize=7, va="top")
ax[0].set_xlabel("velocidad (mm/s)"); ax[0].set_ylabel("error pasos–encoder máximo (cuentas)"); ax[0].set_ylim(0, 215); ax[0].legend(); ax[0].grid(alpha=.3)
ax[1].set_xlabel("velocidad (mm/s)"); ax[1].set_ylabel("cuadros con el marcador detectado (%)"); ax[1].grid(alpha=.3); ax[1].legend()
fig.tight_layout(); fig.savefig(F / "fig_03_estres_velocidad.png", dpi=150); plt.close(fig)

# ============ 04: ISO 9283 ============
md("\n## Prueba 04 — ISO 9283 punto a punto (5 puntos × 30 llegadas)\n")
filas = []
for d, c, a in cargar("04_iso9283_punto_a_punto/sesion_1", "P04_*"):
    L = pd.read_csv(d / "llegadas.csv"); L["modo"], L["v"], L["bloque"], L["id"] = c["modo"], float(c["v_mm_s"]), int(c["bloque"]), d.name; filas.append(L)
D = pd.concat(filas, ignore_index=True)
D["err_fk"] = np.linalg.norm(D[["fk_x_mm", "fk_y_mm", "fk_z_mm"]].values - D[["cmd_x_mm", "cmd_y_mm", "cmd_z_mm"]].values, axis=1)
D["err_cam"] = np.linalg.norm(D[["cam_x_mm", "cam_y_mm"]].values - D[["cmd_x_mm", "cmd_y_mm"]].values, axis=1)
out = []
for (m, v, p), g in D.groupby(["modo", "v", "punto"]):
    cmd = g[["cmd_x_mm", "cmd_y_mm", "cmd_z_mm"]].iloc[0].values
    for fuente, cols, cm in (("encoders", ["fk_x_mm", "fk_y_mm", "fk_z_mm"], cmd), ("cámara", ["cam_x_mm", "cam_y_mm"], cmd[:2])):
        P = g[cols].values; P = P[np.isfinite(P).all(1)]
        def ap_rp(Q):
            b = Q.mean(0); l = np.linalg.norm(Q - b, axis=1); return np.linalg.norm(b - cm), l.mean() + 3 * l.std(ddof=1)
        ap, rp = ap_rp(P); idx = [rng.integers(0, len(P), len(P)) for _ in range(2000)]; bs = np.array([ap_rp(P[i]) for i in idx])
        out.append(dict(modo=m, v=int(v), punto=int(p), fuente=fuente, n=len(P), AP=ap, AP_lo=np.percentile(bs[:, 0], 2.5), AP_hi=np.percentile(bs[:, 0], 97.5), RP=rp, RP_lo=np.percentile(bs[:, 1], 2.5), RP_hi=np.percentile(bs[:, 1], 97.5)))
I = pd.DataFrame(out); I.to_csv(S / "fase4_iso9283_ic.csv", index=False)
resumen = I.groupby(["fuente", "modo"]).agg(AP_media=("AP", "mean"), AP_min=("AP", "min"), AP_max=("AP", "max"), RP_media=("RP", "mean"), RP_min=("RP", "min"), RP_max=("RP", "max")).reset_index()
md("AP y RP (mm) promediados sobre 5 puntos × 2 velocidades (IC95 por remuestreo de las llegadas en `fase4_iso9283_ic.csv`):\n"); md(tabla(resumen)); md()
for fuente, col in (("encoders", "err_fk"), ("cámara", "err_cam")):
    a, b = D[D.modo == "abierto"][col].dropna(), D[D.modo == "cerrado"][col].dropna(); u, p, r = mw(a, b)
    md(f"- Error de llegada por {fuente}, abierto vs cerrado: medianas {a.median():.2f} vs {b.median():.2f} mm; Mann–Whitney p = {p:.3g} (n = {len(a)} + {len(b)} llegadas; las llegadas no son independientes del todo, por bloque).")
for m in ("abierto", "cerrado"):
    for fuente, col in (("encoders", "err_fk"), ("cámara", "err_cam")):
        a, b = D[(D.modo == m) & (D.v == 100)][col].dropna(), D[(D.modo == m) & (D.v == 300)][col].dropna(); md(f"- Efecto de la velocidad (100 vs 300 mm/s), {m}, {fuente}: medianas {a.median():.2f} vs {b.median():.2f} mm, p = {mw(a, b)[1]:.3g}.")
fig, ax = plt.subplots(2, 5, figsize=(14, 5.6), sharex="row", sharey="row")
for j in range(5):
    for m in ("abierto", "cerrado"):
        g = D[(D.modo == m) & (D.punto == j + 1)]; dx = g.cam_x_mm - g.cmd_x_mm; dy = g.cam_y_mm - g.cmd_y_mm
        ax[0, j].scatter(dx, dy, s=8, color=COL[m], alpha=.5, label=m); ax[0, j].scatter(dx.mean(), dy.mean(), marker="x", color="k", s=30)
        dxf = g.fk_x_mm - g.cmd_x_mm; dyf = g.fk_y_mm - g.cmd_y_mm; ax[1, j].scatter(dxf, dyf, s=8, color=COL[m], alpha=.5)
    for r_ in (0, 1): ax[r_, j].axhline(0, color="gray", lw=.5); ax[r_, j].axvline(0, color="gray", lw=.5); ax[r_, j].set_aspect("equal"); ax[r_, j].grid(alpha=.3)
    ax[0, j].set_title(f"P{j+1}"); ax[1, j].set_xlabel("Δx (mm)")
ax[0, 0].set_ylabel("cámara: Δy (mm)"); ax[1, 0].set_ylabel("encoders: Δy (mm)"); ax[0, 0].legend(fontsize=7)
fig.suptitle("Llegadas respecto al punto mandado (× = baricentro: AP es su distancia al origen; RP, la dispersión)", fontsize=9); fig.tight_layout(); fig.savefig(F / "fig6_iso9283_nubes.png", dpi=150); plt.close(fig)
fig, ax = plt.subplots(1, 2, figsize=(9, 3.6))
for k, (col, nom) in enumerate((("AP", "Exactitud AP (mm)"), ("RP", "Repetibilidad RP (mm)"))):
    for s, (m, fuente) in enumerate([(m, f) for m in ("abierto", "cerrado") for f in ("encoders", "cámara")]):
        x = I[(I.modo == m) & (I.fuente == fuente)].groupby("punto")[col].mean()
        ax[k].bar(np.arange(1, 6) + (s - 1.5) * .2, x.values, .2, color=COL[m], alpha=1 if fuente == "cámara" else .45, label=f"{m}, {fuente}")
    ax[k].set_xlabel("punto"); ax[k].set_ylabel(nom); ax[k].grid(alpha=.3, axis="y")
ax[0].legend(fontsize=7); fig.tight_layout(); fig.savefig(F / "fig6b_iso9283_AP_RP.png", dpi=150); plt.close(fig)

# ============ Fase 3: figuras 1, 2 y 8 ============
md("\n## Fase 3 — figuras adicionales\n")
C3 = pd.read_csv(S / "corridas.csv"); C3 = C3[(C3.estado == "completo") & (~C3.excluida.astype(bool))]
LAG = 0.173
def serie(idc):
    s = idc[0] + "ESION"; sesion = "sesion_1" if idc.startswith("S1") else "sesion_2"; d = RAIZ / "01_figuras_abierto_vs_cerrado" / sesion / idc
    sg = pd.read_csv(d / "seguimiento.csv"); cam = pd.read_csv(d / "camara.csv"); ep = json.loads((d / "resumen.json").read_text())["inicio_referencia_unix_s"]
    tc = cam.t_unix_s.values - ep - 0; ok = np.isfinite(cam.x_mm.values)
    tt = sg.t_s.values; cx = np.interp(tt + LAG, tc[ok], cam.x_mm.values[ok], left=np.nan, right=np.nan); cy = np.interp(tt + LAG, tc[ok], cam.y_mm.values[ok], left=np.nan, right=np.nan)
    m = np.isfinite(cx) & (tt > 0.3); off = (np.nanmedian(cx[m] - sg.enc_x_mm.values[m]), np.nanmedian(cy[m] - sg.enc_y_mm.values[m]))   # traslación cámara–robot (se resta, como en el análisis)
    return sg, cx - off[0], cy - off[1]
figs = ["circulo_R50", "cuadrado_100", "hexagono_100", "estrella_R50"]; nombres = {f: f for f in C3.figura.unique()}
fa = sorted(C3.figura.unique()); fig, ax = plt.subplots(2, len(fa), figsize=(3.3 * len(fa), 6.6)); fig2, ax2 = plt.subplots(2, len(fa), figsize=(3.6 * len(fa), 5.4), sharey="row")
for j, fg in enumerate(fa):
    for i, v in enumerate((100, 450)):
        sub = C3[(C3.figura == fg) & (C3.v_mm_s == v)]
        for m in ("abierto", "cerrado"):
            r = sub[(sub.modo == m)].sort_values("id").iloc[0]; sg, cx, cy = serie(r["id"])
            if m == "abierto": ax[i, j].plot(sg.ref_x_mm, sg.ref_y_mm, "k-", lw=1, label="referencia")
            ax[i, j].plot(cx, cy, color=COL[m], lw=.9, alpha=.85, label=f"cámara, {m}")
            ex = np.hypot(sg.enc_x_mm - sg.ref_x_mm, sg.enc_y_mm - sg.ref_y_mm); ec = np.hypot(cx - sg.ref_x_mm, cy - sg.ref_y_mm)
            ax2[i, j].plot(sg.t_s, ec, color=COL[m], lw=.8, label=f"cámara, {m}"); ax2[i, j].plot(sg.t_s, ex, color=COL[m], lw=.8, ls=":", label=f"encoders, {m}")
        ax[i, j].set_aspect("equal"); ax[i, j].set_title(f"{fg}, {v} mm/s", fontsize=8); ax[i, j].grid(alpha=.3); ax2[i, j].set_title(f"{fg}, {v} mm/s", fontsize=8); ax2[i, j].grid(alpha=.3)
ax[0, 0].legend(fontsize=6); ax2[0, 0].legend(fontsize=6); ax2[1, 0].set_xlabel("t (s)"); ax2[0, 0].set_ylabel("distancia a la referencia en el mismo instante (mm)"); ax2[1, 0].set_ylabel("(mm)")
fig.suptitle("Trayectorias: referencia y cámara (trasladada por la verificación XY), una corrida por celda", fontsize=9); fig.tight_layout(); fig.savefig(F / "fig1_trayectorias_superpuestas.png", dpi=140); plt.close(fig)
fig2.tight_layout(); fig2.savefig(F / "fig2_error_vs_tiempo.png", dpi=140); plt.close(fig2)
# fig 8: presupuesto de error
B = C3.groupby(["modo", "v_mm_s"]).agg(fk=("contorno_fk_mm_rms", "mean"), brecha=("brecha_contorno_rms_mm", "mean"), cam=("contorno_camara_mm_rms", "mean"), cam_vs_fk=("error_camara_vs_fk_alineado_mm_rms", "mean")).reset_index()
B.to_csv(S / "fase3_presupuesto_error.csv", index=False)
fig, ax = plt.subplots(1, 2, figsize=(10, 3.8), sharey=True)
for k, m in enumerate(("abierto", "cerrado")):
    x = B[B.modo == m]; ax[k].bar(x.v_mm_s, x.fk, 40, color="#7f8c8d", label="visto por encoders (contorno)")
    ax[k].bar(x.v_mm_s, np.clip(x.cam - x.fk, 0, None), 40, bottom=x.fk, color=COL[m], label="no visto por encoders (cámara − encoders)")
    ax[k].plot(x.v_mm_s, x.cam, "k.-", lw=.8, label="error total por cámara"); ax[k].axhline(0.016, color="g", ls=":", lw=1)
    ax[k].set_title(m); ax[k].set_xlabel("velocidad (mm/s)"); ax[k].grid(alpha=.3, axis="y")
ax[0].set_ylabel("error de contorno RMS (mm)"); ax[0].legend(fontsize=7); fig.tight_layout(); fig.savefig(F / "fig8_presupuesto_error.png", dpi=150); plt.close(fig)
md("Presupuesto de error del contorno (media por modo y velocidad, mm RMS; ruido en reposo de la cámara 0,016 mm):\n"); md(tabla(B.round(3))); md()
md("Figuras: `fig1_trayectorias_superpuestas.png`, `fig2_error_vs_tiempo.png`, `fig6_iso9283_nubes.png`, `fig6b_iso9283_AP_RP.png`, `fig8_presupuesto_error.png`, `fig_02_pasos_perdidos_vs_vueltas.png`, `fig_03_estres_velocidad.png`.")
(S / "RESULTADOS_FASE4.md").write_text("\n".join(MD)); print("\n".join(MD))
