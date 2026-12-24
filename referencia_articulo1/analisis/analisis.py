#!/usr/bin/env python3
"""Estadística y figuras de la Fase 3 (abierto vs cerrado). Requiere haber corrido consolidar.py."""
import pathlib, numpy as np, pandas as pd, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
from scipy import stats
import statsmodels.formula.api as smf, statsmodels.api as sm
RAIZ = pathlib.Path(__file__).resolve().parents[1]; S = RAIZ / "analisis" / "salida"; F = S / "figuras"; F.mkdir(exist_ok=True, parents=True)
d = pd.read_csv(S / "corridas.csv")
d["v"] = d.v_mm_s
MET = {"contorno_camara_mm_rms": "Error de contorno, cámara (mm RMS)", "contorno_fk_mm_rms": "Error de contorno, encoders/FK (mm RMS)",
       "seguimiento_temporal_fk_mm_rms": "Seguimiento temporal, encoders/FK (mm RMS)"}
COL = {"abierto": "#c0392b", "cerrado": "#1f6fb2"}
out = []

def ic(x):  # IC95 t
    x = np.asarray(x, float); n = len(x)
    return stats.t.ppf(.975, n - 1) * x.std(ddof=1) / np.sqrt(n) if n > 1 else np.nan

# 1. Resumen por modo / velocidad
res = d.groupby(["modo", "v"])[list(MET)].agg(["mean", lambda x: ic(x)]).round(3)
res.columns = [f"{a}_{'media' if b == 'mean' else 'IC95'}" for a, b in res.columns]
res.to_csv(S / "resumen_modo_velocidad.csv")
d.groupby(["modo", "figura"])[list(MET)].mean().round(3).to_csv(S / "resumen_modo_figura.csv")

# 2. ANOVA (tipo II) por métrica, sesión como bloque
for m in MET:
    mod = smf.ols(f"np.log({m}) ~ C(modo)*C(figura)*C(v) + C(sesion)", d).fit()
    an = sm.stats.anova_lm(mod, typ=2); an.to_csv(S / f"anova_log_{m}.csv")
    sw = stats.shapiro(mod.resid); lv = stats.levene(*[g[m].values for _, g in d.groupby("modo")], center="median")
    out.append(f"## {MET[m]}\nANOVA sobre log(métrica); R²={mod.rsquared:.3f}; Shapiro–Wilk de residuos W={sw.statistic:.3f} p={sw.pvalue:.3g}; Brown–Forsythe (modo) p={lv.pvalue:.3g}\n\n" + an.round(4).to_markdown() + "\n")

# 3. Pares abierto-cerrado por celda (figura×v×sesión×réplica) → Wilcoxon
for m in MET:
    p = d.pivot_table(index=["figura", "v", "sesion", "replica"], columns="modo", values=m)
    w = stats.wilcoxon(p.abierto, p.cerrado); dif = p.abierto - p.cerrado; rel = 1 - p.cerrado / p.abierto
    out.append(f"Wilcoxon pareado {m}: n={len(p)} pares, W={w.statistic:.0f}, p={w.pvalue:.3g}; diferencia media abierto−cerrado = {dif.mean():.3f} ± {ic(dif):.3f} mm (IC95); reducción relativa mediana {100*rel.median():.0f} %")
    for v, g in p.groupby(level="v"):
        out.append(f"  v={v}: abierto {g.abierto.mean():.2f} → cerrado {g.cerrado.mean():.2f} mm")
    out.append("")

# 4. Efecto de la sesión y de la temperatura (orden dentro de sesión como sustituto)
for modo, g in d.groupby("modo"):
    t = stats.mannwhitneyu(g[g.sesion == 1].contorno_camara_mm_rms, g[g.sesion == 2].contorno_camara_mm_rms)
    rho = stats.spearmanr(g.orden, g.contorno_fk_mm_rms)
    out.append(f"{modo}: sesión 1 vs 2 (cámara) Mann–Whitney p={t.pvalue:.3g}; Spearman orden vs error FK rho={rho.statistic:.2f} p={rho.pvalue:.3g}")

# 5. Pasos perdidos
for modo, g in d.groupby("modo"):
    out.append(f"\n{modo}: |e| máx (cuentas) por motor: " + ", ".join(f"M{i}={g[f'e_max_M{i}'].max():.0f}" for i in (1, 2, 3)) +
               "; variación en corrida |media| (cuentas): " + ", ".join(f"M{i}={g[f'var_M{i}'].abs().mean():.2f}" for i in (1, 2, 3)))
ab = d[d.modo == "abierto"]
out.append("Abierto, e_max M2 vs velocidad (media): " + ", ".join(f"{v}:{x:.1f}" for v, x in ab.groupby("v").e_max_M2.mean().items()))

# 6. Brecha cámara–encoders vs velocidad (¿efecto de latencia/borrosidad o físico?)
for modo, g in d.groupby("modo"):
    r = smf.ols("contorno_camara_mm_rms ~ contorno_fk_mm_rms + v", g).fit()
    out.append(f"{modo}: cámara ~ FK + v: coef FK={r.params['contorno_fk_mm_rms']:.2f}, coef v={r.params['v']*100:.3f} mm por 100 mm/s (p={r.pvalues['v']:.2g}), R²={r.rsquared:.2f}")
(S / "RESULTADOS.md").write_text("# Resultados Fase 3 (generado por analisis.py)\n\n" + "\n".join(out))

# --- Figuras ---
plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False})
fig, ax = plt.subplots(1, 3, figsize=(13, 3.8))
for a, m in zip(ax, MET):
    for modo, g in d.groupby("modo"):
        s = g.groupby("v")[m].agg(["mean", ic]); a.errorbar(s.index, s["mean"], s["ic"], color=COL[modo], marker="o", capsize=3, label=modo)
    a.set(xlabel="Velocidad (mm/s)", ylabel=MET[m].split(",")[0] + " (mm RMS)", title=MET[m].split("(")[0].strip()); a.grid(alpha=.3)
ax[0].legend(); fig.tight_layout(); fig.savefig(F / "fig3_error_vs_velocidad.png", dpi=200); plt.close(fig)

fig, ax = plt.subplots(2, 2, figsize=(10, 7), sharex=True, sharey=True)
for a, (fg, g0) in zip(ax.flat, d.groupby("figura")):
    for modo, g in g0.groupby("modo"):
        s = g.groupby("v").contorno_camara_mm_rms.agg(["mean", ic]); a.errorbar(s.index, s["mean"], s["ic"], color=COL[modo], marker="o", capsize=3, label=modo)
    a.set_title(fg); a.grid(alpha=.3)
ax[0, 0].legend(); fig.supxlabel("Velocidad (mm/s)"); fig.supylabel("Contorno cámara (mm RMS)"); fig.tight_layout(); fig.savefig(F / "fig3b_por_figura.png", dpi=200); plt.close(fig)

fig, ax = plt.subplots(1, 2, figsize=(10, 4))
for a, m in zip(ax, ["contorno_camara_mm_rms", "contorno_fk_mm_rms"]):
    pos = []; dat = []; cols = []
    for i, (modo, ses) in enumerate([(m_, s_) for m_ in ("abierto", "cerrado") for s_ in (1, 2)]):
        dat.append(d[(d.modo == modo) & (d.sesion == ses)][m]); cols.append(COL[modo])
    bp = a.boxplot(dat, tick_labels=["abierto\nS1", "abierto\nS2", "cerrado\nS1", "cerrado\nS2"], patch_artist=True)
    for b, c in zip(bp["boxes"], cols): b.set_facecolor(c); b.set_alpha(.5)
    a.set_ylabel(MET[m]); a.grid(alpha=.3, axis="y")
fig.tight_layout(); fig.savefig(F / "fig4_cajas_modo_sesion.png", dpi=200); plt.close(fig)

fig, a = plt.subplots(figsize=(5.5, 4))
for modo, g in d.groupby("modo"):
    a.scatter(g.contorno_fk_mm_rms, g.contorno_camara_mm_rms, s=10, alpha=.5, color=COL[modo], label=modo)
a.plot([0, 3], [0, 3], "k--", lw=.8); a.set(xlabel="Contorno encoders/FK (mm RMS)", ylabel="Contorno cámara (mm RMS)"); a.legend(); a.grid(alpha=.3)
fig.tight_layout(); fig.savefig(F / "fig_brecha_camara_encoders.png", dpi=200); plt.close(fig)

fig, a = plt.subplots(figsize=(5.5, 4))
for i in (1, 2, 3):
    s = ab.groupby("v")[f"e_max_M{i}"].mean(); a.plot(s.index, s.values, marker="o", label=f"M{i}")
a.set(xlabel="Velocidad (mm/s)", ylabel="|e| máx pasos−encoder (cuentas)", title="Lazo abierto: discrepancia pasos–encoder"); a.legend(); a.grid(alpha=.3)
fig.tight_layout(); fig.savefig(F / "fig5_discrepancia_abierto.png", dpi=200); plt.close(fig)
print((S / "RESULTADOS.md").read_text())
