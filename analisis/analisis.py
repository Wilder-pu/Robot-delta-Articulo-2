"""Análisis del experimento del artículo 2. Sirve con datos parciales o completos (no mueve el robot).
Uso: python3 analisis/analisis.py        -> analisis/salida/{corridas.csv, RESULTADOS.md, *.png}"""
import csv, json, glob
from pathlib import Path
import numpy as np, pandas as pd
from scipy import stats
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt

RAIZ = Path(__file__).resolve().parent.parent
EXP = RAIZ / "01_controladores/experimento_final"
OUT = RAIZ / "analisis/salida"; OUT.mkdir(exist_ok=True)
MODOS = {"cerrado": ("PD/PI", "#257de0", "o"), "mpc_sin_imu": ("MPC + PD/PI", "#f47230", "s"), "mpc_imu": ("MPC + PD/PI + IMU", "#00b894", "^")}

def vib(a, dur, lo_f, hi_f):                          # mismo cálculo que resultados.vibracion, con banda variable
    lo, hi = max(0, a[0, 0]), min(dur, a[-1, 0])
    t = np.arange(lo, hi, .01)
    x = np.column_stack([np.interp(t, a[:, 0], a[:, i]) for i in (1, 2, 3)])
    w = np.hanning(len(t)); E = np.fft.rfft((x - x.mean(0)) * w[:, None], axis=0); f = np.fft.rfftfreq(len(t), .01)
    E[(f < lo_f) | (f > hi_f)] = 0
    return float(np.sqrt(np.sum(np.fft.irfft(E, n=len(t), axis=0) ** 2) / np.sum(w ** 2)))

filas = []
for s in (1, 2):
    for r in csv.DictReader(open(RAIZ / f"protocolo/plan_experimento_s{s}.csv")):
        d = EXP / f"sesion_{s}" / r["id"]
        if not (d / "metricas.json").exists(): continue
        res = json.load(open(d / "resumen.json")); m = json.load(open(d / "metricas.json"))
        if res["estado"] != "completo": continue
        dur = res["trayectoria"]["duracion_s"]
        imu = np.array([[float(v) for v in list(l.values())[:4]] for l in csv.DictReader(open(d / "imu.csv")) if l["t_s"]])
        v435 = vib(imu, dur, 4, 35)
        assert abs(v435 - res["vibracion"]["rms_4_35_m_s2"]) < 1e-6, r["id"]
        filas.append(dict(id=r["id"], sesion=s, replica=int(r["replica"]), modo=r["modo"], figura=r["figura"], v=int(r["v_mm_s"]),
                          error_mm=m["seguimiento_temporal_fk_mm"]["rms"], contorno_mm=m["contorno_fk_mm"]["rms"],
                          contorno_camara_mm=m["contorno_camara_mm"]["rms"], vib_8_45=vib(imu, dur, 8, 45), vib_4_35=v435,
                          mpc_max_ms=res.get("mpc_computo_ms", {}).get("max", np.nan)))
D = pd.DataFrame(filas); D.to_csv(OUT / "corridas.csv", index=False)

MET = [("error_mm", "Error temporal RMS (mm)"), ("contorno_mm", "Error de contorno, encoders (mm)"),
       ("contorno_camara_mm", "Error de contorno, cámara (mm)"), ("vib_8_45", "Vibración 8-45 Hz (m/s²)"), ("vib_4_35", "Vibración 4-35 Hz (m/s²)")]
# Comparación pareada: se promedian las réplicas en cada celda figura × velocidad (16 celdas) y se compara celda a celda.
C = D.groupby(["figura", "v", "modo"])[[k for k, _ in MET]].mean()
PARES = [("mpc_sin_imu", "cerrado"), ("mpc_imu", "cerrado"), ("mpc_imu", "mpc_sin_imu")]
rng = np.random.default_rng(1); comp = []
for k, nombre in MET:
    W = C[k].unstack("modo")
    for a, b in PARES:
        d = (W[a] - W[b]).dropna().values
        boot = rng.choice(d, (20000, len(d))).mean(1)
        comp.append(dict(met=nombre, par=f"{MODOS[a][0]} − {MODOS[b][0]}", n=len(d), dif=d.mean(), lo=np.percentile(boot, 2.5),
                         hi=np.percentile(boot, 97.5), rel=100 * d.mean() / W[b].mean(), p=stats.wilcoxon(d).pvalue))
orden = np.argsort([c["p"] for c in comp]); acum = 0                      # corrección de Holm sobre las 15 comparaciones
for i, j in enumerate(orden):
    acum = max(acum, min(1, (len(comp) - i) * comp[j]["p"])); comp[j]["holm"] = acum

def grafica(k, etiqueta, archivo):
    plt.figure(figsize=(6.4, 4), dpi=150)
    for modo, (n, color, marca) in MODOS.items():
        g = D[D.modo == modo].groupby("v")[k].mean()
        plt.plot(g.index, g.values, color=color, marker=marca, lw=2, ms=7, label=n)
    ax = plt.gca(); ax.spines[["top", "right"]].set_visible(False); ax.grid(axis="y", color="#e5e5e5"); ax.set_ylim(0)
    ax.set_xticks(sorted(D.v.unique())); plt.xlabel("Velocidad (mm/s)"); plt.ylabel(etiqueta); plt.legend(frameon=False)
    plt.tight_layout(); plt.savefig(OUT / archivo); plt.close()

grafica("error_mm", MET[0][1], "error_vs_velocidad.png"); grafica("contorno_mm", MET[1][1], "contorno_vs_velocidad.png")
grafica("vib_8_45", MET[3][1], "vibracion_vs_velocidad.png")

def tabla(g, k, f="{:.3f}"):
    return "| " + " | ".join(f.format(g.loc[m, k]) for m in MODOS) + " |"
cab = "| " + " | ".join(n for n, *_ in MODOS.values()) + " |"
L = [f"# Resultados del experimento ({'PARCIALES' if len(D) < 384 else 'completos'}: {len(D)} de 384 corridas)", "",
     "Generado por `analisis/analisis.py`. " + ("Son provisionales: el plan de 384 corridas no cambia según lo que se vea aquí." if len(D) < 384 else ""), "",
     "## Medias por condición", "", "| Métrica " + cab, "|---" * 4 + "|"]
M = D.groupby("modo")[[k for k, _ in MET]].mean()
L += [f"| {n} " + tabla(M, k) for k, n in MET]
for k, n in (MET[0], MET[3]):
    G = D.groupby(["v", "modo"])[k].mean()
    L += ["", f"## {n} por velocidad", "", "| mm/s " + cab, "|---" * 4 + "|"] + [f"| {v} " + tabla(G.loc[v], slice(None)) if False else
          f"| {v} | " + " | ".join(f"{G.loc[(v, m)]:.3f}" for m in MODOS) + " |" for v in sorted(D.v.unique())]
L += ["", "## Comparaciones pareadas", "",
      "Unidad: celda figura × velocidad (réplicas promediadas). Diferencia media con IC 95 % por bootstrap; Wilcoxon de rangos con signo, corrección de Holm.", "",
      "| Métrica | Comparación | n | Diferencia [IC 95 %] | % | p (Holm) |", "|---|---|---|---|---|---|"]
L += [f"| {c['met']} | {c['par']} | {c['n']} | {c['dif']:+.3f} [{c['lo']:+.3f}, {c['hi']:+.3f}] | {c['rel']:+.0f} | {c['holm']:.2g} |" for c in comp]
x = D.dropna(subset=["mpc_max_ms"])
L += ["", "## Cómputo del MPC", "", f"Corridas con MPC: {len(x)}. Con algún ciclo > 20 ms: {(x.mpc_max_ms > 20).sum()}. Máximo observado: {x.mpc_max_ms.max():.1f} ms.", "",
      "![error](error_vs_velocidad.png)", "![contorno](contorno_vs_velocidad.png)", "![vibración](vibracion_vs_velocidad.png)", ""]
(OUT / "RESULTADOS.md").write_text("\n".join(L), encoding="utf-8")
print("\n".join(L))
