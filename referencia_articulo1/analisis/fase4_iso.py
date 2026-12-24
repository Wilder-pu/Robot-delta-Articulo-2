#!/usr/bin/env python3
"""Prueba 04 (ISO 9283): AP y RP por modo × velocidad × punto, con encoders (FK, 3D) y cámara (XY).
AP = distancia del baricentro de las llegadas al punto mandado; RP = l̄ + 3·S_l (l = distancia de cada llegada al baricentro).
Uso: python3 analisis/fase4_iso.py [carpeta_con_corridas P04_*]  → analisis/salida/fase4_iso9283.csv"""
import sys, json, pathlib, numpy as np, pandas as pd
RAIZ = pathlib.Path(__file__).resolve().parents[1]
base = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else RAIZ / "04_iso9283_punto_a_punto" / "sesion_1"
filas = []
for d in sorted(base.glob("P04_*")):
    c = json.loads((d / "corrida.json").read_text()) if (d / "corrida.json").exists() else {}
    if c.get("estado") != "completo" or not (d / "llegadas.csv").exists(): continue
    L = pd.read_csv(d / "llegadas.csv"); L["modo"], L["v"], L["bloque"] = c["modo"], float(c["v_mm_s"]), int(c["bloque"]); L["id"] = d.name; filas.append(L)
if not filas: sys.exit("sin corridas completas en " + str(base))
D = pd.concat(filas); out = []
def iso(P, cmd):
    P = P[np.isfinite(P).all(1)]
    if len(P) < 5: return np.nan, np.nan, len(P)
    b = P.mean(0); l = np.linalg.norm(P - b, axis=1)
    return float(np.linalg.norm(b - cmd)), float(l.mean() + 3 * l.std(ddof=1)), len(P)
for (m, v, p), g in D.groupby(["modo", "v", "punto"]):
    cmd = g[["cmd_x_mm", "cmd_y_mm", "cmd_z_mm"]].iloc[0].values
    ap_f, rp_f, n = iso(g[["fk_x_mm", "fk_y_mm", "fk_z_mm"]].values, cmd)
    ap_c, rp_c, nc = iso(g[["cam_x_mm", "cam_y_mm"]].values, cmd[:2])
    out.append(dict(modo=m, v_mm_s=v, punto=p, n_fk=n, AP_fk_mm=ap_f, RP_fk_mm=rp_f, n_cam=nc, AP_cam_mm=ap_c, RP_cam_mm=rp_c))
R = pd.DataFrame(out).round(3); (RAIZ / "analisis" / "salida").mkdir(exist_ok=True)
R.to_csv(RAIZ / "analisis" / "salida" / "fase4_iso9283.csv", index=False); print(R.to_string(index=False))
