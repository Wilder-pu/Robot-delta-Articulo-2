#!/usr/bin/env python3
"""Prueba 02 (20 vueltas): deriva de encoders y de cámara por modo × velocidad. → analisis/salida/fase4_vueltas.csv (+ resumen por modo en pantalla)."""
import json, pathlib, pandas as pd
RAIZ = pathlib.Path(__file__).resolve().parents[1]
filas = []
for d in sorted((RAIZ / "02_pasos_perdidos_y_deriva" / "sesion_1").glob("P02_*")):
    if not d.is_dir() or not (d / "analisis_fase4.json").exists(): continue
    c = json.loads((d / "corrida.json").read_text()); a = json.loads((d / "analisis_fase4.json").read_text())
    filas.append(dict(id=d.name, modo=c["modo"], v_mm_s=c["v_mm_s"], estado=c.get("estado"),
        **{k: a.get(k) for k in ("e1_cuentas_vuelta20", "e2_cuentas_vuelta20", "e3_cuentas_vuelta20", "deriva_e1_cuentas_por_vuelta", "deriva_e2_cuentas_por_vuelta",
        "deriva_e3_cuentas_por_vuelta", "desplazamiento_total_cam_x_mm", "desplazamiento_total_cam_y_mm", "deteccion_fraccion")}))
T = pd.DataFrame(filas); T.to_csv(RAIZ / "analisis/salida/fase4_vueltas.csv", index=False)
T["despl_cam_mm"] = (T.desplazamiento_total_cam_x_mm**2 + T.desplazamiento_total_cam_y_mm**2) ** .5
print(T.groupby(["modo", "v_mm_s"])[["e2_cuentas_vuelta20", "deriva_e2_cuentas_por_vuelta", "despl_cam_mm"]].mean().round(2))
