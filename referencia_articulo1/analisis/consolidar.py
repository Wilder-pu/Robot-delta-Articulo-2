#!/usr/bin/env python3
"""Reúne metricas.json + corrida.json de las 512 corridas de la Fase 3 en analisis/salida/corridas.csv."""
import json, pathlib, pandas as pd
RAIZ = pathlib.Path(__file__).resolve().parents[1]
BASE = RAIZ / "01_figuras_abierto_vs_cerrado"
filas = []
for ses in ("sesion_1", "sesion_2"):
    for d in sorted((BASE / ses).glob("S?_*")):
        mj, cj = d / "metricas.json", d / "corrida.json"
        if not (mj.exists() and cj.exists()):
            continue
        m, c = json.loads(mj.read_text()), json.loads(cj.read_text())
        f = {k: c.get(k) for k in ("id", "sesion", "orden", "modo", "figura", "v_mm_s", "replica", "estado", "excluida", "motivo_exclusion", "creado_utc")}
        for k in ("contorno_fk_mm", "seguimiento_temporal_fk_mm", "contorno_camara_mm"):
            for s in ("rms", "p95", "max"):
                f[f"{k}_{s}"] = m.get(k, {}).get(s)
        e = m.get("error_seguimiento_stm32", {})
        for i in range(3):
            f[f"e_max_M{i+1}"] = (e.get("e_max_abs_cuentas") or [None]*3)[i]
            f[f"var_M{i+1}"] = (e.get("variacion_en_corrida_cuentas") or [None]*3)[i]
        for k in ("deteccion_fraccion", "huecos_camara_en_movimiento", "error_camara_vs_fk_alineado_mm_rms", "brecha_contorno_rms_mm"):
            f[k] = m.get(k)
        filas.append(f)
df = pd.DataFrame(filas)
for k in ("sesion", "orden", "v_mm_s", "replica"):
    df[k] = pd.to_numeric(df[k])
out = RAIZ / "analisis" / "salida"; out.mkdir(exist_ok=True)
df.to_csv(out / "corridas.csv", index=False)
print(len(df), "corridas;", df.estado.value_counts().to_dict(), "excluidas:", int(df.excluida.astype(bool).sum()))
