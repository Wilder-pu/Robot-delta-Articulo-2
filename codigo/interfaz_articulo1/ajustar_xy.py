"""Ajusta, para cada altura de la calibración XY, una homografía píxeles del marcador -> (x, y) mm de la FK de los encoders.
Descarta los puntos cuyo marcador tuvo más de 2 px de desviación entre cuadros (detección dudosa).
Uso: ~/.local/share/delta-analisis/venv/bin/python -I ajustar_xy.py DIR_con_puntos.csv   -> escribe modelo_xy.json en la carpeta xy/"""
import csv
import json
from pathlib import Path
import sys

import cv2
import numpy as np

MAX_DESV_PX = 2.0


def ajustar(ruta, max_desv=None):
    max_desv = MAX_DESV_PX if max_desv is None else max_desv
    with open(ruta) as f:
        filas = [r for r in csv.DictReader(f) if r["u_px"] != ""]
    g = lambda k: np.array([float(r[k]) for r in filas])
    X, Y, Z, U, V, su, sv = g("x_fk"), g("y_fk"), g("z_cmd"), g("u_px"), g("v_px"), g("su_px"), g("sv_px")
    buenos = (su < max_desv) & (sv < max_desv)
    alturas, resumen = {}, {}
    for z in sorted(set(Z)):
        m = (Z == z) & buenos
        H, _ = cv2.findHomography(np.c_[U[m], V[m]], np.c_[X[m], Y[m]], 0)
        p = cv2.perspectiveTransform(np.c_[U[m], V[m]].reshape(-1, 1, 2), H).reshape(-1, 2)
        e = np.linalg.norm(p - np.c_[X[m], Y[m]], axis=1)
        alturas[f"{z:g}"] = (H / H[2, 2]).tolist()
        resumen[f"{z:g}"] = dict(puntos=int(m.sum()), descartados=int(((Z == z) & ~buenos).sum()),
                                 rms_mm=float(np.sqrt((e ** 2).mean())), max_mm=float(e.max()))
    return dict(tipo="homografia_por_altura", z_tcp_fk=[float(k) for k in alturas], H_px_a_mm_fk=alturas, ajuste=resumen,
                nota="px del marcador -> x,y de la FK (mm) con el TCP a la altura z_tcp indicada. Entre alturas se interpola cada elemento de H.")


if __name__ == "__main__":
    ruta = Path(sys.argv[1])
    ruta = ruta / "puntos.csv" if ruta.is_dir() else ruta
    out = ajustar(ruta, float(sys.argv[2]) if len(sys.argv) > 2 else None)     # 2.º argumento opcional: desviación máx. entre cuadros [px]
    print(json.dumps(out["ajuste"], indent=1))
    (ruta.parent.parent / "modelo_xy.json").write_text(json.dumps(out, indent=1))
    (ruta.parent / "modelo_xy.json").write_text(json.dumps(out, indent=1))
