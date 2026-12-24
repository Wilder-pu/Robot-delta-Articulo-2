"""Ajusta consigna del MPC -> encoders: e[k+1] = a·e[k] + (1−a)·c[k−D], a partir de los mpc.csv de unas corridas.
Uso: python3 identificar_lazo_mpc.py CARPETA_SESION  -> 00_base_comun/controlador_art2/lazo_mpc.json"""
import csv, json, sys
from pathlib import Path
import numpy as np

datos = []
for f in sorted(Path(sys.argv[1]).glob("*/mpc.csv")):
    q = list(csv.DictReader(open(f)))
    datos.append((np.array([[float(r[f"cmd_{k}_mm"]) for k in "xyz"] for r in q]), np.array([[float(r[f"enc_{k}_mm"]) for k in "xyz"] for r in q])))
if not datos:
    sys.exit("no hay mpc.csv")
res = []
for D in range(0, 6):
    X = np.concatenate([(e[D:-1] - c[:len(c) - D - 1]).ravel() for c, e in datos])      # e[k] - c[k-D]
    Y = np.concatenate([(e[D + 1:] - c[:len(c) - D - 1]).ravel() for c, e in datos])    # e[k+1] - c[k-D]
    a = float(X @ Y / (X @ X))
    res.append((float(np.sqrt(np.mean((Y - a * X) ** 2))), D, a))
rms, D, a = min(r for r in res if 0 <= r[2] < 1)       # a fuera de [0, 1) no es un retardo de primer orden
out = dict(D=D - 1, D_ajuste=D, a=round(a, 4), tau_i=round(float(-0.02 / np.log(np.clip(a, 1e-3, 0.999))), 4), rms_mm=round(rms, 4),
           todos=[dict(D=d, a=round(x, 3), rms_mm=round(r, 4)) for r, d, x in res], datos=str(sys.argv[1]))
(Path(__file__).resolve().parents[2] / "00_base_comun/controlador_art2/lazo_mpc.json").write_text(json.dumps(out, indent=1))
print(json.dumps(out))
