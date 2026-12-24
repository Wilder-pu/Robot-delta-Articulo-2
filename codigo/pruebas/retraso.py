"""Retraso del efector (FK) respecto a la referencia en una corrida: desfase que mejor alinea. Uso: retraso.py CARPETA..."""
import json, sys
import numpy as np
for d in sys.argv[1:]:
    s = np.genfromtxt(d + "/seguimiento.csv", delimiter=",", names=True); r = np.genfromtxt(d + "/referencia.csv", delimiter=",", names=True)
    m = (s["t_s"] > 0.2) & (s["t_s"] < r["t_s"][-1] - 0.6); t = s["t_s"][m]
    e = lambda l: np.sqrt(np.mean(sum((np.interp(t - l, r["t_s"], r[f"{x}_mm"]) - s[f"enc_{x}_mm"][m]) ** 2 for x in "xy")))
    ls = np.arange(-0.1, 0.101, 0.002); l = ls[int(np.argmin([e(x) for x in ls]))]
    j = json.load(open(d + "/resumen.json"))
    print(d.rstrip("/").split("/")[-1], j["controlador"], j["estado"], j.get("error") or "", f"retraso {l * 1000:+.0f} ms · seguimiento {e(0):.3f} mm · cómputo {j.get('mpc_computo_ms')}")
