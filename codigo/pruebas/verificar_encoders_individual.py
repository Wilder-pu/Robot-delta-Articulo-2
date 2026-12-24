"""Mueve UN motor a la vez (pasos pequeños, con el driver habilitado) y compara las cuentas de los tres encoders.
Esperado: el motor movido cuenta pasos*8000/25000 y los otros dos no cambian. Uso: python3 verificar_encoders_individual.py [--pasos 1000]"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "interfaz_articulo1"))
from robot import SesionRobot  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--puerto", default="/dev/delta_stm32")
    ap.add_argument("--pasos", type=int, default=1000)
    ap.add_argument("--reps", type=int, default=2)
    ap.add_argument("--salida", required=True)
    a = ap.parse_args()
    salida = Path(a.salida)
    salida.mkdir(parents=True, exist_ok=True)
    ses = SesionRobot(a.puerto, salida / "_banco")
    res = []
    try:
        ses.abrir()
        hw, comp = ses.hw, ses.comp
        hw.estado()
        s = lambda u: u ** 3 * (10 + u * (-15 + 6 * u))
        enc = lambda: np.median([hw.encoders()["c"] for _ in range(7)], axis=0)
        for m in range(3):
            for r in range(a.reps):
                for sentido, (p0, p1) in (("bajar", (0., -float(a.pasos))), ("subir", (-float(a.pasos), 0.))):
                    c0 = enc()
                    for j in range(1, 121):
                        comp._comprobar_paro()
                        v = np.zeros(3)
                        v[m] = p0 + (p1 - p0) * s(j / 120)
                        hw.mover_pasos(v, 20)
                    comp._esperar(1.5)
                    dc = enc() - c0
                    esperado = (p1 - p0) * 8000 / 25000
                    fila = dict(motor=m + 1, rep=r + 1, sentido=sentido, dc=dc.round(1).tolist(), esperado=round(esperado, 1))
                    res.append(fila)
                    print(f"M{m + 1} {sentido}: Δcuentas {dc.round(1).tolist()}  (esperado en M{m + 1}: {esperado:.0f})", flush=True)
    finally:
        (salida / "resultado.json").write_text(json.dumps(res, indent=1))
        ses.cerrar()


if __name__ == "__main__":
    main()
