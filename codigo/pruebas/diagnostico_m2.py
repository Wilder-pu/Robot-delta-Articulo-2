"""¿El corrimiento pasos-encoder de M2 es movimiento real o conteo del encoder?
Se va a la misma postura SEGÚN LOS ENCODERS antes y después de escalones rápidos y se mira el marcador con la cámara.
M1 va primero como control. Uso: python3 diagnostico_m2.py --salida DIR"""
import argparse
import json
from pathlib import Path
import time

import numpy as np

import identificar_art2 as A2          # aplica la aproximación en lazo abierto y la exposición fija
import identificar_motor as I

ap = argparse.ArgumentParser()
ap.add_argument("--salida", required=True)
ap.add_argument("--puerto", default="/dev/delta_stm32")
a = ap.parse_args()
salida = Path(a.salida).resolve()
salida.mkdir(parents=True, exist_ok=True)
cam = I.V.Camara()
cam.abrir()
cam.exposicion(False)
ses = I.SesionRobot(a.puerto, salida / "_banco")
ses.igualar_limites_lazo_abierto(True)
filas = []
try:
    ses.abrir()
    ses.hw.configurar_encoders(ventana=3000, parar=False)
    ses.ir_a([0, 0, -350])
    time.sleep(4)
    b = I.Banco(ses, cam, I.H_en_z(-350), salida)
    base = b.cuentas()

    def medir(etapa):
        ses.aproximar(ses.hw, base)          # misma postura según los encoders
        b.sincronizar()
        time.sleep(2.0)
        c, p = b.cuentas(), b.pasos()
        m = b.marca(20)
        fila = dict(etapa=etapa, cuentas=c.tolist(), pasos=p.tolist(), desfase=(c - b.cpp * p).round(1).tolist(), camara_mm=[m[2], m[3]])
        filas.append(fila)
        print(f"{etapa:14s} cuentas {c.astype(int).tolist()}  desfase c-0.32p {fila['desfase']}  cámara ({m[2]:+.2f}, {m[3]:+.2f}) mm", flush=True)

    medir("inicio")
    for n in (1, 2):
        d = salida / f"escalones_{n}"
        d.mkdir(exist_ok=True)
        b.salida = d
        b.escalones([500, 1000, 2000, 3500, 5000], 400, tol=15)     # la misma secuencia de la identificación
        medir(f"secuencia {n}")
finally:
    (salida / "diagnostico.json").write_text(json.dumps(filas, indent=1))
    cam.cerrar()
    try:
        ses.hw.parar()
        ses.cerrar()
    except Exception:
        pass
