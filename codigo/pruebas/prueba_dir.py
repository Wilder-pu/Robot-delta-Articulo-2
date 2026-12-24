"""¿Se pierden/ganan pulsos en el cambio de sentido? Mismo vaivén (40 pasos a 2000 pasos/s) en dos condiciones:
  lejos : extremos en pasos enteros -> el primer pulso sale ~250 µs después de cambiar DIR
  pegado: extremos en x+29/64 y y+35/64 -> el primer pulso sale en el mismo tick que DIR (6 µs de espera del firmware)
Se mide el desfase c - 0.32·pos en reposo (pos = pulsos emitidos según el firmware). Uso: --salida DIR [--puerto sim]"""
import argparse
import csv
from pathlib import Path
import time

import numpy as np

import identificar_art2 as A2          # aproximación en lazo abierto
import identificar_motor as I

ap = argparse.ArgumentParser()
ap.add_argument("--salida", required=True)
ap.add_argument("--puerto", default="/dev/delta_stm32")
ap.add_argument("--n", type=int, default=200)
ap.add_argument("--barrido", action="store_true", help="primer pulso en el tick 1..6 tras cambiar DIR")
a = ap.parse_args()
salida = Path(a.salida).resolve()
salida.mkdir(parents=True, exist_ok=True)
ses = I.SesionRobot(a.puerto, salida / "_banco")
ses.igualar_limites_lazo_abierto(True)
filas = []
try:
    ses.abrir()
    hw = ses.hw
    hw.configurar_encoders(ventana=3000, parar=False)
    ses.ir_a([0, 0, -350])
    time.sleep(3)
    b = I.Banco(ses, None, None, salida)

    def desfase():
        time.sleep(0.8)
        hw.estado()
        return b.cuentas() - b.cpp * hw.pos

    for k in range(3):
        conds = (("lejos", 0.0, 40.0), ("pegado", 29 / 64, 40 + 35 / 64), ("lejos2", 0.0, 40.0))
        if a.barrido:      # a 0,1 pasos/tick, el primer pulso sale en el tick n si el extremo queda a (n-0,5)/10 del umbral
            conds = tuple((f"tick{n}", q / 64, 40 + (64 - q) / 64) for n, q in ((1, 29), (2, 22), (3, 16), (4, 10)))
        for cond, lo, hi in conds:
            b.sincronizar()
            p0 = hw.pos.astype(float)
            bajo, alto = p0.copy(), p0.copy()
            bajo[k] += lo
            alto[k] += hi
            b.segmento(bajo, 20)
            b.esperar_fin()
            d0 = desfase()
            for _ in range(a.n):
                b.segmento(alto, 20)
                b.segmento(bajo, 20)
            b.esperar_fin(tmax=60)
            d = desfase() - d0
            filas.append((k + 1, cond, a.n, round(float(d[k]), 1)))
            print(f"M{k + 1} {cond:7s} {a.n} vaivenes: cambio de desfase {d[k]:+.1f} cuentas", flush=True)
            ses.aproximar(hw, ses.cuentas_de([0, 0, -350]))
finally:
    with open(salida / "prueba_dir.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(("motor", "condicion", "vaivenes", "cambio_desfase_cuentas"))
        w.writerows(filas)
    try:
        ses.hw.parar()
        ses.hw.habilitar(False)
        ses.cerrar()
    except Exception as e:
        print("AVISO al cerrar:", e)
