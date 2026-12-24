"""Artículo 2 · respuesta en frecuencia de cada motor en lazo abierto (senos escalonados, un motor a la vez), en (0,0,-350).
Velocidad pico de pasos constante; la amplitud del encoder a cada frecuencia se ajusta por mínimos cuadrados.
Vigila el desfase pasos-encoder (M2) y al final hace un homing más para ver las cuentas en los finales de carrera.
Uso: python3 vibracion_art2.py --salida DIR [--puerto sim --sin-camara]"""
import argparse
import csv
import json
import re
from pathlib import Path
import time

import numpy as np

import identificar_art2 as A2          # aproximación en lazo abierto y exposición fija
import identificar_motor as I

DT = 0.005
V_PICO = 2500.0                        # pasos/s
FRECUENCIAS = [2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 28, 32, 36, 40, 45]

ap = argparse.ArgumentParser()
ap.add_argument("--salida", required=True)
ap.add_argument("--puerto", default="/dev/delta_stm32")
ap.add_argument("--sin-camara", action="store_true")
a = ap.parse_args()
salida = Path(a.salida).resolve()
salida.mkdir(parents=True, exist_ok=True)
cam = None
if not a.sin_camara:
    cam = I.V.Camara()
    cam.abrir()
    cam.exposicion(False)
ses = I.SesionRobot(a.puerto, salida / "_banco")
ses.igualar_limites_lazo_abierto(True)
info = dict(v_pico=V_PICO, dt=DT, control=[])
filas = []
try:
    info["homing_inicial"] = ses.abrir()["cero"]
    ses.hw.configurar_encoders(ventana=3000, parar=False)
    ses.ir_a([0, 0, -350])
    time.sleep(4)
    b = I.Banco(ses, cam, None if cam is None else I.H_en_z(-350), salida)
    base = b.cuentas()

    def control(etapa):
        ses.aproximar(ses.hw, base)
        b.sincronizar()
        time.sleep(2)
        c, p, m = b.cuentas(), b.pasos(), b.marca(20)
        d = dict(etapa=etapa, cuentas=c.tolist(), desfase=(c - b.cpp * p).round(1).tolist(), camara_mm=[m[2], m[3]])
        info["control"].append(d)
        print(f"control {etapa}: desfase {d['desfase']}  cámara ({m[2]:+.2f}, {m[3]:+.2f}) mm", flush=True)

    control("inicio")
    with open(salida / "muestras.csv", "w", newline="") as fm:
        wm = csv.writer(fm)
        wm.writerow(("motor", "f_hz", "t_s", "c", "e"))
        for k in range(3):
            for f in FRECUENCIAS:
                A = V_PICO / (2 * np.pi * f)
                n_cic = int(max(12, round(2.0 * f)))
                n = int(round(n_cic / f / DT))
                p0 = b.pasos()
                antes = b.cuentas() - b.cpp * p0
                reg, t0 = [], time.perf_counter()
                for i in range(1, n + 1):
                    o = p0.copy()
                    if i < n:
                        rampa = min(1.0, i * DT * f / 2, (n - i) * DT * f / 2)     # entra y sale en 2 ciclos
                        o[k] += A * rampa * np.sin(2 * np.pi * f * i * DT)
                    b.segmento(o, int(DT * 1000))
                    q = ses.hw.encoders()
                    reg.append((time.perf_counter() - t0, q["c"][k], q["e"][k]))
                b.esperar_fin()
                time.sleep(0.6)
                despues = b.cuentas() - b.cpp * b.pasos()
                t, c, e = np.array(reg).T
                for x, y, z in zip(t, c, e):
                    wm.writerow((k + 1, f, round(x, 4), y, z))
                s = (t > 3 / f) & (t < t[-1] - 3 / f)
                M = np.c_[np.sin(2 * np.pi * f * t[s]), np.cos(2 * np.pi * f * t[s]), np.ones(s.sum())]
                co = np.linalg.lstsq(M, c[s], rcond=None)[0]
                amp = float(np.hypot(*co[:2]))
                interp = np.sinc(f * DT) ** 2                                      # atenuación de la interpolación lineal
                gan = amp / (A * b.cpp * interp)
                salto = float(despues[k] - antes[k])
                filas.append((k + 1, f, round(A, 1), round(amp, 2), round(gan, 3), round(salto, 1), round(float(despues[1]), 1)))
                print(f"M{k + 1} {f:2d} Hz  ganancia {gan:5.2f}  cambio de desfase {salto:+.1f} cuentas", flush=True)
                if np.abs(despues - antes).max() > 150:
                    raise RuntimeError("El desfase pasos-encoder cambió más de 150 cuentas: se detiene.")
            control(f"tras M{k + 1}")
    info["homing_final_info"], info["cuentas_en_finales_antes"], info["homing_final_error"] = ses.rehoming()
    print("homing final, cuentas en los finales antes de fijar el cero:", info["cuentas_en_finales_antes"], info["homing_final_error"] or "", flush=True)
finally:
    with open(salida / "respuesta.csv", "w", newline="") as fr:
        w = csv.writer(fr)
        w.writerow(("motor", "f_hz", "amp_pasos", "amp_cuentas", "ganancia", "cambio_desfase", "desfase_m2"))
        w.writerows(filas)
    (salida / "vibracion.json").write_text(json.dumps(info, indent=1, default=str))
    if cam is not None:
        cam.cerrar()
    try:
        ses.hw.parar()
        ses.hw.habilitar(False)
        ses.cerrar()
    except Exception as e:
        print("AVISO al cerrar:", e)
