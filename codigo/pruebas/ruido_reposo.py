"""Artículo 1 · Paso 0.6: ruido en reposo de la cámara (marcador quieto) y de los encoders, a la vez, con los drivers sujetando.

Secuencia: homing → aproximación a (0, 0, z) (por defecto z = −350, el plano de las figuras) → reposo de unos segundos →
`--repeticiones` registros de `--segundos` cada uno. Cada registro guarda:
  camara.csv    t_unix_s, u_px, v_px, radio_px (detector del cuadrado de 10 mm, exigir_cuadrado=True; vacío si no lo ve)
  encoders.csv  t_unix_s, c1, c2, c3, e1, e2, e3 (Q lo más rápido que da el puerto)
  meta.json     fps real de la cámara, tasa de muestreo de los encoders, exposición, posición FK, etc.
Con --sin-robot solo graba la cámara (el efector donde esté): sirve para probar el montaje sin mover nada.
Uso: python3 ruido_reposo.py --salida DIR [--segundos 30] [--repeticiones 3] [--z -350] [--puerto /dev/delta_stm32|sim]
Análisis: analizar_ruido_reposo.py DIR
"""
import argparse
import csv
import json
from datetime import datetime, timezone
from pathlib import Path
import sys
import threading
import time

import numpy as np

CODIGO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(CODIGO / "interfaz_articulo1"), str(CODIGO), str(CODIGO / "PRUEBAS_CONTORLADORES")]
import vision as V  # noqa: E402


def registrar(cam, hw, segundos, ruta):
    ruta.mkdir(parents=True, exist_ok=True)
    fin = threading.Event()
    filas_enc, filas_cam = [], []

    def hilo_enc():
        while not fin.is_set():
            q = hw.encoders()
            filas_enc.append((time.time(), *q["c"], *q["e"]))

    th = None
    if hw is not None:
        th = threading.Thread(target=hilo_enc, daemon=True)
        th.start()
    t, t0, n_malos = 0., time.time(), 0
    while time.time() - t0 < segundos:
        f, t = cam.esperar_cuadro_nuevo(t, .5)
        if f is None:
            continue
        d = V.detectar(f, exigir_cuadrado=True)
        filas_cam.append((t, d["x"], d["y"], d["radio"]) if d else (t, "", "", ""))
        # guarda hasta 6 cuadros donde falla la detección o el marcador salta >3 px (para ver la causa)
        salto = d is not None and len(filas_cam) > 20 and filas_cam[-2][1] != "" and abs(d["y"] - filas_cam[-2][2]) > 3
        if (d is None or salto) and n_malos < 6:
            V.cv2.imwrite(str(ruta / f"cuadro_{'sin_deteccion' if d is None else 'salto'}_{n_malos}.jpg"), f)
            n_malos += 1
    fin.set()
    if th:
        th.join(2)
    with (ruta / "camara.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(("t_unix_s", "u_px", "v_px", "radio_px"))
        w.writerows(filas_cam)
    if filas_enc:
        with (ruta / "encoders.csv").open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(("t_unix_s", "c1", "c2", "c3", "e1", "e2", "e3"))
            w.writerows(filas_enc)
    return len(filas_cam), len(filas_enc)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--puerto", default="/dev/delta_stm32")
    ap.add_argument("--salida", required=True)
    ap.add_argument("--segundos", type=float, default=30.0)
    ap.add_argument("--repeticiones", type=int, default=3)
    ap.add_argument("--z", type=float, default=-350.0)
    ap.add_argument("--reposo", type=float, default=5.0, help="espera tras llegar, antes de registrar")
    ap.add_argument("--sin-robot", action="store_true")
    a = ap.parse_args()
    salida = Path(a.salida).resolve()
    salida.mkdir(parents=True, exist_ok=True)
    cam = V.Camara()
    info_cam = cam.abrir()
    cam.exposicion(True)
    ses = hw = None
    meta = dict(creado_utc=datetime.now(timezone.utc).isoformat(), camara=info_cam, segundos=a.segundos, z_cmd=a.z,
                sin_robot=a.sin_robot, repeticiones=[])
    try:
        if not a.sin_robot:
            from robot import SesionRobot  # noqa: E402
            ses = SesionRobot(a.puerto, salida / "_banco")
            ses.igualar_limites_lazo_abierto(True)
            ses.abrir()
            hw = ses.hw
            print("Homing hecho; yendo a (0, 0, %g)" % a.z, flush=True)
            p, c = ses.ir_a([0, 0, a.z])
            meta["fk_mm"], meta["cuentas_inicio"] = np.round(p, 3).tolist(), c.tolist()
            print("En posición: FK", np.round(p, 2), flush=True)
        time.sleep(a.reposo)
        for i in range(a.repeticiones):
            t0 = time.time()
            nc, ne = registrar(cam, hw, a.segundos, salida / f"rep_{i + 1}")
            dt = time.time() - t0
            meta["repeticiones"].append(dict(n=i + 1, cuadros=nc, fps=round(nc / dt, 2), muestras_enc=ne, hz_enc=round(ne / dt, 1) if ne else None))
            print(meta["repeticiones"][-1], flush=True)
            (salida / "meta.json").write_text(json.dumps(meta, indent=1))
            time.sleep(2)
    finally:
        (salida / "meta.json").write_text(json.dumps(meta, indent=1))
        cam.cerrar()
        if ses is not None:
            try:
                ses.cerrar()
            except Exception:
                pass


if __name__ == "__main__":
    main()
