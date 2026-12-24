"""Calibración XY de la cámara con el robot: el marcador del efector recorre una rejilla en varias alturas y en cada punto se
registra la posición por FK de los encoders y la del marcador en píxeles (mediana de varios cuadros).

Una sola conexión (un homing); aproximación en lazo cerrado a cada punto, parada y captura.
Uso: OPENBLAS_NUM_THREADS=1 python3 calibracion_xy.py --puerto /dev/delta_stm32 --salida DIR [--alturas -350 -300 -400] [--solo-validar]
"""
import argparse
import csv
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "interfaz_articulo1"))
from robot import SesionRobot  # noqa: E402
import vision as V  # noqa: E402


def rejilla(n=5, paso=40.0):
    h = (np.arange(n) - (n - 1) / 2) * paso
    pts = []
    for i, y in enumerate(h):
        xs = h if i % 2 == 0 else h[::-1]          # recorrido en serpiente: tramos cortos
        pts += [(x, y) for x in xs]
    return pts


def capturar(cam, n=12):
    xs, ys, rs = [], [], []
    ultimo = 0.
    for _ in range(n):
        f, t = cam.esperar_cuadro_nuevo(ultimo, 1.0)
        if f is None:
            continue
        ultimo = t
        d = V.detectar(f, exigir_cuadrado=True)
        if d:
            xs.append(d["x"]); ys.append(d["y"]); rs.append(d["radio"])
    if len(xs) < n * 2 // 3:
        return None
    return dict(u=float(np.median(xs)), v=float(np.median(ys)), su=float(np.std(xs)), sv=float(np.std(ys)),
                n=len(xs), radio=float(np.median(rs)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--puerto", default="/dev/delta_stm32")
    ap.add_argument("--salida", required=True)
    ap.add_argument("--alturas", type=float, nargs="+", default=[-350., -300., -400.], help="z del TCP (FK, mm)")
    ap.add_argument("--n", type=int, default=5)
    ap.add_argument("--paso", type=float, default=40.)
    ap.add_argument("--solo-validar", action="store_true")
    a = ap.parse_args()
    salida = Path(a.salida)
    salida.mkdir(parents=True, exist_ok=True)
    puntos = [(x, y, z) for z in a.alturas for x, y in rejilla(a.n, a.paso)]
    ses = SesionRobot(a.puerto, salida / "_banco")
    # validar todos los puntos antes de mover
    mal = []
    for p in puntos:
        try:
            c = ses.cuentas_de(p)
            if c is None or not np.all(np.isfinite(c)):
                mal.append(p)
        except Exception:
            mal.append(p)
    print(f"{len(puntos)} puntos; sin solución cinemática: {mal}")
    if mal or a.solo_validar:
        ses.cerrar()
        return
    cam = V.Camara()
    cam.abrir()
    cam.exposicion(False, 60)          # exposición fija de 6 ms, igual que en las corridas
    time.sleep(2)
    filas, t_ini = [], time.time()
    try:
        ses.abrir()
        for k, (x, y, z) in enumerate(puntos):
            fk, _c = ses.ir_a((x, y, z))
            time.sleep(.6)
            fk, _c = ses.posicion_fk()
            m = capturar(cam)
            if m is None:
                print(f"[{k + 1}/{len(puntos)}] ({x:.0f},{y:.0f},{z:.0f}): marcador NO detectado", flush=True)
                filas.append((x, y, z, *fk, *([""] * 6)))
                continue
            filas.append((x, y, z, *np.round(fk, 3), m["u"], m["v"], m["su"], m["sv"], m["n"], m["radio"]))
            print(f"[{k + 1}/{len(puntos)}] cmd ({x:.0f},{y:.0f},{z:.0f}) FK ({fk[0]:.2f},{fk[1]:.2f},{fk[2]:.2f}) px ({m['u']:.1f},{m['v']:.1f}) "
                  f"±({m['su']:.2f},{m['sv']:.2f})", flush=True)
            if (x, y) == (0.0, 0.0) or k % 25 == 12:
                f, _ = cam.ultimo()
                if f is not None:
                    V.cv2.imwrite(str(salida / f"punto_{k + 1:03d}.jpg"), f)
    finally:
        with (salida / "puntos.csv").open("w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(("x_cmd", "y_cmd", "z_cmd", "x_fk", "y_fk", "z_fk", "u_px", "v_px", "su_px", "sv_px", "n_det", "radio_px"))
            w.writerows(filas)
        (salida / "meta.json").write_text(json.dumps(dict(
            creado_utc=datetime.now(timezone.utc).isoformat(), alturas_tcp=a.alturas, n=a.n, paso_mm=a.paso,
            duracion_s=round(time.time() - t_ini, 1), puntos=len(filas)), indent=1))
        cam.cerrar()
        try:
            ses.ir_a((0, 0, a.alturas[0]))
        except Exception as e:
            print("AVISO al volver al centro:", e)
        try:
            ses.hw.habilitar(False)
        except Exception as e:
            print("AVISO:", e)
        ses.cerrar()


if __name__ == "__main__":
    main()
