"""Ejecuta figuras (cuadrado, círculo, hexágono de 100 mm) en lazo cerrado y en lazo abierto, graba el marcador con la cámara y
compara, con el modelo de calibración XY: cámara vs referencia, cámara vs encoders (FK) y distancia geométrica a la curva.
Uso: OPENBLAS_NUM_THREADS=1 python3 verificar_trayectorias_camara.py --salida DIR [--z -350] [--vel 60] [--modos pd_pi cinematica]"""
import argparse
import csv
import json
import math
from pathlib import Path
import sys
import time

import numpy as np

CODIGO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CODIGO / "interfaz_articulo1"))
from robot import SesionRobot  # noqa: E402
import comparador as C  # noqa: E402
import vision as V  # noqa: E402
from plano_camara import ModeloXY  # noqa: E402


def distancia_a_curva(p, curva):
    """Distancia de cada punto de p (N,2) a la polilínea densa `curva` (M,2)."""
    d = np.linalg.norm(p[:, None, :] - curva[None, :, :], axis=2)
    return d.min(axis=1)


def analizar(carpeta, res, t, x, y, det, modelo, z):
    t0, dur = res["inicio_referencia_unix_s"], res["trayectoria"]["duracion_s"]
    w = det & (t >= t0) & (t <= t0 + dur)
    out = dict(cuadros_en_recorrido=int(((t >= t0) & (t <= t0 + dur)).sum()), detectados=int(w.sum()))
    if w.sum() < 10:
        return out
    mm = modelo.px_a_robot(x[w], y[w], z)
    tc = t[w] - t0
    with open(carpeta / "referencia.csv") as f:
        ref = np.array([[float(r["t_s"]), float(r["x_mm"]), float(r["y_mm"])] for r in csv.DictReader(f)])
    seg = np.loadtxt(carpeta / "seguimiento.csv", delimiter=",", skiprows=1)
    best = None
    for lag in np.arange(-.4, .401, .01):
        e_ref = mm - np.c_[np.interp(tc - lag, ref[:, 0], ref[:, 1]), np.interp(tc - lag, ref[:, 0], ref[:, 2])]
        r = float(np.sqrt((e_ref ** 2).sum(1).mean()))
        if best is None or r < best[0]:
            best = (r, lag)
    lag = best[1]
    e_ref = mm - np.c_[np.interp(tc - lag, ref[:, 0], ref[:, 1]), np.interp(tc - lag, ref[:, 0], ref[:, 2])]
    e_enc = mm - np.c_[np.interp(tc - lag, seg[:, 0], seg[:, 4]), np.interp(tc - lag, seg[:, 0], seg[:, 5])]
    d_geo = distancia_a_curva(mm, ref[:, 1:3])
    d_geo_enc = distancia_a_curva(seg[:, 4:6], ref[:, 1:3])
    rms = lambda e: round(float(np.sqrt((np.atleast_2d(e) ** 2).sum(-1).mean())) if np.ndim(e) > 1 else float(np.sqrt((e ** 2).mean())), 3)
    out.update(desfase_camara_s=round(float(lag), 2),
               camara_vs_referencia_rms_mm=rms(e_ref), camara_vs_referencia_max_mm=round(float(np.linalg.norm(e_ref, axis=1).max()), 3),
               camara_vs_encoders_rms_mm=rms(e_enc), camara_vs_encoders_max_mm=round(float(np.linalg.norm(e_enc, axis=1).max()), 3),
               camara_a_la_curva_rms_mm=rms(d_geo), camara_a_la_curva_max_mm=round(float(d_geo.max()), 3),
               encoders_a_la_curva_rms_mm=rms(d_geo_enc), encoders_a_la_curva_max_mm=round(float(d_geo_enc.max()), 3))
    np.savetxt(carpeta / "marcador_mm.csv", np.c_[tc, mm], delimiter=",", header="t_s,x_mm,y_mm", comments="")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--puerto", default="/dev/delta_stm32")
    ap.add_argument("--salida", required=True)
    ap.add_argument("--z", type=float, default=-350.)
    ap.add_argument("--vel", type=float, default=60.)
    ap.add_argument("--tamano", type=float, default=100.)
    ap.add_argument("--figuras", nargs="+", default=["cuadrado", "circulo", "hexagono"])
    ap.add_argument("--modos", nargs="+", default=["pd_pi", "cinematica"])
    ap.add_argument("--modelo", default=None)
    ap.add_argument("--solo-validar", action="store_true")
    a = ap.parse_args()
    salida = Path(a.salida)
    salida.mkdir(parents=True, exist_ok=True)
    modelo = ModeloXY(a.modelo) if a.modelo else ModeloXY()
    ses = SesionRobot(a.puerto, salida)
    ses.igualar_limites_lazo_abierto(True)
    plan = []
    from trayectoria import Trayectoria
    for fig in a.figuras:
        for modo in a.modos:
            tr = Trayectoria(dict(figura=fig, velocidad=a.vel, tamano=a.tamano, x=0, y=0, z=a.z))
            ses.validar(tr, modo)
            plan.append((fig, modo, tr))
    print(f"{len(plan)} pasadas validadas por el banco", flush=True)
    if a.solo_validar:
        ses.cerrar()
        return
    cam = V.Camara()
    cam.abrir()
    time.sleep(2)
    resumen = []
    try:
        ses.abrir()
        for k, (fig, modo, tr) in enumerate(plan):
            ident = f"{k + 1:02d}_{fig}_{modo}_{a.vel:g}mms"
            C.UMBRAL_SEGUIMIENTO = 100. if modo == "cinematica" else 40.
            avi, tcsv = salida / f"{ident}.avi", salida / f"{ident}_cuadros.csv"
            print(f"[{k + 1}/{len(plan)}] {fig} {modo} ({tr.duracion:.1f} s)", flush=True)
            cam.grabar(avi)
            try:
                carpeta, res = ses.ejecutar(tr, modo, ident, ident, salida)
            finally:
                cam.detener_grabacion(tcsv)
            fila = dict(figura=fig, modo=modo, estado=res.get("estado"), error=res.get("error"))
            if res.get("estado") == "completo":
                t, x, y, det = V.seguir_video(avi, tcsv)
                fila.update(analizar(carpeta, res, t, x, y, det, modelo, a.z))
            avi.unlink(missing_ok=True)
            resumen.append(fila)
            print("   ", json.dumps(fila), flush=True)
            if res.get("estado") != "completo":
                break
    finally:
        (salida / "resumen_verificacion.json").write_text(json.dumps(resumen, indent=1))
        cam.cerrar()
        try:
            ses.ir_a((0, 0, a.z))
        except Exception as e:
            print("AVISO al volver al centro:", e)
        ses.cerrar()


if __name__ == "__main__":
    main()
