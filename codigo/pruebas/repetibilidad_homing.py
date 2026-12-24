"""Artículo 1 · Paso 0.4: repetibilidad del homing (N veces) con encoders y cámara.

Por cada homing (el primero es el de abrir la sesión, los demás son `rehoming` sobre la misma conexión):
  1. homing → cuentas justo antes de fijar el cero (cuánto «faltaba» a cada encoder cuando el final de carrera conmutó);
  2. marcador de la cámara en la pose de homing (si se ve; mediana de --cuadros cuadros);
  3. aproximación a (0, 0, z) con los encoders recién puestos a cero, espera --reposo s, y marcador de la cámara + FK + cuentas.
Lo que importa para el artículo es (3): si el cero del homing cambia, el mismo punto mandado queda en otro lugar físico.
Salida (--salida): homing.csv, meta.json, resultado.json. Con --puerto sim se prueba el flujo (la cámara es real).
Uso: python3 repetibilidad_homing.py --salida DIR [--n 10] [--z -350] [--reposo 8] [--puerto /dev/delta_stm32|sim]
"""
import argparse
import csv
import json
from datetime import datetime, timezone
from pathlib import Path
import re
import sys
import time

import numpy as np

CODIGO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(CODIGO / "interfaz_articulo1"), str(CODIGO), str(CODIGO / "PRUEBAS_CONTORLADORES")]
import vision as V  # noqa: E402
from robot import SesionRobot  # noqa: E402

RAIZ = CODIGO.parent
MODELO = RAIZ / "00_base_comun/calibracion_camara/xy/modelo_xy.json"


def marcador(cam, n, timeout=8.0):
    xs, ys, t, fin = [], [], 0., time.time() + timeout
    while len(xs) < n and time.time() < fin:
        f, t = cam.esperar_cuadro_nuevo(t, .5)
        if f is None:
            continue
        d = V.detectar(f, exigir_cuadrado=True)
        if d:
            xs.append(d["x"])
            ys.append(d["y"])
    if len(xs) < max(5, n // 2):
        return None
    return float(np.median(xs)), float(np.median(ys)), float(np.std(xs)), float(np.std(ys)), len(xs)


def H_en_z(z):
    m = json.loads(MODELO.read_text())
    zs = np.array(m["z_tcp_fk"], float)
    Hs = [np.array(m["H_px_a_mm_fk"][f"{k:g}"]) for k in zs]
    j = int(np.clip(np.searchsorted(zs, z) - 1, 0, len(zs) - 2))
    u = (z - zs[j]) / (zs[j + 1] - zs[j])
    return (1 - u) * Hs[j] + u * Hs[j + 1]


def a_mm(H, u, v):
    p = H @ np.array([u, v, 1.0])
    return p[:2] / p[2]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--puerto", default="/dev/delta_stm32")
    ap.add_argument("--salida", required=True)
    ap.add_argument("--n", type=int, default=10)
    ap.add_argument("--z", type=float, default=-350.0)
    ap.add_argument("--reposo", type=float, default=8.0)
    ap.add_argument("--cuadros", type=int, default=30)
    a = ap.parse_args()
    salida = Path(a.salida).resolve()
    salida.mkdir(parents=True, exist_ok=True)
    H = H_en_z(a.z)
    cam = V.Camara()
    cam.abrir()
    cam.exposicion(True)
    ses = SesionRobot(a.puerto, salida / "_banco")
    ses.igualar_limites_lazo_abierto(True)
    filas, fallos = [], []
    cab = ("n", "ok", "intentos", "dur_homing_s", "c1_antes", "c2_antes", "c3_antes", "home_u_px", "home_v_px",
           "u_px", "v_px", "su_px", "sv_px", "x_cam_mm", "y_cam_mm", "fk_x_mm", "fk_y_mm", "fk_z_mm", "c1", "c2", "c3", "error")
    meta = dict(creado_utc=datetime.now(timezone.utc).isoformat(), n=a.n, z=a.z, reposo_s=a.reposo, fallos=fallos)
    try:
        for i in range(a.n):
            t0, intentos, err, antes = time.time(), 1, "", None
            if i == 0:
                try:
                    ses.abrir()
                    m = re.search(r"\[(-?\d+),\s*(-?\d+),\s*(-?\d+)\]", ses.hw.cero_info or "")
                    antes = [int(x) for x in m.groups()] if m else None
                except Exception as e:
                    err = f"{type(e).__name__}: {e}"
                    raise
            else:
                info, antes, err = ses.rehoming()
                if info is None:
                    fallos.append((i + 1, err))
                    print(f"  homing {i + 1} falló ({err}); se reintenta", flush=True)
                    intentos, (info, antes, err) = 2, ses.rehoming()
                    if info is None:
                        fallos.append((i + 1, err))
                        raise RuntimeError(f"El homing falló dos veces seguidas en {i + 1}: {err}")
                    err = ""
            dur = time.time() - t0
            time.sleep(1.5)
            mh = marcador(cam, a.cuadros, 4.0)
            ses.ir_a([0, 0, a.z])
            time.sleep(a.reposo)
            mk = marcador(cam, a.cuadros)
            p, c = ses.posicion_fk(20)
            if mk:
                xm = a_mm(H, mk[0], mk[1])
            else:
                xm = (np.nan, np.nan)
            filas.append((i + 1, 1, intentos, round(dur, 2), *(antes or ["", "", ""]), *(mh[:2] if mh else ("", "")),
                          *(mk[:4] if mk else ("", "", "", "")), *np.round(xm, 4), *np.round(p, 3), *c.astype(int), err))
            print(f"[{i + 1}/{a.n}] homing {dur:.1f} s, antes del cero {antes}, marcador en z={a.z:g}: "
                  f"{None if not mk else tuple(round(x, 2) for x in mk[:2])} px; FK {np.round(p, 2).tolist()}", flush=True)
            with (salida / "homing.csv").open("w", newline="") as f:
                w = csv.writer(f)
                w.writerow(cab)
                w.writerows(filas)
    finally:
        meta["terminado_utc"] = datetime.now(timezone.utc).isoformat()
        (salida / "meta.json").write_text(json.dumps(meta, indent=1))
        cam.cerrar()
        try:
            ses.cerrar()
        except Exception:
            pass
    d = {k: np.array([f[j] for f in filas if f[j] != "" and not (isinstance(f[j], float) and np.isnan(f[j]))], float)
         for j, k in enumerate(cab) if k in ("c1_antes", "c2_antes", "c3_antes", "x_cam_mm", "y_cam_mm", "fk_x_mm", "fk_y_mm", "fk_z_mm", "c1", "c2", "c3", "u_px", "v_px", "dur_homing_s")}
    res = dict(n=len(filas), intentos_extra=int(sum(f[2] - 1 for f in filas)), fallos=fallos)
    for k, v in d.items():
        if len(v):
            res[k] = dict(media=round(float(v.mean()), 4), std=round(float(v.std(ddof=1)) if len(v) > 1 else 0., 4),
                          rango=round(float(v.max() - v.min()), 4), min=round(float(v.min()), 4), max=round(float(v.max()), 4))
    if len(d["x_cam_mm"]) > 1:
        dx, dy = d["x_cam_mm"] - d["x_cam_mm"].mean(), d["y_cam_mm"] - d["y_cam_mm"].mean()
        res["cam_rms_2d_mm"] = round(float(np.sqrt((dx ** 2 + dy ** 2).mean())), 4)
        res["cam_max_2d_mm"] = round(float(np.hypot(dx, dy).max()), 4)
    (salida / "resultado.json").write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
