"""Foto del tablero fijo para calibrar un plano a una altura: detecta el MAYOR bloque de esquinas posible,
promedia varios cuadros y guarda homografía px->mm, escala y residuo.
Uso: python3 capturar_plano.py --nombre z_alta [--z-contacto-mm -350.2] [--salida DIR]
"""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "interfaz_articulo1"))
import vision as V  # noqa: E402

cv2 = V.cv2
SALIDA = Path(__file__).resolve().parents[2] / "00_base_comun" / "calibracion_camara" / "planos"
FLAGS = cv2.CALIB_CB_EXHAUSTIVE + cv2.CALIB_CB_ACCURACY


def candidatos(cmax=13, rmax=8):
    """Bloques (columnas, filas) de mayor a menor número de esquinas; el tablero es de 14x9 cuadros."""
    c = [(a, b) for a in range(4, cmax + 1) for b in range(3, rmax + 1)]
    return sorted(c, key=lambda p: (-p[0] * p[1], -min(p)))


ESCALAS = (0.5, 1.0, 0.35)   # con el tablero grande (112 px/cuadro) la detección a resolución completa falla; reducida sí


def buscar(gris, p):
    """Esquinas del bloque p=(columnas, filas) o None. Detecta reducido y refina a resolución completa."""
    for esc in ESCALAS:
        h = gris if esc == 1.0 else cv2.resize(gris, None, fx=esc, fy=esc, interpolation=cv2.INTER_AREA)
        ok, e = cv2.findChessboardCornersSB(h, p, 0)
        if not ok:
            ok, e = cv2.findChessboardCorners(h, p, cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE)
        if ok:
            e = (e.reshape(-1, 2).astype(np.float64) + .5) / esc - .5
            if esc != 1.0:
                e = cv2.cornerSubPix(gris, e.reshape(-1, 1, 2).astype(np.float32), (9, 9), (-1, -1),
                                     (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, .001)).reshape(-1, 2).astype(np.float64)
            return orientar(e, p)
    return None


def orientar(e, p):
    """Orden canónico de la rejilla (filas de izquierda a derecha, de arriba abajo): el detector puede devolverla girada 180°."""
    c, r = p
    G = e.reshape(r, c, 2)
    if G[0, 0, 0] > G[0, -1, 0]:
        G = G[:, ::-1]
    if G[0, 0, 1] > G[-1, 0, 1]:
        G = G[::-1]
    return np.ascontiguousarray(G).reshape(-1, 2)


def mayor_bloque(gris):
    for p in candidatos():
        e = buscar(gris, p)
        if e is not None:
            return p, e
    return None, None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--nombre", required=True)
    ap.add_argument("--z-contacto-mm", type=float, default=None, help="z del efector (FK) tocando el tablero")
    ap.add_argument("--lado-mm", type=float, default=23.0)
    ap.add_argument("--cuadros", type=int, default=12)
    ap.add_argument("--salida", default=str(SALIDA))
    a = ap.parse_args()
    salida = Path(a.salida)
    salida.mkdir(parents=True, exist_ok=True)

    cam = V.Camara()
    cam.abrir()
    time.sleep(2)
    patron, tomas, img = None, [], None
    for _ in range(a.cuadros):
        f, _t = cam.ultimo()
        g = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
        if patron is None:
            patron, e = mayor_bloque(g)
        else:
            e = buscar(g, patron)
        if e is not None:
            tomas.append(e)
            img = f
        time.sleep(.3)
    cam.cerrar()
    if not tomas:
        raise SystemExit("No se detectó ningún bloque de esquinas.")
    m = np.mean(tomas, axis=0)
    c, r = patron
    obj = np.mgrid[0:c, 0:r].T.reshape(-1, 2) * a.lado_mm
    H, _ = cv2.findHomography(m, obj, 0)
    pr = cv2.perspectiveTransform(m.reshape(-1, 1, 2), H).reshape(-1, 2)
    res = np.linalg.norm(pr - obj, axis=1)
    G = m.reshape(r, c, 2)
    dx, dy = np.linalg.norm(np.diff(G, axis=1), axis=2), np.linalg.norm(np.diff(G, axis=0), axis=2)
    rms = float(np.sqrt((res ** 2).mean()))
    if rms > 1.0 or len(tomas) < a.cuadros // 2:
        raise SystemExit(f"Detección dudosa (bloque {c}x{r}, residuo {rms:.2f} mm, {len(tomas)}/{a.cuadros} cuadros): "
                         "¿hay algo tapando el tablero (efector, mano, cables) o reflejos? No se guarda.")
    out = dict(nombre=a.nombre, fecha_utc=datetime.now(timezone.utc).isoformat(), z_contacto_fk_mm=a.z_contacto_mm,
               z_plano_tablero_fk_mm=None if a.z_contacto_mm is None else a.z_contacto_mm - 15.0,
               geometria_efector_mm=dict(tcp_a_base_inferior=15.0, tcp_a_marcador=25.0),
               esquinas=[c, r], n_esquinas=c * r, cuadros_usados=len(tomas), lado_mm=a.lado_mm, resolucion=[1920, 1080],
               ruido_esquinas_px=float(np.std(tomas, axis=0).mean()), H_px_a_mm=H.tolist(),
               residuo_rms_mm=float(np.sqrt((res ** 2).mean())), residuo_max_mm=float(res.max()),
               px_por_cuadro=dict(x=[float(dx.mean()), float(dx.min()), float(dx.max())],
                                  y=[float(dy.mean()), float(dy.min()), float(dy.max())]),
               mm_por_px=float(a.lado_mm / np.mean([dx.mean(), dy.mean()])), esquinas_px=m.tolist(),
               nota="Bloque contiguo de esquinas: el origen de la rejilla no es necesariamente la esquina [0,0] del tablero.")
    cv2.imwrite(str(salida / f"{a.nombre}.png"), img)
    (salida / f"{a.nombre}.json").write_text(json.dumps(out, indent=1))
    print(f"{a.nombre}: bloque {c}x{r} ({c * r} esquinas) en {len(tomas)} cuadros; {out['mm_por_px']:.4f} mm/px; "
          f"residuo {out['residuo_rms_mm']:.3f} mm RMS; ruido {out['ruido_esquinas_px']:.3f} px")


if __name__ == "__main__":
    main()
