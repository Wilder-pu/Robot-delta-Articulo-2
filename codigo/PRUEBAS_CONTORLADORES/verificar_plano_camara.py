"""Comprueba distancias de 100 mm en una imagen del tablero DELTA de 20 mm."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from resultados import _proyector


def comprobar(imagen, celda_mm):
    if imagen is None:
        raise ValueError("No se pudo leer la captura de la cámara.")
    ok, esquinas = cv2.findChessboardCornersSB(imagen, (7, 7), cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        raise ValueError("Deben verse las 49 esquinas internas y el borde blanco del tablero.")
    pix = esquinas.reshape(7, 7, 2)
    # Orienta la cuadrícula para identificar izquierda y derecha en el encuadre.
    if abs((pix[:, -1, 0]-pix[:, 0, 0]).mean()) < abs((pix[-1, :, 0]-pix[0, :, 0]).mean()):
        pix = pix.transpose(1, 0, 2)
    if pix[:, -1, 0].mean() < pix[:, 0, 0].mean():
        pix = pix[:, ::-1]
    if pix[-1, :, 1].mean() < pix[0, :, 1].mean():
        pix = pix[::-1]
    x, y = np.meshgrid(np.arange(7)*celda_mm, np.arange(7)*celda_mm)
    fit = np.ix_([0, 2, 4, 6], [0, 2, 4, 6])
    proyectar = _proyector(np.c_[pix[fit].reshape(-1, 2), x[fit].ravel(), y[fit].ravel()])
    mm = proyectar(pix.reshape(-1, 2)).reshape(7, 7, 2)
    zonas = {}
    for i, nombre in zip((1, 3, 5), ("izquierda", "centro", "derecha")):
        zonas[nombre] = float(np.linalg.norm(mm[6, i]-mm[1, i]))
    for i, nombre in zip((1, 3, 5), ("arriba", "medio", "abajo")):
        zonas[nombre] = float(np.linalg.norm(mm[i, 6]-mm[i, 1]))
    esperado = 5*celda_mm
    return dict(distancia_nominal_mm=esperado, medidas_mm=zonas,
                errores_mm={zona: medido-esperado for zona, medido in zonas.items()},
                dispersion_maxima_mm=max(zonas.values())-min(zonas.values()))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("imagen", type=Path)
    cli.add_argument("--celda-mm", type=float, default=20.)
    args = cli.parse_args()
    if not np.isfinite(args.celda_mm) or args.celda_mm <= 0:
        cli.error("Indica el tamaño real positivo de una celda.")
    try:
        resultado = comprobar(cv2.imread(str(args.imagen), cv2.IMREAD_GRAYSCALE), args.celda_mm)
    except ValueError as e:
        cli.error(str(e))
    print(json.dumps(resultado, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
