"""Conversión XY de la C270 fija a 32 cm sobre el plano Z = −255,94 mm."""
import csv

import numpy as np

from resultados import _proyector, metricas


PASADA_CALIBRACION = "20261203_165426_978094_pd_pi"
# Píxeles del marcador y XY medidos por encoders en los extremos de tres
# tramos distintos. Ningún cuadrado de comparación interviene en el ajuste.
MARCAS = np.array([
    [417.2450, 380.2521, -45.0803, -50.0034],
    [409.0091, 84.5195, -45.0181, 50.0112],
    [276.0640, 88.7540, 0.0704, 49.9565],
    [282.4447, 384.2156, 0.0225, -50.0459],
    [146.6465, 388.4528, 45.0190, -49.9684],
    [141.9575, 92.0583, 45.0071, 49.9935],
])


def corregir_video_plano(filas, video, resumen):
    """Devuelve una vista corregida cuando la grabación coincide con el montaje."""
    if not filas or not video.get("comparacion") or video.get("video") != "video_camara.webm":
        return None
    vertices = np.asarray(resumen["trayectoria"]["vertices_mm"], float)
    if not np.allclose(vertices[:, 2], -255.94, rtol=0., atol=.05):
        return None
    if video.get("resolucion_px", [640, 480]) != [640, 480]:
        return None
    campos = ("t_ref_s", "ref_x_mm", "ref_y_mm")
    dentro = np.asarray([all(f.get(c) for c in campos) for f in filas])
    if dentro.sum() < 6:
        return None
    pix = np.asarray([[float(f["u_px"]), float(f["v_px"])] for f in filas])
    if not np.isfinite(pix).all() or np.any(pix < 0.) or np.any(pix >= [640.,480.]):
        return None
    ref = np.asarray([[float(f["ref_x_mm"]), float(f["ref_y_mm"])]
                      for f, existe in zip(filas, dentro) if existe])
    proyectar = _proyector(MARCAS)
    xy = proyectar(pix)-vertices[0, :2]
    delta = xy[dentro]-ref
    error = np.linalg.norm(delta, axis=1)
    # La referencia solo comprueba que se conserva el encuadre. No corrige
    # la posición ni cambia la transformación de una pasada a la siguiente.
    if np.median(error) > 3.5 or np.percentile(error, 90) > 6.:
        return None
    nuevas = [dict(f, x_mm=float(x), y_mm=float(y)) for f, (x,y) in zip(filas, xy)]
    for f, (dx,dy), e in zip((f for f, existe in zip(nuevas, dentro) if existe), delta, error):
        f.update(dx_mm=float(dx), dy_mm=float(dy), error_xy_mm=float(e))
    tiempos = [float(f["t_ref_s"]) for f, existe in zip(filas, dentro) if existe]
    comparacion = dict(video["comparacion"], **metricas(error), muestras=len(tiempos),
                       cobertura_s=[tiempos[0], tiempos[-1]])
    info = dict(video, comparacion=comparacion, espacio="XY del plano de la C270, relativo al inicio programado",
                muestras=len(filas), cobertura_s=[float(filas[0]["t_video_s"]), float(filas[-1]["t_video_s"])],
                recorrido_mm=float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()),
                calibracion=dict(metodo="plano_c270_32cm", pasada_calibracion=PASADA_CALIBRACION))
    return nuevas, info


def video_en_plano(carpeta, filas, video, resumen):
    recuperadas = carpeta / "video_detecciones_recuperadas.csv"
    if recuperadas.is_file():
        with recuperadas.open(newline="") as archivo:
            candidatos = list(csv.DictReader(archivo))
        if len(candidatos) > len(filas):
            plano = corregir_video_plano(candidatos, video, resumen)
            if plano is not None:
                plano[1]["origen_deteccion"] = "Grabación reprocesada"
                plano[1].pop("fotogramas_descartados", None)
                return plano
    return corregir_video_plano(filas, video, resumen)
