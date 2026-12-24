"""Datos de una pasada para los visores web y de escritorio."""
import csv
import json

import numpy as np

from plano_c270 import video_en_plano
from posicion_imu import comparar_posiciones
from resultados import (distancias_contorno, error_contorno, esquinas_video_cuadrado,
                        exceso_perpendicular, metricas)


def comparar_angulos(referencia, mediciones, duracion):
    """Ajusta una rotación XY por serie con pares del mismo tiempo de referencia."""
    ref = np.asarray(referencia)
    if len(ref) < 3:
        return None
    xy_ref = ref[:, 1:3]
    centro_ref = (xy_ref.min(axis=0) + xy_ref.max(axis=0)) / 2
    xy_ref = xy_ref - centro_ref
    salida = dict(referencia=xy_ref[indices_grafica(len(xy_ref))].tolist(), series={})
    for nombre, serie in mediciones.items():
        muestras = np.asarray(serie, dtype=float).reshape(-1, 3)
        t = muestras[:, 0]
        dentro = (t >= ref[0, 0]) & (t <= min(duracion, ref[-1, 0]))
        muestras = muestras[dentro & np.isfinite(muestras).all(axis=1)]
        if len(muestras) < 3:
            continue
        t, xy = muestras[:, 0], muestras[:, 1:]
        objetivo = np.column_stack([np.interp(t, ref[:, 0], eje) for eje in xy_ref.T])
        a, b = xy - xy.mean(axis=0), objetivo - objetivo.mean(axis=0)
        producto = np.sum(a * b)
        cruzado = a[:, 0] @ b[:, 1] - a[:, 1] @ b[:, 0]
        if np.hypot(producto, cruzado) < 1e-9:
            continue
        angulo = np.arctan2(cruzado, producto)
        c, s = np.cos(angulo), np.sin(angulo)
        inicial = xy - (xy.min(axis=0) + xy.max(axis=0)) / 2
        girada = a @ np.array([[c, s], [-s, c]])
        girada -= (girada.min(axis=0) + girada.max(axis=0)) / 2
        antes = distancias_contorno(xy_ref, inicial)
        despues = distancias_contorno(xy_ref, girada)
        if despues is None:
            continue
        indices = indices_grafica(len(t))
        errores = np.column_stack((t, despues))
        # Conserva el pico medido en la gráfica aun si se reduce la serie.
        indices_error = np.union1d(indices, np.argmax(despues))
        salida["series"][nombre] = dict(xy=girada[indices].tolist(), angulo_deg=float(np.degrees(angulo)),
                                      xy_centrado=inicial[indices].tolist(),
                                      error=metricas(despues), error_centrado=metricas(antes),
                                      distancia=errores[indices_error].tolist(),
                                      distancia_centrada=np.column_stack((t, antes))[
                                          np.union1d(indices, np.argmax(antes))].tolist())
    return salida


def indices_grafica(cantidad):
    paso = max(1, (cantidad - 1 + 599) // 600)
    return np.r_[np.arange(0, cantidad - 1, paso), cantidad - 1]



def detalle_pasada(carpeta, *, incluir_angulos=False):
    resumen = json.loads((carpeta / "resumen.json").read_text())
    ref = carpeta / "referencia.csv"
    seg = carpeta / "seguimiento.csv"
    opt = carpeta / "optica.csv"
    info = json.loads((carpeta / "optica.json").read_text()) if (carpeta / "optica.json").exists() else None
    if info:
        info = {k: v for k, v in info.items() if k not in ("calibracion", "puntos_video")}
    meta_video = carpeta / "video_xy.json"
    info_video = json.loads(meta_video.read_text()) if meta_video.is_file() else None
    plano = None

    def serie(ruta_csv, cols, completa=False):
        if not ruta_csv.exists():
            return []
        with ruta_csv.open() as f:
            next(f, None)
            filas = [fila for fila in f if not fila.startswith(",")]
            if not filas:
                return []
            a = np.loadtxt(filas, delimiter=",", ndmin=2, usecols=cols)
        if completa:
            return a[a[:, 0] >= 0].tolist()
        paso = max(1, len(a)//600)
        return a[:-1:paso].tolist() + [a[-1].tolist()]

    referencia = serie(ref, (1, 2, 3))
    video_sincronizado = []
    video_xy, video_ref, video_fk, video_centrado, video_esquinas = [], [], [], None, []
    if info_video and (carpeta / "video_xy.csv").is_file():
        with (carpeta / "video_xy.csv").open(newline="") as f:
            filas = list(csv.DictReader(f))
        if filas:
            plano = video_en_plano(carpeta, filas, info_video, resumen)
            if plano is not None:
                filas, info_video = plano
            paso = max(1, len(filas)//600)
            campos = ("t_video_s", "x_mm", "y_mm", "ref_x_mm", "ref_y_mm", "error_xy_mm")
            video_xy = [[float(fila[k]) if fila.get(k) else None for k in campos]
                        for fila in filas[:-1:paso] + filas[-1:]]
            if referencia and info_video.get("comparacion"):
                sincronizadas = [(float(f["t_ref_s"]), float(f["t_video_s"]),
                                  float(f["x_mm"]), float(f["y_mm"]))
                                 for f in filas if f.get("t_ref_s")]
                video_sincronizado = [(t, x, y) for t, _, x, y in sincronizadas]
                video_esquinas = esquinas_video_cuadrado(resumen["trayectoria"], sincronizadas)
                origen_ref = np.asarray(referencia[0][:2])
                ref_xy = np.asarray(referencia)[:, :2] - origen_ref
                video_ref = ref_xy.tolist()
                medidas_fk = np.asarray(serie(seg, (0, 4, 5), completa=True))
                if len(medidas_fk):
                    duracion = resumen["trayectoria"]["duracion_s"]
                    medidas_fk = medidas_fk[medidas_fk[:, 0] <= duracion, 1:]
                if len(medidas_fk):
                    video_fk = (medidas_fk-origen_ref).tolist()
                contorno = np.asarray([[float(f["x_mm"]), float(f["y_mm"])] for f in filas
                                      if f.get("ref_x_mm") and f.get("ref_y_mm")])
                if len(contorno) >= 3:
                    ref_completa = np.loadtxt(ref, delimiter=",", skiprows=1, usecols=(1, 2), ndmin=2)
                    centro_ref = (ref_completa.min(axis=0) + ref_completa.max(axis=0)) / 2
                    centro_video = (contorno.min(axis=0) + contorno.max(axis=0)) / 2
                    contorno -= centro_video
                    ref_completa -= centro_ref
                    paso = max(1, len(contorno)//600)
                    muestra_video = np.concatenate((contorno[:-1:paso], contorno[-1:]))
                    video_centrado = dict(referencia=(ref_xy+origen_ref-centro_ref).tolist(),
                                          medido=muestra_video.tolist(),
                                          esquinas=[(np.asarray(e["xy_mm"])-centro_video).tolist()
                                                    for e in video_esquinas],
                                          traslado_mm=(centro_ref-origen_ref-centro_video).tolist(),
                                          error=error_contorno(ref_completa, contorno))
                    if len(medidas_fk):
                        centro_fk = (medidas_fk.min(axis=0) + medidas_fk.max(axis=0)) / 2
                        video_centrado["encoders"] = (medidas_fk-centro_fk).tolist()
    imu = serie(carpeta / "imu.csv", (0, 1, 2, 3), completa=True)
    duracion = resumen["trayectoria"]["duracion_s"]
    referencia_temporal = serie(ref, (0, 1, 2, 3), completa=True)
    lateral = exceso_perpendicular(referencia_temporal, imu, duracion)
    extras = {}
    if incluir_angulos:
        extras["angulos"] = comparar_angulos(referencia_temporal, {
            "Encoders": serie(seg, (0, 4, 5), completa=True),
            "Video": video_sincronizado,
            "Óptica": serie(opt, (1, 2, 3), completa=True),
        }, duracion)
    return dict(ref=referencia, fk=serie(seg, (4, 5, 6)), imu=imu, exceso_perpendicular=lateral,
                opt=serie(opt, (2, 3)), optica=info, video_xy=video_xy, video_ref=video_ref,
                video_fk=video_fk, video=info_video, video_centrado=video_centrado,
                video_esquinas=video_esquinas, grabacion=(carpeta / "video_camara.webm").is_file(),
                inercial=comparar_posiciones(carpeta, resumen, plano), **extras)
