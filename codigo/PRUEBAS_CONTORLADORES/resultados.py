"""Archivos de ensayo y medición óptica."""
import csv
import json
from pathlib import Path
import shutil
import tempfile

import numpy as np


def json_atomico(ruta, datos):
    with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=ruta.parent, delete=False) as f:
        temporal = Path(f.name)
        try:
            json.dump(datos, f, indent=2, ensure_ascii=False, allow_nan=False)
            f.close()
            temporal.replace(ruta)
        finally:
            temporal.unlink(missing_ok=True)


def exceso_perpendicular(referencia, imu, duracion):
    """Serie [t, magnitud] de la diferencia de aceleración normal en m/s²."""
    ref, muestras = np.asarray(referencia, float), np.asarray(imu, float)
    if len(ref) < 3 or len(muestras) == 0 or np.any(np.diff(ref[:, 0]) <= 0):
        return []
    t_ref = ref[:, 0]
    velocidad = np.gradient(ref[:, 1:4] / 1000, t_ref, axis=0)
    aceleracion = np.gradient(velocidad, t_ref, axis=0)
    muestras = muestras[np.isfinite(muestras).all(axis=1)]
    muestras = muestras[(muestras[:, 0] >= t_ref[0]) &
                        (muestras[:, 0] <= min(t_ref[-1], duracion))]
    t = muestras[:, 0]
    v = np.column_stack([np.interp(t, t_ref, eje) for eje in velocidad.T])
    a = np.column_stack([np.interp(t, t_ref, eje) for eje in aceleracion.T])
    rapidez = np.linalg.norm(v, axis=1)
    movimiento = rapidez > .001
    tangente = v[movimiento] / rapidez[movimiento, None]
    diferencia = muestras[movimiento, 1:4] - a[movimiento]
    normal = diferencia - np.sum(diferencia*tangente, axis=1)[:, None]*tangente
    return np.column_stack((t[movimiento], np.linalg.norm(normal, axis=1))).tolist()


def metricas(error):
    return dict(rms_mm=float(np.sqrt(np.mean(error**2))), pico_mm=float(error.max()),
                p95_mm=float(np.percentile(error, 95)))


def distancias_contorno(referencia, medido):
    """Distancia XY de cada punto medido al segmento de referencia más cercano."""
    inicios = referencia[:-1]
    vectores = np.diff(referencia, axis=0)
    longitudes2 = np.einsum("ij,ij->i", vectores, vectores)
    validos = longitudes2 > 0
    if not np.any(validos):
        return None
    inicios, vectores, longitudes2 = inicios[validos], vectores[validos], longitudes2[validos]
    distancias = []
    for i in range(0, len(medido), 128):
        delta = medido[i:i+128, None, :] - inicios[None, :, :]
        fraccion = np.clip(np.einsum("nsi,si->ns", delta, vectores)/longitudes2, 0, 1)
        delta -= fraccion[:, :, None]*vectores[None, :, :]
        distancias.append(np.sqrt(np.einsum("nsi,nsi->ns", delta, delta).min(axis=1)))
    return np.concatenate(distancias)


def error_contorno(referencia, medido):
    distancias = distancias_contorno(referencia, medido)
    return dict(**metricas(distancias), muestras=len(medido)) if distancias is not None else None


def esquinas_video_cuadrado(plan, muestras):
    """Selecciona un fotograma medido cerca de cada vértice programado."""
    if plan["figura"] != "cuadrado" or len(muestras) < 4:
        return []
    muestras = np.asarray(muestras, float)
    if muestras.shape[1:] != (4,) or not np.isfinite(muestras).all():
        return []
    duracion = plan["duracion_s"]
    tolerancia = min(.25, duracion/16)
    esquinas = []
    for esquina in range(4):
        t = esquina*duracion/4
        distancia = np.abs(muestras[:, 0]-t)
        if esquina == 0:
            # El cuadrado también pasa por esta esquina al cerrar el recorrido.
            distancia = np.minimum(distancia, np.abs(muestras[:, 0]-duracion))
        i = distancia.argmin()
        if distancia[i] > tolerancia:
            return []
        tiempo_ref, tiempo_video, x, y = muestras[i]
        esquinas.append(dict(t_ref_s=float(tiempo_ref), t_video_s=float(tiempo_video),
                             xy_mm=[float(x), float(y)]))
    return esquinas


def vibracion(muestras, duracion, simulacion):
    """RMS vectorial de 4–35 Hz, con la normalización Hann de los informes previos."""
    if len(muestras) < 2:
        return dict(muestras=len(muestras), rms_4_35_m_s2=None, calidad="sin cobertura")
    a = np.asarray(muestras)
    ventana = a[(a[:, 0] >= 0) & (a[:, 0] <= duracion)]
    lo = max(0, a[0, 0])
    hi = min(duracion, a[-1, 0])
    hueco = float(np.diff(a[(a[:, 0] >= lo-.025) & (a[:, 0] <= hi+.025), 0]).max(initial=0))
    datos = dict(muestras=len(ventana), max_hueco_s=hueco,
                 pico_m_s2=float(np.linalg.norm(ventana[:, 1:], axis=1).max()) if len(ventana) else None,
                 rms_4_35_m_s2=None)
    if simulacion:
        return dict(datos, calidad="IMU simulada a la frecuencia de telemetría")
    if lo > .03 or duracion-hi > .03 or hueco > .04 or hi-lo < .5 or len(ventana)/(hi-lo) < 75:
        return dict(datos, calidad="cobertura insuficiente")
    t = np.arange(lo, hi, .01)
    x = np.column_stack([np.interp(t, a[:, 0], a[:, i]) for i in (1, 2, 3)])
    pesos = np.hanning(len(t))
    espectro = np.fft.rfft((x-x.mean(axis=0))*pesos[:, None], axis=0)
    frecuencias = np.fft.rfftfreq(len(t), .01)
    espectro[(frecuencias < 4) | (frecuencias > 35)] = 0
    banda = np.fft.irfft(espectro, n=len(t), axis=0)
    return dict(datos, rms_4_35_m_s2=float(np.sqrt(np.sum(banda**2)/np.sum(pesos**2))), calidad="válida")


def ruta_pasada(raiz, identificador):
    if not identificador or not all(c.isascii() and (c.isalnum() or c in "-_") for c in identificador):
        raise ValueError("Identificador de ensayo inválido.")
    ruta = raiz / identificador
    if not (ruta / "resumen.json").is_file():
        raise ValueError("Ensayo inexistente.")
    return ruta


def _proyector(cal):
    uv, xy = cal[:, :2], cal[:, 2:]
    centro = uv.mean(axis=0)
    escala = np.linalg.norm(uv-centro, axis=1).mean()
    if escala <= 0:
        raise ValueError("Usa marcas de calibración distintas.")
    u, v = ((uv-centro)/escala).T
    x, y = xy.T
    uno, cero = np.ones(len(cal)), np.zeros(len(cal))
    A = np.r_[np.c_[u, v, uno, cero, cero, cero, -x*u, -x*v],
              np.c_[cero, cero, cero, u, v, uno, -y*u, -y*v]]
    h, _, rango, _ = np.linalg.lstsq(A, np.r_[x, y], rcond=None)
    if rango < 8 or np.linalg.cond(A) > 1e6:
        raise ValueError("Distribuye las marcas en el plano, evitando puntos colineales.")

    def proyectar(pixeles):
        hmat = np.r_[h, 1].reshape(3, 3)
        p = np.c_[(pixeles-centro)/escala, np.ones(len(pixeles))] @ hmat.T
        if np.any(np.abs(p[:, 2]) < 1e-7):
            raise ValueError("La calibración no es válida en la zona medida.")
        return p[:, :2]/p[:, 2, None]

    return proyectar


def _lados_cuadrados(esquinas):
    if esquinas.ndim != 3 or esquinas.shape[1:] != (4, 2) or not np.isfinite(esquinas).all():
        raise ValueError("Marca las cuatro esquinas del cuadrado de 10 × 10 mm.")
    lados = np.roll(esquinas, -1, axis=1) - esquinas
    siguientes = np.roll(lados, -1, axis=1)
    giros = lados[..., 0]*siguientes[..., 1] - lados[..., 1]*siguientes[..., 0]
    longitudes_px = np.linalg.norm(lados, axis=2)
    convexos = np.all(giros > 0, axis=1) | np.all(giros < 0, axis=1)
    if (not np.all(convexos) or np.any(np.median(longitudes_px, axis=1) < 9)
            or np.any(longitudes_px.min(axis=1) < .47 * longitudes_px.max(axis=1))):
        raise ValueError("Marca las esquinas consecutivas de un cuadrado claramente visible.")
    return longitudes_px


def _recorrido_video(cuadrados, pixeles):
    """Estima una escala común y convierte cada punto desde el mismo origen."""
    if cuadrados.shape != (len(pixeles), 4, 2):
        raise ValueError("Envía un cuadrado de 10 × 10 mm por cada posición del punto negro.")
    _lados_cuadrados(cuadrados)
    plantilla = np.array([[-5, -5], [5, -5], [5, 5], [-5, 5]])
    escalas = []
    paso = np.eye(2) * .25
    for esquinas, punto in zip(cuadrados, pixeles):
        proyectar = _proyector(np.c_[esquinas, plantilla])
        centro = proyectar(punto[None, :])[0]
        if np.max(np.abs(centro)) > 3:
            raise ValueError("El punto detectado debe estar cerca del centro del cuadrado.")
        conversion = (proyectar(punto + paso) - proyectar(punto - paso)) / .5
        escalas.append(np.sqrt(abs(np.linalg.det(conversion))))
    escala = float(np.median(escalas))
    conversiones = np.broadcast_to(np.eye(2) * escala, (len(pixeles), 2, 2))
    return (pixeles - pixeles[0]) * escala, conversiones


def guardar_seguimiento_camara(ruta, datos, *, video="video_camara.webm"):
    """Sincroniza las detecciones en vivo con la referencia registrada por el robot."""
    resumen = json.loads((ruta / "resumen.json").read_text())
    inicio = resumen.get("inicio_referencia_unix_s")
    if inicio is None:
        raise ValueError("La pasada no llegó al inicio de la trayectoria.")
    if resumen["estado"] != "completo":
        raise ValueError("La grabación se conservó y la trayectoria de la pasada quedó incompleta.")
    t0 = float(inicio) - float(datos["inicio_grabacion_unix_s"])
    if not np.isfinite(t0) or t0 < 0:
        raise ValueError("La cámara no se pudo sincronizar con el inicio de la pasada.")
    duracion = float(resumen["trayectoria"]["duracion_s"])
    fotogramas = datos["fotogramas"]
    if not isinstance(fotogramas, list) or len(fotogramas) > 6000:
        raise ValueError("Envía un máximo de 6000 fotogramas de seguimiento.")
    muestras, cuadrados = [], []
    descartados = 0
    for fila in fotogramas:
        if not isinstance(fila, list) or len(fila) not in (1, 3):
            raise ValueError("El formato de una muestra de cámara es inválido.")
        t = float(fila[0])
        if not np.isfinite(t) or t < 0:
            raise ValueError("El tiempo de una muestra de cámara es inválido.")
        if not t0 <= t <= t0+duracion:
            continue
        if len(fila) == 1:
            descartados += 1
        else:
            muestras.append([t, *fila[1]])
            cuadrados.append(fila[2])
    if len(muestras) < 3:
        raise ValueError("Se detectó el punto y el cuadrado en menos de tres fotogramas del recorrido.")
    return guardar_video_xy(ruta, dict(muestras=muestras, cuadrados=cuadrados, video_t0_s=t0,
                                       fotogramas_descartados=descartados, video=video,
                                       resolucion_px=datos.get("resolucion_px"),
                                       sincronizacion="inicio de referencia del banco y reloj de captura"))


def guardar_video_xy(ruta, datos):
    """Mide la posición relativa del punto en el plano del marcador."""
    resumen = json.loads((ruta / "resumen.json").read_text())
    if resumen["estado"] != "completo" or np.ptp(np.asarray(resumen["trayectoria"]["vertices_mm"])[:, 2]) > 1e-6:
        raise ValueError("Selecciona una pasada completa con Z constante.")
    muestras = np.asarray(datos["muestras"], float)
    if (muestras.ndim != 2 or muestras.shape[1] != 3 or not 3 <= len(muestras) <= 6000
            or not np.isfinite(muestras).all() or muestras[0, 0] < 0
            or np.any(np.diff(muestras[:, 0]) <= 0)):
        raise ValueError("Se requieren de 3 a 6000 fotogramas con tiempos válidos y ordenados.")
    tiempos = muestras[:, 0]
    pixeles = muestras[:, 1:]
    if "cuadrados" in datos:
        cuadrados = np.asarray(datos["cuadrados"], float)
        xy, conversiones = _recorrido_video(cuadrados, pixeles)
        esquinas = cuadrados[0]
        calibracion = dict(metodo="escala_mediana_del_marcador")
        espacio = "XY relativo al primer punto negro, con ejes de la imagen"
    else:
        esquinas = np.asarray(datos["esquinas"], float)
        longitudes_px = _lados_cuadrados(esquinas[None, ...])
        mm_por_pixel = float(10 / np.median(longitudes_px))
        xy = (pixeles - pixeles[0]) * mm_por_pixel
        conversiones = np.broadcast_to(np.eye(2)*mm_por_pixel, (len(muestras), 2, 2))
        calibracion = dict(metodo="escala_uniforme", mm_por_pixel=mm_por_pixel)
        espacio = "XY relativo al primer centro, con ejes de la imagen"
    escalas_uv = np.linalg.norm(conversiones, axis=2)
    escalas = np.sqrt(np.abs(np.linalg.det(conversiones)))
    calibracion.update(
        escala_equivalente_mm_por_pixel=[float(escalas.min()), float(escalas.max())],
        mediana_mm_por_pixel=float(np.median(escalas)),
        escala_u_mm_por_pixel=[float(escalas_uv[:, 0].min()), float(escalas_uv[:, 0].max())],
        escala_v_mm_por_pixel=[float(escalas_uv[:, 1].min()), float(escalas_uv[:, 1].max())],
    )
    resultado = dict(video=str(datos.get("video", "")), muestras=len(muestras), lado_mm=10,
                     cobertura_s=[float(tiempos[0]), float(tiempos[-1])], esquinas=esquinas.tolist(),
                     recorrido_mm=float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()),
                     calibracion=calibracion, espacio=espacio)
    if datos.get("sincronizacion"):
        resultado["sincronizacion"] = str(datos["sincronizacion"])
    if datos.get("resolucion_px"):
        resultado["resolucion_px"] = datos["resolucion_px"]
    descartados = datos.get("fotogramas_descartados")
    if descartados is not None:
        if type(descartados) is not int or descartados < 0:
            raise ValueError("El recuento de fotogramas descartados es inválido.")
        resultado["fotogramas_descartados"] = descartados
    centros = datos.get("centros_geometricos")
    if centros is not None:
        if type(centros) is not int or not 0 <= centros <= len(muestras):
            raise ValueError("El recuento de centros geométricos es inválido.")
        resultado["centros_geometricos"] = centros
    circulo = datos.get("centros_circulo")
    if circulo is not None:
        if type(circulo) is not int or not 0 <= circulo <= len(muestras) - (centros or 0):
            raise ValueError("El recuento de centros del círculo es inválido.")
        resultado["centros_circulo"] = circulo
    t0 = datos.get("video_t0_s")
    tabla_ref = [None] * len(muestras)
    if t0 is not None:
        t0 = float(t0)
        if not np.isfinite(t0) or t0 < 0:
            raise ValueError("El comienzo del recorrido debe ser un tiempo válido del video.")
        t = tiempos-t0
        archivo_ref = ruta / "referencia.csv"
        dentro = (t >= 0) & (t <= resumen["trayectoria"]["duracion_s"])
        if archivo_ref.is_file() and dentro.sum() >= 3:
            ref = np.loadtxt(archivo_ref, delimiter=",", skiprows=1, ndmin=2)
            ref_xy = np.column_stack([np.interp(t[dentro], ref[:, 0], ref[:, i])-ref[0, i] for i in (1,2)])
            # Alinea la orientación de la cámara en el plano, incluida una posible reflexión.
            # Conserva las distancias medidas y el origen de la primera medición.
            u, _, vt = np.linalg.svd(xy[dentro].T @ ref_xy)
            orientacion = u @ vt
            xy = xy @ orientacion
            conversiones = conversiones @ orientacion
            delta = xy[dentro]-ref_xy
            error = np.linalg.norm(delta, axis=1)
            for i, fila in zip(np.flatnonzero(dentro), np.c_[t[dentro], ref_xy, delta, error]):
                tabla_ref[i] = fila.tolist()
            resultado["comparacion"] = dict(**metricas(error), muestras=len(error), video_t0_s=t0,
                                           cobertura_s=[float(t[dentro][0]), float(t[dentro][-1])])
            resultado["espacio"] = espacio.split(",")[0] + ", alineado a la referencia"
    with (ruta / "video_xy.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(("t_video_s", "t_relativo_s", "x_mm", "y_mm", "u_px", "v_px", "t_ref_s",
                    "ref_x_mm", "ref_y_mm", "dx_mm", "dy_mm", "error_xy_mm",
                    "escala_mm_por_px", "u_mm_por_px", "v_mm_por_px",
                    "dx_por_du_mm_por_px", "dy_por_du_mm_por_px",
                    "dx_por_dv_mm_por_px", "dy_por_dv_mm_por_px"))
        conversion_csv = np.c_[escalas, escalas_uv, conversiones.reshape(-1, 4)]
        w.writerows([*fila, *(ref or [""]*6), *conversion]
                    for fila, ref, conversion in zip(np.c_[tiempos, tiempos-tiempos[0], xy, pixeles],
                                                     tabla_ref, conversion_csv))
    json_atomico(ruta / "video_xy.json", resultado)
    return resultado


def guardar_optica(ruta, datos):
    """Proyecta píxeles al XY del robot con referencias fijas en el plano de prueba."""
    resumen = json.loads((ruta / "resumen.json").read_text())
    if resumen["estado"] != "completo" or resumen["simulacion"]:
        raise ValueError("La verificación óptica corresponde a una pasada física completa.")
    if np.ptp(np.asarray(resumen["trayectoria"]["vertices_mm"])[:, 2]) > 1e-6:
        raise ValueError("La verificación con una cámara fija requiere Z de referencia constante.")
    cal = np.asarray(datos["calibracion"], float)
    muestras = np.asarray(datos["muestras"], float)
    video_t0 = float(datos["video_t0_s"])
    if cal.ndim != 2 or cal.shape[1] != 4 or len(cal) < 4 or not np.isfinite(cal).all():
        raise ValueError("Indica al menos cuatro marcas (u, v, X, Y).")
    if (muestras.ndim != 2 or muestras.shape[1] != 3 or len(muestras) < 3
            or not np.isfinite(muestras).all() or not np.isfinite(video_t0) or video_t0 < 0):
        raise ValueError("Registra al menos tres fotogramas y el tiempo inicial del ensayo en el video.")
    muestras = muestras[np.argsort(muestras[:, 0])]
    if np.any(np.diff(muestras[:, 0]) <= 0):
        raise ValueError("Los fotogramas deben tener tiempos distintos.")
    uv, xy = cal[:, :2], cal[:, 2:]
    proyectar = _proyector(cal)

    t = muestras[:, 0] - video_t0
    duracion = resumen["trayectoria"]["duracion_s"]
    dentro = (t >= 0) & (t <= duracion)
    if dentro.sum() < 3:
        raise ValueError("Se requieren tres fotogramas o más dentro del movimiento de referencia.")
    ref = np.loadtxt(ruta / "referencia.csv", delimiter=",", skiprows=1, ndmin=2)
    ref_xy = np.column_stack([np.interp(t[dentro], ref[:, 0], ref[:, i]) for i in (1, 2)])
    p = proyectar(muestras[dentro, 1:])
    e = np.linalg.norm(p-ref_xy, axis=1)
    resultado = dict(**metricas(e), muestras=len(e), video=str(datos.get("video", "")),
                     video_t0_s=video_t0, sincronizacion=str(datos.get("sincronizacion", "")),
                     calibracion_mm=metricas(np.linalg.norm(proyectar(uv)-xy, axis=1)),
                     marcas=len(cal), cobertura_s=[float(t[dentro][0]), float(t[dentro][-1])],
                     calibracion=cal.tolist(), puntos_video=muestras.tolist())
    serie = np.c_[muestras[dentro, 0], t[dentro], p, ref_xy, e]
    columnas = ["t_video_s", "t_s", "optica_x_mm", "optica_y_mm", "ref_x_mm", "ref_y_mm", "error_xy_mm"]
    seguimiento = ruta / "seguimiento.csv"
    if seguimiento.exists():
        fk = np.loadtxt(seguimiento, delimiter=",", skiprows=1, ndmin=2, usecols=(0, 4, 5))
        if len(fk) >= 2:
            tf = t[dentro]
            fk_xy = np.column_stack([np.interp(tf, fk[:, 0], fk[:, i], left=np.nan, right=np.nan) for i in (1, 2)])
            e_fk = np.linalg.norm(p-fk_xy, axis=1)
            serie = np.c_[serie, fk_xy, e_fk]
            columnas.extend(("fk_x_mm", "fk_y_mm", "diferencia_optica_fk_mm"))
            if np.isfinite(e_fk).any():
                resultado["diferencia_fk"] = metricas(e_fk[np.isfinite(e_fk)])
    with (ruta / "optica.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(columnas)
        w.writerows(serie)
    json_atomico(ruta / "optica.json", resultado)
    return {k: v for k, v in resultado.items() if k not in ("calibracion", "puntos_video")}


def adjuntar_video(ruta, video):
    if not video.is_file():
        raise ValueError("El archivo de video no existe.")
    destino = ruta / ("video" + video.suffix.lower())
    with video.open("rb") as src, destino.open("xb") as dst:
        try:
            shutil.copyfileobj(src, dst)
        except (OSError, KeyboardInterrupt):
            dst.close()
            destino.unlink(missing_ok=True)
            raise
    return destino
