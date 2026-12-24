"""Estimación inercial por muestra, con velocidad cero al inicio y al final."""
import csv

import numpy as np

from resultados import esquinas_video_cuadrado, metricas


def estimar_posicion(imu, duracion):
    t, a = imu[:, 0], imu[:, 1:4]
    anterior = a[(t >= -.45) & (t <= -.08)]
    posterior = a[(t >= duracion+.12) & (t <= duracion+.40)]
    if min(len(anterior), len(posterior)) < 10:
        raise ValueError("Faltan muestras de reposo antes o después del recorrido.")
    i = np.searchsorted(t, 0.) - 1
    j = np.searchsorted(t, duracion+.40, side="right")
    if i < 0 or j <= i+2:
        raise ValueError("La IMU no cubre el recorrido completo.")
    t, a = t[i:j], a[i:j]
    pasos = np.diff(t)
    if (not np.isfinite(a).all() or not np.isfinite(t).all() or
            np.any(pasos <= 0.) or pasos.max() > .06):
        raise ValueError("La IMU tiene muestras inválidas o huecos de más de 60 ms.")

    # Cada columna representa un eje. Por eje se estima posición, velocidad y sesgo.
    estado = np.array([np.zeros(3), np.zeros(3), anterior.mean(axis=0)])
    ruido_a = max(.03, float(anterior.std(axis=0).max()))
    cov = np.diag([1e-10, .003**2, (ruido_a/np.sqrt(len(anterior)))**2])
    estados, covs = [estado], [cov]
    predicciones, covs_previas, transiciones = [], [], []
    for dt, acc in zip(pasos, (a[:-1]+a[1:])/2):
        g = np.array([dt*dt/2, dt, 0.])
        f = np.array([[1., dt, -g[0]], [0., 1., -dt], [0., 0., 1.]])
        q = ruido_a**2*np.outer(g, g)
        q[2, 2] += .015**2*dt
        estado = f @ estado + g[:, None]*acc
        cov = f @ cov @ f.T + q
        predicciones.append(estado)
        covs_previas.append(cov)
        transiciones.append(f)
        estados.append(estado)
        covs.append(cov)

    # En el reposo final se observa velocidad cero y el promedio de aceleración
    # mide el sesgo residual. El suavizado lleva esa corrección hacia atrás.
    h = np.eye(3)[1:]
    r = np.diag([.01**2, max(.02, posterior.std(axis=0).max()/np.sqrt(len(posterior)))**2])
    k = np.linalg.solve(h @ cov @ h.T+r, h @ cov).T
    estados[-1] = estado + k @ (np.array([np.zeros(3), posterior.mean(axis=0)]) - h @ estado)
    for n in range(len(pasos)-1, -1, -1):
        ganancia = np.linalg.solve(covs_previas[n], transiciones[n] @ covs[n]).T
        estados[n] = estados[n] + ganancia @ (estados[n+1]-predicciones[n])

    posicion = np.asarray(estados)[:, 0, :]
    origen = posicion[0] - t[0]/(t[1]-t[0])*(posicion[1]-posicion[0])
    dentro = (t >= 0.) & (t <= duracion)
    return np.c_[t[dentro], 1000*(posicion[dentro]-origen)]


def leer_serie(ruta, columnas):
    if not ruta.is_file():
        return np.empty((0, len(columnas)))
    with ruta.open(newline="") as archivo:
        filas = csv.DictReader(archivo)
        return np.asarray([[float(f[c]) for c in columnas] for f in filas
                           if all(f.get(c) for c in columnas)], float).reshape(-1, len(columnas))


def posicion_imu(carpeta, resumen):
    if resumen.get("simulacion") or resumen.get("estado") != "completo":
        raise ValueError("La posición inercial requiere una pasada física completa.")
    imu = leer_serie(carpeta / "imu.csv", ("t_s", "ax_m_s2", "ay_m_s2", "az_m_s2"))
    if imu.size == 0:
        raise ValueError("La pasada no tiene aceleración sincronizada.")
    return estimar_posicion(imu, resumen["trayectoria"]["duracion_s"])


def filtrar_por_paradas(imu, plan, tiempos):
    """Pasa-bajos de fase cero e integración con velocidad cero en cada parada."""
    if plan.get("parametrizacion") != "quintica_v1":
        return None
    duracion = plan["duracion_s"]
    vertices = np.asarray(plan["vertices_mm"])
    if plan["figura"] == "circulo":
        paradas = np.array([0., duracion])
    else:
        largos = np.linalg.norm(np.diff(vertices, axis=0), axis=1)
        paradas = np.r_[0., np.cumsum(np.maximum(.4, 1.875*largos/plan["velocidad_mm_s"]))]
        if not np.isclose(paradas[-1], duracion, atol=.001):
            return None
        paradas[-1] = duracion

    # Suavizado gaussiano simétrico de corte aproximado a 6 Hz.
    dt = .01
    sigma = np.sqrt(np.log(2))/(2*np.pi*6)
    radio = int(np.ceil(4*sigma/dt))
    kernel = np.exp(-.5*(np.arange(-radio, radio+1)*dt/sigma)**2)
    kernel /= kernel.sum()
    rejilla = np.arange(-.3, duracion+.30, dt)
    filtrada = []
    for eje in imu[:, 1:].T:
        regular = np.interp(rejilla, imu[:, 0], eje)
        filtrada.append(np.convolve(np.pad(regular, radio, mode="edge"), kernel, mode="valid"))

    def integrar(t, valores):
        incrementos = ((valores[:-1]+valores[1:])/2)*np.diff(t)[:, None]
        return np.vstack((np.zeros(3), np.cumsum(incrementos, axis=0)))

    posiciones = np.empty((len(tiempos), 3))
    origen = np.zeros(3)
    for inicio, fin in zip(paradas[:-1], paradas[1:]):
        mascara = (tiempos >= inicio) & (tiempos <= fin)
        t = np.r_[inicio, tiempos[mascara], fin]
        a = np.column_stack([np.interp(t, rejilla, eje) for eje in filtrada])
        v = integrar(t, a)
        v -= ((t-inicio)/(fin-inicio))[:, None]*v[-1]
        p = integrar(t, v)
        posiciones[mascara] = origen+p[1:-1]
        origen += p[-1]
    return np.c_[tiempos, posiciones*1000]


def fusionar_encoders(imu, enc, tiempos):
    """Predice con aceleración y corrige con cada posición XYZ de encoders."""
    if len(enc) < 3 or enc[0, 0] > .06 or enc[-1, 0] < tiempos[-1]-.06:
        return None
    enc = enc[(enc[:, 0] >= 0.) & (enc[:, 0] <= tiempos[-1])].copy()
    if len(enc) < 3 or np.any(np.diff(enc[:, 0]) <= 0.):
        return None
    enc[:, 1:] = (enc[:, 1:]-enc[0, 1:])/1000
    reloj = np.union1d(np.r_[0., tiempos], enc[:, 0])
    a = np.column_stack([np.interp(reloj, imu[:, 0], eje) for eje in imu[:, 1:].T])
    reposo = imu[(imu[:, 0] >= -.45) & (imu[:, 0] <= -.08), 1:]
    estado = np.array([np.zeros(3), np.zeros(3), reposo.mean(axis=0)])
    cov = np.diag([.002**2, .02**2, .10**2])
    medidas = dict(zip(enc[:, 0], enc[:, 1:]))
    posiciones = [estado[0]]
    for n, dt in enumerate(np.diff(reloj), start=1):
        g = np.array([dt*dt/2, dt, 0.])
        f = np.array([[1., dt, -g[0]], [0., 1., -dt], [0., 0., 1.]])
        q = .45**2*np.outer(g, g)/dt
        q[2, 2] += .03**2*dt
        estado = f @ estado + g[:, None]*(a[n-1]+a[n])/2
        cov = f @ cov @ f.T + q
        medida = medidas.get(reloj[n])
        if medida is not None:
            k = cov[:, 0]/(cov[0, 0]+.002**2)
            estado += k[:, None]*(medida-estado[0])
            cov -= np.outer(k, cov[0])
        posiciones.append(estado[0])
    return np.c_[tiempos, np.asarray(posiciones)[np.searchsorted(reloj, tiempos)]*1000]


def modos_posicion_imu(carpeta, resumen):
    kalman = posicion_imu(carpeta, resumen)
    imu = leer_serie(carpeta / "imu.csv", ("t_s", "ax_m_s2", "ay_m_s2", "az_m_s2"))
    enc = leer_serie(carpeta / "seguimiento.csv", ("t_s", "enc_x_mm", "enc_y_mm", "enc_z_mm"))
    modos = {"kalman": kalman}
    filtrada = filtrar_por_paradas(imu, resumen["trayectoria"], kalman[:, 0])
    if filtrada is not None:
        modos["filtrada"] = filtrada
    fusion = fusionar_encoders(imu, enc, kalman[:, 0])
    if fusion is not None:
        modos["fusion"] = fusion
    return modos


def _relativa(serie, duracion):
    if len(serie) < 2:
        return np.empty((0, 3))
    origen = np.array([np.interp(0., serie[:, 0], eje) for eje in serie[:, 1:3].T])
    dentro = serie[(serie[:, 0] >= 0.) & (serie[:, 0] <= duracion), :3].copy()
    dentro[:, 1:] -= origen
    return dentro


def _diferencia(a, b, hueco):
    if min(len(a), len(b)) < 3:
        return None
    tiempos = a[:, 0]
    i = np.searchsorted(b[:, 0], tiempos).clip(1, len(b)-1)
    valido = ((tiempos >= b[0, 0]) & (tiempos <= b[-1, 0]) &
              (b[i, 0]-b[i-1, 0] <= hueco))
    t = tiempos[valido]
    if len(t) < 3:
        return None
    xy = np.column_stack([np.interp(t, b[:, 0], eje) for eje in b[:, 1:3].T])
    return dict(**metricas(np.linalg.norm(a[valido, 1:3]-xy, axis=1)),
                muestras=len(t), cobertura_s=[float(t[0]), float(t[-1])])


def comparar_posiciones(carpeta, resumen, plano=None):
    try:
        modos = modos_posicion_imu(carpeta, resumen)
    except (ValueError, OSError) as e:
        return dict(aviso=str(e))
    duracion = resumen["trayectoria"]["duracion_s"]
    ref = _relativa(leer_serie(carpeta / "referencia.csv", ("t_s", "x_mm", "y_mm")), duracion)
    fk = _relativa(leer_serie(carpeta / "seguimiento.csv", ("t_s", "enc_x_mm", "enc_y_mm")), duracion)
    video = np.empty((0, 3))
    video_crudo = np.empty((0, 4))
    etiqueta = "Video"
    if (carpeta / "optica.csv").is_file():
        video_crudo = leer_serie(carpeta / "optica.csv", ("t_s", "t_video_s", "optica_x_mm", "optica_y_mm"))
        video = _relativa(video_crudo[:, [0, 2, 3]], duracion)
        etiqueta = "Video con marcas fijas"
    if len(video) < 3 and plano is not None:
        filas, _ = plano
        campos = ("t_ref_s", "t_video_s", "x_mm", "y_mm")
        video_crudo = np.asarray([[float(f[c]) for c in campos] for f in filas if f.get("t_ref_s")])
        video = video_crudo[(video_crudo[:, 0] >= 0.) & (video_crudo[:, 0] <= duracion)][:, [0,2,3]]
        etiqueta = "Video calibrado · C270 a 32 cm"
    elif len(video) < 3 and (carpeta / "video_xy.csv").is_file():
        video_crudo = leer_serie(carpeta / "video_xy.csv", ("t_ref_s", "t_video_s", "x_mm", "y_mm"))
        video = _relativa(video_crudo[:, [0, 2, 3]], duracion)
        etiqueta = "Video con cuadrado móvil"
    dentro = (video_crudo[:, 0] >= 0) & (video_crudo[:, 0] <= duracion)
    esquinas = esquinas_video_cuadrado(resumen["trayectoria"], np.c_[video_crudo[dentro, :2], video[:, 1:]])
    diferencias = {modo: {
        "IMU / Encoders": _diferencia(pos, fk, .12),
        "IMU / Video": _diferencia(video, pos, .06),
        "Encoders / Video": _diferencia(video, fk, .12),
    } for modo, pos in modos.items()}
    z_programado = np.ptp(np.asarray(resumen["trayectoria"]["vertices_mm"])[:, 2])
    return dict(modos={modo: pos.tolist() for modo, pos in modos.items()},
                amplitud_z_programada_mm=float(z_programado),
                referencia=ref[:, 1:].tolist(), encoders=fk[:, 1:].tolist(),
                video=video[:, 1:].tolist(), video_esquinas=esquinas, etiqueta_video=etiqueta,
                diferencias=diferencias)
