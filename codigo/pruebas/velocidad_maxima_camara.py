"""Velocidad máxima que la cámara puede seguir (lazo abierto, generador propio, sin H7).

* Un solo homing. Todo en lazo abierto: se envían objetivos de pasos a 50 Hz (G) y la STM32 genera los pulsos.
* Aproximación al inicio de la trayectoria: UNA línea recta en el espacio cartesiano a velocidad constante (rampas de 0,25 s
  solo para arrancar y parar sin perder pasos), sin paradas intermedias.
* Prueba: círculo de radio R recorrido a velocidad constante v (N vueltas, con rampa de subida y de bajada), con v creciente.
* Para cada v se graba el marcador y se juzga: detección >= 95 % de los cuadros, sin huecos de más de 2 cuadros y error cámara-vs-encoders
  que no se dispare. La subida se detiene en el primer fallo (cámara, límite de motores o pérdida de pasos).
Uso: OPENBLAS_NUM_THREADS=1 python3 velocidad_maxima_camara.py --salida DIR [--puerto sim] [--exposiciones auto 60 20]
"""
import argparse
import csv
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
import time

import numpy as np

CODIGO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CODIGO / "interfaz_articulo1"))
from robot import SesionRobot  # noqa: E402
import vision as V  # noqa: E402
from plano_camara import ModeloXY  # noqa: E402

SAL, IDENT = Path("."), ""
DT = 0.02
UMBRAL_E = 100.0          # cuentas: aborta si el encoder se aleja tanto de los pasos mandados (pérdida de pasos)
A_APROX = 800.0           # mm/s² en las rampas de la aproximación
V_APROX = 60.0            # mm/s de la aproximación


class Vivo:
    """Publica, para un visor en otro proceso, la imagen reducida con el marcador detectado, el estado y las trazas (mm).
    Archivos en `dir`: frame.ppm, estado.json; el visor crea PARAR para detener el robot."""

    def __init__(self, carpeta, cam, modelo, z, centro, radio, poligono=None):
        import collections
        import threading
        self.dir, self.cam, self.modelo, self.z = Path(carpeta), cam, modelo, z
        self.dir.mkdir(parents=True, exist_ok=True)
        (self.dir / "PARAR").unlink(missing_ok=True)
        self.centro, self.radio, self.poligono = centro, radio, poligono
        self.cam_pts = collections.deque(maxlen=250)
        self.fk_pts = collections.deque(maxlen=400)
        self.estado = dict(fase="iniciando")
        self.pasadas = []
        self.alto = threading.Event()
        self.hilo = threading.Thread(target=self._bucle, daemon=True)
        self.hilo.start()

    def set(self, **kw):
        self.estado.update(kw)

    def parar_pedido(self):
        return (self.dir / "PARAR").exists()

    def _bucle(self):
        import os
        ultimo_t = 0.
        while not self.alto.is_set():
            t0 = time.time()
            f, t = self.cam.ultimo()
            if f is not None and t != ultimo_t:
                ultimo_t = t
                peq = V.cv2.resize(f, None, fx=.5, fy=.5, interpolation=V.cv2.INTER_AREA)
                d = V.detectar(peq, exigir_cuadrado=True)
                vis = peq
                if d:
                    u, v = d["x"] * 2, d["y"] * 2
                    mm = self.modelo.px_a_robot(u, v, self.z)[0]
                    self.cam_pts.append((float(mm[0]), float(mm[1]), time.time()))
                    V.cv2.circle(vis, (int(d["x"]), int(d["y"])), int(d["radio"]) + 6, (0, 0, 255), 3)
                self.estado["detectado"] = bool(d)
                vis = V.cv2.resize(vis, (640, 360), interpolation=V.cv2.INTER_AREA)
                rgb = V.cv2.cvtColor(vis, V.cv2.COLOR_BGR2RGB)
                tmp = self.dir / "frame.tmp"
                tmp.write_bytes(b"P6\n640 360\n255\n" + rgb.tobytes())
                os.replace(tmp, self.dir / "frame.ppm")
            est = dict(self.estado, t=time.time(), referencia=dict(centro=list(map(float, self.centro[:2])), radio=self.radio, poligono=self.poligono),
                       camara=[(x, y) for x, y, _ in list(self.cam_pts)], encoders=list(self.fk_pts), pasadas=self.pasadas)
            tmp = self.dir / "estado.tmp"
            tmp.write_text(json.dumps(est))
            os.replace(tmp, self.dir / "estado.json")
            time.sleep(max(0., .1 - (time.time() - t0)))

    def cerrar(self):
        self.alto.set()


VIVO = None


class Banco:
    def __init__(self, ses):
        self.ses, self.comp, self.hw = ses, ses.comp, ses.hw
        self.m = np.sort(self.comp.cfg.a_cuentas(np.asarray([self.comp.lo, self.comp.hi])), axis=0)
        self.pos = self.fk_actual()

    def fk_actual(self):
        c = np.median([self.hw.encoders()["c"] for _ in range(5)], axis=0)
        return self.comp.sensor.fk(c) * 1000

    def pasos(self, p, estricto=True):
        """Pasos de los tres motores para cada posición TCP (mm) de p (N,3). Lanza ValueError si alguna no es admisible."""
        out = []
        for pos in p:
            art = self.comp.ik.articulares(pos, np.zeros(3))
            if art is None:
                raise ValueError(f"punto sin solución cinemática {np.round(pos, 1).tolist()}")
            c, _dc, theta = art
            if estricto and (not self.comp.ik.permitido(pos) or np.any(c < self.m[0] + 40) or np.any(c > np.minimum(self.m[1] - 40, -115))):
                raise ValueError(f"fuera del margen articular en {np.round(pos, 1).tolist()}")
            if np.any(c < self.m[0] + 10) or np.any(c > self.m[1] + 5):
                raise ValueError(f"fuera del recorrido articular en {np.round(pos, 1).tolist()}")
            out.append(self.comp.cfg.a_pasos(theta))
        out = np.asarray(out)
        v = np.abs(np.diff(out, axis=0)).max() / DT if len(out) > 1 else 0.0
        if v > .95 * self.hw.maxsps:
            raise ValueError(f"supera la velocidad de los motores: {v:.0f} pasos/s > {.95 * self.hw.maxsps:.0f}")
        return out, v

    def correr(self, p, estricto=True):
        """Envía p (N,3) a 50 Hz en lazo abierto y registra encoders. Devuelve (registro, t_unix_inicio)."""
        pasos, vmax = self.pasos(p, estricto)
        hw, comp = self.hw, self.comp
        comp._comprobar_paro()
        hw.estado()
        if hw.activo or hw.paro_seg:
            raise RuntimeError("STM32 en movimiento o con alarma.")
        lat = .060
        antes = time.monotonic()
        hw.mover_pasos(pasos[0], round(lat * 1000))
        t_cola = time.monotonic()
        origen = (antes + t_cola) / 2 + lat
        epoch = time.time() + (origen - time.monotonic())
        reg = []
        abajo, arriba = hw_c_lim(self, pasos)
        for j in range(1, len(p) + 1):
            comp._esperar(t_cola + (j - 1) * DT - time.monotonic())
            if time.monotonic() > origen + (j - 1) * DT:
                raise RuntimeError("el ciclo perdió el horizonte de envío")
            if j < len(p):
                hw.mover_pasos(pasos[j], round(DT * 1000))
            enc = hw.encoders()
            ahora = (time.monotonic()) - origen
            fk = comp.sensor.fk(enc["c"])
            if fk is None or not np.isfinite(fk).all():
                raise RuntimeError("cinemática directa no válida")
            reg.append((ahora, *p[min(j - 1, len(p) - 1)], *(fk * 1000), *enc["c"], *enc["e"]))
            if VIVO is not None:
                if j % 2 == 0:
                    VIVO.fk_pts.append((float(fk[0] * 1000), float(fk[1] * 1000)))
                if VIVO.parar_pedido():
                    comp.parar()
                    raise RuntimeError("PARO pedido desde el visor")
            if np.any(enc["c"] < abajo) or np.any(enc["c"] > arriba) or np.max(np.abs(enc["e"])) > UMBRAL_E:
                raise RuntimeError(f"pérdida de pasos / encoder fuera de margen (e = {np.round(enc['e'], 0).tolist()})")
            if j % 5 == 1:
                comp._salud(hw, False)
        comp._esperar(origen + len(p) * DT - .03 - time.monotonic())
        comp._salud(hw, False)
        self.pos = p[-1].copy()
        return np.array(reg), epoch, vmax


def hw_c_lim(b, pasos):
    c = b.comp.cfg.a_cuentas(b.comp.cfg.de_pasos(pasos)) if hasattr(b.comp.cfg, "de_pasos") else None
    if c is None:
        c = pasos * b.comp.cfg.cpp
    return c.min(axis=0) - 60, c.max(axis=0) + 60


def perfil_trapecio(L, v, a):
    """Abscisa s(t) de un trapecio de velocidad (muestras cada DT) para recorrer L a velocidad v con aceleración a."""
    tr = v / a
    if v * tr > L:
        v = np.sqrt(L * a)
        tr = v / a
    tc = (L - v * tr) / v
    T = 2 * tr + tc
    t = np.arange(0, T + DT, DT)
    s = np.where(t < tr, .5 * a * t ** 2, np.where(t < tr + tc, .5 * a * tr ** 2 + v * (t - tr),
                                                   L - .5 * a * np.maximum(T - t, 0) ** 2))
    s[-1] = L
    return s


def linea(p0, p1, v=V_APROX, a=A_APROX):
    L = float(np.linalg.norm(p1 - p0))
    if L < 1e-6:
        return np.array([p1])
    s = perfil_trapecio(L, v, a)
    return p0 + np.outer(s / L, p1 - p0)


def circulo(centro, R, v, vueltas):
    """Círculo a velocidad constante v con rampa de subida y de bajada (cosenoidal) y `vueltas` vueltas a régimen."""
    Tr = max(.3, v / 800.)
    L_rampa = .5 * v * Tr
    L = vueltas * 2 * np.pi * R
    T = 2 * Tr + L / v
    t = np.arange(0, T + DT, DT)
    s = np.zeros_like(t)
    for i, ti in enumerate(t):
        if ti < Tr:
            s[i] = v * (ti / 2 - Tr / (2 * np.pi) * np.sin(np.pi * ti / Tr))
        elif ti < Tr + L / v:
            s[i] = L_rampa + v * (ti - Tr)
        else:
            u = min(ti - Tr - L / v, Tr)
            s[i] = L_rampa + L + v * (u / 2 + Tr / (2 * np.pi) * np.sin(np.pi * u / Tr))
    th = s / R
    p = np.c_[centro[0] + R * np.cos(th), centro[1] + R * np.sin(th), np.full_like(th, centro[2])]
    return p, Tr, T - Tr   # (puntos, fin de la rampa de subida, inicio de la rampa de bajada)


def ajuste_circulo(xy):
    """Círculo por mínimos cuadrados algebraicos: (radio, cx, cy, RMS del residuo radial) en mm."""
    A = np.c_[2 * xy[:, 0], 2 * xy[:, 1], np.ones(len(xy))]
    sol, *_ = np.linalg.lstsq(A, (xy ** 2).sum(1), rcond=None)
    cx, cy = sol[0], sol[1]
    R = float(np.sqrt(sol[2] + cx ** 2 + cy ** 2))
    res = np.hypot(xy[:, 0] - cx, xy[:, 1] - cy) - R
    return R, float(cx), float(cy), float(np.sqrt((res ** 2).mean()))


def lado(L, v, a):
    """Abscisa s(t) de un lado de longitud L: parte y termina en reposo, rampas cosenoidales (aceleración pico a).
    Devuelve (muestras s, velocidad pico efectiva)."""
    v = min(v, np.sqrt(2 * a * L / np.pi) * .999)
    Tr = np.pi * v / (2 * a)
    Lr = .5 * v * Tr
    Tc = (L - 2 * Lr) / v
    T = 2 * Tr + Tc
    t = np.arange(0, T + DT, DT)
    s = np.empty_like(t)
    for i, ti in enumerate(t):
        if ti < Tr:
            s[i] = v * (ti / 2 - Tr / (2 * np.pi) * np.sin(np.pi * ti / Tr))
        elif ti < Tr + Tc:
            s[i] = Lr + v * (ti - Tr)
        else:
            u = min(ti - Tr - Tc, Tr)
            s[i] = Lr + v * Tc + v * (u / 2 + Tr / (2 * np.pi) * np.sin(np.pi * u / Tr))
    s[-1] = L
    return s, v


def cuadrado(centro, lado_mm, v, vueltas, a=4000.):
    """Cuadrado de lado `lado_mm`: cada lado parte y termina en reposo (v es la velocidad PICO de cada lado)."""
    h = lado_mm / 2
    vert = np.array([[-h, -h], [h, -h], [h, h], [-h, h], [-h, -h]]) + np.asarray(centro[:2])
    trozos, vpico = [], v
    for _ in range(vueltas):
        for k in range(4):
            s, vpico = lado(lado_mm, v, a)
            d = (vert[k + 1] - vert[k]) / lado_mm
            xy = vert[k] + np.outer(s, d)
            trozos.append(xy[1:] if trozos else xy)
    xy = np.vstack(trozos)
    p = np.c_[xy, np.full(len(xy), centro[2])]
    return p, 0.0, (len(p) - 1) * DT, vpico


def distancia_a_trayecto(pts, trayecto):
    """Distancia de cada punto (N,2) al trayecto (polilínea (M,2), densificada a ~0,5 mm)."""
    seg = np.linalg.norm(np.diff(trayecto, axis=0), axis=1)
    n = np.maximum(1, np.ceil(seg / .5).astype(int))
    densa = np.vstack([trayecto[i] + np.outer(np.linspace(0, 1, k, endpoint=False), trayecto[i + 1] - trayecto[i]) for i, k in enumerate(n)])
    return np.sqrt(((pts[:, None, :] - densa[None, :, :]) ** 2).sum(2)).min(1)


def analizar_camara(t, x, y, det, epoch, t_ini, t_fin, modelo, z, reg, poligono=None):
    w_all = (t >= epoch + t_ini) & (t <= epoch + t_fin)
    out = dict(cuadros_regimen=int(w_all.sum()))
    if w_all.sum() < 5:
        return out
    dw = det[w_all]
    huecos, run = 0, 0
    for d in dw:
        run = 0 if d else run + 1
        huecos = max(huecos, run)
    out.update(deteccion_pct=round(100 * float(dw.mean()), 1), huecos_max_cuadros=int(huecos))
    ok = w_all & det
    if ok.sum() >= 8:
        mm = modelo.px_a_robot(x[ok], y[ok], z)
        tc = t[ok] - epoch
        mejor = None
        for lag in np.arange(-.4, .401, .01):
            e = mm - np.c_[np.interp(tc - lag, reg[:, 0], reg[:, 4]), np.interp(tc - lag, reg[:, 0], reg[:, 5])]
            r = float(np.sqrt((e ** 2).sum(1).mean()))
            if mejor is None or r < mejor[0]:
                mejor = (r, lag, float(np.linalg.norm(e, axis=1).max()))
        enc = (reg[:, 0] >= t_ini) & (reg[:, 0] <= t_fin)
        if poligono is not None:
            dc = distancia_a_trayecto(mm, poligono)
            de = distancia_a_trayecto(reg[enc][:, 4:6], poligono)
            out["falsas_pct"] = round(float((dc > 6.0).mean() * 100), 1)
            out.update(contorno_camara=dict(rms_mm=round(float(np.sqrt((dc ** 2).mean())), 2), p95_mm=round(float(np.percentile(dc, 95)), 2), max_mm=round(float(dc.max()), 2)),
                       contorno_encoders=dict(rms_mm=round(float(np.sqrt((de ** 2).mean())), 2), p95_mm=round(float(np.percentile(de, 95)), 2), max_mm=round(float(de.max()), 2)))
            np.savetxt(SAL / f"{IDENT}_marcador_mm.csv", np.c_[tc, mm], delimiter=",", header="t_s,x_mm,y_mm", comments="")
            out.update(camara_vs_encoders_rms_mm=round(mejor[0], 2), camara_vs_encoders_max_mm=round(mejor[2], 2), desfase_s=round(mejor[1], 2))
            return out
        Rc, cxc, cyc, rc = ajuste_circulo(mm)
        Re, cxe, cye, re = ajuste_circulo(reg[enc][:, 4:6])
        falsas = float((np.abs(np.hypot(mm[:, 0] - cxe, mm[:, 1] - cye) - Re) > 6.0).mean() * 100)
        out["falsas_pct"] = round(falsas, 1)
        out.update(circulo_camara=dict(radio_mm=round(Rc, 2), centro_mm=[round(cxc, 2), round(cyc, 2)], residuo_rms_mm=round(rc, 2)),
                   circulo_encoders=dict(radio_mm=round(Re, 2), centro_mm=[round(cxe, 2), round(cye, 2)], residuo_rms_mm=round(re, 2)),
                   dif_radio_camara_encoders_mm=round(Rc - Re, 2))
        np.savetxt(SAL / f"{IDENT}_marcador_mm.csv", np.c_[tc, mm], delimiter=",", header="t_s,x_mm,y_mm", comments="")
        out.update(camara_vs_encoders_rms_mm=round(mejor[0], 2), camara_vs_encoders_max_mm=round(mejor[2], 2), desfase_s=round(mejor[1], 2))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--puerto", default="/dev/delta_stm32")
    ap.add_argument("--salida", required=True)
    ap.add_argument("--z", type=float, default=-350.)
    ap.add_argument("--radio", type=float, default=50.)
    ap.add_argument("--vueltas", type=int, default=2)
    ap.add_argument("--velocidades", type=float, nargs="+", default=[300, 350, 400, 425, 450, 465, 475])
    ap.add_argument("--exposiciones", nargs="+", default=["auto"], help="'auto' o valor en unidades de 100 µs (p. ej. 60 = 6 ms)")
    ap.add_argument("--figura", choices=["circulo", "cuadrado"], default="circulo")
    ap.add_argument("--lado", type=float, default=100., help="lado del cuadrado (mm)")
    ap.add_argument("--acel", type=float, default=2000., help="aceleración pico en cada lado del cuadrado (mm/s²)")
    ap.add_argument("--solo-validar", action="store_true")
    ap.add_argument("--vivo", default=None, help="carpeta donde publicar los datos para el visor (visor_vivo.py)")
    a = ap.parse_args()
    salida = Path(a.salida)
    salida.mkdir(parents=True, exist_ok=True)
    modelo = ModeloXY()
    centro = np.array([0., 0., a.z])
    cuad = a.figura == "cuadrado"
    h = a.lado / 2
    poligono = (np.array([[-h, -h], [h, -h], [h, h], [-h, h], [-h, -h]]) + centro[:2]) if cuad else None
    inicio = np.r_[poligono[0], a.z] if cuad else centro + np.array([a.radio, 0., 0.])

    def trayectoria(v):
        """(puntos, t_ini, t_fin, velocidad pico efectiva)"""
        if cuad:
            return cuadrado(centro, a.lado, v, a.vueltas, a.acel)
        p_, ti_, tf_ = circulo(centro, a.radio, v, a.vueltas)
        return p_, ti_, tf_, v
    ses = SesionRobot(a.puerto, salida / "_banco")
    ses.igualar_limites_lazo_abierto(True)
    resumen = []
    cam = V.Camara()
    cam.abrir()
    time.sleep(2)
    global VIVO
    if a.vivo:
        VIVO = Vivo(a.vivo, cam, modelo, a.z, centro, a.radio, None if poligono is None else poligono.tolist())
        VIVO.set(fase="homing", mensaje="Haciendo homing ...")
    try:
        ses.abrir()
        b = Banco(ses)
        print(f"posición tras el homing (FK): {np.round(b.pos, 2).tolist()}; firmware {b.hw.maxsps:.0f} pasos/s", flush=True)
        if a.solo_validar:
            for v in a.velocidades:
                p, _, _, vp = trayectoria(v)
                try:
                    _, vm = b.pasos(p)
                    print(f"v = {v:g} mm/s -> pico de motor {vm:.0f} pasos/s ({100 * vm / b.hw.maxsps:.0f} % del firmware)")
                except ValueError as e:
                    print(f"v = {v:g} mm/s RECHAZADA: {e}")
            return
        ultimo_ok = 0.
        for exp in a.exposiciones:
            if exp == "auto":
                cam.exposicion(True)
            else:
                cam.exposicion(False, float(exp))
            time.sleep(1.5)
            print(f"--- exposición {exp} ---", flush=True)
            for v in a.velocidades:
                ident = f"exp_{exp}_v{v:g}"
                fila = dict(exposicion=exp, v_mm_s=v)
                try:
                    p, t_ini, t_fin, vpico = trayectoria(v)
                    if cuad:
                        t_ini = .15
                    b.pasos(p)                                           # valida antes de mover
                    ap_p = linea(b.pos, inicio)                          # un solo movimiento a velocidad constante
                    b.pasos(ap_p, estricto=False)
                except ValueError as e:
                    fila.update(estado="rechazada", motivo=str(e))
                    resumen.append(fila)
                    print(f"v = {v:g}: RECHAZADA antes de mover: {e}", flush=True)
                    break
                avi, tcsv = salida / f"{ident}.avi", salida / f"{ident}_cuadros.csv"
                try:
                    if VIVO:
                        VIVO.set(fase="aproximacion", v_mm_s=v, exposicion=exp, mensaje=f"Aproximación a {V_APROX:g} mm/s (un solo movimiento)")
                        VIVO.cam_pts.clear(); VIVO.fk_pts.clear()
                    if len(ap_p) > 1:
                        b.correr(ap_p, estricto=False)
                    time.sleep(.5)
                    if VIVO:
                        VIVO.cam_pts.clear(); VIVO.fk_pts.clear()
                        VIVO.set(fase="circulo", mensaje=(f"Cuadrado de {a.lado:g} mm, v pico {vpico:.0f} mm/s, {a.vueltas} vuelta(s)" if cuad else f"Círculo a {v:g} mm/s ({a.vueltas} vueltas)"))
                    cam.grabar(avi)
                    try:
                        reg, epoch, vm = b.correr(p)
                    finally:
                        cam.detener_grabacion(tcsv)
                except Exception as e:
                    fila.update(estado="fallo_robot", motivo=str(e))
                    if VIVO:
                        VIVO.set(fase="error", mensaje=f"FALLO / PARO: {e}")
                    resumen.append(fila)
                    print(f"v = {v:g}: FALLO del robot: {e}", flush=True)
                    break
                t, x, y, det = V.seguir_video(avi, tcsv)
                fila.update(estado="completo", pico_motor_pasos_s=round(float(vm)), pico_motor_pct=round(100 * float(vm) / b.hw.maxsps, 1),
                            e_max_cuentas=round(float(np.abs(reg[:, 10:13]).max()), 1))
                global SAL, IDENT
                SAL, IDENT = salida, ident
                fila.update(analizar_camara(t, x, y, det, epoch, t_ini, t_fin, modelo, a.z, reg, poligono))
                if cuad:
                    fila["v_pico_mm_s"] = round(float(vpico), 1)
                np.savetxt(salida / f"{ident}_encoders.csv", reg, delimiter=",", header="t_s,xr,yr,zr,xfk,yfk,zfk,c1,c2,c3,e1,e2,e3", comments="")
                if cuad:
                    sigue = (fila.get("deteccion_pct", 0) >= 95 and fila.get("huecos_max_cuadros", 99) <= 2
                             and fila.get("contorno_camara", {}).get("rms_mm", 99) <= 3.0 and fila.get("falsas_pct", 100) <= 10.0)
                else:
                    sigue = (fila.get("deteccion_pct", 0) >= 95 and fila.get("huecos_max_cuadros", 99) <= 2
                             and fila.get("circulo_camara", {}).get("residuo_rms_mm", 99) <= 3.0 and fila.get("falsas_pct", 100) <= 10.0 and abs(fila.get("dif_radio_camara_encoders_mm", 99)) <= 5.0)
                fila["camara_sigue"] = bool(sigue)
                resumen.append(fila)
                if VIVO:
                    VIVO.pasadas.append(dict(v=round(float(vpico if cuad else v)), exp=str(exp), motor_pct=fila.get("pico_motor_pct"), deteccion_pct=fila.get("deteccion_pct"),
                                             circ_cam=(fila.get("contorno_camara") or fila.get("circulo_camara") or {}).get("rms_mm", (fila.get("circulo_camara") or {}).get("residuo_rms_mm")), falsas_pct=fila.get("falsas_pct"),
                                             ok=fila.get("camara_sigue")))
                    VIVO.set(fase="pausa", mensaje=f"{(vpico if cuad else v):.0f} mm/s: {'la cámara sigue' if fila.get('camara_sigue') else 'LA CÁMARA YA NO SIGUE'}")
                print(f"v = {v:g}: {json.dumps(fila)}", flush=True)
                if sigue:
                    avi.unlink(missing_ok=True)
                    ultimo_ok = max(ultimo_ok, v)
                # se sigue subiendo aunque la cámara falle: así se ve dónde deja de seguir y si vuelve a hacerlo
    finally:
        (salida / "resumen.json").write_text(json.dumps(dict(creado_utc=datetime.now(timezone.utc).isoformat(), radio_mm=a.radio, figura=a.figura, lado_mm=a.lado, acel_mm_s2=a.acel,
                                                             z_mm=a.z, vueltas=a.vueltas, pasadas=resumen), indent=1))
        if VIVO:
            if VIVO.estado.get("fase") not in ("error",):
                VIVO.set(fase="terminado", mensaje="Prueba terminada.")
            time.sleep(.6)
            VIVO.cerrar()
        cam.cerrar()
        try:
            if ses.hw is not None:
                ses.comp._comprobar_paro()
        except Exception:
            pass
        ses.cerrar()


if __name__ == "__main__":
    main()
