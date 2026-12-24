"""Pruebas del Artículo 1. Cada función crea su carpeta Prueba# y guarda ahí todo (meta.json, CSV, resumen)."""
import csv
import json
import math
from pathlib import Path
import shutil
import time

import numpy as np

import almacen
from almacen import Prueba, json_atomico
import vision as V

CALIB = almacen.ARTICULO / "00_base_comun" / "calibracion_camara"
Z_FIGURAS = -350.0


class Detenido(Exception):
    pass


def csv_guardar(ruta, columnas, filas):
    with open(ruta, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(columnas)
        w.writerows(filas)


def csv_leer(ruta):
    with open(ruta) as f:
        return np.array([list(map(float, r.values())) for r in csv.DictReader(f)])


# ---------- calibración de la cámara guardada ----------
def cargar_calibracion(z=Z_FIGURAS):
    cal = dict(K=None, dist=None, H=None, px_por_mm=None, z=z)
    ri = CALIB / "intrinseca.json"
    if ri.exists():
        d = json.loads(ri.read_text())
        cal["K"], cal["dist"] = np.array(d["K"]), np.array(d["distorsion"])
    rh = CALIB / f"homografia_z{z:g}.json"
    if rh.exists():
        d = json.loads(rh.read_text())
        cal["H"], cal["px_por_mm"] = np.array(d["H"]), d["px_por_mm"]
    return cal


def a_mm(cal, x, y):
    """Píxeles -> mm del plano del robot. Sin homografía devuelve None."""
    if cal["H"] is None:
        return None
    pts = np.c_[x, y].astype(np.float64)
    if cal["K"] is not None:
        pts = V.cv2.undistortPoints(pts.reshape(-1, 1, 2), cal["K"], cal["dist"], P=cal["K"]).reshape(-1, 2)
    return V.cv2.perspectiveTransform(pts.reshape(-1, 1, 2), cal["H"]).reshape(-1, 2)


def marcador_mediana(ctx, n=10, timeout=5.0):
    """Mediana de n detecciones en cuadros nuevos. Devuelve (x, y, desviación px, n_válidas) o None."""
    xs, ys, t = [], [], 0.
    fin = time.time() + timeout
    while len(xs) < n and time.time() < fin:
        f, t = ctx.camara.esperar_cuadro_nuevo(t, .5)
        if f is None:
            continue
        d = V.detectar(f)
        if d:
            xs.append(d["x"])
            ys.append(d["y"])
    if len(xs) < max(3, n // 2):
        return None
    return float(np.median(xs)), float(np.median(ys)), float(np.hypot(np.std(xs), np.std(ys))), len(xs)


def exigir_camara(ctx):
    if not ctx.camara.abierta:
        raise RuntimeError("Activa la cámara en la pestaña Cámara.")


# ---------- 1. ruido de la cámara en reposo ----------
def prueba_ruido_camara(ctx, segundos=10):
    exigir_camara(ctx)
    p = Prueba("camara_ruido_reposo", dict(segundos=segundos, exposicion=ctx.exposicion()))
    cal = cargar_calibracion()
    filas, t = [], 0.
    n_cuadros = 0
    t_ini = time.time()
    while time.time() - t_ini < segundos:
        if ctx.parar.is_set():
            p.cerrar("detenida")
            raise Detenido()
        f, t = ctx.camara.esperar_cuadro_nuevo(t, .5)
        if f is None:
            continue
        n_cuadros += 1
        d = V.detectar(f)
        filas.append((t, d["x"] if d else "", d["y"] if d else ""))
    csv_guardar(p.dir / "marcador.csv", ("t_unix_s", "x_px", "y_px"), filas)
    xy = np.array([(r[1], r[2]) for r in filas if r[1] != ""], float)
    res = dict(cuadros=n_cuadros, fps_medido=round(n_cuadros / segundos, 2),
               deteccion_pct=round(100 * len(xy) / max(n_cuadros, 1), 1))
    if len(xy) > 5:
        res.update(std_x_px=float(xy[:, 0].std()), std_y_px=float(xy[:, 1].std()))
        mm = a_mm(cal, xy[:, 0], xy[:, 1])
        if mm is not None:
            res.update(std_x_mm=float(mm[:, 0].std()), std_y_mm=float(mm[:, 1].std()))
    p.cerrar("completa", resultado=res)
    ctx.log(f"{p.nombre}: {res}")
    return p


# ---------- 2. repetibilidad del homing ----------
def prueba_homing(ctx, n=10):
    p = Prueba("repetibilidad_homing", dict(homings=n, punto_de_partida_mm=[0, 0, Z_FIGURAS], exposicion=ctx.exposicion()))
    ses = ctx.sesion(p.dir)
    cal = cargar_calibracion()
    filas, fallos = [], 0
    for i in range(n):
        ctx.parar_si()
        ctx.log(f"Homing {i + 1}/{n}: alejando el efector a z = {Z_FIGURAS:g} mm")
        ses.ir_a([0, 0, Z_FIGURAS])
        ctx.parar_si()
        t0 = time.time()
        info, antes, error = ses.rehoming()
        dt = time.time() - t0
        marcador = marcador_mediana(ctx) if ctx.camara.abierta else None
        ok = info is not None
        fallos += not ok
        filas.append((i + 1, int(ok), round(dt, 2), *(antes or ["", "", ""]),
                      *(marcador[:3] if marcador else ["", "", ""]), error or ""))
        ctx.log(f"  {'OK' if ok else 'FALLÓ'} en {dt:.1f} s; cuentas antes del cero: {antes}" + (f"; {error}" if error else ""))
        if not ok:
            # no se puede seguir alejando sin referencia: se reintenta el homing una vez
            ctx.log("  se reintenta el homing")
            info2, antes2, error2 = ses.rehoming()
            if info2 is None:
                p.cerrar("incompleta", error=f"El homing falló dos veces seguidas en la repetición {i + 1}: {error2}")
                break
    csv_guardar(p.dir / "homing.csv", ("n", "ok", "duracion_s", "c1_antes", "c2_antes", "c3_antes",
                                       "marcador_x_px", "marcador_y_px", "marcador_desv_px", "error"), filas)
    ok = [f for f in filas if f[1] == 1]
    res = dict(homings_pedidos=n, homings_ok=len(ok), fallos=fallos)
    a = np.array([f[3:6] for f in ok if f[3] != ""], float)
    if len(a):
        res["cuentas_antes_media"] = a.mean(axis=0).round(2).tolist()
        res["cuentas_antes_std"] = a.std(axis=0).round(2).tolist()
        res["cuentas_antes_rango"] = (a.max(axis=0) - a.min(axis=0)).tolist()
    px = np.array([f[6:8] for f in ok if f[6] != ""], float)
    if len(px) > 1:
        res["marcador_std_px"] = px.std(axis=0).round(3).tolist()
        res["marcador_rango_px"] = (px.max(axis=0) - px.min(axis=0)).round(3).tolist()
        if cal["px_por_mm"]:
            res["marcador_std_mm"] = (px.std(axis=0) / cal["px_por_mm"]).round(4).tolist()
    if p.meta["estado"] == "en curso":
        p.cerrar("completa", resultado=res)
    else:
        p.actualizar(resultado=res)
    ctx.log(f"{p.nombre}: {res}")
    return p


# ---------- 3. PPR del encoder ----------
def prueba_ppr(ctx, pasos=3125, repeticiones=3):
    """Los tres motores bajan a la vez `pasos` pasos (1/8 de vuelta por defecto: el efector solo desciende) y se cuentan las
    cuentas del encoder. Esperado: pasos * 8000 / 25000 con un encoder de 2000 PPR (x4); con 600 PPR serían 2400 por vuelta."""
    p = Prueba("ppr_encoder", dict(pasos=pasos, repeticiones=repeticiones))
    ses = ctx.sesion(p.dir)
    hw, comp = ses.hw, ses.comp
    pasos_rev = comp.cfg.pasos_rev
    if np.any(pasos > -np.asarray(hw.lo, float)):
        raise ValueError(f"{pasos} pasos exceden el límite blando {hw.lo.tolist()}; usa menos pasos.")
    filas = []
    n = 150
    s = lambda u: u ** 3 * (10 + u * (-15 + 6 * u))
    for r in range(repeticiones):
        for sentido, (a, b) in (("bajar", (0., -float(pasos))), ("subir", (-float(pasos), 0.))):
            ctx.parar_si()
            hw.estado()
            c0 = np.median([hw.encoders()["c"] for _ in range(5)], axis=0)
            ctx.log(f"Repetición {r + 1}/{repeticiones}: {sentido} {pasos} pasos con los tres motores")
            for j in range(1, n + 1):
                comp._comprobar_paro()
                hw.mover_pasos(np.full(3, a + (b - a) * s(j / n)), 20)
            comp._esperar(2.0)
            hw.estado()
            c1 = np.median([hw.encoders()["c"] for _ in range(7)], axis=0)
            dc = c1 - c0
            cpp = dc / (b - a)
            filas.append((r + 1, sentido, b - a, *dc, *cpp, *(cpp * pasos_rev), *hw.pos))
            ctx.log(f"   Δcuentas {dc.round(1).tolist()} -> cuentas/vuelta {np.round(cpp * pasos_rev, 1).tolist()}")
    csv_guardar(p.dir / "ppr.csv", ("repeticion", "sentido", "pasos", "dc1", "dc2", "dc3", "cpp1", "cpp2", "cpp3",
                                    "cuentas_vuelta1", "cuentas_vuelta2", "cuentas_vuelta3", "pos_fw1", "pos_fw2", "pos_fw3"), filas)
    cv = np.abs(np.array([f[9:12] for f in filas], float))
    media = cv.mean(axis=0)
    res = dict(pasos_por_vuelta=pasos_rev, cuentas_por_vuelta_media=media.round(1).tolist(),
               cuentas_por_vuelta_std=cv.std(axis=0).round(2).tolist(),
               ppr_equivalente=(media / 4).round(1).tolist(),
               compatible_con=["8000 (2000 PPR x4)" if abs(m - 8000) < 80 else "2400 (600 PPR x4)" if abs(m - 2400) < 25 else f"otro ({m:.0f})" for m in media])
    p.cerrar("completa", resultado=res)
    ctx.log(f"{p.nombre}: {res}")
    return p


# ---------- 4. escala y plano de la cámara (homografía píxeles -> mm del robot) ----------
def ajustar_homografia(px, mm, cal, desv_px=None):
    """Homografía píxeles -> mm del robot (con corrección de distorsión si hay intrínsecos). Devuelve (resumen, H)."""
    pxu = px
    if cal["K"] is not None:
        pxu = V.cv2.undistortPoints(px.reshape(-1, 1, 2), cal["K"], cal["dist"], P=cal["K"]).reshape(-1, 2)
    H, _ = V.cv2.findHomography(pxu, mm, 0)
    if H is None or not np.isfinite(H).all() or abs(np.linalg.det(H[:2, :2])) < 1e-12:
        raise RuntimeError("Homografía degenerada: el marcador no se movió en la imagen o los puntos son colineales.")
    proy = V.cv2.perspectiveTransform(pxu.reshape(-1, 1, 2), H).reshape(-1, 2)
    err = np.linalg.norm(proy - mm, axis=1)
    centro = np.array([[pxu[:, 0].mean(), pxu[:, 1].mean()]], np.float64).reshape(1, 1, 2)
    d = 5.0
    ex = V.cv2.perspectiveTransform(centro + [[[d, 0]]], H) - V.cv2.perspectiveTransform(centro, H)
    ey = V.cv2.perspectiveTransform(centro + [[[0, d]]], H) - V.cv2.perspectiveTransform(centro, H)
    px_por_mm = float(2 / (np.linalg.norm(ex) / d + np.linalg.norm(ey) / d))
    res = dict(puntos=len(px), rms_mm=float(np.sqrt(np.mean(err ** 2))), max_mm=float(err.max()), px_por_mm=px_por_mm,
               con_distorsion_corregida=cal["K"] is not None)
    if desv_px is not None:
        res["ruido_marcador_px_mediana"] = float(np.median(desv_px))
    return res, H


def prueba_escala(ctx, z=Z_FIGURAS, paso=35.0, n=4):
    exigir_camara(ctx)
    p = Prueba("camara_escala_plano", dict(z_mm=z, paso_mm=paso, rejilla=n, exposicion=ctx.exposicion()))
    ses = ctx.sesion(p.dir)
    cal = cargar_calibracion(z)
    rej = (np.arange(n) - (n - 1) / 2) * paso
    puntos = [(x, y if i % 2 == 0 else -y) for i, x in enumerate(rej) for y in rej]   # recorrido en serpentina
    filas = []
    for k, (x, y) in enumerate(puntos):
        ctx.parar_si()
        ctx.log(f"Punto {k + 1}/{len(puntos)}: ({x:.1f}, {y:.1f}, {z:g}) mm")
        ses.ir_a([x, y, z])
        ses.comp._esperar(.8)
        fk, c = ses.posicion_fk()
        m = marcador_mediana(ctx, 15)
        if m is None:
            ctx.log("   marcador no detectado; se omite el punto")
            continue
        filas.append((k, x, y, z, *fk, *c, m[0], m[1], m[2]))
    csv_guardar(p.dir / "puntos.csv", ("n", "x_cmd", "y_cmd", "z_cmd", "x_fk", "y_fk", "z_fk", "c1", "c2", "c3",
                                       "px_x", "px_y", "px_desv"), filas)
    a = np.array(filas, float)
    if len(a) < 6:
        p.cerrar("incompleta", error="Menos de 6 puntos con marcador detectado.")
        raise RuntimeError("Menos de 6 puntos con marcador detectado.")
    try:
        res, H = ajustar_homografia(a[:, 10:12], a[:, 4:6], cal, a[:, 12])
    except Exception as e:
        p.cerrar("incompleta", error=str(e))
        raise
    datos = dict(res, z_mm=z, H=H.tolist(), prueba=p.nombre)
    json_atomico(p.dir / f"homografia_z{z:g}.json", datos)
    CALIB.mkdir(parents=True, exist_ok=True)
    json_atomico(CALIB / f"homografia_z{z:g}.json", datos)
    p.cerrar("completa", resultado=res)
    ctx.log(f"{p.nombre}: {res}")
    return p


# ---------- 5. velocidad máxima de los motores y de la cámara ----------
def _secuencia_maxima(lista):
    m = 0
    for ok in lista:
        if not ok:
            break
        m += 1
    return m


def analisis_motores(carpeta, resumen, deriva_max, umbral):
    """Métricas de una pasada a partir de seguimiento.csv (ref y FK de encoders en mm; cuentas y error de seguimiento)."""
    ruta = carpeta / "seguimiento.csv"
    out = dict(estado=resumen.get("estado"), error=resumen.get("error", ""))
    if not ruta.exists():
        return out
    a = csv_leer(ruta)
    if len(a) < 20:
        return out
    dur = resumen["trayectoria"]["duracion_s"]
    err = np.linalg.norm(a[:, 1:4] - a[:, 4:7], axis=1)
    cont = (a[:, 0] >= 0) & (a[:, 0] <= dur)
    e = a[:, 10:13]
    out.update(muestras=len(a), err_fk_rms_mm=round(float(np.sqrt(np.mean(err[cont] ** 2))), 3),
               err_fk_max_mm=round(float(err[cont].max()), 3), e_seg_max_cuentas=round(float(np.abs(e).max()), 1),
               e_seg_max_por_motor=np.abs(e).max(axis=0).round(1).tolist(),
               vel_art_max_cps=round(float(np.abs(a[:, 13:16]).max()), 0),
               deriva_final_cuentas=round(float(np.abs(e[-10:].mean(axis=0) - e[:10].mean(axis=0)).max()), 1))
    out["pierde_pasos"] = bool(out["deriva_final_cuentas"] > deriva_max or out["e_seg_max_cuentas"] > umbral)
    return out


def analisis_camara(t, x, y, det, resumen, cal, ctx_desfase=True, seg=None):
    """Seguimiento óptico durante el recorrido de la pasada."""
    t0 = resumen.get("inicio_referencia_unix_s")
    dur = resumen["trayectoria"]["duracion_s"]
    if t0 is None or not len(t):
        return dict(camara="sin datos")
    w = (t >= t0) & (t <= t0 + dur)
    tw, xw, yw, dw = t[w], x[w], y[w], det[w]
    out = dict(cuadros=int(w.sum()), deteccion_pct=round(100 * float(dw.mean()), 1) if w.sum() else 0.)
    perdidos = np.flatnonzero(~dw)
    huecos, run = 0, 0
    for d in dw:
        run = 0 if d else run + 1
        huecos = max(huecos, run)
    out["huecos_max_cuadros"] = huecos
    if dw.sum() > 10:
        px = np.c_[xw[dw], yw[dw]]
        dpx = np.linalg.norm(np.diff(px, axis=0), axis=1) / np.maximum(np.diff(tw[dw]), 1e-3)
        out["vel_marcador_max_px_s"] = round(float(np.percentile(dpx, 99)), 0)
        (cx, cy), (ma, mb), ang = V.cv2.fitEllipse(px.astype(np.float32))
        th = math.radians(ang)
        u = (px[:, 0] - cx) * math.cos(th) + (px[:, 1] - cy) * math.sin(th)
        v = -(px[:, 0] - cx) * math.sin(th) + (px[:, 1] - cy) * math.cos(th)
        rho = np.sqrt((u / (ma / 2)) ** 2 + (v / (mb / 2)) ** 2)
        out["ajuste_elipse_rms_px"] = round(float(np.sqrt(np.mean(((rho - 1) * (ma + mb) / 4) ** 2))), 2)
        mm = a_mm(cal, px[:, 0], px[:, 1])
        if mm is not None and seg is not None:
            # error de la cámara frente a la referencia del robot, con el desfase temporal que minimiza el RMS
            ts = seg[:, 0] + t0
            ref = seg[:, 4:6]                   # posición por FK de los encoders (mm)
            tc = tw[dw]
            mejor = None
            for desfase in np.arange(-.3, .301, .01):
                r = np.c_[np.interp(tc - desfase, ts, ref[:, 0]), np.interp(tc - desfase, ts, ref[:, 1])]
                rms = float(np.sqrt(np.mean(np.sum((mm - r) ** 2, axis=1))))
                if mejor is None or rms < mejor[0]:
                    mejor = (rms, desfase)
            out["camara_vs_encoders_rms_mm"] = round(mejor[0], 3)
            out["desfase_camara_s"] = round(mejor[1], 2)
    out["camara_sigue"] = bool(out["deteccion_pct"] >= 95 and huecos <= 2)
    return out


def prueba_velocidad(ctx, velocidades, modos, diametro=100., z=Z_FIGURAS, umbral=None, deriva_max=60.,
                     grabar=True, conservar_video=False):
    exigir_camara(ctx) if grabar else None
    umbral = umbral or dict(cinematica=100., pd_pi=40.)
    p = Prueba("velocidad_maxima_motores_camara",
               dict(velocidades_mm_s=velocidades, modos=modos, diametro_mm=diametro, z_mm=z, umbral_seguimiento_cuentas=umbral,
                    deriva_final_max_cuentas=deriva_max, camara=ctx.exposicion(), limites_lazo_abierto_igualados=True))
    import comparador as C
    ses = ctx.sesion(p.dir / "pasadas")
    ses.igualar_limites_lazo_abierto(True)
    cal = cargar_calibracion(z)
    # 1) validar todo antes de mover
    plan, rechazadas = [], []
    for v in sorted(velocidades):
        for modo in modos:
            try:
                tr = ses.trayectoria_circulo(v, diametro, z)
                ses.validar(tr, modo)
                plan.append((v, modo, tr))
            except Exception as e:
                rechazadas.append(dict(velocidad_mm_s=v, modo=modo, motivo=str(e)))
                ctx.log(f"  {modo} a {v:g} mm/s: rechazada por el banco ({e})")
    p.actualizar(rechazadas_por_el_banco=rechazadas)
    fallado = {m: False for m in modos}
    filas, malos = [], 0
    for k, (v, modo, tr) in enumerate(plan):
        if fallado[modo]:
            continue
        ctx.parar_si()
        ident = f"{k + 1:02d}_{modo}_{v:g}mms"
        ctx.log(f"[{k + 1}/{len(plan)}] {modo} a {v:g} mm/s ({tr.duracion:.1f} s de recorrido)")
        C.UMBRAL_SEGUIMIENTO = umbral[modo]
        avi, tcsv = p.dir / "pasadas" / f"{ident}.avi", p.dir / "pasadas" / f"{ident}_cuadros.csv"
        (p.dir / "pasadas").mkdir(exist_ok=True)
        if grabar:
            ctx.camara.grabar(avi)
        try:
            carpeta, res = ses.ejecutar(tr, modo, ident, ident, p.dir / "pasadas")
        finally:
            if grabar:
                ctx.camara.detener_grabacion(tcsv)
        fila = dict(velocidad_mm_s=v, modo=modo, **analisis_motores(carpeta, res, deriva_max, umbral[modo]))
        if grabar and avi.exists():
            ctx.log("   analizando el video ...")
            t, x, y, det = V.seguir_video(avi, tcsv, parar=ctx.parar)
            csv_guardar(carpeta / "marcador_camara.csv", ("t_unix_s", "x_px", "y_px", "detectado"),
                        zip(t, x, y, det.astype(int)))
            seg = csv_leer(carpeta / "seguimiento.csv") if (carpeta / "seguimiento.csv").exists() else None
            fila.update(analisis_camara(t, x, y, det, res, cal, seg=seg))
            if not conservar_video:
                avi.unlink(missing_ok=True)
        filas.append(fila)
        ctx.fila(fila)
        bien = fila.get("estado") == "completo" and not fila.get("pierde_pasos")
        ctx.log(f"   -> {fila}")
        if not bien:
            fallado[modo] = True
            malos += 1
            ctx.log(f"   {modo}: se detiene la subida de velocidad ({fila.get('error') or 'pérdida de pasos / error de seguimiento'}).")
            if res.get("estado") != "completo" and "alarma" in str(res.get("error", "")).lower():
                break
        if all(fallado.values()):
            break
    json_atomico(p.dir / "pasadas.json", filas)
    resumen = {}
    for modo in modos:
        ok_m = [f["velocidad_mm_s"] for f in filas if f["modo"] == modo and f.get("estado") == "completo" and not f.get("pierde_pasos")]
        ok_c = [f["velocidad_mm_s"] for f in filas if f["modo"] == modo and f.get("camara_sigue")]
        resumen[modo] = dict(velocidad_max_motores_ok_mm_s=max(ok_m, default=None),
                             velocidad_max_camara_ok_mm_s=max(ok_c, default=None))
    resumen["limite_util_mm_s"] = {m: min(x for x in (r["velocidad_max_motores_ok_mm_s"], r["velocidad_max_camara_ok_mm_s"]) if x is not None)
                                   if r["velocidad_max_motores_ok_mm_s"] is not None else None for m, r in resumen.items() if isinstance(r, dict)}
    p.cerrar("completa" if filas else "incompleta", resultado=resumen, pasadas=len(filas))
    ctx.log(f"{p.nombre}: {resumen}")
    return p
