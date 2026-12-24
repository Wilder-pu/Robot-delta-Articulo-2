"""Artículo 1 · ejecuta filas del plan (protocolo/plan_corridas.csv o plan_entrenamiento.csv): modo (abierto|cerrado) × figura × velocidad, con cámara.

* Un solo homing por invocación (= una sesión); las corridas se ejecutan en el orden del plan.
* abierto = Comparador «cinematica» (misma trayectoria cartesiana → pasos, lazo abierto); cerrado = «pd_pi» con las ganancias de
  00_base_comun/controlador/ganancias_candidato02.json (la aproximación inicial también las usa: no se usan H7 ni ganancias antiguas).
  Las dos usan el MISMO generador de trayectorias (PRUEBAS_CONTORLADORES/trayectoria.py, quíntica por tramo) y la misma ley de tiempo.
* La cámara graba un AVI con la hora de cada cuadro; después de cada corrida se detecta el marcador, se guarda camara.csv y se calculan
  los errores de contorno (cámara y FK de encoders) contra la referencia, la latencia cámara↔STM32 y la brecha.
* Por corrida se guarda en SALIDA/<id>/: resumen.json, referencia.csv, seguimiento.csv, imu.csv (del Comparador), camara.csv, corrida.json
  (meta: id, fecha, sesión, orden, modo, figura, v, carga, firmware, ganancias, estado, excluida y por qué, observaciones) y metricas.json.
Uso: python3 corrida.py --plan ../../protocolo/plan_entrenamiento.csv --salida DIR [--ids E_001,E_002] [--puerto sim] [--sin-camara]
"""
import argparse
import subprocess, csv, json, sys, time
from datetime import datetime, timezone
from pathlib import Path
import numpy as np

CODIGO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(CODIGO / "interfaz_articulo1"), str(CODIGO), str(CODIGO / "PRUEBAS_CONTORLADORES")]
from robot import SesionRobot  # noqa: E402
from comparador import H7  # noqa: E402
from trayectoria import Trayectoria  # noqa: E402

RAIZ = CODIGO.parent
GAN = RAIZ / "00_base_comun/controlador/ganancias_candidato02.json"
FIGURAS = dict(circulo_R50=dict(figura="circulo", tamano=100), cuadrado_100=dict(figura="cuadrado", tamano=100), hexagono_100=dict(figura="hexagono", tamano=100),
               estrella_R50=dict(figura="estrella", tamano=100))   # pentagrama de un trazo inscrito en una circunferencia de R = 50 mm
MODOS = dict(abierto="cinematica", cerrado="pd_pi", mpc_sin_imu="mpc_sin_imu", mpc_imu="mpc_imu")


def dist_a_polilinea(P, R):
    """Distancia (mm) de cada punto de P (n,2) a la polilínea R (m,2)."""
    A, B = R[:-1], R[1:]; AB = B - A; L2 = np.maximum((AB ** 2).sum(1), 1e-12)
    out = np.empty(len(P))
    for i in range(0, len(P), 200):
        p = P[i:i + 200, None, :]
        t = np.clip(((p - A) * AB).sum(2) / L2, 0, 1)
        out[i:i + 200] = np.sqrt((((A + t[..., None] * AB) - p) ** 2).sum(2)).min(1)
    return out


def estadisticos(d):
    d = np.asarray(d)
    return dict(rms=round(float(np.sqrt(np.mean(d ** 2))), 4), p95=round(float(np.percentile(d, 95)), 4), max=round(float(d.max()), 4), n=int(len(d))) if len(d) else None


def detectar_video(avi, tiempos, salida, V, modelo, z):
    import cv2
    cap = cv2.VideoCapture(str(avi)); t = np.genfromtxt(tiempos, delimiter=",", names=True)["t_unix_s"]
    filas, k, malos = [], 0, 0
    while True:
        ok, f = cap.read()
        if not ok or k >= len(t): break
        d = V.detectar(f, exigir_cuadrado=True)
        if d: filas.append((k, t[k], d["x"], d["y"], d["radio"]))
        else:
            filas.append((k, t[k], np.nan, np.nan, np.nan))
            if malos < 6: cv2.imwrite(str(salida / f"fallo_{k:05d}.jpg"), f); malos += 1
        k += 1
    cap.release()
    a = np.array(filas, float)
    mm = np.full((len(a), 2), np.nan); ok = np.isfinite(a[:, 2])
    if ok.any(): mm[ok] = modelo.px_a_robot(a[ok, 2], a[ok, 3], z)
    with open(salida / "camara.csv", "w", newline="") as fh:
        w = csv.writer(fh); w.writerow(("cuadro", "t_unix_s", "u_px", "v_px", "radio_px", "x_mm", "y_mm")); w.writerows(np.c_[a, mm])
    return np.c_[a[:, 1], mm], float(ok.mean()) if len(a) else 0.0


def metricas(carpeta, cam, det_frac, epoch, dur):
    ref = np.genfromtxt(carpeta / "referencia.csv", delimiter=",", names=True)
    seg = np.genfromtxt(carpeta / "seguimiento.csv", delimiter=",", names=True)
    R = np.c_[ref["x_mm"], ref["y_mm"]]
    m = (seg["t_s"] >= 0) & (seg["t_s"] <= dur)
    fk = np.c_[seg["enc_x_mm"], seg["enc_y_mm"]][m]; tf = seg["t_s"][m]
    k = np.where(seg["t_s"] >= 0)[0][0] if (seg["t_s"] >= 0).any() else 0
    E = np.c_[seg["e1"], seg["e2"], seg["e3"]]
    perdida = dict(e_inicio_cuentas=E[k].round(1).tolist(), e_fin_cuentas=E[-1].round(1).tolist(), e_max_abs_cuentas=np.abs(E[k:]).max(0).round(1).tolist(),
                   variacion_en_corrida_cuentas=(E[-1] - E[k]).round(1).tolist(),
                   nota="e = error de seguimiento de la STM32 (en lazo abierto: pasos mandados × cuentas/paso − encoder); variacion = cuentas ganadas/perdidas durante la corrida")
    out = dict(error_seguimiento_stm32=perdida, contorno_fk_mm=estadisticos(dist_a_polilinea(fk, R)), seguimiento_temporal_fk_mm=estadisticos(np.hypot(seg["ref_x_mm"][m] - seg["enc_x_mm"][m], seg["ref_y_mm"][m] - seg["enc_y_mm"][m])),
               deteccion_fraccion=round(det_frac, 4))
    if cam is not None and len(cam):
        tc = cam[:, 0] - epoch; ok = np.isfinite(cam[:, 1]) & (tc >= 0) & (tc <= dur)
        if ok.sum() > 10:
            C = cam[ok, 1:3]; out["contorno_camara_mm"] = estadisticos(dist_a_polilinea(C, R))
            out["huecos_camara_en_movimiento"] = int(((tc >= 0) & (tc <= dur)).sum() - ok.sum())
            # latencia cámara↔STM32: desfase que mejor alinea la posición de la cámara con la FK de los encoders (±200 ms)
            mejor = None
            for lag in np.arange(-0.2, 0.2001, 0.005):
                fx = np.interp(tc[ok] - lag, tf, fk[:, 0]); fy = np.interp(tc[ok] - lag, tf, fk[:, 1])
                e = np.sqrt(np.mean((C[:, 0] - fx) ** 2 + (C[:, 1] - fy) ** 2))
                if mejor is None or e < mejor[1]: mejor = (lag, e)
            out["latencia_camara_s"] = round(float(mejor[0]), 3); out["error_camara_vs_fk_alineado_mm_rms"] = round(float(mejor[1]), 4)
            if out["contorno_camara_mm"] and out["contorno_fk_mm"]:
                out["brecha_contorno_rms_mm"] = round(out["contorno_camara_mm"]["rms"] - out["contorno_fk_mm"]["rms"], 4)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--plan", required=True); ap.add_argument("--salida", required=True); ap.add_argument("--ids", default="")
    ap.add_argument("--puerto", default="/dev/delta_stm32"); ap.add_argument("--sin-camara", action="store_true")
    ap.add_argument("--sin-homing-por-corrida", action="store_true", help="NO hace homing antes de cada corrida (por defecto sí lo hace)")
    ap.add_argument("--nota", default="", help="texto libre que se guarda en sesion.json (p. ej. temperatura de los motores)")
    ap.add_argument("--sesion", type=int, default=0, help="solo las filas de esa sesión"); ap.add_argument("--verificar-xy", action="store_true", help="comprueba 5 puntos de la calibración XY antes de empezar")
    a = ap.parse_args()
    filas = list(csv.DictReader(open(a.plan)))
    if a.ids: filas = [f for f in filas if f["id"] in a.ids.split(",")]
    if a.sesion: filas = [f for f in filas if int(f["sesion"]) == a.sesion]
    salida = Path(a.salida).resolve(); salida.mkdir(parents=True, exist_ok=True)
    gan = {k: v for k, v in json.loads(GAN.read_text()).items() if k != "nota"}
    H7.update(gan)                                   # la aproximación y el modo cerrado usan SOLO el candidato (mismo dict que ve robot.py)
    import vision as V
    from plano_camara import ModeloXY
    cam = None
    if not a.sin_camara:
        cam = V.Camara(); cam.abrir(); cam.exposicion(True); time.sleep(1.5)
    modelo = ModeloXY()
    ses = SesionRobot(a.puerto, salida / "_banco"); ses.igualar_limites_lazo_abierto(True)
    registro = []
    try:
        ses.abrir()
        if a.verificar_xy and cam is not None:
            d = []
            for (x, y) in ((0, 0), (40, 40), (-40, 40), (-40, -40), (40, -40)):
                fk, _ = ses.ir_a((x, y, -350.0)); time.sleep(1.0)
                fk, _ = ses.posicion_fk(); xs, ys, ult = [], [], 0.0
                for _ in range(15):
                    fr, ult = cam.esperar_cuadro_nuevo(ult, 1.0)
                    det = V.detectar(fr, exigir_cuadrado=True) if fr is not None else None
                    if det: xs.append(det["x"]); ys.append(det["y"])
                if len(xs) < 8: raise RuntimeError(f"verificación XY: marcador no visible en ({x},{y})")
                m = modelo.px_a_robot(np.median(xs), np.median(ys), -350.0)[0]; d.append(m - fk[:2])
            d = np.array(d); sesgo = d.mean(0); rms = float(np.sqrt((d ** 2).sum(1).mean()))
            ver = dict(puntos=5, sesgo_mm=sesgo.round(3).tolist(), sesgo_modulo_mm=round(float(np.hypot(*sesgo)), 3), rms_mm=round(rms, 3), diferencias_mm=d.round(3).tolist())
            (salida / f"verificacion_xy_{filas[0]['id']}.json").write_text(json.dumps(ver, indent=1)); print("Verificación XY:", ver["sesgo_mm"], "RMS", ver["rms_mm"], flush=True)
            # Decisión 18/12/2026: la relación cámara–robot se traslada ~1 mm entre sesiones (causa sin determinar); la forma del modelo se
            # mantiene y se corrige con una traslación (x, y) medida en estos 5 puntos. Se aborta si la traslación es > 3 mm o si el residuo
            # tras corregir es > 0,7 mm RMS (entonces el desfase no es una traslación y hay que recalibrar).
            resid = float(np.sqrt(((d - sesgo) ** 2).sum(1).mean()))
            ver.update(offset_aplicado_mm=(-sesgo).round(3).tolist(), residuo_rms_tras_corregir_mm=round(resid, 3))
            (salida / f"verificacion_xy_{filas[0]['id']}.json").write_text(json.dumps(ver, indent=1)); print("  residuo tras corregir (RMS mm):", round(resid, 3), flush=True)
            if np.hypot(*sesgo) > 3.0 or resid > 0.7: raise RuntimeError(f"La calibración XY cambió (sesgo {sesgo.round(2).tolist()} mm, residuo {resid:.2f} mm): recalibrar antes de la sesión.")
            modelo.offset_mm = -sesgo
        for f in filas:
            ident = f["id"]; modo = f["modo"]; z = float(f["z_mm"])
            prev = salida / ident / "corrida.json"
            if prev.exists() and json.loads(prev.read_text()).get("estado") == "completo":
                print(f"== {ident}: ya completa, se omite ==", flush=True); continue
            tr = Trayectoria(dict(FIGURAS[f["figura"]], velocidad=float(f["v_mm_s"]), x=0, y=0, z=z))
            print(f"== {ident}: {modo} {f['figura']} {f['v_mm_s']} mm/s ==", flush=True)
            original = tr
            if f.get("ilc_de"):                                            # corrección aprendida de una corrida anterior de esta sesión
                previa = salida / f"{f['ilc_de']}_u.npz"; f["correccion"] = str(salida / f"{ident}_u.npz")
                subprocess.run([sys.executable, str(Path(__file__).with_name("ilc_imu.py")), str(salida / f["ilc_de"]), "--salida", f["correccion"]]
                               + (["--previa", str(previa)] if previa.exists() else []) + (["--sin-imu"] if f["ilc"] == "enc" else []), check=True)
                import correccion
                tr = correccion.corregida(tr, f["correccion"])
            homing_corrida = None
            if not a.sin_homing_por_corrida and registro:                # la primera corrida ya viene del homing de abrir()
                ses.comp.enlace = ses.enlace                              # el Comparador suelta el enlace al terminar cada corrida; se vuelve a enganchar
                for intento in (1, 2):
                    info, antes, err = ses.rehoming()
                    if info is not None: break
                    print(f"  homing fallido ({err}); intento {intento}", flush=True)
                if info is None: raise RuntimeError(f"El homing previo a {ident} falló dos veces: {err}")
                homing_corrida = dict(cuentas_antes_del_cero=antes, intentos=intento)
            avi = salida / f"{ident}.avi"; tim = salida / f"{ident}_tiempos.csv"
            vieja = salida / ident                                       # restos de una corrida a medias: si la carpeta existe, no se ejecuta y se lee su resumen viejo
            if vieja.exists():
                vieja.rename(salida / f"{ident}_interrumpida_{datetime.now():%Y%m%d_%H%M%S}")
            if cam is not None: cam.grabar(avi)
            carpeta, res = ses.ejecutar(tr, MODOS[modo], f"{ident} {modo} {f['figura']} {f['v_mm_s']}", ident, salida)
            if cam is not None: cam.detener_grabacion(tim)
            meta = dict(f, creado_utc=datetime.now(timezone.utc).isoformat(), estado=res.get("estado"), error=res.get("error"), firmware=res.get("firmware"),
                        ganancias_pedidas=gan if modo != "abierto" else None, ganancias_leidas=res.get("ganancias"), huecos_cola=res.get("huecos_cola"),
                        excluida=(f.get("tipo") == "entrenamiento"), motivo_exclusion=("corrida de entrenamiento" if f.get("tipo") == "entrenamiento" else ""),
                        homing=res.get("homing"), homing_previo_corrida=homing_corrida, observaciones="")
            met = {}
            if res.get("estado") == "completo":
                epoch = res["inicio_referencia_unix_s"]; camdat, frac = (None, 0.0)
                if f.get("correccion"):
                    correccion.restaurar_referencia(carpeta, original)
                if cam is not None:
                    camdat, frac = detectar_video(avi, tim, carpeta, V, modelo, z)
                    if frac >= 0.95:
                        avi.unlink(missing_ok=True)          # se conserva el AVI solo si la detección falló
                met = metricas(carpeta, camdat, frac, epoch, tr.duracion)
                print("  ", json.dumps({k: (v if not isinstance(v, dict) else {kk: v[kk] for kk in ("rms", "p95", "max") if kk in v}) for k, v in met.items() if k != "error_seguimiento_stm32"}), flush=True)
            else:
                print("  INCOMPLETA:", res.get("error"), flush=True)
            (carpeta / "corrida.json").write_text(json.dumps(meta, indent=1, default=str)); (carpeta / "metricas.json").write_text(json.dumps(met, indent=1))
            registro.append(dict(id=ident, estado=meta["estado"], **{k: met.get(k) for k in ("contorno_fk_mm", "contorno_camara_mm", "latencia_camara_s", "brecha_contorno_rms_mm", "deteccion_fraccion")}))
            if res.get("estado") != "completo":
                print("Se detiene la sesión tras una corrida incompleta.", flush=True); break
            time.sleep(3)
    finally:
        (salida / f"sesion_{filas[0]['id']}.json").write_text(json.dumps(dict(plan=a.plan, ganancias=gan, nota=a.nota, homing_por_corrida=not a.sin_homing_por_corrida, corridas=registro, terminado_utc=datetime.now(timezone.utc).isoformat()), indent=1, default=str))
        if cam is not None: cam.cerrar()
        try: ses.cerrar()
        except Exception: pass


if __name__ == "__main__":
    main()
