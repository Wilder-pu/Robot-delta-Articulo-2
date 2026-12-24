#!/usr/bin/env python3
"""Artículo 1 · Fase 4 (pruebas 02 «vueltas» y 04 «ISO 9283»). Mismo flujo que corrida.py (homing antes de cada corrida, cámara, formato único),
con las trayectorias de trayectorias_fase4.py. No toca corrida.py (congelado).
Salida por corrida (SALIDA/<id>/): lo de corrida.py + vueltas.csv (02) o llegadas.csv (04) + analisis_fase4.json.
Uso: python3 corrida_fase4.py --prueba 02|04 --plan ../../protocolo/plan_fase4_0X_*.csv --salida DIR [--ids ..] [--puerto sim] [--sin-camara] [--verificar-xy] [--nota ".."]
Umbral de seguridad: 40 cuentas (Fase 3); SOLO en la prueba 04 en lazo abierto es 80 (decisión del usuario 20/12/2026: la discrepancia pasos–encoder del M2
depende de la postura y pasa de 40 en la esquina (−60,−60); se declara en el artículo). La ventana del firmware (W 120) sigue activa. Si se supera, la sesión se detiene.
"""
import argparse, csv, json, sys, time
from datetime import datetime, timezone
from pathlib import Path
import numpy as np

AQUI = Path(__file__).resolve().parent
sys.path[:0] = [str(AQUI)]
import corrida as C                                      # detectar_video, MODOS, GAN, H7, SesionRobot (sin ejecutar main)
import comparador as CM   # umbral de seguimiento (módulo congelado; se fija aquí por corrida, no se edita)
from trayectorias_fase4 import TrayectoriaVueltas, TrayectoriaPuntoAPunto, TrayectoriaEstres
from robot import SesionRobot
from datetime import datetime  # noqa: F811


def _tomar(seg, cam, epoch, t0, t1, ventana=None):
    """Medianas en [t0, t1] (s desde el inicio de la referencia): FK de encoders (x,y,z) y cámara (x,y)."""
    m = (seg["t_s"] >= t0) & (seg["t_s"] <= t1)
    fk = [float(np.median(seg[k][m])) for k in ("enc_x_mm", "enc_y_mm", "enc_z_mm")] if m.any() else [np.nan] * 3
    e = [float(np.median(seg[k][m])) for k in ("e1", "e2", "e3")] if m.any() else [np.nan] * 3
    cx = cy = np.nan
    if cam is not None and len(cam):
        tc = cam[:, 0] - epoch; ok = np.isfinite(cam[:, 1]) & (tc >= t0) & (tc <= t1)
        if ok.sum() >= 3: cx, cy = float(np.median(cam[ok, 1])), float(np.median(cam[ok, 2]))
    return fk, e, (cx, cy)


def analizar_vueltas(carpeta, tr, cam, epoch):
    seg = np.genfromtxt(carpeta / "seguimiento.csv", delimiter=",", names=True)
    filas = []
    for k in range(tr.vueltas + 1):
        tk = k * tr.t_vuelta; fk, e, c = _tomar(seg, cam, epoch, tk - 0.08, tk + 0.08) if k < tr.vueltas else _tomar(seg, cam, epoch, tk - 0.08, tk + 0.4)
        filas.append((k, round(tk, 3), *np.round(e, 2), *np.round(fk, 3), *np.round(c, 3)))
    cab = ("vuelta", "t_s", "e1", "e2", "e3", "fk_x_mm", "fk_y_mm", "fk_z_mm", "cam_x_mm", "cam_y_mm")
    with open(carpeta / "vueltas.csv", "w", newline="") as f: w = csv.writer(f); w.writerow(cab); w.writerows(filas)
    A = np.array(filas, float); n = np.arange(len(A))
    res = dict(vueltas=tr.vueltas)
    for j, nom in enumerate(("e1", "e2", "e3")):
        col = A[:, 2 + j]; res[f"{nom}_cuentas_vuelta0"] = float(col[0]); res[f"{nom}_cuentas_vuelta{tr.vueltas}"] = float(col[-1])
        res[f"deriva_{nom}_cuentas_por_vuelta"] = float(np.polyfit(n, col, 1)[0])
    for nom, ix in (("fk_x", 5), ("fk_y", 6), ("cam_x", 8), ("cam_y", 9)):
        col = A[:, ix]; ok = np.isfinite(col)
        if ok.sum() > 3: res[f"deriva_{nom}_mm_por_vuelta"] = float(np.polyfit(n[ok], col[ok], 1)[0]); res[f"desplazamiento_total_{nom}_mm"] = float(col[ok][-1] - col[ok][0])
    return res


def analizar_puntos(carpeta, tr, cam, epoch):
    seg = np.genfromtxt(carpeta / "seguimiento.csv", delimiter=",", names=True)
    filas = []
    for (c, punto, t0, t1) in tr.esperas:
        if c < 0: continue
        fk, e, cm = _tomar(seg, cam, epoch, t0 + 0.4, t1 - 0.02)
        filas.append((c + 1, punto, *tr.P[punto - 1].round(3), *np.round(fk, 3), *np.round(cm, 3), *np.round(e, 2)))
    cab = ("ciclo", "punto", "cmd_x_mm", "cmd_y_mm", "cmd_z_mm", "fk_x_mm", "fk_y_mm", "fk_z_mm", "cam_x_mm", "cam_y_mm", "e1", "e2", "e3")
    with open(carpeta / "llegadas.csv", "w", newline="") as f: w = csv.writer(f); w.writerow(cab); w.writerows(filas)
    return dict(llegadas=len(filas))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--prueba", required=True, choices=["02", "03", "04", "05", "06"]); ap.add_argument("--plan", required=True); ap.add_argument("--salida", required=True)
    ap.add_argument("--ids", default=""); ap.add_argument("--puerto", default="/dev/delta_stm32"); ap.add_argument("--sin-camara", action="store_true")
    ap.add_argument("--verificar-xy", action="store_true"); ap.add_argument("--nota", default="")
    a = ap.parse_args()
    filas = list(csv.DictReader(open(a.plan)))
    if a.ids: filas = [f for f in filas if f["id"] in a.ids.split(",")]
    salida = Path(a.salida).resolve(); salida.mkdir(parents=True, exist_ok=True)
    gan = {k: v for k, v in json.loads(C.GAN.read_text()).items() if k != "nota"}; C.H7.update(gan)
    if a.prueba == "03":   # estrés: los límites del controlador congelado (vmax 2500 cuentas/s ≈ 480 mm/s, slew 40000) impiden la referencia; se suben solo para la 03 (a declarar)
        C.H7.update(vmax=5000, slew=110000); CM.LAZO["slew"] = (CM.LAZO["slew"][0], 1000, 110000); CM.LAZO["vmax"] = (CM.LAZO["vmax"][0], 500, 5000); gan = dict(gan, vmax=5000, slew=110000)
    import vision as V
    from plano_camara import ModeloXY
    cam = None
    if not a.sin_camara: cam = V.Camara(); cam.abrir(); cam.exposicion(True); time.sleep(1.5)
    modelo = ModeloXY()
    ses = SesionRobot(a.puerto, salida / "_banco"); ses.igualar_limites_lazo_abierto(True)
    registro = []
    saturados = set()          # prueba 03: (modo, réplica) que ya superó el umbral; no se sube más la velocidad en esa serie
    if a.prueba == "03":       # ventana del firmware 300 (la de comparador es 120 y cortaría antes que el umbral de 200 cuentas)
        import delta_fisico as DF
        _conf = DF.Fisico.configurar_encoders
        def _conf300(self, ventana=200, *args, **kw): return _conf(self, 300, *args, **kw)
        DF.Fisico.configurar_encoders = _conf300
    try:
        ses.abrir()
        if a.verificar_xy and cam is not None:                       # igual que corrida.py, con los puntos hasta ±60 mm (zona de la prueba 04)
            d = []
            for (x, y) in ((0, 0), (60, 60), (-60, 60), (-60, -60), (60, -60)):
                ses.ir_a((x, y, -350.0)); time.sleep(1.0)
                fk, _ = ses.posicion_fk(); xs, ys, ult = [], [], 0.0
                for _ in range(15):
                    fr, ult = cam.esperar_cuadro_nuevo(ult, 1.0)
                    det = V.detectar(fr, exigir_cuadrado=True) if fr is not None else None
                    if det: xs.append(det["x"]); ys.append(det["y"])
                if len(xs) < 8: raise RuntimeError(f"verificación XY: marcador no visible en ({x},{y})")
                d.append(modelo.px_a_robot(np.median(xs), np.median(ys), -350.0)[0] - fk[:2])
            d = np.array(d); sesgo = d.mean(0); resid = float(np.sqrt(((d - sesgo) ** 2).sum(1).mean()))
            ver = dict(sesgo_mm=sesgo.round(3).tolist(), residuo_rms_tras_corregir_mm=round(resid, 3), diferencias_mm=d.round(3).tolist())
            (salida / "verificacion_xy.json").write_text(json.dumps(ver, indent=1)); print("Verificación XY:", ver, flush=True)
            if np.hypot(*sesgo) > 3.0 or resid > 0.7: raise RuntimeError("La calibración XY cambió: recalibrar antes de la sesión.")
            modelo.offset_mm = -sesgo
        for f in filas:
            ident, modo, v = f["id"], f["modo"], float(f["v_mm_s"])
            prev = salida / ident / "corrida.json"
            if prev.exists() and json.loads(prev.read_text()).get("estado") == "completo":
                print(f"== {ident}: ya completa, se omite ==", flush=True); continue
            if a.prueba == "03" and (modo, f["replica"]) in saturados:
                print(f"== {ident}: se omite ({modo}, réplica {f['replica']} ya superó el umbral a menor velocidad) ==", flush=True); continue
            if a.prueba in ("02", "05", "06"): tr = TrayectoriaVueltas(v, 100.0, int(f["vueltas"]))
            elif a.prueba == "03": tr = TrayectoriaEstres(v, 100.0, int(f["vueltas"]))
            else: tr = TrayectoriaPuntoAPunto(v, int(f["ciclos"]), float(f["espera_s"]))
            print(f"== {ident}: {modo} {a.prueba} v={v:g} ({tr.duracion:.0f} s) ==", flush=True)
            if a.prueba in ("05", "06") and cam is not None:   # pruebas 05/06: exposición por corrida (unidades de 100 µs; 0 = automática)
                (cam.exposicion(True) if int(f["exp_100us"]) == 0 else cam.exposicion(False, int(f["exp_100us"]))); time.sleep(1.0)
            homing_c = None
            if registro:
                ses.comp.enlace = ses.enlace
                for intento in (1, 2):
                    info, antes, err = ses.rehoming()
                    if info is not None: break
                if info is None: raise RuntimeError(f"El homing previo a {ident} falló dos veces: {err}")
                homing_c = dict(cuentas_antes_del_cero=antes, intentos=intento)
            umbral = 200 if a.prueba == "03" else (80 if (a.prueba == "04" and modo == "abierto") else 40)
            CM.UMBRAL_SEGUIMIENTO = umbral; meta_umbral = umbral
            avi = salida / f"{ident}.avi"; tim = salida / f"{ident}_tiempos.csv"
            if cam is not None: cam.grabar(avi)
            carpeta, res = ses.ejecutar(tr, C.MODOS[modo], f"{ident} {modo} fase4_{a.prueba} {v:g}", ident, salida)
            if cam is not None: cam.detener_grabacion(tim)
            meta = dict(f, prueba=a.prueba, umbral_seguimiento_cuentas=umbral, creado_utc=datetime.now(timezone.utc).isoformat(), estado=res.get("estado"), error=res.get("error"), firmware=res.get("firmware"),
                        ganancias_pedidas=gan if modo == "cerrado" else None, ganancias_leidas=res.get("ganancias"), homing=res.get("homing"), homing_previo_corrida=homing_c,
                        excluida=False, motivo_exclusion="", observaciones="")
            an = {}
            if res.get("estado") == "completo":
                epoch = res["inicio_referencia_unix_s"]; camdat, frac = None, 0.0
                if cam is not None:
                    camdat, frac = C.detectar_video(avi, tim, carpeta, V, modelo, -350.0)
                    if frac >= 0.95: avi.unlink(missing_ok=True)
                an = (analizar_puntos if a.prueba == "04" else analizar_vueltas)(carpeta, tr, camdat, epoch); an["deteccion_fraccion"] = round(frac, 4)
                seg = np.genfromtxt(carpeta / "seguimiento.csv", delimiter=",", names=True)
                an["e_max_abs_cuentas"] = [float(np.nanmax(np.abs(seg[k]))) for k in ("e1", "e2", "e3")]
                print("  ", json.dumps({k: (round(x, 3) if isinstance(x, float) else x) for k, x in an.items() if not isinstance(x, list)}), flush=True)
                if max(an["e_max_abs_cuentas"]) > umbral: meta["observaciones"] = f"superó {umbral} cuentas"
            else:
                print("  INCOMPLETA:", res.get("error"), flush=True)
            (carpeta / "corrida.json").write_text(json.dumps(meta, indent=1, default=str)); (carpeta / "analisis_fase4.json").write_text(json.dumps(an, indent=1))
            registro.append(dict(id=ident, estado=meta["estado"], analisis=an))
            if a.prueba == "03":   # estrés: superar el umbral o frenar el firmware es el resultado; se sigue con las demás series
                if res.get("estado") != "completo" or (an and max(an.get("e_max_abs_cuentas", [0])) > umbral):
                    saturados.add((modo, f["replica"])); print(f"  umbral/paro en {ident}: no se sube más la velocidad en ({modo}, réplica {f['replica']}).", flush=True)
                time.sleep(3); continue
            if res.get("estado") != "completo": print("Se detiene la sesión tras una corrida incompleta.", flush=True); break
            if an and max(an.get("e_max_abs_cuentas", [0])) > umbral: print(f"Umbral de {umbral} cuentas superado: se detiene la sesión (resultado, no error).", flush=True); break
            time.sleep(3)
    finally:
        (salida / "sesion.json").write_text(json.dumps(dict(plan=a.plan, prueba=a.prueba, ganancias=gan, nota=a.nota, corridas=registro, terminado_utc=datetime.now(timezone.utc).isoformat()), indent=1, default=str))
        if cam is not None:
            if a.prueba in ("05", "06"): cam.exposicion(True)
            cam.cerrar()
        try: ses.cerrar()
        except Exception: pass


if __name__ == "__main__": main()
