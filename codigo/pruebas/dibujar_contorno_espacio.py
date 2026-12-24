"""Artículo 1 · Base común · Espacio de trabajo real, fase 2b: el robot dibuja el contorno del espacio de trabajo.

Por cada altura z recorre, en lazo cerrado PD -> PI H7 y despacio, el borde del espacio operativo menos un margen:
  centro(z) -> borde a -180° -> vuelta completa (puntos cada 360/NANG grados, parada en cada uno) -> centro(z)
El borde es el del modelo con rótulas a ±30° (medido: ±35-38°) y brazos al menos 115 cuentas por debajo del final
de carrera (margen del banco). Si una referencia no pasa la validación del banco, se agranda el margen 5 mm.

Un solo homing al principio: todas las pasadas se encadenan en la misma conexión (al reabrir el puerto la STM32 vuelve a
fijar el cero de los encoders). Cada pasada empieza en el centro de la altura anterior y baja en vertical.

Uso:  OPENBLAS_NUM_THREADS=1 python3 pruebas/dibujar_contorno_espacio.py --puerto /dev/delta_stm32 --salida DIR [--solo-validar]
"""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys

import numpy as np

CODIGO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(CODIGO), str(CODIGO / "PRUEBAS_CONTORLADORES")]

from comparador import Comparador, ajustes_controlador  # noqa: E402
import cinematica as ds  # noqa: E402
import limites as LIM  # noqa: E402
from resultados import json_atomico  # noqa: E402
from trayectoria import Trayectoria  # noqa: E402

MARGEN_CUENTAS = 115


def lim_operativo(comp):
    lim = dict(comp.lim)
    cpd = comp.cfg.cpp * comp.cfg.pasos_por_rad * math.pi / 180
    lo, hi = lim["theta_lim_deg"]
    lim["theta_lim_deg"] = (math.degrees(ds.THETA0) + MARGEN_CUENTAS / cpd, hi)
    return lim


def contorno(lim, z, margen, nang):
    e = LIM.Espacio(lim, z / 1000, nang=nang)
    if not e.centro_ok:
        return None
    r = np.maximum(e.r * 1000 - margen, 0)
    return np.c_[r * np.cos(e.ang), r * np.sin(e.ang), np.full(nang, z)], float(r.min()), float(r.max())


def trayectoria(z, z_prev, pts, vel):
    centro = [0., 0., z]
    seq = ([[0., 0., z_prev]] if z_prev is not None and z_prev != z else []) + [centro, *pts, pts[0], centro]
    texto = "x_mm,y_mm,z_mm\n" + "\n".join(f"{x:.3f},{y:.3f},{zz:.3f}" for x, y, zz in seq)
    return Trayectoria(dict(figura="puntos", velocidad=vel, puntos=texto))


def evaluar(carpeta):
    import csv
    with (carpeta / "seguimiento.csv").open() as f:
        a = np.array([list(map(float, r.values())) for r in csv.DictReader(f)])
    if not len(a):
        return dict(muestras=0)
    err = np.linalg.norm(a[:, 1:4] - a[:, 4:7], axis=1)
    return dict(muestras=len(a), error_rms_mm=round(float(np.sqrt(np.mean(err ** 2))), 4),
                error_max_mm=round(float(err.max()), 4), cuentas_max=a[:, 7:10].max(axis=0).tolist(),
                cuentas_min=a[:, 7:10].min(axis=0).tolist())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--puerto", default="/dev/delta_stm32")
    ap.add_argument("--salida", required=True)
    ap.add_argument("--alturas", type=float, nargs="+", default=list(np.arange(-250, -451, -20.0)))
    ap.add_argument("--margen", type=float, default=10.0, help="mm hacia dentro del borde operativo")
    ap.add_argument("--vel", type=float, default=40.0, help="mm/s pico por tramo")
    ap.add_argument("--nang", type=int, default=72)
    ap.add_argument("--reintentos-homing", type=int, default=2)
    ap.add_argument("--solo-validar", action="store_true")
    ap.add_argument("--modo", choices=("pd_pi", "cinematica"), default="pd_pi",
                    help="pd_pi = lazo cerrado H7; cinematica = lazo abierto (IK -> pasos, encoders solo registran)")
    a = ap.parse_args()
    salida = Path(a.salida).resolve()
    salida.mkdir(parents=True, exist_ok=True)

    comp = Comparador(a.puerto, salida=salida)
    ajustes = ajustes_controlador(a.modo, {})
    lim = lim_operativo(comp)
    resumen = dict(prueba="espacio_trabajo_fase2b_contorno", creado_utc=datetime.now(timezone.utc).isoformat(),
                   controlador="pd_pi (H7)" if a.modo == "pd_pi" else "cinematica (lazo abierto)", modo=a.modo, ajustes=ajustes, margen_mm=a.margen, vel_mm_s=a.vel, nang=a.nang,
                   lim_operativo=dict(rotulas_deg=lim["codo_vert_lim"], theta_lim_deg=list(lim["theta_lim_deg"]),
                                      margen_cuentas_final=MARGEN_CUENTAS),
                   pasadas=[])
    hw_guardado = {}
    cerrar_real = None
    try:
        # 1) referencias validadas con el banco (IK, márgenes articulares, velocidad, aceleración)
        plan, z_prev = [], None
        for z in a.alturas:
            margen = a.margen
            while True:
                c = contorno(lim, z, margen, a.nang)
                if c is None:
                    print(f"z {z:g}: el centro no es alcanzable; se omite", flush=True)
                    break
                pts, rmin, rmax = c
                try:
                    tr = trayectoria(z, z_prev, pts.tolist(), a.vel)
                    comp._validar(tr, a.modo, ajustes)
                    break
                except ValueError as e:
                    margen += 5
                    if margen > a.margen + 40:
                        raise RuntimeError(f"z {z:g}: no se pudo validar el contorno ({e})")
            if c is None:
                continue
            plan.append(dict(z=z, margen=margen, rmin=rmin, rmax=rmax, tr=tr, pts=pts))
            print(f"validada z {z:g}: margen {margen:g} mm, radio {rmin:.0f}-{rmax:.0f} mm, {tr.duracion:.1f} s", flush=True)
            z_prev = z
        print(f"total {sum(p['tr'].duracion for p in plan)/60:.1f} min de trazado en {len(plan)} alturas", flush=True)
        if a.solo_validar:
            resumen["estado"] = "validado"
            resumen["plan"] = [{k: v for k, v in p.items() if k not in ("tr", "pts")} for p in plan]
            return

        # 2) un solo homing: se reutiliza la conexión entre pasadas
        conectar_original, preparar_original = comp._conectar, comp._preparar

        def conectar(anotaciones):
            if "hw" not in hw_guardado:
                nonlocal cerrar_real
                hw_guardado["hw"] = conectar_original(anotaciones)
                cerrar_real = comp.enlace.cerrar
                hw_guardado["enlace"] = comp.enlace
                comp.enlace.cerrar = lambda: None  # no bajar DTR entre pasadas
            comp.enlace = hw_guardado["enlace"]
            return hw_guardado["hw"]

        def preparar(hw, ini, resumen_pasada):
            if not hw_guardado.get("homing"):
                preparar_original(hw, ini, resumen_pasada)
                hw_guardado["homing"] = resumen_pasada["homing"]
                return
            resumen_pasada["homing"] = dict(hw_guardado["homing"], reutilizado=True)
            hw.iniciar(comp.lo, comp.hi)
            c = hw.encoders()["c"]
            resumen_pasada["desfase_inicio_cuentas"] = np.round(c - ini).tolist()
            tolerancia = 10 if a.modo == "pd_pi" else 40  # lazo abierto: el rotor queda atrás de los pasos (ángulo de carga)
            if max(abs(c - ini)) > tolerancia:
                raise RuntimeError(f"La pasada no empieza donde terminó la anterior: {c.tolist()} frente a {np.round(ini).tolist()}.")

        comp._conectar, comp._preparar = conectar, preparar

        for i, p in enumerate(plan):
            nombre = f"contorno_{a.modo}_z{p['z']:g}"
            for intento in range(a.reintentos_homing + 1 if i == 0 else 1):
                ident = f"{datetime.now():%Y%m%d_%H%M%S_%f}_{nombre}"
                print(f"[{datetime.now():%H:%M:%S}] {nombre}: radio {p['rmin']:.0f}-{p['rmax']:.0f} mm, "
                      f"{p['tr'].duracion:.1f} s", flush=True)
                comp._ejecutar(p["tr"], a.modo, ajustes, nombre, ident)
                carpeta = salida / ident
                r = json.loads((carpeta / "resumen.json").read_text())
                if r["estado"] == "completo" or "final_no_activado" not in str(r.get("error")):
                    break
                print(f"   homing fallido: {[e for e in r.get('eventos', []) if 'NO alcanzo' in e]}; se reintenta", flush=True)
                # la conexión se reabre para el reintento
                if cerrar_real:
                    cerrar_real()
                hw_guardado.clear()
            np.savetxt(carpeta / "contorno_referencia.csv", p["pts"], delimiter=",", header="x_mm,y_mm,z_mm", comments="")
            ev = evaluar(carpeta)
            fila = dict(nombre=nombre, id=ident, z_mm=float(p["z"]), margen_mm=p["margen"], radio_min_mm=round(p["rmin"], 1),
                        radio_max_mm=round(p["rmax"], 1), estado=r["estado"], error=r.get("error"),
                        huecos_cola=r.get("huecos_cola"), **ev)
            resumen["pasadas"].append(fila)
            print(f"   -> {fila}", flush=True)
            if r["estado"] != "completo":
                break
        ok = len(resumen["pasadas"]) == len(plan) and all(x["estado"] == "completo" for x in resumen["pasadas"])
        resumen["estado"] = "completo" if ok else "incompleto"
    except BaseException as e:  # incluye la interrupción manual (Ctrl+C): se cierra igual
        resumen["estado"] = "interrumpido" if isinstance(e, KeyboardInterrupt) else "incompleto"
        resumen["error"] = f"{type(e).__name__}: {e}"
    finally:
        resumen.setdefault("estado", "incompleto")
        hw = hw_guardado.get("hw")
        if hw is not None:
            try:
                hw.parar()
                if hw.lazo:
                    hw.lazo_cerrado(False)
            except Exception as e:
                resumen["error_cierre"] = str(e)
        if cerrar_real:
            cerrar_real()
        comp.enlace = None
        comp.cerrar()
        json_atomico(salida / "resumen_contorno.json", resumen)
        print(f"[{datetime.now():%H:%M:%S}] fin: {resumen['estado']} {resumen.get('error', '')}", flush=True)


if __name__ == "__main__":
    main()
