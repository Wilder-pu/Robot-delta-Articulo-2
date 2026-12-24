"""Artículo 1 · Base común · Espacio de trabajo real, fase 2: verificación automática del volumen de pruebas.

Volumen aprobado el 14/12/2026: figuras en z = -350 mm y cubo ISO 9283 de 150 mm centrado en (0, 0, -350) mm.
Cada pasada usa el banco de ensayos (homing, aproximación con H7, lazo cerrado PD -> PI H7) y se guarda con sus CSV:
  1. cubo:   las 8 esquinas del cubo y los 5 puntos ISO (P1..P5), con parada en cada vértice, a VEL_PUNTOS mm/s
  2-4. círculos de 100 mm de radio en z = -275, -350 y -425 mm, a VEL_CIRCULOS mm/s
Para cada pasada se evalúa el error FK frente a la referencia en todo el recorrido y en la llegada a cada vértice.

Uso:  OPENBLAS_NUM_THREADS=1 python3 pruebas/verificar_espacio_trabajo.py --puerto /dev/delta_stm32 --salida DIR [--solo-validar]
"""
import argparse
import csv
from datetime import datetime, timezone
import json
from pathlib import Path
import sys

import numpy as np

CODIGO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(CODIGO), str(CODIGO / "PRUEBAS_CONTORLADORES")]

from comparador import Comparador, ajustes_controlador  # noqa: E402
from resultados import json_atomico  # noqa: E402
from trayectoria import Trayectoria  # noqa: E402

ZC, LADO = -350.0, 150.0
VEL_PUNTOS, VEL_CIRCULOS = 50.0, 50.0
ALTURAS_CIRCULO = (-275.0, -350.0, -425.0)
RADIO_CIRCULO = 100.0
TOL_VERTICE_MM = 0.5     # error FK admitido 0,3 s después de llegar a cada vértice


def puntos_cubo():
    h = LADO / 2
    c = lambda x, y, z: (x * h, y * h, ZC + z * h)  # noqa: E731
    iso = lambda x, y, z: (x * .8 * h, y * .8 * h, ZC + z * .8 * h)  # noqa: E731
    nombres_puntos = [
        ("P1", (0, 0, ZC)),
        ("C1", c(-1, -1, -1)), ("C2", c(1, -1, -1)), ("C3", c(1, 1, -1)), ("C4", c(-1, 1, -1)), ("C1", c(-1, -1, -1)),
        ("C5", c(-1, -1, 1)), ("C6", c(1, -1, 1)), ("C7", c(1, 1, 1)), ("C8", c(-1, 1, 1)), ("C5", c(-1, -1, 1)),
        ("P5", iso(-1, -1, 1)), ("P4", iso(1, 1, 1)), ("P3", iso(1, 1, -1)), ("P2", iso(-1, -1, -1)), ("P1", (0, 0, ZC)),
    ]
    texto = "x_mm,y_mm,z_mm\n" + "\n".join(f"{x:.3f},{y:.3f},{z:.3f}" for _, (x, y, z) in nombres_puntos)
    return [n for n, _ in nombres_puntos], texto


def pasadas():
    nombres, texto = puntos_cubo()
    lista = [("cubo_iso", dict(figura="puntos", velocidad=VEL_PUNTOS, puntos=texto), nombres)]
    for z in ALTURAS_CIRCULO:
        lista.append((f"circulo_r{RADIO_CIRCULO:g}_z{z:g}",
                      dict(figura="circulo", velocidad=VEL_CIRCULOS, tamano=2 * RADIO_CIRCULO, x=0, y=0, z=z), None))
    return lista


def evaluar(carpeta, tr, nombres):
    """Error FK por pasada y en la llegada a cada vértice (0,3 s después del instante de llegada, aún en reposo)."""
    with (carpeta / "seguimiento.csv").open() as f:
        filas = [list(map(float, r.values())) for r in csv.DictReader(f)]
    if not filas:
        return dict(muestras=0)
    a = np.array(filas)
    t, ref, fk, c = a[:, 0], a[:, 1:4], a[:, 4:7], a[:, 7:10]
    err = np.linalg.norm(ref - fk, axis=1)
    d = dict(muestras=len(a), error_rms_mm=float(np.sqrt(np.mean(err ** 2))), error_max_mm=float(err.max()),
             cuentas_min=c.min(axis=0).tolist(), cuentas_max=c.max(axis=0).tolist())
    if nombres:
        vert = []
        for nombre, tv, pv in zip(nombres, tr.t_seg, tr.vertices):
            # el siguiente segmento arranca en tv; el instante tv es la llegada y salida (parada instantánea)
            k = int(np.argmin(np.abs(t - tv)))
            vert.append(dict(punto=nombre, ref_mm=np.round(pv, 2).tolist(), fk_mm=np.round(fk[k], 3).tolist(),
                             error_mm=round(float(np.linalg.norm(fk[k] - pv)), 3), t_s=round(float(t[k]), 3)))
        d["vertices"] = vert
        d["error_vertices_max_mm"] = max(v["error_mm"] for v in vert)
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--puerto", default="/dev/delta_stm32")
    ap.add_argument("--salida", required=True)
    ap.add_argument("--solo-validar", action="store_true", help="solo comprueba las referencias (no mueve el robot)")
    ap.add_argument("--pasadas", nargs="*", help="nombres de las pasadas a ejecutar (por defecto, todas)")
    ap.add_argument("--reintentos-homing", type=int, default=2,
                    help="reintentos si el homing falla por final_no_activado (cada intento queda archivado)")
    a = ap.parse_args()
    salida = Path(a.salida).resolve()
    salida.mkdir(parents=True, exist_ok=True)
    comp = Comparador(a.puerto, salida=salida)
    ajustes = ajustes_controlador("pd_pi", {})
    resumen = dict(prueba="espacio_trabajo_fase2_verificacion", creado_utc=datetime.now(timezone.utc).isoformat(),
                   volumen=dict(z_figuras_mm=ZC, cubo_lado_mm=LADO, cubo_centro_mm=[0, 0, ZC]),
                   controlador="pd_pi (H7)", ajustes=ajustes, pasadas=[])
    try:
        plan = []
        for nombre, datos, vertices in pasadas():
            tr = Trayectoria(datos)
            comp._validar(tr, "pd_pi", ajustes)  # IK, márgenes articulares (cuentas <= -115), velocidad y aceleración
            plan.append((nombre, tr, vertices))
            print(f"validada {nombre}: {tr.duracion:.1f} s", flush=True)
        if a.solo_validar:
            resumen["estado"] = "validado"
            return
        if a.pasadas:
            plan = [x for x in plan if x[0] in a.pasadas]
        for nombre, tr, vertices in plan:
            intentos_homing = []
            for intento in range(a.reintentos_homing + 1):
                ident = f"{datetime.now():%Y%m%d_%H%M%S_%f}_{nombre}"
                print(f"[{datetime.now():%H:%M:%S}] pasada {nombre} ({tr.duracion:.1f} s), intento {intento + 1}", flush=True)
                comp._ejecutar(tr, "pd_pi", ajustes, nombre, ident)
                carpeta = salida / ident
                r = json.loads((carpeta / "resumen.json").read_text())
                if r["estado"] == "completo" or "final_no_activado" not in str(r.get("error")):
                    break
                fallo = [e for e in r.get("eventos", []) if "NO alcanzo" in e]
                intentos_homing.append(dict(id=ident, error=r.get("error"), eventos=fallo))
                print(f"   homing fallido ({fallo}); se reintenta", flush=True)
            ev = evaluar(carpeta, tr, vertices)
            json_atomico(carpeta / "verificacion.json", ev)
            fila = dict(nombre=nombre, id=ident, estado=r["estado"], error=r.get("error"),
                        huecos_cola=r.get("huecos_cola"), homing_fallidos=intentos_homing,
                        **{k: v for k, v in ev.items() if k != "vertices"})
            resumen["pasadas"].append(fila)
            print(f"   -> {fila}", flush=True)
            if r["estado"] != "completo":
                break
        ok = (len(resumen["pasadas"]) == len(plan) and all(p["estado"] == "completo" for p in resumen["pasadas"]))
        resumen["estado"] = "completo" if ok else "incompleto"
    except Exception as e:
        resumen["estado"] = "incompleto"
        resumen["error"] = f"{type(e).__name__}: {e}"
    finally:
        comp.cerrar()
        json_atomico(salida / "resumen_fase2.json", resumen)
        print(f"[{datetime.now():%H:%M:%S}] fin: {resumen['estado']} {resumen.get('error', '')}", flush=True)


if __name__ == "__main__":
    main()
