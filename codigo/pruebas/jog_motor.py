"""Artículo 1 · Paso 0.3: mueve UN motor en pasos de pocos grados a órdenes de Claude, SIN homing, mientras el operador lee el celular.

Requiere el firmware de prueba con REQUIRE_HOMING=0 (codigo/firmware_prueba_sinhoming), que permite Z (declarar la posición actual como cero).
Una sola conexión. Los drivers arrancan deshabilitados (el operador coloca el brazo a mano en la posición inicial). Comandos: se escribe una
línea en DIR/CMD; el servidor la borra, la ejecuta y escribe DIR/RESP.json (y agrega una fila a DIR/jog.csv):
    sujetar            habilita los drivers (E 1: sujetan TODOS los brazos donde estén), declara cero (Z) y fija los límites del motor
    bajar G            baja G grados el motor (máx. 15 por orden); subir G  sube G grados (no pasa del cero)
    mover N            lo mismo en pasos (negativo = bajar)
    leer               solo lee los encoders
    volver             regresa al cero (la posición inicial) y se queda sujetando
    soltar             deshabilita los drivers (¡el brazo puede caer!)
    motor K            cambia de motor (solo con los drivers soltados) → luego «sujetar»
    salir              termina (si sigue sujetando, primero vuelve al cero y suelta)
Límite: el motor puede ir de 0 a -LIMITE pasos (bajar = pasos negativos) y no pasa del cero hacia arriba.
Nota: según el firmware, abrir/cerrar el puerto no cambia ENA (los drivers siguen sujetando); aun así, sujeta el brazo antes de «soltar» o «salir».
Uso: python3 jog_motor.py --salida DIR [--motor 1] [--limite-grados 90] [--puerto /dev/delta_stm32|sim]
"""
import argparse
import csv
import json
from datetime import datetime, timezone
from pathlib import Path
import sys
import time

import numpy as np

CODIGO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(CODIGO), str(CODIGO / "PRUEBAS_CONTORLADORES")]
from comparador import Comparador  # noqa: E402

PASOS_REV = 25000
MAX_GRADOS_ORDEN = 15.0
VEL_GRADOS_S = 6.0      # velocidad media del movimiento
S = lambda u: u ** 3 * (10 + u * (-15 + 6 * u))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--puerto", default="/dev/delta_stm32")
    ap.add_argument("--salida", required=True)
    ap.add_argument("--motor", type=int, default=1)
    ap.add_argument("--limite-grados", type=float, default=90.0)
    ap.add_argument("--max-s", type=float, default=7200.0)
    a = ap.parse_args()
    ppg = PASOS_REV / 360.0
    salida = Path(a.salida).resolve()
    salida.mkdir(parents=True, exist_ok=True)
    cmd, resp = salida / "CMD", salida / "RESP.json"
    cmd.unlink(missing_ok=True)

    def escribir(**kw):
        d = dict(t_utc=datetime.now(timezone.utc).isoformat(), **kw)
        tmp = resp.with_suffix(".tmp")
        tmp.write_text(json.dumps(d))
        tmp.replace(resp)
        print(d, flush=True)

    comp = Comparador(a.puerto, salida=salida / "_banco")
    hw = None
    est = dict(m=a.motor - 1, acum=0.0, sujeto=False, c0=np.zeros(3))
    nuevo = not (salida / "jog.csv").exists()
    f = (salida / "jog.csv").open("a", newline="")
    w = csv.writer(f)
    if nuevo:
        w.writerow(("t_utc", "orden", "motor", "pasos_acum", "grados_acum", "c1", "c2", "c3", "e1", "e2", "e3"))

    def leer():
        q = [hw.encoders() for _ in range(50)]
        return np.median([x["c"] for x in q], axis=0), np.median([x["e"] for x in q], axis=0)

    def registrar(orden):
        c, e = leer()
        w.writerow((datetime.now(timezone.utc).isoformat(), orden, est["m"] + 1, round(est["acum"]), round(est["acum"] / ppg, 3),
                    *c.round(1), *e.round(1)))
        f.flush()
        return c, e

    def mover(n):
        m, acum = est["m"], est["acum"]
        nuevo_acum = acum + n
        lim = a.limite_grados * ppg
        if not est["sujeto"]:
            raise ValueError("los drivers no están sujetando (usa «sujetar»)")
        if nuevo_acum > 0.5 or nuevo_acum < -lim - 0.5:
            raise ValueError(f"saldría del rango [-{lim:.0f}, 0] pasos (quedaría en {nuevo_acum:.0f})")
        if abs(n) >= 1:
            dur = max(0.5, abs(n) / ppg / VEL_GRADOS_S)
            k = int(dur / 0.02)
            for j in range(1, k + 1):
                comp._comprobar_paro()
                obj = np.zeros(3)
                obj[m] = acum + n * S(j / k)
                hw.mover_pasos(obj, 20)
            time.sleep(1.5)
        est["acum"] = nuevo_acum

    def sujetar():
        hw.estado()
        if hw.activo:
            raise ValueError("la STM32 se está moviendo")
        hw.habilitar(True)
        if not hw.ena:
            raise RuntimeError("no se habilitaron los drivers")
        time.sleep(0.5)
        hw._cmd("Z")
        m = est["m"]
        lo, hi = [0, 0, 0], [0, 0, 0]
        lo[m] = -int(round(a.limite_grados * ppg))
        hw._cmd("L " + " ".join(f"{lo[i]} {hi[i]}" for i in range(3)))
        hw.estado()
        hw.q = hw.pos.copy()
        est["acum"], est["sujeto"] = 0.0, True
        est["c0"], _ = leer()

    try:
        escribir(fase="conectando")
        hw = comp._conectar([])
        comp.enlace.limpiar()
        hw.consultar_version()
        hw.estado()
        if hw.activo or hw.lazo or hw.paro_seg:
            raise RuntimeError("Estado inicial de la STM32 incompatible.")
        c, e = registrar("inicio")
        escribir(fase="listo", motor=est["m"] + 1, sujeto=hw.ena, cuentas=c.round(1).tolist(),
                 mensaje="Conectado, sin mover nada. Coloca el brazo a mano y pide «sujetar».")
        t0 = time.monotonic()
        while time.monotonic() - t0 < a.max_s:
            if not cmd.exists():
                time.sleep(.1)
                continue
            linea = cmd.read_text().strip()
            cmd.unlink(missing_ok=True)
            p = linea.split()
            if not p:
                continue
            try:
                o = p[0]
                if o == "sujetar":
                    sujetar()
                elif o in ("bajar", "subir"):
                    g = abs(float(p[1]))
                    if g > MAX_GRADOS_ORDEN:
                        raise ValueError(f"orden de {g:.1f}° > {MAX_GRADOS_ORDEN}°")
                    mover((-1 if o == "bajar" else 1) * g * ppg)
                elif o == "mover":
                    n = float(p[1])
                    if abs(n) > MAX_GRADOS_ORDEN * ppg:
                        raise ValueError(f"orden de {n:.0f} pasos > {MAX_GRADOS_ORDEN * ppg:.0f}")
                    mover(n)
                elif o == "volver":
                    k = max(1, int(np.ceil(abs(est["acum"]) / (MAX_GRADOS_ORDEN * ppg))))
                    for _ in range(k):
                        mover(-est["acum"] / (k - _))
                elif o == "soltar":
                    hw.parar()
                    hw.habilitar(False)
                    est["sujeto"] = False
                elif o == "motor":
                    if est["sujeto"]:
                        raise ValueError("primero «soltar»")
                    est["m"] = int(p[1]) - 1
                elif o == "salir":
                    if est["sujeto"]:
                        mover(-est["acum"])
                        hw.habilitar(False)
                        est["sujeto"] = False
                    escribir(fase="fin")
                    break
                elif o != "leer":
                    raise ValueError(f"comando desconocido: {linea}")
                c, e = registrar(linea)
                escribir(fase="ok", orden=linea, motor=est["m"] + 1, sujeto=est["sujeto"], pasos_acum=round(est["acum"]),
                         grados_acum=round(est["acum"] / ppg, 2), cuentas=c.round(1).tolist(), cuentas_desde_sujetar=(c - est["c0"]).round(1).tolist(),
                         error_seg=e.round(1).tolist())
            except Exception as ex:      # un error de una orden NO cierra la sesión: cerrar el puerto soltaría los drivers y el brazo caería
                try:
                    hw.parar()
                except Exception:
                    pass
                escribir(fase="error_orden", orden=linea, error=f"{type(ex).__name__}: {ex}", pasos_acum=round(est["acum"]))
    except Exception as ex:
        escribir(fase="error", error=f"{type(ex).__name__}: {ex}", pasos_acum=round(est["acum"]))
    finally:
        f.close()
        if hw is not None:
            try:
                hw.parar()
            except Exception:
                pass
        try:
            comp.enlace.cerrar()
        except Exception:
            pass


if __name__ == "__main__":
    main()
