"""Artículo 1 · Calibración de planos a varias alturas: homing, aproximación al centro, y registro manual de z.

Una sola conexión (el cero de los encoders se pierde al cerrar el puerto). Secuencia:
  1. Homing y nada más (el robot se queda en los finales, sujetando). Estado «esperando_LISTO».
  2. Cuando aparece LISTO (el operador sujeta el efector) se deshabilitan los drivers y se registran los encoders.
  3. Cada archivo MARCA (se borra al leerlo; su texto es la etiqueta) guarda la mediana de 1 s de la FK en marcas.csv.
  4. FIN termina. Los drivers quedan deshabilitados.
Uso: OPENBLAS_NUM_THREADS=1 python3 medir_altura_plano.py --puerto /dev/delta_stm32 --salida DIR
"""
import argparse
import csv
from datetime import datetime, timezone
from pathlib import Path
import sys
import time

import numpy as np

CODIGO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(CODIGO), str(CODIGO / "PRUEBAS_CONTORLADORES")]
from comparador import Comparador  # noqa: E402
from resultados import json_atomico  # noqa: E402

CENTRO_MM = np.array([0., 0., -255.94])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--puerto", default="/dev/delta_stm32")
    ap.add_argument("--salida", required=True)
    ap.add_argument("--max-s", type=float, default=1800.0)
    a = ap.parse_args()
    salida = Path(a.salida).resolve()
    salida.mkdir(parents=True, exist_ok=True)
    listo, fin, marca = salida / "LISTO", salida / "FIN", salida / "MARCA"
    for f in (listo, fin, marca):
        f.unlink(missing_ok=True)

    def estado(fase, **kw):
        d = dict(fase=fase, t_utc=datetime.now(timezone.utc).isoformat(), **kw)
        json_atomico(salida / "estado.json", d)
        print(f"[{d['t_utc'][11:19]}] {fase} {kw or ''}", flush=True)

    comp = Comparador(a.puerto, salida=salida / "_banco")
    hw, eventos, p_home = None, [], None
    marcas = (salida / "marcas.csv").open("w", newline="")
    wm = csv.writer(marcas)
    wm.writerow(("etiqueta", "t_utc", "dx_mm", "dy_mm", "dz_mm", "x_abs_mm", "y_abs_mm", "z_abs_mm", "c1", "c2", "c3"))
    try:
        estado("conectando")
        hw = comp._conectar(eventos)
        comp.enlace.limpiar()
        hw.consultar_version()
        hw.estado()
        if hw.activo or hw.lazo or hw.paro_seg:
            raise RuntimeError("Estado inicial de la STM32 incompatible.")
        estado("homing")
        info = comp._hacer_homing(hw)          # solo homing: el robot se queda en los finales, sujetando
        hw.iniciar(comp.lo, comp.hi)
        c_home = np.median([hw.encoders()["c"] for _ in range(20)], axis=0)
        p_home = comp.sensor.fk(c_home) * 1000      # posición FK en el homing: origen (0, 0, 0) de lo que se registra
        json_atomico(salida / "origen_homing.json", dict(cuentas=c_home.tolist(), fk_mm=np.round(p_home, 3).tolist()))
        estado("esperando_LISTO", homing=str(info.get("cero")), mensaje="Homing hecho. Con LISTO se deshabilitan los drivers.")
        t0 = time.monotonic()
        while not listo.exists():
            if fin.exists() or time.monotonic() - t0 > a.max_s:
                raise RuntimeError("Cancelado antes de liberar los drivers.")
            time.sleep(.2)
        hw.habilitar(False)
        if hw.ena:
            raise RuntimeError("Los drivers siguen habilitados.")
        estado("libre", mensaje="Drivers deshabilitados: baja el efector a mano.")
        t0 = time.monotonic()
        prox = 0.
        while not fin.exists() and time.monotonic() - t0 < a.max_s:
            if marca.exists():
                etiqueta = marca.read_text().strip() or "marca"
                marca.unlink(missing_ok=True)
                c = np.median([hw.encoders()["c"] for _ in range(100)], axis=0)  # ~1 s a 100 Hz
                p = comp.sensor.fk(c) * 1000
                wm.writerow((etiqueta, datetime.now(timezone.utc).isoformat(), *np.round(p - p_home, 3), *np.round(p, 3), *c.astype(int)))
                marcas.flush()
                estado("marca", etiqueta=etiqueta, dz_mm=round(float(p[2] - p_home[2]), 3))
            if time.monotonic() > prox:
                prox = time.monotonic() + .5
                c = hw.encoders()["c"]
                p = comp.sensor.fk(c)
                estado("libre", cuentas=c.astype(int).tolist(), xyz_rel_mm=None if p is None else np.round(p * 1000 - p_home, 2).tolist())
            time.sleep(.02)
        estado("completo")
    except Exception as e:
        estado("error", error=f"{type(e).__name__}: {e}")
    finally:
        marcas.close()
        if hw is not None:
            try:
                hw.parar()
                if hw.lazo:
                    hw.lazo_cerrado(False)
            except Exception:
                pass
        if comp.enlace is not None:
            comp.enlace.cerrar()
            comp.enlace = None
        try:
            comp.imu.detener()
        except Exception:
            pass


if __name__ == "__main__":
    main()
