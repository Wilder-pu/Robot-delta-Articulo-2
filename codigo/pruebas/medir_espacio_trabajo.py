"""Artículo 1 · Base común · Espacio de trabajo real (fase 1: exploración manual).

Secuencia, en una sola conexión con la STM32 (al reabrir el puerto el firmware vuelve a fijar el cero de los encoders):
  1. Homing con comprobación de los tres finales y del cero de encoders.
  2. Aproximación con H7 en lazo cerrado hasta el centro (0, 0, -255,94 mm).
  3. Espera el archivo de aviso LISTO en la carpeta de salida (el operador ya sujeta el efector).
  4. Deshabilita los drivers (E 0) y registra encoders y finales de carrera mientras el operador lleva el efector a mano
     por todo el volumen alcanzable. Escribe estado.json cada 0,5 s.
  5. Termina al aparecer el archivo FIN o al cumplirse --max-s. Los drivers quedan deshabilitados.

Para comprobar que no se perdieron cuentas, al final se suben los tres brazos hasta tocar los finales de carrera:
las cuentas en ese instante deben ser cercanas a 0.

Uso:  OPENBLAS_NUM_THREADS=1 python3 pruebas/medir_espacio_trabajo.py --puerto /dev/delta_stm32 --salida DIR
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
sys.path[:0] = [str(CODIGO), str(CODIGO / "PRUEBAS_CONTORLADORES")]

from comparador import Comparador  # noqa: E402
from resultados import json_atomico  # noqa: E402

CENTRO_MM = np.array([0., 0., -255.94])
TASA_HZ = 100.0


def fk_mm(comp, cuentas):
    p = comp.sensor.fk(cuentas)
    return None if p is None else np.asarray(p) * 1000


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--puerto", default="/dev/delta_stm32")
    ap.add_argument("--salida", required=True)
    ap.add_argument("--max-s", type=float, default=900.0, help="duración máxima del registro manual")
    ap.add_argument("--espera-listo-s", type=float, default=1800.0)
    a = ap.parse_args()

    salida = Path(a.salida).resolve()
    salida.mkdir(parents=True, exist_ok=True)
    listo, fin = salida / "LISTO", salida / "FIN"
    for f in (listo, fin):
        f.unlink(missing_ok=True)

    resumen = dict(prueba="espacio_trabajo_fase1_manual", puerto=a.puerto,
                   creado_utc=datetime.now(timezone.utc).isoformat(), estado="incompleto", eventos=[])

    def estado(fase, **kw):
        d = dict(fase=fase, t_utc=datetime.now(timezone.utc).isoformat(), **kw)
        json_atomico(salida / "estado.json", d)
        print(f"[{d['t_utc'][11:19]}] {fase} {kw if kw else ''}", flush=True)

    comp = Comparador(a.puerto, salida=salida / "_banco")
    filas = []
    hw = None
    try:
        estado("conectando")
        hw = comp._conectar(resumen["eventos"])
        comp.enlace.limpiar()  # cierra cualquier resto de línea en el búfer de la STM32 (p. ej. del visor detenido)
        resumen["firmware"] = hw.consultar_version()
        hw.estado()
        if hw.activo or hw.lazo or hw.paro_seg:
            raise RuntimeError("Estado inicial de la STM32 incompatible (en movimiento, en lazo cerrado o con alarma).")
        resumen["configuracion"] = dict(robot=comp.config, signo_encoders=list(comp.cfg.enc_signo))

        art = comp.ik.articulares(CENTRO_MM, np.zeros(3))
        if art is None:
            raise RuntimeError("El centro no tiene IK.")
        ini = art[0]
        estado("homing_y_aproximacion", objetivo_cuentas=np.round(ini).tolist())
        comp._preparar(hw, ini, resumen)  # homing + aproximación con H7; deja los drivers sujetando en lazo abierto
        c0 = hw.encoders()["c"]
        resumen["centro_alcanzado"] = dict(cuentas=c0.tolist(), fk_mm=np.round(fk_mm(comp, c0), 3).tolist())

        estado("esperando_LISTO", mensaje="Sujeta el efector. Al crear LISTO se deshabilitan los drivers.")
        limite = time.monotonic() + a.espera_listo_s
        while not listo.exists():
            if fin.exists():
                raise RuntimeError("Cancelado con FIN antes de liberar los drivers.")
            if time.monotonic() > limite:
                raise RuntimeError("No llegó LISTO a tiempo.")
            time.sleep(.2)

        hw.habilitar(False)
        if hw.ena:
            raise RuntimeError("Los drivers siguen habilitados.")
        resumen["drivers_deshabilitados_utc"] = datetime.now(timezone.utc).isoformat()
        estado("registrando", mensaje="Mueve el efector por todo el volumen. Al terminar, sube los tres brazos a los finales.")

        vivo = (salida / "encoders_en_vivo.csv").open("w", newline="")  # copia parcial para revisar la cobertura en vivo
        w_vivo = csv.writer(vivo)
        w_vivo.writerow(("t_s", "t_unix_s", "c1", "c2", "c3", "fc1", "fc2", "fc3"))
        escritas = 0
        t0 = time.monotonic()
        prox_estado = 0.
        zmin = zmax = None
        rmax = 0.
        periodo = 1 / TASA_HZ
        k = 0
        while not fin.exists() and time.monotonic() - t0 < a.max_s:
            objetivo = t0 + k * periodo
            espera = objetivo - time.monotonic()
            if espera > 0:
                time.sleep(espera)
            k += 1
            t = time.monotonic() - t0
            c = hw.encoders()["c"]
            fc = hw.sensores() if k % 10 == 0 else [""] * 3
            filas.append((round(t, 4), time.time(), *c.astype(int), *fc))
            if t >= prox_estado:
                prox_estado = t + .5
                w_vivo.writerows(filas[escritas:])
                escritas = len(filas)
                vivo.flush()
                p = fk_mm(comp, c)
                if p is not None:
                    zmin = p[2] if zmin is None else min(zmin, p[2])
                    zmax = p[2] if zmax is None else max(zmax, p[2])
                    rmax = max(rmax, float(np.hypot(p[0], p[1])))
                estado("registrando", t_s=round(t, 1), muestras=len(filas), cuentas=c.astype(int).tolist(),
                       xyz_mm=None if p is None else np.round(p, 1).tolist(),
                       z_rango_mm=None if zmin is None else [round(float(zmin), 1), round(float(zmax), 1)],
                       r_xy_max_mm=round(rmax, 1), finales=fc if fc[0] != "" else None)

        vivo.close()
        fc_fin = hw.sensores()
        lec = np.median([hw.encoders()["c"] for _ in range(5)], axis=0)
        resumen["cierre"] = dict(finales=fc_fin, cuentas=lec.tolist(),
                                 nota="Si los tres finales están activos, las cuentas deben estar cerca de 0.")
        resumen["estado"] = "completo"
    except Exception as e:  # se guarda todo lo registrado
        resumen["error"] = f"{type(e).__name__}: {e}"
    finally:
        if hw is not None:
            try:
                hw.parar()
                if hw.lazo:
                    hw.lazo_cerrado(False)
            except Exception as e:
                resumen["error_cierre"] = str(e)
        if comp.enlace is not None:
            comp.enlace.cerrar()
            comp.enlace = None
        try:
            comp.imu.detener()
        except Exception:
            pass
        with (salida / "encoders_crudos.csv").open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(("t_s", "t_unix_s", "c1", "c2", "c3", "fc1", "fc2", "fc3"))
            w.writerows(filas)
        resumen["muestras"] = len(filas)
        resumen["duracion_registro_s"] = filas[-1][0] if filas else 0
        json_atomico(salida / "resumen.json", resumen)
        estado(resumen["estado"], error=resumen.get("error"), muestras=len(filas))


if __name__ == "__main__":
    main()
