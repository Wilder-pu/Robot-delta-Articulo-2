#!/usr/bin/env python3
"""Compara ganancias articulares en el robot con aceleración medida en el efector."""
import csv
import json
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import cinematica
import limites
from delta_fisico import Fisico, _args, robot_defaults
from encoders import cargar_calibracion
from enlace import EnlaceSerie, puerto_auto
from imu_bno055 import ImuBNO055

PERFILES = {
    "original": (20, 0, .40, 4),
    "B": (16, .05, .30, 3),
    "C": (12, .10, .25, 2),
    "D": (14, .20, .28, 2.5),
    "E": (10, .35, .20, 1.5),
}
CLAVES = ("kpp", "kdp", "kpv", "kiv")


def rms(aceleracion):
    return float(np.sqrt(np.mean(np.sum(aceleracion**2, axis=1))))


def evaluar_muestras(filas):
    muestras = np.asarray(filas)
    instantes = np.arange(-.50, 1.26, .01)
    if (len(filas) < 165 or muestras[0, 0] > instantes[0]
            or muestras[-1, 0] < instantes[-1]
            or np.max(np.diff(muestras[:, 0])) > .035):
        raise RuntimeError("Faltan muestras consecutivas de la IMU")
    uniforme = np.column_stack([
        np.interp(instantes, muestras[:, 0], muestras[:, eje]) for eje in (1, 2, 3)
    ])
    pesos = np.ones(len(instantes))
    borde = (1 - np.cos(np.linspace(0, np.pi, 12))) / 2
    pesos[:12], pesos[-12:] = borde, borde[::-1]
    espectro = np.fft.rfft((uniforme - uniforme.mean(axis=0)) * pesos[:, None], axis=0)
    frecuencias = np.fft.rfftfreq(len(instantes), .01)
    espectro[(frecuencias < 4) | (frecuencias > 35)] = 0
    filtrada = np.fft.irfft(espectro, n=len(instantes), axis=0)
    return {
        "reposo": rms(filtrada[(instantes >= -.4) & (instantes < -.07)]),
        "movimiento": rms(filtrada[(instantes >= 0) & (instantes < .32)]),
        "asentamiento": rms(filtrada[(instantes >= .32) & (instantes < 1.10)]),
        "total": rms(filtrada[(instantes >= 0) & (instantes < 1.10)]),
    }


def mover(hw, destino, ms, esperar):
    hw.enviar_ref([destino]*3, [0]*3, ms)
    limite = time.monotonic() + esperar
    while True:
        enc = hw.encoders()
        hw.estado()
        if (not hw.lazo or hw.paro_seg or min(enc["c"]) < -240
                or max(enc["c"]) > 12 or max(abs(enc["e"])) > 105):
            raise RuntimeError(f"Movimiento fuera del margen del ensayo: {enc}")
        if time.monotonic() >= limite:
            return enc["c"]
        time.sleep(.018)


def main():
    puerto = puerto_auto()
    if not puerto:
        raise RuntimeError("No se encontró la STM32")
    ajustes = robot_defaults()
    cfg, _, _ = _args([])
    cfg.enc_signo = cargar_calibracion(ROOT / "datos/encoder.json")
    cinematica.montaje(ajustes["espejo_y"])
    lo, hi, _ = cinematica.rango_articular(limites.construir_lim(cfg))
    imu = ImuBNO055()
    if not imu.iniciar():
        raise RuntimeError(imu.error)
    en = None
    original = None
    eventos = []
    resultados = []
    fecha = datetime.now().strftime("%Y%m%d_%H%M%S")
    salida = ROOT / "datos/ensayos" / f"{fecha}_ajuste_vibracion"
    print(salida, flush=True)

    def evento(mensaje):
        eventos.append(mensaje)
        print(mensaje, flush=True)

    try:
        time.sleep(2)
        if not imu.ok or imu.n < 150:
            raise RuntimeError("La IMU no entrega muestras a la frecuencia esperada")
        en = EnlaceSerie(puerto, al_evento=evento)
        hw = Fisico(en, cfg)
        firmware = hw.consultar_version()
        hw.estado()
        if hw.activo or hw.lazo or hw.paro_seg or not hw.cap_lazo:
            raise RuntimeError("Estado inicial incompatible con el ensayo")
        original = hw.ganancias()
        hw.configurar_encoders(ventana=120, parar=True, busca_z=0)
        if not hw.homed or not hw.ena:
            if not hw.homing():
                raise RuntimeError("Homing incompleto")
        if hw._cmd("F").split() != ["fc", "1", "1", "1"]:
            raise RuntimeError("Después del homing deben quedar activos los tres finales")
        hw.iniciar(lo, hi)

        with salida.with_suffix(".csv").open("x", newline="") as archivo:
            writer = csv.writer(archivo)
            writer.writerow(("pasada", "perfil", "t_s", "ax_m_s2", "ay_m_s2", "az_m_s2"))
            for numero, perfil in enumerate((
                "original", "B", "C", "D", "E",
                "C", "E", "original", "B", "D",
                "E", "D", "B", "C", "original",
            ), 1):
                hw.ganancias(dict(zip(CLAVES, PERFILES[perfil])))
                if not hw.lazo_cerrado():
                    raise RuntimeError("El firmware no activó el lazo cerrado")
                mover(hw, -80, 450, 1.40)
                errores = imu.errores
                inicio = time.time()
                posicion = mover(hw, -160, 120, 1.32)
                error = float(np.max(abs(posicion + 160)))
                if error > 8 or imu.errores != errores or not imu.ok:
                    raise RuntimeError(f"Pasada inválida: error final {error}, errores I²C {imu.errores-errores}")
                with imu._lock:
                    filas = [(t-inicio, *a) for t, a in imu.m if -.55 <= t-inicio <= 1.29]
                medida = evaluar_muestras(filas)
                writer.writerows((numero, perfil, *fila) for fila in filas)
                archivo.flush()
                resultado = dict(pasada=numero, perfil=perfil, error_cuentas=error, **medida)
                resultados.append(resultado)
                print(resultado, flush=True)
                mover(hw, -80, 450, .92)
                hw.lazo_cerrado(False)
    finally:
        try:
            if original is not None:
                hw.parar()
                hw.lazo_cerrado(False)
                hw.ganancias(original)
                hw._cmd("W 200 1")
        finally:
            if en is not None:
                en.cerrar()
            imu.detener()
            if original is not None:
                registro = dict(firmware=firmware, originales=original, perfiles=PERFILES,
                                banda_hz=[4, 35], calibracion_imu=imu.calib,
                                errores_imu=imu.errores, eventos=eventos, resultados=resultados)
                salida.with_suffix(".json").write_text(json.dumps(registro, indent=2))


if __name__ == "__main__":
    main()
