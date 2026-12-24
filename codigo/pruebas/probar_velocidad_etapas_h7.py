import csv
from datetime import datetime
import json
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np

sys.path.insert(0, str(Path.cwd()))
import cinematica
import limites
from delta_fisico import Fisico, _args, robot_defaults
from encoders import cargar_calibracion
from enlace import EnlaceSerie
from imu_bno055 import ImuBNO055

def interrumpir(signum, frame):
    raise KeyboardInterrupt(f"Señal {signum}")

signal.signal(signal.SIGTERM, interrumpir)
salida = Path("datos/ensayos") / (datetime.now().strftime("%Y%m%d_%H%M%S") + "_velocidad_etapas_h7")
perfil = Path("datos/ensayos/20261123_174037_pd_pi_calibrada.json")
h7 = json.loads(perfil.read_text())["ganancias_aplicadas"]
config = json.loads(Path("robot_config.json").read_text())["imu"]
imu = ImuBNO055(config["bus"], int(config["direccion"], 0), config["ejes"], config["hz"])
cfg, _, _ = _args([])
cfg.enc_signo = cargar_calibracion("datos/encoder.json")
if cfg.enc_signo is None:
    raise RuntimeError("Falta la calibración de encoders")
cinematica.montaje(robot_defaults()["espejo_y"])
lo, hi, _ = cinematica.rango_articular(limites.construir_lim(cfg))
registro = {"perfil": "H7", "etapas": [], "estado": "incompleto"}
puerto = "/dev/ttyACM0"
en = hw = None
intervencion = homing = False

def muestrear(duracion, etapa=None):
    inicio = time.time()
    fin = time.monotonic() + duracion
    filas = []
    errores_imu = imu.errores
    while True:
        enc = hw.encoders()
        hw.estado()
        if (not hw.lazo or not hw.homed or not hw.ena or hw.paro_seg
                or min(enc["c"]) < -240 or max(enc["c"]) > 12
                or max(abs(enc["e"])) > 105 or not imu.ok
                or imu.errores != errores_imu):
            raise RuntimeError(f"Ensayo interrumpido por telemetría fuera de margen: {enc}; IMU {imu.error}")
        if etapa is not None:
            t = time.time() - etapa[1]
            fila = (t, *enc["c"], *enc["e"], *enc["v"])
            filas.append(fila)
            motor.writerow((etapa[0], *fila))
            archivo_motor.flush()
        if time.monotonic() >= fin:
            return inicio, filas, enc["c"]
        time.sleep(.012)

try:
    if subprocess.run(["fuser", puerto], capture_output=True).returncode != 1:
        raise RuntimeError("Puerto serie ocupado o no verificable")
    en = EnlaceSerie(puerto, al_evento=lambda msg: print(msg, flush=True))
    import fcntl
    fcntl.flock(en.s.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    hw = Fisico(en, cfg)
    registro["firmware"] = hw.consultar_version()
    hw.estado()
    if hw.activo or hw.lazo or hw.paro_seg or not hw.cap_lazo or not hw.cap_enc:
        raise RuntimeError("Estado inicial incompatible con el ensayo")
    if not imu.iniciar():
        raise RuntimeError(imu.error)
    time.sleep(2.2)
    if not imu.ok or imu.n < 150 or imu.calib[1:3] != (3, 3):
        raise RuntimeError(f"IMU no preparada: {imu.calib}, {imu.n} muestras")
    registro["calibracion_imu"] = imu.calib
    registro["ganancias"] = hw.ganancias()
    if any(registro["ganancias"][clave] != valor for clave, valor in h7.items()):
        raise RuntimeError("Las ganancias leídas difieren de H7")
    intervencion = True
    hw.configurar_encoders(ventana=120, parar=True, busca_z=0)
    if not hw.homed or not hw.ena:
        print("Iniciando homing", flush=True)
        homing = True
        if not hw.homing():
            raise RuntimeError("Homing incompleto")
        homing = False
    if hw.cero_aviso or hw._cmd("F").split() != ["fc", "1", "1", "1"]:
        raise RuntimeError("Finales de carrera o cero de encoders fuera de tolerancia")
    hw.iniciar(lo, hi)
    if not hw.lazo_cerrado():
        raise RuntimeError("El firmware no activó el lazo cerrado")
    hw.enviar_ref([-80]*3, [0]*3, 450)
    if max(abs(muestrear(.95)[2] + 80)) > 8:
        raise RuntimeError("Error en la posición inicial del ensayo")

    print(f"Registrando en {salida}", flush=True)
    with salida.with_suffix(".csv").open("x", newline="") as archivo_motor, salida.with_name(salida.name + "_imu").with_suffix(".csv").open("x", newline="") as archivo_imu:
        motor, aceleracion = csv.writer(archivo_motor), csv.writer(archivo_imu)
        motor.writerow(("vel_ref_cuentas_s", "t_s", "c1", "c2", "c3", "e1_cuentas", "e2_cuentas", "e3_cuentas", "v1_cuentas_s", "v2_cuentas_s", "v3_cuentas_s"))
        aceleracion.writerow(("vel_ref_cuentas_s", "t_s", "ax_m_s2", "ay_m_s2", "az_m_s2"))
        for velocidad in (80, 160, 320):
            print(f"Etapa {velocidad} cuentas/s", flush=True)
            rampa_ms = 200
            crucero_ms = round(80000 / velocidad - rampa_ms)
            tramo = velocidad * rampa_ms / 2000
            duracion = (2*rampa_ms + crucero_ms)/1000
            inicio = time.time()
            hw.enviar_ref([-80-tramo]*3, [-velocidad]*3, rampa_ms)
            cortes = range(400, crucero_ms, 400)
            anterior = 0
            for fin in (*cortes, crucero_ms):
                destino = -80 - tramo - velocidad*fin/1000
                hw.enviar_ref([destino]*3, [-velocidad]*3, fin-anterior)
                anterior = fin
            hw.enviar_ref([-160]*3, [0]*3, rampa_ms)
            _, filas, posicion = muestrear(duracion + .45, (velocidad, inicio))
            with imu._lock:
                muestras = [(t-inicio, *a) for t, a in imu.m if -.15 <= t-inicio <= duracion+.40]
            aceleracion.writerows((velocidad, *muestra) for muestra in muestras)
            archivo_imu.flush()
            datos = np.asarray(filas)
            acc = np.asarray(muestras)
            en_movimiento = acc[(acc[:,0] >= 0) & (acc[:,0] <= duracion), 1:]
            if len(en_movimiento) < duracion*75 or np.max(np.diff(acc[:,0])) > .05 or imu.calib[1:3] != (3,3):
                raise RuntimeError("Muestreo o calibración de la IMU fuera de margen")
            e = datos[datos[:,0] <= duracion, 4:7]
            a = np.linalg.norm(en_movimiento, axis=1)
            etapa = dict(vel_ref_cuentas_s=velocidad, duracion_s=duracion,
                         error_rms_cuentas=np.sqrt(np.mean(e**2,axis=0)).tolist(),
                         error_max_cuentas=float(np.max(abs(e))),
                         error_final_cuentas=float(np.max(abs(posicion+160))),
                         aceleracion_rms_m_s2=float(np.sqrt(np.mean(a**2))),
                         aceleracion_pico_m_s2=float(np.max(a)), muestras_imu=len(a))
            registro["etapas"].append(etapa)
            print(etapa, flush=True)
            if etapa["error_final_cuentas"] > 8:
                raise RuntimeError("Error final de etapa fuera de tolerancia")
            hw.enviar_ref([-80]*3, [0]*3, 450)
            if max(abs(muestrear(1.0)[2]+80)) > 8:
                raise RuntimeError("Error al volver al punto de inicio")
    registro["estado"] = "completo"
except BaseException as exc:
    registro["error"] = str(exc)
    raise
finally:
    try:
        if intervencion:
            if homing:
                en.abortar_homing()
                en.limpiar()
            try:
                hw.parar()
            finally:
                hw.lazo_cerrado(False)
            registro["estado_final"] = en.io("?")
    except Exception as exc:
        registro["estado"] = "incompleto"
        registro["error_parada"] = str(exc)
        raise
    finally:
        if en is not None:
            en.cerrar()
        imu.detener()
        registro["errores_imu"] = imu.errores
        salida.with_suffix(".json").write_text(json.dumps(registro, indent=2) + "\n")
        print(salida.with_suffix(".json"), flush=True)
