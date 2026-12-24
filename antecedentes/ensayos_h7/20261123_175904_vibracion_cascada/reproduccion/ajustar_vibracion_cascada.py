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
from cascada import Cascada, Sensores
import cinematica
import limites
from delta_fisico import Fisico, _args, robot_defaults
from encoders import cargar_calibracion
from enlace import EnlaceSerie
from imu_bno055 import ImuBNO055

def interrumpir(signum, frame):
    raise KeyboardInterrupt(f"Señal {signum}")

signal.signal(signal.SIGTERM, interrumpir)
carpeta = Path("datos/ensayos") / (datetime.now().strftime("%Y%m%d_%H%M%S") + "_vibracion_cascada")
carpeta.mkdir()
salida = carpeta / "resumen"
ajustes = json.loads(Path("datos/cascada.json").read_text())
(carpeta / "cascada_original.json").write_text(json.dumps(ajustes, indent=2) + "\n")
h7 = ajustes["ganancias"]
config = json.loads(Path("robot_config.json").read_text())["imu"]
imu = ImuBNO055(config["bus"], int(config["direccion"], 0), config["ejes"], config["hz"])
cfg, _, _ = _args([])
cfg.enc_signo = cargar_calibracion("datos/encoder.json")
if cfg.enc_signo is None:
    raise RuntimeError("Falta la calibración de encoders")
cinematica.montaje(robot_defaults()["espejo_y"])
lo, hi, _ = cinematica.rango_articular(limites.construir_lim(cfg))
registro = {"perfil": "H7", "pasadas": [], "eventos": [], "estado": "incompleto"}
eventos = registro["eventos"]

def evento(msg):
    eventos.append(msg)
    print(msg, flush=True)
puerto = "/dev/ttyACM0"
en = hw = None
intervencion = homing = False

def muestrear(duracion):
    fin = time.monotonic() + duracion
    errores_imu = imu.errores
    while True:
        enc = hw.encoders()
        hw.estado()
        if (not hw.lazo or not hw.homed or not hw.ena or hw.paro_seg
                or min(enc["c"]) < -240 or max(enc["c"]) > 12
                or max(abs(enc["e"])) > 105 or not imu.ok
                or imu.errores != errores_imu):
            raise RuntimeError(f"Ensayo interrumpido por telemetría fuera de margen: {enc}; IMU {imu.error}")
        if time.monotonic() >= fin:
            return enc["c"]
        time.sleep(.012)

try:
    if subprocess.run(["fuser", puerto], capture_output=True).returncode != 1:
        raise RuntimeError("Puerto serie ocupado o no verificable")
    en = EnlaceSerie(puerto, al_evento=evento)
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
    hw.enviar_ref([-160]*3, [0]*3, 500)
    if max(abs(muestrear(1.1) + 160)) > 8:
        raise RuntimeError("Error en la posición inicial del ensayo")

    base = ajustes["params"]
    perfiles = {
        "base": base,
        "suave": {**base, "wj": .006, "wc": .04, "amax": 900, "jmax": 15000},
        "muy_suave": {**base, "wj": .025, "wc": .10, "amax": 500, "jmax": 6000},
        "jerk_bajo": {**base, "wj": .06, "wc": .20, "amax": 350, "jmax": 3000},
    }
    dt = .02
    tramo = .42
    periodo = 1.2
    duracion = 4 * periodo + 1.0
    orden = ("base", "suave", "muy_suave", "jerk_bajo", "jerk_bajo", "muy_suave",
             "suave", "base", "muy_suave", "jerk_bajo", "base", "suave")
    centro = cinematica.fk_mj(cfg.de_cuentas([-160]*3)) * 1000
    registro["metodo"] = dict(dt_s=dt, recorrido_x_mm=5, tramo_s=tramo, pulsos=4,
                              duracion_s=duracion, banda_hz=[4, 35],
                              centro_mm=centro.tolist(), orden=orden,
                              tolerancia_rms_mm=.25, tolerancia_pico_mm=.50)
    (carpeta / "perfiles.json").write_text(json.dumps(perfiles, indent=2) + "\n")

    def referencia(t, n):
        instantes = t + dt*np.arange(n)
        dentro = (instantes >= 0) & (instantes < 4*periodo)
        fase = instantes % periodo
        ida = fase < tramo
        u = np.clip(np.where(ida, fase, 2*tramo-fase)/tramo, 0, 1)
        signo = np.where((instantes // periodo) % 2 == 0, 1, -1)
        amp = 5 * signo * dentro
        p = np.tile(centro, (n, 1))
        v = np.zeros_like(p)
        a = np.zeros_like(p)
        p[:,0] += amp*(10*u**3 - 15*u**4 + 6*u**5)
        v[:,0] = amp*(30*u**2 - 60*u**3 + 30*u**4)*np.where(ida, 1, -1)/tramo
        a[:,0] = amp*(60*u - 180*u**2 + 120*u**3)/tramo**2
        return p, v, a

    def rms(vector):
        return float(np.sqrt(np.mean(vector**2)))

    def medir(numero, nombre):
        sensores = Sensores(cfg, cinematica, imu)
        cas = Cascada(cfg, cinematica, limites, limites.construir_lim(cfg),
                      sensores, params=perfiles[nombre], reloj=time.monotonic)
        cas.arrancar(hw)
        pose, _, _ = referencia(0, cas.mpc.N)
        if not cas.permitido(pose[0]):
            raise RuntimeError("El centro de la prueba está fuera del espacio de trabajo")
        archivo = carpeta / f"{numero:02d}_{nombre}"
        filas = []
        muestras_imu = []
        t0 = time.monotonic() + .6
        origen_imu = time.time() + (t0 - time.monotonic())
        cursor_imu = origen_imu - .7
        errores = imu.errores
        revisar = -1.0
        print(f"Pasada {numero} de {len(orden)} · {nombre}", flush=True)
        with archivo.with_suffix(".csv").open("x", newline="") as f, archivo.with_name(archivo.name+"_imu").with_suffix(".csv").open("x", newline="") as f_imu:
            escritor = csv.writer(f)
            escritor.writerow(("t_s", "ref_x", "ref_y", "ref_z", "enc_x", "enc_y", "enc_z",
                               "est_x", "est_y", "est_z", "cmd_x", "cmd_y", "cmd_z",
                               "c1", "c2", "c3", "e1_cuentas", "e2_cuentas", "e3_cuentas",
                               "v1_cuentas_s", "v2_cuentas_s", "v3_cuentas_s", "mpc_ms", "cola", "usa_imu"))
            escritor_imu = csv.writer(f_imu)
            escritor_imu.writerow(("t_s", "ax_m_s2", "ay_m_s2", "az_m_s2"))
            while True:
                t = time.monotonic() - t0
                if t >= duracion:
                    break
                if not cas.toca_enviar():
                    time.sleep(cas.espera_s())
                    continue
                p, v, a = referencia(t, cas.mpc.N)
                r = cas.paso(hw, p, v, a)
                enc = hw.encoders()
                if t >= revisar:
                    hw.estado()
                    if not hw.lazo or not hw.homed or not hw.ena or hw.paro_seg:
                        raise RuntimeError(f"Estado de la STM32 fuera de margen en {nombre}")
                    revisar = t + .10
                if (min(enc["c"]) < -245 or max(enc["c"]) > -75
                        or max(abs(enc["e"])) > 40 or cas.alarma
                        or not imu.ok or imu.errores != errores):
                    raise RuntimeError(f"Telemetría fuera de margen en {nombre}: {enc}; {cas.alarma}; {imu.error}")
                fila = (t, *p[0], *r["P_enc"], *r["p_est"], *r["c"], *enc["c"],
                        *enc["e"], *enc["v"], r["mpc_ms"], cas.pend, int(r["usa_imu"]))
                filas.append(fila)
                escritor.writerow(fila)
                with imu._lock:
                    nuevas = [(ts, *acc) for ts, acc in imu.m if ts > cursor_imu]
                if nuevas:
                    cursor_imu = nuevas[-1][0]
                    lote = [(ts-origen_imu, *acc) for ts, *acc in nuevas]
                    muestras_imu.extend(lote)
                    escritor_imu.writerows(lote)

        hw.estado()
        if not hw.lazo or hw.paro_seg or imu.calib[1:3] != (3, 3):
            raise RuntimeError("Estado final o calibración fuera de margen")
        valores = np.asarray(filas)
        lecturas = np.asarray(muestras_imu)
        t = np.arange(0, duracion-.04, .01)
        if (len(lecturas) < 75*duracion or lecturas[0,0] > 0
                or lecturas[-1,0] < t[-1] or np.max(np.diff(lecturas[:,0])) > .05):
            raise RuntimeError("Cobertura de IMU insuficiente")
        uniforme = np.column_stack([np.interp(t, lecturas[:,0], lecturas[:,eje]) for eje in (1, 2, 3)])
        pesos = np.hanning(len(t))
        espectro = np.fft.rfft((uniforme-uniforme.mean(axis=0))*pesos[:,None], axis=0)
        f = np.fft.rfftfreq(len(t), .01)
        espectro[(f < 4) | (f > 35)] = 0
        banda = np.linalg.norm(np.fft.irfft(espectro, n=len(t), axis=0), axis=1)
        utiles = valores[valores[:,0] >= 0]
        errores_fk = np.linalg.norm(utiles[:,1:4]-utiles[:,4:7], axis=1)
        resultado = dict(pasada=numero, perfil=nombre,
                         vibracion_rms_m_s2=rms(banda)/rms(pesos),
                         aceleracion_pico_m_s2=float(np.max(np.linalg.norm(uniforme, axis=1))),
                         error_fk_rms_mm=rms(errores_fk), error_fk_pico_mm=float(errores_fk.max()),
                         error_articular_pico_cuentas=float(np.max(abs(utiles[:,16:19]))),
                         huecos_cola_firmware=hw.rvacios,
                         muestras_imu=len(lecturas), ciclos=len(utiles))
        hw.parar()
        hw.lazo_cerrado(False)
        return resultado

    for numero, nombre in enumerate(orden, 1):
        resultado = medir(numero, nombre)
        registro["pasadas"].append(resultado)
        print(resultado, flush=True)
        salida.with_suffix(".json").write_text(json.dumps(registro, indent=2) + "\n")
    metricas = ("vibracion_rms_m_s2", "aceleracion_pico_m_s2", "error_fk_rms_mm",
                "error_fk_pico_mm", "error_articular_pico_cuentas")
    resumen = {
        nombre: {campo: float(np.median([r[campo] for r in registro["pasadas"]
                                         if r["perfil"] == nombre])) for campo in metricas}
        for nombre in perfiles
    }
    registro["medianas"] = resumen
    aptos = [nombre for nombre, r in resumen.items()
             if r["error_fk_rms_mm"] <= resumen["base"]["error_fk_rms_mm"] + .25
             and r["error_fk_pico_mm"] <= resumen["base"]["error_fk_pico_mm"] + .50]
    mejor = min(aptos, key=lambda nombre: resumen[nombre]["vibracion_rms_m_s2"])
    registro["seleccion"] = mejor
    registro["reduccion_pct"] = 100*(1-resumen[mejor]["vibracion_rms_m_s2"]/resumen["base"]["vibracion_rms_m_s2"])
    (carpeta / "cascada_seleccionada.json").write_text(json.dumps(
        dict(params=perfiles[mejor], ganancias=h7), indent=2) + "\n")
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
