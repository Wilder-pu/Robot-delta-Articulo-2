import argparse
import csv
from datetime import datetime
import json
from pathlib import Path
import signal
import shutil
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

cli = argparse.ArgumentParser(description="Prueba física de velocidad horizontal con cascada suave y H7")
cli.add_argument("--velocidades", nargs="+", type=int, help="Velocidades pico de referencia en mm/s")
opciones = cli.parse_args()
signal.signal(signal.SIGTERM, interrumpir)
carpeta = Path("datos/ensayos") / (datetime.now().strftime("%Y%m%d_%H%M%S") + "_pd_pi_horizontal_100mm")
carpeta.mkdir()
reproduccion = carpeta / "reproduccion"
reproduccion.mkdir()
for ruta in (Path(__file__), Path("robot_config.json"), Path("datos/encoder.json"),
             Path("datos/imu_calibracion.json")):
    shutil.copy2(ruta, reproduccion / ruta.name)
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
    if "NO alcanzo" in msg or "SIGUE PRESIONADO" in msg:
        en.abortar_homing()
        raise RuntimeError(msg)
puerto = "/dev/delta_stm32"
en = hw = None
intervencion = homing = False

def muestrear(duracion):
    fin = time.monotonic() + duracion
    errores_imu = imu.errores
    while True:
        enc = hw.encoders()
        hw.estado()
        if (not hw.lazo or not hw.homed or not hw.ena or hw.paro_seg
                or min(enc["c"]) < -610 or max(enc["c"]) > 12
                or max(abs(enc["e"])) > 105 or not imu.ok
                or imu.errores != errores_imu):
            raise RuntimeError(f"Ensayo interrumpido por telemetría fuera de margen: {enc}; IMU {imu.error}")
        if time.monotonic() >= fin:
            return enc["c"]
        time.sleep(.012)

try:
    if subprocess.run(["fuser", str(Path(puerto).resolve())], capture_output=True).returncode != 1:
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
    hw.ganancias(h7)
    registro["ganancias"] = hw.ganancias()
    if any(registro["ganancias"][clave] != valor for clave, valor in h7.items()):
        raise RuntimeError("Las ganancias leídas difieren de H7")
    intervencion = True
    hw.configurar_encoders(ventana=120, parar=True, busca_z=0)
    registro["homings"] = []
    signal.signal(signal.SIGALRM, interrumpir)
    for numero_homing in range(1, 4):
        intento = {"numero": numero_homing, "finales_iniciales": hw.sensores(), "valido": False}
        registro["homings"].append(intento)
        evento(f"Iniciando homing {numero_homing}/3")
        homing = True
        signal.alarm(25)
        try:
            ok = hw.homing()
        finally:
            signal.alarm(0)
        homing = False
        hw.estado()
        finales = hw.sensores()
        cuentas = hw.encoders()["c"]
        intento.update(finales=finales, encoders=cuentas.tolist(), cero=hw.cero_info)
        if not ok or not hw.homed or hw.paro_seg or hw.cero_aviso or finales != [1, 1, 1] or max(abs(cuentas)) > hw.cero_tol:
            raise RuntimeError("Finales de carrera o cero de encoders fuera de tolerancia")
        intento["valido"] = True
        evento(f"Homing {numero_homing}/3 correcto: finales {finales}, encoders {cuentas}")
    hw.iniciar(lo, hi)
    if not hw.lazo_cerrado():
        raise RuntimeError("El firmware no activó el lazo cerrado")
    hw.enviar_ref([-160]*3, [0]*3, 500)
    hw.enviar_ref([-330]*3, [0]*3, 500)
    hw.enviar_ref([-500]*3, [0]*3, 500)
    if max(abs(muestrear(2.1) + 500)) > 8:
        raise RuntimeError("Error en la posición inicial del ensayo")

    ruta_suave = Path("datos/ensayos/20261123_175904_vibracion_cascada/cascada_seleccionada.json")
    seleccionado = json.loads(ruta_suave.read_text())
    if seleccionado["ganancias"] != h7:
        raise RuntimeError("La configuración suave utiliza otras ganancias articulares")
    perfiles = {"suave": seleccionado["params"]}
    dt = .02
    posiciones = np.array([0, -50, 50, -50, 0])
    longitud = 100.0
    par = perfiles["suave"]
    minimo = max(1.875*longitud/par["vmax"],
                 np.sqrt((10/np.sqrt(3))*longitud/par["amax"]),
                 np.cbrt(60*longitud/par["jmax"]))
    techo = int(np.floor(1.875*longitud/minimo))
    velocidades = sorted(set(opciones.velocidades or (150, 175, 195, 215, techo)))
    if velocidades[0] <= 0 or velocidades[-1] > techo:
        raise ValueError(f"Las velocidades deben estar entre 1 y {techo} mm/s")
    orden = tuple((eje, velocidad) for velocidad in velocidades for eje in ("x", "y"))
    tolerancia_rms = .55
    tolerancia_pico = 1.5

    def instantes_tramos(velocidad):
        tramo = 1.875*longitud/velocidad
        return np.array([0, .95, .95+tramo, .95+2*tramo, 1.90+2*tramo])

    centro = cinematica.fk_mj(cfg.de_cuentas([-500]*3)) * 1000
    espacio = limites.construir_lim(cfg)
    for eje in (0, 1):
        for desplazamiento in np.linspace(-50, 50, 201):
            p = centro.copy()
            p[eje] += desplazamiento
            if limites.razon(p/1000, espacio) is not None:
                raise RuntimeError(f"Punto de la trayectoria fuera del espacio de trabajo: {p}")
            th = cinematica.delta_ik(p/1000, cinematica.p)
            if th is None:
                raise RuntimeError(f"Punto sin cinemática inversa: {p}")
            cuentas = cfg.a_cuentas(cinematica.theta_a_mj(th))
            if min(cuentas) < -1000 or max(cuentas) > -120:
                raise RuntimeError(f"Punto fuera del margen articular: {cuentas}")
    registro["metodo"] = dict(control="PD y PI en STM32; IK y trayectoria quintica sin MPC", dt_s=dt, recorrido_horizontal_mm=100,
                              banda_hz=[4, 35], centro_mm=centro.tolist(),
                              orden=orden, posiciones_mm=posiciones.tolist(),
                              techo_quintico_mm_s=techo,
                              tolerancia_rms_mm=tolerancia_rms,
                              tolerancia_pico_mm=tolerancia_pico,
                              tolerancia_recorrido_mm=1.0)
    (carpeta / "perfiles.json").write_text(json.dumps(perfiles, indent=2) + "\n")
    shutil.copy2(ruta_suave, carpeta / "cascada_suave.json")

    def referencia(t, n, eje, tiempos):
        instantes = t + dt*np.arange(n)
        k = np.clip(np.searchsorted(tiempos[1:], instantes, side="right"), 0, len(tiempos)-2)
        tramo = tiempos[k+1] - tiempos[k]
        u = np.clip((instantes - tiempos[k])/tramo, 0, 1)
        amp = posiciones[k+1] - posiciones[k]
        p = np.tile(centro, (n, 1))
        v = np.zeros_like(p)
        a = np.zeros_like(p)
        p[:,eje] += posiciones[k] + amp*(10*u**3 - 15*u**4 + 6*u**5)
        v[:,eje] = amp*(30*u**2 - 60*u**3 + 30*u**4)/tramo
        a[:,eje] = amp*(60*u - 180*u**2 + 120*u**3)/tramo**2
        return p, v, a

    def rms(vector):
        return float(np.sqrt(np.mean(vector**2)))

    def medir(numero, letra, velocidad):
        nombre = "PD_PI_H7_directo"
        tiempos = instantes_tramos(velocidad)
        duracion = tiempos[-1] + 1.2
        eje = ("x", "y").index(letra)
        sensores = Sensores(cfg, cinematica, imu)
        cas = Cascada(cfg, cinematica, limites, limites.construir_lim(cfg),
                      sensores, params=par, reloj=time.monotonic)
        cas.arrancar(hw)
        pose, _, _ = referencia(0, cas.mpc.N, eje, tiempos)
        if not cas.permitido(pose[0]):
            raise RuntimeError("El centro de la prueba está fuera del espacio de trabajo")
        archivo = carpeta / f"{numero:02d}_{letra}_{velocidad}mm_s"
        filas = []
        muestras_imu = []
        t0 = time.monotonic() + .6
        origen_imu = time.time() + (t0 - time.monotonic())
        cursor_imu = origen_imu - .7
        errores = imu.errores
        revisar = -1.0
        origen_segmentos = None
        segmentos = 0
        print(f"Pasada {numero} · {letra.upper()} · {velocidad} mm/s", flush=True)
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
                p, v, a = referencia(t, cas.mpc.N, eje, tiempos)
                if origen_segmentos is None:
                    origen_segmentos = time.monotonic()
                    huecos_inicio = hw.rvacios
                segmentos += 1
                t_cmd = origen_segmentos - t0 + segmentos * dt
                cmd, vel, _ = referencia(t_cmd, 1, eje, tiempos)
                articulos = cas.articulares(cmd[0], vel[0])
                if articulos is None or not cas.permitido(cmd[0]):
                    raise RuntimeError("Referencia directa fuera del espacio de trabajo")
                cuentas, vcps, _ = articulos
                if max(abs(vcps)) > .93*h7["vmax"]:
                    raise RuntimeError("Referencia supera el margen de velocidad articular")
                hw.enviar_ref(cuentas, vcps, 20)
                cas.pend = float(hw.ref_pendientes)
                cas.t_env = time.monotonic()
                cas._horario(cas.t_env)
                P_enc = sensores.fk(hw.enc)
                if P_enc is None:
                    raise RuntimeError("Cinematica directa de encoders no valida")
                p_est = P_enc * 1000
                r = dict(P_enc=p_est, p_est=p_est, c=cmd[0], mpc_ms=0, usa_imu=False)
                enc = hw.encoders()
                t = time.monotonic() - t0
                p, _, _ = referencia(t, 1, eje, tiempos)
                p_enc = sensores.fk(enc["c"])
                if p_enc is None:
                    raise RuntimeError("Cinematica directa de encoders no valida")
                r["P_enc"] = r["p_est"] = p_enc * 1000
                if t >= revisar:
                    hw.estado()
                    if not hw.lazo or not hw.homed or not hw.ena or hw.paro_seg:
                        raise RuntimeError(f"Estado de la STM32 fuera de margen en {nombre}")
                    revisar = t + .10
                if (min(enc["c"]) < -1040 or max(enc["c"]) > -100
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
        inicio = max(0, np.searchsorted(lecturas[:,0], t[0], side="right") - 1)
        fin = np.searchsorted(lecturas[:,0], t[-1]) + 1
        ventana = lecturas[inicio:fin, 0]
        if (len(ventana) < 75*duracion or ventana[0] > t[0]
                or ventana[-1] < t[-1] or np.max(np.diff(ventana)) > .05):
            raise RuntimeError("Cobertura de IMU insuficiente durante la ventana de medición")
        uniforme = np.column_stack([np.interp(t, lecturas[:,0], lecturas[:,eje]) for eje in (1, 2, 3)])
        pesos = np.hanning(len(t))
        espectro = np.fft.rfft((uniforme-uniforme.mean(axis=0))*pesos[:,None], axis=0)
        f = np.fft.rfftfreq(len(t), .01)
        espectro[(f < 4) | (f > 35)] = 0
        banda = np.linalg.norm(np.fft.irfft(espectro, n=len(t), axis=0), axis=1)
        utiles = valores[valores[:,0] >= 0]
        errores_fk = np.linalg.norm(utiles[:,1:4]-utiles[:,4:7], axis=1)
        tramos = (utiles[:,0] >= tiempos[1]) & (utiles[:,0] <= tiempos[3])
        error_rapido = errores_fk[tramos]
        v_real = np.gradient(utiles[:, 4+eje], utiles[:, 0])
        resultado = dict(pasada=numero, perfil=nombre, eje=letra,
                         velocidad_ref_pico_mm_s=velocidad,
                         velocidad_fk_pico_mm_s=float(np.max(abs(v_real[tramos]))),
                         error_tramo_rms_mm=rms(error_rapido),
                         error_tramo_pico_mm=float(error_rapido.max()),
                         tiempos_s=tiempos.tolist(),
                         recorrido_enc_mm=float(np.ptp(utiles[:,4+eje])),
                         vibracion_rms_m_s2=rms(banda)/rms(pesos),
                         aceleracion_pico_m_s2=float(np.max(np.linalg.norm(uniforme, axis=1))),
                         error_fk_rms_mm=rms(errores_fk), error_fk_pico_mm=float(errores_fk.max()),
                         error_articular_pico_cuentas=float(np.max(abs(utiles[:,16:19]))),
                         huecos_cola_firmware=hw.rvacios - huecos_inicio,
                         muestras_imu=len(lecturas), ciclos=len(utiles))
        resultado["precision_aceptable"] = (
            resultado["error_tramo_rms_mm"] <= tolerancia_rms
            and resultado["error_tramo_pico_mm"] <= tolerancia_pico
            and abs(resultado["recorrido_enc_mm"] - longitud) <= 1.0
        )
        hw.parar()
        hw.lazo_cerrado(False)
        return resultado

    def guardar(resultado):
        registro["pasadas"].append(resultado)
        print(resultado, flush=True)
        salida.with_suffix(".json").write_text(json.dumps(registro, indent=2) + "\n")

    aptas = []
    for numero, (letra, velocidad) in enumerate(orden, 1):
        guardar(medir(numero, letra, velocidad))
        if letra == "y" and all(r["precision_aceptable"] for r in registro["pasadas"][-2:]):
            aptas.append(velocidad)

    registro["velocidad_validada_mm_s"] = None
    for velocidad in reversed(aptas):
        numero = len(registro["pasadas"]) + 1
        for letra in ("y", "x"):
            guardar(medir(numero, letra, velocidad))
            numero += 1
        if all(r["precision_aceptable"] for r in registro["pasadas"][-2:]):
            registro["velocidad_validada_mm_s"] = velocidad
            break
    registro["estado"] = "completo"
except BaseException as exc:
    registro["error"] = str(exc)
    raise
finally:
    try:
        if intervencion:
            en.al_evento = None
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
