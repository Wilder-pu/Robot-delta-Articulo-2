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

cli = argparse.ArgumentParser(description="Prueba física de velocidad horizontal con PD y PI H7")
cli.add_argument("--velocidades", nargs="+", type=int, help="Velocidades pico de referencia en mm/s")
opciones = cli.parse_args()
signal.signal(signal.SIGTERM, interrumpir)
carpeta = Path("datos/ensayos") / (datetime.now().strftime("%Y%m%d_%H%M%S") + "_precision_pd_pi_300mm_s")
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
    registro["ganancias_iniciales"] = dict(registro["ganancias"])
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
    ruta_suave = Path("datos/ensayos/20261123_175904_vibracion_cascada/cascada_seleccionada.json")
    seleccionado = json.loads(ruta_suave.read_text())
    if seleccionado["ganancias"] != h7:
        raise RuntimeError("La configuración suave utiliza otras ganancias articulares")
    perfiles = {"suave": seleccionado["params"]}
    dt = .02
    par = perfiles["suave"]
    centro = cinematica.fk_mj(cfg.de_cuentas([-575]*3)) * 1000
    espacio = limites.construir_lim(cfg)
    formas = ("cuadrado", "circulo", "hexagono")
    cuadrado = np.array([[50, 50], [-50, 50], [-50, -50], [50, -50]])
    angulos = np.arange(6) * np.pi/3
    hexagono = (50 / np.cos(np.pi/6)) * np.column_stack([np.cos(angulos), np.sin(angulos)])
    vertices = {"cuadrado": cuadrado, "circulo": np.array([[50, 0]]), "hexagono": hexagono}
    tolerancia_rms, tolerancia_pico = .55, 1.5
    perimetros = {"cuadrado": 400, "circulo": 100*np.pi, "hexagono": 12*50*np.tan(np.pi/6)}

    def definir(forma, velocidad):
        puntos = vertices[forma]
        inicio = puntos[0]
        segmentos = [(np.zeros(2), np.zeros(2), .40, False),
                     (np.zeros(2), inicio, 1.25, False)]
        if forma == "circulo":
            segmentos.append((inicio, inicio, 1.875*perimetros[forma]/velocidad, True))
        else:
            for desde, hasta in zip(puntos, np.roll(puntos, -1, axis=0)):
                segmentos.append((desde, hasta, 1.875*np.linalg.norm(hasta-desde)/velocidad, False))
        segmentos.extend([(inicio, np.zeros(2), 1.25, False),
                          (np.zeros(2), np.zeros(2), .40, False)])
        tiempos = np.r_[0, np.cumsum([item[2] for item in segmentos])]
        return segmentos, tiempos

    def referencia(t, n, forma, tiempos):
        segmentos, _ = planes[forma]
        p = np.tile(centro, (n, 1))
        v = np.zeros_like(p)
        a = np.zeros_like(p)
        for indice, instante in enumerate(t + dt*np.arange(n)):
            k = int(np.clip(np.searchsorted(tiempos, instante, side="right")-1, 0, len(segmentos)-1))
            desde, hasta, tramo, arco = segmentos[k]
            u = np.clip((instante-tiempos[k])/tramo, 0, 1)
            f = 10*u**3-15*u**4+6*u**5
            df = (30*u**2-60*u**3+30*u**4)/tramo
            if arco:
                giro = 2*np.pi*f
                p[indice,:2] += 50*np.array([np.cos(giro), np.sin(giro)])
                v[indice,:2] = 100*np.pi*df*np.array([-np.sin(giro), np.cos(giro)])
            else:
                p[indice,:2] += desde + (hasta-desde)*f
                v[indice,:2] = (hasta-desde)*df
        return p, v, a

    velocidad = 300
    planes = {forma: definir(forma, velocidad) for forma in formas}
    validador = Cascada(cfg, cinematica, limites, espacio, Sensores(cfg, cinematica, imu), params=par)
    margenes = {}
    for forma, (_, tiempos) in planes.items():
        min_cuentas, max_cuentas, max_v = 0, -1200, 0
        for instante in np.linspace(0, tiempos[-1], 1801):
            p, v, _ = referencia(instante, 1, forma, tiempos)
            art = validador.articulares(p[0], v[0])
            if art is None or not validador.permitido(p[0]):
                raise RuntimeError(f"{forma} fuera del espacio de trabajo en {p[0]}")
            cuentas, vcps, theta = art
            if (np.any(theta < lo) or np.any(theta > hi) or min(cuentas) < -1160
                    or max(cuentas) > -115 or max(abs(vcps)) > .93*h7["vmax"]):
                raise RuntimeError(f"{forma} fuera del margen articular en {p[0]}: {cuentas}")
            min_cuentas = min(min_cuentas, float(min(cuentas)))
            max_cuentas = max(max_cuentas, float(max(cuentas)))
            max_v = max(max_v, float(max(abs(vcps))))
        margenes[forma] = [min_cuentas, max_cuentas, max_v]
    registro["metodo"] = dict(dt_s=dt, centro_mm=centro.tolist(), velocidad_pico_mm_s=velocidad,
                              perimetros_mm=perimetros, vertices_mm={k: v.tolist() for k,v in vertices.items()},
                              margenes_articulares=margenes, control="PD PI H7 en STM32, referencias directas")
    for forma, (_, tiempos) in planes.items():
        instantes = np.linspace(0, tiempos[-1], 2401)
        velocidades_articulares = []
        for instante in instantes:
            p, v, _ = referencia(instante, 1, forma, tiempos)
            velocidades_articulares.append(validador.articulares(p[0], v[0])[1])
        aceleracion = np.max(np.abs(np.gradient(velocidades_articulares, instantes, axis=0)))
        if aceleracion > .9*h7["slew"]:
            raise RuntimeError(f"{forma}: aceleracion articular fuera de margen ({aceleracion:.0f} cuentas/s²)")
        registro["metodo"].setdefault("aceleracion_articular_pico_cuentas_s2", {})[forma] = float(aceleracion)
    print("Trayectorias validadas:", margenes, flush=True)
    hw.iniciar(lo, hi)
    if not hw.lazo_cerrado():
        raise RuntimeError("El firmware no activó el lazo cerrado")
    hw.enviar_ref([-160]*3, [0]*3, 500)
    hw.enviar_ref([-330]*3, [0]*3, 500)
    hw.enviar_ref([-575]*3, [0]*3, 500)
    if max(abs(muestrear(2.1) + 575)) > 8:
        raise RuntimeError("Error en la posición inicial del ensayo")

    def rms(vector):
        return float(np.sqrt(np.mean(vector**2)))

    def medir(numero, letra, velocidad, nombre):
        _, tiempos = planes[letra]
        duracion = tiempos[-1] + 1.2
        eje = letra
        sensores = Sensores(cfg, cinematica, imu)
        cas = Cascada(cfg, cinematica, limites, limites.construir_lim(cfg),
                      sensores, params=par, reloj=time.monotonic)
        cas.arrancar(hw)
        pose, _, _ = referencia(0, cas.mpc.N, eje, tiempos)
        if not cas.permitido(pose[0]):
            raise RuntimeError("El centro de la prueba está fuera del espacio de trabajo")
        archivo = carpeta / f"{numero:02d}_{letra}_{velocidad}mm_s_{nombre}"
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
                t_cmd = origen_segmentos - t0 + segmentos * dt + adelantos[nombre]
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
                if (min(enc["c"]) < -1190 or max(enc["c"]) > -100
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
        tramos = (utiles[:,0] >= tiempos[2]) & (utiles[:,0] <= tiempos[-3])
        error_rapido = errores_fk[tramos]
        v_real = np.linalg.norm(np.gradient(utiles[:, 4:7], utiles[:, 0], axis=0), axis=1)
        contorno = (t >= tiempos[2]) & (t <= tiempos[-3])
        vibracion_contorno = banda[contorno] / pesos[contorno]
        resultado = dict(pasada=numero, vibracion_contorno_rms_m_s2=rms(vibracion_contorno),
                         ganancias_pd_pi={k: candidatos[nombre][k] for k in ("kpp","kdp","kpv","kiv")}, perfil=nombre, figura=letra,
                         velocidad_ref_pico_mm_s=velocidad,
                         velocidad_fk_pico_mm_s=float(np.max(abs(v_real[tramos]))),
                         error_tramo_rms_mm=rms(error_rapido),
                         error_tramo_pico_mm=float(error_rapido.max()),
                         tiempos_s=tiempos.tolist(),
                         perimetro_ref_mm=perimetros[letra],
                         ancho_enc_mm=float(np.ptp(utiles[tramos,4])),
                         alto_enc_mm=float(np.ptp(utiles[tramos,5])),
                         cierre_enc_mm=float(np.linalg.norm(utiles[tramos,4:7][-1]-utiles[tramos,4:7][0])),
                         vibracion_rms_m_s2=rms(banda)/rms(pesos),
                         aceleracion_pico_m_s2=float(np.max(np.linalg.norm(uniforme, axis=1))),
                         error_fk_rms_mm=rms(errores_fk), error_fk_pico_mm=float(errores_fk.max()),
                         error_articular_pico_cuentas=float(np.max(abs(utiles[:,16:19]))),
                         huecos_cola_firmware=hw.rvacios - huecos_inicio,
                         muestras_imu=len(lecturas), ciclos=len(utiles))
        resultado["precision_aceptable"] = (
            resultado["error_tramo_rms_mm"] <= tolerancia_rms
            and resultado["error_tramo_pico_mm"] <= tolerancia_pico
        )
        hw.parar()
        hw.lazo_cerrado(False)
        return resultado

    def guardar(resultado):
        registro["pasadas"].append(resultado)
        print(resultado, flush=True)
        salida.with_suffix(".json").write_text(json.dumps(registro, indent=2) + "\n")

    candidatos = {
        "H7": dict(h7),
        "H7_adelanto": dict(h7),
        "respuesta": dict(h7, kpp=8.5, kdp=.025, kpv=.15, kiv=.75),
    }
    adelantos = {"H7": 0.0, "H7_adelanto": .001, "respuesta": .001}
    registro["adelanto_s"] = adelantos
    registro["candidatos"] = candidatos

    def pasar(perfil, forma, ronda):
        ganancias = candidatos[perfil]
        hw.ganancias(ganancias)
        if hw.ganancias() != ganancias:
            raise RuntimeError(f"No coinciden las ganancias leidas de {perfil}")
        evento(f"{ronda} · {perfil} · {forma} · 300 mm/s")
        resultado = medir(len(registro["pasadas"])+1, forma, velocidad, perfil)
        resultado["ronda"] = ronda
        guardar(resultado)

    def comparar(perfil, ronda):
        filas = [p for p in registro["pasadas"] if p["ronda"] == ronda]
        ref = {p["figura"]: p for p in filas if p["perfil"] == "H7"}
        prueba = [p for p in filas if p["perfil"] == perfil]
        razones = {p["figura"]: p["error_tramo_rms_mm"]/ref[p["figura"]]["error_tramo_rms_mm"] for p in prueba}
        vibracion = {p["figura"]: p["vibracion_contorno_rms_m_s2"]/ref[p["figura"]]["vibracion_contorno_rms_m_s2"] for p in prueba}
        return dict(perfil=perfil, razones=razones, vibracion=vibracion,
                    promedio=float(np.mean(list(razones.values()))),
                    peor_pico=max(p["error_tramo_pico_mm"] for p in prueba),
                    pico_H7=max(p["error_tramo_pico_mm"] for p in ref.values()),
                    apto=all(p["precision_aceptable"] and p["huecos_cola_firmware"] == 0 for p in prueba))
    perfiles_ordenados = list(candidatos)
    for indice, forma in enumerate(formas):
        orden = perfiles_ordenados[indice:] + perfiles_ordenados[:indice]
        for perfil in orden:
            pasar(perfil, forma, "barrido")
    tabla = [comparar(perfil, "barrido") for perfil in candidatos if perfil != "H7"]
    registro["comparacion_barrido"] = tabla
    aptos = [p for p in tabla if p["apto"] and p["promedio"] < .95 and max(p["razones"].values()) <= 1.10 and max(p["vibracion"].values()) <= 1.10 and p["peor_pico"] <= p["pico_H7"] + .10]
    elegido = "H7"
    if aptos:
        mejor = min(aptos, key=lambda p: p["promedio"])["perfil"]
        for indice, forma in enumerate(reversed(formas)):
            for perfil in ((mejor, "H7") if indice % 2 == 0 else ("H7", mejor)):
                pasar(perfil, forma, "confirmacion")
        confirmado = comparar(mejor, "confirmacion")
        registro["comparacion_confirmacion"] = confirmado
        if confirmado["apto"] and confirmado["promedio"] < .95 and max(confirmado["razones"].values()) <= 1.10 and max(confirmado["vibracion"].values()) <= 1.10 and confirmado["peor_pico"] <= confirmado["pico_H7"] + .10:
            elegido = mejor
    hw.ganancias(candidatos[elegido])
    registro["ganancias_finales"] = hw.ganancias()
    if registro["ganancias_finales"] != candidatos[elegido]:
        raise RuntimeError("No coinciden las ganancias finales")
    registro["perfil_elegido"] = elegido
    registro["control_recomendado"] = dict(ganancias=candidatos[elegido], adelanto_s=adelantos[elegido],
                                           frecuencia_ref_hz=50, velocidad_pico_mm_s=300)
    evento(f"Perfil seleccionado: {elegido}")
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
            if registro["estado"] != "completo" and "ganancias_iniciales" in registro:
                hw.ganancias(registro["ganancias_iniciales"])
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
