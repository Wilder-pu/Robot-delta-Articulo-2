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

cli = argparse.ArgumentParser(description="Cuadrado, triángulo y hexágono con PD/PI H7")
cli.add_argument("--validar", action="store_true", help="Verificar las trayectorias sin acceder al hardware")
cli.add_argument("--figura", choices=("cuadrado", "triangulo", "hexagono", "cruz", "zigzag"),
                 help="Ejecutar una sola figura")
cli.add_argument("--apotema", type=float, default=50,
                 help="Apotema del hexágono en mm (por defecto, 50)")
cli.add_argument("--ciclos", type=int, default=1,
                 help="Veces que se repite la secuencia de figuras")
cli.add_argument("--desplazamiento-z", type=float, default=0,
                 help="Desplazamiento vertical del plano de las figuras en mm")
cli.add_argument("--solo-posicionar", action="store_true",
                 help="Ir al centro validado y detenerse allí")
cli.add_argument("--circulos-y-cuadrados", action="store_true",
                 help="Ejecutar tres círculos de diámetro 100 mm y dos cuadrados")
cli.add_argument("--lado-cuadrado", type=float, default=100,
                 help="Lado del cuadrado en mm")
cli.add_argument("--velocidad", type=float, default=300,
                 help="Velocidad pico de consigna en mm/s")
cli.add_argument("--comparar-mpc", action="store_true",
                 help="Comparar el MPC base y suave con H7 en la cruz")
cli.add_argument("--candidato-mpc", type=Path, action="append",
                 help="JSON de un candidato para comparar con el perfil suave. Se puede repetir")
cli.add_argument("--retardo-referencia-ms", type=float, default=0.,
                 help="Retardo de la referencia que recibe el MPC durante la comparación")
cli.add_argument("--jerk-continuo", action="store_true",
                 help="Usar tramos con jerk cero en ambos extremos de la cruz")
cli.add_argument("--curva-s", action="store_true",
                 help="Probar un candidato con una referencia de aceleración trapezoidal")
cli.add_argument("--cruz-de-punta-a-punta", action="store_true",
                 help="Cruzar cada eje entre sus dos puntas sin parar en el centro")
cli.add_argument("--zigzag-ida-vuelta", action="store_true",
                 help="Recorrer el zigzag y volver por las mismas diagonales")
opciones = cli.parse_args()
if opciones.comparar_mpc and (opciones.figura not in ("cruz", "zigzag", "hexagono") or opciones.solo_posicionar):
    cli.error("--comparar-mpc requiere --figura cruz, zigzag o hexagono")
if opciones.figura == "zigzag" and not opciones.curva_s:
    cli.error("--figura zigzag requiere --curva-s")
if opciones.zigzag_ida_vuelta and opciones.figura != "zigzag":
    cli.error("--zigzag-ida-vuelta requiere --figura zigzag")
if opciones.candidato_mpc and not opciones.comparar_mpc:
    cli.error("--candidato-mpc requiere --comparar-mpc")
if not np.isfinite(opciones.retardo_referencia_ms) or not 0 <= opciones.retardo_referencia_ms <= 20:
    cli.error("--retardo-referencia-ms debe estar entre 0 y 20")
if opciones.retardo_referencia_ms and not opciones.comparar_mpc:
    cli.error("--retardo-referencia-ms requiere --comparar-mpc")
if opciones.jerk_continuo and not opciones.comparar_mpc:
    cli.error("--jerk-continuo requiere --comparar-mpc")
if opciones.curva_s and (not opciones.comparar_mpc or len(opciones.candidato_mpc or []) != 1
                        or opciones.jerk_continuo):
    cli.error("--curva-s requiere un candidato MPC y excluye --jerk-continuo")
if opciones.cruz_de_punta_a_punta and (not opciones.curva_s or opciones.figura != "cruz"):
    cli.error("--cruz-de-punta-a-punta requiere --curva-s y --figura cruz")
if not np.isfinite(opciones.apotema) or opciones.apotema <= 0:
    cli.error("--apotema debe ser un número positivo y finito")
if opciones.ciclos < 1:
    cli.error("--ciclos debe ser un entero positivo")
if not np.isfinite(opciones.desplazamiento_z):
    cli.error("--desplazamiento-z debe ser finito")
if not np.isfinite(opciones.lado_cuadrado) or opciones.lado_cuadrado <= 0:
    cli.error("--lado-cuadrado debe ser positivo y finito")
velocidad_maxima = 400 if opciones.curva_s else 300
if not np.isfinite(opciones.velocidad) or not 5 <= opciones.velocidad <= velocidad_maxima:
    cli.error(f"--velocidad debe estar entre 5 y {velocidad_maxima} mm/s")
signal.signal(signal.SIGTERM, interrumpir)
ajustes = json.loads(Path("datos/cascada.json").read_text())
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

def muestrear(duracion, minimo=-610):
    fin = time.monotonic() + duracion
    errores_imu = imu.errores
    while True:
        enc = hw.encoders()
        hw.estado()
        if (not hw.lazo or not hw.homed or not hw.ena or hw.paro_seg
                or min(enc["c"]) < minimo or max(enc["c"]) > 12
                or max(abs(enc["e"])) > 105 or not imu.ok
                or imu.errores != errores_imu):
            raise RuntimeError(f"Ensayo interrumpido por telemetría fuera de margen: {enc}; IMU {imu.error}")
        if time.monotonic() >= fin:
            return enc["c"]
        time.sleep(.012)

ruta_suave = Path("datos/ensayos/20261123_175904_vibracion_cascada/cascada_seleccionada.json")
seleccionado = json.loads(ruta_suave.read_text())
if seleccionado["ganancias"] != h7:
    raise RuntimeError("La configuración suave utiliza otras ganancias articulares")
perfiles = {"suave": seleccionado["params"]}
if opciones.comparar_mpc:
    perfiles = {
        "base": {**ajustes["params"], "wj": .001, "wc": .01, "amax": 3000., "jmax": 60000.},
        "suave": ajustes["params"],
    }
    if opciones.candidato_mpc:
        perfiles = {"suave": ajustes["params"]}
        for indice, ruta in enumerate(opciones.candidato_mpc, 1):
            candidato = json.loads(ruta.read_text())
            if not isinstance(candidato, dict) or set(candidato) - set(Cascada.PARAMS):
                cli.error(f"El candidato de {ruta} contiene parámetros MPC desconocidos")
            nombre = "candidato" if indice == 1 else f"candidato_{indice}"
            perfiles[nombre] = {**ajustes["params"], **candidato}
    if opciones.curva_s:
        perfiles.pop("suave")
    registro["perfiles_mpc"] = perfiles
dt = .02
par = perfiles["candidato"] if opciones.curva_s else perfiles["suave"]
centro = cinematica.fk_mj(cfg.de_cuentas([-575]*3)) * 1000
centro[2] += opciones.desplazamiento_z
espacio = limites.construir_lim(cfg)
cuadrado = (opciones.lado_cuadrado/2) * np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]])
triangulo = np.array([[0, 100/np.sqrt(3)], [-50, -50/np.sqrt(3)],
                      [50, -50/np.sqrt(3)]])
angulos = np.pi/6 + np.arange(6) * np.pi/3
hexagono = (opciones.apotema/np.cos(np.pi/6)) * np.column_stack((np.cos(angulos), np.sin(angulos)))
vertices = {"cuadrado": cuadrado, "triangulo": triangulo, "hexagono": hexagono,
            "cruz": np.array([[0, 0], [100, 0], [0, 0], [-100, 0],
                              [0, 0], [0, 100], [0, 0], [0, -100]]),
            "zigzag": np.array([[-90, -80], [90, -40], [-90, 0], [90, 40], [-90, 80]])}
if opciones.zigzag_ida_vuelta:
    vertices["zigzag"] = np.vstack((vertices["zigzag"], vertices["zigzag"][-2::-1]))
formas = (opciones.figura,) if opciones.figura else ("cuadrado", "triangulo", "hexagono")
if opciones.circulos_y_cuadrados:
    if opciones.figura not in (None, "cuadrado") or opciones.solo_posicionar or opciones.ciclos != 1:
        cli.error("--circulos-y-cuadrados admite la secuencia completa o --figura cuadrado")
    if opciones.figura is None:
        formas = ("circulo", "cuadrado")
secuencia = ("circulo",)*3 + ("cuadrado",)*2 if formas == ("circulo", "cuadrado") else formas
limites_configurados = opciones.circulos_y_cuadrados or opciones.figura in ("cruz", "zigzag") or opciones.comparar_mpc
tolerancia_rms, tolerancia_pico = .55, 1.5
perimetros = {
    forma: float(np.linalg.norm(np.roll(puntos, -1, axis=0) - puntos, axis=1).sum())
    for forma, puntos in vertices.items() if forma in formas
}
if "circulo" in formas:
    perimetros["circulo"] = 100*np.pi
if "zigzag" in formas:
    perimetros["zigzag"] = float(np.linalg.norm(np.diff(vertices["zigzag"], axis=0), axis=1).sum())
if opciones.cruz_de_punta_a_punta:
    vertices["cruz"] = np.array([[0, 0], [-100, 0], [100, 0], [0, 0],
                                 [0, -100], [0, 100]])

def preparar_curva_s(distancia, velocidad, amax, jmax):
    aceleracion = min(amax, np.sqrt(velocidad*jmax))
    rampa = aceleracion/jmax
    meseta = max(0., velocidad/aceleracion-rampa)
    crucero = distancia/velocidad-(2*rampa+meseta)
    if crucero < -1e-9:
        raise ValueError("El tramo es demasiado corto para la velocidad, aceleración y jerk solicitados")
    duraciones = np.array([rampa, meseta, rampa, max(0., crucero), rampa, meseta, rampa])
    jerks = np.array([jmax, 0., -jmax, 0., -jmax, 0., jmax])
    estados = np.zeros((8, 3))
    for i, (h, j) in enumerate(zip(duraciones, jerks)):
        x, v, a = estados[i]
        estados[i+1] = (x+v*h+a*h*h/2+j*h**3/6, v+a*h+j*h*h/2, a+j*h)
    return np.r_[0., np.cumsum(duraciones)], jerks, estados

curva_s = None
distancia_curva_s = 200. if opciones.cruz_de_punta_a_punta else 100.
if opciones.figura in ("zigzag", "hexagono"):
    puntos = vertices[opciones.figura]
    distancia_curva_s = float(np.linalg.norm(puntos[1]-puntos[0]))
if opciones.curva_s:
    curva_s = preparar_curva_s(distancia_curva_s, opciones.velocidad, .99375*par["amax"], (21500/22000)*par["jmax"])

def definir(forma, velocidad):
    cero = np.zeros(2)
    if opciones.cruz_de_punta_a_punta:
        ruta = vertices[forma]
        duracion = curva_s[0][-1]
        duraciones = (2.5, duracion, 2.5, 2.5, duracion, 2.5)
        extremos = np.vstack((ruta, cero))
        segmentos = [(cero, cero, .40), *zip(extremos, extremos[1:], duraciones), (cero, cero, .40)]
        return segmentos, np.r_[0, np.cumsum([tramo for _, _, tramo in segmentos])]
    inicio = np.array([50., 0.]) if forma == "circulo" else vertices[forma][0]
    segmentos = [(cero, cero, .40), (cero, inicio, 2.5)]
    if forma == "circulo":
        segmentos.append((inicio, inicio, 1.875*perimetros[forma]/velocidad))
    else:
        puntos = vertices[forma]
        factor_pico = 2.1875 if opciones.jerk_continuo else 1.875
        lados = zip(puntos, puntos[1:]) if forma == "zigzag" else zip(puntos, np.roll(puntos, -1, axis=0))
        for desde, hasta in lados:
            duracion = curva_s[0][-1] if curva_s else factor_pico*np.linalg.norm(hasta-desde)/velocidad
            segmentos.append((desde, hasta, duracion))
    fin = vertices[forma][-1] if forma == "zigzag" else inicio
    segmentos.extend([(fin, cero, 2.5), (cero, cero, .40)])
    tiempos = np.r_[0, np.cumsum([tramo for _, _, tramo in segmentos])]
    return segmentos, tiempos

def referencia(t, n, forma, tiempos):
    segmentos, _ = planes[forma]
    p = np.tile(centro, (n, 1))
    v = np.zeros_like(p)
    a = np.zeros_like(p)
    for indice, instante in enumerate(t + dt*np.arange(n)):
        k = int(np.clip(np.searchsorted(tiempos, instante, side="right")-1, 0, len(segmentos)-1))
        desde, hasta, tramo = segmentos[k]
        tramo_rapido = k in (2, 5) if opciones.cruz_de_punta_a_punta else 2 <= k < len(segmentos)-2
        if curva_s and tramo_rapido:
            fronteras, jerks, estados = curva_s
            local = np.clip(instante-tiempos[k], 0., tramo)
            fase = min(np.searchsorted(fronteras, local, side="right")-1, len(jerks)-1)
            h = local-fronteras[fase]
            x0, v0, a0 = estados[fase]
            j = jerks[fase]
            direccion = (hasta-desde)/distancia_curva_s
            p[indice,:2] += desde+direccion*(x0+v0*h+a0*h*h/2+j*h**3/6)
            v[indice,:2] = direccion*(v0+a0*h+j*h*h/2)
            a[indice,:2] = direccion*(a0+j*h)
            continue
        u = np.clip((instante-tiempos[k])/tramo, 0, 1)
        f = 10*u**3-15*u**4+6*u**5
        df = (30*u**2-60*u**3+30*u**4)/tramo
        ddf = (60*u-180*u**2+120*u**3)/tramo**2
        if opciones.jerk_continuo:
            f = u**4*(35-84*u+70*u**2-20*u**3)
            df = 140*u**3*(1-u)**3/tramo
            ddf = 420*u**2*(1-u)**2*(1-2*u)/tramo**2
        if forma == "circulo" and k == 2:
            angulo = 2*np.pi*f
            p[indice,:2] += 50*np.array([np.cos(angulo), np.sin(angulo)])
            v[indice,:2] = 100*np.pi*df*np.array([-np.sin(angulo), np.cos(angulo)])
        else:
            p[indice,:2] += desde + (hasta-desde)*f
            v[indice,:2] = (hasta-desde)*df
            a[indice,:2] = (hasta-desde)*ddf
    return p, v, a

velocidad = opciones.velocidad
planes = {forma: definir(forma, velocidad) for forma in formas}
validador = Cascada(cfg, cinematica, limites, espacio, Sensores(cfg, cinematica, imu), params=par)
art_centro = validador.articulares(centro, np.zeros(3))
if art_centro is None or not np.allclose(art_centro[0], art_centro[0][0]):
    raise RuntimeError("El centro no permite una aproximación articular simétrica")
cuentas_centro = art_centro[0]
if not limites_configurados and (min(cuentas_centro) < -602 or max(cuentas_centro) > -338):
    raise RuntimeError("El centro queda fuera del margen de aproximación del ensayo")
if limites_configurados:
    for z in np.linspace(cinematica.fk_mj(cfg.de_cuentas([0]*3))[2]*1000, centro[2], 501):
        p = np.array([*centro[:2], z])
        art = validador.articulares(p, np.zeros(3))
        if art is None or not validador.permitido(p) or np.any(art[2] < lo) or np.any(art[2] > hi):
            raise RuntimeError(f"Aproximación fuera del espacio de trabajo en {p}")
cuentas_limite = np.sort(np.array([cfg.a_cuentas(lo), cfg.a_cuentas(hi)]), axis=0)
min_ref = cuentas_limite[0] + 40 if limites_configurados else -1160
max_ref = np.minimum(cuentas_limite[1] - 40, -115) if limites_configurados else -115
margenes = {}
for forma, (_, tiempos) in planes.items():
    min_cuentas, max_cuentas, max_v = 0, -1200, 0
    for instante in np.linspace(0, tiempos[-1], 1801):
        p, v, _ = referencia(instante, 1, forma, tiempos)
        art = validador.articulares(p[0], v[0])
        if art is None or not validador.permitido(p[0]):
            raise RuntimeError(f"{forma} fuera del espacio de trabajo en {p[0]}")
        cuentas, vcps, theta = art
        if (np.any(theta < lo) or np.any(theta > hi) or np.any(cuentas < min_ref)
                or np.any(cuentas > max_ref) or max(abs(vcps)) > .93*h7["vmax"]):
            raise RuntimeError(f"{forma} fuera del margen articular en {p[0]}: {cuentas}")
        min_cuentas = min(min_cuentas, float(min(cuentas)))
        max_cuentas = max(max_cuentas, float(max(cuentas)))
        max_v = max(max_v, float(max(abs(vcps))))
    margenes[forma] = [min_cuentas, max_cuentas, max_v]
registro["metodo"] = dict(dt_s=dt, centro_mm=centro.tolist(), velocidad_pico_mm_s=velocidad,
                          ciclos=opciones.ciclos,
                          perimetros_mm=perimetros, vertices_mm={forma: vertices[forma].tolist() for forma in formas if forma in vertices},
                          secuencia=secuencia,
                          perfiles_mpc=perfiles if opciones.comparar_mpc else None,
                          retardo_referencia_ms=opciones.retardo_referencia_ms,
                          jerk_continuo=opciones.jerk_continuo,
                          curva_s=opciones.curva_s,
                          cruz_de_punta_a_punta=opciones.cruz_de_punta_a_punta,
                          margenes_articulares=margenes,
                          control="MPC cartesiano con PD PI H7" if opciones.comparar_mpc
                          else "PD PI H7 en STM32, referencias directas")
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

if opciones.validar:
    print(json.dumps(registro["metodo"], indent=2))
    sys.exit(0)

if not Path(puerto).exists() or not Path(f"/dev/i2c-{config['bus']}").exists():
    sys.exit(f"El ensayo requiere {puerto} y /dev/i2c-{config['bus']}.")

carpeta = Path("datos/ensayos") / (datetime.now().strftime("%Y%m%d_%H%M%S") + "_poligonos_h7")
carpeta.mkdir()
reproduccion = carpeta / "reproduccion"
reproduccion.mkdir()
for ruta in (Path(__file__), Path("robot_config.json"), Path("datos/encoder.json"),
             Path("datos/imu_calibracion.json")):
    shutil.copy2(ruta, reproduccion / ruta.name)
salida = carpeta / "resumen"
(carpeta / "cascada_original.json").write_text(json.dumps(ajustes, indent=2) + "\n")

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
    total_homings = 1 if opciones.solo_posicionar else 3
    for numero_homing in range(1, total_homings + 1):
        intento = {"numero": numero_homing, "finales_iniciales": hw.sensores(), "valido": False}
        registro["homings"].append(intento)
        evento(f"Iniciando homing {numero_homing}/{total_homings}")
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
        evento(f"Homing {numero_homing}/{total_homings} correcto: finales {finales}, encoders {cuentas}")
    hw.iniciar(lo, hi)
    if not hw.lazo_cerrado():
        raise RuntimeError("El firmware no activó el lazo cerrado")
    if limites_configurados:
        for objetivo in np.linspace(np.zeros(3), cuentas_centro, int(np.ceil(max(abs(cuentas_centro))/55))+1)[1:]:
            hw.enviar_ref(objetivo, [0]*3, 500)
            espera = .80 if opciones.comparar_mpc else .60
            if max(abs(muestrear(espera, min(cuentas_centro)-12) - objetivo)) > 8:
                raise RuntimeError("Error de posición durante la aproximación")
    else:
        hw.enviar_ref([-160]*3, [0]*3, 500)
        hw.enviar_ref([-330]*3, [0]*3, 500)
        hw.enviar_ref(cuentas_centro, [0]*3, 500)
    minimo_centro = min(cuentas_centro)-12 if limites_configurados else -610
    if max(abs(muestrear(2.1, minimo_centro) - cuentas_centro)) > 8:
        raise RuntimeError("Error en la posición inicial del ensayo")

    def rms(vector):
        return float(np.sqrt(np.mean(vector**2)))

    def medir(numero, letra, velocidad, nombre):
        _, tiempos = planes[letra]
        minimo, maximo = margenes[letra][:2]
        min_enc, max_enc = (minimo-30, maximo+30) if limites_configurados else (-1190, -100)
        duracion = tiempos[-1] + 1.2
        eje = letra
        sensores = Sensores(cfg, cinematica, imu)
        cas = Cascada(cfg, cinematica, limites, limites.construir_lim(cfg),
                      sensores, params=perfiles.get(nombre, par), reloj=time.monotonic)
        cas.arrancar(hw)
        if max(abs(muestrear(0, minimo_centro) - cuentas_centro)) > 8:
            raise RuntimeError("El robot no está en el centro al iniciar la pasada")
        pose, _, _ = referencia(0, cas.mpc.N, eje, tiempos)
        if not cas.permitido(pose[0]):
            raise RuntimeError("El centro de la prueba está fuera del espacio de trabajo")
        archivo = carpeta / f"{numero:02d}_{letra}_{velocidad:g}mm_s_{nombre}"
        filas = []
        muestras_imu = []
        t0 = time.monotonic() + .6
        origen_imu = time.time() + (t0 - time.monotonic())
        cursor_imu = origen_imu - .7
        errores = imu.errores
        revisar = -1.0
        origen_segmentos = None
        segmentos = 0
        print(f"Pasada {numero} · {letra.upper()} · {velocidad:g} mm/s · {nombre}", flush=True)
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
                if origen_segmentos is None:
                    origen_segmentos = time.monotonic()
                    huecos_inicio = hw.rvacios
                if opciones.comparar_mpc:
                    p, v, a = referencia(t - opciones.retardo_referencia_ms/1000, cas.mpc.N, eje, tiempos)
                    r = cas.paso(hw, p, v, a)
                else:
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
                r["P_enc"] = p_enc * 1000
                if not opciones.comparar_mpc:
                    r["p_est"] = r["P_enc"]
                if t >= revisar:
                    hw.estado()
                    if not hw.lazo or not hw.homed or not hw.ena or hw.paro_seg:
                        raise RuntimeError(f"Estado de la STM32 fuera de margen en {nombre}")
                    revisar = t + .10
                if (min(enc["c"]) < min_enc or max(enc["c"]) > max_enc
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
        intervalos = [(tiempos[2], tiempos[3]), (tiempos[5], tiempos[6])] if opciones.cruz_de_punta_a_punta else [
            (tiempos[2], tiempos[-3])]
        tramos = np.logical_or.reduce([(utiles[:,0] >= ini) & (utiles[:,0] <= fin) for ini, fin in intervalos])
        error_rapido = errores_fk[tramos]
        v_real = np.linalg.norm(np.gradient(utiles[:, 4:7], utiles[:, 0], axis=0), axis=1)
        ventanas_contorno = [(t >= ini) & (t <= fin) for ini, fin in intervalos]
        contorno = np.logical_or.reduce(ventanas_contorno)
        vibracion_contorno = banda[contorno] / pesos[contorno]
        reposo = (t >= tiempos[-1]+.30) & (t <= tiempos[-1]+.85)
        vibracion_reposo = banda[reposo] / pesos[reposo]
        resultado = dict(pasada=numero, vibracion_contorno_rms_m_s2=rms(vibracion_contorno), vibracion_reposo_rms_m_s2=rms(vibracion_reposo),
                         ganancias_pd_pi={k: candidatos[nombre][k] for k in ("kpp","kdp","kpv","kiv")}, perfil=nombre, figura=letra,
                         velocidad_ref_pico_mm_s=velocidad,
                         velocidad_fk_pico_mm_s=float(np.max(abs(v_real[tramos]))),
                         error_tramo_rms_mm=rms(error_rapido),
                         error_tramo_pico_mm=float(error_rapido.max()),
                         tiempos_s=tiempos.tolist(),
                         perimetro_ref_mm=perimetros[letra],
                         ancho_enc_mm=float(np.ptp(utiles[tramos,4])),
                         alto_enc_mm=float(np.ptp(utiles[tramos,5])),
                         cierre_enc_mm=float(np.linalg.norm(utiles[-1,4:7]-utiles[0,4:7])) if opciones.cruz_de_punta_a_punta or letra == "zigzag"
                         else float(np.linalg.norm(utiles[tramos,4:7][-1]-utiles[tramos,4:7][0])),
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
        if opciones.comparar_mpc:
            energia_banda, energia_ventana = 0., 0.
            for mascara in ventanas_contorno:
                datos_contorno = uniforme[mascara]
                ventana_contorno = np.hanning(len(datos_contorno))
                frecuencias = np.fft.rfftfreq(len(ventana_contorno), .01)
                espectro_contorno = np.fft.rfft((datos_contorno-datos_contorno.mean(axis=0))*ventana_contorno[:,None], axis=0)
                espectro_contorno[(frecuencias < 4) | (frecuencias > 35)] = 0
                banda_contorno = np.fft.irfft(espectro_contorno, n=len(ventana_contorno), axis=0)
                energia_banda += float(np.sum(banda_contorno**2))
                energia_ventana += float(np.sum(ventana_contorno**2))
            resultado["vibracion_contorno_normalizada_m_s2"] = float(np.sqrt(energia_banda/energia_ventana))
            resultado["mpc_p95_ms"] = float(np.percentile(utiles[:,22], 95))
        hw.parar()
        hw.lazo_cerrado(False)
        return resultado

    def guardar(resultado):
        registro["pasadas"].append(resultado)
        print(resultado, flush=True)
        salida.with_suffix(".json").write_text(json.dumps(registro, indent=2) + "\n")

    candidatos = {"H7": dict(h7)}
    if opciones.comparar_mpc:
        candidatos.update({nombre: h7 for nombre in perfiles})
    adelantos = {"H7": 0.0}
    if opciones.solo_posicionar:
        cuentas = hw.encoders()["c"]
        posicion = cinematica.fk_mj(cfg.de_cuentas(cuentas)) * 1000
        registro["posicion_estimada_mm"] = posicion.tolist()
        evento(f"Centro alcanzado según encoders: {posicion.round(3).tolist()} mm")
    for ciclo in range(1, opciones.ciclos + 1 if not opciones.solo_posicionar else 1):
        evento(f"Ciclo {ciclo}/{opciones.ciclos}")
        orden = tuple(perfiles) if ciclo % 2 else tuple(reversed(perfiles))
        pasadas = [(formas[0], nombre) for nombre in orden] if opciones.comparar_mpc else [(figura, "H7") for figura in secuencia]
        for indice, (figura, nombre) in enumerate(pasadas, 1):
            numero = (ciclo - 1) * len(pasadas) + indice
            resultado = medir(numero, figura, velocidad, nombre)
            resultado["ciclo"] = ciclo
            guardar(resultado)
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
