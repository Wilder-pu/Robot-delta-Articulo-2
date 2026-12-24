"""Banco de ensayos con un solo controlador evaluado en cada pasada."""
from bisect import bisect_left
import csv
from dataclasses import dataclass, field
from datetime import datetime, timezone
import fcntl
import json
from pathlib import Path
import re
import subprocess
import threading
import time

import numpy as np

from cascada import Cascada, Sensores
import cinematica as ds
from delta_fisico import Config, Fisico, pasos_rev_de, robot_defaults
from encoders import cargar_calibracion
from enlace import abrir_enlace
from imu_bno055 import ImuBNO055, ImuSimulada
import limites as LIM
from mpc_delta import pesos_tarea
from trayectoria import DT, Trayectoria
from resultados import exceso_perpendicular, json_atomico, metricas, vibracion


RAIZ = Path(__file__).resolve().parent
PROYECTO = RAIZ.parent
MODOS = {"cinematica": "Solo cinemática", "pd": "PD de posición", "pi": "PI de velocidad",
         "pd_pi": "PD → PI en cascada", "mpc": "MPC articular",
         "mpc_sin_imu": "MPC del efector sin IMU + cascada", "mpc_imu": "MPC del efector con IMU + cascada"}
MPC_EFECTOR = ("mpc_sin_imu", "mpc_imu")          # Artículo 2: MPC (maestro, 20 ms) sobre la misma cascada de la STM32
MPC_EFECTOR_JSON = Path(__file__).resolve().parents[2] / "00_base_comun/controlador_art2/mpc_efector.json"
# Artículo 2: cascada diseñada de cero (pruebas/disenar_cascada_art2.py). El nombre H7 se conserva solo como identificador.
H7 = json.loads((Path(__file__).resolve().parents[2] / "00_base_comun/controlador_art2/ganancias_art2.json").read_text())
LAZO = {
    "kpp": ("Kp de posición", 0, 200),
    "kdp": ("Kd de posición", 0, 5),
    "kpv": ("Kp de velocidad", 0, 5),
    "kiv": ("Ki de velocidad", 0, 100),
    "alfa": ("Alfa del observador", .01, 1),
    "beta": ("Beta del observador", 0, .5),
    "slew": ("Aceleración (cuentas/s²)", 1000, 80000),
    "vmax": ("Velocidad (cuentas/s)", 500, 5000),
}
MPC = dict(horizonte=25, jerk_deg_s3=5000, wq=1., wj=.002, wa=.001, wN=5., w_lateral=1.)
AJUSTES_MPC = {
    "horizonte": ("Horizonte (pasos)", 5, 60),
    "jerk_deg_s3": ("Jerk máximo (°/s³)", 100, 100000),
    "wq": ("Peso de seguimiento (wq)", .000001, 1000),
    "wj": ("Peso de jerk (wj)", .000001, 10),
    "wa": ("Peso de aceleración (wa)", 0, 1000),
    "w_lateral": ("Peso de aceleración lateral", 0, 1000),
    "wN": ("Peso del último paso (wN)", 0, 1000),
}
INACTIVAS = {"pd": ("kpv", "kiv"), "pi": ("kpp", "kdp"), "pd_pi": (), "mpc_sin_imu": (), "mpc_imu": ()}
ASENTAMIENTO = .5
UMBRAL_SEGUIMIENTO = 40


@dataclass
class RegistroEnVivo:
    id: str
    referencia: list
    seguimiento: list = field(default_factory=list)
    imu: list = field(default_factory=list)
    imu_cruda: list = field(default_factory=list)
    mpc: list = field(default_factory=list)
    inicio_unix_s: float | None = None
    referencia_temporal: np.ndarray | None = None
    duracion: float = 0.


def campos_controlador(modo):
    if modo == "cinematica":
        return {}
    rangos, valores = (AJUSTES_MPC, MPC) if modo == "mpc" else (LAZO, H7)
    return {k: dict(etiqueta=etiqueta, defecto=valores[k], min=minimo, max=maximo,
                    entero=k == "horizonte")
            for k, (etiqueta, minimo, maximo) in rangos.items() if k not in INACTIVAS.get(modo, ())}


def ajustes_controlador(modo, datos):
    campos = campos_controlador(modo)
    if not isinstance(datos, dict) or datos.keys() - campos.keys():
        raise ValueError("Los parámetros no corresponden al controlador seleccionado.")
    ajustes = {}
    for k, campo in campos.items():
        valor = datos.get(k, campo["defecto"])
        if (type(valor) not in (int, float) or not campo["min"] <= valor <= campo["max"]
                or (campo["entero"] and valor != int(valor))):
            raise ValueError(f"{campo['etiqueta']} debe estar entre {campo['min']:g} y {campo['max']:g}"
                             + (" y ser un número entero." if campo["entero"] else "."))
        if modo in INACTIVAS:
            # El comando T envía seis cifras significativas y la STM32 devuelve cuatro o un decimal.
            valor = round(float(f"{valor:.6g}"), 1 if k in ("slew", "vmax") else 4)
        ajustes[k] = int(valor) if campo["entero"] else valor
    ajustes.update(dict.fromkeys(INACTIVAS.get(modo, ()), 0.))
    return ajustes


class Comparador:
    def __init__(self, puerto, salida=None):
        self.puerto = puerto
        self.simulacion = puerto == "sim"
        self.salida = salida or RAIZ / ("SIMULACION" if self.simulacion else "RESULTADOS")
        d = robot_defaults()
        self.config = d
        self.cfg = Config(pasos_rev=pasos_rev_de(defaults=d), reduccion=d["reduccion"], signo=d["signo"],
                          home_deg=d["home_deg"], vmax_dps=d["vmax"], amax_dps2=d["amax"])
        for k, v in d.get("geometria", {}).items():
            if k in ("Rb", "L1", "L2", "Re"):
                setattr(ds.p, k, float(v))
        ds.montaje(d["espejo_y"])
        self.enc_cfg = d["encoder"]
        self.cfg.enc_cpr = int(self.enc_cfg["cpr"])
        self.cfg.enc_montaje = self.enc_cfg["montaje"]
        signo = cargar_calibracion(str(PROYECTO / "datos/encoder.json"))
        if signo is None and not self.simulacion:
            raise ValueError("Falta la calibración de los encoders en datos/encoder.json.")
        self.cfg.enc_signo = tuple(signo if signo is not None else self.enc_cfg["signo"])
        self.lim = LIM.construir_lim(self.cfg)
        self.sensor = Sensores(self.cfg, ds)
        self.ik = Cascada(self.cfg, ds, LIM, self.lim, self.sensor, dt=DT)
        self.lo, self.hi, _ = ds.rango_articular(self.lim)
        i = d["imu"]
        direccion = i["direccion"]
        if isinstance(direccion, str):
            direccion = int(direccion, 0)
        self.imu = (ImuSimulada(ejes=i["ejes"]) if self.simulacion else
                    ImuBNO055(bus=i["bus"], direccion=direccion, ejes=i["ejes"], hz=i["hz"]))
        self.imu.iniciar()
        self.carpeta = str(PROYECTO / "datos")
        self._lock = threading.Lock()
        self._paro = threading.Event()
        self._hilo = None
        self._registro = None
        self.enlace = None
        self._hw_manual = None
        self._ganancias_manual = None
        self._posicion_manual = None
        self.actual = dict(fase="listo", mensaje="Configura la trayectoria y prepara la grabación.")
        self.salida.mkdir(parents=True, exist_ok=True)

    def estado(self):
        imu = self.imu.datos()
        ocupado = bool(self._hilo and self._hilo.is_alive())
        if not self.simulacion:
            imu["errores"] = self.imu.errores
        return dict(actual=self.actual, ocupado=ocupado, imu=imu, simulacion=self.simulacion,
                    manual=self._hw_manual is not None, posicion_manual=self._posicion_manual,
                    reloj_unix_s=time.time())

    def historial(self):
        salidas = []
        for ruta in sorted(self.salida.glob("*/resumen.json"), reverse=True):
            d = json.loads(ruta.read_text())
            salidas.append(d)
        return salidas

    @staticmethod
    def _puntos_referencia(tr):
        p, _ = tr.evaluar(np.linspace(0, tr.duracion, max(201, 4*len(tr.vertices))))
        return p.tolist()

    def previsualizar(self, datos):
        tr = Trayectoria(datos)
        return dict(puntos=self._puntos_referencia(tr), duracion_s=tr.duracion, clave=tr.clave)

    def telemetria(self, ident, desde_pos, desde_imu):
        registro = self._registro
        if registro is None:
            return dict(id=None, posicion=[], imu=[], siguiente_pos=0, siguiente_imu=0)
        nueva = registro.id != ident
        if nueva:
            desde_pos = desde_imu = 0

        # Los productores agregan filas, y el lector web copia lotes sin esperar al ciclo de control.
        posicion = registro.seguimiento[desde_pos:desde_pos+300]
        inicio = registro.inicio_unix_s
        imu = []
        if inicio is not None:
            if self.simulacion:
                desde_imu = max(desde_imu, bisect_left(registro.imu, 0., key=lambda fila: fila[0]))
                imu = registro.imu[desde_imu:desde_imu+500]
            else:
                cruda = registro.imu_cruda
                desde_imu = max(desde_imu, bisect_left(cruda, inicio, key=lambda fila: fila[0]))
                imu = [(ts-inicio, *a) for ts, a in cruda[desde_imu:desde_imu+500]]
        salida = dict(id=registro.id, posicion=[(f[0], *f[4:7]) for f in posicion], imu=imu,
                      siguiente_pos=desde_pos+len(posicion), siguiente_imu=desde_imu+len(imu))
        referencia_temporal = registro.referencia_temporal
        if imu and referencia_temporal is not None:
            salida["exceso_perpendicular"] = exceso_perpendicular(referencia_temporal, imu, registro.duracion)
        if nueva:
            salida["referencia"] = registro.referencia
        return salida

    def iniciar(self, datos, *, contexto_paper=None):
        nombre = datos.get("nombre")
        if not isinstance(nombre, str) or not 1 <= len(nombre.strip()) <= 80 or not nombre.strip().isprintable():
            raise ValueError("Escribe un nombre de 1 a 80 caracteres para la pasada.")
        nombre = nombre.strip()
        modo = datos.get("controlador")
        if not isinstance(modo, str) or modo not in MODOS:
            raise ValueError("Selecciona un controlador.")
        ajustes = ajustes_controlador(modo, datos.get("parametros", {}))
        tr = Trayectoria(datos)
        if datos.get("confirmado") is not True:
            raise ValueError("Confirma que la grabación está lista y que el robot puede hacer homing.")
        if tr.clave != datos.get("clave"):
            raise ValueError("Previsualiza la trayectoria actual antes de iniciar.")
        with self._lock:
            if self._hilo and self._hilo.is_alive():
                raise ValueError("Ya hay una pasada en marcha.")
            if self._hw_manual is not None:
                raise ValueError("Termina el movimiento manual antes de iniciar una pasada.")
            if not self.simulacion and not self.imu.datos()["ok"]:
                raise ValueError("El BNO055 no está entregando datos.")
            self._paro.clear()
            self._registro = None
            ident = f"{datetime.now():%Y%m%d_%H%M%S_%f}_{modo}"
            self.actual = dict(fase="validando", mensaje="Validando recorrido, límites y sensores.", nombre=nombre)
            self._hilo = threading.Thread(target=self._ejecutar,
                                          args=(tr, modo, ajustes, nombre, ident, contexto_paper),
                                          name="ensayo-delta")
            self._hilo.start()
            return ident

    def home(self, confirmado):
        if confirmado is not True:
            raise ValueError("Confirma que el recorrido hasta los finales de carrera está despejado.")
        with self._lock:
            if self._hilo and self._hilo.is_alive():
                raise ValueError("Ya hay una operación en marcha.")
            if self._hw_manual is not None:
                raise ValueError("Termina el movimiento manual antes de solicitar Home.")
            self._paro.clear()
            self.actual = dict(fase="conectando", operacion="home", mensaje="Conectando para hacer homing.")
            self._hilo = threading.Thread(target=self._solo_home, name="home-delta")
            self._hilo.start()

    def _solo_home(self):
        try:
            hw = self._conectar([])
            hw.consultar_version()
            self._hacer_homing(hw)
        except Exception as e:
            self.actual = dict(self.actual, fase="incompleto", mensaje=str(e))
        else:
            self.actual = dict(self.actual, fase="completo",
                               mensaje="Home completado. Finales de carrera y cero de encoders verificados.")
        finally:
            if self.enlace is not None:
                self.enlace.cerrar()
                self.enlace = None

    def manual(self, accion, datos):
        if accion == "activar" and datos.get("confirmado") is not True:
            raise ValueError("Confirma que el recorrido de Home está despejado.")
        if accion == "mover":
            eje, sentido, paso = (datos.get(k) for k in ("eje", "sentido", "paso"))
            if eje not in ("x", "y", "z") or type(sentido) is not int or sentido not in (-1, 1) \
                    or type(paso) is not int or paso not in (1, 10, 20):
                raise ValueError("Selecciona un eje y un paso de 1, 10 o 20 mm.")
            velocidad = datos.get("velocidad")
            if type(velocidad) not in (int, float) or not 5 <= velocidad <= 300:
                raise ValueError("La velocidad pico debe estar entre 5 y 300 mm/s.")
        with self._lock:
            if self._hilo and self._hilo.is_alive():
                raise ValueError("Ya hay una operación en marcha.")
            if (accion == "activar") == (self._hw_manual is not None):
                raise ValueError("El estado del mando manual cambió. Actualiza la interfaz.")
            self._paro.clear()
            self.actual = dict(fase="manual", operacion="manual", mensaje="Preparando mando manual.")
            self._hilo = threading.Thread(target=self._operacion_manual, args=(accion, datos),
                                          name="manual-delta")
            self._hilo.start()

    def _soltar_manual(self):
        hw, ganancias = self._hw_manual, self._ganancias_manual
        self._hw_manual = self._ganancias_manual = None
        self._posicion_manual = None
        try:
            if hw is not None and ganancias is not None:
                hw.parar()
                if hw.lazo:
                    hw.lazo_cerrado(False)
                hw.ganancias(ganancias)
        finally:
            if self.enlace is not None:
                self.enlace.cerrar()
                self.enlace = None

    def _operacion_manual(self, accion, datos):
        try:
            if accion == "activar":
                hw = self._conectar([])
                hw.consultar_version()
                self._hacer_homing(hw)
                hw.iniciar(self.lo, self.hi)
                self._hw_manual = hw
                self._ganancias_manual = hw.ganancias()
                hw.ganancias(H7)
                if not hw.lazo_cerrado(True):
                    raise RuntimeError("No se activó el lazo cerrado manual.")
                pos = self._posicion_manual_mm(hw.encoders()["c"])
            elif accion == "mover":
                pos = self._mover_manual(self._hw_manual, datos)
            else:
                self._soltar_manual()
                self.actual.update(fase="completo", mensaje="Mando manual terminado.")
                return
            self._posicion_manual = pos.tolist()
            pico = self.actual.get("velocidad_pico_mm_s")
            mensaje = "Mando manual listo." if pico is None else f"Movimiento terminado · {pico:.1f} mm/s pico programado."
            self.actual.update(fase="completo", mensaje=mensaje)
        except ValueError as e:
            self.actual.update(fase="incompleto", mensaje=str(e))
            if accion != "mover":
                self._soltar_manual()
        except Exception as e:
            self.actual.update(fase="incompleto", mensaje=str(e))
            try:
                self._soltar_manual()
            except Exception as cierre:
                self.actual["mensaje"] += f" Error al cerrar: {cierre}"

    def _posicion_manual_mm(self, cuentas):
        pos = ds.fk_mj(self.cfg.de_cuentas(cuentas))
        if pos is None or not np.isfinite(pos).all():
            raise RuntimeError("No se pudo calcular la posición desde los encoders.")
        return pos * 1000

    def _mover_manual(self, hw, datos):
        self._salud(hw, True)
        origen_c = hw.encoders()["c"]
        origen = self._posicion_manual_mm(origen_c)
        desplazamiento = np.zeros(3)
        desplazamiento["xyz".index(datos["eje"])] = datos["sentido"] * datos["paso"]
        n = max(6, int(np.ceil(1.875 * datos["paso"] / (datos["velocidad"] * DT))))
        while True:
            duracion = n * DT
            objetivos = [origen_c]
            velocidades = [np.zeros(3)]
            for u in np.arange(1, n+1)/n:
                self._comprobar_paro()
                punto = origen + desplazamiento * u**3 * (10 + u*(-15 + 6*u))
                velocidad = desplazamiento * (30*u**2*(1-u)**2/duracion)
                art = self.ik.articulares(punto, velocidad)
                if art is None or not self.ik.permitido(punto):
                    raise ValueError("El paso solicitado sale del espacio de trabajo.")
                cuentas, derivada, _ = art
                objetivos.append(cuentas)
                velocidades.append(derivada)
            q, v = np.asarray(objetivos), np.asarray(velocidades)
            # Puntos de control de los segmentos cúbicos que interpola la STM32.
            b = np.stack((q[:-1], q[:-1] + DT*v[:-1]/3,
                          q[1:] - DT*v[1:]/3, q[1:]), axis=1)
            db = 3*np.diff(b, axis=1)/DT
            ddb = 2*np.diff(db, axis=1)/DT
            factor = max(np.max(np.abs(db))/(.93*H7["vmax"]),
                         np.sqrt(np.max(np.abs(ddb))/(.9*H7["slew"])))
            if factor <= 1:
                break
            if n >= 6000:
                raise ValueError("No se encontró un tiempo seguro para el paso manual.")
            n = int(np.ceil(n * factor * 1.02))
        pulsos = self.cfg.a_pasos(self.cfg.de_cuentas(b.reshape(-1, 3)))
        if np.any(pulsos < hw.lo) or np.any(pulsos > hw.hi):
            raise ValueError("El paso solicitado supera los límites articulares.")
        for u in (0., .25, .5, .75, 1.):
            coef = np.array([(1-u)**3, 3*u*(1-u)**2, 3*u*u*(1-u), u**3])
            for cuentas in coef @ b:
                pos = ds.fk_mj(self.cfg.de_cuentas(cuentas))
                if pos is None or not LIM.dentro(pos, self.lim):
                    raise ValueError("El desplazamiento sale del espacio de trabajo.")

        pico = 1.875 * datos["paso"] / duracion
        self.actual.update(mensaje=f"Movimiento continuo · {pico:.1f} mm/s pico programado.",
                           velocidad_pico_mm_s=pico)
        huecos = hw.rvacios
        self._comprobar_paro()
        hw.enviar_ref(origen_c, np.zeros(3), 60)
        inicio_envio = time.monotonic()
        for i, (cuentas, velocidad) in enumerate(zip(q[1:], v[1:])):
            plazo = inicio_envio + i*DT
            self._esperar(plazo - time.monotonic())
            self._comprobar_paro()
            if time.monotonic() > plazo + .04:
                raise RuntimeError("Se perdió el plazo de envío del movimiento manual.")
            _, medido, _ = hw.enviar_ref(cuentas, velocidad, round(DT*1000))
            self._posicion_manual = self._posicion_manual_mm(medido).tolist()
        hw.enviar_ref(q[-1], np.zeros(3), 400)
        self._esperar(inicio_envio + duracion + .20 - time.monotonic())
        self._salud(hw, True)
        medido = hw.encoders()["c"]
        if hw.rvacios != huecos:
            raise RuntimeError("La cola se agotó antes de completar el movimiento manual.")
        if max(abs(medido-q[-1])) > 8:
            raise RuntimeError("El movimiento manual no terminó dentro del margen previsto.")
        hw.parar()
        return self._posicion_manual_mm(medido)

    def parar(self):
        with self._lock:
            self._paro.set()
            enlace = self.enlace
            if enlace is not None and enlace.en_homing:
                enlace.abortar_homing()

    def cerrar(self):
        self.parar()
        if self._hilo is not None:
            self._hilo.join()
        if self._hw_manual is not None:
            self._soltar_manual()
        self.imu.detener()

    def _comprobar_paro(self):
        if self._paro.is_set():
            raise InterruptedError("Pasada detenida por el operador.")

    def _esperar(self, dt):
        self._paro.wait(max(0., dt))
        self._comprobar_paro()

    def _tray_articular(self, p, v, vmax, slew):
        m = np.sort(self.cfg.a_cuentas(np.asarray([self.lo, self.hi])), axis=0)
        salida = []
        for pos, vel in zip(p, v):
            self._comprobar_paro()
            art = self.ik.articulares(pos, vel)
            if art is None or not self.ik.permitido(pos):
                raise ValueError(f"Punto fuera del espacio de trabajo {pos.round(2).tolist()} mm.")
            c, dc, theta = art
            if (np.any(c < m[0] + 40) or np.any(c > np.minimum(m[1]-40, -115))
                    or np.max(np.abs(dc)) > .93 * vmax):
                raise ValueError(f"Referencia fuera del margen articular en {pos.round(2).tolist()} mm.")
            salida.append((c, dc, theta))
        salida = np.asarray(salida)
        if np.max(np.abs(np.diff(salida[:, 1], axis=0))) / DT > .9 * slew:
            raise ValueError("La aceleración articular excede el margen. Reduce la velocidad.")
        return salida

    def _validar(self, tr, modo, ajustes):
        n = int(np.ceil((tr.duracion+ASENTAMIENTO)/DT))
        if n > 6000:
            raise ValueError("La pasada supera 120 s. Divide el recorrido.")
        t = np.arange(n+1)*DT
        p, v = tr.evaluar(t)
        vmax = ajustes.get("vmax", H7["vmax"])
        slew = ajustes.get("slew", H7["slew"])
        if modo == "cinematica":
            cuentas_por_grado = self.cfg.pasos_por_rad * np.pi / 180 * self.cfg.cpp
            vmax = min(vmax, self.cfg.vmax_dps * cuentas_por_grado)
            slew = min(slew, self.cfg.amax_dps2 * cuentas_por_grado)
        art = self._tray_articular(p, v, vmax, slew)
        ini = art[0, 0]
        for q in np.linspace(np.zeros(3), ini, 201):
            pos = ds.fk_mj(self.cfg.de_cuentas(q))
            if pos is None or not LIM.dentro(pos, self.lim):
                raise ValueError("La aproximación desde el homing sale del espacio de trabajo.")
        return t, p, art

    def _conectar(self, anotaciones):
        if not self.simulacion:
            puerto = Path(self.puerto).resolve(strict=True)
            resultado = subprocess.run(["fuser", str(puerto)], capture_output=True)
            if resultado.returncode != 1:
                raise RuntimeError("El puerto de la STM32 está ocupado. Verifica el servicio delta-rpi5.")
        enlace = abrir_enlace(self.puerto, al_evento=anotaciones.append, pasos_rev=self.cfg.pasos_rev,
                              esign=self.cfg.enc_signo)
        try:
            if not self.simulacion:
                fcntl.flock(enlace.s.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            enlace.cerrar()
            raise
        self.enlace = enlace
        return Fisico(enlace, self.cfg)

    def _hacer_homing(self, hw):
        hw.estado()
        if not (hw.cap_lazo and hw.cap_enc and hw.cpr == self.cfg.enc_cpr):
            raise RuntimeError("El firmware debe ofrecer encoders calibrados y lazo cerrado.")
        if hw.activo or hw.lazo or hw.paro_seg:
            raise RuntimeError("STM32 en movimiento, en lazo cerrado o con alarma. Revisa el estado.")
        self._comprobar_paro()
        hw.configurar_encoders(ventana=120, parar=True, busca_z=0 if hw.cap_idx else None,
                               cero_espera=self.enc_cfg["cero_espera_s"], cero_tol=self.enc_cfg["cero_tol_cuentas"])
        self.actual = dict(self.actual, fase="homing", mensaje="Homing y comprobación de finales de carrera.")
        with self._lock:
            self._comprobar_paro()
            self.enlace.en_homing = True
        try:
            exito = hw.homing()
        except Exception:
            if not self.simulacion:
                self.enlace.abortar_homing()
                self.enlace.limpiar()
            raise
        finally:
            with self._lock:
                self.enlace.en_homing = False
        self._comprobar_paro()
        hw.estado()
        finales = hw.sensores()
        cuentas = hw.encoders()["c"]
        if not exito or not hw.homed or hw.paro_seg or hw.cero_aviso or finales != [1, 1, 1] or max(abs(cuentas)) > hw.cero_tol:
            raise RuntimeError("El homing no confirmó los tres finales activos y el cero de encoders.")
        return dict(finales=finales, cuentas=cuentas.tolist(), cero=hw.cero_info)

    def _preparar(self, hw, ini, resumen):
        resumen["homing"] = self._hacer_homing(hw)
        hw.iniciar(self.lo, self.hi)
        self.actual = dict(self.actual, fase="aproximacion", mensaje="Aproximación común con H7 al inicio.")
        hw.ganancias(H7)
        if not hw.lazo_cerrado(True):
            raise RuntimeError("El firmware no activó el lazo de aproximación.")
        n = int(np.ceil(max(abs(ini))/55))
        for objetivo in np.linspace(np.zeros(3), ini, n+1)[1:]:
            self._comprobar_paro()
            hw.enviar_ref(objetivo, np.zeros(3), 500)
            self._esperar(.60)
            self._salud(hw, True)
            enc = hw.encoders()
            if max(abs(enc["c"]-objetivo)) > 10:
                raise RuntimeError("La aproximación se desvió del objetivo articular.")
        self._esperar(.4)
        if max(abs(hw.encoders()["c"]-ini)) > 8:
            raise RuntimeError("La aproximación no terminó en el punto inicial.")
        hw.parar()
        hw.lazo_cerrado(False)

    def _salud(self, hw, cerrado):
        hw.estado()
        if not hw.homed or hw.paro_seg or not hw.ena or hw.lazo != cerrado:
            raise RuntimeError("Estado del firmware fuera de margen durante el movimiento.")
        if not self.imu.datos()["ok"]:
            raise RuntimeError("Se perdió la señal del BNO055.")

    def _medir(self, hw, modo, ajustes, tr, plan, resumen, registro):
        t, p, art = plan
        cerrado = modo in INACTIVAS
        if cerrado:
            hw.ganancias(ajustes)
            resumen["ganancias"] = hw.ganancias()
            if any(abs(resumen["ganancias"][k]-v) > 1e-5 for k, v in ajustes.items()):
                raise RuntimeError("Las ganancias leídas no coinciden con el controlador seleccionado.")
            if not hw.lazo_cerrado():
                raise RuntimeError("El firmware no activó el controlador.")
        elif modo == "mpc":
            horizonte = ajustes["horizonte"]
            pesos = {k: ajustes[k] for k in ("wq", "wj", "wa", "wN")}
            hw.usar_mpc(N=horizonte, jmax_dps3=ajustes["jerk_deg_s3"], **pesos)
            resumen["mpc"] = dict(ajustes, realimentacion_articular=False)
            peso_lateral = ajustes["w_lateral"]
            if peso_lateral:
                velocidades = tr.evaluar(t)[1]
                rapidez = np.linalg.norm(velocidades, axis=1)
                en_movimiento = rapidez > 1e-6
                tangentes = np.zeros_like(velocidades)
                tangentes[en_movimiento] = velocidades[en_movimiento] / rapidez[en_movimiento, None]
                proyecciones = np.eye(3) - tangentes[:, :, None] * tangentes[:, None, :]
                proyecciones[~en_movimiento] = 0
                aceleracion_ref = np.gradient(art[:, 2], DT, axis=0)
                aceleracion_ref = np.gradient(aceleracion_ref, DT, axis=0)
        else:
            pasos = self.cfg.a_pasos(art[:, 2])
            if np.max(np.abs(np.diff(pasos, axis=0))) / DT > .95 * hw.maxsps:
                raise RuntimeError("La referencia cinemática supera la velocidad de la STM32.")
        casc = None
        if modo in MPC_EFECTOR:
            par = {k: v for k, v in json.loads(MPC_EFECTOR_JSON.read_text()).items() if not k.startswith("_")}
            par["usar_imu"] = modo == "mpc_imu"
            desfase = int(par.pop("desfase_ref"))
            sensores = Sensores(self.cfg, ds, self.imu if par["usar_imu"] else None)
            casc = Cascada(self.cfg, ds, LIM, self.lim, sensores, dt=DT, params=par)
            casc.fijar_vlim(hw, ajustes["vmax"])
            casc.reiniciar(p[0])
            ref_v = tr.evaluar(t)[1]
            ref_a = np.gradient(ref_v, DT, axis=0)
            resumen["mpc"] = dict(casc.par, desfase_ref=desfase)
        self._salud(hw, cerrado)
        latencia = .060
        antes = time.monotonic()
        if cerrado:
            hw.enviar_ref(art[0, 0], np.zeros(3), round(latencia*1000))
        elif modo == "cinematica":
            # Lleva la posición de aproximación al primer punto antes del inicio de referencia.
            hw.mover_pasos(pasos[0], round(latencia*1000))
        else:
            # Se programa un segmento de reposo como origen común de la referencia.
            hw.mover_pasos(hw.q, round(latencia*1000))
        t_cola = time.monotonic()
        origen = (antes+t_cola)/2 + latencia
        epoch = time.time() + (origen-time.monotonic())
        resumen["inicio_referencia_unix_s"] = epoch
        resumen["inicio_referencia_utc"] = datetime.fromtimestamp(epoch, timezone.utc).isoformat()
        registro.inicio_unix_s = epoch
        inicio_huecos = hw.rvacios if cerrado else hw.vacios
        resumen["huecos_cola"] = 0
        fallos_imu = None if self.simulacion else self.imu.errores
        abajo = art[:, 0].min(axis=0)-40
        arriba = art[:, 0].max(axis=0)+40
        gen = range(1, len(t)+1)
        if casc is not None:
            casc.sen.t_ult = time.time()
            hw.encoders()
        for j in gen:
            self._esperar(t_cola + (j-1)*DT - time.monotonic())
            if time.monotonic() > origen+(j-1)*DT:
                raise RuntimeError("El ciclo perdió el horizonte de envío de referencias.")
            if j < len(t):
                if casc is not None:
                    # desfase_ref: muestras de 20 ms entre la que se envía (j) y el inicio del horizonte; ajustado midiendo el retraso del robot
                    idx = np.clip(j - desfase + np.arange(1, par["N"] + 1), 0, len(t) - 1)
                    r = casc.paso(hw, p[idx], ref_v[idx], ref_a[idx])
                    a_imu = r["a_imu"] if r["a_imu"] is not None else (np.nan,) * 3
                    registro.mpc.append((j, time.time() - resumen["inicio_referencia_unix_s"], *r["c"], *r["P_enc"], *r["p_est"],
                                         *a_imu, int(r["usa_imu"]), r["mpc_ms"], r["iter"], r["gob"]))
                    if "espacio de trabajo" in casc.alarma or "cinematica" in casc.alarma:
                        raise RuntimeError(casc.alarma)
                elif cerrado:
                    hw.enviar_ref(art[j, 0], art[j, 1], 20)
                elif modo == "mpc":
                    idx = np.minimum(np.arange(j, j+horizonte), len(t)-1)
                    jacobianos = np.empty((horizonte, 3, 3)) if peso_lateral else None
                    W = pesos_tarea(p[idx]*.001, lambda pos: ds.delta_ik(pos, ds.p), paso=5,
                                    jacobianos=jacobianos)
                    lateral = None
                    if peso_lateral:
                        lateral = (proyecciones[idx] @ jacobianos, aceleracion_ref[idx], peso_lateral)
                    hw.paso_mpc(art[idx, 2], W, DT, aceleracion_lateral=lateral)
                else:
                    hw.mover_pasos(pasos[j], round(DT*1000))
            consulta = time.monotonic()
            enc = hw.encoders()
            ahora = (consulta+time.monotonic())/2-origen
            pos = self.sensor.fk(enc["c"])
            if pos is None or not np.isfinite(pos).all():
                raise RuntimeError("Cinemática directa no válida.")
            if self.simulacion:
                self.imu.alimentar(pos, DT)
                registro.imu.append((ahora, *self.imu.datos()["a"]))
            elif not self.imu.datos()["ok"] or self.imu.errores != fallos_imu:
                raise RuntimeError("La IMU reportó una pérdida de lectura durante la pasada.")
            (ref,), _ = tr.evaluar([ahora])
            registro.seguimiento.append((ahora, *ref, *(pos*1000), *enc["c"], *enc["e"], *enc["v"]))
            if np.any(enc["c"] < abajo) or np.any(enc["c"] > arriba) or max(abs(enc["e"])) > UMBRAL_SEGUIMIENTO:
                raise RuntimeError("Encoders fuera del margen de la pasada.")
            if j % 5 == 1:
                self._salud(hw, cerrado)
                huecos = (hw.rvacios if cerrado else hw.vacios)-inicio_huecos
                resumen["huecos_cola"] = huecos
                if huecos:
                    raise RuntimeError("El firmware detectó un hueco en la cola durante el recorrido.")
                self.actual = dict(self.actual, fase="midiendo", mensaje="Registrando encoders e IMU.",
                                   t_s=round(ahora, 2), duracion_s=tr.duracion,
                                   inicio_referencia_unix_s=epoch)
        self._esperar(origen+t[-1]-.030-time.monotonic())
        self._salud(hw, cerrado)
        resumen["huecos_cola"] = (hw.rvacios if cerrado else hw.vacios)-inicio_huecos
        if resumen["huecos_cola"]:
            raise RuntimeError("Hueco en la cola al terminar el recorrido.")

    def _ejecutar(self, tr, modo, ajustes, nombre, ident, contexto_paper=None):
        carpeta = self.salida / ident
        try:
            carpeta.mkdir()
        except OSError as e:
            self.actual = dict(self.actual, fase="incompleto", mensaje=f"No se pudo crear la carpeta del ensayo: {e}", id=ident)
            return
        registro = RegistroEnVivo(ident, self._puntos_referencia(tr), duracion=tr.duracion)
        self._registro = registro
        self.actual = dict(self.actual, id=ident, duracion_s=tr.duracion)
        resumen = dict(id=ident, nombre=nombre, controlador=modo, etiqueta=MODOS[modo], simulacion=self.simulacion,
                       parametros=ajustes,
                       comparacion=tr.clave, trayectoria=tr.plan, estado="incompleto",
                       creado_utc=datetime.now(timezone.utc).isoformat(), eventos=[])
        if contexto_paper is not None:
            resumen["paper"] = contexto_paper
        fin_captura = threading.Event()
        captura = None
        hw = ganancias_previas = plan = None
        intervenido = False

        def registrar_imu():
            cursor = time.time() - .5
            while True:
                lote = self.imu.muestras_despues(cursor)
                registro.imu_cruda.extend(lote)
                if lote:
                    cursor = lote[-1][0]
                if fin_captura.wait(.05):
                    registro.imu_cruda.extend(self.imu.muestras_despues(cursor))
                    break

        try:
            if not self.simulacion:
                captura = threading.Thread(target=registrar_imu, name="registro-imu")
                captura.start()
                if not self.imu.datos()["ok"] or self.imu.calib[1:3] != (3, 3):
                    raise RuntimeError(f"IMU sin calibración completa de giroscopio y acelerómetro: {self.imu.calib}.")
            resumen["calibracion_imu"] = list(self.imu.calib)
            resumen["configuracion"] = dict(robot=self.config, signo_encoders=list(self.cfg.enc_signo),
                                            H7_aproximacion=H7)
            plan = self._validar(tr, modo, ajustes)
            registro.referencia_temporal = np.column_stack(plan[:2])
            hw = self._conectar(resumen["eventos"])
            resumen["firmware"] = hw.consultar_version()
            if hw.cap_lazo:
                ganancias_previas = hw.ganancias()
            self._comprobar_paro()
            hw.estado()
            if hw.activo or hw.lazo or hw.paro_seg:
                raise RuntimeError("Estado inicial de la STM32 incompatible con el ensayo.")
            intervenido = True
            self._preparar(hw, plan[2][0, 0], resumen)
            self._medir(hw, modo, ajustes, tr, plan, resumen, registro)
            resumen["estado"] = "completo"
        except Exception as e:
            resumen["error"] = str(e)
        finally:
            if hw is not None and intervenido:
                try:
                    if self._paro.is_set() and not self.simulacion:
                        self.enlace.limpiar()
                    hw.parar()
                    if hw.lazo:
                        hw.lazo_cerrado(False)
                    if ganancias_previas is not None:
                        hw.ganancias(ganancias_previas)
                except Exception as e:
                    resumen["estado"] = "incompleto"
                    resumen["error_cierre"] = str(e)
            if self.enlace is not None:
                self.enlace.cerrar()
                self.enlace = None
            imufilas = registro.imu
            if captura is not None:
                fin_captura.set()
                captura.join()
                epoch = registro.inicio_unix_s
                imufilas = [((ts-epoch) if epoch is not None else "", *acc, ts) for ts, acc in registro.imu_cruda]
            try:
                self._guardar(carpeta, resumen, plan, registro.seguimiento, imufilas)
            except Exception as e:
                self.actual = dict(fase="incompleto", mensaje=f"No se pudo guardar {ident}: {e}", id=ident, nombre=nombre)
            else:
                mensaje = resumen.get("error_cierre") or resumen.get("error") or "Pasada guardada."
                self.actual = dict(fase=resumen["estado"], mensaje=mensaje, id=ident, nombre=nombre)

    def _guardar(self, carpeta, resumen, plan, seguimiento, imufilas):
        def guardar_csv(nombre, cols, filas):
            with (carpeta / (nombre+".csv")).open("w", newline="") as f:
                w = csv.writer(f)
                w.writerow(cols)
                w.writerows(filas)

        if plan is not None:
            t, p, _ = plan
            guardar_csv("referencia", ("t_s", "x_mm", "y_mm", "z_mm"), np.c_[t, p])
        guardar_csv("seguimiento", ("t_s", "ref_x_mm", "ref_y_mm", "ref_z_mm", "enc_x_mm", "enc_y_mm", "enc_z_mm",
                                    "c1", "c2", "c3", "e1", "e2", "e3", "v1", "v2", "v3"), seguimiento)
        columnas_imu = ("t_s", "ax_m_s2", "ay_m_s2", "az_m_s2")
        if not self.simulacion:
            columnas_imu += ("t_unix_s",)
        guardar_csv("imu", columnas_imu, imufilas)
        duracion = resumen["trayectoria"]["duracion_s"]
        mpc = self._registro.mpc if self._registro is not None else []
        if mpc:
            guardar_csv("mpc", ("j", "t_s", "cmd_x_mm", "cmd_y_mm", "cmd_z_mm", "enc_x_mm", "enc_y_mm", "enc_z_mm", "est_x_mm", "est_y_mm", "est_z_mm",
                                "aimu_x", "aimu_y", "aimu_z", "usa_imu", "mpc_ms", "iteraciones", "gobernador"), mpc)
            ms = np.array([f[15] for f in mpc])
            resumen["mpc_computo_ms"] = dict(media=round(float(ms.mean()), 3), p99=round(float(np.percentile(ms, 99)), 3), max=round(float(ms.max()), 3), ciclos=len(ms))
        if seguimiento:
            a = np.asarray(seguimiento)
            contorno = a[(a[:, 0] >= 0) & (a[:, 0] <= duracion)]
            if len(contorno):
                resumen["seguimiento_fk"] = dict(**metricas(np.linalg.norm(contorno[:, 1:4]-contorno[:, 4:7], axis=1)),
                                                 muestras=len(contorno))
        datos_imu = [f[:4] for f in imufilas if f[0] != ""]
        resumen["vibracion"] = vibracion(datos_imu, duracion, self.simulacion)
        json_atomico(carpeta / "resumen.json", resumen)
        fk = resumen.get("seguimiento_fk")
        vib = resumen["vibracion"]
        nombre_md = re.sub(r"([\\`*_<>\[\]])", r"\\\1", resumen["nombre"])
        lineas = [f"# {nombre_md}", "", f"- Controlador: {resumen['etiqueta']}", f"- ID: `{resumen['id']}`",
                  f"- Estado: {resumen['estado']}", f"- Entorno: {'simulación' if self.simulacion else 'robot físico'}",
                  f"- Trayectoria: {resumen['trayectoria']['figura']} · {resumen['trayectoria']['velocidad_mm_s']:g} mm/s",
                  f"- Identificador de trayectoria: `{resumen['comparacion']}`",
                  f"- Duración de referencia: {duracion:.3f} s", f"- Huecos de cola: {resumen.get('huecos_cola', 'sin medición')}"]
        if resumen["parametros"]:
            valores = ", ".join(f"{k}={v:g}" for k, v in resumen["parametros"].items())
            lineas.append(f"- Parámetros de la pasada: {valores}.")
        if fk:
            lineas.append(f"- Error temporal por cinemática directa: {fk['rms_mm']:.3f} mm RMS, {fk['pico_mm']:.3f} mm pico y {fk['p95_mm']:.3f} mm P95.")
        valor = vib["rms_4_35_m_s2"]
        lineas.append(f"- Vibración 4–35 Hz: {valor:.3f} m/s² RMS." if valor is not None else
                       f"- Vibración 4–35 Hz sin valor: {vib['calidad']}.")
        for k in ("error", "error_cierre"):
            if k in resumen:
                lineas.append(f"- {resumen[k]}")
        lineas += ["", "La posición se reconstruye con los encoders mediante cinemática directa.",
                   "La medición óptica, al procesarse, se guarda en optica.json y optica.csv.",
                   "", "[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)"]
        if plan is None:
            lineas[-1] = "[Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)"
        (carpeta / "informe.md").write_text("\n".join(lineas)+"\n", encoding="utf-8")
