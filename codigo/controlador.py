"""Controlador del Delta FÍSICO para la Raspberry Pi 5 (sin MuJoCo): modo manual, HOME, homing, ventosa y pick & place.

Un hilo de control (20 ms por ciclo) y una API de acciones para que la maneje la tableta (web.py):

  d = Delta("/dev/ttyACM0")        # o "sim": STM32 emulado, para probar todo sin hardware
  d.iniciar()                      # arranca el hilo de control
  d.accion("ena", "1"); d.accion("homing", "si")   # (sin auto_homing: los drivers arrancan deshabilitados, hay que sujetarlos antes). TODAS las acciones son asíncronas: se encolan y las ejecuta el hilo de control
  d.accion("x+")                   # flecha: mueve el cursor del modo manual un paso
  d.estado()                       # instantánea (dict JSON) que publica el hilo de control;  d.geometria() = borde del espacio de trabajo

Solo el hilo de control habla con la STM32.  La única acción que no espera a la cola es PARO (y abortar el homing).
La posición "real" que se muestra es la FK de los pasos que el firmware dice haber dado (no hay encoders): es lo que el motor recibió.

Qué hace:  mover la punta con flechas (modo manual, con el MPC o el limitador), ir a HOME, el homing, ENA de los drivers (sujetar / soltar
motores), la VENTOSA (bomba de vacío + electroválvula normalmente cerrada) a mano, y el programa de PICK & PLACE (pickplace.py): puntos
enseñados con la punta, rejillas, ciclos; se verifica entero contra los límites antes de mover.
"""
import os
import time
import math
import json
import queue
import threading
import collections
import numpy as np
import cinematica as ds
import limites as LIM
import delta_fisico as fis
import pickplace as PP
import enlace as EN
import encoders as ENC
import imu_bno055 as IMU
import cascada as CAS
import mpc_efector as ME
import trayectorias as TR
from limites import PASOS_JOG, JOG_A, Z_SEGURA

AQUI = os.path.dirname(os.path.abspath(__file__))
VERSION = "RPi5-2.0"
DTC = 0.02                                                       # periodo del control [s] = seg_ms de Config (cada segmento que se manda a la STM32)
T_PRUEBAS = 1.5                                                  # s: la pestaña Pruebas pide los finales de carrera en vivo mientras sigue abierta (cada /estado la renueva)
_MOV = {"x+": (1, 0, 0), "x-": (-1, 0, 0), "y+": (0, 1, 0), "y-": (0, -1, 0), "z+": (0, 0, 1), "z-": (0, 0, -1)}
CONTROLES = ("cascada", "mpc", "limitador")                      # cascada = MPC del efector (encoders + IMU) -> PD/PI de los motores en la STM32; mpc = MPC articular; limitador = rampas


class Ajustes:
    """Parámetros de trabajo que se guardan en datos/ajustes.json."""
    def __init__(self):
        self.vel_jog = 0.04; self.paso_jog = 5.0; self.lapiz = 0.0; self.ctrl = "cascada"   # m/s del modo manual, mm por pulsación, mm del TCP a la punta
        self.horizonte = 25; self.jmax = 5000.0                                              # MPC: N pasos, jerk máx [deg/s^3]

    CAMPOS = ("vel_jog", "lapiz", "paso_jog", "ctrl")

    def a_dict(self): return dict({k: getattr(self, k) for k in self.CAMPOS}, v=2)

    def de_dict(self, d):
        for k in self.CAMPOS:
            if k == "ctrl" and int(d.get("v", 1) or 1) < 2: continue          # lo guardado antes de la cascada (mpc) no cuenta: ahora el control por defecto es la CASCADA
            if k in d:
                try: setattr(self, k, type(getattr(self, k))(d[k]))
                except (TypeError, ValueError): pass
        if self.ctrl not in CONTROLES: self.ctrl = "cascada"


def _f(x, n=1): return round(float(x), n)


class Delta:
    def __init__(self, puerto="sim", carpeta=None, ajustes=None, cfg=None, tiempo_real=True, auto_homing=False, arranque=None):
        self.carpeta = carpeta or os.path.join(AQUI, "datos"); os.makedirs(self.carpeta, exist_ok=True)
        self.ruta_ajustes = os.path.join(self.carpeta, "ajustes.json")
        D = fis.robot_defaults()
        for k, v in (D.get("geometria", {}) or {}).items():                                  # medidas propias del robot (opcional, ver robot_config.json -> «geometria»)
            if k in ("Rb", "L1", "L2", "Re") and isinstance(v, (int, float)) and 0.005 < float(v) < 2.0: setattr(ds.p, k, float(v))
        self.espejo_y = bool(D.get("espejo_y", False)); ds.montaje(self.espejo_y)       # dónde están los brazos 1 y 2 (si Y sale invertida: «espejo_y» en robot_config.json)
        self.cfg = cfg or fis.Config(pasos_rev=fis.pasos_rev_de(None, None, D), reduccion=D.get("reduccion", 1.0), signo=tuple(D.get("signo", (-1, -1, -1))),
                                     vmax_dps=D.get("vmax", 90.0), amax_dps2=D.get("amax", 400.0), home_deg=D.get("home_deg", 0.0))
        self.a = ajustes or Ajustes()
        if ajustes is None:
            self.a.lapiz = float(D.get("lapiz_mm", 0.0))
            try:
                with open(self.ruta_ajustes, encoding="utf-8") as f: self.a.de_dict(json.load(f))
            except (OSError, ValueError): pass
        self.lim = LIM.construir_lim(self.cfg)
        # Encoders (GHST58-6G2000BMP526), IMU (BNO055), lazos de los motores y cascada: robot_config.json + lo que se calibra / guarda desde la tableta (carpeta datos/)
        enc = dict(cpr=8000, montaje="motor", signo=[1, 1, 1], busca_z_pasos=0, ventana_cuentas=200, parar_si_error=True, refinar_con_Z=False, tol_z_cuentas=60, cero_espera_s=1.2, cero_tol_cuentas=8)
        enc.update(D.get("encoder", {}) or {}); self.enc_cfg = enc; self.ruta_enc = os.path.join(self.carpeta, "encoder.json")
        self.cfg.enc_cpr = int(enc["cpr"]); self.cfg.enc_montaje = str(enc["montaje"])
        self.cfg.enc_signo = tuple(ENC.cargar_calibracion(self.ruta_enc) or [int(x) for x in enc["signo"]])
        self.homing_enc = ENC.Homing(os.path.join(self.carpeta, "homing.json"), tol=int(enc["tol_z_cuentas"]), auto_ref=True, refinar=bool(enc["refinar_con_Z"]))
        self.ruta_cas = os.path.join(self.carpeta, "cascada.json"); cas_d = {}
        try:
            with open(self.ruta_cas, encoding="utf-8") as f: cas_d = json.load(f)
        except (OSError, ValueError): pass
        self.lazo_gan = dict(D.get("lazo", {}) or {}); self.lazo_gan.update(cas_d.get("ganancias", {}) or {})
        self.cas_params = {k: v for k, v in {**(D.get("cascada", {}) or {}), **(cas_d.get("params", {}) or {})}.items() if k in CAS.Cascada.PARAMS}
        self.imu_cfg = dict(activa=True, bus=1, direccion="0x28", ejes=["x", "y", "z"], hz=100); self.imu_cfg.update(D.get("imu", {}) or {})
        self.fisica_sim = dict(D.get("simulacion", {}) or {})                  # solo con --puerto sim: pasos perdidos, holgura, ruido de los encoders ... (ver emu_fw4.py)
        self.imu = None; self.sen = None; self.cas = None; self.gan_fw = {}; self._t_obs = 0.0; self._t_est = 0.0; self.t_enc = 0.0; self.t_encq = 0.0; self._alarma_cas = ""
        self.carpeta_ens = os.path.join(self.carpeta, "ensayos"); self.ens = None; self.ens_v = 0; self.ensayos = self._cargar_ensayos(); self.traza = collections.deque(maxlen=240)
        self.puerto_pedido = puerto; self.tiempo_real = tiempo_real; self.auto_homing = auto_homing
        # Arranque automático: al conectar con la STM32 (sus pines ya están configurados y los drivers siguen DESHABILITADOS) espera «espera_potencia_s» para que
        # energices los DM556, luego los habilita (ENA) y hace el homing solo; si falla reintenta «reintentos» veces cada «pausa_s» s (robot_config.json → "arranque")
        ar = dict(D.get("arranque", {}) or {}); ar.update(arranque or {})
        self.arr_cfg = dict(espera=max(0.0, float(ar.get("espera_potencia_s", 20.0))), reintentos=max(0, int(ar.get("reintentos", 3))),
                            pausa=max(0.5, float(ar.get("pausa_s", 5.0))), rapida=max(0.0, float(ar.get("espera_reconexion_s", 3.0))))
        self.arr = dict(estado="off", t_fin=0.0, intento=0, resta=0.0)        # estado: off | espera | homing | pausa | ok | fallo | cancelado
        self._primera_conexion = True; self._t_reco = 0.0; self._ult_err_con = ""; self.reco_s = 3.0        # reco_s: cada cuántos s reintenta conectar si no hay placa
        self.P_HOME = ds.fk_mj(self.cfg.home_rad)
        self.enlace = None; self.hw = None; self.homed = False; self.error_enlace = ""; self.ocupado = ""
        self.ref = self.cfg.home_rad.copy(); self.rango = None
        self.S = dict(Pc=self.P_HOME.copy())                                  # Pc = posición ordenada del TCP [m]
        self.E = dict(fv=1.0, jog=None, nota=("", 0.0), paro=False, pp=None, sujeta=False, sp=None, tray=None)
        self.ruta_pp = os.path.join(self.carpeta, "pickplace.json")
        self.pp = PP.Programa(); self.pp.de_dict(D.get("ventosa", {}))       # robot_config.json = valores de fábrica; datos/pickplace.json = lo enseñado
        self.q = queue.Queue(); self.log_buf = collections.deque(maxlen=300)
        cargado = self.pp.cargar(self.ruta_pp)
        if self.pp.espejo_y != self.espejo_y:                                 # el montaje de los brazos cambió desde que se enseñaron los puntos
            if cargado:
                self.pp.reflejar_y(); self._guardar_pp()
                self.log("Los puntos del pick & place se reflejaron en Y porque cambió «espejo_y» en robot_config.json: la punta va al mismo sitio físico de antes.")
            else: self.pp.espejo_y = self.espejo_y
        self.JG = dict(ip=min(range(len(PASOS_JOG)), key=lambda i: abs(PASOS_JOG[i] - self.a.paso_jog)))
        self.fc = None; self.info_fw = {}; self.t_pruebas = 0.0; self.t_fc = 0.0
        self.gv = 0; self.dv = 1; self._geom = None; self._geom_sucia = True; self._esp = None
        self._estado = {}; self._hilo = None; self._fin = threading.Event(); self.k = 0
        self.ciclo_ms = collections.deque(maxlen=100); self.t_ult_pub = 0.0; self._abortando = False

    @property
    def lapiz(self): return self.a.lapiz * 1e-3                               # m: del TCP a la punta de la herramienta (ventosa)

    # ============================================================ registro y avisos
    def log(self, txt):
        self.log_buf.append((time.time(), str(txt))); print(txt, flush=True)

    def nota(self, txt, seg=6.0):
        ahora = time.time(); ant = self.E['nota']
        if txt != ant[0] or ahora > ant[1]: self.log(txt)                # una misma nota repetida (p. ej. al empujar contra un límite) se registra una sola vez
        self.E['nota'] = (txt, ahora + seg)

    # ============================================================ ciclo de vida
    def iniciar(self):
        if self._hilo is not None: return
        self._hilo = threading.Thread(target=self._bucle, daemon=True, name="control-delta"); self._hilo.start()

    def detener(self):
        self._fin.set()
        if self._hilo is not None: self._hilo.join(timeout=5)
        self._hilo = None
        if self.hw is not None:
            try: self.hw.parar()
            except Exception: pass
            try:
                if self.hw.cap_vent: self.hw.ventosa_segura()                    # estado seguro: bomba apagada, válvula cerrada
            except Exception: pass
        if self.enlace is not None: self.enlace.cerrar()

    def _bucle(self):
        self._conectar(self.puerto_pedido, silencioso=self.auto_homing); self._t_reco = time.time() + self.reco_s
        while not self._fin.is_set():
            t0 = time.time()
            try:
                if self.hw is None and self.auto_homing and t0 >= self._t_reco:          # sin placa (aún no enumeró el USB, o se desconectó): reintenta sola cada 3 s
                    self._t_reco = t0 + self.reco_s; self._conectar(self.puerto_pedido, silencioso=True)
                dormir = self._ciclo()
            except (EN.ErrorEnlace, TimeoutError, OSError) as e:
                self._fallo_enlace(e); dormir = True
            except fis.ErrorFirmware as e:
                if "seguimiento" in str(e): self._paro_seguimiento()
                else:
                    if self.E['jog'] is not None: self._detener_jog()
                    self._fuente_cancelar("el STM32 rechazó una orden")
                    self.nota(f"El STM32 rechazó una orden: {e}", 10)
                dormir = True
            except Exception as e:                                   # un error de programa no debe matar el servidor
                import traceback
                self.log("ERROR INTERNO: " + traceback.format_exc()); self.nota(f"Error interno: {e}", 15); dormir = True
            dt = time.time() - t0; self.ciclo_ms.append(1e3 * dt)
            if time.time() - self.t_ult_pub > 0.1: self._publicar()
            if dormir: time.sleep(max(0.0, (DTC if self.hw is not None and self.homed else 0.05) - dt))

    # ============================================================ conexión
    def _err_conexion(self, msg, silencioso):
        """Registra un fallo de conexión; en los reintentos automáticos no repite el mismo mensaje cada 3 s."""
        self.error_enlace = msg
        if not (silencioso and msg == self._ult_err_con): self.log(msg)
        self._ult_err_con = msg

    def _conectar(self, puerto, silencioso=False):
        self.arr["estado"] = "off"
        if self.enlace is not None:
            try: self.enlace.cerrar()
            except Exception: pass
        self.enlace = None; self.hw = None; self.homed = False; self.error_enlace = ""; self.fc = None; self.E['pp'] = None; self.E['sujeta'] = False
        self.E['sp'] = None; self.E['tray'] = None; self.cas = None; self.sen = None
        if puerto in (None, "", "auto"):
            puerto = EN.puerto_auto()
            if puerto is None:
                self._err_conexion("No encuentro la placa STM32 (¿cable USB conectado?). Elige el puerto en la pestaña Pruebas.", silencioso); return False
        if not silencioso: self.ocupado = f"Conectando con {puerto} ..."; self._publicar(True, geom=False)
        try:
            fisica = dict(self.fisica_sim, pasos_rev=self.cfg.pasos_rev)
            self.enlace = EN.abrir_enlace(puerto, al_evento=self._evento_fw, tiempo_real=self.tiempo_real, **fisica)
            self.hw = fis.Fisico(self.enlace, self.cfg)
            self.puerto_pedido = puerto
            self.log(f"Conectado a {puerto}: {getattr(self.enlace, 'banner', '') or '(sin banner)'}")
            try:
                self.info_fw = dict(version=self.hw.consultar_version()); self.hw.estado()
                self.log("Opciones del firmware: ENA de los drivers " + ("SÍ" if self.hw.cap_ena else "no") + ", ventosa " + ("SÍ" if self.hw.cap_vent else "no") +
                         ", encoders " + (f"SÍ ({self.hw.cpr} cuentas/vuelta" + (", índice Z" if self.hw.cap_idx else "") + ")" if self.hw.cap_enc else "no") +
                         ", lazo cerrado " + ("SÍ" if self.hw.cap_lazo else "no"))
                self._iniciar_imu(puerto)
            except Exception: self.info_fw = {}
        except (EN.ErrorEnlace, TimeoutError, OSError, SystemExit) as e:
            self._err_conexion("No se pudo conectar: " + str(e), silencioso); self.enlace = None; self.hw = None; self.ocupado = ""; return False
        self._ult_err_con = ""; self.ocupado = ""; self.E['jog'] = None
        if self.auto_homing: self._arr_iniciar()
        else: self.nota("Conectado. Falta el HOMING: los brazos subirán hasta los finales de carrera.", 10)
        return True

    def _iniciar_imu(self, puerto):
        """IMU del efector: BNO055 por I2C (o una simulada con --puerto sim). Sin IMU la cascada sigue con los encoders (el estimador usa p = c)."""
        c = self.imu_cfg
        if self.imu is not None and not getattr(self.imu, "simulada", False) and not self.imu.ok: self.imu = None             # reintento (acción imu_reiniciar)
        if self.imu is not None: return
        try:
            if str(puerto).lower() == "sim":
                self.imu = IMU.ImuSimulada(ejes=tuple(c["ejes"]), fn_hz=float(self.cas_params.get("fn_hz", 6.0)), zeta=float(self.cas_params.get("zeta", 0.15))); self.imu.iniciar()
                self.log("IMU SIMULADA (efector flexible) — con el robot de verdad se usa el BNO055 por I2C.")
            elif c.get("activa", True):
                d = c["direccion"]; d = int(d, 0) if isinstance(d, str) else int(d)
                imu = IMU.ImuBNO055(bus=int(c["bus"]), direccion=d, ejes=tuple(c["ejes"]), hz=float(c["hz"]))
                if imu.iniciar(): self.imu = imu; self.log(f"IMU BNO055 conectada (bus I2C {c['bus']}, dirección 0x{d:02X}).")
                else: self.imu = imu; self.log(f"IMU BNO055: no responde ({imu.error}). La cascada funciona solo con los encoders. Revisa el cableado I2C (LEEME_ENCODERS_CASCADA.md).")
        except Exception as e:
            self.log(f"IMU: no se pudo iniciar ({e}). La cascada funciona solo con los encoders."); self.imu = None

    def _fallo_enlace(self, e):
        self.error_enlace = f"Se perdió la comunicación con el STM32: {e}"
        self.log(self.error_enlace)
        self.homed = False; self.hw = None; self.E['jog'] = None; self.ocupado = ""
        self.E['pp'] = None; self.E['sujeta'] = False; self._fuente_cancelar("se perdió la comunicación", nota=False)
        self.cas = None; self.sen = None
        try:
            if self.enlace is not None: self.enlace.cerrar()
        except Exception: pass
        self.enlace = None

    def _evento_fw(self, txt): self.log("[STM32] " + txt)

    # ============================================================ acciones (llamadas desde cualquier hilo)
    ACCIONES = {"x+", "x-", "y+", "y-", "z+", "z-", "home", "paro", "paso", "paso+", "lapiz", "ctrl", "vel+", "vel-", "vel_jog",
                "homing", "sensores", "probar_motor", "diagnostico", "cmd", "conectar", "rearmar",
                "ena", "bomba", "valvula", "tomar", "soltar", "ventosa_off", "pp_guardar", "pp_borrar", "pp_set", "pp_ir", "pp_iniciar", "pp_cancelar",
                "sp_set", "sp_parar", "cas_set", "ganancias", "tray_iniciar", "tray_cancelar", "cal_enc", "homing_guardar", "homing_borrar", "imu_reiniciar", "ens_borrar"}

    def accion(self, nombre, arg=""):
        """Encola una acción para el hilo de control. -> (ok, mensaje).  PARO se atiende al instante."""
        if nombre.startswith("paso") and nombre[4:].isdigit(): arg = nombre[4:]; nombre = "paso"
        if nombre not in self.ACCIONES: return False, f"acción desconocida: {nombre}"
        if nombre == "paro":
            self.E['paro'] = True
            if self.ocupado.startswith("HOMING") and self.enlace is not None:
                self._abortando = True; self.enlace.abortar_homing()
            return True, "PARO"
        self.q.put((nombre, arg)); return True, "ok"

    # ============================================================ hilo de control
    def _ciclo(self):
        """Un ciclo de control. -> True si el hilo debe dormir hasta completar 20 ms."""
        E = self.E
        if E['paro']: self._paro()
        self._procesar_acciones()
        if self.arr["estado"] in ("espera", "pausa"): self._arr_paso()
        hw = self.hw
        if hw is None: return True
        # Finales de carrera EN VIVO: mientras la pestaña Pruebas sigue abierta (cada /estado renueva t_pruebas) se leen 4 veces por segundo,
        # AUNQUE todavía no se haya hecho el homing (para revisar el cableado antes) y siempre que el robot no esté moviéndose.
        if time.time() - self.t_pruebas < T_PRUEBAS and not self._pp_activo() and self._jog_quieto() and time.time() - self.t_fc > 0.25: self._leer_fc()
        if time.time() - self.t_enc < T_PRUEBAS and hw.cap_enc and time.time() - self.t_encq > 0.25:        # pestaña Encoders abierta: cuentas, errores y velocidades en vivo
            self.t_encq = time.time(); hw.encoders()
        if not self.homed: return True
        self.k += 1
        mueve = E['jog'] is not None or self._fuente_activa()
        if self.cas is not None and not (self._cascada_on() and mueve): self._observar_si_toca()      # encoders + IMU + estimador siguen al efector aunque no se esté mandando nada
        if self._cascada_on() and mueve:                                         # cascada: un segmento de 20 ms cada 20 ms con el reloj de la Pi (horario periódico); no se duerme entre envíos
            if not self.cas.toca_enviar(): time.sleep(self.cas.espera_s()); return False
            self._avanzar()
            if time.time() - self._t_est > 0.25:
                self._t_est = time.time(); hw.estado()
                if hw.paro_seg and self.homed: self._paro_seguimiento()
            return False
        if mueve and hw.ocupados >= 5:                                           # el resto de controles: la cola de pasos del STM32 (5 segmentos de adelanto)
            hw.estado(); hw.esperar(0.004); return True
        self._avanzar()
        if self.k % 10 == 0:
            hw.estado()
            if hw.paro_seg and self.homed: self._paro_seguimiento()
        return True

    def _paro_seguimiento(self):
        """La STM32 paró por error de seguimiento (un motor se alejó más de W cuentas de su referencia): se pierde el homing y hay que repetirlo."""
        hw = self.hw; E = self.E
        e = ""
        try:
            q = hw.encoders(); e = f" (errores {[int(x) for x in q['e']]} cuentas)"
        except Exception: pass
        self.homed = False; E['jog'] = None; E['pp'] = None
        if self.cas is not None: self.cas.activo = False
        self._fuente_cancelar("paro por error de seguimiento", nota=False)
        W = getattr(hw, "W", 200); grados = W * 360.0 / max(1, self.cfg.enc_cpr)
        self.nota(f"PARO POR ERROR DE SEGUIMIENTO{e}: un motor se alejó más de {W} cuentas ({grados:.0f}°) de lo que ordenó el control. Los motores quedan sujetando. "
                  "Revisa que los DM556 tengan potencia, que nada atasque los brazos y el signo de los encoders (Encoders → Calibrar). Después repite el HOMING.", 40)

    def _real(self):
        P = ds.fk_mj(self.ref)
        return self.S['Pc'] if P is None else P

    def _jog_quieto(self):
        jg = self.E['jog']
        return jg is None or (np.linalg.norm(jg['J'] - self.S['Pc']) < 1e-6 and np.linalg.norm(jg['v']) < 1e-5 and not jg['ruta'])

    # ---------------------------------------------------------------- PARO
    def _paro(self):
        E = self.E; E['paro'] = False
        if self.arr["estado"] in ("espera", "pausa"):
            self.arr["estado"] = "cancelado"; self.nota("Arranque automático CANCELADO. Cuando quieras: «Sujetar motores» y «Hacer homing».", 12)
        hw = self.hw
        if hw is not None:
            try:
                if self._abortando:
                    self._abortando = False
                else:
                    hw.parar()
            except (EN.ErrorEnlace, TimeoutError, OSError) as e:
                self._fallo_enlace(e); return
        if E['jog'] is not None: self._detener_jog()
        hubo = self._fuente_activa() or (E['tray'] is not None and E['tray']['estado'] == 'yendo')
        self._fuente_cancelar("PARO", nota=False)
        if self._cascada_on() and self.hw is not None:                                   # la STM32 vació su cola de referencias: el formador del MPC parte de donde están los brazos
            try: self.S['Pc'] = self.cas.arrancar(self.hw); self._sincronizar_ref()
            except (EN.ErrorEnlace, TimeoutError, OSError) as e: self._fallo_enlace(e); return
        if hubo: self.nota("PARO: setpoint / trayectoria cancelados. Motores sujetando.", 8); return
        if self._pp_activo():
            E['pp']['estado'] = 'pausa'
            self.nota("PARO: pick & place en pausa. Los motores sujetan" + (" y la pieza SIGUE sujeta por la ventosa" if E['sujeta'] else "") + ". Pulsa CONTINUAR, o CANCELAR (y SOLTAR si hace falta).", 12)
        else: self.nota("PARO: motores sujetando.", 8)

    def _detener_jog(self):
        jg = self.E['jog']
        if jg is not None: jg['J'] = self.S['Pc'].copy(); jg['v'][:] = 0.0; jg['ruta'] = []; jg['destino'] = ""

    # ---------------------------------------------------------------- despacho de acciones
    def _procesar_acciones(self):
        while True:
            try: nombre, arg = self.q.get_nowait()
            except queue.Empty: break
            try:
                self._ejecutar_accion(nombre, arg)
            except (EN.ErrorEnlace, TimeoutError, OSError): raise
            except fis.ErrorFirmware as e: self.nota(f"El STM32 rechazó la orden «{nombre}»: {e}", 10)
            except Exception as e:
                import traceback
                self.log(traceback.format_exc()); self.nota(f"No pude ejecutar «{nombre}»: {e}", 10)

    def _necesita_listo(self):
        if self.hw is None: self.nota("No hay conexión con el STM32.", 6); return False
        if not self.homed: self.nota("Primero haz el HOMING (los brazos suben hasta los finales de carrera).", 8); return False
        return True

    def _ejecutar_accion(self, n, arg):
        E, JG = self.E, self.JG
        # ---- no necesitan el robot listo
        if n == "conectar": self._conectar(arg or "auto"); return
        if n == "homing":
            if arg != "si": self.nota("El homing hay que confirmarlo.", 5); return
            if self.arr["estado"] in ("espera", "pausa"): self.arr["t_fin"] = 0.0; return                    # «Empezar ya»: se salta lo que falta de la espera
            if self._pp_en_curso(): self.nota("Pick & place en marcha: pulsa PARO y CANCELAR primero.", 6); return
            self.arr["estado"] = "off"; self._homing(); return
        if n == "sensores": self._leer_fc(mostrar=True); return
        if n == "diagnostico": self._diagnostico(); return
        if n == "cmd": self._cmd_libre(arg); return
        if n == "rearmar": self._rearmar(); return
        if n in ("paso", "paso+"):
            JG['ip'] = (JG['ip'] + 1) % len(PASOS_JOG) if n == "paso+" else int(np.clip(int(arg), 0, len(PASOS_JOG) - 1))
            self.a.paso_jog = PASOS_JOG[JG['ip']]; self._guardar_ajustes(); self.nota(f"paso del modo manual: {PASOS_JOG[JG['ip']]:g} mm", 3); return
        if n == "lapiz": self._poner_lapiz(arg); return
        if n == "ctrl": self._poner_ctrl(arg); return
        if n == "ena": self._ena(arg); return
        if n in ("bomba", "valvula", "tomar", "soltar", "ventosa_off"): self._ventosa_manual(n, arg); return
        if n == "pp_set": self._pp_set(arg); return
        if n == "pp_borrar": self._pp_borrar(arg); return
        if n == "pp_cancelar": self._pp_cancelar(); return
        if n == "cas_set": self._cas_set(arg); return
        if n == "ganancias": self._ganancias(arg); return
        if n == "homing_guardar": self._homing_guardar(); return
        if n == "homing_borrar": self.homing_enc.borrar_ref(); self.nota("Referencia del homing (índice Z) borrada: el próximo homing guardará una nueva.", 8); return
        if n == "imu_reiniciar": self._iniciar_imu(self.puerto_pedido); self.nota("IMU: " + ("conectada." if (self.imu is not None and self.imu.ok) else "sin respuesta (mira el registro)."), 6); return
        if n == "ens_borrar": self._ens_borrar(); return
        if n == "tray_cancelar": self._tray_cancelar(); return
        if n == "vel+": E['fv'] = min(2.0, round(E['fv'] + 0.2, 2)); return
        if n == "vel-": E['fv'] = max(0.2, round(E['fv'] - 0.2, 2)); return
        if n == "vel_jog": self.a.vel_jog = float(np.clip(float(arg) * 1e-3, 0.005, 0.10)); self._guardar_ajustes(); return
        # ---- las que mueven el robot necesitan el homing hecho
        if not self._necesita_listo(): return
        if self._pp_activo() and n in (*_MOV, "home", "probar_motor", "pp_guardar", "pp_ir", "sp_set", "tray_iniciar", "cal_enc"):
            self.nota("Pick & place en marcha: pulsa PARO primero.", 5); return
        if self._fuente_activa() and n in (*_MOV, "home", "probar_motor", "pp_guardar", "pp_ir", "pp_iniciar", "cal_enc", "tray_iniciar"):
            self.nota("Hay un setpoint o una trayectoria en marcha: pulsa PARO (o «Parar» / «Cancelar») primero.", 6); return
        if n in _MOV: self._jog_tecla(_MOV[n])
        elif n == "sp_set": self._sp_set(arg)
        elif n == "sp_parar": self._sp_parar()
        elif n == "tray_iniciar": self._tray_iniciar(arg)
        elif n == "cal_enc": self._calibrar_enc()
        elif n == "home": self._ir_home()
        elif n == "probar_motor": self._probar_motor(int(arg))
        elif n == "pp_guardar": self._pp_guardar(arg)
        elif n == "pp_ir": self._pp_ir(arg)
        elif n == "pp_iniciar": self._pp_iniciar()
        else: self.nota(f"acción sin efecto: {n}", 3)

    # ============================================================ posición de la punta
    def _pos_punta(self): return self.S['Pc'] - np.array([0.0, 0.0, self.lapiz])

    def _en_home(self): return float(np.linalg.norm(self.S['Pc'] - self.P_HOME)) < 0.01

    def _mpc_activo(self): return self.hw.mpc if (self.hw is not None and self.a.ctrl == "mpc") else None

    def _cascada_on(self): return bool(self.cas is not None and self.cas.activo and self.a.ctrl == "cascada" and self.hw is not None)

    def _mpc_reposo(self):
        if self._cascada_on(): return self.cas.en_reposo(self.hw)
        M = self._mpc_activo()
        if M is None: return True
        z = M.zc
        return bool(np.all(np.abs(z[:, 1]) < 2e-3) and np.all(np.abs(z[:, 2]) < 0.05))

    def _en_reposo(self):
        """Los puntos se enseñan donde está la punta: el robot debe estar quieto (ni aún llegando al cursor)."""
        E, S = self.E, self.S; jg = E['jog']
        if jg is not None and (np.linalg.norm(jg['J'] - S['Pc']) > 2e-4 or np.linalg.norm(jg['v']) > 1e-3 or jg['ruta']): return False
        return self._mpc_reposo()

    # ============================================================ modo manual
    def _entrar_jog(self, msg=True):
        E = self.E
        if E['jog'] is None:
            E['jog'] = dict(J=self.S['Pc'].copy(), v=np.zeros(3), ruta=[], destino="")
            if msg: self.nota("MODO MANUAL: flechas = X / Y, subir/bajar = Z, HOME = volver arriba.", 8)
        return E['jog']

    def _ir_home(self):
        S = self.S
        jg = self._entrar_jog(msg=False); jg['ruta'] = []; jg['destino'] = ""
        Pc = S['Pc'].copy(); Ph = self.P_HOME.copy(); z_up = max(Pc[2], Z_SEGURA)
        pts = [Pc]
        if z_up > Pc[2] + 1e-5: pts.append(np.array([Pc[0], Pc[1], z_up]))
        if np.hypot(Pc[0], Pc[1]) > 1e-4: pts.append(np.array([0.0, 0.0, max(z_up, Pc[2])]))
        pts.append(Ph)
        pts = [q for i, q in enumerate(pts) if i == 0 or np.linalg.norm(q - pts[i - 1]) > 1e-5]
        if len(pts) < 2: jg['J'] = Pc; self.nota("Ya estás en HOME.", 4); return
        for i in range(len(pts) - 1):
            n = max(1, int(np.ceil(np.linalg.norm(pts[i + 1] - pts[i]) / 0.002)))
            for j in range(n + 1):
                r = LIM.razon(pts[i] + (pts[i + 1] - pts[i]) * j / n, self.lim)
                if r is not None: jg['J'] = Pc; self.nota(f"No puedo ir a HOME en línea recta desde aquí ({r[1]}). Sube con «subir» y vuelve a intentarlo.", 10); return
        jg['J'] = pts[1]; jg['ruta'] = pts[2:]; jg['destino'] = "HOME"
        self.nota("Yendo a HOME: subo, vuelvo al centro y subo a la posición de homing ...", 6)

    def _jog_tecla(self, dr):
        S, JG = self.S, self.JG
        jg = self._entrar_jog()
        if jg['ruta'] or jg['destino']:
            jg['ruta'] = []; jg['destino'] = ""; jg['J'] = S['Pc'].copy(); self.nota("Viaje a HOME cancelado.", 3); return
        paso = 1e-3 * PASOS_JOG[JG['ip']]; Jn = jg['J'] + paso * np.array(dr, float)
        lead, lead0 = np.linalg.norm(Jn - S['Pc']), np.linalg.norm(jg['J'] - S['Pc'])
        if lead > min(max(3 * paso, 0.015), 0.06) and lead > lead0: return        # no acumular más pulsaciones de las que el robot puede seguir
        r = LIM.razon(Jn, self.lim)
        if r is not None and (dr[0] or dr[1]) and jg['J'][2] > Z_SEGURA + 1e-4:     # arriba (p. ej. en el homing) no hay holgura lateral: bajar primero
            Jb = np.array([jg['J'][0], jg['J'][1], Z_SEGURA])
            if LIM.razon(Jb, self.lim) is None:
                jg['J'] = Jb; self.nota(f"El robot está arriba (cerca del homing): bajo a z = {Z_SEGURA:+.3f} m (TCP). Cuando llegue, pulsa la flecha otra vez.", 8); return
        if r is not None: self.nota(f"Límite del robot en esa dirección: {r[1]}", 4); return
        jg['J'] = Jn

    # ============================================================ MPC / IK
    def _ik_mj(self, P):
        th_ = ds.delta_ik(P, ds.p)
        return None if th_ is None else ds.theta_a_mj(th_)

    def _referencia_mpc(self, pts):
        import mpc_delta as MP
        th_ = []; ult = None
        for Pp in pts:
            t_ = self._ik_mj(Pp)
            if t_ is None: t_ = ult
            th_.append(t_); ult = t_
        if th_[0] is None: return None, None
        th_ = [th_[0] if t_ is None else t_ for t_ in th_]
        return np.array(th_), MP.pesos_tarea(pts, lambda Pq: ds.delta_ik(Pq, ds.p), paso=5)

    def _paso_mpc(self, pts):
        refN, W = self._referencia_mpc(pts)
        if refN is None: return False
        self.ref[:] = self.hw.paso_mpc(refN, W, DTC)
        return True

    def _avanzar_jog(self):
        E, S, hw = self.E, self.S, self.hw; jg = E['jog']; usa_cas = self._cascada_on(); usa_mpc = self.a.ctrl == "mpc" and not usa_cas
        NH = self.cas.mpc.N if usa_cas else (hw.mpc.N if usa_mpc else 1)
        quieto = np.linalg.norm(jg['J'] - S['Pc']) < 1e-6 and np.linalg.norm(jg['v']) < 1e-5
        if quieto and jg['ruta']: jg['J'] = jg['ruta'].pop(0); quieto = False
        if quieto and jg['destino']: self.nota(f"Llegué a {jg['destino']}.", 5); jg['destino'] = ""
        if quieto:
            if usa_cas and not self._mpc_reposo():
                try: self._paso_cas(np.repeat(S['Pc'][None], NH, axis=0) * 1e3, np.zeros((NH, 3)), np.zeros((NH, 3)))
                except fis.ErrorFirmware as e:
                    if "seguimiento" in str(e): raise
                    self.log(f"El STM32 rechazó el frenado: {e}")
            elif usa_mpc and not self._mpc_reposo():
                try: self._paso_mpc(np.repeat(S['Pc'][None], NH, axis=0))
                except fis.ErrorFirmware as e: self.log(f"El STM32 rechazó el frenado: {e}")
            return
        vmax = self.a.vel_jog * E['fv'] * (2.0 if (jg['ruta'] or jg['destino']) else 1.0); Pc_prev = S['Pc'].copy()
        if self._pp_activo(): vmax = E['pp']['vmax'] * E['fv']                               # pick & place: velocidad propia del tramo
        p, v = LIM.lim_step(S['Pc'], jg['v'], jg['J'], DTC, vmax, JOG_A)
        th, ok, psi, beta = ds.punto_permitido(p, self.lim)
        if th is None or not np.all(np.isfinite(th)) or not ok.all():
            jg['J'] = Pc_prev.copy(); jg['v'] = np.zeros(3); jg['ruta'] = []; jg['destino'] = ""; self.nota("El robot llegó a su límite en esa dirección: me detengo.", 4); return
        S['Pc'], jg['v'] = p, v; pts = []; vs = []; q, w = p.copy(), v.copy()
        for _ in range(NH): q, w = LIM.lim_step(q, w, jg['J'], DTC, vmax, JOG_A); pts.append(q); vs.append(w)
        try:
            if usa_cas:
                vs = np.array(vs); acc = np.diff(np.vstack([v[None], vs]), axis=0) / DTC          # velocidad y aceleracion de la referencia en el horizonte (para el MPC)
                self._paso_cas(np.array(pts) * 1e3, vs * 1e3, acc * 1e3)
            elif usa_mpc: self._paso_mpc(np.array(pts))
            else: self.ref[:] = hw.paso(ds.theta_a_mj(th), DTC)
        except fis.ErrorFirmware as e:
            if "seguimiento" in str(e): raise
            S['Pc'] = Pc_prev; jg['J'] = Pc_prev.copy(); jg['v'] = np.zeros(3); jg['ruta'] = []; jg['destino'] = ""
            self.nota(f"El STM32 rechazó el movimiento manual ({e}). Si dice «sinhoming», repite el homing.", 10)

    def _avanzar(self):
        E = self.E
        if self._pp_activo():
            if E['jog'] is None: self._entrar_jog(msg=False)
            self._pp_paso()
        tr, sp = E['tray'], E['sp']
        if tr is not None and tr['estado'] == 'yendo':                              # camino al punto de partida de la trayectoria (con el modo manual)
            jg = E['jog']
            if jg is not None and not jg['ruta'] and np.linalg.norm(jg['J'] - self.S['Pc']) < 1e-6 and np.linalg.norm(jg['v']) < 1e-5 and self._mpc_reposo(): self._tray_empezar()
        if tr is not None and tr['estado'] == 'corriendo': self._avanzar_tray(); return
        if sp is not None and sp['activo']: self._avanzar_sp(); return
        if E['jog'] is not None: self._avanzar_jog()

    def _sincronizar_ref(self):
        """self.ref (ángulos de los brazos que se dibujan) = IK de donde está el control ordenando la punta."""
        t = self._ik_mj(self.S['Pc'])
        if t is not None: self.ref[:] = t

    # ============================================================ homing y pruebas de hardware
    def _rango_articular(self):
        if self.rango is None:
            self.ocupado = "Calculando el espacio de trabajo (límites suaves) ..."; self._publicar(True, geom=False)
            lo, hi, n = ds.rango_articular(self.lim); self.rango = (lo, hi); self.log(f"espacio de trabajo: {n} puntos de rejilla válidos")
        return self.rango

    def _homing(self):
        """Homing. -> 'ok' | 'fallo' | 'abortado' | None (no se intentó: sin conexión o motores libres)."""
        hw = self.hw
        if hw is None: self.nota("No hay conexión con el STM32.", 6); return None
        if hw.cap_ena and not hw.ena: self.nota("Los motores están LIBRES (ENA deshabilitado): pulsa «Sujetar motores» antes del homing.", 10); return None
        try:
            hw.estado()
            if hw.paro_seg: hw._cmd("R"); self.log("Paro por error de seguimiento rearmado (R) para repetir el homing.")        # sin R la STM32 rechaza H
        except fis.ErrorFirmware as e:
            self.nota(f"No se pudo rearmar el paro: {e}", 10); return "fallo"
        self.homed = False; self.E['jog'] = None; self.E['pp'] = None; self._fuente_cancelar("se repite el homing", nota=False)
        if self.cas is not None: self.cas.activo = False
        self.ocupado = "HOMING: los brazos suben hasta los finales de carrera ..."; self._publicar(True, geom=False)
        self._abortando = False; self.enlace.en_homing = True
        try:
            if hw.cap_enc:                                                  # cuentas por paso, ventana del error de seguimiento y pasos de búsqueda del índice Z
                if hw.lazo: hw.lazo_cerrado(False)
                e = self.enc_cfg; hw.configurar_encoders(ventana=int(e["ventana_cuentas"]), parar=bool(e["parar_si_error"]), busca_z=int(e["busca_z_pasos"]) if hw.cap_idx else None,
                                         cero_espera=float(e["cero_espera_s"]), cero_tol=int(e["cero_tol_cuentas"]))
            hw.homing()
        except fis.ErrorFirmware as e:
            self.ocupado = ""; self.enlace.en_homing = False
            if self._abortando or "abortado" in str(e):
                self.enlace.limpiar(); self._abortando = False; self.E['paro'] = False; self.nota("Homing ABORTADO. Los motores se detuvieron donde estaban.", 10); return "abortado"
            self.nota(f"El homing falló: {e}. Revisa los finales de carrera y el cableado.", 20); return "fallo"
        finally:
            self.enlace.en_homing = False
        try:
            lo, hi = self._rango_articular()
            lo_p, hi_p = hw.iniciar(lo, hi)
            self.log(f"límites suaves [pasos]  min {lo_p}  max {hi_p}   (pasos/rev {self.cfg.pasos_rev}, reducción {self.cfg.reduccion}, signo {self.cfg.signo.astype(int)})")
            aviso_z = self._homing_z() if hw.cap_enc else ""
            if hw.cap_enc and hw.cero_info:
                self.log("Homing: " + hw.cero_info)
                if hw.cero_aviso: aviso_z = (aviso_z + " " + hw.cero_info).strip()
            self.ref = self.cfg.home_rad.copy(); self.S['Pc'] = self.P_HOME.copy()
            self._armar_control()
        finally:
            self.ocupado = ""
        self.homed = True; self.E['jog'] = None
        self.nota("HOMING completado. El robot está arriba, en el centro. Usa las flechas para bajar y mover la punta." + (" " + aviso_z if aviso_z else ""), 15 if aviso_z else 12)
        return "ok"

    def _usa_z(self):
        """True si el homing busca el indice Z de los encoders (busca_z_pasos > 0 en robot_config.json); con 0 solo se usan los finales de carrera."""
        try: return int(self.enc_cfg["busca_z_pasos"]) > 0
        except (KeyError, TypeError, ValueError): return False

    def _homing_z(self):
        """Tras el homing con los finales de carrera: guarda (la primera vez) o compara con la referencia la posición del índice Z de cada encoder y corrige el cero de los encoders."""
        hw = self.hw
        if not hw.cap_idx: return ""
        if not self._usa_z():                                           # indice Z desactivado: el cero de los encoders es el final de carrera, sin avisos ni referencia
            self.homing_enc.ultimo = dict(estado="desactivado", delta=None, correccion=None, z_rel=list(hw.z_rel), vistos=[False] * 3,
                                          texto="Índice Z desactivado (busca_z_pasos = 0): el cero de los encoders es el final de carrera.")
            self.log("Homing: " + self.homing_enc.ultimo["texto"]); return ""
        res = self.homing_enc.registrar(hw.z_vistos, hw.z_rel, self.cfg.cpp)
        self.log("Homing / índice Z: " + res["texto"])
        if ENC.aplicar_correccion(hw, res): self.log(f"Cero de los encoders corregido con el índice Z: {res['correccion']} cuentas.")
        return "" if res["estado"] in ("ok", "ref_nueva", "sin_ref") else res["texto"]

    def _homing_guardar(self):
        hw = self.hw
        if hw is None or not hw.cap_idx: self.nota("Este firmware no tiene índice Z de los encoders.", 6); return
        if not self._usa_z(): self.nota("El índice Z está desactivado (busca_z_pasos = 0 en robot_config.json): no hay nada que guardar.", 8); return
        if not all(hw.z_vistos): self.nota("El último homing no vio el índice Z de los tres encoders: repite el homing y vuelve a pulsar.", 8); return
        self.homing_enc.guardar_ref(hw.z_rel, self.cfg.cpp); self.homing_enc.ultimo = dict(estado="ok", delta=[0, 0, 0], texto="Referencia guardada con el homing actual.")
        self.nota(f"Posición de homing guardada: el índice Z de los encoders está a {hw.z_rel} cuentas del final de carrera. Los próximos homings se corrigen con ella.", 10)

    def _armar_control(self):
        """Después del homing: ganancias de los lazos de los motores, sensores (encoders + IMU), la cascada y el control elegido."""
        hw = self.hw; a = self.a
        lazo = bool(hw.cap_enc and hw.cap_lazo)
        if lazo:
            if self.lazo_gan: hw.ganancias(self.lazo_gan)
            try: self.gan_fw = hw.ganancias()
            except Exception: self.gan_fw = {}
            self.sen = CAS.Sensores(self.cfg, ds, self.imu)
            self.cas = CAS.Cascada(self.cfg, ds, LIM, self.lim, self.sen, dt=DTC, params=self.cas_params)
        else:
            self.cas = None; self.sen = None
            if a.ctrl == "cascada": a.ctrl = "mpc"; self.nota("Este firmware no tiene encoders / lazo cerrado: uso el MPC articular. (Carga delta_stm32f4ve.ino 4 con USE_ENCODER 1.)", 12)
        if a.ctrl == "cascada":
            P = self.cas.arrancar(hw); self.S['Pc'] = P.copy(); self._sincronizar_ref()
            self.log(f"CASCADA activa: MPC del efector (horizonte {self.cas.mpc.N} x {int(DTC * 1e3)} ms, retardo {self.cas.par['retardo']}, IMU " +
                     ("sí" if (self.imu is not None and self.imu.ok) else "NO") + ") -> PD de posición + PI de velocidad de cada motor en la STM32 a 1 kHz")
        elif a.ctrl == "mpc":
            hw.usar_mpc(N=a.horizonte, jmax_dps3=a.jmax); self.log(f"control MPC articular activo: horizonte {hw.mpc.N} x {self.cfg.seg_ms} ms")

    # ============================================================ arranque automático (habilitar los drivers + homing sin tocar nada)
    def _arr_iniciar(self):
        """Recién conectados con la STM32 (ya configuró sus pines; los drivers siguen DESHABILITADOS): empieza la cuenta atrás para que energices los DM556."""
        hw = self.hw; C = self.arr_cfg
        ya = bool(hw is not None and hw.cap_ena and hw.ena)                       # ya estaban habilitados (se reinició solo el programa): no hay nada que esperar
        espera = C['rapida'] if (ya or not self._primera_conexion) else C['espera']
        self._primera_conexion = False
        self.arr.update(estado="espera", t_fin=time.time() + espera, intento=0, resta=espera)
        self.log(f"Arranque automático: los drivers están " + ("HABILITADOS" if ya else "deshabilitados (ENA)" if hw is not None and hw.cap_ena else "sin pin ENA") +
                 f"; el homing empieza solo en {espera:g} s (energiza los DM556 ahora; PARO lo cancela).")

    def _arr_paso(self):
        """Un paso del arranque automático (lo llama el ciclo de control). Espera -> habilita ENA -> homing; si falla, reintenta con pausa."""
        A = self.arr; hw = self.hw
        if hw is None or self.homed: A["estado"] = "off"; return
        ahora = time.time(); resta = A["t_fin"] - ahora; A["resta"] = max(0.0, resta)
        tot = self.arr_cfg["reintentos"] + 1
        if resta > 0:
            if A["estado"] == "espera":
                self.E['nota'] = (f"Energiza ahora los DM556. El homing empieza solo en {math.ceil(resta)} s (PARO lo cancela).", ahora + 2.5)
            else:
                self.E['nota'] = (f"Homing automático: reintento {A['intento'] + 1} de {tot} en {math.ceil(resta)} s (¿están energizados los DM556?).", ahora + 2.5)
            return
        A["intento"] += 1; A["estado"] = "homing"
        res = None
        try:
            if hw.cap_ena and not hw.ena:
                self.log("Arranque automático: habilitando los drivers (ENA)."); hw.habilitar(True); self.homed = False
            res = self._homing()
        except fis.ErrorFirmware as e:
            self.nota(f"El STM32 rechazó el arranque automático: {e}", 15); res = "fallo"
        if res == "ok":
            A["estado"] = "ok"; self.log(f"Arranque automático: homing completado (intento {A['intento']} de {tot}).")
        elif res == "abortado" or self.hw is None:
            A["estado"] = "cancelado"
        elif A["intento"] < tot:
            A.update(estado="pausa", t_fin=time.time() + self.arr_cfg["pausa"])
            self.nota(f"Homing automático: el intento {A['intento']} de {tot} falló. Reintento en {self.arr_cfg['pausa']:g} s. ¿Están energizados los DM556 y despejada la zona?", 12)
        else:
            A["estado"] = "fallo"
            self.nota(f"El homing automático falló {tot} veces. Revisa la potencia de los DM556, los finales de carrera y el cableado, y pulsa «Hacer homing».", 30)

    def _leer_fc(self, mostrar=False):
        if self.hw is None: self.nota("No hay conexión con el STM32.", 5); return
        self.t_fc = time.time(); self.fc = self.hw.sensores()
        if mostrar: self.nota(f"Finales de carrera (1 = presionado): {self.fc}", 6)

    def _diagnostico(self):
        if self.hw is None: self.nota("No hay conexión con el STM32.", 5); return
        for c in ("V", "?", "F", "I"):
            try: r = self.hw.tr.io(c)
            except TimeoutError: r = "(sin respuesta)"
            self.log(f"  {c} -> {r}")
            if c == "V": self.info_fw['version'] = r
            if c == "I": self.info_fw['isr'] = r
        self.nota("Diagnóstico del STM32 en el registro.", 5)

    def _cmd_libre(self, txt):
        """Solo órdenes de lectura del protocolo (no mueven nada)."""
        c = (txt or "").strip().upper()[:1]
        if c not in ("V", "?", "F", "I"): self.nota("Solo se permiten las órdenes de lectura V ? F I.", 5); return
        if self.hw is None: self.nota("No hay conexión.", 4); return
        try: self.log(f"  {c} -> {self.hw.tr.io(c)}")
        except TimeoutError: self.log(f"  {c} -> (sin respuesta)")

    def _rearmar(self):
        """Rearma el paro de emergencia de la placa (solo existe si el firmware se compiló con USE_ESTOP 1; con USE_ESTOP 0 no hay nada que rearmar)."""
        if self.hw is None: return
        try: r = self.hw._cmd("R"); self.nota(f"Paro de emergencia rearmado ({r}).", 5)
        except fis.ErrorFirmware as e: self.nota(f"No se pudo rearmar: {e}", 8)

    def _probar_motor(self, i):
        """El brazo i baja 8° desde el sensor y vuelve (igual que delta_fisico --probar). Solo desde HOME."""
        hw = self.hw
        if not (0 <= i < 3): return
        if not self._en_home() or (self.E['jog'] is not None and self.E['jog']['ruta']): self.nota("Para probar un motor el robot debe estar en HOME (arriba). Pulsa HOME primero.", 8); return
        if not self._mpc_reposo(): self.nota("Espera a que el robot se detenga.", 4); return
        self.ocupado = f"Probando el motor {i+1}: debe BAJAR 8° y volver ..."; self._publicar(True, geom=False)
        try:
            obj = self.cfg.home_rad.copy(); obj[i] += math.radians(8.0)
            for k in range(120):                                         # 60 ciclos bajando 8° (rampa de 40) y 60 volviendo
                if self.E['paro']: self._paro(); return
                if k < 60: tgt = self.cfg.home_rad + (obj - self.cfg.home_rad) * min(1.0, (k + 1) / 40.0)
                else: tgt = obj + (self.cfg.home_rad - obj) * min(1.0, (k - 59) / 40.0)
                self.ref[:] = hw.paso(tgt, DTC); hw.esperar(DTC)
                if k % 10 == 0: self._publicar(True, geom=False)
            hw.esperar(0.4); p = hw.estado().astype(int)
            self.log(f"Motor {i+1}: pasos al final = {p} (deben volver a 0)")
        finally:
            self.ocupado = ""
        hw.q = hw.pos.copy(); hw.v[:] = 0
        if hw.mpc is not None: hw.mpc.fijar_estado(self.cfg.a_theta(hw.q))
        self.ref = self.cfg.a_theta(hw.q); self.S['Pc'] = self._real()
        self.nota(f"Prueba del motor {i+1} terminada. ¿Bajó el brazo {i+1}? Si subió o no se movió, revisa DIR/cableado.", 10)

    # ============================================================ ENA de los drivers
    def _ena(self, arg):
        """arg '1' = sujetar motores (ENA activo);  '0' = soltarlos (libres: los brazos pueden caer; se pierde la referencia)."""
        E, hw = self.E, self.hw
        if hw is None: self.nota("No hay conexión con el STM32.", 5); return
        if not hw.cap_ena: self.nota("Este firmware no trae el pin ENA: cárgale delta_stm32f4ve.ino con USE_ENABLE_PIN 1.", 10); return
        on = str(arg).strip().lower() not in ("0", "no", "off", "soltar")
        if not on and self._pp_activo(): self.nota("Detén el trabajo primero (PARO).", 5); return
        antes = hw.ena
        hw.habilitar(on)
        if not on:
            self.homed = False; E['jog'] = None; E['pp'] = None
            self.nota("Motores LIBRES: sin par de sujeción, los brazos pueden caer. Se perdió la referencia: al sujetar haz el HOMING otra vez.", 15)
        elif antes: self.nota("Los motores ya estaban sujetando.", 4)
        else: self.nota("Motores sujetando. Falta el HOMING: los brazos subirán hasta los finales de carrera.", 10)

    # ============================================================ ventosa (bomba + electroválvula NC)
    def _sin_ventosa(self):
        """True (y avisa) si no se puede usar la ventosa ahora."""
        hw = self.hw
        if hw is None: self.nota("No hay conexión con el STM32.", 5); return True
        if not hw.cap_vent: self.nota("Este firmware no trae la ventosa: cárgale delta_stm32f4ve.ino con USE_VENTOSA 1.", 10); return True
        return False

    def _tomar(self):
        """TOMAR: bomba ON; la válvula queda cerrada (montaje «venteo») o abierta (montaje «serie»)."""
        hw = self.hw; hw.set_bomba(True); hw.set_valvula(self.pp.topologia == "serie"); self.E['sujeta'] = True

    def _soltar(self):
        """SOLTAR: bomba OFF y válvula abierta t_soltar (la cierra sola el firmware, aunque se caiga la conexión)."""
        hw = self.hw; hw.set_bomba(False); hw.set_valvula(True, int(round(1000 * self.pp.t_soltar))); self.E['sujeta'] = False

    def _ventosa_manual(self, n, arg):
        hw = self.hw
        if self._sin_ventosa(): return
        if self._pp_activo(): self.nota("Pick & place en marcha: pulsa PARO antes de tocar la ventosa a mano.", 6); return
        arg = str(arg).strip().lower()
        if n == "bomba":
            hw.set_bomba(arg not in ("0", "no", "off")); self.nota("Bomba " + ("ENCENDIDA." if hw.bomba else "apagada."), 4)
        elif n == "valvula":                                       # «1» abre, «0» cierra, «1:500» abre y la cierra sola a los 500 ms
            a = arg.split(":"); on = a[0] not in ("0", "no", "off")
            try: ms = int(np.clip(float(a[1]), 1, 10000)) if (on and len(a) > 1) else 0
            except ValueError: ms = 0
            hw.set_valvula(on, ms); self.nota("Válvula " + (f"ABIERTA{f' {ms} ms' if ms else ''}." if on else "cerrada."), 4)
        elif n == "tomar": self._tomar(); self.nota("TOMAR: bomba encendida" + (", válvula abierta." if self.pp.topologia == "serie" else ", válvula cerrada."), 5)
        elif n == "soltar": self._soltar(); self.nota(f"SOLTAR: bomba apagada, válvula abierta {1000 * self.pp.t_soltar:.0f} ms.", 5)
        elif n == "ventosa_off":
            hw.ventosa_segura(); self.E['sujeta'] = False; self.nota("Ventosa en estado seguro: bomba apagada y válvula cerrada.", 5)
        hw.estado()

    # ============================================================ pick & place
    def _guardar_pp(self):
        try: self.pp.guardar(self.ruta_pp)
        except OSError as e: self.nota(f"No se pudo guardar el programa de pick & place: {e}", 8)

    def _pp_activo(self):
        p = self.E['pp']; return p is not None and p['estado'] == 'corriendo'

    def _pp_en_curso(self):
        p = self.E['pp']; return p is not None and p['estado'] in ('corriendo', 'pausa')

    def _pp_olvidar(self):
        """Si el programa ya terminó (o se detuvo por un problema) y se cambia algo, el panel vuelve a «Listo para empezar» y el botón a «Iniciar»."""
        p = self.E['pp']
        if p is not None and p['estado'] in ('fin', 'error'): self.E['pp'] = None

    def _tcp_de(self, xyz_mm):                                      # punta [mm] -> TCP [m]
        return np.array([xyz_mm[0], xyz_mm[1], xyz_mm[2]], float) * 1e-3 + np.array([0.0, 0.0, self.lapiz])

    def _pp_guardar(self, cual):
        pp = self.pp
        if cual not in ("recoge", "deja"): self.nota("Usa «recoge» o «deja».", 5); return
        if self._pp_en_curso(): self.nota("Cancela el pick & place antes de enseñar un punto.", 5); return
        if not self._en_reposo(): self.nota("Espera a que el robot se detenga y vuelve a pulsar (el punto se toma donde está la punta).", 5); return
        if self._en_home(): self.nota("Estás en HOME (arriba): lleva la punta hasta la pieza (o hasta donde la vas a dejar) y vuelve a pulsar.", 8); return
        p = self._pos_punta() * 1e3
        for zz, que in ((p[2], "el punto"), (p[2] + pp.viaje, f"la altura de viaje ({pp.viaje:.0f} mm más arriba)")):
            r = LIM.razon(self._tcp_de((p[0], p[1], zz)), self.lim)
            if r is not None: self.nota(f"No guardo el punto: {que} queda fuera del espacio de trabajo ({r[1]}). Reduce la altura de viaje o elige otro sitio.", 10); return
        otro = "deja" if cual == "recoge" else "recoge"
        pp.fijar(cual, p[0], p[1], p[2], 1e3 * self.lapiz); pp.espejo_y = self.espejo_y; self._pp_olvidar(); self._guardar_pp()
        q = getattr(pp, cual)
        self.nota(f"Punto «{cual}» guardado: ({q['x']:+.1f}, {q['y']:+.1f}, {q['z']:+.1f}) mm (punta de la herramienta de {1e3 * self.lapiz:.0f} mm)."
                  + ("" if pp.listo(otro) else f" Falta enseñar «{otro}»."), 10)
        if pp.listo(otro) and not pp.lapiz_ok(1e3 * self.lapiz):
            self.nota(f"OJO: el punto «{otro}» se enseñó con otra longitud de herramienta: vuelve a enseñarlo.", 12)

    def _pp_borrar(self, cual):
        if cual not in ("recoge", "deja"): self.nota("Usa «recoge» o «deja».", 5); return
        if self._pp_en_curso(): self.nota("Cancela el pick & place antes de borrar un punto.", 5); return
        self.pp.borrar(cual); self._pp_olvidar(); self._guardar_pp(); self.nota(f"Punto «{cual}» borrado.", 5)

    def _pp_set(self, arg):
        """arg = JSON parcial: {"todas": false, "ciclos": 5, "t_vacio": 1.0, "topologia": "serie", "recoge": {"cols": 3, "filas": 2, "px": 20, "py": 20}, ...}"""
        if self._pp_en_curso(): self.nota("Pick & place en marcha o en pausa: pulsa CANCELAR antes de cambiar el programa.", 6); return
        try: d = json.loads(arg) if isinstance(arg, str) else dict(arg)
        except ValueError: self.nota("pp_set: el argumento debe ser un objeto JSON.", 6); return
        d = {k: v for k, v in d.items() if k in (*PP.NUMERICOS, "topologia", "todas", "recoge", "deja")}          # x, y, z, lapiz solo se cambian ENSEÑANDO el punto
        for c in ("recoge", "deja"):
            if isinstance(d.get(c), dict): d[c] = {k: v for k, v in d[c].items() if k in PP.REJILLA}
        av = self.pp.de_dict(d)
        self._pp_olvidar(); self._guardar_pp()
        if av: self.nota("Algunos valores no valían y se ignoraron: " + "; ".join(av), 8)

    def _pp_validar(self, gen, n):
        """Recorre TODO el programa (n ciclos) con la punta y comprueba cada tramo contra los límites del robot, sin mover nada. -> None o el problema."""
        tray = PP.recorrido(gen, n, tuple(self._pos_punta() * 1e3))
        unicos = {}
        for (a, b, k) in tray:
            unicos.setdefault((tuple(round(v, 1) for v in a), tuple(round(v, 1) for v in b)), k)
        largo = sum(float(np.linalg.norm(np.subtract(b, a))) for (a, b) in unicos)
        paso = max(3.0, largo / 4000.0)
        for (a, b), k in unicos.items():
            d = float(np.linalg.norm(np.subtract(b, a))); m = max(1, int(math.ceil(d / paso)))
            for j in range(m + 1):
                q = np.add(a, np.subtract(b, a) * (j / m))
                r = LIM.razon(self._tcp_de(q), self.lim)
                if r is not None:
                    return (f"el trayecto del ciclo {k + 1} ({a[0]:+.0f}, {a[1]:+.0f}, {a[2]:+.0f}) → ({b[0]:+.0f}, {b[1]:+.0f}, {b[2]:+.0f}) mm se sale del espacio de trabajo "
                            f"en ({q[0]:+.0f}, {q[1]:+.0f}, {q[2]:+.0f}) mm: {r[1]}")
        return None

    def _pp_arrancar(self, gen, n, etiqueta):
        E = self.E
        if not self._en_reposo(): self.nota("Espera a que el robot se detenga y vuelve a pulsar.", 5); return
        self.ocupado = "Verificando el recorrido contra los límites del robot ..."; self._publicar(True, geom=False)
        try: problema = self._pp_validar(gen, n)
        finally: self.ocupado = ""
        if problema: self.nota("NO SE EJECUTA: " + problema, 20); return
        self._entrar_jog(msg=False); self._detener_jog()
        E['pp'] = dict(estado='corriendo', gen=gen, n=int(n), k=0, pasos=gen(0), i=0, paso=None, legs=None, leg=None, espera=0, listo_accion=False,
                       vmax=self.pp.vel, etiqueta=etiqueta, msg="", t0=time.time(), hechos=0, desc="")
        self.nota(f"{etiqueta[0].upper() + etiqueta[1:]}: {n} ciclo(s).", 6)

    def _pp_ir(self, cual):
        pp = self.pp
        if cual not in ("recoge", "deja"): self.nota("Usa «recoge» o «deja».", 5); return
        if not pp.listo(cual): self.nota(f"Primero enseña el punto «{cual}».", 6); return
        if self._pp_en_curso(): self.nota("Cancela el pick & place antes.", 5); return
        if not pp.lapiz_ok(1e3 * self.lapiz): self.nota("La herramienta cambió desde que enseñaste los puntos: vuelve a enseñarlos.", 10); return
        x, y, z = pp.puntos(cual)[0]; zv = z + pp.viaje
        self._pp_arrancar(lambda k: [("ir", (x, y, zv), zv)], 1, f"ir sobre el punto «{cual}»")

    def _pp_iniciar(self):
        E, pp = self.E, self.pp; run = E['pp']
        if run is not None and run['estado'] == 'pausa':               # continuar tras un PARO: cada «ir» se vuelve a planear desde donde quedó
            self._entrar_jog(msg=False); self._detener_jog()
            run['estado'] = 'corriendo'; run['legs'] = None; run['leg'] = None
            self.nota("Pick & place: continúa.", 5); return
        if run is not None and run['estado'] == 'corriendo': self.nota("El pick & place ya está en marcha.", 4); return
        if self._sin_ventosa(): return
        if not pp.completo(): self.nota("Enseña primero los dos puntos: lleva la punta hasta la pieza y pulsa «Guardar aquí» en Recogida; luego hasta el destino y «Guardar aquí» en Depósito.", 10); return
        if not pp.lapiz_ok(1e3 * self.lapiz): self.nota("La herramienta cambió desde que enseñaste los puntos (la punta ya no está donde se guardó): vuelve a enseñarlos.", 12); return
        self._pp_arrancar(pp.pasos, pp.n_ciclos(), "pick & place")            # siempre desde la primera casilla, con el programa tal como está ahora

    def _pp_cancelar(self):
        E = self.E
        if E['pp'] is None: return
        E['pp'] = None
        if E['jog'] is not None: self._detener_jog()
        self.nota("Pick & place cancelado." + (" La pieza SIGUE sujeta: pulsa SOLTAR." if E['sujeta'] else ""), 10)

    def _pp_error(self, msg):
        E = self.E; pp = E['pp']
        if pp is not None: pp['estado'] = 'error'; pp['msg'] = msg
        if E['jog'] is not None: self._detener_jog()
        self.nota("PICK & PLACE DETENIDO: " + msg + (" La pieza SIGUE sujeta: pulsa SOLTAR." if E['sujeta'] else ""), 20)

    def _pp_fin(self):
        pp = self.E['pp']; pp['estado'] = 'fin'; dur = time.time() - pp['t0']
        self.nota(f"{pp['etiqueta'][0].upper() + pp['etiqueta'][1:]}: COMPLETO ({pp['hechos']} ciclo(s) en {dur:.1f} s).", 15)

    def _pp_paso(self):
        """Máquina de estados del pick & place. _avanzar() la llama una vez por ciclo (20 ms) ANTES de mover el cursor del modo manual:
        aquí solo se decide el siguiente destino; el movimiento lo hace _avanzar_jog (mismo MPC, mismos límites)."""
        E, S, hw, pp = self.E, self.S, self.hw, self.E['pp']; jg = E['jog']
        if pp['espera'] > 0:
            pp['espera'] -= 1
            return
        if pp['leg'] is not None:                                          # hay un tramo en curso: ¿ya llegó?
            if float(np.linalg.norm(jg['J'] - pp['leg'])) > 1e-6:
                self._pp_error("el robot no pudo seguir el trayecto (límite del robot o el STM32 rechazó el movimiento)."); return
            if float(np.linalg.norm(jg['J'] - S['Pc'])) > 1e-6 or float(np.linalg.norm(jg['v'])) > 1e-5 or not self._mpc_reposo(): return
            pp['leg'] = None
        while True:
            if pp['paso'] is None:
                if pp['i'] >= len(pp['pasos']):                            # ciclo terminado
                    pp['hechos'] += 1; pp['k'] += 1
                    if pp['k'] >= pp['n']: self._pp_fin(); return
                    pp['pasos'] = pp['gen'](pp['k']); pp['i'] = 0
                pp['paso'] = pp['pasos'][pp['i']]; pp['i'] += 1; pp['legs'] = None
                pp['desc'] = PP.NOMBRES_PASO[pp['i'] - 1] if len(pp['pasos']) == len(PP.NOMBRES_PASO) else pp['etiqueta']
            paso = pp['paso']
            if paso[0] == 'ir':
                if pp['legs'] is None: pp['legs'] = PP.tramos(tuple(self._pos_punta() * 1e3), paso[1], paso[2])
                if not pp['legs']: pp['paso'] = None; continue
                x, y, z, cl = pp['legs'].pop(0)
                P = self._tcp_de((x, y, z))
                jg['J'] = P; jg['ruta'] = []; jg['destino'] = ""; pp['leg'] = P.copy()
                pp['vmax'] = self.pp.vel if cl == 'xy' else self.pp.vel_z
                return
            # TOMAR / SOLTAR: con el robot parado y la cola del STM32 vacía, para que la ventosa actúe exactamente donde está la punta
            if not pp['listo_accion']:
                hw.estado()
                if hw.ocupados > 0 or hw.activo:
                    return
                pp['listo_accion'] = True; pp['espera'] = int(math.ceil(self.pp.asentar / DTC)); return
            pp['listo_accion'] = False; pp['paso'] = None
            try:
                if paso[0] == 'tomar': self._tomar(); pp['espera'] = int(math.ceil(self.pp.t_vacio / DTC))
                else: self._soltar(); pp['espera'] = int(math.ceil(self.pp.t_soltar / DTC)) + 3
            except fis.ErrorFirmware as e:
                self._pp_error(f"el STM32 rechazó la orden de la ventosa ({e})."); return
            return

    # ============================================================ cascada: setpoint del MPC, trayectorias de prueba y ensayos
    def _fuente_activa(self):
        E = self.E; sp, tr = E['sp'], E['tray']
        return bool((sp is not None and sp['activo']) or (tr is not None and tr['estado'] == 'corriendo'))

    def _fuente_cancelar(self, motivo="", nota=True):
        """Cancela el setpoint y la trayectoria en curso (el ensayo queda guardado como incompleto)."""
        E = self.E; sp, tr = E['sp'], E['tray']
        if tr is not None and tr['estado'] in ('yendo', 'corriendo'): self._tray_fin(False, motivo, nota=nota)
        if sp is not None and sp['activo']:
            sp['activo'] = False; sp['estado'] = 'cancelado'
            if nota: self.nota(f"Setpoint cancelado ({motivo}).", 6)

    def _horizonte(self):
        if self._cascada_on(): return self.cas.mpc.N
        if self.a.ctrl == "mpc" and self.hw is not None and self.hw.mpc is not None: return self.hw.mpc.N
        return 1

    def _guardar_cas(self):
        try:
            with open(self.ruta_cas, "w", encoding="utf-8") as f: json.dump(dict(params=self.cas_params, ganancias=self.lazo_gan), f, indent=2)
        except OSError as e: self.nota(f"No se pudo guardar cascada.json: {e}", 8)

    def _observar_si_toca(self):
        """Mide (encoders -> FK, IMU, estimador) cada 20 ms con cualquiera de los controles: así «real» y «estimado» siempre están al día y la IMU simulada sigue al efector."""
        ahora = time.time()
        if ahora - self._t_obs < 0.9 * DTC: return
        self._t_obs = ahora
        try: P, p_est, v_est, a_imu, usar = self.cas.observar(self.hw, leer_enc=True)
        except fis.ErrorFirmware: return
        self.cas.ult = dict(self.cas.ult or {}, P_enc=P * 1e3, p_est=p_est * 1e3, a_imu=a_imu)

    def _paso_cas(self, rp, rv, ra):
        """Un ciclo de la cascada: rp, rv, ra (N,3) = posición [mm], velocidad [mm/s] y aceleración [mm/s²] de la referencia del TCP en el horizonte del MPC."""
        cas = self.cas
        r = cas.paso(self.hw, rp, rv, ra); self.ref[:] = r['theta']; self._t_obs = time.time()
        if cas.alarma:
            if cas.alarma != self._alarma_cas: self.nota("Cascada: " + cas.alarma, 6)
            self._alarma_cas = cas.alarma; cas.alarma = ""
        else: self._alarma_cas = ""
        return r

    def _reiniciar_est(self):
        """El estimador (encoders + IMU) parte de donde están los brazos; solo hace falta con los controles que no son la cascada."""
        hw = self.hw
        try: hw.encoders()
        except Exception: return
        P = self.sen.fk(hw.enc)
        if P is not None: self.cas.est.reiniciar(P)

    def _paso_fuente(self, rp, rv, ra):
        """Un ciclo con una referencia del TCP (N,3) en mm. Vale para los tres controles. -> dict con las medidas del ciclo (encoders + IMU) o None si no se pudo."""
        S, hw = self.S, self.hw
        if self._cascada_on():
            r = self._paso_cas(rp, rv, ra); S['Pc'] = np.asarray(rp[0], float) * 1e-3
            return r
        pts = np.asarray(rp[:self._horizonte()], float) * 1e-3
        th, ok, psi, beta = ds.punto_permitido(pts[0], self.lim)
        if th is None or not np.all(np.isfinite(th)) or not ok.all():
            self._fuente_cancelar("la referencia sale del espacio de trabajo", nota=False); self.nota("La referencia sale del espacio de trabajo: me detengo.", 8); return None
        if self.a.ctrl == "mpc": self._paso_mpc(pts)
        else: self.ref[:] = hw.paso(ds.theta_a_mj(th), DTC)
        S['Pc'] = pts[0].copy()
        if self.cas is not None:                                                    # los tres controles se evalúan con las mismas medidas: encoders -> FK, IMU, estimador
            self.cas.ult = dict(self.cas.ult or {}, c=pts[0] * 1e3)
            return self.cas.ult
        return dict(P_enc=None, p_est=None, a_imu=None, c=pts[0] * 1e3)

    def _asentado(self):
        if self._cascada_on(): return self.cas.en_reposo(self.hw)
        hw = self.hw; hw.estado()                                                      # (con el MPC articular «activo» no se apaga nunca: sigue dando algún paso suelto)
        if self.a.ctrl == "mpc": return bool(self._mpc_reposo() and hw.ocupados <= 1)
        return bool(hw.ocupados <= 1 and np.all(np.abs(hw.v) < 2e-3))                      # limitador: las articulaciones ya no se mueven

    # ---- setpoint (posición, velocidad y aceleración que sigue el MPC)
    @staticmethod
    def _vec3(d, clave, defecto):
        x = d.get(clave)
        if x is None: return np.array(defecto, float)
        x = np.array(x, float).reshape(-1)
        if x.shape != (3,) or not np.all(np.isfinite(x)): raise ValueError(f"«{clave}» debe ser [x, y, z] con números")
        return x

    def _sp_set(self, arg):
        """arg = JSON {"p": [x, y, z] mm (de la PUNTA), "v": [vx, vy, vz] mm/s, "a": [ax, ay, az] mm/s², "dur": s (0 = hasta que lo cambies o pulses Parar)}.
        El MPC sigue r(t) = p + v·t + ½·a·t²  (t = 0 al aplicarlo). Con v = a = 0 es «ir a este punto y quedarse»."""
        E = self.E
        try: d = json.loads(arg) if isinstance(arg, str) else dict(arg)
        except (ValueError, TypeError): self.nota("Setpoint: el argumento debe ser un objeto JSON {p, v, a, dur}.", 6); return
        try:
            p_punta = self._vec3(d, "p", self._pos_punta() * 1e3); v = self._vec3(d, "v", (0, 0, 0)); a = self._vec3(d, "a", (0, 0, 0)); dur = float(d.get("dur", 0) or 0)
        except (ValueError, TypeError) as e: self.nota(f"Setpoint no válido: {e}", 8); return
        if np.linalg.norm(v) > 1000 or np.linalg.norm(a) > 20000 or not (0 <= dur <= 600):
            self.nota("Setpoint fuera de rango: velocidad ≤ 1000 mm/s, aceleración ≤ 20000 mm/s², duración entre 0 y 600 s.", 8); return
        p = p_punta + np.array([0.0, 0.0, 1e3 * self.lapiz]); P0 = self.S['Pc'] * 1e3
        m = max(2, int(math.ceil(float(np.linalg.norm(p - P0)) / 3.0)))                # la recta desde donde está hasta el punto debe estar libre
        for j in range(m + 1):
            q = P0 + (p - P0) * j / m; r = LIM.razon(q * 1e-3, self.lim)
            if r is not None:
                self.nota(f"No ejecuto el setpoint: {'el punto' if j == m else 'el camino hacia el punto'} sale del espacio de trabajo en ({q[0]:+.0f}, {q[1]:+.0f}, {q[2] - 1e3 * self.lapiz:+.0f}) mm: {r[1]}", 12); return
        salida = None
        if np.any(v) or np.any(a):
            T = dur if dur > 0 else 30.0
            for t in np.arange(0.0, T + 1e-9, 0.05):
                q = p + v * t + 0.5 * a * t * t; r = LIM.razon(q * 1e-3, self.lim)
                if r is not None:
                    if dur > 0: self.nota(f"No ejecuto el setpoint: a los {t:.1f} s la punta saldría del espacio de trabajo en ({q[0]:+.0f}, {q[1]:+.0f}, {q[2] - 1e3 * self.lapiz:+.0f}) mm. Acorta la duración o reduce v / a.", 12); return
                    salida = float(t); break
        E['jog'] = None
        if not self._cascada_on() and self.cas is not None: self._reiniciar_est()
        E['sp'] = dict(p=p, v=v, a=a, dur=dur, k=0, activo=True, estado='moviendo', salida=salida, err=None, p_punta=p_punta)
        self.nota("Setpoint aplicado: p = (%+.1f, %+.1f, %+.1f) mm" % tuple(p_punta) + (", v = (%+.0f, %+.0f, %+.0f) mm/s" % tuple(v) if np.any(v) else "") +
                  (", a = (%+.0f, %+.0f, %+.0f) mm/s²" % tuple(a) if np.any(a) else "") + (f", durante {dur:g} s" if dur > 0 else "") + "." +
                  (f" El robot se detendrá al llegar al borde del espacio de trabajo (a los {salida:.1f} s)." if salida is not None else ""), 10)

    def _sp_parar(self):
        sp = self.E['sp']
        if sp is None or not sp['activo']: self.nota("No hay un setpoint en marcha.", 4); return
        pos = (self.cas.mpc.c if self._cascada_on() else self.S['Pc'] * 1e3).copy()
        sp.update(p=pos, v=np.zeros(3), a=np.zeros(3), dur=0.0, k=0, estado='frenando', salida=None)
        self.nota("Setpoint detenido: el control frena y se queda donde llegue.", 6)

    def _avanzar_sp(self):
        sp = self.E['sp']; N = self._horizonte(); t = sp['k'] * DTC
        rp, rv, ra = ME.referencia_setpoint(sp['p'], sp['v'], sp['a'], N, DTC, t_desde=t, t_fin=(sp['dur'] or None))
        r = self._paso_fuente(rp, rv, ra)
        if r is None: return
        sp['k'] += 1
        estatico = not (np.any(sp['v']) or np.any(sp['a'])) or (sp['dur'] > 0 and t >= sp['dur'])
        if estatico and sp['k'] > 10 and self._asentado():
            sp['activo'] = False; sp['estado'] = 'listo'
            fin = sp['p'] + (sp['v'] * sp['dur'] + 0.5 * sp['a'] * sp['dur'] ** 2 if sp['dur'] > 0 else 0.0)
            e = r.get('p_est'); sp['err'] = None if e is None else float(np.linalg.norm(np.asarray(e) - fin))
            self.nota("Setpoint alcanzado" + ("" if sp['err'] is None else f" (error del efector {sp['err']:.2f} mm)") + ".", 8)

    # ---- trayectorias de prueba (se pueden recorrer con cualquiera de los tres controles para compararlos)
    def _tray_iniciar(self, arg):
        """arg = JSON {"nombre": "circulo_lento" | "circulo_rapido" | "estrella" | "corazon" | "infinito" | "circulo" | "cuadrado" | "linea", "vel": mm/s, "reps": n, "escala": 0.2-2,
        "x": mm, "y": mm (centro), "z": mm (altura de la PUNTA; por defecto la actual)}. Va al punto de partida y la recorre registrando el error (encoders + IMU)."""
        E = self.E
        if self._fuente_activa() or (E['tray'] is not None and E['tray']['estado'] == 'yendo'): self.nota("Ya hay una trayectoria en marcha: cancélala primero.", 6); return
        if self.ocupado: return
        try: d = json.loads(arg) if isinstance(arg, str) else dict(arg)
        except (ValueError, TypeError): self.nota("Trayectoria: el argumento debe ser un objeto JSON.", 6); return
        nombre = str(d.get("nombre", "circulo_lento"))
        if nombre not in TR.PREDEFINIDAS and nombre not in TR.NOMBRES: self.nota(f"Trayectoria desconocida «{nombre}».", 6); return
        def num(k, defecto, tipo=float):
            v = d.get(k); return defecto if v in (None, "") else tipo(v)
        try:
            cx, cy = num("x", 0.0), num("y", 0.0); zp = num("z", float(self._pos_punta()[2] * 1e3)); vel = num("vel", None); reps = num("reps", None, int); esc = num("escala", 1.0)
        except (ValueError, TypeError) as e: self.nota(f"Trayectoria no válida: {e}", 8); return
        vel = None if vel is None else float(np.clip(vel, 5.0, 500.0)); reps = None if reps is None else int(np.clip(reps, 1, 50)); esc = float(np.clip(esc, 0.2, 2.0))
        try: tr = TR.desde_nombre(nombre, (cx, cy), zp + 1e3 * self.lapiz, vel=vel, reps=reps, escala=esc)
        except Exception as e: self.nota(f"No pude armar la trayectoria: {e}", 8); return
        if tr.duracion > 1800: self.nota(f"La trayectoria dura {tr.duracion:.0f} s (máximo 1800): baja las repeticiones o sube la velocidad.", 8); return
        for q in tr.muestras(0.05):
            r = LIM.razon(q * 1e-3, self.lim)
            if r is not None:
                self.nota(f"No ejecuto «{nombre}»: se sale del espacio de trabajo en ({q[0]:+.0f}, {q[1]:+.0f}, {q[2] - 1e3 * self.lapiz:+.0f}) mm ({r[1]}). Reduce la escala, cambia el centro (X, Y) o la altura (Z).", 15); return
        ini = tr.inicio() * 1e-3; Pc = self.S['Pc']; n = max(2, int(math.ceil(float(np.linalg.norm(ini - Pc)) / 0.003)))
        for j in range(n + 1):
            r = LIM.razon(Pc + (ini - Pc) * j / n, self.lim)
            if r is not None: self.nota(f"No puedo ir en línea recta hasta el inicio de la trayectoria ({r[1]}). Acerca antes la punta con las flechas.", 12); return
        E['sp'] = None
        jg = self._entrar_jog(msg=False); jg['ruta'] = []; jg['J'] = ini.copy(); jg['destino'] = "el inicio de la trayectoria"
        E['tray'] = dict(estado='yendo', tr=tr, nombre=nombre, k=0, vel=tr.vel, reps=tr.reps, escala=tr.escala, centro=(cx, cy), z=zp, duracion=tr.duracion)
        self.nota(f"Trayectoria «{nombre}»: voy al punto de partida y la recorro ({tr.duracion:.0f} s a {tr.vel:.0f} mm/s, {tr.reps} vuelta(s)) con el control {self.a.ctrl.upper()}.", 10)

    def _tray_empezar(self):
        E = self.E; T = E['tray']; hw = self.hw
        T['estado'] = 'corriendo'; T['k'] = 0; E['jog'] = None
        if not self._cascada_on() and self.cas is not None: self._reiniciar_est()
        try: g = hw.ganancias() if hw.cap_lazo else {}
        except Exception: g = {}
        extra = dict(trayectoria=T['nombre'], vel=T['vel'], reps=T['reps'], escala=T['escala'], centro=list(T['centro']), z_punta=T['z'], controlador=self.a.ctrl,
                     imu=bool(self.imu is not None and self.imu.ok), simulacion=(str(self.puerto_pedido).lower() == "sim"), lazo=g, version=VERSION)
        self.ens = CAS.Ensayo(T['nombre'], self.a.ctrl, dict(self.cas.par) if self.cas is not None else {}, self.carpeta_ens, extra); self.traza.clear()
        self.nota(f"Trayectoria «{T['nombre']}»: empiezo ({T['duracion']:.0f} s).", 6)

    def _avanzar_tray(self):
        E = self.E; T = E['tray']; tr = T['tr']; k = T['k']; hw = self.hw
        if k >= tr.K + int(1.0 / DTC): self._tray_fin(True); return                        # 1 s extra para que el efector se asiente
        rp, rv, ra = tr.ref(k, self._horizonte())
        r = self._paso_fuente(rp, rv, ra)
        if r is None: return
        p0, v0, a0 = tr.punto(k); est = r.get('p_est'); enc = r.get('P_enc'); ai = r.get('a_imu')
        self.ens.fila(k * DTC, p0, a0, enc, est, r.get('c'), ai, v_cuentas=(hw.v_enc if hw.cap_enc else None))
        e = float(np.linalg.norm((np.asarray(est) if est is not None else np.asarray(r['c'])) - p0))
        self.traza.append((round(k * DTC, 2), round(e, 3), round(float(np.linalg.norm(ai)) if ai is not None else 0.0, 3)))
        T['k'] = k + 1

    def _tray_cancelar(self):
        T = self.E['tray']
        if T is None or T['estado'] not in ('yendo', 'corriendo'): self.nota("No hay una trayectoria en marcha.", 4); return
        if self.E['jog'] is not None: self._detener_jog()
        self._tray_fin(False, "cancelada por ti")
        self.E['sp'] = dict(p=(self.cas.mpc.c if self._cascada_on() else self.S['Pc'] * 1e3).copy(), v=np.zeros(3), a=np.zeros(3), dur=0.0, k=0, activo=True,
                            estado='frenando', salida=None, err=None, p_punta=self._pos_punta() * 1e3)           # frena con el control y se queda donde llegue

    def _tray_fin(self, completo, motivo="", nota=True):
        E = self.E; T = E['tray']
        if T is None: return
        corriendo = T['estado'] == 'corriendo'; T['estado'] = 'fin' if completo else 'cancelada'
        if E['jog'] is not None and not corriendo: self._detener_jog()
        res = None
        if corriendo and self.ens is not None:
            res = self.ens.finalizar(completo)
            if res.get('rms_mm') is not None:
                ruta = self.ens.guardar(); res['archivo'] = os.path.basename(ruta) if ruta else ""
                self.ensayos.append(res); self.ensayos = self.ensayos[-60:]; self.ens_v += 1
            else: res = None
        self.ens = None
        if not nota: return
        if completo and res is not None:
            self.nota(f"Trayectoria «{T['nombre']}» COMPLETA con {self.a.ctrl.upper()}: error del efector {res['rms_mm']:.2f} mm rms, {res['max_mm']:.1f} mm máx (guardado en datos/ensayos).", 20)
        elif completo: self.nota(f"Trayectoria «{T['nombre']}» completa.", 10)
        else: self.nota(f"Trayectoria «{T['nombre']}» detenida ({motivo}).", 10)

    def _cargar_ensayos(self):
        out = []
        try: nombres = sorted(f for f in os.listdir(self.carpeta_ens) if f.endswith(".json"))[-60:]
        except OSError: return out
        for f in nombres:
            try:
                with open(os.path.join(self.carpeta_ens, f), encoding="utf-8") as fh: d = json.load(fh)
                d["archivo"] = f[:-5] + ".csv"; out.append(d)
            except (OSError, ValueError): pass
        return out

    def _ens_borrar(self):
        self.ensayos = []; self.ens_v += 1; self.nota("Lista de ensayos vaciada (los archivos siguen en la carpeta datos/ensayos).", 6)

    def lista_ensayos(self):
        return dict(v=self.ens_v, ensayos=[{k: v for k, v in e.items() if k != "params"} for e in self.ensayos[-40:]])

    # ---- parámetros del MPC del efector y ganancias de los lazos de los motores
    RANGOS_CAS = dict(wp=(0, 1e3), wv=(0, 1e3), wa=(0, 1e3), wj=(0, 10), wc=(0, 10), wN=(0, 1e3), vmax=(10, 800), amax=(100, 20000), jmax=(1000, 1e6),
                      N=(5, 60), fn_hz=(0.5, 40), zeta=(0.01, 1.0), retardo=(0, 8), cola=(1, 6), sigma_a=(0.005, 5.0))
    RANGOS_LAZO = dict(kpp=(0, 200), kdp=(0, 5), kpv=(0, 5), kiv=(0, 100), alfa=(0.01, 1.0), beta=(0, 0.5), slew=(1000, 200000), vmax=(500, 15000))

    def _cas_set(self, arg):
        """arg = JSON con parámetros del MPC del efector: pesos wp wv wa wj wc wN, límites vmax amax jmax, N, fn_hz, zeta, retardo, cola, usar_imu, sigma_a."""
        try: d = json.loads(arg) if isinstance(arg, str) else dict(arg)
        except (ValueError, TypeError): self.nota("Parámetros del MPC: el argumento debe ser un objeto JSON.", 6); return
        d = {k: v for k, v in d.items() if k in CAS.Cascada.PARAMS}
        if not d: self.nota("No hay parámetros válidos del MPC en esa petición.", 6); return
        try:
            for k in list(d):
                if k == "usar_imu": d[k] = str(d[k]).lower() not in ("0", "false", "no", "off", "")
                else:
                    lo, hi = self.RANGOS_CAS[k]; d[k] = float(np.clip(float(d[k]), lo, hi))
        except (ValueError, TypeError, KeyError) as e: self.nota(f"Parámetro no válido: {e}", 8); return
        if self.cas is not None and self._fuente_activa(): self.nota("Espera a que termine el setpoint / la trayectoria para cambiar el MPC.", 6); return
        if self.cas is not None and any(k in d and d[k] != self.cas.par.get(k) for k in ("N", "fn_hz", "zeta", "retardo", "sigma_a")) and not self._en_reposo():
            self.nota("Para cambiar N, la frecuencia de la estructura, el amortiguamiento, el retardo o el ruido de la IMU el robot debe estar quieto.", 8); return
        self.cas_params.update(d)
        if self.cas is not None: self.cas.configurar(**d)
        self._guardar_cas(); self.nota("Parámetros del MPC del efector actualizados" + ("." if self.cas is not None else " (se aplican tras el homing)."), 6)

    def _ganancias(self, arg):
        """arg = JSON con las ganancias de los lazos de la STM32: kpp kdp (PD de posición), kpv kiv (PI de velocidad), alfa beta (observador), slew, vmax."""
        try: d = json.loads(arg) if isinstance(arg, str) else dict(arg)
        except (ValueError, TypeError): self.nota("Ganancias: el argumento debe ser un objeto JSON.", 6); return
        d = {k: v for k, v in d.items() if k in self.RANGOS_LAZO}
        if not d: self.nota("No hay ganancias válidas en esa petición.", 6); return
        try: d = {k: float(np.clip(float(v), *self.RANGOS_LAZO[k])) for k, v in d.items()}
        except (ValueError, TypeError) as e: self.nota(f"Ganancia no válida: {e}", 8); return
        if self._fuente_activa(): self.nota("Espera a que termine el setpoint / la trayectoria para cambiar las ganancias.", 6); return
        self.lazo_gan.update(d)
        hw = self.hw
        if hw is not None and hw.cap_lazo:
            act = hw.ganancias(d); self.lazo_gan.update({k: act[k] for k in d}); self.gan_fw = act
            if self.cas is not None and "vmax" in d: self.cas.fijar_vlim(hw, act["vmax"])
        self._guardar_cas(); self.nota("Ganancias de los lazos de los motores: " + ", ".join(f"{k} = {v:g}" for k, v in d.items()) + ("." if hw is not None else " (se aplican tras el homing)."), 8)

    def _calibrar_enc(self):
        """Mueve cada motor unos pasos hacia abajo y vuelve, mide el signo de cada encoder y las cuentas por paso. Solo desde HOME."""
        hw = self.hw
        if not hw.cap_enc: self.nota("Este firmware no tiene encoders.", 6); return
        if not self._en_home() or (self.E['jog'] is not None and self.E['jog']['ruta']): self.nota("Para calibrar los encoders el robot debe estar en HOME (arriba): pulsa HOME primero.", 8); return
        if not self._en_reposo(): self.nota("Espera a que el robot se detenga.", 4); return
        cascada = self._cascada_on(); self.ocupado = "Calibrando los encoders: cada motor baja unos grados y vuelve ..."; self._publicar(True, geom=False)
        try:
            if cascada: self.cas.activo = False
            res = ENC.calibrar(hw, parar=lambda: self.E['paro'])
        finally:
            self.ocupado = ""
        cambio = tuple(int(x) for x in res["signo"]) != tuple(self.cfg.enc_signo)
        if cambio:
            self.cfg.enc_signo = tuple(int(x) for x in res["signo"]); hw.configurar_encoders(ventana=int(self.enc_cfg["ventana_cuentas"]), parar=bool(self.enc_cfg["parar_si_error"]))
        if res["ok"] or cambio: ENC.guardar_calibracion(self.ruta_enc, res["signo"], res["cpp"])
        self.ref = self.cfg.a_theta(hw.q); self.S['Pc'] = self._real()
        if cambio: self.homed = False; self.E['jog'] = None
        elif cascada: self.S['Pc'] = self.cas.arrancar(hw).copy(); self._sincronizar_ref()
        elif self.a.ctrl == "mpc" and hw.mpc is not None: hw.mpc.fijar_estado(self.cfg.a_theta(hw.q))
        self.nota(res["texto"] + (" CAMBIÓ EL SIGNO de algún encoder: repite el HOMING." if cambio else ""), 40 if (cambio or not res["ok"]) else 20)

    # ============================================================ ajustes
    def _guardar_ajustes(self):
        try:
            with open(self.ruta_ajustes, "w", encoding="utf-8") as f: json.dump(self.a.a_dict(), f, indent=2)
        except OSError: pass

    def _poner_lapiz(self, mm):
        if self._pp_en_curso(): self.nota("Cancela el pick & place antes de cambiar la herramienta.", 5); return
        mm = float(np.clip(float(mm), 0.0, 400.0))
        self.a.lapiz = mm; self._guardar_ajustes()
        self.nota(f"Herramienta (ventosa): {mm:.1f} mm del TCP a la punta. Si ya habías enseñado puntos de pick & place, vuelve a enseñarlos (la punta ya no está donde se guardó).", 12)

    def _poner_ctrl(self, modo):
        if modo not in CONTROLES: return
        hw = self.hw
        if modo == "cascada" and hw is not None and not (hw.cap_enc and hw.cap_lazo):
            self.nota("Este firmware no tiene encoders / lazo cerrado: no puedo usar la cascada. Carga delta_stm32f4ve.ino 4 con USE_ENCODER 1.", 10); return
        if self._fuente_activa() or (self.E['jog'] is not None and not self._en_reposo()):
            self.nota("Detén el robot antes de cambiar el control.", 5); return
        antes = self.a.ctrl; self.a.ctrl = modo; self._guardar_ajustes()
        if hw is not None and self.homed and self.cas is not None:
            if antes == "cascada" and modo != "cascada":                             # a lazo abierto: los pasos que dio el lazo cerrado son la posición
                self.cas.activo = False; hw.lazo_cerrado(False); hw.estado(); hw.q = hw.pos.copy(); hw.v[:] = 0
                self.ref = self.cfg.a_theta(hw.q); self.S['Pc'] = self._real()
                if self.E['jog'] is not None: self._detener_jog()
            if modo == "cascada":
                if self.E['jog'] is not None: self._detener_jog()
                P = self.cas.arrancar(hw); self.S['Pc'] = P.copy(); self._sincronizar_ref()
            if modo == "mpc":
                if hw.mpc is None: hw.usar_mpc(N=self.a.horizonte, jmax_dps3=self.a.jmax)
                hw.mpc.fijar_estado(self.cfg.a_theta(hw.q))
        self.nota(f"Control: {modo.upper()}", 4)

    # ============================================================ estado para la tableta
    def estado(self): return self._estado

    def geometria(self):
        """El borde del espacio de trabajo (solo cambia al calcularse la primera vez: la página mira «gv»)."""
        return self._geom if self._geom is not None else dict(gv=0, borde=[], z_ref=1e3 * LIM.Z_REF, rmax=0.34)

    def _construir_geom(self):
        self.gv += 1
        g = dict(gv=self.gv, z_ref=1e3 * LIM.Z_REF, rmax=0.34)
        try:
            if self._esp is None:
                self.ocupado = "Calculando el borde del espacio de trabajo ..."; self._publicar(True, geom=False)
                self._esp = LIM.Espacio(self.lim, LIM.Z_REF, 0.008)
            esp = self._esp
        except Exception as e:
            self.log(f"(no pude calcular el borde del espacio de trabajo: {e})"); esp = None
        finally:
            if self.ocupado.startswith("Calculando el borde"): self.ocupado = ""
        g['borde'] = np.round(esp.poly * 1e3, 1).tolist() if esp is not None and esp.centro_ok else []
        return g

    def _publicar(self, forzar=False, geom=True):
        self.t_ult_pub = time.time()
        if geom and self._geom_sucia:
            self._geom_sucia = False
            try: self._geom = self._construir_geom()
            except Exception as e: self.log(f"(error al armar la geometría: {e})")
        try: self._estado = self._armar_estado()
        except Exception as e:
            self._estado = dict(self._estado, t=time.time(), error_estado=str(e))

    def _armar_estado(self):
        E, S, hw = self.E, self.S, self.hw
        jg = E['jog']; pt = self._pos_punta(); real = self._real() if self.homed or hw is not None else S['Pc']
        cas_on = self._cascada_on(); u = (self.cas.ult if self.cas is not None else None) or {}
        if cas_on and u.get('P_enc') is not None: real = np.asarray(u['P_enc'], float) * 1e-3                    # con la cascada, «real» = donde dicen los encoders que están los brazos
        if self.hw is None: modo = "SIN CONEXIÓN"
        elif self.ocupado: modo = "OCUPADO"
        elif not self.homed: modo = "ARRANCANDO" if self.arr["estado"] in ("espera", "pausa") else "SIN HOMING"
        elif self._pp_activo(): modo = "PICK & PLACE"
        elif E['tray'] is not None and E['tray']['estado'] in ('yendo', 'corriendo'): modo = "TRAYECTORIA"
        elif E['sp'] is not None and E['sp']['activo']: modo = "SETPOINT"
        elif jg is not None: modo = "MANUAL"
        else: modo = "LISTO"
        th = ds.mj_a_theta(self.ref)
        brazos = np.round(ds.puntos_brazos(real, th) * 1e3, 1).tolist()
        hwd = None
        if hw is not None:
            hwd = dict(pos=[int(x) for x in hw.pos], cola=int(hw.ocupados), qn=int(hw.qn) - 1, vacios=int(hw.vacios), maxsps=float(hw.maxsps), fw=int(hw.fw), frac=int(hw.frac),
                       pasos_rev=int(self.cfg.pasos_rev), lo=None if hw.lo is None else [int(x) for x in hw.lo], hi=None if hw.hi is None else [int(x) for x in hw.hi])
        cm = list(self.ciclo_ms)
        run = E['pp']; pp = self.pp
        ppd = dict(estado=(run['estado'] if run is not None else 'idle'), etiqueta=(run['etiqueta'] if run is not None else ""), k=(run['k'] if run is not None else 0),
                   n=(run['n'] if run is not None else pp.n_ciclos()), hechos=(run['hechos'] if run is not None else 0), msg=(run['msg'] if run is not None else ""),
                   fase=("" if run is None else ("esperando" if run['espera'] > 0 else ("moviendo" if run['leg'] is not None else "preparando"))),
                   desc=(run['desc'] if run is not None else ""), resumen=pp.resumen(), programa=pp.a_dict(), completo=bool(pp.completo()),
                   n_ciclos=int(pp.n_ciclos()), n_recoge=int(pp.n_puntos("recoge")), n_deja=int(pp.n_puntos("deja")), lapiz_ok=bool(pp.lapiz_ok(1e3 * self.lapiz)))
        vent = dict(cap=bool(hw is not None and hw.cap_vent), bomba=bool(hw.bomba) if hw is not None else False, valvula=bool(hw.valvula) if hw is not None else False,
                    sujeta=bool(E['sujeta']), topologia=pp.topologia)
        enad = dict(cap=bool(hw is not None and hw.cap_ena), on=bool(hw.ena) if hw is not None else True)
        lap = 1e3 * self.lapiz
        encd = impd = casd = spd = trd = None
        if hw is not None and hw.cap_enc:
            h = self.homing_enc.resumen(); ul = h['ultimo'] or {}
            encd = dict(cpr=int(hw.cpr), idx=bool(hw.cap_idx), lazo_fw=bool(hw.cap_lazo), lazo=bool(hw.lazo), c=[int(x) for x in hw.enc], err=[_f(x, 0) for x in hw.err_lazo],
                        v=[_f(x, 0) for x in hw.v_enc], u=[_f(x, 0) for x in hw.u_lazo], z_vistos=[bool(x) for x in hw.z_vistos], z_rel=[int(x) for x in hw.z_rel],
                        seg=bool(hw.paro_seg), rvacios=int(hw.rvacios), W=int(hw.W), signo=[int(x) for x in self.cfg.enc_signo], cpp=_f(self.cfg.cpp, 3), gan=dict(self.gan_fw),
                        ref=h['ref'], hist=h['delta_hist'], desv=h['desviacion'], tol=int(h['tol']), refinar=bool(h['refinar']), z_texto=ul.get('texto', ''), z_estado=ul.get('estado', ''), z_usa=bool(self._usa_z()))
        if self.imu is not None:
            d = self.imu.datos()
            impd = dict(ok=bool(self.imu.ok and d.get('ok', False)), sim=bool(getattr(self.imu, 'simulada', False)), a=[_f(x, 3) for x in d['a']], calib=[int(x) for x in d['calib']],
                        error=str(d['error']), n=int(d['n']), edad=_f(d['edad_s'], 2) if d['edad_s'] < 1e8 else None)
        if self.cas is not None:
            casd = dict(on=bool(cas_on), par=dict(self.cas.par), vlim=_f(self.cas.vlim, 0), n_gob=int(self.cas.n_gob), mpc_ms=_f(u.get('mpc_ms', 0.0), 2), iter=int(u.get('iter', 0)),
                        est=None if u.get('p_est') is None else [_f(x, 2) for x in u['p_est']], enc=None if u.get('P_enc') is None else [_f(x, 2) for x in u['P_enc']],
                        cmd=None if u.get('c') is None else [_f(x, 2) for x in u['c']], aimu=None if u.get('a_imu') is None else [_f(x, 3) for x in u['a_imu']],
                        reposo=bool(self.cas.en_reposo(hw)) if hw is not None else True)
        sp = E['sp']
        if sp is not None:
            spd = dict(estado=sp['estado'], activo=bool(sp['activo']), p=[_f(x, 1) for x in (np.asarray(sp['p']) - np.array([0.0, 0.0, lap]))], v=[_f(x, 1) for x in sp['v']], a=[_f(x, 1) for x in sp['a']],
                       dur=_f(sp['dur'], 1), t=_f(sp['k'] * DTC, 1), err=None if sp['err'] is None else _f(sp['err'], 2), salida=None if sp['salida'] is None else _f(sp['salida'], 1))
        tr = E['tray']
        if tr is not None:
            trd = dict(estado=tr['estado'], nombre=tr['nombre'], t=_f(tr['k'] * DTC, 1), dur=_f(tr['duracion'], 1), vel=_f(tr['vel'], 0), reps=int(tr['reps']), escala=_f(tr['escala'], 2),
                       centro=[_f(x, 1) for x in tr['centro']], z=_f(tr['z'], 1), traza=list(self.traza)[-120:], ens_v=int(self.ens_v))
        return dict(
            ena=enad, vent=vent, pp=ppd, enc=encd, imu=impd, cas=casd, sp=spd, tray=trd, ens_v=int(self.ens_v), cascada_ok=bool(hw is not None and hw.cap_enc and hw.cap_lazo),
            arr=dict(activo=bool(self.auto_homing), estado=self.arr["estado"], resta=_f(self.arr["resta"], 1) if self.arr["estado"] in ("espera", "pausa") else 0.0,
                     intento=int(self.arr["intento"]), max=int(self.arr_cfg["reintentos"]) + 1),
            t=time.time(), version=VERSION, modo=modo, ocupado=self.ocupado, conectado=hw is not None, puerto=self.puerto_pedido if hw is not None else "", banner=getattr(self.enlace, 'banner', '') if self.enlace else "",
            error=self.error_enlace, homed=bool(self.homed), hw=hw is not None, espejo_y=bool(self.espejo_y),
            punta=[1e3 * float(pt[0]), 1e3 * float(pt[1]), 1e3 * float(pt[2])], lapiz_mm=1e3 * self.lapiz,
            real=[_f(1e3 * real[0], 2), _f(1e3 * real[1], 2), _f(1e3 * real[2], 2)], cmd=[_f(1e3 * S['Pc'][0], 2), _f(1e3 * S['Pc'][1], 2), _f(1e3 * S['Pc'][2], 2)],
            theta_deg=[_f(x, 2) for x in np.degrees(th)], brazos=brazos, paso_mm=PASOS_JOG[self.JG['ip']], paso_i=self.JG['ip'],
            nota=(E['nota'][0] if time.time() < E['nota'][1] else ""),
            destino=(jg['destino'] if jg is not None else ""), cursor=None if jg is None else [_f(1e3 * jg['J'][0], 2), _f(1e3 * jg['J'][1], 2), _f(1e3 * (jg['J'][2] - self.lapiz), 2)],
            fv=E['fv'], vel_jog_mm_s=_f(1e3 * self.a.vel_jog, 0), ctrl=self.a.ctrl,
            hw_datos=hwd, fc=self.fc, gv=self.gv, dv=self.dv, info_fw=self.info_fw,
            ciclo=dict(medio_ms=_f(np.mean(cm), 2) if cm else 0.0, max_ms=_f(max(cm), 1) if cm else 0.0), log=[(round(t, 1), m) for t, m in list(self.log_buf)[-40:]],
        )
