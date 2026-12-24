"""Sesión del robot para el Artículo 1: un solo homing, pasadas encadenadas, movimientos suaves en lazo cerrado."""
import json
from pathlib import Path
import re
import sys

import numpy as np

CODIGO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(CODIGO), str(CODIGO / "PRUEBAS_CONTORLADORES")]

import comparador as C  # noqa: E402
from comparador import Comparador, H7, ajustes_controlador  # noqa: E402
from trayectoria import Trayectoria  # noqa: E402

Z_FIGURAS = -350.0
CUENTAS_POR_TRAMO = 55          # igual que la aproximación del banco


class SesionRobot:
    def __init__(self, puerto, salida, log=print):
        self.log = log
        self.puerto = puerto
        self.comp = Comparador(puerto, salida=Path(salida))
        self.hw = self.enlace = self._cerrar_real = None
        self.homing_info = None
        self._conectar_orig, self._preparar_orig = self.comp._conectar, self.comp._preparar
        self.comp._conectar = self._conectar
        self.comp._preparar = self._preparar

    # ---- enlace único reutilizado entre pasadas
    def _conectar(self, anotaciones):
        if self.hw is None:
            self.hw = self._conectar_orig(anotaciones)
            self.enlace = self.comp.enlace
            self._cerrar_real = self.enlace.cerrar
            self.enlace.cerrar = lambda: None          # no bajar DTR entre pasadas (se perdería el cero de los encoders)
        self.comp.enlace = self.enlace
        return self.hw

    def _preparar(self, hw, ini, resumen):
        resumen["homing"] = dict(self.homing_info or {}, reutilizado=True)
        hw.iniciar(self.comp.lo, self.comp.hi)
        self.aproximar(hw, ini)

    @property
    def listo(self):
        return self.hw is not None and self.homing_info is not None

    def abrir(self, reintentos=2):
        """Conecta y hace homing (con reintentos si un final no confirma)."""
        ultimo = None
        for i in range(reintentos + 1):
            hw = self._conectar([])
            hw.consultar_version()
            try:
                self.homing_info = self.comp._hacer_homing(hw)
                hw.iniciar(self.comp.lo, self.comp.hi)
                self.log(f"Homing correcto: {self.homing_info['cero']}")
                return self.homing_info
            except Exception as e:
                ultimo = e
                self.log(f"Homing fallido ({i + 1}/{reintentos + 1}): {e}")
                self.comp._comprobar_paro()
                self._reabrir_enlace()
        raise RuntimeError(f"No se logró el homing: {ultimo}")

    def _reabrir_enlace(self):
        if self._cerrar_real:
            self._cerrar_real()
        self.hw = self.enlace = self._cerrar_real = None
        self.homing_info = None

    def rehoming(self):
        """Un homing más sobre la misma conexión. Devuelve (info, cuentas justo antes de fijar el cero o None)."""
        hw = self.hw
        try:
            info = self.comp._hacer_homing(hw)
            error = None
        except Exception as e:
            info, error = None, str(e)
        m = re.search(r"\[(-?\d+),\s*(-?\d+),\s*(-?\d+)\]", hw.cero_info or "")
        antes = [int(x) for x in m.groups()] if m else None
        if info is not None:
            self.homing_info = info
            hw.iniciar(self.comp.lo, self.comp.hi)
        return info, antes, error

    # ---- movimiento
    def cuentas_de(self, pos_mm):
        p = np.asarray(pos_mm, float)
        art = self.comp._tray_articular([p, p], [np.zeros(3)] * 2, H7["vmax"], H7["slew"])
        return art[0, 0]

    def aproximar(self, hw, objetivo):
        """Lleva las articulaciones a `objetivo` (cuentas) en lazo cerrado y vuelve a lazo abierto, parado."""
        comp = self.comp
        comp._comprobar_paro()
        hw.estado()
        if hw.activo or hw.paro_seg or not hw.homed:
            raise RuntimeError("STM32 en movimiento, con alarma o sin referencia: haz homing.")
        hw.ganancias(H7)
        if not hw.lazo_cerrado(True):
            raise RuntimeError("El firmware no activó el lazo de aproximación.")
        try:
            actual = hw.encoders()["c"]
            n = max(1, int(np.ceil(max(abs(objetivo - actual)) / CUENTAS_POR_TRAMO)))
            for obj in np.linspace(actual, objetivo, n + 1)[1:]:
                comp._comprobar_paro()
                hw.enviar_ref(obj, np.zeros(3), 500)
                comp._esperar(.60)
                comp._salud(hw, True)
                if max(abs(hw.encoders()["c"] - obj)) > 10:
                    raise RuntimeError("La aproximación se desvió del objetivo articular.")
            comp._esperar(.4)
            if max(abs(hw.encoders()["c"] - objetivo)) > 8:
                raise RuntimeError("La aproximación no terminó en el punto pedido.")
        finally:
            try:
                hw.parar()
                if hw.lazo:
                    hw.lazo_cerrado(False)
            except Exception as e:
                self.log(f"AVISO al soltar el lazo: {e}")

    def ir_a(self, pos_mm):
        self.aproximar(self.hw, self.cuentas_de(pos_mm))
        return self.posicion_fk()

    def posicion_fk(self, lecturas=5):
        """Posición del efector (mm) por cinemática directa de los encoders, mediana de varias lecturas."""
        c = np.median([self.hw.encoders()["c"] for _ in range(lecturas)], axis=0)
        return self.comp.sensor.fk(c) * 1000, c

    # ---- pasadas de figura con los registros del banco
    def trayectoria_circulo(self, vel, diametro, z=Z_FIGURAS):
        return Trayectoria(dict(figura="circulo", velocidad=vel, tamano=diametro, x=0, y=0, z=z))

    def validar(self, tr, modo):
        return self.comp._validar(tr, modo, ajustes_controlador(modo, {}))

    def ejecutar(self, tr, modo, nombre, ident, salida):
        """Una pasada completa (aproximación + recorrido). Devuelve (carpeta, resumen)."""
        self.comp.salida = Path(salida)
        self.comp.salida.mkdir(parents=True, exist_ok=True)
        self.comp._ejecutar(tr, modo, ajustes_controlador(modo, {}), nombre, ident)
        carpeta = self.comp.salida / ident
        ruta = carpeta / "resumen.json"
        resumen = json.loads(ruta.read_text()) if ruta.exists() else dict(estado="incompleto", error="sin resumen.json")
        return carpeta, resumen

    def parar(self):
        self.comp.parar()

    def reanudar(self):
        self.comp._paro.clear()

    def igualar_limites_lazo_abierto(self, activo=True):
        """Quita el tope de 90 °/s y 400 °/s² de robot_config.json que solo aplicaba al lazo abierto (pendiente 🔴 del informe)."""
        cfg = self.comp.cfg
        if activo:
            cfg.vmax_dps = cfg.amax_dps2 = 1e9

    def cerrar(self):
        try:
            if self.hw is not None:
                self.hw.parar()
                if self.hw.lazo:
                    self.hw.lazo_cerrado(False)
        except Exception as e:
            self.log(f"AVISO al cerrar: {e}")
        if self._cerrar_real:
            self._cerrar_real()
        self.hw = self.enlace = self._cerrar_real = None
        self.homing_info = None
        self.comp.enlace = None
        self.comp.cerrar()
