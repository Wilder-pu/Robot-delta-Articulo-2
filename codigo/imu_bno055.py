"""IMU BNO055 en el efector final (I2C de la Raspberry Pi 5): aceleracion LINEAL (sin gravedad) en el marco del robot.

Conexion (ver LEEME_ENCODERS_CASCADA.md):  VIN -> 3V3 (pin 1),  GND -> GND (pin 6),  SDA -> GPIO2 (pin 3),  SCL -> GPIO3 (pin 5),
dejar PS0/PS1 a GND (modo I2C), direccion 0x28 (ADR a GND) o 0x29 (ADR a 3V3).  Activar I2C:  sudo raspi-config -> Interface -> I2C.
El BNO055 estira el reloj (clock stretching): si ves errores de lectura baja la velocidad del bus: en /boot/firmware/config.txt
    dtparam=i2c_arm=on,i2c_arm_baudrate=50000

Se usa el modo IMU (acelerometro + giroscopio, sin magnetometro: no le afectan los motores) y se lee el registro LIA (linear acceleration, 1 LSB = 0.01 m/s^2).
Un hilo lee a ~100 Hz (la tasa de la fusion del chip) y entrega el PROMEDIO de las muestras de cada periodo de control (20 ms).

`R` (matriz de montaje) pasa la aceleracion del marco del sensor al marco del robot (X, Y, Z de la tableta):  a_robot = R @ a_sensor.  Se define con
`ejes`, p. ej. ["x", "y", "z"] (igual) o ["-y", "x", "z"] (el eje X del robot es el -Y del sensor, ...).

ImuSimulada: sensor falso para --puerto sim y las pruebas: simula un efector flexible (resorte-amortiguador de fn y zeta) colgado de la posicion que miden los encoders.
"""
import time
import math
import ctypes
import fcntl
import json
import os
from pathlib import Path
import threading
import collections
import numpy as np

CHIP_ID, OPR_MODE, PWR_MODE, SYS_TRIGGER, UNIT_SEL, PAGE_ID = 0x00, 0x3D, 0x3E, 0x3F, 0x3B, 0x07
LIA_DATA, CALIB_STAT, SYS_STATUS, SYS_ERR, AXIS_MAP, AXIS_SIGN = 0x28, 0x35, 0x39, 0x3A, 0x41, 0x42
MODO_CONFIG, MODO_IMU = 0x00, 0x08
LSB_ACC = 0.01                      # m/s^2 por LSB en los registros LIA con UNIT_SEL = 0 (m/s^2)
PERFIL_CALIBRACION = Path(__file__).resolve().parent / "datos" / "imu_calibracion.json"
REGISTROS_CALIBRACION = {"acelerometro": (0x55, 6), "giroscopio": (0x61, 6), "radio_acelerometro": (0x67, 2)}


class ErrorIMU(RuntimeError):
    pass


def matriz_montaje(ejes=("x", "y", "z")):
    """['x','-y','z'] -> matriz 3x3 sensor -> robot (a_robot[i] = signo * a_sensor[eje]). Debe ser una rotacion (det = +1)."""
    if len(ejes) != 3: raise ValueError("«ejes» debe tener 3 elementos, p. ej. ['x','y','z']")
    R = np.zeros((3, 3)); usados = set()
    for i, e in enumerate(ejes):
        e = str(e).strip().lower(); sg = -1.0 if e.startswith("-") else 1.0; e = e.lstrip("+-")
        if e not in ("x", "y", "z") or e in usados: raise ValueError(f"montaje de la IMU invalido: {list(ejes)} (cada eje x, y, z una sola vez, con signo opcional)")
        usados.add(e); R[i, "xyz".index(e)] = sg
    if np.linalg.det(R) < 0: raise ValueError(f"montaje de la IMU invalido: {list(ejes)} es un espejo (det = -1); cambia el signo de un eje")
    return R


# ------------------------------------------------------------------------------------------- buses I2C
class BusI2C:
    """/dev/i2c-N con la ioctl I2C_RDWR (lectura con 'repeated start', lo que pide el BNO055). Solo libreria estandar."""
    I2C_SLAVE, I2C_RDWR = 0x0703, 0x0707

    class _Msg(ctypes.Structure):
        _fields_ = [("addr", ctypes.c_uint16), ("flags", ctypes.c_uint16), ("len", ctypes.c_uint16), ("buf", ctypes.POINTER(ctypes.c_uint8))]

    class _Data(ctypes.Structure):
        _fields_ = [("msgs", ctypes.c_void_p), ("nmsgs", ctypes.c_uint32)]

    def __init__(self, bus=1, direccion=0x28):
        self.dir = int(direccion)
        try: self.fd = os.open(f"/dev/i2c-{int(bus)}", os.O_RDWR)
        except OSError as e: raise ErrorIMU(f"no puedo abrir /dev/i2c-{bus}: {e}. Activa el I2C (sudo raspi-config -> Interface Options -> I2C) y añade tu usuario al grupo i2c (sudo usermod -aG i2c $USER).")

    def leer(self, reg, n):
        w = (ctypes.c_uint8 * 1)(reg); r = (ctypes.c_uint8 * n)()
        msgs = (self._Msg * 2)(self._Msg(self.dir, 0, 1, ctypes.cast(w, ctypes.POINTER(ctypes.c_uint8))), self._Msg(self.dir, 1, n, ctypes.cast(r, ctypes.POINTER(ctypes.c_uint8))))
        d = self._Data(ctypes.cast(msgs, ctypes.c_void_p), 2)
        try: fcntl.ioctl(self.fd, self.I2C_RDWR, d)
        except OSError as e: raise ErrorIMU(f"error de lectura I2C (reg 0x{reg:02X}): {e}")
        return bytes(r)

    def escribir(self, reg, datos):
        b = bytes([reg]) + bytes(datos); w = (ctypes.c_uint8 * len(b))(*b)
        msgs = (self._Msg * 1)(self._Msg(self.dir, 0, len(b), ctypes.cast(w, ctypes.POINTER(ctypes.c_uint8))))
        d = self._Data(ctypes.cast(msgs, ctypes.c_void_p), 1)
        try: fcntl.ioctl(self.fd, self.I2C_RDWR, d)
        except OSError as e: raise ErrorIMU(f"error de escritura I2C (reg 0x{reg:02X}): {e}")

    def cerrar(self):
        try: os.close(self.fd)
        except OSError: pass


class BusFalsoBNO:
    """Un BNO055 simulado a nivel de registros (para probar el controlador sin el chip). `fuente(t)` -> aceleracion lineal del SENSOR [m/s^2] (3,)."""
    def __init__(self, fuente=None, calib=0xFF, fallar_cada=0, id_chip=0xA0):
        self.r = bytearray(256); self.r[CHIP_ID] = id_chip; self.r[0x01] = 0xFB; self.r[0x02] = 0x32; self.r[0x03] = 0x0F
        self.fuente = fuente or (lambda t: np.zeros(3)); self.t0 = time.time(); self.calib = calib; self.n = 0; self.fallar_cada = fallar_cada
        self.escrituras = []; self.reloj = None                 # reloj: callable() -> t simulado (si no, tiempo real)

    def _t(self): return self.reloj() if self.reloj else time.time() - self.t0

    def leer(self, reg, n):
        self.n += 1
        if self.fallar_cada and self.n % self.fallar_cada == 0: raise ErrorIMU("fallo simulado del bus")
        if reg == LIA_DATA and n == 6:
            a = np.asarray(self.fuente(self._t()), float); v = np.clip(np.rint(a / LSB_ACC), -32768, 32767).astype(np.int16)
            return v.astype("<i2").tobytes()
        if reg == CALIB_STAT: return bytes([self.calib])
        return bytes(self.r[reg:reg + n])

    def escribir(self, reg, datos):
        self.escrituras.append((reg, bytes(datos)))
        for i, b in enumerate(datos): self.r[reg + i] = b
        if reg == SYS_TRIGGER and datos and datos[0] & 0x20: self.r[CHIP_ID] = 0xA0

    def cerrar(self): pass


# ------------------------------------------------------------------------------------------- el chip
class BNO055:
    def __init__(self, bus, dormir=time.sleep):
        self.bus = bus; self._dormir = dormir

    def iniciar(self, perfil=None):
        """Comprueba el chip, lo pone en modo IMU (acelerometro + giroscopio) y deja LIA listo."""
        for _ in range(10):                                       # tras el arranque tarda hasta ~650 ms en contestar
            try:
                if self.bus.leer(CHIP_ID, 1)[0] == 0xA0: break
            except ErrorIMU: pass
            self._dormir(0.1)
        else:
            raise ErrorIMU("el BNO055 no contesta (id esperado 0xA0). Revisa SDA/SCL, la alimentacion de 3V3, la direccion (0x28/0x29) y PS0/PS1 a GND.")
        self.bus.escribir(OPR_MODE, [MODO_CONFIG]); self._dormir(0.025)
        self.bus.escribir(SYS_TRIGGER, [0x20]); self._dormir(0.7)                  # reinicio por software
        for _ in range(10):
            try:
                if self.bus.leer(CHIP_ID, 1)[0] == 0xA0: break
            except ErrorIMU: pass
            self._dormir(0.1)
        self.bus.escribir(PWR_MODE, [0x00]); self._dormir(0.01)                    # normal
        self.bus.escribir(PAGE_ID, [0x00])
        self.bus.escribir(UNIT_SEL, [0x00])                                         # aceleracion en m/s^2, angulos en grados, Windows orientation
        self.bus.escribir(SYS_TRIGGER, [0x00]); self._dormir(0.01)                  # reloj interno
        if perfil is not None:
            self.aplicar_perfil(perfil)
        self.bus.escribir(OPR_MODE, [MODO_IMU]); self._dormir(0.02)
        return True

    def aplicar_perfil(self, perfil):
        """Aplica un perfil validado con el chip en modo CONFIG."""
        try:
            bloques = {nombre: bytes.fromhex(perfil[nombre]) for nombre in REGISTROS_CALIBRACION}
        except (KeyError, ValueError, TypeError) as e:
            raise ErrorIMU("Formato de calibración de IMU inválido") from e
        if any(len(bloques[nombre]) != n for nombre, (_, n) in REGISTROS_CALIBRACION.items()):
            raise ErrorIMU("Longitud de calibración de IMU inválida")
        for nombre, (reg, _) in REGISTROS_CALIBRACION.items():
            self.bus.escribir(reg, bloques[nombre])

    def capturar_perfil(self):
        """Lee los offsets y el radio de los sensores usados en modo IMU."""
        _, gyro, accel, _ = self.calibracion()
        if (gyro, accel) != (3, 3):
            raise ErrorIMU("El acelerómetro y el giroscopio deben estar en 3/3")
        self.bus.escribir(OPR_MODE, [MODO_CONFIG]); self._dormir(0.025)
        try:
            return {nombre: self.bus.leer(reg, n).hex() for nombre, (reg, n) in REGISTROS_CALIBRACION.items()}
        finally:
            self.bus.escribir(OPR_MODE, [MODO_IMU]); self._dormir(0.02)

    def lia(self):
        """Aceleracion lineal (sin gravedad) del sensor [m/s^2], (3,)."""
        b = self.bus.leer(LIA_DATA, 6)
        return np.frombuffer(b, dtype="<i2").astype(float) * LSB_ACC

    def calibracion(self):
        """(sistema, giroscopio, acelerometro, magnetometro), cada uno 0..3 (3 = calibrado)."""
        c = self.bus.leer(CALIB_STAT, 1)[0]
        return ((c >> 6) & 3, (c >> 4) & 3, (c >> 2) & 3, c & 3)


# ------------------------------------------------------------------------------------------- hilo lector
class ImuBNO055:
    """Lee el BNO055 en un hilo a `hz` y da la aceleracion en el marco del robot. API comun con ImuSimulada:
         iniciar() / detener()      datos() -> dict(ok, a (3,) [m/s^2], t, edad_s, calib, error, n)      promedio_desde(t) -> (3,) o None"""
    def __init__(self, bus=1, direccion=0x28, ejes=("x", "y", "z"), hz=100.0, bus_obj=None, dormir=time.sleep):
        self.R = matriz_montaje(ejes); self.ejes = list(ejes); self.hz = float(hz); self.error = ""; self.ok = False; self.calib = (0, 0, 0, 0)
        self._bus_cfg = (bus, direccion); self._bus_obj = bus_obj; self._dormir = dormir
        self.m = collections.deque(maxlen=400); self._lock = threading.Lock(); self._fin = threading.Event(); self._hilo = None; self.n = 0; self.errores = 0
        self.simulada = False

    def iniciar(self):
        bus = None
        try:
            perfil = None
            if self._bus_obj is None and PERFIL_CALIBRACION.is_file():
                registro = json.loads(PERFIL_CALIBRACION.read_text(encoding="utf-8"))
                if registro["bus"] == self._bus_cfg[0] and registro["direccion"] == self._bus_cfg[1]:
                    perfil = registro["perfil"]
            bus = self._bus_obj if self._bus_obj is not None else BusI2C(*self._bus_cfg)
            self.chip = BNO055(bus, dormir=self._dormir); self.chip.iniciar(perfil); self.bus = bus; self.ok = True; self.error = ""
        except (ErrorIMU, OSError, KeyError, TypeError, ValueError) as e:
            if bus is not None:
                bus.cerrar()
            self.ok = False; self.error = str(e); return False
        self._fin.clear(); self._hilo = threading.Thread(target=self._bucle, daemon=True, name="imu-bno055"); self._hilo.start()
        return True

    def _bucle(self):
        per = 1.0 / self.hz; t_cal = 0.0; fallos = 0
        while not self._fin.is_set():
            t0 = time.time()
            try:
                a = self.R @ self.chip.lia()
                with self._lock: self.m.append((time.time(), a)); self.n += 1
                fallos = 0
                if t0 - t_cal > 2.0: self.calib = self.chip.calibracion(); t_cal = t0
            except ErrorIMU as e:
                self.errores += 1; fallos += 1; self.error = str(e)
                if fallos > 50: self.ok = False
            time.sleep(max(0.0, per - (time.time() - t0)))

    def detener(self):
        self._fin.set()
        if self._hilo is not None: self._hilo.join(timeout=2)
        try: self.bus.cerrar()
        except Exception: pass

    def muestras_despues(self, t):
        """Muestras originales posteriores a t, en orden y con sus marcas de tiempo."""
        with self._lock:
            return [(ts, a.copy()) for ts, a in self.m if ts > t]

    def promedio_desde(self, t):
        """Promedio de las muestras con marca de tiempo >= t (None si no hay)."""
        with self._lock: v = [a for (ts, a) in self.m if ts >= t]
        return np.mean(v, axis=0) if v else None

    def datos(self):
        with self._lock: ult = self.m[-1] if self.m else None
        if ult is None: return dict(ok=False, a=np.zeros(3), t=0.0, edad_s=1e9, calib=self.calib, error=self.error or "sin muestras", n=self.n, simulada=False)
        return dict(ok=self.ok and (time.time() - ult[0]) < 0.5, a=ult[1].copy(), t=ult[0], edad_s=time.time() - ult[0], calib=self.calib, error=self.error, n=self.n, simulada=False)


# ------------------------------------------------------------------------------------------- IMU simulada (efector flexible)
class EfectorFlexible:
    """El efector (con la IMU) cuelga de la posicion `c` que miden los encoders a traves de una estructura flexible:
          p'' = wn^2 (c - p) - 2 zeta wn p'      (cada eje, desacoplados)
    La IMU mide p'' (aceleracion lineal real del efector) + sesgo + ruido.  Es la MISMA planta que supone el MPC (con otros parametros si se quiere probar robustez)."""
    def __init__(self, fn_hz=6.0, zeta=0.15, ruido=0.02, sesgo=(0.03, -0.02, 0.01), semilla=7):
        self.wn = 2 * math.pi * fn_hz; self.zeta = zeta; self.ruido = ruido; self.sesgo = np.array(sesgo, float); self.rng = np.random.default_rng(semilla)
        self.p = None; self.v = np.zeros(3); self.a = np.zeros(3); self.c_prev = None

    def paso(self, c, dt, sub=0.002):
        c = np.asarray(c, float)
        if self.p is None: self.p = c.copy(); self.c_prev = c.copy()
        n = max(1, int(round(dt / sub))); h = dt / n
        for k in range(n):                                          # c varia linealmente dentro del periodo
            ck = self.c_prev + (c - self.c_prev) * ((k + 1) / n)
            self.a = self.wn ** 2 * (ck - self.p) - 2 * self.zeta * self.wn * self.v
            self.v = self.v + self.a * h; self.p = self.p + self.v * h                  # Euler semi-implicito (estable con h << 1/wn)
        self.c_prev = c.copy()
        return self.a.copy()

    def medida(self):
        return self.a + self.sesgo + self.rng.normal(0.0, self.ruido, 3)


class ImuSimulada:
    """Sensor falso con la misma API que ImuBNO055. El controlador (en simulacion) le pasa en cada ciclo la posicion que miden los encoders: alimentar(c, dt)."""
    def __init__(self, ejes=("x", "y", "z"), fn_hz=6.0, zeta=0.15, ruido=0.02, sesgo=(0.03, -0.02, 0.01), semilla=7):
        self.R = matriz_montaje(ejes); self.ejes = list(ejes); self.planta = EfectorFlexible(fn_hz, zeta, ruido, sesgo, semilla)
        self.ok = True; self.error = ""; self.calib = (3, 3, 3, 3); self.simulada = True; self.n = 0; self.a_robot = np.zeros(3); self.t = 0.0; self._acum = []

    def iniciar(self): return True
    def detener(self): pass

    def alimentar(self, c, dt):
        """c: posicion del TCP medida por los encoders [m] (3,). Integra el efector flexible dt segundos y toma una muestra del sensor (en su marco)."""
        self.planta.paso(c, dt); a_sensor = self.R.T @ self.planta.medida()           # el chip entrega el marco del SENSOR...
        self.a_robot = self.R @ a_sensor                                                # ...y el controlador lo pasa al marco del robot (mismo camino que con el chip)
        self.n += 1; self.t += dt; self._acum.append(self.a_robot.copy())

    def promedio_desde(self, t=None):
        if not self._acum: return None
        m = np.mean(self._acum, axis=0); self._acum = []; return m

    def datos(self):
        return dict(ok=True, a=self.a_robot.copy(), t=self.t, edad_s=0.0, calib=self.calib, error="", n=self.n, simulada=True)

    def posicion_real(self): return None if self.planta.p is None else self.planta.p.copy()      # solo en simulacion: donde esta de verdad el efector
