"""Enlace serie Raspberry Pi 5 <-> STM32 (USB-CDC, /dev/ttyACM0).  Mismo protocolo de texto que el Arduino: V H F L G ? S Z E R (+ I).

Cumple el contrato que espera delta_fisico.Fisico:   io(linea, timeout) -> str   esperar(dt)   cerrar()   .banner

Diferencias con delta_fisico.TransporteSerial (que sigue funcionando igual en el PC):
  * NO termina el programa si falla (lanza ErrorEnlace): el servidor sigue vivo y la tableta puede reintentar.
  * Los mensajes "# ..." del firmware (progreso del homing) se entregan a un callback para mostrarlos en la tableta.
  * abortar_homing(): escribe una 'S' SIN salto de línea mientras el firmware hace el homing (el firmware la lee y aborta);
    el hilo que espera la respuesta de 'H' recibe "err abortado".  Sirve para el botón PARO de la tableta.
  * Un candado evita que dos hilos mezclen comandos.
"""
import time
import threading
import numpy as np


class ErrorEnlace(RuntimeError):
    pass


def listar_puertos():
    """-> lista de dict(dispositivo, descripcion, vid_pid) de los puertos serie del sistema."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    out = []
    for q in sorted(list_ports.comports(), key=lambda q: q.device):
        vp = f"{q.vid:04x}:{q.pid:04x}" if q.vid is not None and q.pid is not None else ""
        out.append(dict(dispositivo=q.device, descripcion=q.description or "", vid_pid=vp))
    return out


def puerto_auto():
    """Busca la placa STM32: primero el nombre fijo de la regla udev, luego el VID de ST (0483), luego /dev/ttyACM*, luego /dev/ttyUSB*."""
    import glob
    import os
    for c in ("/dev/delta_stm32",):
        if os.path.exists(c): return c
    ps = listar_puertos()
    for q in ps:                                         # VID de STMicroelectronics = 0483
        if q["vid_pid"].startswith("0483:"): return q["dispositivo"]
    for patron in ("/dev/ttyACM*", "/dev/ttyUSB*"):                    # NO se devuelve cualquier puerto (ttyS0 / ttyAMA* son UART de la propia Raspberry)
        g = sorted(glob.glob(patron))
        if g: return g[0]
    return None


class EnlaceSerie:
    def __init__(self, puerto, baud=115200, al_evento=None, espera_inicio=2.0):
        try:
            import serial
        except ImportError:
            raise ErrorEnlace("Falta pyserial.  En la Raspberry Pi:  sudo apt install python3-serial   (o  pip install pyserial)")
        self._serial = serial
        self.puerto = puerto; self.al_evento = al_evento; self._cand = threading.Lock(); self.banner = ""; self.en_homing = False
        try:
            self.s = serial.Serial(puerto, baud, timeout=0.3, write_timeout=1.0)
        except serial.SerialException as e:
            raise ErrorEnlace(f"No se pudo abrir el puerto '{puerto}': {e}.  Revisa el cable USB y que tu usuario esté en el grupo "
                              "dialout (sudo usermod -aG dialout $USER y vuelve a iniciar sesión).")
        time.sleep(espera_inicio)                         # al abrir (DTR sube) el firmware se reinicia por software y saluda
        t0 = time.time()
        while time.time() - t0 < 2.0:
            l = self._leer()
            if l.startswith("listo"): self.banner = l; break
        try: self.s.reset_input_buffer()
        except Exception: pass

    def _leer(self):
        try:
            return self.s.readline().decode(errors="ignore").strip()
        except (self._serial.SerialException, OSError) as e:
            raise ErrorEnlace(f"se perdió el puerto serie: {e}")

    def io(self, linea, timeout=1.0):
        with self._cand:
            try:
                self.s.reset_input_buffer()                  # lo que haya llegado sin pedirlo (sondeo de ModemManager, respuestas tardías) se descarta
                self.s.write((linea + "\n").encode())
            except Exception as e:                           # SerialException, OSError y termios.error (que NO hereda de OSError): puerto muerto (USB caído / placa reiniciada)
                raise ErrorEnlace(f"no se pudo escribir '{linea}': {e}")
            t0 = time.time()
            while time.time() - t0 < timeout:
                l = self._leer()
                if not l or l.startswith("listo"): continue
                if l.startswith("#"):
                    if self.al_evento: self.al_evento(l[1:].strip())
                    t0 = time.time(); continue             # progreso / eventos: el reloj de espera se reinicia
                return l
        raise TimeoutError(f"El STM32 no respondió a '{linea}'")

    def abortar_homing(self):
        """Escribe 'S' sin salto de línea: el firmware la lee durante el homing y lo aborta (responde 'err abortado')."""
        try:
            self.s.write(b"S"); self.s.flush()
        except Exception:
            pass

    def limpiar(self):
        """Tras un aborto: manda un salto de línea (cierra cualquier resto de línea) y descarta lo pendiente."""
        with self._cand:
            try:
                self.s.write(b"\n"); time.sleep(0.15); self.s.reset_input_buffer()
            except Exception:
                pass

    def esperar(self, dt): time.sleep(dt)

    def cerrar(self):
        try: self.s.close()
        except Exception: pass


class EnlaceEmulado:
    """El Arduino/STM32 EMULADO de delta_fisico (para probar todo sin hardware) con el mismo contrato que EnlaceSerie.
    tiempo_real=True: el reloj del emulador sigue al reloj de pared (para ver el robot moverse en la tableta con --puerto sim).
    tiempo_real=False: reloj virtual, solo avanza en esperar() (pruebas rápidas y deterministas)."""
    def __init__(self, tiempo_real=True, al_evento=None, **fisica):
        from emu_fw4 import Stm32Emulado
        self._emu = Stm32Emulado(tiempo_real=False, **fisica)           # fisica: z_dist, slip, holgura, ruido, esign, cpp_real, ... (ver emu_fw4.py)
        self.tiempo_real = tiempo_real; self._t = time.time()
        self.puerto = "sim"; self.al_evento = al_evento; self.banner = self._emu.banner; self.en_homing = False

    def _sync(self):
        if self.tiempo_real:
            t = time.time(); dt = t - self._t; self._t = t
            if dt > 0: self._emu._avanzar(min(dt, 0.5))

    def io(self, linea, timeout=1.0):
        self._sync()
        r = self._emu.io(linea, timeout)
        for t in self._emu.sacar_eventos():                              # los "# ..." que mandaria el firmware (progreso del homing, paro por seguimiento)
            if self.al_evento: self.al_evento(t)
        return r

    def esperar(self, dt):
        if self.tiempo_real: time.sleep(dt); self._sync()
        else: self._emu._avanzar(dt)

    def abortar_homing(self): pass
    def limpiar(self): pass
    def cerrar(self): pass
    def __getattr__(self, k): return getattr(self._emu, k)         # pos, vacios, ... para las pruebas


def abrir_enlace(puerto, al_evento=None, tiempo_real=True, baud=115200, **fisica):
    if str(puerto).lower() == "sim":
        return EnlaceEmulado(tiempo_real=tiempo_real, al_evento=al_evento, **fisica)
    return EnlaceSerie(puerto, baud, al_evento)
