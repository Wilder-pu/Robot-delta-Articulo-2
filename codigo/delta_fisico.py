"""Control del robot Delta REAL (3 x NEMA23 + Arduino + drivers STEP/DIR + 3 finales de carrera).

Este módulo NO sabe de cinemática: recibe ángulos de motor `theta_mj` (rad, relativos a la
POSE DE REFERENCIA = pose de ensamblaje del CAD) y se encarga de:
  * hacer el HOMING contra los finales de carrera (ese es el cero; ya no depende de dónde estén los brazos),
  * convertir ángulos a pasos (pasos/rev, microstepping, reducción, signo por motor),
  * limitar velocidad y aceleración articular (para que el motor no pierda pasos),
  * enviar segmentos "ve a X pasos en N ms" al Arduino y respetar su cola,
  * fijar los límites suaves (calculados del espacio de trabajo),
  * habilitar / deshabilitar los drivers (pin ENA del DM556: habilitar() ) y manejar la VENTOSA de pick & place:
    set_bomba(bool) y set_valvula(bool, ms) (bomba de vacío + electroválvula normalmente cerrada).

Convenio: los finales de carrera están en el tope SUPERIOR de los brazos (la pose de ensamblaje). Con DIR=HIGH
los brazos SUBEN hacia el final (pasos +); al bajar los pasos son NEGATIVOS, por eso el signo por defecto es -1.

Herramientas de línea de comandos (úsalas ANTES del primer dibujo):
  python delta_fisico.py --puertos                       # lista los puertos serie (Linux: /dev/ttyACM0, Windows: COM3)
  python delta_fisico.py --puerto COM3 --sensores        # lee los 3 finales de carrera (prueba de cableado)
  python delta_fisico.py --puerto COM3 --home            # solo hace el homing
  python delta_fisico.py --puerto COM3 --probar          # homing + mueve cada motor +8 deg (debe BAJAR) y regresa
  python delta_fisico.py --puerto sim --probar           # lo mismo con un Arduino EMULADO (sin hardware)
  python delta_fisico.py --puerto COM3 --ena             # prueba del pin ENA de los DM556 (motores duros / libres); NO mueve el robot
  python delta_fisico.py --puerto COM3 --ventosa         # prueba de la bomba y la electroválvula de la ventosa; NO mueve el robot
opciones: --pasos-rev 25000 (o robot_config.json) --reduccion 1 --signo -1 -1 -1 --home-deg 0 --vmax 90 --amax 400
"""
import sys, time, math
import numpy as np


# ------------------------------------------------------------------ configuración
# Pulsos por vuelta que ofrece el DM556 con sus DIP switches SW5-SW8 (el microstepping se cambia SOLO en el driver; el código
# necesita saber qué pusiste). Valores de pulsos/vuelta de la tabla del driver.
PASOS_REV_PREDETERMINADOS = 25000
PASOS_DM556 = (200, 400, 800, 1600, 3200, 6400, 12800, 25600, 1000, 2000, 4000, 5000, 8000, 10000, 20000, 25000)


def robot_defaults(ruta=None):
    """Lee robot_config.json (junto a este archivo) con TU configuración de hardware: pasos_rev, reduccion, signo, home_deg, vmax, amax.
    Las opciones de la línea de comandos (--pasos-rev, --micropaso ...) mandan sobre el archivo."""
    import json, os
    ruta = ruta or os.path.join(os.path.dirname(os.path.abspath(__file__)), "robot_config.json")
    try:
        with open(ruta, encoding="utf-8") as f:
            return {k: v for k, v in json.load(f).items() if not k.startswith("_")}
    except FileNotFoundError:
        return {}
    except Exception as e:
        print(f"AVISO: no pude leer {ruta}: {e}"); return {}


def pasos_rev_de(micropaso=None, pasos_rev=None, defaults=None):
    """--micropaso N (1, 2, 4, 8, 16 ...) => 200*N;  --pasos-rev P => P;  si no, robot_config.json;  si no, 25000."""
    d = defaults if defaults is not None else robot_defaults()
    if pasos_rev: return int(pasos_rev)
    if micropaso: return int(round(200 * float(micropaso)))
    if d.get("micropaso"): return int(round(200 * float(d["micropaso"])))
    return int(d.get("pasos_rev", PASOS_REV_PREDETERMINADOS))


class Config:
    """Ajusta esto a TU hardware."""
    def __init__(self, pasos_rev=PASOS_REV_PREDETERMINADOS, reduccion=1.0, signo=(-1, -1, -1),
                 vmax_dps=90.0, amax_dps2=400.0, seg_ms=20, margen_deg=3.0,
                 home_deg=0.0, tope=True, enc_cpr=8000, enc_montaje="motor", enc_signo=(1, 1, 1)):
        self.enc_cpr = int(enc_cpr)                 # cuentas por vuelta del encoder (GHST58-6G2000BMP526: 2000 PPR x4 = 8000)
        self.enc_montaje = enc_montaje              # "motor": el encoder gira con el eje del motor;  "brazo": gira con el brazo (hay reduccion entre ambos)
        self.enc_signo = tuple(int(x) for x in enc_signo)      # +1/-1 por encoder: +1 si al dar pasos POSITIVOS las cuentas SUBEN (se calibra con la tableta)
        self.pasos_rev = pasos_rev      # pulsos/vuelta seleccionados en el driver
        if pasos_rev not in PASOS_DM556:
            print(f"AVISO: {pasos_rev} pasos/rev no es una opción del DM556 {PASOS_DM556}; ¿lo escribiste bien?")
        self.reduccion = reduccion      # relación de transmisión motor->brazo (1 = directo)
        self.signo = np.array(signo, float)  # +1/-1 por motor. Con el sensor ARRIBA y DIR=HIGH hacia el sensor => -1
        self.home_deg = np.broadcast_to(np.asarray(home_deg, float), (3,)).copy()   # theta_mj del brazo cuando el final se activa
        self.tope = tope                # True: el sensor es también el tope mecánico (no se sube más allá de él)
        self.vmax_dps = vmax_dps        # velocidad máx. articular [deg/s]
        self.amax_dps2 = amax_dps2      # aceleración máx. articular [deg/s^2]
        self.seg_ms = seg_ms            # duración de cada segmento enviado [ms]
        self.margen_deg = margen_deg    # margen sobre el rango del espacio de trabajo para los límites suaves

    @property
    def pasos_por_rad(self):
        return self.pasos_rev * self.reduccion / (2 * math.pi)

    @property
    def home_rad(self): return np.deg2rad(self.home_deg)

    @property
    def cpp(self):
        """Cuentas de encoder por PASO del motor: 8000 / 25000 = 0.32 con el encoder en el eje del motor; con el encoder en el brazo se divide ademas por la reduccion."""
        return self.enc_cpr / (self.pasos_rev * (self.reduccion if self.enc_montaje == "brazo" else 1.0))

    def a_cuentas(self, theta_mj):      # rad (rel. a la referencia) -> cuentas de encoder (float); 0 cuentas = posicion de homing
        return self.a_pasos(theta_mj) * self.cpp

    def de_cuentas(self, cuentas):      # cuentas -> rad
        return self.a_theta(np.asarray(cuentas, float) / self.cpp)

    def a_pasos(self, theta_mj):        # rad (relativo a la pose de referencia) -> pasos (float); 0 pasos = sensor
        return self.signo * (np.asarray(theta_mj, float) - self.home_rad) * self.pasos_por_rad

    def a_theta(self, pasos):           # pasos -> rad
        return self.signo * np.asarray(pasos, float) / self.pasos_por_rad + self.home_rad


class ErrorFirmware(RuntimeError):
    pass


# ------------------------------------------------------------------ transportes
class TransporteSerial:
    """Habla con el Arduino real por USB (pyserial)."""
    def __init__(self, puerto, baud=115200):
        try:
            import serial
        except ImportError:
            raise SystemExit("Falta la librería pyserial. Instálala en tu entorno con:\n    pip install pyserial\n"
                             "(y vuelve a ejecutar). Para probar sin Arduino usa  --puerto sim")
        try:
            self.s = serial.Serial(puerto, baud, timeout=0.3, write_timeout=1.0)
        except serial.SerialException as e:
            raise SystemExit(f"No se pudo abrir el puerto '{puerto}': {e}\n"
                             "  * Lista los puertos disponibles con:  python delta_fisico.py --puertos\n"
                             "  * En Linux el Arduino suele ser /dev/ttyACM0 o /dev/ttyUSB0 (no COMx).\n"
                             "  * Si dice 'Permission denied':  sudo usermod -aG dialout $USER  y vuelve a iniciar sesión.")
        time.sleep(2.0)                      # el Arduino se reinicia al abrir el puerto
        t0 = time.time(); self.banner = ""
        while time.time() - t0 < 2.0:        # espera "listo DELTA-FW ..."
            l = self.s.readline().decode(errors="ignore").strip()
            if l.startswith("listo"): self.banner = l; break
        self.s.reset_input_buffer()

    def io(self, linea, timeout=1.0):
        self.s.write((linea + "\n").encode())
        t0 = time.time()
        while time.time() - t0 < timeout:
            l = self.s.readline().decode(errors="ignore").strip()
            if not l or l.startswith("listo"): continue
            if l.startswith("#"): print("  [Arduino]", l[1:].strip()); t0 = time.time(); continue   # progreso / eventos
            return l
        raise TimeoutError(f"El Arduino no respondió a '{linea}'")

    def esperar(self, dt): time.sleep(dt)
    def cerrar(self): self.s.close()


class ArduinoEmulado:
    """Réplica en Python del firmware v3 (mismo protocolo y validaciones) con reloj virtual.
    Los segmentos se interpolan linealmente con fase continua entre segmentos (como la ISR de la v3) y los pasos
    ejecutados son round(fase). `tiempo_real=True` hace que esperar() duerma de verdad. `frac=1` imita el protocolo v2."""
    TICK_HZ, MAX_SPS, QN = 10000, 4000, 24

    def __init__(self, tiempo_real=False, frac=64, ena=True, ventosa=True, ena_arranque=False):
        self.frac = frac
        self.tiene_ena, self.tiene_vent = bool(ena), bool(ventosa)       # opciones del firmware emulado (USE_ENABLE_PIN / USE_VENTOSA)
        # ENA_ARRANQUE_HABILITADO del firmware: por defecto los drivers arrancan DESHABILITADOS hasta recibir "E 1". Sin pin ENA siempre están habilitados.
        self.ena_on = True if not self.tiene_ena else bool(ena_arranque)
        self.potencia = True                 # ¿están energizados los DM556? (solo para pruebas: sin potencia el motor no se mueve y el homing no llega al final)
        self.bomba_on = False; self.valv_on = False; self.valv_fin = None
        self.log_vac = []                    # (t_virtual, "ena"|"bomba"|"valv", 0|1): historial de la ventosa y de ENA para las pruebas
        self.pos = np.zeros(3, np.int64); self.pq = np.zeros(3)            # pasos ejecutados / fase continua [pasos]
        self.ultimo = np.zeros(3, np.int64)                                # último objetivo encolado [1/frac pasos]
        self.cola = []                       # [(delta(3,) [1/frac pasos], ms)]
        self.act = None                      # [delta, ms, transcurrido_ms]
        self.lo = np.zeros(3, np.int64); self.hi = np.zeros(3, np.int64); self.lim_ok = False
        self.homed = False; self.require_homing = True; self.vacios = 0; self.moviendo = False
        self.tiempo_real = tiempo_real
        self.banner = f"listo DELTA-FW {3 if frac > 1 else 2} (emulado)"
        self.log_pos = []                    # (t_virtual, pos) para análisis
        self.t = 0.0; self._pq0 = np.zeros(3)

    # --- avance del reloj virtual
    def esperar(self, dt):
        if self.tiempo_real: time.sleep(dt)
        self._avanzar(dt)

    def _vac(self, que, v): self.log_vac.append((self.t, que, int(v)))

    def _avanzar(self, dt):
        """Avanza el reloj virtual dt s (también lo llaman los enlaces emulados sin pasar por esperar()). Corta el avance en el instante en que la
        válvula temporizada (Y 1 <ms>) debe cerrarse."""
        if self.valv_fin is not None and self.t + dt >= self.valv_fin - 1e-12:
            d1 = max(0.0, self.valv_fin - self.t)
            if d1 > 0: self._avanzar_mov(d1)
            self.valv_on = False; self.log_vac.append((self.valv_fin, "valv", 0)); self.valv_fin = None
            dt -= d1
        if dt > 1e-12: self._avanzar_mov(dt)

    def _avanzar_mov(self, dt):
        while dt > 1e-12:
            if self.act is None:
                if not self.cola:
                    if self.moviendo: self.vacios += 1; self.moviendo = False
                    self.t += dt; return
                d, ms = self.cola.pop(0); self.act = [d, ms, 0.0]; self.moviendo = bool(np.any(d)); self._pq0 = self.pq.copy()
            d, ms, tr = self.act
            paso = min(dt, (ms - tr) / 1000.0)
            tr += paso * 1000.0; dt -= paso; self.t += paso
            ticks_tot = int(round(ms * self.TICK_HZ / 1000)); ticks_h = min(ticks_tot, int(round(tr * self.TICK_HZ / 1000)))
            self.pq = self._pq0 + d / self.frac * (ticks_h / ticks_tot)
            self.pos = np.floor(self.pq + 0.5).astype(np.int64)
            self.act = [d, ms, tr]
            self.log_pos.append((self.t, self.pos.copy()))
            if tr >= ms - 1e-9: self.act = None

    def _libres(self): return self.QN - 1 - len(self.cola)

    # --- protocolo (idéntico al firmware)
    def io(self, linea, timeout=1.0):
        c = linea.strip()
        try:
            if c == "V":
                return f"DELTA-FW 3 tick={self.TICK_HZ} maxsps={self.MAX_SPS} qn={self.QN} frac={self.frac} ena={int(self.tiene_ena)} vent={int(self.tiene_vent)}" \
                    if self.frac > 1 else f"DELTA-FW 2 tick={self.TICK_HZ} maxsps={self.MAX_SPS} qn={self.QN}"
            if c == "H":
                if self.act or self.cola: return "err ocupado"
                if not self.ena_on: return "err deshabilitado"
                if not self.potencia: return "err aproximacion_rapida"          # los motores no giran (DM556 sin energizar): nunca llega al final de carrera
                print("  [Arduino] (emulado) homing: aproximación rápida / retroceso / aproximación lenta ... completado")
                self.pos[:] = 0; self.pq[:] = 0; self.ultimo[:] = 0; self.lim_ok = False; self.homed = True
                self.vacios = 0; self.moviendo = False; return "ok"
            if c == "F": return "fc 1 1 1" if self.homed and not self.pos.any() else "fc 0 0 0"
            if c[0] == "L":
                v = list(map(int, c[1:].split())); assert len(v) == 6
                if any(v[2*i] > v[2*i+1] for i in range(3)): return "err limites"
                self.lo = np.array(v[0::2], np.int64); self.hi = np.array(v[1::2], np.int64); self.lim_ok = True; return "ok"
            if c[0] == "G":
                if not self.ena_on: return "err deshabilitado"
                if self.require_homing and not self.homed: return "err sinhoming"
                if not self.lim_ok: return "err sinlimites"
                v = list(map(int, c[1:].split())); assert len(v) == 4
                ms = v[3]
                if ms < 5 or ms > 2000: return "err tiempo"
                ticks = ms * self.TICK_HZ // 1000; obj = np.array(v[:3], np.int64); d = obj - self.ultimo
                for i in range(3):
                    if obj[i] < self.lo[i] * self.frac or obj[i] > self.hi[i] * self.frac: return "err limite"
                    if abs(d[i]) / self.frac > ticks or abs(d[i]) / self.frac * 1000 > self.MAX_SPS * ms: return "err vel"
                if self._libres() == 0: return "busy"
                self.cola.append((d, ms)); self.ultimo = obj; return f"ok {self._libres()}"
            if c[0] == "?":
                return (f"st {self.pos[0]} {self.pos[1]} {self.pos[2]} {self._libres()} {1 if self.act else 0} {1 if self.homed else 0} {self.vacios}"
                        f" {int(self.ena_on)} {int(self.bomba_on)} {int(self.valv_on)}")
            if c[0] == "S":
                self.cola.clear(); self.act = None; self.moviendo = False
                self.pq = self.pos.astype(float); self.ultimo = self.pos * self.frac; return "ok"
            if c[0] == "Z":
                if self.require_homing: return "err usa_H"
                if self.act or self.cola: return "err ocupado"
                self.pos[:] = 0; self.pq[:] = 0; self.ultimo[:] = 0; self.lim_ok = False; return "ok"
            if c[0] == "E":
                if not self.tiene_ena: return "err sin_pin_enable"
                v = int(c[1:].split()[0])
                if v and not self.ena_on: self.ena_on = True; self._vac("ena", 1)
                elif not v and self.ena_on:                      # sin par de sujeción: se vacía la cola y se pierde la referencia
                    self.cola.clear(); self.act = None; self.moviendo = False
                    self.pq = self.pos.astype(float); self.ultimo = self.pos * self.frac
                    self.homed = False; self.lim_ok = False; self.ena_on = False; self._vac("ena", 0)
                return "ok"
            if c[0] == "B":
                if not self.tiene_vent: return "err sin_ventosa"
                self.bomba_on = int(c[1:].split()[0]) != 0; self._vac("bomba", self.bomba_on); return "ok"
            if c[0] == "Y":
                if not self.tiene_vent: return "err sin_ventosa"
                a = c[1:].split(); v = int(a[0]); ms = int(a[1]) if len(a) > 1 else 0
                if v == 0:
                    self.valv_on = False; self.valv_fin = None; self._vac("valv", 0); return "ok"
                if len(a) > 1 and not 1 <= ms <= 10000: return "err tiempo"
                self.valv_on = True; self._vac("valv", 1); self.valv_fin = (self.t + ms / 1000.0) if len(a) > 1 else None
                return "ok"
            if c[0] == "R": return "ok"
        except (ValueError, AssertionError, IndexError):
            return "err sintaxis"
        return "err comando"

    def cerrar(self): pass


# ------------------------------------------------------------------ controlador de alto nivel
class Fisico:
    """Robot real (o emulado). Uso típico:
          f = Fisico(transporte, cfg); f.iniciar(lo_theta, hi_theta)
          theta_real = f.paso(theta_deseado, dt)     # cada 20 ms
    """
    def __init__(self, transporte, cfg: Config):
        self.tr, self.cfg = transporte, cfg
        self.libres = 0; self.pos = np.zeros(3); self.q = np.zeros(3); self.v = np.zeros(3); self.homed = False
        self.lo = self.hi = None; self.maxsps = 4000.0; self.qn = 24; self.activo = 0
        self.frac = 1; self.vacios = 0; self.fw = 2
        self.ena = True; self.bomba = False; self.valvula = False             # ENA de los drivers / bomba encendida / válvula energizada (= abierta)
        self.cap_ena = False; self.cap_vent = False                           # opciones que trae el firmware (se leen con V)
        self._caps_leidas = False; self.pasos_rev_fw = None
        self.mpc = None; self.busca_z = 0; self.W = 200; self.W_para = True  # pasos de búsqueda Z (0 = solo finales)
        # ---- encoders / lazo cerrado (firmware 4)
        self.cap_enc = self.cap_idx = self.cap_lazo = False; self.cpr = 8000; self.ref_libres = 7
        self.enc = np.zeros(3); self.paro_seg = False; self.lazo = False; self.rvacios = 0
        self.v_enc = np.zeros(3); self.err_lazo = np.zeros(3); self.u_lazo = np.zeros(3)      # de Q / C: velocidad medida [cuentas/s], error de seguimiento, orden de velocidad
        self.z_vistos = [False] * 3; self.z_rel = [0, 0, 0]                                       # de X: indice Z del ultimo homing
        self.cero_espera = 1.2; self.cero_tol = 8; self.cero_info = ""; self.cero_aviso = False          # re-cero de los encoders tras asentarse en los finales (s; 0 = no); tolerancia [cuentas]; texto y si es aviso

    # ---- comandos
    def _cmd(self, c, timeout=1.0):
        r = self.tr.io(c, timeout) if timeout != 1.0 else self.tr.io(c)
        if r.startswith("err"): raise ErrorFirmware(f"'{c}' -> {r}")
        return r

    def homing(self):
        """Busca los finales de carrera con la rutina del Arduino (rápido -> retroceso -> lento). Deja pos = 0.
        Con el firmware de la STM32 los drivers arrancan DESHABILITADOS (pin ENA): si es así, los habilita antes (E 1)."""
        if not self._caps_leidas: self.consultar_version()
        if self.pasos_rev_fw is not None and self.pasos_rev_fw != self.cfg.pasos_rev:
            raise ErrorFirmware(f"pasos/vuelta distintos: STM32 {self.pasos_rev_fw}, Raspberry {self.cfg.pasos_rev}")
        if self.pasos_rev_fw is None and self.cfg.pasos_rev == PASOS_REV_PREDETERMINADOS:
            raise ErrorFirmware(f"carga el firmware que anuncia spr={self.cfg.pasos_rev} antes del homing")
        if self.cap_ena:
            self.estado()
            if not self.ena:
                print("  habilitando los drivers (ENA) antes del homing ..."); self.habilitar(True)
        if self.cap_idx and self.busca_z is not None: self._cmd(f"J {int(self.busca_z)}")
        self._cmd("H", timeout=120.0)
        self.estado(); self.q = self.pos.copy(); self.v[:] = 0
        self.z_vistos = [False] * 3; self.z_rel = [0, 0, 0]
        if self.cap_idx and self.busca_z != 0: self.indices()
        if self.cap_enc: self._asentar_cero_enc()
        if self.mpc is not None: self.mpc.fijar_estado(self.cfg.a_theta(self.q))
        return self.homed

    def _asentar_cero_enc(self):
        """El firmware ya fija el cero de cada encoder en el final de carrera al terminar H. Pero justo en ese instante el rotor aun se esta asentando
        (y el DM556 baja la corriente ~1 s despues del ultimo pulso: el brazo puede ceder una fraccion de paso), asi que las cuentas aparecian en 0, -2, 0.
        Se espera `cero_espera` s con los brazos quietos en los finales y, si cada encoder esta a <= `cero_tol` cuentas, se vuelve a fijar el cero ahi (N).
        Si alguno esta mas lejos NO se toca (un desplazamiento por encima de la tolerancia no se absorbe en el cero) y se avisa."""
        self.cero_info = ""; self.cero_aviso = False
        if self.cero_espera <= 0: return
        self.esperar(self.cero_espera)
        lec = []
        for _ in range(5): lec.append(self.encoders()["c"]); self.esperar(0.01)
        c = np.median(np.array(lec), axis=0); c_int = [int(round(x)) for x in c]
        if np.max(np.abs(c)) > self.cero_tol:
            self.cero_aviso = True
            self.cero_info = (f"AVISO: tras el homing los encoders estan a {c_int} cuentas del final de carrera (> {self.cero_tol}): NO se re-fija el cero. "
                              "Un brazo cede o un encoder se movio: revisa la corriente en reposo del DM556 (SW4), el acoplamiento y el cableado.")
            return
        self.poner_cero_enc(); self.estado()
        self.cero_info = f"Cero de los encoders fijado en los finales de carrera (cuentas justo antes: {c_int})."

    def sensores(self):
        p = self._cmd("F").split()
        return [int(x) for x in p[1:4]]

    def consultar_version(self):
        """Lee V: versión, velocidad máxima, cola, fracción de paso y las opciones del firmware (ENA y ventosa). Devuelve la línea."""
        linea = self._cmd("V"); info = linea.split()
        self.frac = 1; self.fw = int(info[1]) if len(info) > 1 and info[1].isdigit() else 2
        self.cap_ena = self.cap_vent = self.cap_enc = self.cap_idx = self.cap_lazo = False; self._caps_leidas = True
        self.pasos_rev_fw = None
        for kv in info:
            if kv.startswith("spr="): self.pasos_rev_fw = int(kv[4:])
            if kv.startswith("maxsps="): self.maxsps = float(kv[7:])
            if kv.startswith("qn="): self.qn = int(kv[3:])
            if kv.startswith("frac="): self.frac = int(kv[5:])
            if kv == "ena=1": self.cap_ena = True
            if kv == "vent=1": self.cap_vent = True
            if kv == "enc=1": self.cap_enc = True
            if kv.startswith("cpr="): self.cpr = int(kv[4:])
            if kv == "idx=1": self.cap_idx = True
            if kv == "lazo=1": self.cap_lazo = True
        return linea

    def iniciar(self, lo_theta, hi_theta):
        """Configura límites suaves (rad relativos a la pose de referencia) y deja q = 0."""
        self.consultar_version()
        c = self.cfg; sps_deg = c.pasos_por_rad * math.pi / 180
        tope_dps = 0.8 * self.maxsps / sps_deg          # velocidad articular máxima que admite el firmware (MAX_SPS pasos/s)
        print(f"  microstepping: {c.pasos_rev} pasos/rev ({c.pasos_rev/200:g} micropasos) x reducción {c.reduccion:g} -> {sps_deg:.2f} pasos/grado "
              f"(resolución {1/sps_deg:.4f} grados); techo del firmware {self.maxsps:.0f} pasos/s, "
              f"límite de la Pi con margen {tope_dps:.2f} grados/s por articulación")
        if tope_dps < c.vmax_dps:
            print(f"  AVISO: con {c.pasos_rev} pasos/rev el límite del Arduino ({tope_dps:.0f} grados/s) es MENOR que --vmax {c.vmax_dps:.0f}: "
                  "el robot irá más despacio de lo pedido. Para ir más rápido baja el microstepping del DM556 (y --pasos-rev), o sube "
                  "MAX_SPS/TICK_HZ en el firmware.")
        if self.fw < 3:
            print("  AVISO: el Arduino tiene el firmware v2 (pasos enteros, fase reiniciada por segmento): el robot TEMBLARA a baja "
                  "velocidad. Carga delta_arduino.ino v3.")
        m = math.radians(self.cfg.margen_deg)
        a = self.cfg.a_pasos(np.asarray(lo_theta) - m); b = self.cfg.a_pasos(np.asarray(hi_theta) + m)
        lo, hi = np.minimum(a, b), np.maximum(a, b)           # el signo puede invertir el orden
        lo = np.floor(np.minimum(lo, 0)).astype(int); hi = np.ceil(np.maximum(hi, 0)).astype(int)   # el cero siempre dentro
        if self.cfg.tope:      # el sensor es el tope: nunca ir más allá de él (acercarse al final = pasos POSITIVOS)
            hi = np.minimum(hi, 0)
            if (self.cfg.signo > 0).any():
                raise ValueError("Con el sensor como tope superior, bajar los brazos debe dar pasos NEGATIVOS, así que el signo de "
                                 f"cada motor debe ser -1 (tienes {self.cfg.signo.astype(int)}). Usa --signo -1 -1 -1; si algún motor "
                                 "se mueve al revés en --probar, revisa el cableado de su DIR en lugar de cambiar el signo.")
        self.lo, self.hi = lo, hi
        self._cmd("L " + " ".join(f"{lo[i]} {hi[i]}" for i in range(3)) .replace("  ", " "))
        self.estado(); self.q = self.pos.copy(); self.v[:] = 0
        return lo, hi

    def cero(self):
        self._cmd("Z"); self.pos[:] = 0; self.q[:] = 0; self.v[:] = 0

    def estado(self):
        p = self.tr.io("?").split()
        if p[0] != "st": raise ErrorFirmware(f"respuesta inesperada a '?': {p}")
        self.pos = np.array(p[1:4], float); self.libres = int(p[4]); self.activo = int(p[5])
        self.homed = bool(int(p[6])) if len(p) > 6 else True
        self.vacios = int(p[7]) if len(p) > 7 else 0
        if len(p) > 10: self.ena = bool(int(p[8])); self.bomba = bool(int(p[9])); self.valvula = bool(int(p[10]))
        if len(p) > 16:
            self.enc = np.array(p[11:14], float); self.paro_seg = bool(int(p[14])); self.lazo = bool(int(p[15])); self.rvacios = int(p[16])
        return self.pos.copy()

    @property
    def ocupados(self): return (self.qn - 1) - self.libres

    def parar(self):
        self._cmd("S"); self.estado(); self.q = self.pos.copy(); self.v[:] = 0
        if self.mpc is not None: self.mpc.fijar_estado(self.cfg.a_theta(self.q))       # el formador del MPC parte de reposo donde se quedó

    # ---- ENA de los drivers y ventosa
    def habilitar(self, on=True):
        """on=True: los drivers sujetan (ENA activo). on=False: motores LIBRES (los brazos pueden caer) y se pierde la referencia: hay
        que repetir homing(). Lanza ErrorFirmware('err sin_pin_enable') si el firmware no trae ENA."""
        self._cmd("E 1" if on else "E 0")
        self.estado(); self.q = self.pos.copy(); self.v[:] = 0
        if self.mpc is not None: self.mpc.fijar_estado(self.cfg.a_theta(self.q))
        return self.ena

    def set_bomba(self, on):
        """Enciende / apaga la bomba de vacío (no toca la válvula)."""
        self._cmd("B 1" if on else "B 0"); self.bomba = bool(on); return self.bomba

    def set_valvula(self, on, ms=0):
        """Electroválvula normalmente cerrada: on=True la ENERGIZA (abre); con ms > 0 el firmware la cierra solo pasado ese tiempo."""
        self._cmd(f"Y 1 {int(ms)}" if on and ms and ms > 0 else ("Y 1" if on else "Y 0")); self.valvula = bool(on); return self.valvula

    def ventosa_segura(self):
        """Estado seguro: bomba apagada y válvula cerrada (la pieza no cae de golpe: el vacío se pierde despacio)."""
        self.set_bomba(False); self.set_valvula(False)

    def esperar(self, dt): self.tr.esperar(dt)

    # ---- encoders, indice Z y lazo cerrado en cascada (firmware 4)
    def configurar_encoders(self, ventana=200, parar=True, busca_z=None, cero_espera=None, cero_tol=None):
        """Le dice al firmware cuantas cuentas hay por paso (K, con el signo de cada encoder), la ventana del error de seguimiento (W) y los pasos de busqueda del Z (J)."""
        c = self.cfg; self.W = int(ventana); self.W_para = bool(parar)
        self._cmd("K %d %d %d %d" % (int(round(c.cpp * 65536)), *c.enc_signo))
        self._cmd("W %d %d" % (self.W, 1 if self.W_para else 0))
        if busca_z is not None: self.busca_z = int(busca_z)
        if cero_espera is not None: self.cero_espera = float(cero_espera)
        if cero_tol is not None: self.cero_tol = int(cero_tol)
        if self.cap_idx and self.busca_z is not None: self._cmd(f"J {int(self.busca_z)}")

    def encoders(self):
        """Q: dict(c = cuentas, e = error de seguimiento, v = velocidad medida [cuentas/s], u = orden de velocidad [pasos/s])."""
        p = self._cmd("Q").split()
        if p[0] != "enc" or len(p) < 13: raise ErrorFirmware(f"respuesta inesperada a 'Q': {p}")
        x = np.array(p[1:13], float)
        self.enc = x[0:3].copy(); self.err_lazo = x[3:6].copy(); self.v_enc = x[6:9].copy(); self.u_lazo = x[9:12].copy()
        return dict(c=x[0:3].copy(), e=x[3:6].copy(), v=x[6:9].copy(), u=x[9:12].copy())

    def indices(self):
        """X: indice Z del ultimo homing. -> (vistos[3], cuenta relativa a la posicion de homing [3])."""
        p = self._cmd("X").split()
        if p[0] != "idx" or len(p) < 7: raise ErrorFirmware(f"respuesta inesperada a 'X': {p}")
        self.z_vistos = [bool(int(p[1 + 2 * i])) for i in range(3)]; self.z_rel = [int(p[2 + 2 * i]) for i in range(3)]
        return list(self.z_vistos), list(self.z_rel)

    def poner_cero_enc(self, cuentas=None):
        """N: las cuentas actuales pasan a valer `cuentas` (por defecto 0). Solo en lazo abierto."""
        self._cmd("N" if cuentas is None else "N %d %d %d" % tuple(int(round(x)) for x in cuentas))

    def lazo_cerrado(self, on=True):
        """M 1: cada articulacion sigue las referencias de la orden C con el PD de posicion + PI de velocidad de la STM32 (a 1 kHz, con el encoder). M 0: lazo abierto."""
        self._cmd("M 1" if on else "M 0"); self.estado()
        if on: self.q = self.pos.copy(); self.v[:] = 0
        return self.lazo

    def ganancias(self, g=None):
        """Lee (g=None) o escribe las ganancias del lazo: dict(kpp, kdp, kpv, kiv, alfa, beta, slew, vmax)."""
        claves = ("kpp", "kdp", "kpv", "kiv", "alfa", "beta", "slew", "vmax")
        if g is None:
            p = self._cmd("T").split()
            if p[0] != "tun" or len(p) < 9: raise ErrorFirmware(f"respuesta inesperada a 'T': {p}")
            return dict(zip(claves, (float(x) for x in p[1:9])))
        act = self.ganancias(); act.update({k: float(v) for k, v in g.items() if k in claves})
        self._cmd("T " + " ".join(f"{act[k]:.6g}" for k in claves)); return act

    def enviar_ref(self, cuentas, vel_cps, ms):
        """C: un segmento de referencia del lazo cerrado: posicion FINAL [cuentas] y velocidad FINAL [cuentas/s] de cada articulacion al cabo de `ms` ms
        (el firmware interpola con un polinomio cubico entre el final del segmento anterior y este).  -> (libres, cuentas, velocidad medida [cuentas/s])."""
        p = np.rint(np.asarray(cuentas, float) * 16.0).astype(np.int64); v = np.rint(np.asarray(vel_cps, float)).astype(np.int64)
        orden = "C %d %d %d %d %d %d %d" % (*p, *v, int(ms))
        for _ in range(50):
            r = self.tr.io(orden)
            if r.startswith("busy"): self.tr.esperar(0.004); continue
            if r.startswith("err"): raise ErrorFirmware(f"'C' -> {r}")
            x = r.split(); self.ref_libres = int(x[1]); self.enc = np.array(x[2:5], float); self.v_enc = np.array(x[5:8], float)
            return self.ref_libres, self.enc.copy(), self.v_enc.copy()
        raise ErrorFirmware("la cola de referencias de la STM32 no se libera")

    @property
    def ref_pendientes(self): return 7 - self.ref_libres

    def mover_pasos(self, objetivo, ms):
        obj = np.rint(np.asarray(objetivo, float) * self.frac).astype(np.int64)      # el firmware v3 recibe 1/frac de paso
        for _ in range(50):
            r = self._cmd("G %d %d %d %d" % (obj[0], obj[1], obj[2], ms))
            if r.startswith("ok"): self.libres = int(r.split()[1]); return
            self.tr.esperar(0.005)                               # "busy": reintenta
        raise ErrorFirmware("la cola del Arduino no se libera")

    # ---- MPC (control predictivo basado en modelo)
    def usar_mpc(self, N=25, jmax_dps3=5000.0, **pesos):
        """Activa el MPC como generador de trayectoria con anticipación. Llamar DESPUÉS de homing() e iniciar().
        El MPC ve la referencia de los próximos N*seg_ms ms, la suaviza respetando velocidad / aceleración / JERK articular
        (los de Config) y manda al Arduino posiciones con fracciones de paso: es lo que elimina los tirones del limitador."""
        import mpc_delta as M
        c = self.cfg
        vmax = min(c.vmax_dps * math.pi / 180, 0.8 * self.maxsps / c.pasos_por_rad)       # rad/s (el firmware limita a MAX_SPS)
        self.mpc = M.MPC(dt=c.seg_ms / 1000.0, N=N, vmax=vmax, amax=math.radians(c.amax_dps2), jmax=math.radians(jmax_dps3),
                         planta=None, **pesos)
        self.mpc.fijar_estado(c.a_theta(self.q))
        return self.mpc

    def paso_mpc(self, ref_theta, W, dt, aceleracion_lateral=None):
        """ref_theta (N,3): ángulos de motor deseados (rad, rel. a la referencia) para los próximos N periodos (el primero es el
        del final de ESTE periodo). W (N,3,3): peso de tarea (mpc_delta.pesos_tarea). Envía 1 segmento de dt s y devuelve el
        ángulo (rad) que tendrá el robot al terminarlo."""
        c = self.cfg
        zc, _ = self.mpc.resolver(np.zeros(3), ref_theta, W, aceleracion_lateral=aceleracion_lateral)
        q_des = np.asarray(c.a_pasos(zc[:, 0]), float)
        tope = 0.95 * self.maxsps * dt                                      # el firmware rechaza más de MAX_SPS
        q_nuevo = np.clip(self.q + np.clip(q_des - self.q, -tope, tope), self.lo, self.hi)
        if np.any(np.abs(q_nuevo - q_des) > 1e-9):                          # se recortó por límites: el formador debe saberlo
            self.mpc.zc[:, 0] = c.a_theta(q_nuevo); self.mpc.zc[:, 1:] = 0.0
        self.v = (q_nuevo - self.q) / dt; self.q = q_nuevo
        self.mover_pasos(self.q, int(round(dt * 1000)))
        return c.a_theta(np.rint(self.q * self.frac) / self.frac)

    def mpc_en_reposo(self):
        z = self.mpc.zc
        return bool(np.all(np.abs(z[:, 1]) < 2e-3) and np.all(np.abs(z[:, 2]) < 0.05))

    # ---- limitador articular + envío
    def paso(self, theta_des, dt):
        """Sigue theta_des (rad rel. a la referencia) respetando vmax/amax y límites. Envía 1 segmento
        de `dt` s y devuelve el ángulo (rad) que el robot tendrá al terminarlo."""
        c = self.cfg
        vmax = min(c.vmax_dps * math.pi / 180 * c.pasos_por_rad, 0.8 * self.maxsps)     # pasos/s
        amax = c.amax_dps2 * math.pi / 180 * c.pasos_por_rad                              # pasos/s^2
        q_des = np.clip(c.a_pasos(theta_des), self.lo, self.hi)
        e = q_des - self.q
        v_des = np.sign(e) * np.minimum.reduce([np.full(3, vmax), np.sqrt(2 * amax * np.abs(e)), np.abs(e) / dt])
        self.v = self.v + np.clip(v_des - self.v, -amax * dt, amax * dt)
        self.q = np.clip(self.q + self.v * dt, self.lo, self.hi)
        self.mover_pasos(self.q, int(round(dt * 1000)))
        return c.a_theta(np.rint(self.q * self.frac) / self.frac)


# ------------------------------------------------------------------ utilidades de consola
def abrir(puerto, baud=115200, tiempo_real=True, pasos_rev=PASOS_REV_PREDETERMINADOS):
    if str(puerto).lower() == "sim":
        from emu_fw4 import Stm32Emulado
        return Stm32Emulado(tiempo_real=tiempo_real, pasos_rev=pasos_rev)
    return TransporteSerial(puerto, baud)


def _args(argv):
    g = lambda k, d, t=float: t(argv[argv.index(k) + 1]) if k in argv else d
    D = robot_defaults()
    cfg = Config(pasos_rev=pasos_rev_de(g("--micropaso", None), g("--pasos-rev", None, int), D), reduccion=g("--reduccion", D.get("reduccion", 1.0)),
                 signo=tuple(int(x) for x in argv[argv.index("--signo") + 1:argv.index("--signo") + 4]) if "--signo" in argv else (-1, -1, -1),
                 vmax_dps=g("--vmax", D.get("vmax", 90.0)), amax_dps2=g("--amax", D.get("amax", 400.0)), home_deg=g("--home-deg", D.get("home_deg", 0.0)),
                 tope="--sin-tope" not in argv)
    return cfg, g("--puerto", "sim", str), g("--baud", 115200, int)


def probar_ena(f):
    """Verifica la polaridad del pin ENA: con el motor ENERGIZADO, «habilitar» debe dejar el eje DURO y «deshabilitar» LIBRE."""
    print("\nPRUEBA DE ENA (no mueve el robot).  Sujeta el brazo con la mano o quita los brazos del motor: al deshabilitar caerá.")
    info = f.consultar_version()
    print("  firmware:", info)
    if not f.cap_ena: raise SystemExit("Este firmware no trae el pin ENA (USE_ENABLE_PIN 0 o firmware antiguo).")
    input("  Drivers CON potencia. Enter para HABILITAR (el eje de los 3 motores debe quedar DURO)... ")
    f.habilitar(True); print("  estado:", "habilitados" if f.ena else "?")
    input("  Intenta girar cada eje con la mano: ¿están duros? Enter para DESHABILITAR (deben quedar LIBRES)... ")
    f.habilitar(False); print("  estado:", "deshabilitados" if not f.ena else "?")
    input("  ¿Giran libremente? Enter para volver a HABILITAR... ")
    f.habilitar(True)
    print("  Si «habilitar» los dejó LIBRES y «deshabilitar» DUROS, la polaridad está invertida: cambia EN_ACTIVO en el firmware (ver LEEME_STM32F4VE.md).")
    print("  Recuerda: tras deshabilitar se pierde la referencia; repite el homing antes de mover.")


def probar_ventosa(f):
    """Prueba de la bomba y de la electroválvula por separado (no mueve el robot)."""
    print("\nPRUEBA DE LA VENTOSA (no mueve el robot).")
    info = f.consultar_version()
    print("  firmware:", info)
    if not f.cap_vent: raise SystemExit("Este firmware no trae la ventosa (USE_VENTOSA 0 o firmware antiguo).")
    f.ventosa_segura(); print("  estado seguro: bomba apagada, válvula cerrada.")
    input("  Enter para ENCENDER la BOMBA (debe sonar; con el dedo en la boquilla debe chupar)... ")
    f.set_bomba(True); input("  Bomba encendida. Enter para APAGARLA... "); f.set_bomba(False)
    input("  Enter para ABRIR la VÁLVULA 2 s (debe oírse el clic; con la bomba apagada deja pasar el aire)... ")
    f.set_valvula(True, 2000); f.esperar(2.3); f.estado()
    print("  válvula tras 2.3 s:", "SIGUE ABIERTA (mal)" if f.valvula else "cerrada sola (bien)")
    input("  Enter para la prueba completa TOMAR (bomba ON, válvula cerrada) durante 3 s... ")
    f.set_valvula(False); f.set_bomba(True); f.esperar(3.0)
    input("  Enter para SOLTAR (bomba OFF y válvula abierta 0.5 s)... ")
    f.set_bomba(False); f.set_valvula(True, 500); f.esperar(0.8); f.estado()
    f.ventosa_segura(); print("  listo. Si algo funcionó al revés, cambia BOMBA_ACTIVO / VALVULA_ACTIVO en el firmware (ver LEEME_STM32F4VE.md).")


def probar(f, grados=8.0):
    """Homing y luego mueve cada motor +grados desde el sensor (el brazo debe BAJAR) y regresa."""
    print("\nPRUEBA: primero el HOMING (los brazos suben hasta los finales de carrera).")
    input("  Zona despejada y mano cerca del interruptor de la fuente. Enter para continuar... ")
    f.homing()
    print(f"  homing OK, pasos = {f.pos.astype(int)}")
    print(f"\nAhora cada brazo debe BAJAR {grados:.0f} deg y volver. Si alguno SUBE, tus finales de carrera NO están "
          "en el tope superior (o el homing se acercó al lado contrario): detente y revisa antes de seguir. Si no se mueve, revisa "
          "--pasos-rev y la corriente del driver.")
    big = np.deg2rad(60.0)
    f.iniciar([0.0] * 3, [big] * 3)
    for i in range(3):
        input(f"  Enter para mover el MOTOR {i+1} (+{grados:.0f} deg)... ")
        obj = np.zeros(3); obj[i] = math.radians(grados)
        for k in range(1, 101): f.paso(obj * min(1.0, k / 60), 0.02); f.esperar(0.02)
        f.esperar(0.5); p = f.estado().astype(int); print(f"    pasos ejecutados: {p}")
        if p[i] >= 0: print("    !! pasos POSITIVOS: el motor se movió HACIA el sensor. Revisa dónde están los finales de carrera.")
        input("  Enter para regresar... ")
        for k in range(1, 101): f.paso(np.zeros(3), 0.02); f.esperar(0.02)
        f.esperar(0.5); print(f"    pasos ejecutados: {f.estado().astype(int)}")
    print("Prueba terminada.")


if __name__ == "__main__":
    if "--puertos" in sys.argv:
        try:
            from serial.tools import list_ports
        except ImportError:
            raise SystemExit("Falta pyserial:  pip install pyserial")
        pp = list(list_ports.comports())
        print("Puertos serie encontrados:" if pp else "No se encontró ningún puerto serie (¿Arduino conectado por USB?)")
        for p in pp: print(f"  {p.device:18s} {p.description}")
        raise SystemExit(0)
    cfg, puerto, baud = _args(sys.argv)
    tr = abrir(puerto, baud, pasos_rev=cfg.pasos_rev); f = Fisico(tr, cfg)
    print("Arduino:", getattr(tr, "banner", "") or "(sin banner)")
    if "--probar" in sys.argv: probar(f)
    elif "--ena" in sys.argv: probar_ena(f)
    elif "--ventosa" in sys.argv: probar_ventosa(f)
    elif "--home" in sys.argv:
        input("Los brazos subirán hasta los finales de carrera. Enter para continuar... "); f.homing(); print("homing OK")
    elif "--sensores" in sys.argv:
        print("Presiona cada final con la mano (1 = presionado). Ctrl+C para salir.")
        try:
            while True: print("\r finales:", f.sensores(), end="", flush=True); time.sleep(0.2)
        except KeyboardInterrupt: print()
    else: print(__doc__)
