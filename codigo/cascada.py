"""Control en CASCADA del efector:  MPC cartesiano (maestro)  ->  referencias de posicion y velocidad de cada articulacion  ->  lazos PD/PI de la STM32 (esclavos).

Cada periodo (20 ms) `Cascada.paso()`:
   1. lee las cuentas de los encoders (vienen en la respuesta de la orden C anterior) -> angulos -> cinematica directa -> c_enc = donde estan los brazos [m]
   2. toma la aceleracion de la IMU (promedio del periodo, marco del robot)
   3. el ESTIMADOR (Kalman) da posicion y velocidad REALES del efector (flexion incluida)
   4. el MPC resuelve (posicion/velocidad/aceleracion de referencia del efector en el horizonte) -> consigna c(k+1), c'(k+1)
   5. cinematica inversa + jacobiano -> posicion [cuentas] y velocidad [cuentas/s] de cada articulacion -> orden  C  a la STM32 (20 ms)
La STM32 interpola esos segmentos con un polinomio cubico y cierra, a 1 kHz y con el encoder, un PD de posicion y un PI de velocidad por motor.

Sensores: la misma lectura (encoders + IMU) se usa en los tres controles (cascada, MPC articular, limitador) para comparar con las mismas metricas.
"""
import os
import csv
import json
import time
import math
import numpy as np
import mpc_efector as ME
import estimador as EST
import trayectorias as TR


class Sensores:
    """Encoders -> posicion cartesiana (FK) e IMU (promedio del periodo). Funciona con cualquier control."""
    def __init__(self, cfg, ds, imu=None):
        self.cfg, self.ds, self.imu = cfg, ds, imu
        self.P = None; self.a = None; self.t_ult = time.time(); self.n_fk_mal = 0

    def fk(self, cuentas):
        th = self.cfg.de_cuentas(cuentas); P = self.ds.fk_mj(th)
        if P is None or not np.all(np.isfinite(P)): self.n_fk_mal += 1; return self.P
        return np.asarray(P, float)

    def leer(self, cuentas, dt):
        """-> (P_enc [m] | None, a_imu [m/s^2] | None)."""
        self.P = self.fk(cuentas)
        imu = self.imu
        if imu is None: self.a = None
        elif getattr(imu, "simulada", False):
            if self.P is not None: imu.alimentar(self.P, dt)
            self.a = imu.promedio_desde()
        else:
            a = imu.promedio_desde(self.t_ult); self.a = a if (a is not None and imu.ok) else None
        self.t_ult = time.time()
        return self.P, self.a


class Cascada:
    PARAMS = dict(N=25, fn_hz=6.0, zeta=0.15, retardo=3, tau_i=0.0, wp=1.0, wv=2.0, wa=0.3, wj=1e-3, wc=1e-4, wN=4.0, vmax=400.0, amax=3000.0, jmax=60000.0,
                  sigma_a=0.10, q_a=2.0, retardo_imu=0, usar_imu=True, cola=3, k_perp=1.0)

    def __init__(self, cfg, ds, LIM, lim, sensores, dt=0.02, params=None, reloj=time.time):
        self.cfg, self.ds, self.LIM, self.lim, self.sen, self.dt = cfg, ds, LIM, lim, sensores, dt
        self.reloj = reloj; self.t_env = 0.0; self.pend = 0.0; self.t_sig = None; self.pend_m = None; self.n_quieto = 99
        self.par = dict(self.PARAMS); self.par.update({k: v for k, v in (params or {}).items() if k in self.PARAMS})
        self.activo = False; self.alarma = ""; self.c_seg = None; self.ult = {}; self.vlim = 2500.0; self.n_gob = 0   # vlim: velocidad maxima de cada motor en el lazo de la STM32 [cuentas/s]
        self._construir()

    def _construir(self):
        p = self.par
        self.mpc = ME.MPCEfector(dt=self.dt, N=int(p["N"]), fn_hz=p["fn_hz"], zeta=p["zeta"], retardo=int(p["retardo"]), tau_i=p["tau_i"], vmax=p["vmax"], amax=p["amax"], jmax=p["jmax"],
                                 wp=p["wp"], wv=p["wv"], wa=p["wa"], wj=p["wj"], wc=p["wc"], wN=p["wN"], k_perp=p["k_perp"])
        self.est = EST.EstimadorEfector(dt=self.dt, fn_hz=p["fn_hz"], zeta=p["zeta"], sigma_a=p["sigma_a"], q_a=p["q_a"], retardo_imu=int(p["retardo_imu"]))

    def configurar(self, **kw):
        """Cambia parametros en caliente. Si cambia N, la flexibilidad o el retardo se reconstruye todo (se pierde el estado: hazlo con el robot quieto)."""
        rehacer = False
        for k, v in kw.items():
            if k not in self.PARAMS or v is None: continue
            nuevo = type(self.PARAMS[k])(v)
            if k in ("N", "fn_hz", "zeta", "retardo", "tau_i", "sigma_a") and nuevo != self.par[k]: rehacer = True
            self.par[k] = nuevo
        if rehacer:
            P = None if self.mpc is None else self.mpc.c.copy(); self._construir()
            if P is not None: self.reiniciar(P)
        else:
            self.mpc.actualizar_pesos(**{k: self.par[k] for k in ("wp", "wv", "wa", "wj", "wc", "wN", "vmax", "amax", "jmax")})
        return dict(self.par)

    # ---------------------------------------------------------------- arranque / parada
    def reiniciar(self, P_mm, p_mm=None):
        self.mpc.reiniciar(P_mm, p=p_mm); self.est.reiniciar(np.asarray(P_mm, float) * 1e-3); self.c_seg = np.asarray(P_mm, float).copy(); self.alarma = ""

    def fijar_vlim(self, hw, vmax):
        self.vlim = min(float(vmax), 0.98 * hw.maxsps * self.cfg.cpp)

    def arrancar(self, hw):
        """M 1 en la STM32 y el formador del MPC sincronizado con donde estan los brazos."""
        hw.estado()
        cu = hw.encoders()["c"]
        P = self.sen.fk(cu)
        if P is None: P = np.zeros(3)
        hw.lazo_cerrado(True)
        try: vmax = hw.ganancias()["vmax"]
        except Exception: vmax = self.vlim
        self.fijar_vlim(hw, vmax)
        self.reiniciar(P * 1e3); self.activo = True; self.pend = 0.0; self.t_env = self.reloj(); self.t_sig = None; self.pend_m = None; self.n_quieto = 99
        return P

    def pend_estimado(self):
        """Segmentos que aun quedan en la cola de la STM32 (se consume uno cada dt)."""
        return max(0.0, self.pend - (self.reloj() - self.t_env) / self.dt)

    def toca_enviar(self):
        """True si toca mandar el siguiente segmento. Los segmentos salen con un HORARIO PERIODICO (uno cada dt, con el reloj de este equipo): asi la cola de la STM32
        se mantiene en `cola` segmentos y el retardo del lazo es siempre el mismo (el MPC lo da por constante). Si la cola se vaciara por un retraso, se manda ya."""
        if self.t_sig is None: return True
        return self.reloj() >= self.t_sig - 1e-4 or self.pend_estimado() < 1.0

    def espera_s(self):
        """Cuanto falta para el siguiente envio [s] (acotado a 3 ms para que el hilo de control siga atento)."""
        if self.t_sig is None: return 0.0
        return float(min(0.003, max(0.0005, self.t_sig - self.reloj() - 0.0003)))

    def _horario(self, ahora):
        """Despues de mandar un segmento: fija la hora del siguiente y corrige la deriva entre el reloj de la Pi y el de la STM32 con la profundidad media de la cola."""
        dt = self.dt
        if self.t_sig is None or ahora - self.t_sig > 3 * dt: self.t_sig = ahora                 # primer envio, o hubo un parón largo: se reinicia el horario
        self.t_sig += dt
        self.pend_m = self.pend if self.pend_m is None else 0.9 * self.pend_m + 0.1 * self.pend
        if self.pend_m > self.par["cola"] + 0.75: self.t_sig += dt; self.pend_m -= 1.0           # cola demasiado llena: se salta un periodo
        elif self.pend_m < self.par["cola"] - 0.75: self.t_sig -= 0.5 * dt; self.pend_m += 0.5   # cola demasiado vacia: se adelanta medio periodo

    def parar(self, hw=None):
        self.activo = False

    def _quieto_ahora(self, tol_v=3.0, tol_a=100.0):
        m = self.mpc
        return bool(np.all(np.abs(m.cv) < tol_v) and np.all(np.abs(m.ca) < tol_a) and np.all(np.abs(m.pv) < 5.0))

    def en_reposo(self, hw=None):
        """El efector esta quieto: la consigna del MPC lleva `cola` + 1 periodos sin moverse (asi tambien los segmentos que quedaban en la cola de la STM32 son estaticos)."""
        return bool(self._quieto_ahora() and self.n_quieto > int(self.par["cola"]))

    # ---------------------------------------------------------------- conversion a articulaciones
    def _ik(self, P):
        t = self.ds.delta_ik(np.asarray(P, float), self.ds.p)
        return None if t is None else self.ds.theta_a_mj(t)

    def articulares(self, c_mm, cv_mm):
        """Consigna cartesiana (c [mm], c' [mm/s]) -> (cuentas[3], cuentas/s[3], theta_mj[3]) o None si no hay IK."""
        P = np.asarray(c_mm, float) * 1e-3; v = np.asarray(cv_mm, float) * 1e-3
        th = self._ik(P)
        if th is None or not np.all(np.isfinite(th)): return None
        e = 1e-3; tp, tm = self._ik(P + v * e), self._ik(P - v * e)
        thd = (tp - tm) / (2 * e) if (tp is not None and tm is not None) else np.zeros(3)
        cfg = self.cfg
        return cfg.a_cuentas(th), cfg.signo * thd * cfg.pasos_por_rad * cfg.cpp, th

    def permitido(self, c_mm):
        r = self.LIM.razon(np.asarray(c_mm, float) * 1e-3, self.lim)
        return r is None

    # ---------------------------------------------------------------- un periodo
    def observar(self, hw, leer_enc=False):
        """Solo MIDE (sin mandar nada): encoders -> FK, IMU, y el estimador del efector. Sirve para evaluar tambien los otros controles (MPC articular, limitador)
        con las mismas medidas que la cascada. -> (P_enc [m], p_est [m], v_est [m/s], a_imu [m/s^2] | None)."""
        if leer_enc: hw.encoders()
        P_enc, a_imu = self.sen.leer(hw.enc, self.dt)
        if P_enc is None: P_enc = self.mpc.c * 1e-3
        usar = bool(self.par["usar_imu"]) and a_imu is not None
        p_est, v_est = self.est.actualizar(P_enc, a_imu if usar else None)
        return P_enc, p_est, v_est, a_imu, usar

    def paso(self, hw, ref_p, ref_v=None, ref_a=None):
        """ref_*: (N,3) en mm, mm/s, mm/s^2 (referencia del efector en el horizonte). Lee, estima, resuelve y manda UN segmento C. -> dict con lo ocurrido."""
        m, par = self.mpc, self.par
        P_enc, p_est, v_est, a_imu, usar = self.observar(hw)
        m.fijar_efector(p_est * 1e3, v_est * 1e3, e=P_enc * 1e3)
        c_ant, cv_ant, ca_ant = m.c.copy(), m.cv.copy(), m.ca.copy(); hist_ant = [h.copy() for h in m.hist]
        c, cv, ca = m.resolver(ref_p, ref_v, ref_a)
        if not self.permitido(c):                                              # la consigna se saldria del espacio de trabajo: frena y se queda donde estaba
            m.c, m.cv, m.ca = c_ant, np.zeros(3), np.zeros(3); m.hist = hist_ant
            self.alarma = "la consigna del MPC salia del espacio de trabajo: me detengo"
            c, cv, ca = m.c.copy(), np.zeros(3), np.zeros(3)
        j = self.articulares(c, cv)
        if j is None:
            m.c, m.cv, m.ca = c_ant, np.zeros(3), np.zeros(3); m.hist = hist_ant; self.alarma = "no hay cinematica inversa para la consigna: me detengo"
            c, cv, ca = m.c.copy(), np.zeros(3), np.zeros(3); j = self.articulares(c, cv)
            if j is None: raise RuntimeError("la posicion actual no tiene cinematica inversa")
        cuentas, vcps, th = j
        gob = float(np.max(np.abs(vcps))) / (0.93 * self.vlim)                    # GOBERNADOR: ningun motor pide mas velocidad de la que su lazo (y el firmware) admite
        if gob > 1.0:
            c, cv, ca = m.escalar_paso(1.0 / gob, c_ant, cv_ant, ca_ant); self.n_gob += 1
            j2 = self.articulares(c, cv)
            if j2 is not None: j = j2; cuentas, vcps, th = j
            self.alarma = "velocidad articular limitada: ningun motor puede ir mas rapido que su lazo"
        hw.enviar_ref(cuentas, vcps, int(round(self.dt * 1000)))
        self.pend = float(hw.ref_pendientes); self.t_env = self.reloj(); self._horario(self.t_env)
        self.c_seg = c.copy(); self.n_quieto = self.n_quieto + 1 if self._quieto_ahora() else 0
        self.ult = dict(c=c, cv=cv, ca=ca, p_est=p_est * 1e3, v_est=v_est * 1e3, a_imu=a_imu, usa_imu=usar, P_enc=P_enc * 1e3, theta=th, cuentas=cuentas,
                        mpc_ms=m.info.get("t_ms", 0.0), iter=m.info.get("iter", 0), pred=m.pred_p.copy(), a_est=self.est.a_f.copy(), gob=gob if gob > 1.0 else 0.0)
        return self.ult


# ====================================================================================== ensayos (trayectorias con metricas y CSV)
class Ensayo:
    """Registra una pasada de trayectoria: cada ciclo una fila; al terminar calcula las metricas y guarda CSV + JSON en datos/ensayos."""
    COLS = ("t", "ref_x", "ref_y", "ref_z", "enc_x", "enc_y", "enc_z", "est_x", "est_y", "est_z", "cmd_x", "cmd_y", "cmd_z", "aimu_x", "aimu_y", "aimu_z",
            "aref_x", "aref_y", "aref_z", "err_mm", "err_c1", "err_c2", "err_c3", "vel_c1", "vel_c2", "vel_c3")

    def __init__(self, nombre, ctrl, params, carpeta, extra=None):
        self.nombre, self.ctrl, self.par, self.carpeta, self.extra = nombre, ctrl, dict(params), carpeta, dict(extra or {})
        self.filas = []; self.t0 = time.time(); self.res = None

    def fila(self, t, ref, a_ref, enc, est, cmd, a_imu, err_cuentas=None, v_cuentas=None):
        nan = [float("nan")] * 3; z3 = [0.0] * 3
        enc = np.asarray(enc if enc is not None else nan, float); est = np.asarray(est if est is not None else enc, float)
        cmd = np.asarray(cmd if cmd is not None else ref, float); ai = np.asarray(a_imu if a_imu is not None else nan, float)
        # el error del efector se mide contra la mejor medida que haya: la estimada (encoders + IMU) y, si no, los encoders
        e = float(np.linalg.norm(est - np.asarray(ref, float)))
        self.filas.append([t, *np.asarray(ref, float), *enc, *est, *cmd, *ai, *(np.asarray(a_ref, float) if a_ref is not None else z3), e,
                           *(err_cuentas if err_cuentas is not None else z3), *(v_cuentas if v_cuentas is not None else z3)])

    def finalizar(self, completo=True):
        A = np.array(self.filas, float) if self.filas else np.zeros((0, len(self.COLS)))
        if len(A) < 3:
            self.res = dict(nombre=self.nombre, ctrl=self.ctrl, completo=False, n=len(A)); return self.res
        t = A[:, 0]; ref = A[:, 1:4]; enc = A[:, 4:7]; est = A[:, 7:10]; ai = A[:, 13:16]; aref = A[:, 16:19]
        m = TR.metricas(t, ref, est, np.nan_to_num(ai), aref)
        m_enc = TR.metricas(t, ref, np.nan_to_num(enc, nan=0.0))
        self.res = dict(nombre=self.nombre, ctrl=self.ctrl, completo=bool(completo), n=int(len(A)), fecha=time.strftime("%Y-%m-%d %H:%M:%S"), params=self.par,
                        rms_mm=m["rms_mm"], max_mm=m["max_mm"], p95_mm=m["p95_mm"], duracion_s=m["duracion_s"], vib_rms=m.get("vib_rms"),
                        rms_enc_mm=m_enc["rms_mm"], max_enc_mm=m_enc["max_mm"], **self.extra)
        k = max(1, len(A) // 160)
        self.res["plot"] = dict(t=np.round(t[::k], 3).tolist(), err=np.round(A[::k, 19], 3).tolist(),
                                ref=np.round(ref[::k, :2], 2).tolist(), est=np.round(est[::k, :2], 2).tolist(),
                                a=np.round(np.linalg.norm(np.nan_to_num(ai[::k]), axis=1), 3).tolist())
        return self.res

    def guardar(self):
        """-> ruta del CSV (o None si no se pudo)."""
        try:
            os.makedirs(self.carpeta, exist_ok=True)
            base = os.path.join(self.carpeta, f"{time.strftime('%Y%m%d_%H%M%S')}_{self.nombre}_{self.ctrl}")
            with open(base + ".csv", "w", newline="", encoding="utf-8") as f:
                w = csv.writer(f); w.writerow(self.COLS); w.writerows([[round(x, 5) if isinstance(x, float) else x for x in fila] for fila in self.filas])
            with open(base + ".json", "w", encoding="utf-8") as f:
                json.dump({k: v for k, v in (self.res or {}).items() if k != "plot"}, f, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
            return base + ".csv"
        except OSError: return None
