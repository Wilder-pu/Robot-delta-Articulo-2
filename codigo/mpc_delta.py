"""MPC (control predictivo basado en modelo) para el robot Delta de 3 GDL.

IDEA
  Las 3 articulaciones se comandan con una trayectoria de consigna c(t) generada por un "formador" de triple integrador
  (estados c, c_dot, c_ddot; entrada = JERK).  El MPC elige, sobre un horizonte de N pasos, la secuencia de jerks que
  minimiza

        sum_k  e_k' W_k e_k   +  wj*|jerk|^2  +  wa*|c_ddot|^2  +  penalizacion de holgura de velocidad

  con  e_k = (q_k - ref_k)  y  W_k = J^-T J^-1 / (1 mm)^2 , es decir, el error se mide en el ESPACIO DE LA TAREA (mm del
  efector, usando el jacobiano de la IK en cada punto de la referencia) y no en grados de motor.  Restricciones DURAS:
  |jerk| <= jmax, |c_ddot| <= amax; BLANDAS (holgura muy penalizada, así el problema siempre es factible): |c_dot| <= vmax.

  Dos modelos de planta (lo que hay entre la consigna c y el ángulo real q):
    planta=None          -> q = c.  Es el robot REAL con motores paso a paso (lazo abierto): el MPC es un generador de
                            trayectoria con anticipación (preview) que respeta v/a/jerk y por eso no hay tirones.
    planta=tau [s]       -> servo de posición de MuJoCo.  Identificado en el modelo del usuario: es SOBREAMORTIGUADO y se
                            comporta como un retardo de 1er orden  q_dot = (c - q)/tau + delta  con tau = kv/kp = 60 ms
                            (R^2 = 1.000 al ajustar los datos de MuJoCo).  delta es una perturbación constante ESTIMADA por
                            un observador (MPC sin offset), que absorbe carga en el efector, gravedad y errores de modelo.
                            El MPC "adelanta" la consigna para cancelar ese retardo.

SOLVER
  QP denso resuelto con ADMM (la misma iteración de OSQP, escrita con numpy; no requiere instalar nada).
  Variables normalizadas (jerk/jmax, holgura/vmax, filas divididas por su cota) para que converja en pocas iteraciones.
"""
import time
import numpy as np


# ---------------------------------------------------------------- utilidades numéricas
def _expm(A):
    n = np.linalg.norm(A, np.inf)
    s = max(0, int(np.ceil(np.log2(max(n, 1e-16)))) + 1)
    A = A / 2.0 ** s
    E = np.eye(len(A)); T = np.eye(len(A))
    for k in range(1, 22):
        T = T @ A / k; E = E + T
    for _ in range(s): E = E @ E
    return E


def discretizar(A, B, dt):
    """Discretización exacta con entrada constante (ZOH): z+ = Phi z + Gam u."""
    n = A.shape[0]
    M = np.zeros((n + 1, n + 1)); M[:n, :n] = A * dt; M[:n, n] = B * dt
    E = _expm(M)
    return E[:n, :n], E[:n, n]


def admm_qp(P, q, A, l, u, x0=None, y0=None, rho=1.0, sigma=1e-6, alpha=1.6, maxit=300, eps=2e-4, Kinv=None, check=5):
    """min 1/2 x'Px + q'x  s.t.  l <= Ax <= u   (iteración de OSQP). Devuelve x, y, iteraciones, residuos."""
    n, m = P.shape[0], A.shape[0]
    x = np.zeros(n) if x0 is None else x0.copy()
    y = np.zeros(m) if y0 is None else y0.copy()
    z = np.clip(A @ x, l, u)
    if Kinv is None:
        Kinv = np.linalg.inv(P + sigma * np.eye(n) + rho * A.T @ A)
    At = A.T
    for it in range(1, maxit + 1):
        xt = Kinv @ (sigma * x - q + At @ (rho * z - y))
        zt = A @ xt
        x = alpha * xt + (1 - alpha) * x
        zr = alpha * zt + (1 - alpha) * z
        zn = np.clip(zr + y / rho, l, u)
        y = y + rho * (zr - zn)
        z = zn
        if it % check == 0:
            Ax = A @ x
            rp = np.max(np.abs(Ax - z)); rd = np.max(np.abs(P @ x + q + At @ y))
            if rp <= eps * (1 + np.max(np.abs(Ax))) and rd <= eps * (1 + np.max(np.abs(q)) + np.max(np.abs(P @ x))):
                break
    return x, y, it, (rp if it >= check else np.nan, rd if it >= check else np.nan)


# ---------------------------------------------------------------- MPC
class MPC:
    """MPC articular (3 articulaciones, dinámica desacoplada, coste acoplado por el jacobiano).

    dt      periodo de control [s]            N      horizonte [pasos]
    vmax, amax, jmax   límites de la CONSIGNA por articulación (rad/s, rad/s^2, rad/s^3)  (escalares o (3,))
    planta  None (q=c)  |  tau  retardo de 1er orden  q_dot = (c-q)/tau + delta
    wq      peso del error en la tarea [1/mm^2]   wj  peso del jerk   wa  peso de la aceleración   wN  multiplicador del último paso
    """
    def __init__(self, dt=0.02, N=25, vmax=2.0, amax=7.0, jmax=300.0, planta=None,
                 wq=1.0, wj=2e-3, wa=1e-3, wN=5.0, ws=50.0, rho=2.0):
        self.dt, self.N = dt, N
        self.vmax = np.broadcast_to(np.asarray(vmax, float), (3,)).copy()
        self.amax = np.broadcast_to(np.asarray(amax, float), (3,)).copy()
        self.jmax = np.broadcast_to(np.asarray(jmax, float), (3,)).copy()
        self.planta = planta
        self.wq, self.wj, self.wa, self.wN, self.ws, self.rho = wq, wj, wa, wN, ws, rho
        self._construir()
        self.xu = np.zeros(3 * N); self.xs = np.zeros(3 * N); self.y = np.zeros((5, 3 * N))   # arranque en caliente
        self.maxit = 80; self.eps = 5e-4
        self.zc = np.zeros((3, 3))                                  # estado del formador por articulación: [c, c_dot, c_ddot]
        self.delta = np.zeros(3)                                    # perturbación estimada
        self.info = {}

    # ---- modelo y matrices constantes
    def _construir(self):
        N, dt = self.N, self.dt
        if self.planta is None:
            nz = 3
            A = np.zeros((3, 3)); A[0, 1] = 1; A[1, 2] = 1
            B = np.array([0, 0, 1.0]); iq = 0
        else:
            tau = float(self.planta)
            nz = 5                                             # z = [c, c_dot, c_ddot, q, delta]
            A = np.zeros((5, 5)); A[0, 1] = A[1, 2] = 1
            A[3, 0] = 1 / tau; A[3, 3] = -1 / tau; A[3, 4] = 1
            B = np.zeros(5); B[2] = 1.0; iq = 3
        self.nz, self.iq = nz, iq
        Phi, Gam = discretizar(A, B, dt)
        self.Phi, self.Gam = Phi, Gam

        def salida(io):                       # (Free N x nz, Forced N x N) de la salida e_io' z
            Fr = np.zeros((N, nz)); Fo = np.zeros((N, N))
            Pk = np.eye(nz)
            pot = []                          # Phi^k Gam
            v = Gam.copy()
            for k in range(N): pot.append(v.copy()); v = Phi @ v
            for k in range(N):
                Pk = Phi @ Pk; Fr[k] = Pk[io]
                for l in range(k + 1): Fo[k, l] = pot[k - l][io]
            return Fr, Fo
        self.out = {n: salida(i) for n, i in (("c", 0), ("v", 1), ("a", 2), ("q", iq))}
        I3 = np.eye(3)
        # matrices "grandes" (orden articulación-mayor: índice = j*N + k) con las variables de jerk normalizadas
        J = np.repeat(self.jmax, N)                                    # jmax por cada fila-variable
        self.Fq = np.kron(I3, self.out["q"][0])                        # (3N, 3 nz)
        self.Gq = np.kron(I3, self.out["q"][1]) * J[None, :]           # (3N, 3N)   multiplica a jerk normalizado
        self.Fv = np.kron(I3, self.out["v"][0]); self.Gv = np.kron(I3, self.out["v"][1]) * J[None, :]
        self.Fa = np.kron(I3, self.out["a"][0]); self.Ga = np.kron(I3, self.out["a"][1]) * J[None, :]
        self.Fc = np.kron(I3, self.out["c"][0]); self.Gc = np.kron(I3, self.out["c"][1]) * J[None, :]
        vm = np.repeat(self.vmax, N); am = np.repeat(self.amax, N)
        self.vm, self.am = vm, am
        Ga_n = self.Ga / am[:, None]; Gv_n = self.Gv / vm[:, None]
        self.Ga_n = Ga_n
        n3 = 3 * N
        # restricciones (todas normalizadas a +-1):  [ jerk | holgura>=0 | v - s<=1 | v + s>=-1 | acc ]
        A = np.zeros((15 * N, 6 * N))
        A[0:n3, 0:n3] = np.eye(n3)
        A[n3:2 * n3, n3:] = np.eye(n3)
        A[2 * n3:3 * n3, :n3] = Gv_n; A[2 * n3:3 * n3, n3:] = -np.eye(n3)
        A[3 * n3:4 * n3, :n3] = Gv_n; A[3 * n3:4 * n3, n3:] = np.eye(n3)
        A[4 * n3:5 * n3, :n3] = Ga_n
        self.A = A
        self.AtA = A.T @ A
        self.Gv_n = Gv_n

    # ---- un paso de MPC
    def resolver(self, z_plant, ref, W=None, ref_vel=None, aceleracion_lateral=None):
        """z_plant: ángulos medidos q (rad), forma (3,) (ignorado si planta=None).
        ref: (N, 3) ángulos de referencia (rad) para los pasos 1..N.  W: (N, 3, 3) peso de tarea [1/rad^2 equivalente a mm^-2]
        o None (-> identidad/escala).  Devuelve (c, c_dot, c_ddot) de la consigna en el instante k+1 y el jerk aplicado."""
        t0 = time.perf_counter()
        N, nz = self.N, self.nz
        # estado inicial por articulación
        z0 = np.zeros((3, nz))
        z0[:, 0:3] = self.zc
        if self.planta is not None:
            z0[:, 3] = np.asarray(z_plant, float).reshape(3, -1)[:, 0]; z0[:, 4] = self.delta
        z0v = z0.reshape(-1)
        R = np.asarray(ref, float).T.reshape(-1)                       # (3N,) articulación-mayor
        if W is None: W = np.broadcast_to(np.eye(3) * 1.0, (N, 3, 3))
        Wb = np.zeros((3 * N, 3 * N)); idx = np.arange(N)
        wk = np.ones(N); wk[-1] = self.wN
        for j in range(3):
            for l in range(3):
                Wb[j * N + idx, l * N + idx] = self.wq * W[:, j, l] * wk
        n3 = 3 * N
        e0 = self.Fq @ z0v - R
        Pu = 2 * (self.Gq.T @ Wb @ self.Gq + self.wj * np.eye(n3)
                  + self.wa * self.Ga_n.T @ self.Ga_n)
        qu = 2 * (self.Gq.T @ Wb @ e0 + self.wa * self.Ga_n.T @ (self.Fa @ z0v / self.am))
        if aceleracion_lateral is not None:
            jacobianos, aceleracion_ref, peso = aceleracion_lateral
            # Cada matriz convierte aceleración articular en aceleración
            # cartesiana perpendicular a la tangente, en m/s².
            accion_lateral = jacobianos @ self.Ga.reshape(3, N, n3).transpose(1, 0, 2)
            error_articular = (self.Fa @ z0v).reshape(3, N).T - aceleracion_ref
            error_lateral = (jacobianos @ error_articular[..., None]).reshape(-1)
            accion_lateral = accion_lateral.reshape(n3, n3)
            Pu += 2 * peso * (accion_lateral.T @ accion_lateral)
            qu += 2 * peso * (accion_lateral.T @ error_lateral)
        # cotas dependientes del estado (filas normalizadas): [jerk | holgura | v-s | v+s | acc]
        fv = self.Fv @ z0v / self.vm; fa = self.Fa @ z0v / self.am
        big = 1e20
        lo = np.stack([-np.ones(n3), np.zeros(n3), np.full(n3, -big), -1 - fv, -1 - fa])
        hi = np.stack([np.ones(n3), np.full(n3, big), 1 - fv, np.full(n3, big), 1 - fa])
        xu, xs, y, it, res = self._admm(Pu, qu, lo, hi)
        ub = np.clip(xu.reshape(3, N), -1, 1)                         # jerk normalizado: |.|<=1 siempre se cumple
        u0 = ub[:, 0] * self.jmax
        # el primer movimiento que SE EJECUTA debe cumplir exactamente aceleración y jerk (ADMM con pocas iteraciones puede
        # dejar una pequeña violación en la solución interna); la velocidad queda como restricción blanda
        a0 = self.zc[:, 2]
        u0 = np.clip(u0, (-self.amax - a0) / self.dt, (self.amax - a0) / self.dt)
        u0 = np.clip(u0, -self.jmax, self.jmax)
        # arranque en caliente: desplazar la solución un paso
        self.xu = np.concatenate([np.r_[ub[j, 1:], ub[j, -1]] for j in range(3)])
        sl = xs.reshape(3, N); self.xs = np.concatenate([np.r_[sl[j, 1:], sl[j, -1]] for j in range(3)])
        self.y = y
        # trayectoria predicha (para análisis / gráficas)
        self.pred_q = (self.Fq @ z0v + self.Gq @ (ub.reshape(-1))).reshape(3, N).T
        self.pred_c = (self.Fc @ z0v + self.Gc @ (ub.reshape(-1))).reshape(3, N).T
        # avanzar el formador: z+ = Phi z + Gam u  (solo la parte c, c_dot, c_ddot es del formador)
        zc = self.zc.copy()
        for j in range(3):
            c, v, a = zc[j]; dt = self.dt; uj = u0[j]
            zc[j] = [c + v * dt + 0.5 * a * dt ** 2 + uj * dt ** 3 / 6, v + a * dt + 0.5 * uj * dt ** 2, a + uj * dt]
        self.zc_prev = self.zc.copy(); self.jerk = u0
        self.zc = zc
        self.info = dict(iter=it, rp=res[0], rd=res[1], t_ms=1e3 * (time.perf_counter() - t0),
                         holgura=float(np.max(xs)) * float(np.max(self.vmax)))
        return zc.copy(), u0

    def _admm(self, Pu, qu, lo, hi):
        """ADMM (OSQP) aprovechando la estructura: K = P + sigma I + rho A'A es diagonal por bloques (jerk | holgura), así que
        solo se invierte una matriz (3N x 3N).  Bloques de restricción (5, 3N): [jerk | s>=0 | Gv u - s | Gv u + s | Ga u]."""
        n3 = 3 * self.N; rho, sigma, alpha, ws = self.rho, 1e-6, 1.6, self.ws
        Gv, Ga = self.Gv_n, self.Ga_n
        Kuu = Pu + (sigma + rho) * np.eye(n3) + rho * (2 * Gv.T @ Gv + Ga.T @ Ga)
        Kinv = np.linalg.inv(Kuu); Kss = 2 * ws + sigma + 3 * rho
        xu, xs, y = self.xu.copy(), self.xs.copy(), self.y.copy()
        z = np.stack([xu, xs, Gv @ xu - xs, Gv @ xu + xs, Ga @ xu]); z = np.clip(z, lo, hi)
        rp = rd = np.nan; it = 0
        for it in range(1, self.maxit + 1):
            rz = rho * z - y
            rhs_u = sigma * xu - qu + rz[0] + Gv.T @ (rz[2] + rz[3]) + Ga.T @ rz[4]
            rhs_s = sigma * xs + rz[1] - rz[2] + rz[3]
            xtu = Kinv @ rhs_u; xts = rhs_s / Kss
            gv = Gv @ xtu
            zt = np.stack([xtu, xts, gv - xts, gv + xts, Ga @ xtu])
            xu = alpha * xtu + (1 - alpha) * xu; xs = alpha * xts + (1 - alpha) * xs
            zr = alpha * zt + (1 - alpha) * z
            zn = np.clip(zr + y / rho, lo, hi)
            y = y + rho * (zr - zn); z = zn
            if it % 5 == 0:
                gv = Gv @ xu
                Ax = np.stack([xu, xs, gv - xs, gv + xs, Ga @ xu])
                rp = np.max(np.abs(Ax - z))
                rd = max(np.max(np.abs(Pu @ xu + qu + y[0] + Gv.T @ (y[2] + y[3]) + Ga.T @ y[4])),
                         np.max(np.abs(2 * ws * xs + y[1] - y[2] + y[3])))
                if rp <= self.eps * (1 + np.max(np.abs(Ax))) and rd <= self.eps * (1 + np.max(np.abs(qu)) + np.max(np.abs(Pu @ xu))): break
        return xu, xs, y, it, (rp, rd)

    def cmd_en(self, tau):
        """Consigna interpolada dentro del último periodo (0<=tau<=dt) — polinomio cúbico exacto del formador."""
        c0, v0, a0 = self.zc_prev[:, 0], self.zc_prev[:, 1], self.zc_prev[:, 2]
        return c0 + v0 * tau + 0.5 * a0 * tau ** 2 + self.jerk * tau ** 3 / 6

    def fijar_estado(self, c, v=None, a=None):
        """Sincroniza el formador (p. ej. al empezar, o tras un paro)."""
        self.zc[:, 0] = c
        self.zc[:, 1] = 0 if v is None else v
        self.zc[:, 2] = 0 if a is None else a
        self.zc_prev = self.zc.copy(); self.jerk = np.zeros(3)
        self.xu[:] = 0; self.xs[:] = 0; self.y[:] = 0

    def observar(self, q_meas):
        """Observador de la perturbación delta (solo planta con retardo): compara el ángulo medido con el que predice el
        modelo (con el delta actual) tras el último periodo y corrige delta.  Llamar justo ANTES de resolver()."""
        q_meas = np.asarray(q_meas, float)
        if self.planta is not None and hasattr(self, "_q_ant"):
            tau = float(self.planta); n = 20; h = self.dt / n; q = self._q_ant.copy()
            for i in range(n):
                c = self.cmd_en((i + 0.5) * h)
                q = q + h * ((c - q) / tau + self.delta)
            ganancia = tau * (1 - np.exp(-self.dt / tau))        # efecto de un delta unitario sobre q en un periodo
            self.delta = np.clip(self.delta + self.kd * (q_meas - q) / ganancia, -self.dmax, self.dmax)
        self._q_ant = q_meas.copy()
    kd = 0.5; dmax = 1.0                                         # rad/s


# ---------------------------------------------------------------- pesos de tarea (jacobiano de la IK)
def pesos_tarea(P_ref, ik, paso=6, eps=1e-5, mm=1e-3, jacobianos=None):
    """W_k = Jinv' Jinv  con  Jinv = (d theta/dP)^-1 / 1 mm  ->  e_theta' W e_theta = |error del efector|^2 en mm^2.
    Se evalúa cada `paso` puntos de la referencia (P_ref (N,3) en metros) y se mantiene entre ellos.
    ik(P) -> theta (rad) o None."""
    N = len(P_ref); W = np.zeros((N, 3, 3)); ult = np.eye(3) * 1e-3 / 1e-3
    ultimo_jacobiano = np.zeros((3, 3))
    for k in range(N):
        if k % paso == 0:
            P = np.asarray(P_ref[k], float); t0 = ik(P); Jd = np.zeros((3, 3)); bien = t0 is not None
            for j in range(3):
                if not bien: break
                dP = np.zeros(3); dP[j] = eps; t1 = ik(P + dP)
                if t1 is None: bien = False; break
                Jd[:, j] = (t1 - t0) / eps                       # d theta / d P  [rad/m]
            if bien and abs(np.linalg.det(Jd)) > 1e-9:
                ultimo_jacobiano = np.linalg.inv(Jd)             # [m/rad]
                Ji = ultimo_jacobiano / mm                       # [mm/rad]
                ult = Ji.T @ Ji
        W[k] = ult
        if jacobianos is not None:
            jacobianos[k] = ultimo_jacobiano
    return W
