"""MPC del EFECTOR FINAL (espacio cartesiano, 3 ejes) con realimentacion de la ACELERACION de la IMU.   [maestro de la cascada]

Cascada:   MPC cartesiano (este modulo)  ->  posicion y velocidad de cada articulacion (IK + jacobiano)  ->  PD de posicion + PI de velocidad
           en la STM32 (a 1 kHz, con el encoder)  ->  motores.        El MPC "alimenta" a los lazos de los motores con posiciones y velocidades.

MODELO (por eje; los 3 ejes son iguales y estan desacoplados en la tarea):
     c      = consigna que el MPC da a los motores (la posicion cartesiana que deben alcanzar los encoders).  Se genera con un TRIPLE INTEGRADOR:
              estados c, c', c'' y entrada = JERK  (asi la consigna es suave y se limitan velocidad / aceleracion / jerk).
     p      = posicion REAL del efector (donde esta la IMU).  Entre la consigna y el efector hay un lazo de motores (con un retardo de `retardo` periodos por la
              cola de referencias de la STM32) y la flexibilidad de la estructura: un 2o orden   p'' = wn^2 (c_retrasada - p) - 2 zeta wn p'.
     salidas p, p', p'' (esta ultima es lo que mide la IMU; aqui, como cambio de p' en el periodo).
  Estado:  z = [c, c', c'', p, p', c(k-1) ... c(k-retardo)]      (5 + retardo)

COSTE sobre un horizonte de N periodos (setpoint = posicion p*, velocidad v*, aceleracion a* de CADA instante del horizonte):
     sum_k   wp (p_k - p*_k)^2  +  wv (p'_k - v*_k)^2  +  wa (p''_k - a*_k)^2   +  wj jerk_k^2  +  wc c''_k^2        (el ultimo paso pesa wN veces)
     p en mm, v en mm/s, a en mm/s^2, y cada peso va dividido por una escala tipica (1 mm, 20 mm/s, 500 mm/s^2): wp = wv = wa = 1 significa «un error tipico cuesta lo mismo».
RESTRICCIONES: |jerk| <= jmax y |c''| <= amax (DURAS), |c'| <= vmax (BLANDA con holgura muy penalizada: el problema siempre tiene solucion).

SOLVER: QP denso con ADMM (iteracion de OSQP en numpy puro). Como los 3 ejes comparten matrices se resuelven a la vez (columnas).
"""
import time
import numpy as np
from mpc_delta import discretizar

ESC_P, ESC_V, ESC_A = 1.0, 20.0, 500.0           # mm, mm/s, mm/s^2


class MPCEfector:
    def __init__(self, dt=0.02, N=25, fn_hz=6.0, zeta=0.15, retardo=2, tau_i=0.0, vmax=400.0, amax=3000.0, jmax=60000.0,
                 wp=1.0, wv=2.0, wa=0.3, wj=1e-3, wc=1e-4, wN=4.0, ws=30.0, rho=2.0, k_perp=1.0):
        """dt [s]; fn_hz, zeta: flexibilidad del efector; retardo: periodos entre la consigna y los encoders (cola de la STM32);
        vmax [mm/s], amax [mm/s^2], jmax [mm/s^3]: limites de la CONSIGNA; wp/wv/wa/wj/wc/wN: pesos (ver arriba)."""
        self.dt, self.N, self.D = float(dt), int(N), int(retardo)
        self.tau_i = float(tau_i)                     # constante de tiempo del lazo de los motores (PD+PI de la STM32) [s]; 0 = lo ignora
        self.fn, self.zeta = float(fn_hz), float(zeta)
        self.vmax, self.amax, self.jmax = float(vmax), float(amax), float(jmax)
        self.w = dict(wp=wp, wv=wv, wa=wa, wj=wj, wc=wc, wN=wN)
        self.ws, self.rho = ws, rho
        self.k_perp = float(k_perp)                   # factor de wa para el error de aceleración PERPENDICULAR a la trayectoria (1 = isótropo)
        self.dir_ant = np.zeros(3)
        self.maxit, self.eps = 120, 5e-4
        self._modelo()
        self.reiniciar(np.zeros(3))

    # ------------------------------------------------------------------ modelo
    def _modelo(self):
        N, dt, D = self.N, self.dt, self.D
        wn = 2 * np.pi * self.fn; ze = self.zeta; self.wn = wn
        Ac = np.zeros((3, 3)); Ac[0, 1] = Ac[1, 2] = 1; Bc = np.array([0, 0, 1.0])
        Pc, Gc = discretizar(Ac, Bc, dt)
        Ae = np.array([[0, 1.0], [-wn ** 2, -2 * ze * wn]]); Be = np.array([0.0, wn ** 2])
        Pe, Ge = discretizar(Ae, Be, dt)
        con_e = self.tau_i > 1e-6; nz = 5 + D + (1 if con_e else 0); self.nz = nz; self.con_e = con_e
        Phi = np.zeros((nz, nz)); Gam = np.zeros(nz)
        Phi[0:3, 0:3] = Pc; Gam[0:3] = Gc
        Phi[3:5, 3:5] = Pe
        idx_cd = 0 if D == 0 else 5 + D - 1              # lo que sale de la cola de la STM32: c (sin retardo) o c(k-D)
        if D > 0:
            Phi[5, 0] = 1.0
            for j in range(1, D): Phi[5 + j, 5 + j - 1] = 1.0
        if con_e:                                         # e = posicion que miden los encoders: lag de primer orden (lazo de los motores) de lo que sale de la cola
            ie = 5 + D; a_e = float(np.exp(-dt / self.tau_i)); Phi[ie, ie] = a_e; Phi[ie, idx_cd] += 1.0 - a_e; idx_in = ie
        else: idx_in = idx_cd
        # el efector es empujado por e (o por c(k-D)), que varía linealmente dentro del periodo: entra su valor medio (igual que en el estimador)
        uno = np.zeros(nz); uno[idx_in] = 1.0
        Gam[3:5] += Ge * 0.5 * Gam[idx_in]
        Phi[3:5, :] += np.outer(Ge, 0.5 * (Phi[idx_in] + uno))
        self.Phi, self.Gam, self.idx_cd, self.idx_in = Phi, Gam, idx_cd, idx_in
        # salidas (filas sobre z): p, p', p'' (= wn^2 (cd - p) - 2 ze wn p'), c', c''
        def fila(i): r = np.zeros(nz); r[i] = 1.0; return r
        Cp, Cv = fila(3), fila(4)
        # aceleración = cambio de velocidad en el periodo. (La expresión instantánea wn²(u − p) mezclaba la consigna nueva con la p anterior y penalizaba moverse.)
        Ca = (Phi[4] - np.eye(nz)[4]) / dt
        Ccv, Cca = fila(1), fila(2)

        def resp(C):                                      # (libre N x nz, forzada N x N) de la salida C z en los pasos 1..N
            Fr = np.zeros((N, nz)); Fo = np.zeros((N, N)); P = np.eye(nz); pot = []; v = Gam.copy()
            for k in range(N): pot.append(C @ v); v = Phi @ v
            for k in range(N):
                P = Phi @ P; Fr[k] = C @ P
                for l in range(k + 1): Fo[k, l] = pot[k - l]
            return Fr, Fo
        self.Fp, Gp = resp(Cp); self.Fv, Gv = resp(Cv); self.Fa, Ga = resp(Ca); self.Fcv, Gcv = resp(Ccv); self.Fca, Gca = resp(Cca)
        J = self.jmax                                     # variable normalizada u_n = jerk / jmax
        self.Gp, self.Gv, self.Ga = Gp * J, Gv * J, Ga * J
        self.Gcv_n = Gcv * J / self.vmax; self.Gca_n = Gca * J / self.amax
        w = self.w; wk = np.ones(N); wk[-1] = w["wN"]
        sp, sv, sa = w["wp"] / ESC_P ** 2, w["wv"] / ESC_V ** 2, w["wa"] / ESC_A ** 2
        self._swp, self._swv, self._swa = sp * wk, sv * wk, sa * wk
        H = (self.Gp.T * self._swp) @ self.Gp + (self.Gv.T * self._swv) @ self.Gv + (self.Ga.T * self._swa) @ self.Ga
        H += w["wj"] * np.eye(N) + w["wc"] / ESC_A ** 2 * (Gca * J).T @ (Gca * J)             # wj: peso del jerk normalizado (jerk / jmax)
        self._Hc = w["wc"] / ESC_A ** 2
        self.esc = 10.0 / max(float(np.mean(np.diag(H))), 1e-30)             # normaliza el problema para que ADMM converja igual con cualquier peso
        self.Pu = 2.0 * self.esc * H
        n = N; rho, sigma = self.rho, 1e-6
        Kuu = self.Pu + (sigma + rho) * np.eye(n) + rho * (2 * self.Gcv_n.T @ self.Gcv_n + self.Gca_n.T @ self.Gca_n)
        self.Kuu = Kuu; self.Kinv = np.linalg.inv(Kuu); self.Kss = 2 * self.ws * self.esc + sigma + 3 * rho

    # ------------------------------------------------------------------ estado
    def reiniciar(self, c, v=None, a=None, p=None, pv=None):
        """Sincroniza el formador y el efector (arranque, paro, cambio de modo). c, v, a, p, pv: (3,) en mm, mm/s, ..."""
        c = np.asarray(c, float)
        self.c = c.copy(); self.cv = np.zeros(3) if v is None else np.asarray(v, float).copy(); self.ca = np.zeros(3) if a is None else np.asarray(a, float).copy()
        self.p = c.copy() if p is None else np.asarray(p, float).copy(); self.pv = np.zeros(3) if pv is None else np.asarray(pv, float).copy()
        self.hist = [c.copy() for _ in range(self.D)]                  # hist[0] = c(k-1), hist[1] = c(k-2) ...
        self.e = c.copy()                                              # posicion que miden los encoders (solo con tau_i > 0)
        self.xu = np.zeros((self.N, 3)); self.xs = np.zeros((self.N, 3)); self.y = np.zeros((5, self.N, 3))
        self.pred_p = np.tile(self.p, (self.N, 1)); self.info = {}; self.jerk = np.zeros(3)

    def fijar_efector(self, p, pv, e=None):
        """Estado del efector (viene del estimador): posicion y velocidad [mm, mm/s]; e = posicion que miden los encoders [mm] (FK)."""
        self.p = np.asarray(p, float).copy(); self.pv = np.asarray(pv, float).copy()
        if e is not None: self.e = np.asarray(e, float).copy()

    def _z0(self):
        z = np.zeros((self.nz, 3))
        z[0], z[1], z[2], z[3], z[4] = self.c, self.cv, self.ca, self.p, self.pv
        for j in range(self.D): z[5 + j] = self.hist[j]
        if self.con_e: z[5 + self.D] = self.e
        return z                                                        # (nz, 3)

    # ------------------------------------------------------------------ un paso del MPC
    def resolver(self, ref_p, ref_v=None, ref_a=None):
        """ref_p (N,3) [mm]: posicion deseada del efector en los pasos 1..N; ref_v (N,3) [mm/s], ref_a (N,3) [mm/s^2] (por defecto 0).
        Devuelve (c, cv, ca) de la consigna al final de este periodo (lo que se manda a los motores) y deja la prediccion en self.pred_p."""
        t0 = time.perf_counter(); N = self.N
        Rp = np.asarray(ref_p, float); Rv = np.zeros((N, 3)) if ref_v is None else np.asarray(ref_v, float); Ra = np.zeros((N, 3)) if ref_a is None else np.asarray(ref_a, float)
        z0 = self._z0()
        ep = self.Fp @ z0 - Rp; ev = self.Fv @ z0 - Rv; ea = self.Fa @ z0 - Ra          # (N,3): error si no se hiciera nada
        q = (self.Gp.T @ (self._swp[:, None] * ep) + self.Gv.T @ (self._swv[:, None] * ev) + self.Ga.T @ (self._swa[:, None] * ea))
        q = q + self._Hc * (self.Gca_n * self.amax).T @ (self.Fca @ z0)                  # termino lineal de wc * c''^2
        H3 = None
        if self.k_perp != 1.0:
            Pp = self._perpendicular(Rp, Rv); s = self._swa * (self.k_perp - 1.0)
            q = q + self.Ga.T @ (s[:, None] * np.einsum("kij,kj->ki", Pp, ea))
            E = np.einsum("kl,km,kij->limj", self.Ga * s[:, None], self.Ga, Pp, optimize=True).reshape(3 * N, 3 * N)
            E *= 2.0 * self.esc
            Kuu3 = np.kron(self.Kuu, np.eye(3)) + E
            H3 = (np.kron(self.Pu, np.eye(3)) + E, np.linalg.inv(Kuu3))
        q = 2.0 * self.esc * q
        fv = self.Fcv @ z0 / self.vmax; fa = self.Fca @ z0 / self.amax            # (N,3) normalizados
        big = 1e20
        lo = np.stack([-np.ones((N, 3)), np.zeros((N, 3)), np.full((N, 3), -big), -1 - fv, -1 - fa])
        hi = np.stack([np.ones((N, 3)), np.full((N, 3), big), 1 - fv, np.full((N, 3), big), 1 - fa])
        xu, xs, y, it, res = self._admm(q, lo, hi, H3)
        ub = np.clip(xu, -1, 1); u0 = ub[0] * self.jmax
        u0 = np.clip(u0, (-self.amax - self.ca) / self.dt, (self.amax - self.ca) / self.dt); u0 = np.clip(u0, -self.jmax, self.jmax)     # el primer paso cumple a y jerk exactamente
        self.xu = np.vstack([ub[1:], ub[-1:]]); self.xs = np.vstack([xs[1:], xs[-1:]]); self.y = y
        self.pred_p = self.Fp @ z0 + self.Gp @ ub
        dt = self.dt; c, v, a = self.c, self.cv, self.ca                                                   # avanza el formador (jerk constante en el periodo: cubica exacta)
        cn = c + v * dt + 0.5 * a * dt ** 2 + u0 * dt ** 3 / 6; vn = v + a * dt + 0.5 * u0 * dt ** 2; an = a + u0 * dt
        self.hist = ([self.c.copy()] + self.hist)[:self.D]                                                 # c(k) pasa a ser el "c(k-1)" del siguiente periodo
        self.c, self.cv, self.ca = cn, vn, an; self.jerk = u0
        # el efector del MODELO se adelanta un periodo (el estimador lo corrige con la IMU antes del siguiente paso)
        zn = self.Phi @ z0 + np.outer(self.Gam, u0); self.p, self.pv = zn[3].copy(), zn[4].copy()
        if self.con_e: self.e = zn[5 + self.D].copy()
        self.info = dict(iter=it, rp=res[0], rd=res[1], t_ms=1e3 * (time.perf_counter() - t0))
        return self.c.copy(), self.cv.copy(), self.ca.copy()

    def escalar_paso(self, s, c_ant, cv_ant, ca_ant):
        """Deshace parte del ultimo paso de `resolver`: la consigna avanza solo la fraccion s (0..1) de lo que habia avanzado, con la velocidad y la aceleracion
        reducidas igual.  Lo usa la cascada como GOBERNADOR de velocidad articular: el MPC sigue desde la consigna frenada y vuelve a pedir lo que necesite."""
        s = float(min(max(s, 0.0), 1.0))
        self.c = c_ant + s * (self.c - c_ant); self.cv = s * self.cv; self.ca = ca_ant + s * (self.ca - ca_ant)
        return self.c.copy(), self.cv.copy(), self.ca.copy()

    def _perpendicular(self, Rp, Rv):
        """Proyector (N,3,3) sobre el plano perpendicular a la trayectoria en cada paso del horizonte. En las paradas (esquinas y final) se usa la
        dirección del paso en movimiento más cercano; si nunca hubo movimiento, todo cuenta como perpendicular."""
        n = np.linalg.norm(Rv, axis=1); mov = np.flatnonzero(n > 2.0)
        if len(mov):
            k = mov[np.argmin(np.abs(np.arange(len(n))[:, None] - mov[None, :]), axis=1)]
            T = Rv[k] / n[k, None]; self.dir_ant = T[0].copy()
        else: T = np.tile(self.dir_ant, (len(n), 1))
        return np.eye(3) - T[:, :, None] * T[:, None, :]

    def _admm(self, qu, lo, hi, H3=None):
        """ADMM (OSQP) con columnas = ejes. Bloques de restriccion: [jerk | holgura>=0 | Gv u - s | Gv u + s | Ga u]."""
        rho, sigma, alpha, ws = self.rho, 1e-6, 1.6, self.ws * self.esc
        Gv, Ga, Pu, Kinv, Kss = self.Gcv_n, self.Gca_n, self.Pu, self.Kinv, self.Kss
        xu, xs, y = self.xu.copy(), self.xs.copy(), self.y.copy()
        z = np.clip(np.stack([xu, xs, Gv @ xu - xs, Gv @ xu + xs, Ga @ xu]), lo, hi); rp = rd = np.nan; it = 0
        for it in range(1, self.maxit + 1):
            rz = rho * z - y
            rhs = sigma * xu - qu + rz[0] + Gv.T @ (rz[2] + rz[3]) + Ga.T @ rz[4]
            xtu = Kinv @ rhs if H3 is None else (H3[1] @ rhs.ravel()).reshape(rhs.shape)
            xts = (sigma * xs + rz[1] - rz[2] + rz[3]) / Kss
            gv = Gv @ xtu
            zt = np.stack([xtu, xts, gv - xts, gv + xts, Ga @ xtu])
            xu = alpha * xtu + (1 - alpha) * xu; xs = alpha * xts + (1 - alpha) * xs
            zr = alpha * zt + (1 - alpha) * z
            zn = np.clip(zr + y / rho, lo, hi); y = y + rho * (zr - zn); z = zn
            if it % 5 == 0:
                gv = Gv @ xu; Ax = np.stack([xu, xs, gv - xs, gv + xs, Ga @ xu]); rp = np.max(np.abs(Ax - z))
                Px = Pu @ xu if H3 is None else (H3[0] @ xu.ravel()).reshape(xu.shape)
                rd = max(np.max(np.abs(Px + qu + y[0] + Gv.T @ (y[2] + y[3]) + Ga.T @ y[4])), np.max(np.abs(2 * ws * xs + y[1] - y[2] + y[3])))
                if rp <= self.eps * (1 + np.max(np.abs(Ax))) and rd <= self.eps * (1 + np.max(np.abs(qu)) + np.max(np.abs(Px))): break
        return xu, xs, y, it, (rp, rd)

    def actualizar_pesos(self, **w):
        """Cambia pesos (wp, wv, wa, wj, wc, wN) y/o limites (vmax, amax, jmax) en caliente (reconstruye las matrices; ~ms)."""
        for k in ("vmax", "amax", "jmax"):
            if k in w and w[k] is not None: setattr(self, k, float(w[k]))
        for k in self.w:
            if k in w and w[k] is not None: self.w[k] = float(w[k])
        self._modelo()
        self.xu[:] = 0; self.xs[:] = 0; self.y[:] = 0


# ------------------------------------------------------------------------------------------------ referencias (setpoint)
def referencia_setpoint(p0, v0, a0, N, dt, t_desde=0.0, t_fin=None, p_lim=None):
    """Referencia del horizonte para un setpoint (posicion p0 [mm], velocidad v0 [mm/s], aceleracion a0 [mm/s^2]) por eje:
         r(t) = p0 + v0 t + 1/2 a0 t^2     (t en s desde que se aplico el setpoint; con v0 = a0 = 0 es un punto fijo)
    Devuelve (p, v, a) (N,3) para los pasos 1..N a partir de t_desde. Si t_fin (duracion) ya paso, la referencia se queda en el ultimo valor con v = a = 0."""
    p0, v0, a0 = (np.asarray(x, float) for x in (p0, v0, a0))
    t = t_desde + dt * np.arange(1, N + 1)
    if t_fin is not None and t_fin > 0:
        tt = np.minimum(t, t_fin); vivo = (t <= t_fin)[:, None]
        v = np.where(vivo, v0 + a0 * tt[:, None], 0.0); a = np.where(vivo, a0, 0.0)
        p = p0 + v0 * tt[:, None] + 0.5 * a0 * tt[:, None] ** 2
        return p, v, a
    return p0 + v0 * t[:, None] + 0.5 * a0 * t[:, None] ** 2, v0 + a0 * t[:, None], np.tile(a0, (N, 1))
