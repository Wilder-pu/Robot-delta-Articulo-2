"""Estimador del efector: funde los ENCODERS (posicion cartesiana de la consigna que ejecutan los motores) con la ACELERACION de la IMU.

Los encoders dicen donde estan los brazos -> cinematica directa -> c (posicion de los brazos, sin flexion de la estructura).  El efector de verdad (donde
esta la IMU) es p, que se mueve respecto de c por la flexibilidad:
        p'' = wn^2 (c - p) - 2 zeta wn p'
La IMU mide  y = p'' + b + ruido  (b = sesgo).  Con c conocida (encoders) y y medida, un FILTRO DE KALMAN por eje de estado [p, p', b] estima la posicion y la
velocidad REALES del efector y su aceleracion filtrada:   y = wn^2 (c - p) - 2 zeta wn p' + b   es la ecuacion de medida (observa p y p' a traves de la dinamica).

Sin IMU (o con la IMU caida) el estimador devuelve p = c: el MPC sigue funcionando solo con los encoders (la cascada no depende de la IMU para ser segura).
"""
import numpy as np
from mpc_delta import discretizar


class EstimadorEfector:
    def __init__(self, dt=0.02, fn_hz=6.0, zeta=0.15, sigma_a=0.10, q_a=2.0, q_b=1e-3, retardo_imu=0):
        """sigma_a [m/s^2]: ruido de la IMU (incluye error de modelo); q_a [m/s^2]: aceleracion no modelada (perturbacion); q_b: deriva del sesgo [m/s^2 / sqrt(s)].
        Todo en UNIDADES SI (m, m/s, m/s^2). Los 3 ejes se filtran con el mismo modelo."""
        self.L = int(retardo_imu)                     # periodos de retraso de la medida de la IMU respecto a los encoders
        self.dt = dt; self.wn = 2 * np.pi * fn_hz; self.zeta = zeta; self.sig = sigma_a; self.qa = q_a; self.qb = q_b
        wn, ze = self.wn, zeta
        Ae = np.array([[0, 1.0], [-wn ** 2, -2 * ze * wn]]); Be = np.array([0.0, wn ** 2])
        self.Pe, self.Ge = discretizar(Ae, Be, dt)
        F = np.eye(3); F[:2, :2] = self.Pe; self.F = F
        self.G = np.array([self.Ge[0], self.Ge[1], 0.0])
        h = dt
        Q = np.zeros((3, 3)); g = np.array([h * h / 2, h]); Q[:2, :2] = q_a ** 2 * np.outer(g, g) * 1.0; Q[2, 2] = (q_b ** 2) * dt
        self.Q = Q + np.diag([1e-12, 1e-12, 0.0])
        self.H0 = np.array([-wn ** 2, -2 * ze * wn, 1.0])
        self.reiniciar(np.zeros(3))

    def reiniciar(self, c):
        self.cola = []
        c = np.asarray(c, float)
        self.x = np.zeros((3, 3)); self.x[:, 0] = c                        # (eje, [p, p', b])
        self.P = np.array([np.diag([1e-6, 1e-4, 0.05 ** 2]) for _ in range(3)])
        self.c_ant = c.copy(); self.a_f = np.zeros(3); self.innov = np.zeros(3); self.n = 0

    def actualizar(self, c, a_imu=None):
        """c: posicion de los brazos (FK de los encoders) [m] (3,). a_imu: aceleracion lineal medida [m/s^2] (3,) en el marco del robot, o None (sin IMU).
        Devuelve (p, v) del efector estimados [m, m/s] y guarda la aceleracion filtrada en self.a_f."""
        c = np.asarray(c, float)
        if self.L:
            self.cola.append(c.copy()); self.cola = self.cola[-(self.L + 1):]; c = self.cola[0]
        cm = 0.5 * (c + self.c_ant)               # la entrada varia linealmente dentro del periodo: se usa su valor medio
        for e in range(3):
            x = self.F @ self.x[e] + self.G * cm[e]
            P = self.F @ self.P[e] @ self.F.T + self.Q
            if a_imu is not None:
                H = self.H0; yhat = float(H @ x) + self.wn ** 2 * c[e]
                S = float(H @ P @ H) + self.sig ** 2; K = (P @ H) / S; r = float(a_imu[e]) - yhat
                x = x + K * r; P = (np.eye(3) - np.outer(K, H)) @ P; self.innov[e] = r
            self.x[e] = x; self.P[e] = 0.5 * (P + P.T)
        self.c_ant = c.copy(); self.n += 1
        x = self.x.copy()
        if self.L:                                             # adelanta la estimación (de hace L periodos) hasta ahora
            for i in range(len(self.cola) - 1):
                x = x @ self.F.T + np.outer(0.5 * (self.cola[i] + self.cola[i + 1]), self.G)
            c = self.cola[-1]
        p = x[:, 0].copy(); v = x[:, 1].copy()
        self.a_f = self.wn ** 2 * (c - p) - 2 * self.zeta * self.wn * v        # aceleracion del efector segun el estado estimado
        return p, v

    @property
    def sesgo(self): return self.x[:, 2].copy()
