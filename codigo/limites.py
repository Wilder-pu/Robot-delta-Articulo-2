"""Límites del Delta: ¿puede la punta estar en este punto?, borde del espacio de trabajo y limitador del modo manual.

  razon(P, lim)            None si P (m, relativo al centro de la base) es alcanzable; si no, (clave, texto del motivo)
  Espacio(lim, z, lift)    borde del espacio de trabajo en el plano z (el polígono que se dibuja en la vista de planta)
  lim_step(p, v, J, ...)   un paso del limitador del modo manual (el punto persigue al cursor con velocidad y aceleración acotadas)
  construir_lim(cfg)       los límites del robot real (los de siempre + el tope del final de carrera)

"fuera de límites" = el punto no cumple ALGUNA de las restricciones de cinematica.punto_permitido:
   * la cinemática inversa no tiene solución (los brazos no llegan),
   * el codo (varillas) o el efector pasan de +-30 deg,      * z > z_max,
   * (robot real) el brazo tendría que subir por encima del final de carrera (theta_lim_deg).
"""
import math
import numpy as np
import cinematica as ds

PASOS_JOG = [0.5, 1.0, 2.0, 5.0, 10.0, 20.0]                                                                          # mm por pulsación
JOG_A = 0.5                                                                                                          # m/s^2 del modo manual
ZMIN = -0.46                                                                                                         # TCP: por debajo el espacio de trabajo se encoge
Z_REF = -0.40                                                                                                        # plano (z del TCP) en el que se dibuja el borde del alcance
Z_SEGURA = Z_REF + 0.02                                                                                              # altura del TCP para moverse en horizontal con holgura


# ------------------------------------------------------------------ comprobación exacta de un punto
def razon(P, lim):
    """None si P (m, relativo al centro de la base) es alcanzable; si no, (clave, detalle)."""
    th, ok, psi, beta = ds.punto_permitido(P, lim)
    if th is None or not np.all(np.isfinite(th)): return ("alcance", "los brazos no llegan hasta ahí (sin solución de cinemática inversa)")
    if ok.all(): return None
    if lim.get('z_max') is not None and P[2] > lim['z_max']: return ("zmax", f"z demasiado alta (z <= {lim['z_max']:.2f} m)")
    tl = lim.get('theta_lim_deg')
    if tl is not None:
        dg = np.degrees(th)
        if np.any(dg < tl[0]) or np.any(dg > tl[1]):
            return ("sensor", "un brazo tendría que subir más allá del final de carrera / bajar más de 165 deg")
    lo, hi = lim['codo_vert_lim']; b = [i + 1 for i in range(3) if not ok[i]]
    return ("codo", f"las varillas del brazo {','.join(map(str, b))} pasarían de {lo:+d}/{hi:+d} deg")


def dentro(P, lim):
    th, ok, _, _ = ds.punto_permitido(P, lim)
    return th is not None and bool(ok.all()) and bool(np.all(np.isfinite(th)))


# ------------------------------------------------------------------ borde del espacio de trabajo en un plano
class Espacio:
    """Borde polar r(phi) del espacio de trabajo en el plano z (y en z+lift): primer punto, saliendo del centro, que deja de ser
    alcanzable.  Es solo para DIBUJAR el alcance; el veredicto de cada movimiento siempre es la comprobación exacta (razon)."""
    def __init__(self, lim, z, lift=0.0, nang=240, paso=0.006, rmax=0.34):
        self.lim, self.z, self.lift = lim, float(z), float(lift)
        self.zs = [self.z] + ([self.z + lift] if lift > 0 else [])
        self.nang = nang; self.ang = np.linspace(-np.pi, np.pi, nang, endpoint=False)
        self.paso, self.rmax = paso, rmax
        self.centro_ok = all(dentro([0.0, 0.0, zz], lim) for zz in self.zs)
        self.r = np.zeros(nang)
        if self.centro_ok:
            prev = 0.0
            for i, a in enumerate(self.ang):
                u = np.array([math.cos(a), math.sin(a)])
                self.r[i] = min(self._radio(u, zz, prev) for zz in self.zs); prev = self.r[i]
        self.poly = np.c_[self.r * np.cos(self.ang), self.r * np.sin(self.ang)]

    def _radio(self, u, z, prev):
        P = lambda r: np.array([r * u[0], r * u[1], z])
        r0 = 0.0
        if prev > 0.03:                                            # salida rápida: empezar cerca del borde vecino si ese tramo es alcanzable
            c = 0.8 * prev
            if dentro(P(c), self.lim) and dentro(P(0.5 * c), self.lim): r0 = c
        r = r0
        while r < self.rmax:
            rn = min(r + self.paso, self.rmax)
            if not dentro(P(rn), self.lim):
                lo, hi = r, rn
                for _ in range(9):
                    mid = 0.5 * (lo + hi)
                    if dentro(P(mid), self.lim): lo = mid
                    else: hi = mid
                return lo
            r = rn
        return self.rmax


# ------------------------------------------------------------------ modo manual
def lim_step(p, v, J, dt, vmax, amax):
    """Un paso del limitador del modo manual: el punto p (con velocidad v) persigue el objetivo J con |v| <= vmax y |a| <= amax,
    frenando a tiempo (el MPC / limitador articular de después lo suaviza aún más). -> (p, v)"""
    e = J - p; dist = float(np.linalg.norm(e)); nv = float(np.linalg.norm(v))
    if dist < 1e-6 and nv < 1e-5: return J.copy(), np.zeros(3)
    u = e / dist if dist > 1e-12 else np.zeros(3)
    ab = 0.5 * amax                                                          # frena con 0.5*amax: margen para que dv por tick < amax*dt
    vdes = u * min(vmax, ab * (math.sqrt(dt * dt + 2.0 * dist / ab) - dt))  # v tal que, tras avanzar un tick a esa v y frenar con ab, se para justo en J
    dv = vdes - v; n = float(np.linalg.norm(dv))
    if n > amax * dt: dv = dv * (amax * dt / n)
    v2 = v + dv; p2 = p + v2 * dt
    if float(np.dot(J - p2, e)) <= 0 or (dist < 1e-4 and float(np.linalg.norm(v2)) < 1.5 * amax * dt): return J.copy(), np.zeros(3)     # llegó
    return p2, v2


def construir_lim(cfg):
    """Límites del robot real: los de siempre + el tope del sensor (el brazo no puede subir más allá del final de carrera)."""
    lim = dict(ds.lim_opts)
    if cfg is not None and cfg.tope: lim['theta_lim_deg'] = (float(np.degrees(ds.THETA0) + cfg.home_deg.max() - 0.3), 165.0)
    return lim
