"""Cinemática del robot Delta de 3 GDL — SIN MuJoCo (solo numpy). Es lo que necesita la Raspberry Pi para mover el robot físico.

  delta_ik(P, p)        cinemática INVERSA   P (m) -> theta (3,) rad          (None si no es alcanzable)
  delta_fk(theta, p)    cinemática DIRECTA   theta (3,) rad -> P (m)          (analítica, 3 esferas; None si no hay ensamblaje)
  punto_permitido(P)    IK + codos + efector (±30°) + z_max + tope del sensor: ¿puede el robot estar ahí?
  codo_delta(P, th, p)  ángulos de las varillas (psi, beta, tilt) y si cumplen los límites
  puntos_brazos(P, th)  los 9 puntos (pivote, codo, rótula del efector) de cada brazo, para dibujar el robot
  rango_articular(lim)  rango de ángulos de motor que se usa en todo el espacio de trabajo (límites suaves del firmware)

Convención (igual que MATLAB y que el resto del proyecto):
  P = posición del TCP RELATIVA al centro de la base; z = 0 en el plano de los pivotes de los motores y z NEGATIVA hacia abajo.
  theta (MATLAB): 0 = brazo horizontal, + = hacia abajo.     theta_mj = theta - THETA0   (lo que usa delta_fisico.py: 0 = pose de ensamblaje)
  Pose de ensamblaje / homing con home_deg = 0:  theta = THETA0 en los 3 brazos,  P = (0, 0, -0.2136).

Las funciones delta_ik, codo_delta y punto_permitido son COPIA EXACTA de delta_sim.py del proyecto de MuJoCo (mismos resultados);
delta_fk es nueva y se valida contra la IK (pruebas/probar_cinematica.py).
"""
import math
import numpy as np


# ---------- parámetros (extraídos del CAD) ----------
class P_:
    pass


p = P_()
p.Rb = 0.086                    # radio base (centro -> eje motor)   [m]
p.L1 = 0.137746                  # bíceps                              [m]
p.L2 = 0.340                     # antebrazo (rótula a rótula)         [m]
p.Re = 0.0255                  # radio efector (centro -> rótulas)   [m]
p.phi = np.radians([60.0, -60.0, 180.0])   # arm1, arm2, arm3 (orden del MJCF y del cableado de los motores)
PHI_NORMAL = (60.0, -60.0, 180.0)
PHI_ESPEJO = (-60.0, 60.0, 180.0)


def montaje(espejo_y=False):
    """Dónde está cada brazo en el robot REAL.  Normal: el brazo 1 (motor 1) en +60 deg, el 2 en -60 deg, el 3 en 180 deg (el modelo).
    espejo_y=True: los brazos 1 y 2 están al revés (brazo 1 en -60 deg, brazo 2 en +60 deg): es el robot reflejado respecto al eje X.
    Con el montaje equivocado todo funciona menos el sentido de Y (X y Z salen bien, Y sale invertida).  Se cambia en robot_config.json
    («espejo_y») y vale para todo: IK, FK, dibujo del robot, límites y puntos del pick & place."""
    p.phi = np.radians(PHI_ESPEJO if espejo_y else PHI_NORMAL)
    return p.phi


THETA0 = -0.606926               # theta MATLAB cuando theta_mj = 0 (brazo 34.8° hacia ARRIBA: pose de ensamblaje = sensor con home_deg 0)

# límites (idénticos a robot_delta_demo.m, SECCIÓN 1)
#   codo_modo 'horizontal' = solo el giro lateral beta de las varillas limitado a +-30 deg
#   z_max = -0.2 -> se conserva solo la zona azul (parte baja) del espacio de trabajo
lim_opts = dict(codo_vert_lim=[-30, 30], efector_vert_lim=[-30, 30],
                codo_modo='horizontal', codo_psi_lim=None,
                z_max=-0.2, z_min=None)


def theta_a_mj(theta): return np.asarray(theta, float) - THETA0
def mj_a_theta(theta_mj): return np.asarray(theta_mj, float) + THETA0


# ---------- restricciones ----------
def punto_permitido(P, lim=None):
    """Equivalente a inverse_kinematics_delta_lim.m: IK + codos + efector + z_max/z_min.
    -> (theta | None, ok_por_brazo(3,) bool, psi, beta)"""
    lim = lim_opts if lim is None else lim
    P = np.asarray(P, float).ravel()
    th = delta_ik(P, p)
    if th is None: return None, np.zeros(3, bool), np.full(3, np.nan), np.full(3, np.nan)
    psi, beta, tilt, ok, _, _ = codo_delta(P, th, p, lim)
    if lim.get('z_max') is not None and P[2] > lim['z_max']: ok = np.zeros(3, bool)
    if lim.get('z_min') is not None and P[2] < lim['z_min']: ok = np.zeros(3, bool)
    tl = lim.get('theta_lim_deg')      # (min, max) del ángulo de motor [deg, convención MATLAB]; None = sin límite
    if tl is not None:
        dg = np.degrees(th)
        if np.any(dg < tl[0]) or np.any(dg > tl[1]): ok = np.zeros(3, bool)
    return th, ok, psi, beta


def _chk_lim(lim, modo, psi, beta, tilt):
    modo = modo.lower()
    if modo in ('horizontal', 'lateral'):
        return (beta >= lim[0]) & (beta <= lim[1])
    if modo == 'plano':
        return (psi >= lim[0]) & (psi <= lim[1]) & (beta >= lim[0]) & (beta <= lim[1])
    return tilt <= max(abs(lim[0]), abs(lim[1]))          # 'cono'


def codo_delta(P, theta, p, lim_opts=None):
    """-> psi, beta, tilt, ok, ok_codo, ok_ef  (vectores de 3, grados)"""
    P = np.asarray(P, float).ravel(); theta = np.asarray(theta, float).ravel()
    psi = np.zeros(3); beta = np.zeros(3); tilt = np.zeros(3)
    for i in range(3):
        r = np.array([np.cos(p.phi[i]), np.sin(p.phi[i]), 0.0])
        t = np.array([-np.sin(p.phi[i]), np.cos(p.phi[i]), 0.0])
        best, v = np.inf, np.array([0, 0, -1.0])
        for s in (1, -1):
            J = (p.Rb + p.L1 * np.cos(theta[i])) * r + np.array([0, 0, -s * p.L1 * np.sin(theta[i])])
            vv = P + p.Re * r - J
            e = abs(np.linalg.norm(vv) - p.L2)
            if e < best: best, v = e, vv
        if best > 1e-4:
            print(f"[codo_delta] brazo {i+1}: |antebrazo| difiere de L2 en {best:.2e} m")
        u = v / np.linalg.norm(v)
        psi[i] = np.degrees(np.arctan2(u @ r, abs(u[2])))
        beta[i] = np.degrees(np.arcsin(np.clip(u @ t, -1, 1)))
        tilt[i] = np.degrees(np.arccos(min(1.0, abs(u[2]))))
    ok_c = np.ones(3, bool); ok_e = np.ones(3, bool)
    if lim_opts:
        modo = lim_opts.get('codo_modo', 'cono')
        if lim_opts.get('codo_vert_lim') is not None:
            ok_c = _chk_lim(lim_opts['codo_vert_lim'], modo, psi, beta, tilt)
        if lim_opts.get('codo_psi_lim') is not None:
            l = lim_opts['codo_psi_lim']; ok_c = ok_c & (psi >= l[0]) & (psi <= l[1])
        if lim_opts.get('efector_vert_lim') is not None:
            ok_e = _chk_lim(lim_opts['efector_vert_lim'], modo, psi, beta, tilt)
    return psi, beta, tilt, ok_c & ok_e, ok_c, ok_e


# ---------- cinemática inversa ----------
def delta_ik(P, p):
    """theta (3,) en convención MATLAB (+ hacia abajo). Devuelve None si no es alcanzable."""
    P = np.asarray(P, float).ravel(); th = np.zeros(3)
    for i in range(3):
        r = np.array([np.cos(p.phi[i]), np.sin(p.phi[i]), 0.0])
        t = np.array([-np.sin(p.phi[i]), np.cos(p.phi[i]), 0.0])
        d = P + p.Re * r - p.Rb * r                 # desde el pivote hasta el centro de la rótula del efector
        x, y, z = d @ r, d @ t, d[2]                # y = componente fuera de plano
        rho2 = p.L2 ** 2 - y ** 2                   # radio de la esfera proyectado al plano del brazo
        if rho2 < 0: return None
        # circunferencia del brazo: (x - L1 c)^2 + (z + L1 s)^2 = rho2   (s>0 => baja)
        # -> A c + B s = C
        A, B = -2 * x * p.L1, 2 * z * p.L1
        C = rho2 - x ** 2 - z ** 2 - p.L1 ** 2
        R = np.hypot(A, B)
        if R < abs(C) or R == 0: return None
        th[i] = np.arctan2(B, A) - np.arccos(C / R)   # rama "codo hacia afuera"
        alt = np.arctan2(B, A) + np.arccos(C / R)
        th[i] = min((th[i], alt), key=lambda a: abs(np.arctan2(np.sin(a), np.cos(a))))
        th[i] = np.arctan2(np.sin(th[i]), np.cos(th[i]))
    return th


# ---------- cinemática directa (analítica) ----------
def _r_hat(i, par):
    return np.array([math.cos(par.phi[i]), math.sin(par.phi[i]), 0.0])


def delta_fk(theta, par=None):
    """Posición del TCP P (m) para unos ángulos de motor theta (3,) en convención MATLAB. Analítica: es la intersección de 3 esferas.

    Cada antebrazo de longitud L2 une la rótula del bíceps J_i con la rótula del efector  P + Re*r_i.  Restando Re*r_i a J_i,
    el TCP está a distancia L2 de los tres puntos  C_i = (Rb - Re + L1 cos th_i) r_i + (0, 0, -L1 sin th_i).
    De las dos soluciones (una por encima y otra por debajo del plano de los C_i) se toma la de abajo (el efector cuelga).
    Devuelve None si las tres esferas no se cortan (ángulos que no se pueden ensamblar)."""
    par = p if par is None else par
    th = np.asarray(theta, float).ravel()
    C = [(par.Rb - par.Re + par.L1 * math.cos(th[i])) * _r_hat(i, par) + np.array([0.0, 0.0, -par.L1 * math.sin(th[i])]) for i in range(3)]
    ex = C[1] - C[0]; d = float(np.linalg.norm(ex))
    if d < 1e-12: return None
    ex = ex / d
    v = C[2] - C[0]; i_ = float(ex @ v); ey = v - i_ * ex; j_ = float(np.linalg.norm(ey))
    if j_ < 1e-12: return None
    ey = ey / j_; ez = np.cross(ex, ey)
    x = 0.5 * d                                              # radios iguales: el plano medio entre C1 y C2
    y = (i_ * i_ + j_ * j_) / (2.0 * j_) - (i_ / j_) * x
    z2 = par.L2 ** 2 - x * x - y * y
    if z2 < 0.0: return None
    z = math.sqrt(z2); base = C[0] + x * ex + y * ey
    P1, P2 = base + z * ez, base - z * ez
    return P1 if P1[2] < P2[2] else P2


def fk_newton(theta, par=None):
    """FK numérica (Newton sobre delta_ik): solo para comprobar delta_fk en las pruebas."""
    par = p if par is None else par
    theta = np.asarray(theta, float); P = np.array([0.0, 0.0, -0.25])
    for _ in range(60):
        t0 = delta_ik(P, par)
        if t0 is None: return None
        r = t0 - theta
        if np.linalg.norm(r) < 1e-12: break
        J = np.zeros((3, 3))
        for j in range(3):
            dP = np.zeros(3); dP[j] = 1e-6; t1 = delta_ik(P + dP, par)
            if t1 is None: return None
            J[:, j] = (t1 - t0) / 1e-6
        P = P - np.linalg.solve(J, r)
    return P


def fk_mj(theta_mj):
    """TCP (m) para ángulos theta_mj (rad, 0 = pose de ensamblaje / sensor con home_deg 0), como los entrega delta_fisico.Fisico."""
    return delta_fk(np.asarray(theta_mj, float) + THETA0)


# ---------- para dibujar el robot ----------
def puntos_brazos(P, theta, par=None):
    """-> array (3, 3, 3):  [brazo][pivote del motor, codo (rótula del bíceps), rótula del efector][x, y, z] en m."""
    par = p if par is None else par
    P = np.asarray(P, float).ravel(); th = np.asarray(theta, float).ravel(); out = np.zeros((3, 3, 3))
    for i in range(3):
        r = _r_hat(i, par)
        out[i, 0] = par.Rb * r
        out[i, 1] = (par.Rb + par.L1 * math.cos(th[i])) * r + np.array([0.0, 0.0, -par.L1 * math.sin(th[i])])
        out[i, 2] = P + par.Re * r
    return out


# ---------- rango articular del espacio de trabajo ----------
def rango_articular(lim, dxy=0.02, dz=0.02, xy=0.25, zmin=-0.50):
    """Barre una rejilla del espacio de trabajo (IK + codos + efector + z_max + tope) y devuelve (lo, hi): el mínimo y el máximo de
    theta_mj de cada motor entre los puntos válidos, incluyendo siempre el 0 (el sensor). Con ellos delta_fisico.Fisico.iniciar()
    fija los límites suaves del firmware.   Mismo barrido que sim_area.calcular_area del proyecto de MuJoCo."""
    zmax = lim.get('z_max') if lim.get('z_max') is not None else -0.10
    xs = np.arange(-xy, xy + 1e-9, dxy); zs = np.arange(zmin, zmax + 1e-9, dz)
    lo = np.zeros(3); hi = np.zeros(3); n = 0
    for z in zs:
        for x in xs:
            for y in xs:
                th, ok, _, _ = punto_permitido(np.array([x, y, z]), lim)
                if th is not None and ok.all():
                    t = th - THETA0; lo = np.minimum(lo, t); hi = np.maximum(hi, t); n += 1
    return lo, hi, n
