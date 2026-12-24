"""Trayectorias de prueba para el efector (mm): circulo, estrella, corazon, infinito, cuadrado y linea, recorridas a velocidad constante.

Cada una es un camino geometrico cerrado (o abierto) en el plano XY a z constante. `perfil()` lo recorre a la velocidad pedida con una aceleracion tangencial
limitada, frenando donde la curvatura lo exige (v <= sqrt(a_lat / curvatura): en las esquinas y puntas) y se repite `reps` veces; arranca y termina en reposo.
`Trayectoria.ref(k, n)` entrega la referencia (posicion, velocidad, aceleracion) de los pasos k+1..k+n (lo que ve el MPC en su horizonte).

Tamano por defecto (se escala con `escala`):  circulo R = 50 mm;  estrella R = 55 mm;  corazon ~ 90 mm de ancho;  infinito 110 x 55 mm;  cuadrado 80 mm;  linea 100 mm.
"""
import math
import numpy as np

DT = 0.02
NOMBRES = ("circulo", "estrella", "corazon", "infinito", "cuadrado", "linea")
PREDEFINIDAS = {                                   # lo que pidio el proyecto: R = 50 mm a 0.08 y 0.25 m/s, estrella 0.20, corazon 0.12, infinito 0.15, 5 repeticiones
    "circulo_lento": dict(nombre="circulo", vel=80.0, reps=5), "circulo_rapido": dict(nombre="circulo", vel=250.0, reps=5),
    "estrella": dict(nombre="estrella", vel=200.0, reps=5), "corazon": dict(nombre="corazon", vel=120.0, reps=5), "infinito": dict(nombre="infinito", vel=150.0, reps=5),
}


def _cerrar(P):
    P = np.asarray(P, float)
    return P if np.allclose(P[0], P[-1]) else np.vstack([P, P[0]])


def _densificar(V, paso=0.5):
    """Polilinea con vertices V (M,2) -> puntos cada ~paso mm."""
    out = [V[0]]
    for a, b in zip(V[:-1], V[1:]):
        n = max(1, int(math.ceil(np.linalg.norm(b - a) / paso)))
        for j in range(1, n + 1): out.append(a + (b - a) * j / n)
    return np.array(out)


def _redondear(P, radio, paso=0.5):
    """Redondea las esquinas de una curva cerrada densa promediando con una ventana de ~radio mm de largo."""
    P = P[:-1]; n = len(P); w = max(1, int(round(radio / paso)))
    ext = np.vstack([P[-w:], P, P[:w]]); k = np.ones(2 * w + 1) / (2 * w + 1)
    S = np.stack([np.convolve(ext[:, i], k, mode="valid") for i in range(2)], axis=1)
    return np.vstack([S, S[0]])


def camino(nombre, escala=1.0):
    """Curva (M,2) en mm centrada en el origen, cerrada (el ultimo punto = el primero) salvo la linea."""
    s = float(escala); t = np.linspace(0, 2 * math.pi, 1441)
    if nombre == "circulo":
        R = 50.0 * s; return np.stack([R * np.cos(t), R * np.sin(t)], axis=1)
    if nombre == "infinito":                      # lemniscata de Gerono: x = a cos t, y = (a/2) sin 2t
        a = 55.0 * s; return np.stack([a * np.cos(t), 0.5 * a * np.sin(2 * t)], axis=1)
    if nombre == "corazon":
        x = 16 * np.sin(t) ** 3; y = 13 * np.cos(t) - 5 * np.cos(2 * t) - 2 * np.cos(3 * t) - np.cos(4 * t)
        k = 2.8 * s; return np.stack([k * x, k * (y - 2.5)], axis=1)          # 32 x 30 unidades -> ~90 mm
    if nombre in ("estrella", "cuadrado"):
        if nombre == "estrella":
            R, r = 55.0 * s, 55.0 * s * 0.42; V = []
            for i in range(10):
                ang = math.pi / 2 + i * math.pi / 5; rr = R if i % 2 == 0 else r; V.append([rr * math.cos(ang), rr * math.sin(ang)])
        else:
            h = 40.0 * s; V = [[-h, -h], [h, -h], [h, h], [-h, h]]
        V = _cerrar(np.array(V)); D = _densificar(V); return _redondear(D, 3.0 * s)
    if nombre == "linea":
        L = 100.0 * s; return np.array([[-L / 2, 0.0], [L / 2, 0.0]])
    raise ValueError(f"trayectoria desconocida: {nombre} (usa {', '.join(NOMBRES)})")


def perfil(P, vel, amax, reps=1, a_lat=None, paso_s=None):
    """Recorre la curva P (M,2 o M,3 en mm) `reps` veces a velocidad `vel` [mm/s], aceleracion tangencial <= amax [mm/s^2] y lateral <= a_lat
    (por defecto = amax). Devuelve (t, S, Xs) con t [s], arco S [mm] y la posicion en esos instantes (K,dim). Arranca y termina con v = 0."""
    P = np.asarray(P, float); cerrado = np.allclose(P[0], P[-1])
    if reps > 1 and cerrado: P = np.vstack([P] + [P[1:]] * (reps - 1))
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1); S = np.concatenate([[0.0], np.cumsum(seg)])
    # curvatura por diferencias sobre la curva remuestreada a paso constante de arco
    paso = paso_s or 1.0; sg = np.arange(0.0, S[-1] + paso * 0.5, paso); sg[-1] = min(sg[-1], S[-1])
    X = np.stack([np.interp(sg, S, P[:, i]) for i in range(P.shape[1])], axis=1)
    d1 = np.gradient(X, paso, axis=0); d2 = np.gradient(d1, paso, axis=0)
    kap = np.linalg.norm(d2, axis=1)
    kap = np.convolve(np.pad(kap, 3, mode="edge"), np.ones(7) / 7, mode="valid")
    al = amax if a_lat is None else a_lat
    vl = np.minimum(vel, np.sqrt(al / np.maximum(kap, 1e-9)))
    vl[0] = vl[-1] = 0.0
    v2 = vl ** 2
    for i in range(1, len(v2)): v2[i] = min(v2[i], v2[i - 1] + 2 * amax * paso)              # aceleracion hacia delante
    for i in range(len(v2) - 2, -1, -1): v2[i] = min(v2[i], v2[i + 1] + 2 * amax * paso)     # frenado hacia atras
    v = np.sqrt(v2); vm = 0.5 * (v[1:] + v[:-1])
    dt_i = paso / np.maximum(vm, 1e-3); dt_i[0] = 2 * paso / max(v[1], 1e-3) if v[1] > 0 else dt_i[0]
    t = np.concatenate([[0.0], np.cumsum(dt_i)])
    return t, sg, X


class Trayectoria:
    """Trayectoria muestreada cada DT s lista para el MPC.  centro [x, y] mm, z [mm] (altura del TCP)."""
    def __init__(self, nombre, vel=100.0, reps=1, escala=1.0, centro=(0.0, 0.0), z=-250.0, amax=1500.0, dt=DT, rodear=True):
        self.nombre, self.vel, self.reps, self.escala, self.centro, self.z, self.dt = nombre, float(vel), int(reps), float(escala), tuple(centro), float(z), dt
        P2 = camino(nombre, escala)
        t, s, X = perfil(P2, self.vel, amax, reps)
        n = int(math.floor(t[-1] / dt)) + 1; tt = np.arange(n + 1) * dt; tt = np.minimum(tt, t[-1])
        xy = np.stack([np.interp(tt, t, X[:, 0]), np.interp(tt, t, X[:, 1])], axis=1)
        # (K,3) en mm: se suaviza ligeramente (ventana de 5 muestras) solo para derivar velocidad y aceleracion con poco ruido numerico
        P = np.column_stack([xy[:, 0] + centro[0], xy[:, 1] + centro[1], np.full(len(tt), float(z))])
        self.P = P; self.t = tt
        self.V = np.gradient(P, dt, axis=0); self.A = np.gradient(self.V, dt, axis=0)
        k = np.ones(5) / 5
        self.V = np.stack([np.convolve(np.pad(self.V[:, i], 2, mode="edge"), k, mode="valid") for i in range(3)], axis=1)
        self.A = np.stack([np.convolve(np.pad(self.A[:, i], 4, mode="edge"), np.ones(9) / 9, mode="valid") for i in range(3)], axis=1)
        self.K = len(P); self.duracion = float(tt[-1]); self.longitud = float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1)))

    def ref(self, k, n):
        """Referencia de los pasos k+1 .. k+n (indices de muestra; pasados el final se queda en el ultimo punto con v = a = 0). -> (p, v, a) (n,3)."""
        idx = np.minimum(np.arange(k + 1, k + n + 1), self.K - 1); fin = (np.arange(k + 1, k + n + 1) >= self.K - 1)[:, None]
        return self.P[idx], np.where(fin, 0.0, self.V[idx]), np.where(fin, 0.0, self.A[idx])

    def punto(self, k):
        k = int(min(max(k, 0), self.K - 1)); return self.P[k].copy(), self.V[k].copy(), self.A[k].copy()

    def inicio(self): return self.P[0].copy()

    def muestras(self, cada=0.05):
        """Puntos del camino (mm) para validarlo contra el espacio de trabajo."""
        paso = max(1, int(round(cada / self.dt))); return self.P[::paso]


def desde_nombre(nombre, centro, z, **kw):
    """Acepta los nombres de PREDEFINIDAS ('circulo_lento', ...) o de camino ('circulo' + vel, reps)."""
    d = dict(PREDEFINIDAS[nombre]) if nombre in PREDEFINIDAS else dict(nombre=nombre)
    d.update({k: v for k, v in kw.items() if v is not None})
    return Trayectoria(d.pop("nombre"), centro=centro, z=z, **d)


# --------------------------------------------------------------------------------------------- metricas
def metricas(t, ref, real, a_imu=None, a_ref=None):
    """ref, real (K,3) [mm] (misma malla de tiempo t [s]); a_imu / a_ref (K,3) [m/s^2]. -> dict con errores del efector."""
    e = np.linalg.norm(np.asarray(real) - np.asarray(ref), axis=1)
    m = dict(rms_mm=float(np.sqrt(np.mean(e ** 2))), max_mm=float(e.max()), medio_mm=float(e.mean()), p95_mm=float(np.percentile(e, 95)),
             duracion_s=float(t[-1] - t[0]) if len(t) > 1 else 0.0)
    if a_imu is not None and len(a_imu) == len(t):
        a = np.asarray(a_imu, float)
        if a_ref is not None: a = a - 1e-3 * np.asarray(a_ref, float)          # la aceleracion que NO es la de la referencia = vibracion
        m["vib_rms"] = float(np.sqrt(np.mean(np.sum(a ** 2, axis=1))))           # m/s^2
    return m
