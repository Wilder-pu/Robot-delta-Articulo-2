"""¿La IMU aporta algo sobre la posición del efector (la que ve la cámara) que los encoders no digan ya?  No mueve el robot.
Se compara la desviación PERPENDICULAR a la trayectoria (así los errores de tiempo de la cámara casi no pesan).
  A) estimadores físicos: encoders; filtro de Kalman del MPC (con y sin IMU); doble integral de la IMU (pasa-altos).
  B) modelo lineal aprendido en una sesión y probado en la otra, con variables de encoders y con variables de encoders + IMU.
Uso: python3 analisis/estimacion_imu/estudio.py"""
import csv, json, sys
from pathlib import Path
import numpy as np, pandas as pd
from scipy.interpolate import CubicSpline
from scipy.signal import savgol_filter, butter, sosfiltfilt

RAIZ = Path(__file__).resolve().parents[2]; sys.path.insert(0, str(RAIZ / "codigo"))
from estimador import EstimadorEfector
PAR = json.load(open(RAIZ / "00_base_comun/controlador_art2/mpc_efector.json"))
DT = .01; RETRASOS = range(-6, 7, 2)                     # variables del modelo: -60..+60 ms
CORTES = (1.0, 2.0, 4.0)                                 # pasa-altos de la doble integral [Hz]

def kalman(t, P, a, sigma):
    """El estimador del MPC, repetido a 50 Hz sobre los encoders grabados. P [mm], a [m/s²] o None."""
    e = EstimadorEfector(.02, PAR["fn_hz"], PAR["zeta"], sigma, PAR["q_a"], retardo_imu=PAR["retardo_imu"]); e.reiniciar(P[0] * 1e-3)
    return np.array([e.actualizar(p * 1e-3, None if a is None else a[k])[0] for k, p in enumerate(P)]) * 1e3

def corrida(d, dur):
    s = pd.read_csv(d / "seguimiento.csv").drop_duplicates("t_s"); c = pd.read_csv(d / "camara.csv").dropna(); im = pd.read_csv(d / "imu.csv").drop_duplicates("t_s")
    t0 = json.load(open(d / "resumen.json"))["inicio_referencia_unix_s"]
    t = np.arange(max(s.t_s.iloc[0], 0), min(s.t_s.iloc[-1], dur + .3), DT)
    enc = CubicSpline(s.t_s, s[["enc_x_mm", "enc_y_mm", "enc_z_mm"]].values)
    E = enc(t)[:, :2]; V = savgol_filter(E, 11, 3, 1, DT, axis=0); A = savgol_filter(E, 11, 3, 2, DT, axis=0) * 1e-3; J = savgol_filter(E, 15, 4, 3, DT, axis=0) * 1e-6
    imu = np.column_stack([np.interp(t, im.t_s, im[k]) for k in ("ax_m_s2", "ay_m_s2")])
    # retraso de la cámara y traslación, ajustados solo con los encoders
    tc = c.t_unix_s.values - t0; C = c[["x_mm", "y_mm"]].values
    def resid(L, q):
        m = (tc - L > .05) & (tc - L < dur - .05); r = C[m] - np.column_stack([np.interp(tc[m] - L, t, q[:, i]) for i in (0, 1)]); return m, r - r.mean(0)
    L = min(np.arange(.10, .301, .002), key=lambda L: np.median(np.sum(resid(L, E)[1] ** 2, 1)))
    m = resid(L, E)[0]; u = tc[m] - L
    vel = np.column_stack([np.interp(u, t, V[:, i]) for i in (0, 1)]); rap = np.linalg.norm(vel, axis=1)
    n = np.column_stack([-vel[:, 1], vel[:, 0]]) / np.maximum(rap, 1e-9)[:, None]
    def normal(x): return np.sum(n * np.column_stack([np.interp(u, t, x[:, i]) for i in (0, 1)]), axis=1)
    def error(q): return np.sum(n * resid(L, q)[1], axis=1)
    # A) estimadores físicos
    P50 = s[["enc_x_mm", "enc_y_mm", "enc_z_mm"]].values; ts = s.t_s.values
    a3 = np.column_stack([np.interp(ts, im.t_s, im[k]) for k in ("ax_m_s2", "ay_m_s2", "az_m_s2")])
    est = {"encoders": E}
    for nombre, a, sg in (("Kalman sin IMU", None, PAR["sigma_a"]), ("Kalman con IMU (sigma 3,83)", a3, PAR["sigma_a"]), ("Kalman con IMU (sigma 0,6)", a3, .6)):
        p = kalman(ts, P50, a, sg); est[nombre] = np.column_stack([np.interp(t, ts, p[:, i]) for i in (0, 1)])
    dobles = {}
    for fc in CORTES:
        sos = butter(3, fc, "highpass", fs=1 / DT, output="sos")
        x = sosfiltfilt(sos, imu - A, axis=0)
        for _ in range(2): x = sosfiltfilt(sos, np.cumsum(x, axis=0) * DT, axis=0)
        dobles[fc] = x * 1e3; est[f"encoders + doble integral IMU > {fc:g} Hz (no causal)"] = E + dobles[fc]
    A_err = {k: error(q) for k, q in est.items()}
    # B) variables del modelo aprendido (todas proyectadas sobre la normal)
    base = []
    for k in RETRASOS:
        base += [normal(np.roll(x, k, axis=0)) for x in (V * 1e-2, A, J)]
    pos = np.column_stack([np.interp(u, t, E[:, i]) for i in (0, 1)]) / 50
    for f in (np.ones(len(u)), pos[:, 0], pos[:, 1], pos[:, 0] ** 2, pos[:, 0] * pos[:, 1], pos[:, 1] ** 2):
        base += [n[:, 0] * f, n[:, 1] * f]
    con = [normal(np.roll(imu, k, axis=0)) for k in RETRASOS] + [normal(dobles[fc]) for fc in CORTES]
    y = A_err["encoders"]; ok = (rap > 20) & (np.abs(y) < 5)
    Xb = np.column_stack(base)[ok]; Xi = np.column_stack(con)[ok]
    return ({k: v[ok] for k, v in A_err.items()}, y[ok] - y[ok].mean(), Xb - Xb.mean(0), Xi - Xi.mean(0), L,
            np.corrcoef(A.ravel(), imu.ravel())[0, 1])

filas = []
for ses in (1, 2):
    for r in csv.DictReader(open(RAIZ / f"protocolo/plan_experimento_s{ses}.csv")):
        d = RAIZ / f"01_controladores/experimento_final/sesion_{ses}" / r["id"]
        dur = json.load(open(d / "resumen.json"))["trayectoria"]["duracion_s"]
        filas.append((ses, int(r["v_mm_s"]), r["modo"], *corrida(d, dur), r["figura"]))
rms = lambda x: float(np.sqrt(np.mean(np.square(x))))
vel = sorted({f[1] for f in filas}); L = ["# ¿La IMU mejora la estimación de la posición del efector?", "",
    f"{len(filas)} corridas del experimento. Error = distancia perpendicular entre lo que ve la cámara y la estimación, RMS en mm (media de las corridas).",
    f"Retraso de cámara ajustado: mediana {1e3 * np.median([f[7] for f in filas]):.0f} ms. Comprobación de ejes: correlación IMU frente a aceleración de encoders = {np.median([f[8] for f in filas]):.2f} (mediana).", "",
    "## A) Estimadores físicos", "", "| Estimador | " + " | ".join(f"{v} mm/s" for v in vel) + " | Todas |", "|---" * (len(vel) + 2) + "|"]
for k in filas[0][3]:
    e = [(f[1], rms(f[3][k] - f[3][k].mean())) for f in filas]
    L.append(f"| {k} | " + " | ".join(f"{np.mean([x for w, x in e if w == v]):.3f}" for v in vel) + f" | {np.mean([x for _, x in e]):.3f} |")
def ajustar(tr, con, lam):
    X = np.vstack([np.hstack([f[5], f[6]]) if con else f[5] for f in tr]); y = np.concatenate([f[4] for f in tr]); s = X.std(0) + 1e-9; Z = X / s
    return np.linalg.solve(Z.T @ Z + lam * np.eye(Z.shape[1]), Z.T @ y) / s
res = {}
for nombre, con in (("solo encoders", False), ("encoders + IMU", True)):
    out = []
    for prueba in (1, 2):
        tr = [f for f in filas if f[0] != prueba]; w = ajustar(tr, con, 10.0)
        out += [(f[1], rms(f[4] - (np.hstack([f[5], f[6]]) if con else f[5]) @ w), rms(f[4])) for f in filas if f[0] == prueba]
    res[nombre] = np.array(out)
L += ["", "## B) Modelo lineal aprendido en una sesión y probado en la otra", "", "| Modelo | " + " | ".join(f"{v} mm/s" for v in vel) + " | Todas |", "|---" * (len(vel) + 2) + "|"]
def fila(n, a, col): return f"| {n} | " + " | ".join(f"{a[a[:, 0] == v, col].mean():.3f}" for v in vel) + f" | {a[:, col].mean():.3f} |"
L.append(fila("sin modelo (encoders)", res["solo encoders"], 2))
L += [fila(f"modelo con {k}", v, 1) for k, v in res.items()]
dif = res["solo encoders"][:, 1] - res["encoders + IMU"][:, 1]
boot = np.random.default_rng(1).choice(dif, (5000, len(dif))).mean(1)
L += ["", f"Mejora por añadir la IMU: {dif.mean():+.4f} mm [IC 95 % {np.percentile(boot, 2.5):+.4f}, {np.percentile(boot, 97.5):+.4f}]; mejora en {np.mean(dif > 0):.0%} de las corridas.", "",
      "## Alcance", "- La cámara da 30 cuadros/s: no ve lo que ocurre por encima de 15 Hz, incluido el modo de 19,5 Hz.",
      "- Solo X e Y, y solo la desviación perpendicular a la trayectoria (no el retraso a lo largo de ella).", ""]
# C) ¿de dónde sale la mejora del modelo?  (columnas: 3 variables x 7 retrasos = 21 dinámicas; después 12 de posición)
def probar(cols, grupo, con=False):
    out = []
    for g in sorted({grupo(f) for f in filas}):
        tr = [(*f[:5], f[5][:, cols], f[6], *f[7:]) for f in filas if grupo(f) != g]; w = ajustar(tr, con, 10.0)
        for f in filas:
            if grupo(f) == g:
                X = np.hstack([f[5][:, cols], f[6]]) if con else f[5][:, cols]; out.append((f[1], rms(f[4] - X @ w), rms(f[4])))
    return np.array(out)
todo, posicion, dinamica = slice(None), slice(21, None), slice(0, 21)
L += ["## C) Origen de la mejora y prueba con figuras no vistas", "", "| Modelo | " + " | ".join(f"{v} mm/s" for v in vel) + " | Todas |", "|---" * (len(vel) + 2) + "|"]
por_sesion = lambda f: f[0]; por_figura = lambda f: f[9]
L += [fila("solo posición (calibración/geometría), otra sesión", probar(posicion, por_sesion), 1),
      fila("solo velocidad, aceleración y jerk, otra sesión", probar(dinamica, por_sesion), 1),
      fila("encoders, figura no vista", probar(todo, por_figura), 1),
      fila("encoders + IMU, figura no vista", probar(todo, por_figura, True), 1), ""]
(Path(__file__).parent / "RESULTADO.md").write_text("\n".join(L), encoding="utf-8"); print("\n".join(L))
