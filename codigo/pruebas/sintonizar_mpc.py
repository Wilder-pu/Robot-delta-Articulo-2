"""Artículo 2 · sintonía del MPC del efector DESDE CERO en un simulador con lo medido:
  consigna -> encoders: 2 periodos de retardo + filtro de 22 ms (identificado de identificacion_mpc_v2, con la cascada v2)
  encoders -> efector: modo de 19,5 Hz, zeta 0,15 (imu_01_art2)
  IMU: retardo 20 ms, ruido 0,6 m/s² a 100 Hz, sesgo -0,2 en Z
Usa las mismas clases MPCEfector y EstimadorEfector que el robot. Los pesos son COMUNES a las dos condiciones (con y sin IMU).
Uso: OPENBLAS_NUM_THREADS=1 python3 sintonizar_mpc.py --salida DIR [--n 240]"""
import argparse, json, sys
from multiprocessing import Pool
from pathlib import Path
import numpy as np

COD = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(COD), str(COD / "PRUEBAS_CONTORLADORES")]
from mpc_efector import MPCEfector
from estimador import EstimadorEfector
from mpc_delta import discretizar
from trayectoria import Trayectoria

DT, SUB = 0.02, 10
PLANTA = dict(D=2, a=0.41, fn=19.5, zeta=0.15, lat_imu=0.02, ruido=0.6, sesgo=(0.0, 0.0, -0.2), ruido_enc=0.02)
FIJOS = dict(retardo=2, tau_i=0.0224, fn_hz=19.5, zeta=0.15, retardo_imu=1, vmax=500.0, desfase=4)
CASOS = [("circulo", 200), ("cuadrado", 300), ("hexagono", 450), ("estrella", 450)]
PESO_PERP, PESO_PAR = 0.15, 0.05               # mismo criterio que sintonizar_art2.py
LAZO = Path(__file__).resolve().parents[2] / "00_base_comun/controlador_art2/lazo_mpc.json"   # identificar_lazo_mpc.py
if LAZO.exists():
    _l = json.loads(LAZO.read_text())
    PLANTA.update(D=_l["D"], a=_l["a"]); FIJOS.update(retardo=_l["D"], tau_i=_l["tau_i"])


def referencia(figura, v):
    tr = Trayectoria(dict(figura=figura, velocidad=v, tamano=100, x=0, y=0, z=-350))
    t = np.arange(int(np.ceil((tr.duracion + 0.5) / DT)) + 1) * DT
    p, ref_v = tr.evaluar(t)
    return t, p, ref_v, np.gradient(ref_v, DT, axis=0), tr.duracion


def simular(par, figura, vel, usar_imu, planta=PLANTA, semilla=1):
    q = dict(FIJOS, **par)
    rng = np.random.default_rng(semilla)
    t, rp, rv, ra, dur = referencia(figura, vel)
    mpc = MPCEfector(dt=DT, N=int(q["N"]), fn_hz=q["fn_hz"], zeta=q["zeta"], retardo=q["retardo"], tau_i=q["tau_i"], vmax=q["vmax"], amax=q["amax"],
                     jmax=q["jmax"], wp=q["wp"], wv=q["wv"], wa=q["wa"], wj=q["wj"], wc=q["wc"], wN=q["wN"], k_perp=q.get("k_perp", 1.0))
    est = EstimadorEfector(dt=DT, fn_hz=q["fn_hz"], zeta=q["zeta"], sigma_a=q["sigma_a"], q_a=q["q_a"], retardo_imu=q["retardo_imu"])
    P0 = rp[0]
    mpc.reiniciar(P0); est.reiniciar(P0 * 1e-3)
    h = DT / SUB
    wn = 2 * np.pi * planta["fn"]
    Pe, Ge = discretizar(np.array([[0, 1.0], [-wn ** 2, -2 * planta["zeta"] * wn]]), np.array([0.0, wn ** 2]), h)
    x = np.c_[P0, np.zeros(3)].T                       # [p, v] por eje
    enc, cola = P0.copy(), [P0.copy() for _ in range(planta["D"] + 1)]
    lat = int(round(planta["lat_imu"] / h))
    acel = [np.zeros(3)] * (lat + 1)
    lecturas, P, E = [], [], []
    for j in range(len(t)):
        imu = np.mean(lecturas, axis=0) if (usar_imu and lecturas) else None
        enc_m = enc + rng.normal(0, planta["ruido_enc"], 3)
        pe, ve = est.actualizar(enc_m * 1e-3, imu)
        mpc.fijar_efector(pe * 1e3, ve * 1e3, e=enc_m)
        idx = np.clip(j - q["desfase"] + np.arange(1, int(q["N"]) + 1), 0, len(t) - 1)
        c, _, _ = mpc.resolver(rp[idx], rv[idx], ra[idx])
        cola.append(c.copy()); cd0, cd1 = cola[0], cola[1]; cola.pop(0)      # consigna retrasada D periodos, interpolada
        a = planta["a"]
        e0 = enc.copy()
        e1 = a * e0 + (1 - a) * cd0
        lecturas = []
        for i in range(SUB):
            u = e0 + (e1 - e0) * (i + 0.5) / SUB
            x = Pe @ x + np.outer(Ge, u)
            ac = wn ** 2 * (u - x[0]) - 2 * planta["zeta"] * wn * x[1]
            acel.append(ac * 1e-3); acel.pop(0)
            if i % (SUB // 2) == SUB // 2 - 1:
                lecturas.append(acel[0] + rng.normal(0, planta["ruido"], 3) + planta["sesgo"])
            P.append(x[0].copy()); E.append(u.copy())
        enc = e1
    P = np.array(P)                                     # efector real cada 2 ms
    tf = np.arange(1, len(P) + 1) * h - 4 * DT          # tiempo en el reloj de la referencia (el estado k corresponde a t[k-4])
    m = (tf >= 0) & (tf <= dur)
    R = np.c_[[np.interp(tf, t, rp[:, k]) for k in range(3)]].T
    err = float(np.sqrt(np.mean(np.sum((P - R)[m] ** 2, axis=1))))
    m2 = (tf >= 0) & (tf <= dur + 0.3)
    acc = np.diff(P, 2, axis=0) / h ** 2 * 1e-3
    ti = tf[1:-1]; mi = m2[1:-1]; ti = ti[mi]
    tr = Trayectoria(dict(figura=figura, velocidad=vel, tamano=100, x=0, y=0, z=-350))
    tg = np.arange(0, dur + 1e-9, 0.005); v = tr.evaluar(tg)[1]
    ref_a = np.gradient(v, 0.005, axis=0) * 1e-3
    y = acc[mi] - np.stack([np.interp(ti, tg, ref_a[:, k], left=0, right=0) for k in range(3)], 1)
    F = np.fft.rfftfreq(len(y), h)
    Y = np.fft.rfft(y - y.mean(0), axis=0)
    Y[(F < 4) | (F > 45)] = 0
    y = np.fft.irfft(Y, n=len(y), axis=0)
    n = np.linalg.norm(v, axis=1); mov = np.flatnonzero(n > 2.0)
    k = mov[np.argmin(np.abs(np.arange(len(tg))[:, None] - mov[None, :]), axis=1)]
    T = v[k] / n[k, None]
    T = np.stack([np.interp(ti, tg, T[:, i]) for i in range(3)], 1); T /= np.maximum(np.linalg.norm(T, axis=1), 1e-9)[:, None]
    par = np.sum(y * T, 1); perp = y - par[:, None] * T
    return err, float(np.sqrt(np.mean(np.sum(perp ** 2, 1)))), float(np.sqrt(np.mean(par ** 2)))


def evaluar(par, planta=PLANTA, casos=CASOS):
    r = {}
    for imu in (False, True):
        v = np.array([simular(par, f, s, imu, planta) for f, s in casos])
        r["imu" if imu else "sin"] = dict(err=float(v[:, 0].mean()), perp=float(v[:, 1].mean()), par=float(v[:, 2].mean()))
    J = np.mean([x["err"] + PESO_PERP * x["perp"] + PESO_PAR * x["par"] for x in r.values()])
    return dict(J=float(J), **r)


def azar(rng):
    lg = lambda a, b: float(10 ** rng.uniform(np.log10(a), np.log10(b)))
    return dict(N=int(rng.choice([15, 25, 35])), wp=lg(0.3, 30), wv=lg(0.01, 3), wa=lg(0.05, 10), wj=lg(1e-4, 1), wc=lg(1e-6, 1e-1),
                wN=lg(1, 10), amax=lg(1000, 12000), jmax=lg(3e4, 6e5), sigma_a=lg(0.3, 8), q_a=lg(0.3, 6), k_perp=lg(2, 10))


def _uno(par):
    return par, evaluar(par)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--salida", required=True); ap.add_argument("--n", type=int, default=240)
    a = ap.parse_args()
    out = Path(a.salida); out.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(0)
    with Pool(4) as pool:
        res = pool.map(_uno, [azar(rng) for _ in range(a.n)])
        res.sort(key=lambda r: r[1]["J"])
        # segunda ronda: alrededor de los 8 mejores
        nuevos = []
        for par, _ in res[:8]:
            for _ in range(12):
                q = {k: (v if k == "N" else float(v * 10 ** rng.normal(0, 0.15))) for k, v in par.items()}
                q["k_perp"] = float(np.clip(q["k_perp"], 2, 10))
                nuevos.append(q)
        res += pool.map(_uno, nuevos)
    res.sort(key=lambda r: r[1]["J"])
    # robustez de los 6 mejores ante errores de modelo
    robustez = []
    for par, r in res[:6]:
        peor = []
        for cambio in (dict(fn=16.0), dict(fn=23.0), dict(zeta=0.08), dict(D=3), dict(D=1), dict(ruido=1.2), dict(lat_imu=0.035)):
            peor.append((evaluar(par, dict(PLANTA, **cambio), CASOS[1:])["J"], str(cambio)))
        robustez.append(dict(par=par, nominal=r, peor=max(peor), media=float(np.mean([x[0] for x in peor]))))
        print(f"J nominal {r['J']:.3f}  media perturbada {robustez[-1]['media']:.3f}  peor {max(peor)[0]:.3f} {max(peor)[1]}", flush=True)
    el = min(robustez, key=lambda x: x["nominal"]["J"] + x["media"])
    # semillas para la sintonía en el robot: los 12 mejores con N común (el N del elegido)
    sem = [dict(FIJOS, **p) for p, _ in res if p["N"] == el["par"]["N"]][:12]
    json.dump(sem, open(out / "semillas.json", "w"), indent=0)
    json.dump(dict(planta=PLANTA, fijos=FIJOS, elegido=el, robustez=robustez, todos=[dict(par=p, **r) for p, r in res]), open(out / "sintonia.json", "w"), indent=1)
    print("ELEGIDO", json.dumps(el, indent=1))
