"""Artículo 2 · sintonía EN EL ROBOT de los dos controladores con el mismo criterio, las mismas figuras y el mismo presupuesto.

  J = error RMS (encoders) [mm] + 0,15 · vib_perp + 0,05 · vib_par            [m/s², 4–45 Hz]

vib = aceleración de la IMU MENOS la de la referencia, separada en la componente perpendicular a la trayectoria y la que va a lo largo de ella
(lo perpendicular cuesta el triple). Cada candidato se ejecuta por la misma vía que el experimento (ses.ejecutar).

Búsqueda: semillas -> variaciones alrededor de los 5 mejores -> los 4 mejores se repiten 3 veces y gana el de menor mediana.
Uso: python3 sintonizar_art2.py --control cascada|mpc --salida DIR --semillas semillas.json [--local 30]
     (mpc: cada candidato se corre sin y con IMU y J es la media; los pesos son comunes a las dos condiciones)"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

import identificar_art2  # noqa: F401  (aproximación en lazo abierto y exposición fija)
import identificar_motor as I
import comparador as C
from comparador import H7
from trayectoria import Trayectoria

RAIZ = Path(__file__).resolve().parents[2]
BASE_CASCADA = RAIZ / "00_base_comun/controlador_art2/ganancias_art2.json"
BASE_MPC = RAIZ / "00_base_comun/controlador_art2/mpc_efector.json"
PRUEBAS = [("cuadrado", 300), ("circulo", 200), ("hexagono", 450)]
PESO_PERP, PESO_PAR, LAT_IMU = 0.15, 0.05, 0.02
CORTE_VIB = 25.0                       # m/s² RMS: candidato rechazado

RANGOS = dict(
    cascada=dict(kpp=(4, 30, "log"), kdp=(0, 0.25, "lin"), kpv=(0.012, 0.15, "log"), kiv=(0, 1.0, "lin"), alfa=(0.35, 1.0, "lin"),
                 beta=(0.02, 0.2, "log"), slew=(20000, 60000, "lin")),
    mpc=dict(wp=(0.3, 30, "log"), wv=(0.01, 3, "log"), wa=(0.05, 10, "log"), wj=(1e-4, 1, "log"), wc=(1e-6, 0.1, "log"), wN=(1, 10, "log"),
             amax=(3000, 14000, "log"), jmax=(3e4, 6e5, "log"), sigma_a=(0.3, 8, "log"), q_a=(0.3, 6, "log"), k_perp=(2, 10, "log")))


def valor(r, u):
    a, b, tipo = r
    u = float(np.clip(u, 0, 1))
    return float(f"{a * (b / a) ** u if tipo == 'log' else a + (b - a) * u:.4g}")


def unidad(r, v):
    a, b, tipo = r
    return float(np.clip(np.log(v / a) / np.log(b / a) if tipo == "log" else (v - a) / (b - a), 0, 1))


def tabla(ruta):
    with open(ruta) as f:
        filas = list(csv.reader(f))
    return {k: np.array([float(x[i]) for x in filas[1:]]) for i, k in enumerate(filas[0])}


def medir(carpeta, tr):
    """-> dict(err, perp, par) de una pasada completa."""
    s = tabla(carpeta / "seguimiento.csv")
    m = (s["t_s"] >= 0) & (s["t_s"] <= tr.duracion)
    d = np.stack([s[f"enc_{k}_mm"] - s[f"ref_{k}_mm"] for k in "xyz"], 1)[m]
    err = float(np.sqrt(np.mean(np.sum(d ** 2, 1))))

    q = tabla(carpeta / "imu.csv")
    t = np.arange(0, tr.duracion + 0.1, 0.01)
    dentro = (q["t_s"] >= -0.05) & (q["t_s"] <= t[-1] + 0.05)
    if q["t_s"][0] > t[0] + 0.05 or q["t_s"][-1] < t[-1] - 0.05 or np.diff(q["t_s"][dentro]).max() > 0.06:
        raise RuntimeError("cobertura insuficiente de la IMU")
    a = np.stack([np.interp(t, q["t_s"], q[f"a{k}_m_s2"]) for k in "xyz"], 1)
    tg = np.arange(0, tr.duracion + 1e-9, 0.005)
    v = tr.evaluar(tg)[1]
    ref_a = np.gradient(v, 0.005, axis=0) * 1e-3
    tl = t - LAT_IMU
    a = a - np.stack([np.interp(tl, tg, ref_a[:, k], left=0, right=0) for k in range(3)], 1)
    F = np.fft.rfftfreq(len(t), 0.01)
    A = np.fft.rfft(a - a.mean(0), axis=0)
    A[(F < 4) | (F > 45)] = 0
    a = np.fft.irfft(A, len(t), axis=0)
    n = np.linalg.norm(v, axis=1)
    mov = np.flatnonzero(n > 2.0)
    k = mov[np.argmin(np.abs(np.arange(len(tg))[:, None] - mov[None, :]), axis=1)]     # en las paradas: dirección del tramo más cercano
    T = v[k] / n[k, None]
    T = np.stack([np.interp(tl, tg, T[:, i]) for i in range(3)], 1)
    T /= np.maximum(np.linalg.norm(T, axis=1), 1e-9)[:, None]
    par = np.sum(a * T, 1)
    perp = a - par[:, None] * T
    return dict(err=err, perp=float(np.sqrt(np.mean(np.sum(perp ** 2, 1)))), par=float(np.sqrt(np.mean(par ** 2))))


class Robot:
    def __init__(self, control, puerto, salida):
        self.control, self.salida = control, salida
        self.ses = I.SesionRobot(puerto, salida / "_banco")
        self.ses.igualar_limites_lazo_abierto(True)
        H7.update({k: v for k, v in json.loads(BASE_CASCADA.read_text()).items() if k != "nota"})
        self.cascada = dict(H7)
        self.ses.abrir()
        self.n = sum(1 for _ in salida.glob("p[0-9]*"))

    def recuperar(self):
        hw = self.ses.hw
        hw.parar()
        if hw.lazo:
            hw.lazo_cerrado(False)
        self.ses.comp.enlace = self.ses.enlace               # el Comparador suelta el enlace al terminar cada pasada
        info, _, err = self.ses.rehoming()
        if info is None:
            raise RuntimeError(f"homing tras un corte: {err}")

    def correr(self, g, modo):
        res_todas = []
        for fig, vel in PRUEBAS:
            tr = Trayectoria(dict(figura=fig, velocidad=vel, tamano=100, x=0, y=0, z=-350))
            self.n += 1
            ident = f"p{self.n:05d}"
            H7.clear()
            H7.update(self.cascada)
            if self.control == "cascada":
                H7.update(g)
            else:
                par = json.loads(BASE_MPC.read_text())
                par.update(g)
                C.MPC_EFECTOR_JSON = self.salida / "_candidato_mpc.json"
                C.MPC_EFECTOR_JSON.write_text(json.dumps(par))
            carpeta, res = self.ses.ejecutar(tr, modo, f"{ident} {fig} {vel}", ident, self.salida)
            if res.get("estado") != "completo":
                self.recuperar()
                return dict(corte=str(res.get("error")))
            r = medir(carpeta, tr)
            res_todas.append(r)
            if r["perp"] + r["par"] > CORTE_VIB:
                return dict(corte="vibración")
        return {k: float(np.mean([r[k] for r in res_todas])) for k in ("err", "perp", "par")}

    def evaluar(self, g):
        modos = ["pd_pi"] if self.control == "cascada" else ["mpc_sin_imu", "mpc_imu"]
        out = {}
        for modo in modos:
            r = self.correr(g, modo)
            if "corte" in r:
                return dict(J=10.0, corte=f"{modo}: {r['corte']}")
            out[modo] = r
        J = float(np.mean([r["err"] + PESO_PERP * r["perp"] + PESO_PAR * r["par"] for r in out.values()]))
        return dict(J=J, **out)

    def cerrar(self):
        hw = self.ses.hw
        hw.parar()
        if hw.lazo:
            hw.lazo_cerrado(False)
        hw.habilitar(False)
        self.ses.cerrar()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--control", required=True, choices=("cascada", "mpc"))
    ap.add_argument("--salida", required=True)
    ap.add_argument("--semillas", required=True)
    ap.add_argument("--local", type=int, default=30)
    ap.add_argument("--puerto", default="/dev/delta_stm32")
    a = ap.parse_args()
    out = Path(a.salida).resolve()
    out.mkdir(parents=True, exist_ok=True)
    rangos = RANGOS[a.control]
    semillas = json.loads(Path(a.semillas).read_text())
    rng = np.random.default_rng(20261223)
    robot = Robot(a.control, a.puerto, out)
    hechos = []
    previo = out / "evaluaciones.jsonl"                     # reanudación: lo ya medido no se repite
    if previo.exists():
        hechos = [json.loads(x) for x in previo.read_text().splitlines()]
        hechos = [h for h in hechos if h["fase"] != "repite"]
        rng = np.random.default_rng(20261223 + len(hechos))
    f = open(previo, "a")

    def probar(g, fase):
        r = robot.evaluar(g)
        hechos.append(dict(fase=fase, g=g, r=r))
        f.write(json.dumps(hechos[-1]) + "\n")
        f.flush()
        det = r.get("corte") or "  ".join(f"{m}: err {v['err']:.3f} perp {v['perp']:.2f} par {v['par']:.2f}" for m, v in r.items() if m != "J")
        print(f"{len(hechos):3d} {fase:7s} J {r['J']:.3f}  {det}", flush=True)
        return r

    try:
        for g in semillas[sum(h["fase"] == "semilla" for h in hechos):]:
            probar({k: g[k] for k in rangos}, "semilla")
        for _ in range(a.local - sum(h["fase"] == "local" for h in hechos)):
            mejores = sorted(hechos, key=lambda h: h["r"]["J"])[:5]
            padre = mejores[rng.integers(len(mejores))]["g"]
            probar({k: valor(rangos[k], unidad(rangos[k], padre[k]) + rng.normal(0, 0.08)) for k in rangos}, "local")
        rep = []
        for h in sorted(hechos, key=lambda h: h["r"]["J"])[:4]:
            rs = [probar(h["g"], "repite") for _ in range(3)]
            rep.append(dict(J=float(np.median([r["J"] for r in rs])), g=h["g"], repeticiones=rs))
        mejor = min(rep, key=lambda x: x["J"])
        (out / "resultado.json").write_text(json.dumps(dict(criterio=dict(peso_perp=PESO_PERP, peso_par=PESO_PAR), pruebas=PRUEBAS, elegido=mejor, finalistas=rep), indent=1))
        print("ELEGIDO J", round(mejor["J"], 3), json.dumps(mejor["g"]), flush=True)
    finally:
        f.close()
        robot.cerrar()
