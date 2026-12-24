"""Aprendizaje por repetición: aplica a una trayectoria la corrección u(t) guardada en un .npz (t, u[N,3] en mm)
y, tras la corrida, deja referencia.csv y seguimiento.csv referidos a la trayectoria ORIGINAL (las métricas no cambian de vara)."""
import copy
import csv
import numpy as np


def corregida(tr, ruta):
    z = np.load(ruta)
    t0, u = z["t"], z["u"]
    du = np.gradient(u, t0, axis=0)
    base = tr.evaluar

    def evaluar(t):
        p, v = base(t)
        t = np.asarray(t, float)
        dp = np.stack([np.interp(t, t0, u[:, k], left=0, right=0) for k in range(3)], 1)
        dv = np.stack([np.interp(t, t0, du[:, k], left=0, right=0) for k in range(3)], 1)
        return p + dp, v + dv

    c = copy.copy(tr)
    c.evaluar = evaluar
    return c


def restaurar_referencia(carpeta, tr):
    for nombre, pref in (("referencia", ""), ("seguimiento", "ref_")):
        ruta = carpeta / f"{nombre}.csv"
        filas = list(csv.reader(ruta.open()))
        cab, datos = filas[0], filas[1:]
        if nombre == "referencia":
            (carpeta / "referencia_corregida.csv").write_text(ruta.read_text())
        t = np.array([float(f[cab.index("t_s")]) for f in datos])
        p = tr.evaluar(t)[0]
        cols = [cab.index(f"{pref}{x}_mm") for x in "xyz"]
        for fila, q in zip(datos, p):
            for i, val in zip(cols, q):
                fila[i] = repr(float(val))
        with ruta.open("w", newline="") as f:
            w = csv.writer(f); w.writerow(cab); w.writerows(datos)
