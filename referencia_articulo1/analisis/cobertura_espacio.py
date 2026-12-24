"""Cobertura de la exploración manual del espacio de trabajo (guía en vivo para el operador).

Lee uno o varios encoders_crudos.csv / encoders_en_vivo.csv, calcula la FK y, por franjas de 20 mm en Z y sectores de 30°,
indica dónde todavía no se llegó cerca del borde del modelo (rótulas a ±LIM_ROTULA°, el valor observado en la primera exploración).

Uso:  python3 analisis/cobertura_espacio.py CSV [CSV ...]
"""
import csv
import math
from pathlib import Path
import sys

import numpy as np

ARTICULO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ARTICULO / "codigo"))
sys.path.insert(0, str(ARTICULO / "analisis"))

import cinematica as ds  # noqa: E402
from delta_fisico import robot_defaults  # noqa: E402
import limites as LIM  # noqa: E402
from espacio_trabajo import configurar  # noqa: E402

DZ, NSEC, LIM_ROTULA, FRACCION = 20.0, 12, 34.0, 0.85


def puntos(rutas, cfg):
    c = []
    for r in rutas:
        with open(r) as f:
            c += [(int(x["c1"]), int(x["c2"]), int(x["c3"])) for x in csv.DictReader(f)]
    c = np.unique(np.array(c, float), axis=0)
    P = [ds.fk_mj(cfg.de_cuentas(x)) for x in c]
    return np.array([np.asarray(p) * 1000 for p in P if p is not None and np.all(np.isfinite(p))])


def main():
    cfg = configurar(robot_defaults())
    lim = LIM.construir_lim(cfg)
    lim["codo_vert_lim"] = lim["efector_vert_lim"] = [-LIM_ROTULA, LIM_ROTULA]
    P = puntos(sys.argv[1:], cfg)
    az = {f"M{i+1}": math.degrees(a) % 360 for i, a in enumerate(ds.p.phi)}

    def hacia(grados):
        d = {m: min(abs(grados - a), 360 - abs(grados - a)) for m, a in az.items()}
        m = min(d, key=d.get)
        return f"hacia {m}" if d[m] <= 30 else "entre " + " y ".join(sorted(d, key=d.get)[:2])

    print(f"{len(P)} posiciones distintas. Z de {P[:, 2].min():.0f} a {P[:, 2].max():.0f} mm. "
          f"Azimut de los motores: {', '.join(f'{m} {a:.0f}°' for m, a in az.items())}.")
    ang = (np.degrees(np.arctan2(P[:, 1], P[:, 0])) % 360)
    r = np.hypot(P[:, 0], P[:, 1])
    faltan_total = 0
    for zhi in np.arange(-220, -460, -DZ):
        zlo = zhi - DZ
        zc = (zlo + zhi) / 2
        e = LIM.Espacio(lim, zc / 1000, nang=NSEC * 4)
        if not e.centro_ok:
            continue
        m = (P[:, 2] >= zlo) & (P[:, 2] < zhi)
        falta = []
        for k in range(NSEC):
            a0, a1 = k * 360 / NSEC, (k + 1) * 360 / NSEC
            sel = m & (ang >= a0) & (ang < a1)
            amid = (a0 + a1) / 2
            rm = e.r[np.argmin(np.abs(((np.degrees(e.ang) % 360) - amid + 180) % 360 - 180))] * 1000
            alcanzado = r[sel].max() if sel.any() else 0
            if alcanzado < FRACCION * rm:
                falta.append(f"{a0:.0f}–{a1:.0f}° ({hacia(amid)}: llegaste a {alcanzado:.0f} de ~{rm:.0f} mm)")
        faltan_total += len(falta)
        estado = "completo" if not falta else f"faltan {len(falta)} de {NSEC} direcciones"
        print(f"\nz {zlo:.0f} a {zhi:.0f} mm: {m.sum()} puntos, {estado}")
        for f in falta:
            print("   -", f)
    print(f"\nTotal de direcciones por cubrir: {faltan_total}")


if __name__ == "__main__":
    main()
