"""Genera el plan factorial del Artículo 1 con orden aleatorio reproducible y lo guarda (con su huella SHA-256) en protocolo/.
Uso: python3 plan_factorial.py [--semilla 20261216] [--replicas 4] [--sesiones 2] [--cargas 0]"""
import argparse
import csv
import hashlib
import itertools
import random
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--semilla", type=int, default=20261216)
ap.add_argument("--replicas", type=int, default=4)
ap.add_argument("--sesiones", type=int, default=2)
ap.add_argument("--cargas", type=int, nargs="+", default=[0])
ap.add_argument("--salida", default=str(Path(__file__).resolve().parents[2] / "protocolo" / "plan_corridas.csv"))
a = ap.parse_args()

modos, figuras, vels = ["abierto", "cerrado"], ["circulo_R50", "cuadrado_100", "hexagono_100", "estrella_R50"], list(range(100, 451, 50))
filas = []
for ses in range(1, a.sesiones + 1):
    celdas = [(m, f, v, c, r) for m, f, v, c in itertools.product(modos, figuras, vels, a.cargas) for r in range(1, a.replicas + 1)]
    random.Random(a.semilla + ses).shuffle(celdas)
    for orden, (m, f, v, c, r) in enumerate(celdas, 1):
        filas.append(dict(id=f"S{ses}_{orden:03d}", sesion=ses, orden=orden, modo=m, figura=f, v_mm_s=v, carga_g=c, replica=r, z_mm=-350, tipo="analisis"))
out = Path(a.salida)
out.parent.mkdir(parents=True, exist_ok=True)
with open(out, "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(filas[0]))
    w.writeheader()
    w.writerows(filas)
h = hashlib.sha256(out.read_bytes()).hexdigest()
(out.parent / (out.name + ".sha256")).write_text(f"{h}  {out.name}\n")
print(f"{len(filas)} corridas -> {out}\nsha256 {h}")
