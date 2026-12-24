#!/usr/bin/env python3
"""Genera y congela los planes de la Fase 4 (pruebas 02 y 04) en protocolo/. Orden aleatorio con semilla fija."""
import csv, hashlib, random
from pathlib import Path
R = Path(__file__).resolve().parents[2] / "protocolo"
def escribir(nombre, filas, campos):
    p = R / nombre
    with p.open("w", newline="") as f:
        w = csv.DictWriter(f, campos); w.writeheader(); w.writerows(filas)
    (R / (nombre + ".sha256")).write_text(hashlib.sha256(p.read_bytes()).hexdigest() + "  " + nombre + "\n")
    print(nombre, len(filas), "corridas")
rnd = random.Random(20261220)
# 02: círculo R50, 20 vueltas seguidas; 2 velocidades × 2 modos × 3 réplicas = 12
f02 = [dict(modo=m, v_mm_s=v, replica=r, vueltas=20, z_mm=-350) for m in ("abierto", "cerrado") for v in (300, 450) for r in (1, 2, 3)]
rnd.shuffle(f02)
escribir("plan_fase4_02_vueltas.csv", [dict(id=f"P02_{i+1:03d}", orden=i + 1, **f) for i, f in enumerate(f02)], ["id", "orden", "modo", "v_mm_s", "replica", "vueltas", "z_mm"])
# 04: ISO 9283, 5 puntos, 30 ciclos = 6 bloques de 5 ciclos (la pasada no puede pasar de 120 s) × 2 velocidades × 2 modos = 24
f04 = [dict(modo=m, v_mm_s=v, bloque=b, ciclos=5, espera_s=1.0, z_mm=-350) for m in ("abierto", "cerrado") for v in (100, 300) for b in range(1, 7)]
rnd.shuffle(f04)
escribir("plan_fase4_04_iso9283.csv", [dict(id=f"P04_{i+1:03d}", orden=i + 1, **f) for i, f in enumerate(f04)], ["id", "orden", "modo", "v_mm_s", "bloque", "ciclos", "espera_s", "z_mm"])

# 03: estrés de velocidad, círculo R50 × 5 vueltas, v = 500…950 mm/s (paso 50; 7650–14500 pasos/s, firmware MAX_SPS 15000), 2 modos × 3 réplicas = 60.
# Orden: por réplica, velocidad ascendente; en cada escalón el orden de los modos es aleatorio (semilla fija). Umbral 200 cuentas, ventana del firmware 300.
f03 = []
for r in (1, 2, 3):
    for v in range(500, 951, 50):
        ms = ["abierto", "cerrado"]; rnd.shuffle(ms)
        f03 += [dict(modo=m, v_mm_s=v, replica=r, vueltas=5, z_mm=-350) for m in ms]
escribir("plan_fase4_03_estres.csv", [dict(id=f"P03_{i+1:03d}", orden=i + 1, **f) for i, f in enumerate(f03)], ["id", "orden", "modo", "v_mm_s", "replica", "vueltas", "z_mm"])

# 05: diagnóstico de la brecha cámara–encoders (exposición fija). Círculo R50 × 3 vueltas, solo lazo cerrado, 3 velocidades × 2 exposiciones (6 y 2 ms; 1 ms no se detecta con la luz actual) × 3 réplicas = 18.
# Hipótesis a contrastar: si la brecha (redondez del círculo por cámara) es desenfoque por movimiento, baja al acortar la exposición; si es física, no cambia.
f05 = [dict(modo="cerrado", v_mm_s=v, exp_100us=e, replica=r, vueltas=3, z_mm=-350) for v in (100, 300, 450) for e in (60, 20) for r in (1, 2, 3)]
rnd.shuffle(f05)
escribir("plan_fase4_05_exposicion.csv", [dict(id=f"P05_{i+1:03d}", orden=i + 1, **f) for i, f in enumerate(f05)], ["id", "orden", "modo", "v_mm_s", "exp_100us", "replica", "vueltas", "z_mm"])

# 06: verificación en la misma sesión de que la brecha depende de la exposición. Círculo R50 × 2 vueltas, solo cerrado, 4 velocidades × exposición {automática (0), 6 ms fijos (60)} × 3 réplicas = 24, intercaladas al azar.
f06 = [dict(modo="cerrado", v_mm_s=v, exp_100us=e, replica=r, vueltas=2, z_mm=-350) for v in (100, 200, 300, 450) for e in (0, 60) for r in (1, 2, 3)]
rnd.shuffle(f06)
escribir("plan_fase4_06_exposicion_auto_vs_fija.csv", [dict(id=f"P06_{i+1:03d}", orden=i + 1, **f) for i, f in enumerate(f06)], ["id", "orden", "modo", "v_mm_s", "exp_100us", "replica", "vueltas", "z_mm"])
