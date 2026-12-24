"""Artículo 1 · Paso 0.3: cuentas por vuelta del encoder contra el ángulo real del brazo, medido con un celular fijo al brazo.

El robot NO se mueve solo: se deshabilitan los drivers y el operador gira el brazo a mano. Solo importa el CAMBIO de ángulo del
celular (su montaje no necesita estar alineado con el eje; el eje del motor debe ser horizontal).
Por cada motor: en cada posición se pulsa Enter (se toma la mediana de ~0,5 s de las cuentas) y se escriben x, y y z del «Acelerómetro con g»
de phyphox (m/s², separados por espacio; z es opcional). El ángulo es atan2(x, y); |g| y z sirven para validar el montaje.
«f» termina el motor, «x» borra la última.
Salida (carpeta --salida): puntos.csv, resultado.json. Ajuste: ángulo = a + b·cuentas  →  cuentas/vuelta = 360 / |b|.
Uso: python3 medir_ppr_celular.py --salida ../../00_base_comun/encoder_ppr/ppr_01 [--motores 1 2 3] [--puerto /dev/delta_stm32]
"""
import argparse
import csv
import json
from datetime import datetime, timezone
from pathlib import Path
import sys

import numpy as np

CODIGO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(CODIGO), str(CODIGO / "PRUEBAS_CONTORLADORES")]
from comparador import Comparador  # noqa: E402


def ajustar(cuentas, grados):
    """Regresión grados = a + b·cuentas. Devuelve cuentas/vuelta con su incertidumbre (1 sigma) y los residuos."""
    c, g = np.asarray(cuentas, float), np.unwrap(np.radians(grados)) * 180 / np.pi
    A = np.c_[np.ones_like(c), c]
    (a, b), *_ = np.linalg.lstsq(A, g, rcond=None)
    res = g - A @ np.array([a, b])
    n = len(c)
    s2 = float(res @ res) / max(n - 2, 1)
    sb = float(np.sqrt(s2 / np.sum((c - c.mean()) ** 2))) if n > 2 else float("nan")
    cpr = 360.0 / abs(b)
    return dict(n=n, grados_por_cuenta=float(b), cuentas_por_vuelta=float(cpr), sigma_cuentas_por_vuelta=float(cpr * sb / abs(b)),
                rango_grados=float(g.max() - g.min()), rms_residuo_grados=float(np.sqrt(np.mean(res ** 2))),
                max_residuo_grados=float(np.abs(res).max()), residuos_grados=np.round(res, 3).tolist())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--puerto", default="/dev/delta_stm32")
    ap.add_argument("--salida", required=True)
    ap.add_argument("--motores", type=int, nargs="+", default=[1, 2, 3])
    a = ap.parse_args()
    salida = Path(a.salida).resolve()
    salida.mkdir(parents=True, exist_ok=True)
    comp = Comparador(a.puerto, salida=salida / "_banco")
    hw = comp._conectar([])
    filas, resultado = [], {}
    try:
        hw.consultar_version()
        hw.estado()
        if hw.activo or hw.lazo or hw.paro_seg:
            raise RuntimeError("STM32 en movimiento, en lazo cerrado o con alarma.")
        input("SUJETA los brazos con la mano: al pulsar Enter se deshabilitan los drivers y pueden caer. ")
        hw.habilitar(False)
        if hw.ena:
            raise RuntimeError("Los drivers siguen habilitados.")
        print("Drivers deshabilitados.\n")
        for m in a.motores:
            print(f"=== Motor {m}: celular fijo a ese brazo. Gira a mano y detente en cada posición (ida y vuelta). ===")
            pts = []
            while True:
                c = hw.encoders()["c"]
                s = input(f"[{len(pts)} pts] cuentas M{m} = {c[m - 1]:.0f}.  Enter = tomar, f = terminar motor, x = borrar última: ").strip().lower()
                if s == "f":
                    break
                if s == "x":
                    if pts:
                        print("borrada", pts.pop())
                    continue
                cs = np.median([hw.encoders()["c"] for _ in range(50)], axis=0)
                try:
                    v = [float(t) for t in input("   phyphox x y [z] (m/s²): ").replace(",", ".").split()]
                    if len(v) not in (2, 3):
                        raise ValueError
                except ValueError:
                    print("   escribe 2 o 3 números (x y [z]); se descarta")
                    continue
                ax, ay, az = v[0], v[1], (v[2] if len(v) == 3 else 0.0)
                ang = float(np.degrees(np.arctan2(ax, ay)))
                g = float(np.sqrt(ax * ax + ay * ay + az * az))
                aviso = ""
                if len(v) == 3 and abs(az) > 0.5:
                    aviso += f"  ¡|z|={abs(az):.2f}>0,5: celular inclinado o eje no horizontal!"
                if abs(g - 9.81) > 0.3:
                    aviso += f"  ¡|g|={g:.2f} lejos de 9,81: celular en movimiento o lectura mala!"
                pts.append((float(cs[m - 1]), ang))
                filas.append(dict(motor=m, t_utc=datetime.now(timezone.utc).isoformat(), cuentas=round(float(cs[m - 1]), 2),
                                  ax=ax, ay=ay, az=az, g=round(g, 3), angulo_celular_deg=round(ang, 3), c1=cs[0], c2=cs[1], c3=cs[2]))
                print(f"   guardado: {cs[m - 1]:.1f} cuentas ↔ {ang:.2f}° (|g|={g:.2f}){aviso}")
            if len(pts) >= 3:
                r = ajustar([p[0] for p in pts], [p[1] for p in pts])
                resultado[f"M{m}"] = r
                print(f"M{m}: {r['cuentas_por_vuelta']:.1f} ± {r['sigma_cuentas_por_vuelta']:.1f} cuentas/vuelta "
                      f"(rango {r['rango_grados']:.1f}°, RMS del residuo {r['rms_residuo_grados']:.2f}°)\n")
            else:
                print(f"M{m}: faltan puntos (mínimo 3).\n")
    finally:
        if filas:
            with (salida / "puntos.csv").open("w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(filas[0]))
                w.writeheader()
                w.writerows(filas)
        (salida / "resultado.json").write_text(json.dumps(
            dict(esperado_cuentas_por_vuelta=8000, creado_utc=datetime.now(timezone.utc).isoformat(), motores=resultado), indent=1))
        try:
            comp.enlace.cerrar()
        except Exception:
            pass
    print("Resultado en", salida)


if __name__ == "__main__":
    main()
