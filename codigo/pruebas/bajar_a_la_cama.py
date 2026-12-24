"""Baja el efector a mano, paso a paso, hasta tocar la cama. Ese plano queda como z mínimo de todas las pruebas.

Uso (con el visor delta-rpi5 detenido):
    python3 bajar_a_la_cama.py --puerto /dev/delta_stm32        (o --puerto sim)
Órdenes:  b [mm] baja · s [mm] sube · ir z · ok (toca la cama: guarda) · q (salir sin guardar)
"""
import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

AQUI = Path(__file__).resolve().parent
sys.path[:0] = [str(AQUI.parents[1] / "codigo" / "interfaz_articulo1")]
from robot import SesionRobot  # noqa: E402

Z_SEGURO, Z_MIN_DURO, PASO_MAX = -350.0, -450.0, 5.0
SALIDA = AQUI.parents[1] / "00_base_comun" / "espacio_trabajo"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--puerto", required=True)
    ap.add_argument("--paso", type=float, default=2.0, help="paso inicial en mm (máx. 5)")
    a = ap.parse_args()
    paso = min(a.paso, PASO_MAX)
    ses = SesionRobot(a.puerto, SALIDA / "_tmp_cama")
    try:
        ses.abrir()
        input(f"Homing listo. Despeja la zona y ten el paro a mano. ENTER para ir a (0, 0, {Z_SEGURO:g}) ... ")
        z = Z_SEGURO
        pos, _ = ses.ir_a((0, 0, z))
        print(f"En z = {pos[2]:.2f} mm (FK).")
        while True:
            c = input(f"[z={z:.1f}, paso={paso:g}] b/s [mm] · ir z · ok · q > ").split()
            if not c:
                continue
            o, arg = c[0].lower(), (float(c[1]) if len(c) > 1 else None)
            if o == "q":
                print("Salida sin guardar.")
                return
            if o == "ok":
                pos, cuentas = ses.posicion_fk()
                r = dict(z_cama_mm=round(float(pos[2]), 3), pos_fk_mm=[round(float(x), 3) for x in pos],
                         cuentas=[int(x) for x in cuentas], z_comandado_mm=z,
                         fecha_utc=datetime.now(timezone.utc).isoformat(),
                         nota="Plano de la cama: z mínimo permitido (FK de los encoders, efector tocando).")
                SALIDA.mkdir(parents=True, exist_ok=True)
                (SALIDA / "plano_cama.json").write_text(json.dumps(r, indent=2))
                print(f"Guardado plano_cama.json: z_cama = {r['z_cama_mm']} mm")
                ses.ir_a((0, 0, Z_SEGURO))
                return
            if o in ("b", "s"):
                d = min(arg if arg is not None else paso, PASO_MAX)
                if arg is not None:
                    paso = d
                nz = z - d if o == "b" else z + d
            elif o == "ir" and arg is not None:
                nz = arg
            else:
                print("Orden no válida.")
                continue
            if nz < Z_MIN_DURO:
                print(f"Tope de seguridad: no se baja de {Z_MIN_DURO:g} mm.")
                continue
            if abs(nz - z) > 60:
                print("Salto > 60 mm: hazlo en tramos.")
                continue
            pos, _ = ses.ir_a((0, 0, nz))
            z = nz
            print(f"   FK z = {pos[2]:.2f} mm")
    finally:
        ses.cerrar()


if __name__ == "__main__":
    main()
