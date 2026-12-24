"""Calibración intrínseca por terminal (alternativa a la pestaña Cámara).
  python3 calib_cli.py nueva [--cols 12 --filas 8 --lado 23]   crea Prueba# y recuerda sus parámetros
  python3 calib_cli.py foto                                    captura, detecta y guarda si ve todas las esquinas
  python3 calib_cli.py calcular                                calibra con las fotos guardadas
"""
import argparse
import json
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
import almacen  # noqa: E402
import vision as V  # noqa: E402

ESTADO = almacen.RESULTADOS / ".calib_cli_estado.json"


def cargar():
    if not ESTADO.exists():
        sys.exit("No hay calibración en curso: ejecuta «nueva» primero.")
    return json.loads(ESTADO.read_text())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("orden", choices=["nueva", "foto", "calcular"])
    ap.add_argument("--cols", type=int, default=12)
    ap.add_argument("--filas", type=int, default=8)
    ap.add_argument("--lado", type=float, default=23.0)
    ap.add_argument("--nota", default="")
    a = ap.parse_args()
    if a.orden == "nueva":
        p = almacen.Prueba("calibracion_intrinseca", dict(esquinas_internas=[a.cols, a.filas], lado_mm=a.lado), notas=a.nota)
        (p.dir / "fotos").mkdir()
        almacen.json_atomico(ESTADO, dict(dir=str(p.dir), nombre=p.nombre, cols=a.cols, filas=a.filas, lado=a.lado))
        print(f"{p.nombre} creada ({a.cols}x{a.filas} esquinas, {a.lado} mm)")
        return
    est = cargar()
    carpeta, patron = Path(est["dir"]), (est["cols"], est["filas"])
    if a.orden == "foto":
        cam = V.Camara()
        cam.abrir()
        time.sleep(1.5)
        f, _ = cam.ultimo()
        cam.cerrar()
        esq = V.buscar_tablero(V.cv2.cvtColor(f, V.cv2.COLOR_BGR2GRAY), patron)
        if esq is None:
            V.cv2.imwrite(str(carpeta / "ultimo_rechazo.png"), f)
            print("NO detectado: foto no guardada (copia en ultimo_rechazo.png).")
            return
        n = len(list((carpeta / "fotos").glob("foto_*.png"))) + 1
        V.cv2.imwrite(str(carpeta / "fotos" / f"foto_{n:02d}.png"), f)
        ras = [V.rasgos_pose(V.buscar_tablero(V.cv2.imread(str(x), 0), patron), patron, f.shape)
               for x in sorted((carpeta / "fotos").glob("foto_*.png"))]
        r = ras[-1]
        print(f"OK foto_{n:02d}: celda {r['celda']}, área {r['area']:.2f}, incl {r['incl_lr']:.2f}/{r['incl_ud']:.2f}, giro {r['giro']:.0f}°")
        falta = V.guia_faltantes(ras)
        print("Falta:\n- " + "\n- ".join(falta) if falta else "Variedad suficiente: ya puedes calcular.")
    else:
        r = V.calibrar_intrinseca(carpeta / "fotos", patron, est["lado"])
        almacen.json_atomico(carpeta / "intrinseca.json", r)
        almacen.json_atomico(almacen.CODIGO.parent / "00_base_comun" / "calibracion_camara" / "intrinseca.json", dict(r, prueba=est["nombre"]))
        meta = json.loads((carpeta / "meta.json").read_text())
        meta.update(estado="completa", resultado=dict(rms_reproyeccion_px=r["rms_reproyeccion_px"], fotos=len(r["fotos_usadas"])))
        almacen.json_atomico(carpeta / "meta.json", meta)
        print(f"RMS de reproyección {r['rms_reproyeccion_px']:.3f} px con {len(r['fotos_usadas'])} fotos")


if __name__ == "__main__":
    main()
