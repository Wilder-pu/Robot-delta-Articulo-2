"""Escala de la cámara en función de la altura z (calibración por planos paralelos) y conversión píxeles -> mm.

Modelo: cámara fija mirando hacia abajo; la escala del plano a altura z es lineal en z (s = m*z + b, en mm/px), es decir
proporcional a la distancia al centro óptico efectivo z_c = -b/m. Todas las z son de la FK del robot (mm, absolutas).

Plano del tablero = z del TCP en el contacto - 15 mm. El marcador del efector queda 25 mm por encima del TCP.
Lo que NO resuelve (se calibra aparte con el robot moviéndose): la rotación y el origen XY de la imagen respecto al robot
(el tablero se movió un poco entre alturas y por eso no sirve para eso), y la distorsión de la lente.
"""
import json
from pathlib import Path

import numpy as np

PLANOS = Path(__file__).resolve().parents[2] / "00_base_comun" / "calibracion_camara" / "planos"
TCP_A_BASE = 15.0       # mm: del TCP hacia abajo hasta la cara inferior del efector
TCP_A_MARCADOR = 25.0   # mm: del TCP hacia arriba hasta la cara visible del marcador
CENTRO_PX = (960.0, 540.0)  # centro de la imagen: aproximación del punto principal (sin calibrar)


class PlanoCamara:
    def __init__(self, z, s):
        z, s = np.asarray(z, float), np.asarray(s, float)
        if len(z) < 2:
            raise ValueError("Hacen falta al menos 2 alturas.")
        self.z, self.s = z, s
        self.m, self.b = np.polyfit(z, s, 1)
        self.z_centro_optico = -self.b / self.m

    @classmethod
    def cargar(cls, carpeta=PLANOS, excluir=()):
        z, s = [], []
        for f in sorted(Path(carpeta).glob("altura_*/altura_*.json")):
            d = json.loads(f.read_text())
            if f.stem in excluir or d.get("z_plano_tablero_fk_mm") is None:
                continue
            z.append(d["z_plano_tablero_fk_mm"])
            s.append(d["mm_por_px"])
        return cls(z, s)

    def escala(self, z_plano):
        """mm por píxel en el plano horizontal a la altura z_plano (FK, mm)."""
        return self.m * np.asarray(z_plano, float) + self.b

    @staticmethod
    def z_plano_marcador(z_tcp):
        return z_tcp + TCP_A_MARCADOR

    def homografia(self, z_plano, giro_deg=0.0, centro=CENTRO_PX):
        """Matriz 3x3 píxeles -> mm, centrada en `centro` (ese píxel pasa a (0, 0)), con la escala de z_plano y un giro.
        Sin perspectiva ni distorsión. El giro y el origen respecto al robot los fija la calibración XY."""
        s, t = float(self.escala(z_plano)), np.radians(giro_deg)
        R = np.array([[np.cos(t), -np.sin(t)], [np.sin(t), np.cos(t)]])
        A = s * R
        return np.array([[A[0, 0], A[0, 1], -A[0] @ centro], [A[1, 0], A[1, 1], -A[1] @ centro], [0, 0, 1.0]])

    def px_a_mm(self, u, v, z_plano, giro_deg=0.0, centro=CENTRO_PX):
        H = self.homografia(z_plano, giro_deg, centro)
        p = H @ np.array([u, v, 1.0])
        return p[:2] / p[2]

    def px_a_mm_marcador(self, u, v, z_tcp, **kw):
        """Posición del marcador (mm, relativa al centro de la imagen) cuando el TCP está a la altura z_tcp."""
        return self.px_a_mm(u, v, self.z_plano_marcador(z_tcp), **kw)

    def resumen(self):
        return dict(m_mm_px_por_mm=float(self.m), b_mm_px=float(self.b), z_centro_optico_fk_mm=float(self.z_centro_optico),
                    alturas_z=self.z.tolist(), escalas=self.s.tolist(),
                    residuos_pct=(100 * (self.s - self.escala(self.z)) / self.s).round(3).tolist())


if __name__ == "__main__":
    pc = PlanoCamara.cargar()
    r = pc.resumen()
    print(json.dumps(r, indent=1))
    (PLANOS / "modelo_escala.json").write_text(json.dumps(r, indent=1))
    # validación dejando una altura fuera
    for i in (1, 2, 3):
        f = json.loads((PLANOS / f"altura_0{i}" / f"altura_0{i}.json").read_text())
        pcx = PlanoCamara.cargar(excluir=(f"altura_0{i}",))
        pred = float(pcx.escala(f["z_plano_tablero_fk_mm"]))
        print(f"sin la altura {i}: predice {pred:.4f} mm/px, medido {f['mm_por_px']:.4f} ({100 * (pred - f['mm_por_px']) / f['mm_por_px']:+.2f} %)")
    z = -300.0
    print(f"ejemplo: TCP a z={z} -> plano del marcador z={pc.z_plano_marcador(z)} -> {float(pc.escala(pc.z_plano_marcador(z))):.4f} mm/px")


class ModeloXY:
    """Conversión píxeles del marcador -> (x, y) mm de la FK del robot, en función de la altura z del TCP.
    Homografía ajustada en cada altura de la calibración XY; entre alturas se interpola elemento a elemento
    (y fuera del rango se usa la altura más cercana: no se extrapola)."""

    def __init__(self, ruta=PLANOS.parent / "xy" / "modelo_xy.json"):
        d = json.loads(Path(ruta).read_text())
        self.d = d
        self.offset_mm = np.zeros(2)  # traslación de sesión (corrida.py --verificar-xy), se suma a la salida
        zs = sorted(float(k) for k in d["H_px_a_mm_fk"])
        self.z = np.array(zs)
        self.H = np.array([d["H_px_a_mm_fk"][f"{z:g}"] for z in zs])

    def homografia(self, z_tcp):
        z = float(np.clip(z_tcp, self.z[0], self.z[-1]))
        k = int(np.clip(np.searchsorted(self.z, z) - 1, 0, len(self.z) - 2))
        t = (z - self.z[k]) / (self.z[k + 1] - self.z[k])
        return (1 - t) * self.H[k] + t * self.H[k + 1]

    def px_a_robot(self, u, v, z_tcp):
        H = self.homografia(z_tcp)
        p = H @ np.vstack([np.atleast_1d(u), np.atleast_1d(v), np.ones(np.size(u))])
        return (p[:2] / p[2]).T + self.offset_mm
