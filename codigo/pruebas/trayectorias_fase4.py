"""Trayectorias de la Fase 4 (no modifican PRUEBAS_CONTORLADORES/trayectoria.py, que está congelado).

* TrayectoriaVueltas  (prueba 02): N vueltas seguidas del círculo, cada vuelta con la MISMA ley de la Fase 3 (una quíntica de reposo a reposo,
  duración 1,875·π·D/v). Entre vueltas el efector queda un instante en reposo y NO se vuelve a aproximar: el error se acumula.
* TrayectoriaPuntoAPunto (prueba 04, ISO 9283): P1→P2→P3→P4→P5→P1 repetido `ciclos` veces, con espera `espera_s` en cada punto
  (cada tramo es una quíntica de reposo a reposo con la ley de la Fase 3: duración max(t_min, 1,875·L/v)).
Ambas cumplen el contrato que usa Comparador: evaluar(t), duracion, vertices, plan, clave.
"""
import hashlib, json, math, sys
from pathlib import Path
import numpy as np
sys.path[:0] = [str(Path(__file__).resolve().parents[1] / "PRUEBAS_CONTORLADORES")]
from trayectoria import DT  # noqa: E402

Q = lambda u: u ** 3 * (10 + u * (-15 + 6 * u))
dQ = lambda u: 30 * u ** 2 * (1 - u) ** 2


def puntos_iso(centro=(0.0, 0.0, -350.0), cubo=150.0):
    """P1 centro; P2–P5 sobre las diagonales del plano a 10 % de la diagonal desde cada esquina (±60 mm con un cubo de 150 mm)."""
    c = np.asarray(centro, float); d = cubo / 2 - 0.1 * cubo       # 10 % de la diagonal = 0,1·cubo por eje → ±60 mm
    return np.array([c, c + [d, d, 0], c + [-d, d, 0], c + [-d, -d, 0], c + [d, -d, 0]])


class _Base:
    nombre = "fase4"; tamano = 0.0; t_min = 0.2

    def _cerrar(self, nombre, extra):
        self.t_seg = np.r_[0., np.cumsum(self._dur)]; self.duracion = float(self.t_seg[-1])
        self.plan = dict(figura=nombre, velocidad_mm_s=self.vel, dt_s=DT, vertices_mm=self.vertices.round(6).tolist(), duracion_s=self.duracion,
                         parametrizacion="quintica_v1", **extra)
        self.clave = hashlib.sha256(json.dumps(self.plan, sort_keys=True).encode()).hexdigest()[:16]


class TrayectoriaVueltas(_Base):
    nombre = "vueltas"

    def __init__(self, velocidad, diametro=100.0, vueltas=20, centro=(0.0, 0.0, -350.0)):
        if not 5 <= velocidad <= 500: raise ValueError("velocidad fuera de 5–500 mm/s")
        self.vel = float(velocidad); self.tamano = float(diametro); self.vueltas = int(vueltas); self.centro = np.asarray(centro, float)
        self.t_vuelta = max(self.t_min, 1.875 * math.pi * self.tamano / self.vel)
        self._dur = [self.t_vuelta] * self.vueltas
        self.vertices = np.array([self.centro + [self.tamano / 2, 0, 0], self.centro - [self.tamano / 2, 0, 0]])
        self._cerrar("circulo_vueltas", dict(vueltas=self.vueltas, diametro_mm=self.tamano, t_vuelta_s=self.t_vuelta))

    def evaluar(self, t):
        t = np.clip(np.asarray(t, float), 0, self.duracion)
        k = np.minimum((t // self.t_vuelta).astype(int), self.vueltas - 1)
        u = (t - k * self.t_vuelta) / self.t_vuelta
        ang = 2 * np.pi * Q(u); dang = 2 * np.pi * dQ(u) / self.t_vuelta
        r = self.tamano / 2
        pos = self.centro + r * np.c_[np.cos(ang), np.sin(ang), np.zeros(len(t))]
        vel = r * dang[:, None] * np.c_[-np.sin(ang), np.cos(ang), np.zeros(len(t))]
        return pos, vel


class TrayectoriaPuntoAPunto(_Base):
    nombre = "puntos_iso"

    def __init__(self, velocidad, ciclos=5, espera_s=1.0, puntos=None):
        if not 5 <= velocidad <= 500: raise ValueError("velocidad fuera de 5–500 mm/s")
        self.vel = float(velocidad); self.ciclos = int(ciclos); self.espera_s = float(espera_s)
        P = puntos_iso() if puntos is None else np.asarray(puntos, float)
        self.P = P; orden = [0, 1, 2, 3, 4, 0]
        A, B, D, ev = [], [], [], []                  # tramos: origen, destino, duración, tipo
        A.append(P[0]); B.append(P[0]); D.append(self.espera_s); ev.append(("espera", -1, 0))   # espera inicial en P1 (ciclo −1: no cuenta como llegada)
        for c in range(self.ciclos):
            for i, (a, b) in enumerate(zip(orden[:-1], orden[1:])):
                L = float(np.linalg.norm(P[b] - P[a]))
                A.append(P[a]); B.append(P[b]); D.append(max(self.t_min, 1.875 * L / self.vel)); ev.append(("mover", c, b))
                A.append(P[b]); B.append(P[b]); D.append(self.espera_s); ev.append(("espera", c, b))
        self._A, self._B, self._dur, self.eventos = np.array(A), np.array(B), D, ev
        self.vertices = P
        self._cerrar("puntos_iso9283", dict(ciclos=self.ciclos, espera_s=self.espera_s, orden="P1-P2-P3-P4-P5-P1"))
        # ventanas de espera: (ciclo, punto 1..5, t_inicio, t_fin) — la llegada del último punto de cada ciclo es P1
        self.esperas = [(c, b + 1, float(self.t_seg[i]), float(self.t_seg[i + 1])) for i, (tipo, c, b) in enumerate(ev) if tipo == "espera"]

    def evaluar(self, t):
        t = np.clip(np.asarray(t, float), 0, self.duracion)
        k = np.clip(np.searchsorted(self.t_seg, t, side="right") - 1, 0, len(self._dur) - 1)
        dur = self.t_seg[k + 1] - self.t_seg[k]
        u = ((t - self.t_seg[k]) / dur)[:, None]
        a, b = self._A[k], self._B[k]
        return a + Q(u) * (b - a), dQ(u) / dur[:, None] * (b - a)


class TrayectoriaEstres(TrayectoriaVueltas):
    """Prueba 03: mismo círculo de R50 que la 02 (misma ley de tiempo), sin el tope de 500 mm/s: hasta 1000 mm/s (límite real: MAX_SPS del firmware)."""
    nombre = "estres"

    def __init__(self, velocidad, diametro=100.0, vueltas=5, centro=(0.0, 0.0, -350.0)):
        if not 5 <= velocidad <= 1000: raise ValueError("velocidad fuera de 5–1000 mm/s")
        super().__init__(500.0, diametro, vueltas, centro)
        self.vel = float(velocidad); self.t_vuelta = max(self.t_min, 1.875 * math.pi * self.tamano / self.vel)
        self._dur = [self.t_vuelta] * self.vueltas
        self._cerrar("circulo_estres", dict(vueltas=self.vueltas, diametro_mm=self.tamano, t_vuelta_s=self.t_vuelta))
