"""Referencia común para todas las pasadas del comparador. Coordenadas del TCP en mm."""
import csv
import hashlib
import io
import json
import math

import numpy as np

DT = .02
NOMBRES = ("linea", "circulo", "cuadrado", "triangulo", "hexagono", "estrella", "puntos")


def puntos_csv(texto):
    lector = csv.DictReader(io.StringIO(texto.lstrip("\ufeff")))
    if lector.fieldnames != ["x_mm", "y_mm", "z_mm"]:
        raise ValueError("Usa el encabezado x_mm,y_mm,z_mm.")
    return np.array([[float(f[k]) for k in lector.fieldnames] for f in lector])


class Trayectoria:
    def __init__(self, d):
        self.nombre = d.get("figura")
        self.vel = float(d.get("velocidad", 90))
        self.tamano = float(d.get("tamano", 100))
        # duración mínima de un tramo [s]: antes 0,4 s fijo, lo que limitaba el hexágono (lado 57,7 mm) a ≤ 270 mm/s de velocidad pico aunque se pidiera más;
        # 0,2 s solo cambia tramos cortos a v > 135 mm/s (hexágono) o > 937 mm/s (cuadrado de 100 mm): no cambia ninguna otra figura de la Fase 3
        self.t_min = float(d.get("t_min", .2))
        centro = np.array([float(d.get(k, v)) for k, v in zip("xyz", (0, 0, -255.94))])
        if not 5 <= self.vel <= 500:
            raise ValueError("La velocidad pico debe estar entre 5 y 500 mm/s.")
        if self.nombre not in NOMBRES:
            raise ValueError("Selecciona una trayectoria.")
        if self.nombre == "puntos":
            p = puntos_csv(d.get("puntos", ""))
        else:
            if not 1 <= self.tamano <= 400 or not np.isfinite(centro).all():
                raise ValueError("Usa un tamaño de 1 a 400 mm y coordenadas XYZ finitas.")
            p = self._figura(centro)
            if d.get("anclaje") == "inicio":
                p += centro - p[0]
        if p.ndim != 2 or p.shape[1] != 3 or not 2 <= len(p) <= 100 or not np.isfinite(p).all():
            raise ValueError("La trayectoria requiere entre 2 y 100 puntos XYZ finitos.")
        if np.max(np.abs(p)) > 1000 or np.min(np.linalg.norm(np.diff(p, axis=0), axis=1)) < .001:
            raise ValueError("Comprueba las unidades en mm y evita puntos consecutivos duplicados.")
        self.vertices = p
        circular = self.nombre == "circulo"
        if circular:
            tramos = [(p[0], p[1], math.pi * self.tamano)]
        else:
            tramos = [(a, b, np.linalg.norm(b - a)) for a, b in zip(p[:-1], p[1:])]
        self.t_seg = np.r_[0., np.cumsum([max(self.t_min, 1.875 * l / self.vel) for _, _, l in tramos])]
        self.duracion = float(self.t_seg[-1])
        self.plan = dict(figura=self.nombre, velocidad_mm_s=self.vel, dt_s=DT,
                         vertices_mm=p.round(8).tolist(), diametro_mm=self.tamano if circular else None,
                         duracion_s=self.duracion, parametrizacion="quintica_v1")
        self.clave = hashlib.sha256(json.dumps(self.plan, sort_keys=True).encode()).hexdigest()[:16]

    def _figura(self, centro):
        s = self.tamano
        if self.nombre == "linea":
            xy = [[-s/2, 0], [s/2, 0]]
        elif self.nombre == "circulo":
            xy = [[s/2, 0], [-s/2, 0]]
        elif self.nombre == "cuadrado":
            xy = np.array([[1, 1], [-1, 1], [-1, -1], [1, -1], [1, 1]]) * s/2
        elif self.nombre == "estrella":
            # pentagrama de un solo trazo (5 cuerdas, giro de 144° en cada vértice) inscrito en una circunferencia de diámetro `tamano`; empieza en el vértice superior
            ang = np.pi/2 + np.arange(6) * 4*np.pi/5
            xy = s/2 * np.c_[np.cos(ang), np.sin(ang)]
        else:
            n = 3 if self.nombre == "triangulo" else 6
            ang = (np.pi/2 if n == 3 else np.pi/6) + np.arange(n + 1) * 2*np.pi/n
            radio = s/np.sqrt(3)  # lado del triángulo o distancia entre caras del hexágono
            xy = radio * np.c_[np.cos(ang), np.sin(ang)]
        return np.c_[xy, np.zeros(len(xy))] + centro

    def evaluar(self, t):
        """Acepta un vector de instantes. Devuelve posición y velocidad cartesiana."""
        t = np.clip(np.asarray(t, float), 0, self.duracion)
        k = np.clip(np.searchsorted(self.t_seg, t, side="right") - 1, 0, len(self.t_seg)-2)
        dur = self.t_seg[k+1] - self.t_seg[k]
        u = ((t - self.t_seg[k])/dur)[:, None]
        f = u**3 * (10 + u * (-15 + 6*u))
        df = 30*u**2 * (1-u)**2 / dur[:, None]
        if self.nombre == "circulo":
            ang = (2*np.pi*f).ravel()
            radial = np.c_[np.cos(ang), np.sin(ang), np.zeros(len(t))]
            tangente = np.c_[-np.sin(ang), np.cos(ang), np.zeros(len(t))]
            return self.vertices.mean(axis=0) + self.tamano/2*radial, self.tamano*np.pi*df*tangente
        a, b = self.vertices[k], self.vertices[k+1]
        return a + f*(b-a), df*(b-a)
