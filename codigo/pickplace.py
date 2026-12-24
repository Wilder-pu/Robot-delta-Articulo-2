"""Pick & place con ventosa (bomba de vacío + electroválvula normalmente cerrada): el PROGRAMA, sin hardware.

Este módulo solo sabe de datos y de geometría: puntos enseñados, rejillas, ciclos, alturas, tiempos y la lista de pasos de cada ciclo.
Quien lo ejecuta (controlador.Delta) mueve el robot y maneja la bomba / la válvula.

Todas las coordenadas son de la PUNTA de la ventosa (la cara que toca la pieza), en mm, en el sistema del robot (el mismo que la tableta):
la herramienta se mide con «Herramienta (lápiz / ventosa)» = distancia del TCP a la punta. Si cambias esa longitud después de enseñar los
puntos, hay que enseñarlos otra vez (se guarda con qué longitud se enseñaron).

Ciclo k:   ir a (x_recoge, y_recoge) a altura de viaje -> bajar al punto -> TOMAR (bomba ON; espera t_vacio) -> subir a la altura de viaje
           -> ir a (x_deja, y_deja) -> bajar -> SOLTAR (bomba OFF + válvula abierta t_soltar) -> subir.
Cada ciclo usa una casilla de cada rejilla (la k-ésima, fila por fila; si una rejilla tiene menos casillas se vuelve a empezar).
Número de ciclos: con «todas» (lo normal) es uno por casilla de la rejilla más grande, así que al agregar una fila o una columna el programa
crece solo; sin «todas» se usa el campo «ciclos».
Altura de viaje = (la más alta de las dos z del ciclo) + «viaje» mm. Siempre se sube en vertical antes de moverse en horizontal.

Montaje de la válvula (campo «topologia»):
  "venteo": la válvula NC es el venteo. TOMAR = bomba ON y válvula CERRADA; SOLTAR = bomba OFF y válvula ABIERTA t_soltar (entra aire).
  "serie":  la válvula NC va entre la bomba y la ventosa. TOMAR = bomba ON y válvula ABIERTA todo el rato; SOLTAR = bomba OFF y válvula
            abierta t_soltar (el aire vuelve por la bomba) y luego se cierra.
"""
import os
import json
import math

TOPOLOGIAS = ("venteo", "serie")
MAX_REJ = 30                                      # columnas / filas máximas de una rejilla
MAX_CICLOS = 999

# campo: (mínimo, máximo, tipo). Solo se aceptan estos; todo lo demás se ignora.
NUMERICOS = {
    "ciclos": (1, MAX_CICLOS, int),
    "viaje": (5.0, 150.0, float),                 # mm sobre el punto más alto del ciclo
    "t_vacio": (0.0, 10.0, float),                # s de bomba encendida antes de levantar
    "t_soltar": (0.05, 5.0, float),               # s de válvula abierta al soltar
    "asentar": (0.0, 2.0, float),                 # s de espera con el robot parado antes de activar la ventosa
    "vel": (0.005, 0.30, float),                  # m/s en horizontal
    "vel_z": (0.003, 0.15, float),                # m/s subiendo / bajando
}
REJILLA = {"cols": (1, MAX_REJ, int), "filas": (1, MAX_REJ, int), "px": (-200.0, 200.0, float), "py": (-200.0, 200.0, float)}


def _num(v, lo, hi, tipo):
    v = tipo(float(v)) if tipo is int else float(v)
    if not math.isfinite(v): raise ValueError("no es un número finito")
    return max(lo, min(hi, v))


def punto_vacio():
    return dict(x=None, y=None, z=None, lapiz=None, cols=1, filas=1, px=0.0, py=0.0)      # lapiz: longitud de la herramienta con la que se enseñó [mm]


class Programa:
    def __init__(self):
        self.recoge = punto_vacio(); self.deja = punto_vacio()
        self.ciclos = 1; self.viaje = 30.0; self.t_vacio = 0.8; self.t_soltar = 0.4; self.asentar = 0.10
        self.vel = 0.08; self.vel_z = 0.03; self.topologia = "venteo"
        self.todas = True                                      # True: un ciclo por casilla de la rejilla más grande;  False: «ciclos» ciclos
        self.espejo_y = False                                  # con qué montaje de los brazos (cinematica.montaje) se enseñaron los puntos

    # ------------------------------------------------------------ datos <-> dict (JSON)
    def a_dict(self):
        d = {k: getattr(self, k) for k in NUMERICOS}
        d.update(topologia=self.topologia, todas=bool(self.todas), espejo_y=bool(self.espejo_y), recoge=dict(self.recoge), deja=dict(self.deja))
        return d

    def de_dict(self, d):
        """Acepta un dict parcial (también de la tableta): valida y recorta cada campo. -> lista de avisos (campos rechazados)."""
        avisos = []
        if not isinstance(d, dict): return ["se esperaba un objeto"]
        for k, (lo, hi, tipo) in NUMERICOS.items():
            if k in d:
                try: setattr(self, k, _num(d[k], lo, hi, tipo))
                except (TypeError, ValueError): avisos.append(f"{k}: valor no válido")
        if "topologia" in d:
            if d["topologia"] in TOPOLOGIAS: self.topologia = d["topologia"]
            else: avisos.append("topologia: usa 'venteo' o 'serie'")
        if "todas" in d:
            if isinstance(d["todas"], bool): self.todas = d["todas"]
            elif str(d["todas"]).strip().lower() in ("1", "true", "si", "sí", "on"): self.todas = True
            elif str(d["todas"]).strip().lower() in ("0", "false", "no", "off"): self.todas = False
            else: avisos.append("todas: usa verdadero o falso")
        for cual in ("recoge", "deja"):
            if isinstance(d.get(cual), dict):
                p = getattr(self, cual)
                for k, (lo, hi, tipo) in REJILLA.items():
                    if k in d[cual]:
                        try: p[k] = _num(d[cual][k], lo, hi, tipo)
                        except (TypeError, ValueError): avisos.append(f"{cual}.{k}: valor no válido")
                for k, (lo, hi) in (("x", (-1000.0, 1000.0)), ("y", (-1000.0, 1000.0)), ("z", (-1000.0, 1000.0)), ("lapiz", (0.0, 400.0))):
                    if k in d[cual]:
                        v = d[cual][k]
                        try: p[k] = None if v is None else _num(v, lo, hi, float)
                        except (TypeError, ValueError): avisos.append(f"{cual}.{k}: valor no válido")
        return avisos

    def guardar(self, ruta):
        tmp = ruta + ".part"
        with open(tmp, "w", encoding="utf-8") as f: json.dump(self.a_dict(), f, indent=2)
        os.replace(tmp, ruta)

    def cargar(self, ruta):
        try:
            with open(ruta, encoding="utf-8") as f: d = json.load(f)
            self.de_dict(d)
            self.espejo_y = bool(d.get("espejo_y", False)) if isinstance(d, dict) else False
            return True
        except (OSError, ValueError):
            return False

    def reflejar_y(self):
        """Cambia el signo de Y de los puntos enseñados y del paso en Y: la punta queda EXACTAMENTE en el mismo sitio físico cuando se cambia el
        montaje de los brazos (cinematica.montaje): el sistema de coordenadas de la tableta se refleja, el robot no se mueve."""
        for c in ("recoge", "deja"):
            p = getattr(self, c)
            if p["y"] is not None: p["y"] = round(-p["y"], 1) + 0.0
            p["py"] = -p["py"] + 0.0
        self.espejo_y = not self.espejo_y

    # ------------------------------------------------------------ puntos
    def listo(self, cual):
        p = getattr(self, cual); return p["x"] is not None and p["y"] is not None and p["z"] is not None

    def fijar(self, cual, x, y, z, lapiz_mm):
        p = getattr(self, cual); p["x"], p["y"], p["z"] = round(float(x), 1) + 0.0, round(float(y), 1) + 0.0, round(float(z), 2) + 0.0          # + 0.0: que -0.0 se guarde como 0.0
        p["lapiz"] = round(float(lapiz_mm), 1)

    def lapiz_ok(self, lapiz_mm, tol=0.5):
        """¿Se enseñaron los puntos con la herramienta que hay ahora? (si cambió la longitud, la punta no está donde se guardó)"""
        return all(abs((getattr(self, c)["lapiz"] if getattr(self, c)["lapiz"] is not None else lapiz_mm) - lapiz_mm) <= tol for c in ("recoge", "deja") if self.listo(c))

    def borrar(self, cual): setattr(self, cual, punto_vacio())

    def n_puntos(self, cual):
        p = getattr(self, cual); return int(p["cols"]) * int(p["filas"])

    def n_ciclos(self):
        """Cuántos ciclos hace el programa: uno por casilla de la rejilla más grande (todas) o los que diga el campo «ciclos»."""
        return max(self.n_puntos("recoge"), self.n_puntos("deja")) if self.todas else int(self.ciclos)

    def puntos(self, cual):
        """Los puntos de la rejilla (fila por fila), cada uno (x, y, z) en mm. La rejilla parte del punto enseñado."""
        p = getattr(self, cual)
        if not self.listo(cual): return []
        return [(p["x"] + i * p["px"], p["y"] + j * p["py"], p["z"]) for j in range(int(p["filas"])) for i in range(int(p["cols"]))]

    def completo(self): return self.listo("recoge") and self.listo("deja")

    # ------------------------------------------------------------ pasos
    def zv(self, a, b): return max(a[2], b[2]) + self.viaje

    def ciclo(self, k):
        """-> (punto de recogida, punto de depósito, altura de viaje) del ciclo k (0, 1, 2 ...); las rejillas se recorren en círculo."""
        pr, pd = self.puntos("recoge"), self.puntos("deja")
        a, b = pr[k % len(pr)], pd[k % len(pd)]
        return a, b, self.zv(a, b)

    def pasos(self, k):
        a, b, zv = self.ciclo(k)
        return [("ir", (a[0], a[1], zv), zv), ("ir", a, zv), ("tomar",), ("ir", (a[0], a[1], zv), zv),
                ("ir", (b[0], b[1], zv), zv), ("ir", b, zv), ("soltar",), ("ir", (b[0], b[1], zv), zv)]

    def resumen(self):
        def t(c):
            p = getattr(self, c)
            if not self.listo(c): return "sin enseñar"
            rej = f" · rejilla {int(p['cols'])}x{int(p['filas'])}" if self.n_puntos(c) > 1 else ""
            return f"({p['x']:+.1f}, {p['y']:+.1f}, {p['z']:+.1f}) mm{rej}"
        return f"recoge {t('recoge')}  →  deja {t('deja')}  ·  {self.n_ciclos()} ciclo(s)"


def tramos(p0, destino, zv, tol=0.5):
    """Trayectos rectos para ir de la punta p0=(x,y,z) al destino sin chocar: sube en vertical hasta la altura de viaje, cruza en horizontal y baja.
    -> lista de (x, y, z, 'z'|'xy') ('z' = vertical, usa vel_z;  'xy' = horizontal, usa vel). Si ya está sobre el destino, solo el tramo vertical."""
    x0, y0, z0 = p0; x1, y1, z1 = destino; out = []
    if math.hypot(x1 - x0, y1 - y0) > tol:
        zh = max(z0, zv)
        if zh > z0 + 1e-3: out.append((x0, y0, zh, "z"))
        out.append((x1, y1, zh, "xy"))
        if abs(zh - z1) > 1e-3: out.append((x1, y1, z1, "z"))
    elif abs(z1 - z0) > 1e-3 or math.hypot(x1 - x0, y1 - y0) > 1e-3:
        out.append((x1, y1, z1, "z"))
    return out


NOMBRES_PASO = ("yendo a la pieza", "bajando a la pieza", "tomando la pieza", "subiendo con la pieza",
                "yendo al depósito", "bajando al depósito", "soltando la pieza", "subiendo")


def recorrido(gen, n, p_ini):
    """TODOS los trayectos de la punta de un programa (gen(k) = pasos del ciclo k; n ciclos) partiendo de p_ini: lista de (p_desde, p_hasta, ciclo).
    Sirve para verificarlo contra el espacio de trabajo ANTES de mover nada."""
    pos = tuple(p_ini); out = []
    for k in range(n):
        for paso in gen(k):
            if paso[0] != "ir": continue
            for (x, y, z, cl) in tramos(pos, paso[1], paso[2]):
                out.append((pos, (x, y, z), k)); pos = (x, y, z)
    return out
