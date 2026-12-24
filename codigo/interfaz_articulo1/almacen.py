"""Carpetas Prueba1, Prueba2, ... en Articulo_1/resultados con meta.json por prueba."""
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re

ARTICULO = Path(__file__).resolve().parents[2]
RESULTADOS = ARTICULO / "resultados"
CODIGO = ARTICULO / "codigo"


def hash_codigo():
    """SHA-256 de los .py del código de trabajo (sin resultados) para trazar con qué software se midió."""
    h = hashlib.sha256()
    for p in sorted(CODIGO.rglob("*.py")):
        if "__pycache__" not in p.parts:
            h.update(str(p.relative_to(CODIGO)).encode())
            h.update(p.read_bytes())
    return h.hexdigest()[:16]


def json_atomico(ruta, datos):
    tmp = Path(str(ruta) + ".tmp")
    tmp.write_text(json.dumps(datos, indent=2, ensure_ascii=False, default=str), encoding="utf-8")
    os.replace(tmp, ruta)


def siguiente_numero():
    RESULTADOS.mkdir(parents=True, exist_ok=True)
    numeros = [int(m.group(1)) for p in RESULTADOS.iterdir() if (m := re.fullmatch(r"Prueba(\d+)", p.name))]
    return max(numeros, default=0) + 1


class Prueba:
    """Crea la carpeta Prueba# siguiente (de forma atómica: nunca reutiliza un número)."""

    def __init__(self, tipo, parametros=None, notas=""):
        RESULTADOS.mkdir(parents=True, exist_ok=True)
        while True:
            self.numero = siguiente_numero()
            self.dir = RESULTADOS / f"Prueba{self.numero}"
            try:
                self.dir.mkdir()
                break
            except FileExistsError:
                continue
        self.nombre = f"Prueba{self.numero}"
        self.meta = dict(prueba=self.nombre, numero=self.numero, tipo=tipo, estado="en curso",
                         inicio_utc=datetime.now(timezone.utc).isoformat(), parametros=parametros or {},
                         notas=notas, hash_codigo=hash_codigo())
        self.guardar()

    def guardar(self):
        json_atomico(self.dir / "meta.json", self.meta)

    def actualizar(self, **kw):
        self.meta.update(kw)
        self.guardar()

    def cerrar(self, estado, **kw):
        self.meta.update(estado=estado, fin_utc=datetime.now(timezone.utc).isoformat(), **kw)
        self.guardar()
