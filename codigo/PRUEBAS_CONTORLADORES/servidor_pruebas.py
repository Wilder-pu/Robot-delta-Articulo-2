"""Interfaz del banco de ensayos del Delta."""
import argparse
import csv
import io
import json
import os
from pathlib import Path
import shutil
import signal
import sys
import tempfile
import threading
from urllib.parse import urlparse
from urllib.request import urlopen
import webbrowser

RAIZ = Path(__file__).resolve().parent
sys.path.insert(0, str(RAIZ.parent))

from comparador import Comparador, MODOS, campos_controlador
from plano_c270 import video_en_plano
from detalle_pasada import detalle_pasada
from posicion_imu import modos_posicion_imu
from resultados import (adjuntar_video, guardar_optica,
                        guardar_seguimiento_camara, guardar_video_xy, ruta_pasada)
from web import ServidorWeb, _Manejador, MAX_CUERPO


class ManejadorPruebas(_Manejador):
    csp = _Manejador.csp + "; media-src 'self' blob:"
    max_grabacion = 96 * 1024 * 1024
    grabacion = "video_camara.webm"
    archivos = {"referencia.csv", "seguimiento.csv", "imu.csv", "resumen.json",
                "informe.md", "optica.csv", "optica.json", "video_xy.csv", "video_xy.json"}

    def do_GET(self):
        ruta = urlparse(self.path).path
        if ruta in ("/", "/salud", "/favicon.ico"):
            return super().do_GET()
        if not self._ok_clave():
            return self._json(dict(error="Clave requerida."), 403)
        d = self.server.web.delta
        q = self._consulta()
        ident = q.get("id", [""])[0]
        try:
            if ruta in ("/interfaz.js", "/seguimiento_video.js", "/camara_vivo.js"):
                return self._responder(200, (RAIZ / ruta[1:]).read_bytes(), "text/javascript")
            if ruta == "/camara-celular":
                try:
                    with urlopen("http://10.42.0.195:8080/shot.jpg", timeout=2) as foto:
                        imagen = foto.read(4 * 1024 * 1024 + 1)
                    if len(imagen) > 4 * 1024 * 1024 or not imagen.startswith(b"\xff\xd8"):
                        raise ValueError("El celular no devolvió una imagen JPEG válida.")
                except (OSError, ValueError):
                    return self._json(dict(error="No se pudo leer la cámara del celular."), 502)
                return self._responder(200, imagen, "image/jpeg")
            if ruta == "/estado":
                return self._json(d.estado())
            if ruta == "/telemetria":
                desde_pos = int(q.get("pos", ["0"])[0])
                desde_imu = int(q.get("imu", ["0"])[0])
                if min(desde_pos, desde_imu) < 0:
                    raise ValueError("Los índices de telemetría deben ser positivos o cero.")
                return self._json(d.telemetria(ident, desde_pos, desde_imu))
            if ruta == "/parametros":
                return self._json({modo: campos_controlador(modo) for modo in MODOS})
            if ruta == "/historial":
                return self._json(d.historial())
            if ruta in ("/descarga", "/detalle"):
                carpeta = ruta_pasada(d.salida, ident)
                if ruta == "/descarga":
                    nombre = q.get("archivo", [""])[0]
                    if nombre == "video_plano.csv":
                        plano = descargar_video_plano(carpeta)
                        if plano is None:
                            return self._json(dict(error="La grabación no coincide con la calibración de la C270."), 404)
                        filas, _ = plano
                        archivo = io.StringIO()
                        # Los factores locales de la escala original no describen esta proyección.
                        campos = ("t_video_s", "t_relativo_s", "x_mm", "y_mm", "u_px", "v_px", "t_ref_s",
                                  "ref_x_mm", "ref_y_mm", "dx_mm", "dy_mm", "error_xy_mm")
                        csv_video = csv.DictWriter(archivo, campos, extrasaction="ignore")
                        csv_video.writeheader()
                        csv_video.writerows(filas)
                        return self._responder(200, archivo.getvalue(), "text/csv")
                    if nombre == self.grabacion and (carpeta / nombre).is_file():
                        with (carpeta / nombre).open("rb") as archivo:
                            self.send_response(200)
                            self.send_header("Content-Type", "video/webm")
                            self.send_header("Content-Length", str(os.fstat(archivo.fileno()).st_size))
                            self.send_header("Content-Disposition", f'attachment; filename="{nombre}"')
                            self.send_header("Cache-Control", "no-store")
                            self.send_header("X-Content-Type-Options", "nosniff")
                            self.end_headers()
                            if self.command != "HEAD":
                                shutil.copyfileobj(archivo, self.wfile)
                        return
                    if nombre == "posicion_imu.csv":
                        resumen = json.loads((carpeta / "resumen.json").read_text())
                        archivo = io.StringIO()
                        salida = csv.writer(archivo)
                        modos = modos_posicion_imu(carpeta, resumen)
                        salida.writerow(["t_s", *(f"{modo}_{eje}_rel_mm" for modo in modos for eje in "xyz")])
                        salida.writerows([muestras[0][0], *(valor for fila in muestras for valor in fila[1:])]
                                         for muestras in zip(*modos.values()))
                        return self._responder(200, archivo.getvalue(), "text/csv")
                    if nombre not in self.archivos or not (carpeta / nombre).is_file():
                        return self._json(dict(error="Archivo inexistente."), 404)
                    tipo = "text/csv" if nombre.endswith(".csv") else "text/plain"
                    return self._responder(200, (carpeta / nombre).read_bytes(), tipo)
                return self._json(detalle_pasada(carpeta))
        except (ValueError, OSError) as e:
            return self._json(dict(error=str(e)), 400)
        self._json(dict(error="Ruta inexistente."), 404)

    do_HEAD = do_GET

    def guardar_grabacion(self, carpeta, n):
        destino = carpeta / self.grabacion
        if destino.exists():
            raise ValueError("Esta pasada ya tiene una grabación de cámara.")
        if self.headers.get_content_type() != "video/webm":
            raise ValueError("Se esperaba una grabación WebM.")
        self.connection.settimeout(30)
        try:
            with tempfile.NamedTemporaryFile(dir=carpeta, delete=False) as archivo:
                temporal = Path(archivo.name)
                try:
                    firma = self.rfile.read(4)
                    if firma != b"\x1a\x45\xdf\xa3":
                        raise ValueError("La grabación no tiene una cabecera WebM válida.")
                    archivo.write(firma)
                    restantes = n-4
                    while restantes:
                        bloque = self.rfile.read(min(256*1024, restantes))
                        if not bloque:
                            raise ValueError("La grabación llegó incompleta.")
                        archivo.write(bloque)
                        restantes -= len(bloque)
                    archivo.close()
                    os.link(temporal, destino)
                finally:
                    temporal.unlink(missing_ok=True)
        finally:
            self.connection.settimeout(None)

    def do_POST(self):
        if not self._ok_clave():
            return self._json(dict(error="Clave requerida."), 403)
        ruta = urlparse(self.path).path
        d = self.server.web.delta
        try:
            n = int(self.headers.get("Content-Length", "0"))
            if ruta == "/grabacion":
                self.close_connection = True
                if not 4 <= n <= self.max_grabacion:
                    return self._json(dict(error="Grabación vacía o de más de 96 MiB."), 413)
                ident = self._consulta().get("id", [""])[0]
                self.guardar_grabacion(ruta_pasada(d.salida, ident), n)
                return self._json(dict(ok=True), 201)
            limite = 2 * 1024 * 1024 if ruta == "/video-xy" else MAX_CUERPO
            if not 0 < n <= limite:
                self.close_connection = True
                return self._json(dict(error="Petición vacía o demasiado larga."), 413)
            datos = json.loads(self.rfile.read(n))
            if not isinstance(datos, dict):
                raise ValueError("Usa un objeto JSON.")
            if ruta == "/previsualizar":
                return self._json(d.previsualizar(datos))
            if ruta == "/iniciar":
                return self._json(dict(ok=True, id=d.iniciar(datos)), 202)
            if ruta == "/home":
                d.home(datos.get("confirmado"))
                return self._json(dict(ok=True), 202)
            if ruta in ("/manual/activar", "/manual/mover", "/manual/terminar"):
                d.manual(ruta.rsplit("/", 1)[1], datos)
                return self._json(dict(ok=True), 202)
            if ruta == "/parar":
                d.parar()
                return self._json(dict(ok=True))
            if ruta == "/optica":
                with d._lock:
                    carpeta = ruta_pasada(d.salida, datos["id"])
                    resultado = guardar_optica(carpeta, datos)
                return self._json(resultado)
            if ruta == "/video-xy":
                with d._lock:
                    carpeta = ruta_pasada(d.salida, datos["id"])
                    if "inicio_grabacion_unix_s" in datos:
                        if not (carpeta / self.grabacion).is_file():
                            raise ValueError("La grabación de cámara todavía no está guardada.")
                        resultado = guardar_seguimiento_camara(carpeta, datos)
                    else:
                        resultado = guardar_video_xy(carpeta, datos)
                return self._json(resultado)
        except (ValueError, TypeError, KeyError, OSError) as e:
            return self._json(dict(error=str(e)), 400)
        self._json(dict(error="Ruta inexistente."), 404)


def descargar_video_plano(carpeta):
    metadatos = carpeta / "video_xy.json"
    datos = carpeta / "video_xy.csv"
    if not metadatos.is_file() or not datos.is_file():
        return None
    resumen = json.loads((carpeta / "resumen.json").read_text())
    with datos.open(newline="") as f:
        return video_en_plano(carpeta, list(csv.DictReader(f)), json.loads(metadatos.read_text()), resumen)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--puerto", default="sim", help="sim o /dev/delta_stm32")
    cli.add_argument("--web-puerto", type=int, default=8870)
    cli.add_argument("--red", action="store_true")
    cli.add_argument("--abrir-navegador", action="store_true")
    cli.add_argument("--adjuntar-video", nargs=2, metavar=("ID", "ARCHIVO"), help="Archivar video en una pasada física")
    args = cli.parse_args()
    if args.adjuntar_video:
        ident, video = args.adjuntar_video
        print(adjuntar_video(ruta_pasada(RAIZ / "RESULTADOS", ident), Path(video)))
        return
    if args.puerto != "sim":
        import subprocess
        real = Path(args.puerto).resolve(strict=True)
        uso = subprocess.run(["fuser", str(real)], capture_output=True)
        if uso.returncode != 1:
            cli.error(f"{real} está ocupado o no se pudo confirmar acceso exclusivo.")
    d = Comparador(args.puerto)
    servidor = None
    terminar = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: terminar.set())
    try:
        servidor = ServidorWeb(d, puerto=args.web_puerto, red=args.red,
                               html=RAIZ / "interfaz.html", manejador=ManejadorPruebas)
        print("\n".join(servidor.urls()), flush=True)
        if args.abrir_navegador:
            url = f"http://127.0.0.1:{servidor.puerto}/?t={servidor.token}"
            if not webbrowser.open(url):
                print("Abre en el navegador la dirección completa indicada arriba.", flush=True)
        terminar.wait()
    except KeyboardInterrupt:
        pass
    finally:
        if servidor is not None:
            servidor.cerrar()
        d.cerrar()


if __name__ == "__main__":
    main()
