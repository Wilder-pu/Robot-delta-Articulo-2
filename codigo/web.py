"""Servidor web del Delta para la tableta (solo librería estándar: nada que instalar).

  GET  /salud                 (sin clave) responde «ok»: para comprobar que la red llega al servidor
  GET  /                      la página (visor.html: vista del robot + controles + ventosa + pruebas + registro)
  GET  /estado                estado en vivo (JSON) que publica el controlador;  /estado?pruebas=1 además pide los finales de carrera en vivo
  GET  /ensayos               resultados de las trayectorias de prueba (error del efector por control)
  GET  /geom                  borde del espacio de trabajo (solo se calcula una vez; la página mira "gv")
  GET  /datos                 puertos serie
  POST /accion?a=NOMBRE&arg=X una acción (x+, home, paro, homing, tomar ...); ver controlador.Delta.ACCIONES

Seguridad: toda petición lleva la clave ?t=... (se guarda en datos/token.txt para que la dirección no cambie entre arranques).
Por defecto solo escucha en 127.0.0.1 (usa un túnel SSH o el navegador de la propia Raspberry); con red=True escucha en toda la red:
úsalo solo en una red de confianza (la clave viaja sin cifrar por HTTP).  La clave NO es un paro de seguridad: el paro de emergencia
real debe cortar la potencia de los drivers por hardware.
"""
import os
import json
import time
import socket
import secrets
import hmac
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

AQUI = os.path.dirname(os.path.abspath(__file__))
MAX_CUERPO = 64 * 1024                                                 # una acción son unos pocos bytes
CSP = "default-src 'self'; script-src 'self' 'unsafe-inline'; style-src 'self' 'unsafe-inline'; img-src 'self' data:; connect-src 'self'; frame-ancestors 'none'"


def _json_default(o):
    try:
        import numpy as np
        if isinstance(o, np.integer): return int(o)
        if isinstance(o, np.floating): return float(o)
        if isinstance(o, np.bool_): return bool(o)
        if isinstance(o, np.ndarray): return o.tolist()
    except ImportError:
        pass
    return str(o)


def leer_token(carpeta, token=None):
    """La clave persiste en datos/token.txt (así la dirección que guardes en la tableta sigue valiendo)."""
    if token: return token
    ruta = os.path.join(carpeta, "token.txt")
    try:
        with open(ruta, encoding="utf-8") as f:
            t = f.read().strip()
            if len(t) >= 8: return t
    except OSError:
        pass
    t = secrets.token_urlsafe(9)
    try:
        os.makedirs(carpeta, exist_ok=True)
        with open(ruta, "w", encoding="utf-8") as f: f.write(t + "\n")
        os.chmod(ruta, 0o600)
    except OSError:
        pass
    return t


def direcciones_lan():
    """IPs (v4) de esta máquina distintas de 127.x, la de la ruta por defecto primero."""
    ips = []
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.connect(("10.255.255.255", 1)); ips.append(s.getsockname()[0]); s.close()
    except OSError:
        pass
    try:
        for ip in socket.gethostbyname_ex(socket.gethostname())[2]:
            if not ip.startswith("127.") and ip not in ips: ips.append(ip)
    except OSError:
        pass
    return [ip for ip in ips if not ip.startswith("127.")]


class _Manejador(BaseHTTPRequestHandler):
    server_version = "DeltaRPi5"
    protocol_version = "HTTP/1.1"
    csp = CSP

    def log_message(self, *a): pass

    # ---- utilidades
    def _consulta(self): return parse_qs(urlparse(self.path).query)

    def _ok_clave(self):
        t = self._consulta().get("t", [""])[0] or self.headers.get("X-Token", "")
        return hmac.compare_digest(t.encode(), self.server.web.token.encode())

    def _responder(self, codigo, cuerpo, tipo="application/json"):
        b = cuerpo.encode("utf-8") if isinstance(cuerpo, str) else cuerpo
        self.send_response(codigo); self.send_header("Content-Type", tipo + ("; charset=utf-8" if tipo.startswith(("text/", "application/json")) else ""))
        self.send_header("Content-Length", str(len(b))); self.send_header("Cache-Control", "no-store"); self.send_header("X-Content-Type-Options", "nosniff")
        if tipo.startswith("text/html"): self.send_header("Content-Security-Policy", self.csp)
        self.end_headers()
        if self.command != "HEAD": self.wfile.write(b)

    def _json(self, obj, codigo=200):
        self._responder(codigo, json.dumps(obj, default=_json_default, separators=(",", ":")))

    # ---- GET
    def do_GET(self):
        ruta = urlparse(self.path).path; w = self.server.web; d = w.delta
        if ruta == "/favicon.ico": return self._responder(204, b"", "image/x-icon")
        if ruta == "/salud":                                                 # sin clave: sirve para comprobar desde la tableta que la red llega al servidor
            return self._responder(200, "Delta: el servidor responde. Si la página no abre, falta la clave: usa la dirección COMPLETA (termina en ?t=...).\n", "text/plain")
        if not self._ok_clave(): return self._responder(403, "falta la clave (?t=...): usa la dirección completa que imprime el programa (la que termina en ?t=XXXX)", "text/plain")
        q = self._consulta()
        if ruta == "/": return self._responder(200, w.pagina(), "text/html")
        if ruta == "/estado":
            if q.get("pruebas", [""])[0] == "1": d.t_pruebas = time.time()      # la pestaña Pruebas está abierta: el controlador lee los finales de carrera en vivo
            if q.get("enc", [""])[0] == "1": d.t_enc = time.time()              # la pestaña Encoders está abierta: lee las cuentas, errores y velocidades de los lazos en vivo
            return self._json(d.estado())
        if ruta == "/ensayos": return self._json(d.lista_ensayos())
        if ruta == "/geom": return self._json(d.geometria())
        if ruta == "/datos":
            try: from enlace import listar_puertos; puertos = listar_puertos()
            except Exception: puertos = []
            return self._json(dict(dv=d.dv, puertos=puertos, puerto=d.puerto_pedido))
        self._responder(404, "no existe", "text/plain")

    do_HEAD = do_GET

    # ---- POST
    def do_POST(self):
        w = self.server.web; d = w.delta; ruta = urlparse(self.path).path
        if not self._ok_clave(): return self._responder(403, "falta la clave", "text/plain")
        q = self._consulta()
        try: n = int(self.headers.get("Content-Length", "0") or 0)
        except ValueError: n = 0
        if n > MAX_CUERPO: return self._json(dict(ok=False, error="petición demasiado grande"), 413)
        cuerpo = self.rfile.read(n) if n > 0 else b""
        if ruta == "/accion":
            a = q.get("a", [""])[0]; arg = q.get("arg", [""])[0]
            if cuerpo and cuerpo[:1] == b"{":
                try: j = json.loads(cuerpo.decode("utf-8")); a = j.get("a", a); arg = str(j.get("arg", arg))
                except ValueError: pass
            ok, msg = d.accion(a, arg)
            return self._json(dict(ok=ok, accion=a, mensaje=msg), 200 if ok else 400)
        self._responder(404, "no existe", "text/plain")


class ServidorWeb:
    def __init__(self, delta, puerto=8765, red=False, token=None, html=None, manejador=_Manejador):
        self.delta = delta; self.red = bool(red); self.puerto = puerto
        self.token = leer_token(delta.carpeta, token)
        self.ruta_html = html or os.path.join(AQUI, "visor.html"); self._html = None
        host = "0.0.0.0" if red else "127.0.0.1"; self.srv = None
        for p in range(puerto, puerto + 20):
            try:
                self.srv = ThreadingHTTPServer((host, p), manejador); self.puerto = p; break
            except OSError:
                continue
        if self.srv is None: raise OSError(f"no encontré un puerto libre entre {puerto} y {puerto + 19}")
        self.srv.web = self; self.srv.daemon_threads = True
        self.hilo = threading.Thread(target=self.srv.serve_forever, daemon=True, name="web-delta"); self.hilo.start()

    def pagina(self):
        if self._html is None or os.environ.get("DELTA_DEV"):
            with open(self.ruta_html, "rb") as f: self._html = f.read()
        return self._html

    def urls(self):
        t = f"?t={self.token}"
        if not self.red: return [f"http://127.0.0.1:{self.puerto}/{t}"]
        host = socket.gethostname()
        return [f"http://{ip}:{self.puerto}/{t}" for ip in direcciones_lan()] + [f"http://{host}.local:{self.puerto}/{t}"]

    def cerrar(self):
        try: self.srv.shutdown(); self.srv.server_close()
        except Exception: pass
