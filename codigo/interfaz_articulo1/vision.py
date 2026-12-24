"""Cámara, detección del marcador, tablero y calibración intrínseca (Artículo 1)."""
import csv
import json
import math
from pathlib import Path
import subprocess
import threading
import time

import numpy as np

try:
    import cv2
except ImportError:  # la interfaz avisa si falta
    cv2 = None

DISPOSITIVO = "/dev/video0"
ANCHO, ALTO, FPS = 1920, 1080, 30
MARCADOR_MM = 10.0          # lado exterior del cuadrado del efector


def detectar(img, usar_punto=False, exigir_cuadrado=False):
    """Marcador del efector: disco amarillo con un cuadrado negro de 10 mm y un punto de 1 mm en el centro (la referencia es el cuadrado/punto, no el disco).
    El centro es el centroide del anillo negro (simétrico y estable); usar_punto=True usa el punto central, más borroso.
    Devuelve dict(x, y, radio, punto) en píxeles de `img`, o None."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    # el disco es mucho más claro y saturado que el cartón del fondo
    brillo = hsv[..., 2]
    umbral_v = max(170, int(np.percentile(brillo, 97)) - 45)
    m = cv2.inRange(hsv, (28, 55, umbral_v), (75, 255, 255))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    contornos, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    mejor = None
    for c in contornos:
        a = cv2.contourArea(c)
        if a < 300:
            continue
        casco = cv2.convexHull(c)
        p = cv2.arcLength(casco, True)
        circ = 4 * np.pi * cv2.contourArea(casco) / (p * p + 1e-9)
        if circ < .8:
            continue
        if mejor is None or a > mejor[0]:
            mejor = (a, casco)
    if mejor is None:
        return None
    (cx, cy), r = cv2.minEnclosingCircle(mejor[1])
    if r < 10:
        return None
    # El centro del disco amarillo puede salir sesgado (cables, bordes): la referencia es el CUADRADO negro interior (10 mm) y su punto central.
    # Se busca el cuadrado dentro de un círculo pequeño y se recentra dos veces sobre él.
    V = hsv[..., 2].astype(np.float32)
    ref = float(np.median(V[cv2.circle(np.zeros(V.shape, np.uint8), (int(cx), int(cy)), int(.8 * r), 255, -1) > 0]))
    gx, gy, fuente = cx, cy, None
    for rad in (.75, .6, .6):
        rr = int(rad * r)
        x0, y0 = max(0, int(gx) - rr), max(0, int(gy) - rr)
        x1, y1 = min(img.shape[1], int(gx) + rr + 1), min(img.shape[0], int(gy) + rr + 1)
        sub = V[y0:y1, x0:x1]
        disco = np.zeros(sub.shape, np.uint8)
        cv2.circle(disco, (int(gx) - x0, int(gy) - y0), rr, 255, -1)
        oscuro = np.uint8((sub < .8 * ref) & (disco > 0)) * 255
        n, lab, est, cen = cv2.connectedComponentsWithStats(oscuro)
        if n <= 1:
            break
        k = 1 + int(np.argmax(est[1:, cv2.CC_STAT_AREA]))      # el anillo del cuadrado
        if est[k, cv2.CC_STAT_AREA] < .01 * np.pi * r * r:
            break
        pts = cv2.findNonZero(np.uint8(lab == k) * 255)
        casco = cv2.convexHull(pts)
        mom = cv2.moments(casco)
        if mom["m00"] <= 0:
            break
        gx, gy, fuente = mom["m10"] / mom["m00"] + x0, mom["m01"] / mom["m00"] + y0, "cuadrado"
    if fuente is None:
        if exigir_cuadrado:
            return None
        return dict(x=float(cx), y=float(cy), radio=float(r), punto=False, fuente="disco")
    if usar_punto:
        rv = max(4, int(round(.14 * r)))
        gi, gj = int(round(gx)), int(round(gy))
        ya, yb, xa, xb = max(0, gj - rv), gj + rv + 1, max(0, gi - rv), gi + rv + 1
        ven = V[ya:yb, xa:xb]
        w = np.clip(.85 * ref - ven, 0, None)
        if ven.size and w.sum() > 0 and ven.min() < .75 * ref:
            yy, xx = np.mgrid[ya:ya + ven.shape[0], xa:xa + ven.shape[1]]
            return dict(x=float((w * xx).sum() / w.sum()), y=float((w * yy).sum() / w.sum()), radio=float(r), punto=True, fuente="punto")
    return dict(x=float(gx), y=float(gy), radio=float(r), punto=False, fuente="cuadrado")


def dibujar(img, det, texto=""):
    if det:
        c = (int(round(det["x"])), int(round(det["y"])))
        cv2.circle(img, c, int(det["radio"]), (0, 255, 0), 2)
        cv2.drawMarker(img, c, (0, 0, 255), cv2.MARKER_CROSS, 24, 2)
    if texto:
        cv2.putText(img, texto, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 3)
        cv2.putText(img, texto, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 0), 1)
    return img


class Camara:
    """Captura 1080p MJPG en un hilo; guarda el último cuadro y, si se pide, graba con marca de tiempo por cuadro."""

    def __init__(self):
        self.cap = None
        self.hilo = None
        self.alto_hilo = threading.Event()
        self.bloqueo = threading.Lock()
        self.cuadro = None
        self.t_cuadro = 0.
        self.fps = 0.
        self.escritor = None
        self.tiempos = []
        self.indice = 0
        self.error = ""

    @property
    def abierta(self):
        return self.cap is not None and self.cap.isOpened()

    def abrir(self, dispositivo=DISPOSITIVO):
        self.cerrar()
        cap = cv2.VideoCapture(dispositivo, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, ANCHO)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, ALTO)
        cap.set(cv2.CAP_PROP_FPS, FPS)
        ok, _ = cap.read()
        if not ok:
            cap.release()
            raise RuntimeError(f"No se pudo leer la cámara en {dispositivo}.")
        self.cap, self.dispositivo = cap, dispositivo
        self.alto_hilo.clear()
        self.hilo = threading.Thread(target=self._bucle, name="camara", daemon=True)
        self.hilo.start()
        return dict(ancho=int(cap.get(3)), alto=int(cap.get(4)), fps_solicitado=cap.get(5))

    def _bucle(self):
        previo = None
        while not self.alto_hilo.is_set():
            ok, f = self.cap.read()
            t = time.time()
            if not ok:
                self.error = "la cámara dejó de entregar cuadros"
                break
            if previo:
                inst = 1 / max(t - previo, 1e-3)
                self.fps = inst if not self.fps else .9 * self.fps + .1 * inst
            previo = t
            with self.bloqueo:
                self.cuadro, self.t_cuadro = f, t
                if self.escritor is not None:
                    self.escritor.write(f)
                    self.tiempos.append(t)

    def ultimo(self):
        with self.bloqueo:
            return (None, 0.) if self.cuadro is None else (self.cuadro.copy(), self.t_cuadro)

    def esperar_cuadro_nuevo(self, tras, timeout=1.0):
        fin = time.time() + timeout
        while time.time() < fin:
            f, t = self.ultimo()
            if f is not None and t > tras:
                return f, t
            time.sleep(.005)
        return None, 0.

    def v4l2(self, **controles):
        args = ["v4l2-ctl", "-d", self.dispositivo]
        for k, v in controles.items():
            args += ["-c", f"{k}={v}"]
        subprocess.run(args, capture_output=True, timeout=5)

    def exposicion(self, auto, valor=100):
        """valor en unidades de 100 µs (3 a 8192). auto=True devuelve el control a la cámara."""
        if auto:
            self.v4l2(auto_exposure=3)
        else:
            self.v4l2(auto_exposure=1, exposure_time_absolute=int(valor))

    def grabar(self, ruta_avi):
        with self.bloqueo:
            self.tiempos = []
            self.escritor = cv2.VideoWriter(str(ruta_avi), cv2.VideoWriter_fourcc(*"MJPG"), FPS, (ANCHO, ALTO))

    def detener_grabacion(self, ruta_tiempos):
        with self.bloqueo:
            esc, tiempos = self.escritor, self.tiempos
            self.escritor, self.tiempos = None, []
        if esc is not None:
            esc.release()
        with open(ruta_tiempos, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(("cuadro", "t_unix_s"))
            w.writerows(enumerate(tiempos))
        return len(tiempos)

    def cerrar(self):
        self.alto_hilo.set()
        if self.hilo is not None:
            self.hilo.join(timeout=2)
        if self.cap is not None:
            self.cap.release()
        self.cap = self.hilo = None
        self.cuadro = None


def seguir_video(avi, tiempos_csv, progreso=None, parar=None):
    """Detecta el marcador en cada cuadro del video. Busca en una ventana alrededor de la última posición.
    Devuelve (t_unix, x_px, y_px, detectado) como arreglos."""
    with open(tiempos_csv) as f:
        t = np.array([float(r["t_unix_s"]) for r in csv.DictReader(f)])
    cap = cv2.VideoCapture(str(avi))
    x = np.full(len(t), np.nan)
    y = np.full(len(t), np.nan)
    ult = None
    for i in range(len(t)):
        if parar is not None and parar.is_set():
            break
        ok, f = cap.read()
        if not ok:
            break
        det = None
        if ult is not None:
            ox, oy = int(max(0, ult[0] - 150)), int(max(0, ult[1] - 150))
            det = detectar(f[oy:oy + 300, ox:ox + 300], exigir_cuadrado=True)
            if det:
                det["x"] += ox
                det["y"] += oy
        if det is None:
            det = detectar(f, exigir_cuadrado=True)
        if det:
            x[i], y[i] = det["x"], det["y"]
            ult = (det["x"], det["y"])
        else:
            ult = None
        if progreso and i % 15 == 0:
            progreso(i, len(t))
    cap.release()
    return t, x, y, np.isfinite(x)


# ---------- tablero e intrínsecos ----------
def generar_tablero_pdf(ruta, columnas=10, filas=7, lado_mm=25.0, dpi=300):
    """Tablero de ajedrez a escala real en A4 horizontal. Esquinas internas: (columnas-1) x (filas-1)."""
    from PIL import Image, ImageDraw
    px = lambda mm: int(round(mm / 25.4 * dpi))
    hoja = Image.new("L", (px(297), px(210)), 255)
    d = ImageDraw.Draw(hoja)
    x0 = (hoja.width - px(columnas * lado_mm)) // 2
    y0 = (hoja.height - px(filas * lado_mm)) // 2
    for j in range(filas):
        for i in range(columnas):
            if (i + j) % 2 == 0:
                d.rectangle([x0 + px(i * lado_mm), y0 + px(j * lado_mm),
                             x0 + px((i + 1) * lado_mm) - 1, y0 + px((j + 1) * lado_mm) - 1], fill=0)
    d.text((px(10), px(5)), f"Tablero {columnas}x{filas} cuadros de {lado_mm:g} mm - imprimir al 100 % (sin ajustar a la pagina)", fill=0)
    hoja.save(ruta, "PDF", resolution=dpi)
    return dict(esquinas_internas=(columnas - 1, filas - 1), lado_mm=lado_mm)


def buscar_tablero(gris, patron):
    # findChessboardCornersSB es mucho más robusto que el clásico con este tablero (cuadros negros rayados por la impresión)
    ok, esq = cv2.findChessboardCornersSB(gris, patron, cv2.CALIB_CB_EXHAUSTIVE + cv2.CALIB_CB_ACCURACY)
    if ok:
        return esq.astype(np.float32)
    ok, esq = cv2.findChessboardCorners(gris, patron, cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        return None
    return cv2.cornerSubPix(gris, esq, (11, 11), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, .001))


def calibrar_intrinseca(carpeta_fotos, patron, lado_mm):
    """Calibra con las fotos *.png de `carpeta_fotos`. Devuelve dict con matriz, distorsión, RMS de reproyección."""
    objeto = np.zeros((patron[0] * patron[1], 3), np.float32)
    objeto[:, :2] = np.mgrid[0:patron[0], 0:patron[1]].T.reshape(-1, 2) * lado_mm
    obj, img, usadas = [], [], []
    tam = None
    for foto in sorted(Path(carpeta_fotos).glob("*.png")):
        g = cv2.imread(str(foto), cv2.IMREAD_GRAYSCALE)
        tam = g.shape[::-1]
        esq = buscar_tablero(g, patron)
        if esq is not None:
            obj.append(objeto)
            img.append(esq)
            usadas.append(foto.name)
    if len(obj) < 10:
        raise RuntimeError(f"Solo {len(obj)} fotos con tablero detectado; hacen falta al menos 10 (ideal 15 o más).")
    rms, K, dist, rv, tv = cv2.calibrateCamera(obj, img, tam, None, None)
    errores = []
    for o, i, r, t in zip(obj, img, rv, tv):
        p, _ = cv2.projectPoints(o, r, t, K, dist)
        errores.append(float(np.sqrt(np.mean(np.sum((p.reshape(-1, 2) - i.reshape(-1, 2)) ** 2, axis=1)))))
    return dict(rms_reproyeccion_px=float(rms), error_por_foto_px=errores, fotos_usadas=usadas, resolucion=list(tam),
                K=K.tolist(), distorsion=dist.ravel().tolist(), patron=list(patron), lado_mm=lado_mm)


# ---------- guía de poses para la calibración intrínseca (solo mientras dura la calibración) ----------
def rasgos_pose(esq, patron, forma):
    """Rasgos de una foto del tablero: celda 3x3 del centro, fracción de área, inclinación e rotación en el plano."""
    e = esq.reshape(-1, 2)
    c, f = patron
    tl, tr, bl, br = e[0], e[c - 1], e[(f - 1) * c], e[-1]
    h, w = forma[:2]
    centro = e.mean(axis=0)
    area = .5 * abs((tr[0] - tl[0]) * (br[1] - tl[1]) - (br[0] - tl[0]) * (tr[1] - tl[1])) \
        + .5 * abs((br[0] - tl[0]) * (bl[1] - tl[1]) - (bl[0] - tl[0]) * (br[1] - tl[1]))
    izq, der = np.linalg.norm(bl - tl), np.linalg.norm(br - tr)
    sup, inf = np.linalg.norm(tr - tl), np.linalg.norm(br - bl)
    giro = math.degrees(math.atan2(tr[1] - tl[1], tr[0] - tl[0]))
    return dict(celda=(min(2, int(3 * centro[1] / h)), min(2, int(3 * centro[0] / w))), area=float(area / (w * h)),
                incl_lr=float(izq / der), incl_ud=float(sup / inf), giro=float(giro))


def guia_faltantes(rasgos):
    """Lista de lo que aún falta para una calibración variada. Lista vacía = suficiente variedad."""
    n = len(rasgos)
    falta = []
    if n < 15:
        falta.append(f"Faltan {15 - n} fotos para llegar a 15.")
    nombres = ("arriba", "centro", "abajo"), ("izquierda", "centro", "derecha")
    vacias = [f"{nombres[0][i]}-{nombres[1][j]}" for i in range(3) for j in range(3)
              if not any(r["celda"] == (i, j) for r in rasgos)]
    if vacias:
        falta.append("Sin fotos con el tablero en: " + ", ".join(vacias) + ".")
    cuenta = lambda f: sum(1 for r in rasgos if f(r))
    pedidos = (("inclinado hacia la izquierda (lado izquierdo más lejos)", lambda r: r["incl_lr"] < .93),
               ("inclinado hacia la derecha (lado derecho más lejos)", lambda r: r["incl_lr"] > 1.07),
               ("inclinado con el borde superior más lejos", lambda r: r["incl_ud"] < .93),
               ("inclinado con el borde inferior más lejos", lambda r: r["incl_ud"] > 1.07))
    for texto, f in pedidos:
        if cuenta(f) < 2:
            falta.append(f"Faltan fotos con el tablero {texto} ({cuenta(f)}/2).")
    if cuenta(lambda r: abs(r["giro"]) > 25) < 2:
        falta.append(f"Faltan fotos con el tablero girado en el plano más de 25° ({cuenta(lambda r: abs(r['giro']) > 25)}/2).")
    if cuenta(lambda r: r["area"] < .10) < 2:
        falta.append("Faltan fotos con el tablero lejos (pequeño en la imagen).")
    if cuenta(lambda r: r["area"] > .30) < 2:
        falta.append("Faltan fotos con el tablero cerca (ocupando buena parte de la imagen).")
    return falta


def tablero_visible_rapido(img, patron):
    """Comprobación barata (media resolución) para el indicador en vivo. Devuelve esquinas a escala completa o None."""
    pq = cv2.resize(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), None, fx=.5, fy=.5)
    ok, esq = cv2.findChessboardCorners(pq, patron, cv2.CALIB_CB_FAST_CHECK + cv2.CALIB_CB_ADAPTIVE_THRESH)
    return esq * 2 if ok else None
