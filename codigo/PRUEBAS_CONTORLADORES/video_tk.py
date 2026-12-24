"""Captura y análisis óptico para la interfaz Tkinter."""
import json
import math
from pathlib import Path
import queue
import shutil
import subprocess
import tempfile
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
from urllib.request import urlopen

import numpy as np

from resultados import guardar_optica, guardar_seguimiento_camara, guardar_video_xy

CELULAR = "http://10.42.0.195:8080/shot.jpg"


def opencv():
    try:
        import cv2
    except ImportError as error:
        raise RuntimeError("Instala python3-opencv para usar el video en Tkinter.") from error
    return cv2


def imagen_tk(cv, cuadro, ancho, alto, padre):
    h, w = cuadro.shape[:2]
    escala = min(max(1, ancho) / w, max(1, alto) / h, 1)
    rgb = cv.cvtColor(cv.resize(cuadro, (max(1, round(w * escala)), max(1, round(h * escala)))),
                      cv.COLOR_BGR2RGB)
    h, w = rgb.shape[:2]
    return tk.PhotoImage(master=padre, format="PPM", data=f"P6\n{w} {h}\n255\n".encode() + rgb.tobytes())


def detectar(cv, cuadro):
    hsv = cv.cvtColor(cuadro, cv.COLOR_BGR2HSV)
    amarillo = cv.inRange(hsv, (18, 90, 100), (40, 255, 255))
    discos, _ = cv.findContours(amarillo, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)
    if not discos:
        return None
    disco = cv.convexHull(max(discos, key=cv.contourArea))
    (cx, cy), radio = cv.minEnclosingCircle(disco)
    if radio < 8:
        return None
    x, y, w, h = cv.boundingRect(disco)
    area = np.zeros((h, w), np.uint8)
    cv.drawContours(area, [disco - (x, y)], 0, 255, -1)
    area = cv.erode(area, np.ones((3, 3), np.uint8))
    valor = hsv[y:y+h, x:x+w, 2]
    kernel = cv.getStructuringElement(cv.MORPH_ELLIPSE, (max(5, 2 * round(.16 * radio) + 1),) * 2)
    contraste = cv.morphologyEx(valor, cv.MORPH_BLACKHAT, kernel)
    for oscuro in (valor < 110, contraste >= 24):
        mascara = np.uint8(oscuro & (area > 0)) * 255
        contornos, _ = cv.findContours(mascara, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)
        for contorno in sorted(contornos, key=cv.contourArea, reverse=True):
            perimetro = cv.arcLength(contorno, True)
            vertices = cv.approxPolyDP(contorno, .025 * perimetro, True).reshape(-1, 2)
            if len(vertices) != 4 or not cv.isContourConvex(vertices):
                continue
            if not .18 * radio**2 < cv.contourArea(vertices) < 2.5 * radio**2:
                continue
            centro = vertices.mean(axis=0)
            if np.linalg.norm(centro - (cx-x, cy-y)) > .45 * radio:
                continue
            ventana = np.zeros_like(area)
            cv.circle(ventana, tuple(np.rint(centro).astype(int)), max(2, round(.16 * radio)), 255, -1)
            puntos, _ = cv.findContours(mascara & ventana, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)
            if not puntos:
                continue
            m = cv.moments(max(puntos, key=cv.contourArea))
            if not m["m00"]:
                continue
            esquinas = vertices + (x, y)
            esquinas = np.roll(esquinas, -int(np.argmin(esquinas[:, 0] + esquinas[:, 1])), axis=0)
            return [x + m["m10"] / m["m00"], y + m["m01"] / m["m00"]], esquinas.tolist()
    return None


class Camara:
    def __init__(self, padre):
        self.padre = padre
        self.hilo = self.cv = self.cuadro = self.grabacion = None
        self.bloqueo = threading.Lock()
        self.autoenfoque_solicitado = True
        self.fps_grabacion = 20
        self.estado_enfoque = ""
        self.punto = None
        self.detener = threading.Event()
        self.eventos = queue.SimpleQueue()
        barra = ttk.Frame(padre)
        barra.pack(fill="x")
        self.fuente = ttk.Combobox(barra, values=("USB", "Celular"), state="readonly", width=9)
        self.fuente.current(0)
        self.fuente.bind("<<ComboboxSelected>>", lambda _: self.actualizar_control_enfoque())
        self.fuente.pack(side="left")
        self.direccion = ttk.Entry(barra, width=40)
        self.direccion.insert(0, CELULAR)
        self.direccion.pack(side="left", padx=5)
        ttk.Button(barra, text="Activar cámara", command=self.abrir).pack(side="left")
        ttk.Button(barra, text="Cerrar cámara", command=self.cerrar).pack(side="left", padx=5)
        fila_enfoque = ttk.Frame(padre)
        fila_enfoque.pack(fill="x", pady=(8, 0))
        self.autoenfoque = tk.BooleanVar(value=True)
        self.boton_enfoque = ttk.Checkbutton(fila_enfoque, text="Autoenfoque continuo USB",
                                           variable=self.autoenfoque, command=self.solicitar_enfoque)
        self.boton_enfoque.pack(side="left")
        self.ampliar = tk.BooleanVar(value=False)
        ttk.Checkbutton(fila_enfoque, text="Ampliar punto central", variable=self.ampliar).pack(side="left", padx=10)
        self.estado_punto = tk.StringVar()
        ttk.Label(fila_enfoque, textvariable=self.estado_punto).pack(side="left")
        self.estado = tk.StringVar(value="Cámara cerrada")
        ttk.Label(padre, textvariable=self.estado).pack(anchor="w", pady=6)
        self.vista = ttk.Label(padre, anchor="center")
        self.vista.pack(fill="both", expand=True)
        self.imagen = None
        self.padre.after(100, self.mostrar)

    def actualizar_control_enfoque(self):
        self.boton_enfoque.configure(state="normal" if self.fuente.get() == "USB" else "disabled")

    def solicitar_enfoque(self):
        self.autoenfoque_solicitado = self.autoenfoque.get()

    def aplicar_enfoque(self, captura, activar):
        propiedad = self.cv.CAP_PROP_AUTOFOCUS
        valor = int(activar)
        try:
            aplicado = captura.set(propiedad, valor)
            lectura = captura.get(propiedad)
        except self.cv.error:
            aplicado = False
            lectura = None
        if not aplicado or lectura != valor:
            return "Autoenfoque USB sin confirmar"
        return "Autoenfoque continuo activo" if activar else "Autoenfoque desactivado"

    def abrir(self):
        if self.hilo is not None and self.hilo.is_alive():
            return
        try:
            self.cv = opencv()
        except RuntimeError as error:
            self.estado.set(str(error))
            return
        fuente = self.direccion.get().strip() if self.fuente.get() == "Celular" else 0
        if isinstance(fuente, str) and not fuente.startswith(("http://", "https://")):
            self.estado.set("Indica la URL HTTP o HTTPS de la imagen JPEG del celular.")
            return
        self.detener.clear()
        self.estado_enfoque = ""
        self.fuente.configure(state="disabled")
        self.estado.set("Abriendo cámara…")
        self.hilo = threading.Thread(target=self.capturar, args=(fuente,), daemon=True)
        self.hilo.start()

    def configurar_usb(self, cap):
        dispositivo = Path("/sys/class/video4linux/video0/name")
        if not dispositivo.is_file() or "Trust USB Camera" not in dispositivo.read_text():
            return 20, "USB"
        cv = self.cv
        formato = cv.VideoWriter_fourcc(*"YUYV")
        ajustes = ((cv.CAP_PROP_FOURCC, formato), (cv.CAP_PROP_FRAME_WIDTH, 640),
                   (cv.CAP_PROP_FRAME_HEIGHT, 480), (cv.CAP_PROP_FPS, 30))
        for propiedad, valor in ajustes:
            cap.set(propiedad, valor)
        if any(abs(cap.get(propiedad) - valor) > .1 for propiedad, valor in ajustes):
            return 20, "Trust USB · formato de 30 fps sin confirmar"
        try:
            subprocess.run(
                ["v4l2-ctl", "-d", "/dev/video0", "--set-ctrl",
                 "auto_exposure=3,power_line_frequency=1,sharpness=20,contrast=50,saturation=40"],
                check=True, capture_output=True, timeout=2,
            )
        except (OSError, subprocess.SubprocessError):
            return 30, "Trust USB · 640 × 480 YUYV · 30 fps · imagen sin confirmar"
        return 30, "Trust USB · 640 × 480 YUYV · 30 fps · nitidez 20 · contraste 50"

    def capturar(self, fuente):
        cv = self.cv
        cap = None
        try:
            fps, perfil = 20, "Celular"
            if fuente == 0:
                cap = cv.VideoCapture(fuente, cv.CAP_V4L2)
                if not cap.isOpened():
                    raise ValueError("No se pudo abrir la cámara USB.")
                fps, perfil = self.configurar_usb(cap)
            self.eventos.put(f"{perfil}. Se grabará al iniciar la pasada.")
            enfoque_anterior = None
            while not self.detener.is_set():
                if cap is None:
                    with urlopen(fuente, timeout=2) as stream:
                        jpeg = stream.read(4 * 1024 * 1024 + 1)
                    if not jpeg or len(jpeg) > 4 * 1024 * 1024:
                        raise ValueError("La imagen del celular está vacía o supera 4 MiB.")
                    cuadro = cv.imdecode(np.frombuffer(jpeg, np.uint8), cv.IMREAD_COLOR)
                else:
                    enfoque = self.autoenfoque_solicitado
                    if enfoque != enfoque_anterior:
                        self.estado_enfoque = self.aplicar_enfoque(cap, enfoque)
                        enfoque_anterior = enfoque
                    _, cuadro = cap.read()
                if cuadro is None:
                    raise ValueError("No se recibió imagen de la cámara.")
                ahora = time.monotonic()
                # Conserva las coordenadas y dimensiones del cuadro que se archiva.
                h, w = cuadro.shape[:2]
                cuadro = cuadro[:h - h % 2, :w - w % 2]
                punto = detectar(cv, cuadro)
                with self.bloqueo:
                    self.cuadro, self.punto = cuadro, punto
                    self.fps_grabacion = fps
                    if self.grabacion:
                        self.grabar(cuadro, ahora, punto)
                if fps != 30:
                    self.detener.wait(.035)
        except (OSError, ValueError, cv.error) as error:
            self.eventos.put(str(error))
        finally:
            if cap is not None:
                cap.release()
            with self.bloqueo:
                self.cuadro = self.punto = None
            self.estado_enfoque = ""

    def mostrar(self):
        while not self.eventos.empty():
            self.estado.set(self.eventos.get_nowait())
        with self.bloqueo:
            cuadro, punto = self.cuadro, self.punto
        if cuadro is not None:
            seguimiento = "Punto central detectado" if punto else "Buscando el punto central"
            self.estado_punto.set(" · ".join(filter(None, (self.estado_enfoque, seguimiento))))
            if punto:
                cuadro = self.marcar_punto(cuadro, punto, self.ampliar.get())
            self.imagen = imagen_tk(self.cv, cuadro, self.vista.winfo_width(), self.vista.winfo_height(), self.vista)
            self.vista.configure(image=self.imagen)
        else:
            self.estado_punto.set("")
            if self.imagen is not None:
                self.vista.configure(image="")
                self.imagen = None
        if self.hilo is not None and not self.hilo.is_alive():
            self.fuente.configure(state="readonly")
        self.padre.after(100, self.mostrar)

    def marcar_punto(self, cuadro, deteccion, ampliar):
        punto, esquinas = deteccion
        vista = cuadro.copy()
        x, y = np.rint(punto).astype(int)
        self.cv.polylines(vista, [np.asarray(esquinas, np.int32)], True, (255, 140, 20), 2)
        self.cv.circle(vista, (x, y), 4, (255, 140, 20), 1)
        if ampliar:
            # Muestra un recorte centrado en el marcador y conserva el video completo.
            radio = max(24, math.ceil(1.5 * np.max(np.linalg.norm(np.asarray(esquinas) - punto, axis=1))))
            vista = vista[max(0, y-radio):y+radio+1, max(0, x-radio):x+radio+1]
            vista = self.cv.resize(vista, None, fx=3, fy=3, interpolation=self.cv.INTER_LINEAR)
        return vista

    def preparar_grabacion(self):
        with self.bloqueo:
            if self.cuadro is None:
                return False
            h, w = self.cuadro.shape[:2]
            w, h = w - w % 2, h - h % 2
            fps = self.fps_grabacion
            with tempfile.NamedTemporaryFile(suffix=".avi", delete=False) as archivo:
                ruta = Path(archivo.name)
            escritor = self.cv.VideoWriter(str(ruta), self.cv.VideoWriter_fourcc(*"MJPG"), fps, (w, h))
            if not escritor.isOpened():
                ruta.unlink(missing_ok=True)
                raise ValueError("No se pudo abrir el archivo de grabación de la cámara.")
            self.grabacion = dict(escritor=escritor, ruta=ruta, inicio=time.time(), reloj=time.monotonic(),
                                  ultimo=-1, cuadro=None, muestras=[], resolucion=(w, h), fps=fps)
            self.grabar(self.cuadro, self.grabacion["reloj"], self.punto)
            self.estado.set("Grabando la pasada…")
            return True

    def grabar(self, cuadro, ahora, punto):
        g = self.grabacion
        t = ahora - g["reloj"]
        indice = round(t * g["fps"])
        if indice <= g["ultimo"]:
            return
        w, h = g["resolucion"]
        if cuadro.shape[:2] != (h, w):
            cuadro = self.cv.resize(cuadro, (w, h))
            punto = detectar(self.cv, cuadro)
        anterior = g["cuadro"] if g["cuadro"] is not None else cuadro
        for _ in range(g["ultimo"] + 1, indice):
            g["escritor"].write(anterior)
        g["escritor"].write(cuadro)
        g["ultimo"], g["cuadro"] = indice, cuadro
        if len(g["muestras"]) < 6000:
            instante = indice / g["fps"]
            g["muestras"].append([instante, *punto] if punto else [instante])

    def finalizar_grabacion(self, carpeta):
        with self.bloqueo:
            g, self.grabacion = self.grabacion, None
        if g is None:
            return
        g["escritor"].release()
        if carpeta is None:
            self.estado.set(f"Grabación temporal en {g['ruta']}")
            return
        try:
            destino = carpeta / "video_camara.avi"
            with destino.open("xb") as archivo:
                try:
                    with g["ruta"].open("rb") as origen:
                        shutil.copyfileobj(origen, archivo)
                except OSError:
                    archivo.close()
                    destino.unlink(missing_ok=True)
                    raise
        except OSError as error:
            self.estado.set(f"{error} · La grabación quedó en {g['ruta']}")
            return
        g["ruta"].unlink(missing_ok=True)
        try:
            datos = dict(inicio_grabacion_unix_s=g["inicio"], fotogramas=g["muestras"],
                         resolucion_px=list(g["resolucion"]))
            guardar_seguimiento_camara(carpeta, datos, video=destino.name)
        except (ValueError, OSError) as error:
            self.estado.set(f"Video guardado · {error}")
        else:
            self.estado.set("Video y seguimiento guardados.")

    def cerrar(self):
        if self.grabacion:
            self.estado.set("La cámara se puede cerrar cuando termine la pasada.")
            return
        self.detener.set()
        self.estado.set("Cámara cerrada")


class AnalisisVideo:
    def __init__(self, root, carpeta, actualizar):
        self.cv = opencv()
        self.cap = None
        self.carpeta, self.actualizar = carpeta, actualizar
        self.calibracion, self.muestras = [], []
        self.pixel = None
        self.ventana = tk.Toplevel(root)
        self.ventana.title("Análisis de video")
        self.ventana.geometry("900x720")
        self.ventana.protocol("WM_DELETE_WINDOW", self.cerrar)
        vista = ttk.Frame(self.ventana, padding=10)
        vista.pack(fill="both", expand=True)
        barra = ttk.Frame(vista)
        barra.pack(fill="x")
        for etiqueta, comando in (("Abrir video", self.abrir), ("Fotograma −", lambda: self.saltar(-1)),
                                  ("Fotograma +", lambda: self.saltar(1)),
                                  ("Usar fotograma como t=0", self.usar_t0),
                                  ("Seguir punto negro", self.seguir), ("Detener seguimiento", self.cancelar_seguimiento)):
            ttk.Button(barra, text=etiqueta, command=comando).pack(side="left", padx=2)
        self.estado = tk.StringVar(value="Abre una grabación y ubica el inicio de la referencia.")
        self.tiempo = tk.StringVar()
        ttk.Label(vista, textvariable=self.estado, wraplength=840).pack(anchor="w")
        ttk.Label(vista, textvariable=self.tiempo).pack(anchor="w")
        self.lienzo = tk.Canvas(vista, background="#111827", highlightthickness=0)
        self.lienzo.pack(fill="both", expand=True)
        self.lienzo.bind("<Button-1>", self.marcar)
        self.lienzo.bind("<Configure>", lambda _: self.dibujar())
        self.cuadro = None
        self.barra = ttk.Scale(vista, from_=0, to=1, command=self.buscar)
        self.barra.pack(fill="x")
        optica = ttk.LabelFrame(vista, text="Verificación óptica con marcas fijas", padding=8)
        optica.pack(fill="x")
        self.valores = {}
        for i, (k, etiqueta) in enumerate((("x", "Marca X (mm)"), ("y", "Marca Y (mm)"),
                                           ("t0", "t=0 en el video (s)"), ("sync", "Método de sincronización"))):
            ttk.Label(optica, text=etiqueta).grid(row=0, column=2*i, sticky="w", padx=3)
            entrada = ttk.Entry(optica, width=8 if i < 3 else 24)
            entrada.grid(row=0, column=2*i+1, sticky="w", padx=3)
            self.valores[k] = entrada
        for i, (etiqueta, comando) in enumerate((
            ("Añadir marca fija", self.agregar_marca), ("Añadir posición del efector", self.agregar_muestra),
            ("Deshacer", self.deshacer), ("Calcular error óptico XY", self.guardar),
        )):
            ttk.Button(optica, text=etiqueta, command=comando).grid(row=1, column=2*i, columnspan=2, pady=4)
        self.archivo = None
        self.trabajo = None
        self.cancelar = threading.Event()
        self.mensajes = queue.SimpleQueue()
        self.orden = []
        self.ventana.after(100, self.progreso)

    def abrir(self):
        if self.trabajo and self.trabajo.is_alive():
            return
        archivo = filedialog.askopenfilename(parent=self.ventana, initialdir=self.carpeta, title="Abrir video")
        if not archivo:
            return
        cap = self.cv.VideoCapture(archivo)
        fps = cap.get(self.cv.CAP_PROP_FPS)
        total = int(cap.get(self.cv.CAP_PROP_FRAME_COUNT))
        if not cap.isOpened() or not math.isfinite(fps) or fps <= 0 or total < 1:
            cap.release()
            self.estado.set("No se pudo leer el video o su frecuencia de fotogramas.")
            return
        if self.cap is not None:
            self.cap.release()
        self.cap, self.archivo, self.fps, self.total = cap, archivo, fps, total
        self.orden.clear()
        self.calibracion.clear()
        self.muestras.clear()
        self.valores["t0"].delete(0, "end")
        self.estado.set("Ubica el inicio de referencia. Haz clic en el video para marcar un píxel.")
        self.barra.configure(to=total-1)
        self.barra.set(0)
        self.buscar(0)

    def buscar(self, indice):
        if self.cap is None:
            return
        self.frame = round(float(indice))
        self.cap.set(self.cv.CAP_PROP_POS_FRAMES, self.frame)
        ok, self.cuadro = self.cap.read()
        self.pixel = None
        if not ok:
            self.tiempo.set("No se pudo leer ese fotograma.")
        self.dibujar()

    def saltar(self, paso):
        if self.cap is not None:
            self.barra.set(min(self.total - 1, max(0, self.frame + paso)))

    def dibujar(self):
        self.lienzo.delete("all")
        if self.cuadro is None:
            return
        w, h = self.lienzo.winfo_width(), self.lienzo.winfo_height()
        self.imagen = imagen_tk(self.cv, self.cuadro, w, h, self.lienzo)
        self.origen = ((w-self.imagen.width())//2, (h-self.imagen.height())//2)
        self.lienzo.create_image(*self.origen, image=self.imagen, anchor="nw")
        texto = f"Fotograma {self.frame + 1}/{self.total}  ·  {self.frame/self.fps:.3f} s"
        if self.pixel:
            texto += f"  ·  u {self.pixel[0]:.1f}  v {self.pixel[1]:.1f}"
        self.tiempo.set(texto)

    def marcar(self, evento):
        if self.cuadro is None:
            return
        x, y = evento.x-self.origen[0], evento.y-self.origen[1]
        if 0 <= x < self.imagen.width() and 0 <= y < self.imagen.height():
            self.pixel = [x*self.cuadro.shape[1]/self.imagen.width(), y*self.cuadro.shape[0]/self.imagen.height()]
            self.dibujar()
            self.lienzo.create_oval(evento.x-4, evento.y-4, evento.x+4, evento.y+4, outline="#ffdc3f", width=2)

    def usar_t0(self):
        if self.cuadro is not None:
            self.valores["t0"].delete(0, "end")
            self.valores["t0"].insert(0, f"{self.frame/self.fps:.6f}")

    def numero(self, clave):
        return float(self.valores[clave].get().strip().replace(",", "."))

    def agregar_marca(self):
        try:
            if self.pixel is None:
                raise ValueError("Marca un píxel en el fotograma.")
            self.calibracion.append([*self.pixel, self.numero("x"), self.numero("y")])
            self.orden.append(self.calibracion)
            self.recuento()
        except ValueError as error:
            self.estado.set(str(error))

    def agregar_muestra(self):
        if self.pixel is None:
            self.estado.set("Marca el centro del efector en el fotograma.")
            return
        t = self.frame/self.fps
        if any(fila[0] == t for fila in self.muestras):
            self.estado.set("Ya hay una posición marcada en ese fotograma.")
            return
        self.muestras.append([t, *self.pixel])
        self.orden.append(self.muestras)
        self.recuento()

    def deshacer(self):
        if self.orden:
            self.orden.pop().pop()
            self.recuento()

    def recuento(self):
        self.estado.set(f"{len(self.calibracion)} marcas fijas · {len(self.muestras)} posiciones del efector")

    def guardar(self):
        try:
            resultado = guardar_optica(self.carpeta, dict(calibracion=self.calibracion, muestras=self.muestras,
                                       video_t0_s=self.numero("t0"), sincronizacion=self.valores["sync"].get(),
                                       video=Path(self.archivo).name if self.archivo else ""))
        except (ValueError, OSError) as error:
            self.estado.set(str(error))
            return
        self.estado.set(f"Medición óptica guardada · {resultado['muestras']} muestras")
        self.actualizar()

    def cancelar_seguimiento(self):
        self.cancelar.set()
        if self.trabajo and self.trabajo.is_alive():
            self.estado.set("Seguimiento detenido.")

    def seguir(self):
        if self.cap is None or (self.trabajo and self.trabajo.is_alive()):
            return
        try:
            t0 = self.numero("t0")
            if not 0 <= t0 < self.total/self.fps:
                raise ValueError("El inicio de referencia debe estar dentro del video.")
            resumen = json.loads((self.carpeta / "resumen.json").read_text())
            duracion = resumen["trayectoria"]["duracion_s"]
        except (ValueError, OSError) as error:
            self.estado.set(str(error))
            return
        self.cancelar.clear()
        self.estado.set("Buscando el punto y las cuatro esquinas…")
        self.trabajo = threading.Thread(target=self.rastrear, args=(self.archivo, t0, duracion), daemon=True)
        self.trabajo.start()

    def rastrear(self, archivo, t0, duracion):
        cap = self.cv.VideoCapture(archivo)
        try:
            inicio = math.ceil(t0 * self.fps - .0001)
            fin = min(self.total, math.floor((t0+duracion) * self.fps) + 1)
            paso = max(1, math.ceil((fin-inicio)/6000))
            cap.set(self.cv.CAP_PROP_POS_FRAMES, inicio)
            muestras, cuadrados, descartados = [], [], 0
            for i in range(inicio, fin):
                if self.cancelar.is_set():
                    return
                if (i-inicio) % paso:
                    cap.grab()
                    continue
                ok, cuadro = cap.read()
                if not ok:
                    break
                punto = detectar(self.cv, cuadro)
                if punto is None:
                    descartados += 1
                    continue
                muestras.append([i/self.fps, *punto[0]])
                cuadrados.append(punto[1])
            if self.cancelar.is_set():
                return
            guardar_video_xy(self.carpeta, dict(muestras=muestras, cuadrados=cuadrados,
                             video=Path(archivo).name, video_t0_s=t0, fotogramas_descartados=descartados,
                             sincronizacion="Inicio de referencia marcado en el video"))
        except (ValueError, OSError, self.cv.error) as error:
            self.mensajes.put((str(error), False))
        else:
            self.mensajes.put((f"Trayectoria guardada · {len(muestras)} detecciones · {descartados} descartados", True))
        finally:
            cap.release()

    def progreso(self):
        while not self.mensajes.empty():
            mensaje, listo = self.mensajes.get_nowait()
            self.estado.set(mensaje)
            if listo:
                self.actualizar()
        self.ventana.after(100, self.progreso)

    def cerrar(self):
        self.cancelar.set()
        if self.cap is not None:
            self.cap.release()
        self.ventana.destroy()
