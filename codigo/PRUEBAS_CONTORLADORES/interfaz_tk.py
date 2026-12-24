"""Banco de ensayos Delta para escritorio."""
import argparse
from collections import deque
import csv
import math
from pathlib import Path
import queue
import signal
import subprocess
import sys
import threading
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from comparador import Comparador, MODOS, ajustes_controlador, campos_controlador
from detalle_pasada import detalle_pasada
from resultados import adjuntar_video, ruta_pasada
from video_tk import Camara, AnalisisVideo

FIGURAS = {"Cuadrado": ("cuadrado", "Lado"), "Círculo": ("circulo", "Diámetro"),
           "Hexágono": ("hexagono", "Distancia entre caras")}
COLORES = ("#1662b5", "#aa470d", "#168061", "#864da8")


def numero(texto):
    return float(texto.strip().replace(",", "."))


class Grafica(tk.Canvas):
    def __init__(self, padre, x, y, igual=False, centrada=False, estilos=()):
        super().__init__(padre, height=150, width=300, background="white", highlightthickness=0)
        self.ejes = x, y
        self.igual = igual
        self.centrada = centrada
        self.estilos = estilos
        self.series = ()
        self.anotaciones = ()
        self.bind("<Configure>", lambda _: self.dibujar())

    def mostrar(self, *series, anotaciones=()):
        self.series = series
        self.anotaciones = anotaciones
        self.dibujar()

    def dibujar(self):
        self.delete("all")
        w, h = self.winfo_width(), self.winfo_height()
        if w < 130 or h < 90:
            return
        izquierda, arriba, derecha, abajo = 62, 34 + 17 * len(self.anotaciones), w - 17, h - 36
        if abajo <= arriba:
            return
        self.create_text(7, 12, anchor="w", text=self.ejes[1], fill="#334155")
        self.create_text(derecha, h - 10, anchor="e", text=self.ejes[0], fill="#334155")
        for i, (linea, color) in enumerate(self.anotaciones):
            self.create_text(izquierda, 32 + 17 * i, text=linea, fill=color, anchor="w")
        datos = [(nombre, [(x, y) for x, y in puntos if math.isfinite(x) and math.isfinite(y)])
                 for nombre, puntos in self.series]
        puntos = [p for _, serie in datos for p in serie]
        if not puntos:
            self.create_text(w / 2, h / 2, text="Sin muestras", fill="#475569")
            return
        xs, ys = zip(*puntos)
        cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
        dx, dy = max(max(xs) - min(xs), .02) * 1.1, max(max(ys) - min(ys), .02) * 1.1
        if self.centrada:
            cx = cy = 0
            dx = max(max(abs(x) for x in xs), .01) * 2.2
            dy = max(max(abs(y) for y in ys), .01) * 2.2
        if self.igual:
            escala = max(dx / (derecha - izquierda), dy / (abajo - arriba))
            dx, dy = escala * (derecha - izquierda), escala * (abajo - arriba)
        for i in range(5):
            fraccion = i / 4
            x = izquierda + fraccion * (derecha - izquierda)
            y = abajo - fraccion * (abajo - arriba)
            self.create_line(x, arriba, x, abajo, fill="#94a3b8" if self.centrada and i == 2 else "#e2e8f0")
            self.create_line(izquierda, y, derecha, y, fill="#94a3b8" if self.centrada and i == 2 else "#e2e8f0")
            self.create_text(x, abajo + 10, text=f"{cx + (fraccion - .5) * dx:.3g}")
            self.create_text(izquierda - 6, y, anchor="e", text=f"{cy + (fraccion - .5) * dy:.3g}")
        leyenda = derecha
        trazos = list(enumerate(zip(datos, COLORES)))
        for indice, ((nombre, serie), color) in (trazos if self.estilos else reversed(trazos)):
            if not serie:
                continue
            etiqueta = self.create_text(leyenda, 13, anchor="e", text=nombre, fill=color)
            leyenda = self.bbox(etiqueta)[0] - 15
            coords = [(izquierda + ((x - cx) / dx + .5) * (derecha - izquierda),
                       abajo - ((y - cy) / dy + .5) * (abajo - arriba)) for x, y in serie]
            if len(coords) > 1:
                estilo = self.estilos[indice] if self.estilos else {}
                self.create_line([v for punto in coords for v in punto], fill=color, width=2, **estilo)
            else:
                x, y = coords[0]
                self.create_oval(x - 3, y - 3, x + 3, y + 3, fill=color, outline="")


class Banco:
    titulo = "Banco de ensayos Delta"

    def __init__(self, root, comparador):
        self.root, self.delta = root, comparador
        self.cerrando = False
        self.clave = self.id = self.id_grabacion = None
        self.pos = self.indice_imu = 0
        self.fk, self.imu, self.lateral = [], deque(maxlen=2000), deque(maxlen=2000)
        self.referencia = []
        self.resultados = {}
        self.tareas = queue.Queue()
        self.revision = 0
        root.title(self.titulo)
        root.geometry("1180x800")
        root.minsize(960, 700)
        estilo = ttk.Style(root)
        if "clam" in estilo.theme_names():
            estilo.theme_use("clam")
        estilo.configure("Titulo.TLabel", font=("TkDefaultFont", 18, "bold"))
        estilo.configure("Paro.TButton", foreground="#a51d24", font=("TkDefaultFont", 10, "bold"))
        exterior = ttk.Frame(root, padding=14)
        exterior.pack(fill="both", expand=True)
        cabecera = ttk.Frame(exterior)
        cabecera.pack(fill="x", pady=(0, 9))
        ttk.Label(cabecera, text=self.titulo, style="Titulo.TLabel").pack(side="left")
        self.paro = ttk.Button(cabecera, text="Parar", command=lambda: self.accion(self.parar),
                               style="Paro.TButton", state="disabled")
        self.paro.pack(side="right")
        ttk.Label(cabecera, text="SIMULACIÓN" if comparador.simulacion else "ROBOT FÍSICO").pack(
            side="right", padx=12)
        self.estado = tk.StringVar()
        ttk.Label(exterior, textvariable=self.estado, wraplength=950).pack(fill="x", pady=(0, 8))
        self.tabs = ttk.Notebook(exterior)
        self.tabs.pack(fill="both", expand=True)
        self.pasada()
        self.historial()
        cam = ttk.Frame(self.tabs, padding=12)
        self.tabs.add(cam, text="Cámara")
        self.camara = Camara(cam)
        root.protocol("WM_DELETE_WINDOW", self.cerrar)
        self.actualizar_historial()
        self.actualizar()

    def entrada(self, padre, fila, columna, etiqueta, valor, opciones=None):
        texto = tk.StringVar(value=valor)
        ttk.Label(padre, text=etiqueta).grid(row=fila, column=columna, sticky="w", padx=4, pady=3)
        if opciones:
            campo = ttk.Combobox(padre, textvariable=texto, values=opciones, state="readonly", width=21)
        else:
            campo = ttk.Entry(padre, textvariable=texto, width=23)
        campo.grid(row=fila, column=columna + 1, sticky="ew", padx=4, pady=3)
        return texto

    def pasada(self):
        vista = ttk.Frame(self.tabs, padding=10)
        self.tabs.add(vista, text="Pasada")
        vista.columnconfigure(1, weight=1)
        vista.rowconfigure(0, weight=1)
        izq = ttk.Frame(vista)
        izq.grid(row=0, column=0, sticky="nsew", padx=(0, 14))
        der = ttk.Frame(vista)
        der.grid(row=0, column=1, sticky="nsew")
        configuracion = ttk.LabelFrame(izq, text="Trayectoria", padding=8)
        configuracion.pack(fill="x")
        self.datos = {}
        for fila, (clave, etiqueta, valor, opciones) in enumerate((
            ("nombre", "Nombre", "", None),
            ("controlador", "Controlador", MODOS["pd_pi"], tuple(MODOS.values())),
            ("figura", "Figura", "Cuadrado", tuple(FIGURAS)),
            ("velocidad", "Velocidad pico (mm/s)", "90", None),
            ("tamano", "Lado (mm)", "100", None),
            ("anclaje", "Ubicar por", "Centro", ("Centro", "Punto de inicio")),
            ("x", "X (mm)", "0", None), ("y", "Y (mm)", "0", None),
            ("z", "Z (mm)", "-255.94", None),
        )):
            self.datos[clave] = self.entrada(configuracion, fila, 0, etiqueta, valor, opciones)
        self.etiqueta_tamano = configuracion.grid_slaves(row=4, column=0)[0]
        for clave, var in self.datos.items():
            if clave not in ("nombre", "controlador"):
                var.trace_add("write", self.invalidar)
        self.datos["controlador"].trace_add("write", lambda *_: self.invalidar())
        self.ajustes = ttk.Button(configuracion, text="Parámetros del controlador", command=self.editar_parametros)
        self.ajustes.grid(
            row=9, columnspan=2, sticky="ew", padx=4, pady=5)
        self.parametros = {}
        botones = ttk.Frame(izq)
        botones.pack(fill="x", pady=8)
        self.prev = ttk.Button(botones, text="Previsualizar", command=self.previsualizar)
        self.prev.pack(side="left")
        self.inicio = ttk.Button(botones, text="Iniciar pasada", command=self.iniciar, state="disabled")
        self.inicio.pack(side="left", padx=4)
        self.home = ttk.Button(botones, text="Home", command=self.homing)
        self.home.pack(side="left")
        manual = ttk.LabelFrame(izq, text="Movimiento manual", padding=7)
        manual.pack(fill="x")
        self.activar = ttk.Button(manual, text="Home y activar", command=self.activar_manual)
        self.activar.grid(row=0, column=0)
        self.terminar = ttk.Button(manual, text="Terminar", command=lambda: self.mover("terminar"), state="disabled")
        self.terminar.grid(row=0, column=1)
        self.paso = ttk.Combobox(manual, values=(1, 10, 20), width=5, state="readonly")
        self.paso.set("1")
        self.paso.grid(row=0, column=2, padx=5)
        ttk.Label(manual, text="mm").grid(row=0, column=3)
        self.movimientos = []
        for i, (eje, sentido) in enumerate((e, s) for e in "xyz" for s in (-1, 1)):
            boton = ttk.Button(manual, text=f"{eje.upper()}{'+' if sentido > 0 else '−'}", width=9,
                               command=lambda e=eje, s=sentido: self.mover(
                                   "mover", eje=e, sentido=s, paso=int(self.paso.get())), state="disabled")
            boton.grid(row=1 + i // 4, column=i % 4, pady=3)
            self.movimientos.append(boton)
        self.usar = ttk.Button(manual, text="Usar como inicio", command=self.usar_inicio, state="disabled")
        self.usar.grid(row=2, column=2, columnspan=2)
        self.vista_duracion = tk.StringVar()
        ttk.Label(der, textvariable=self.vista_duracion).pack(anchor="w")
        self.xyz = tk.StringVar(value="Posición XYZ · —")
        self.imu_estado = tk.StringVar()
        ttk.Label(der, textvariable=self.xyz).pack(anchor="w")
        ttk.Label(der, textvariable=self.imu_estado).pack(anchor="w", pady=(0, 5))
        self.xy = Grafica(der, "X (mm)", "Y (mm)", igual=True)
        self.aceleracion = Grafica(der, "t (s)", "IMU (m/s²)")
        self.exceso = Grafica(der, "t (s)", "Exceso perpendicular (m/s²)")
        for grafica in (self.xy, self.aceleracion, self.exceso):
            grafica.pack(fill="both", expand=True, pady=3)

    def invalidar(self, *_):
        self.clave = None
        if hasattr(self, "inicio"):
            self.inicio.state(["disabled"])
            if not self.delta.estado()["ocupado"]:
                self.referencia = []
                self.vista_duracion.set("")
                self.xy.mostrar()
        self.etiqueta_tamano.configure(text=FIGURAS[self.datos["figura"].get()][1] + " (mm)")

    def controlador(self):
        return next(k for k, v in MODOS.items() if v == self.datos["controlador"].get())

    def editar_parametros(self):
        modo = self.controlador()
        campos = campos_controlador(modo)
        if not campos:
            messagebox.showinfo("Parámetros", "Solo cinemática no tiene ganancias ajustables.", parent=self.root)
            return
        dialogo = tk.Toplevel(self.root)
        dialogo.title(MODOS[modo])
        dialogo.transient(self.root)
        dialogo.grab_set()
        cuerpo = ttk.Frame(dialogo, padding=12)
        cuerpo.pack()
        anteriores = self.parametros.get(modo, {})
        valores = {k: self.entrada(cuerpo, i, 0, c["etiqueta"], anteriores.get(k, c["defecto"]))
                   for i, (k, c) in enumerate(campos.items())}

        def guardar():
            try:
                ajustes = {k: numero(v.get()) for k, v in valores.items()}
                ajustes_controlador(modo, ajustes)
            except ValueError as error:
                messagebox.showerror("Parámetros", str(error), parent=dialogo)
                return
            self.parametros[modo] = ajustes
            dialogo.destroy()

        def restaurar():
            for k, campo in campos.items():
                valores[k].set(campo["defecto"])

        ttk.Button(cuerpo, text="Restaurar valores iniciales", command=restaurar).grid(row=len(campos), column=0)
        ttk.Button(cuerpo, text="Aplicar", command=guardar).grid(row=len(campos), column=1)

    def configuracion(self):
        datos = {k: v.get() for k, v in self.datos.items()}
        for k in ("x", "y", "z", "velocidad", "tamano"):
            datos[k] = numero(datos[k])
        datos["figura"] = FIGURAS[datos["figura"]][0]
        datos["anclaje"] = "centro" if datos["anclaje"] == "Centro" else "inicio"
        datos["controlador"] = self.controlador()
        datos["parametros"] = self.parametros.get(datos["controlador"], {})
        return datos

    def accion(self, funcion):
        if self.cerrando:
            return
        try:
            return funcion()
        except (ValueError, OSError, RuntimeError) as error:
            messagebox.showerror("Banco Delta", str(error), parent=self.root)

    def previsualizar(self):
        def calcular():
            if self.delta.estado()["ocupado"]:
                return
            vista = self.delta.previsualizar(self.configuracion())
            self.clave = vista["clave"]
            self.referencia, self.fk = vista["puntos"], []
            self.trazar_xy()
            self.vista_duracion.set(f"Duración de referencia · {vista['duracion_s']:.2f} s")
        self.accion(calcular)

    def confirmar(self, texto):
        return self.delta.simulacion or messagebox.askyesno("Robot físico", texto, parent=self.root)

    def iniciar(self):
        if not self.confirmar("¿Está despejado el recorrido desde Home y está lista la grabación?"):
            return

        def lanzar():
            if self.delta.estado()["ocupado"] or self.en_serie():
                return
            datos = dict(self.configuracion(), clave=self.clave, confirmado=True)
            self.ejecutar_pasada(datos)

        self.accion(lanzar)

    def ejecutar_pasada(self, datos, *, requiere_camara=False):
        if requiere_camara and self.camara.detener.is_set():
            raise ValueError("Activa la cámara antes de ejecutar el protocolo físico.")
        grabando = self.camara.preparar_grabacion()
        if requiere_camara and not grabando:
            raise ValueError("Activa la cámara antes de ejecutar el protocolo físico.")
        try:
            ident = self.lanzar_pasada(datos)
        except Exception:
            if grabando:
                self.camara.finalizar_grabacion(None)
            raise
        if grabando:
            self.id_grabacion = ident
        return ident

    def en_serie(self):
        return False

    def parar(self):
        self.delta.parar()

    def lanzar_pasada(self, datos):
        return self.delta.iniciar(datos)

    def homing(self):
        if self.confirmar("¿Está libre el recorrido hasta los finales de carrera?"):
            self.accion(lambda: self.delta.home(True))

    def activar_manual(self):
        if self.confirmar("¿Está libre el recorrido para Home y el movimiento manual?"):
            self.mover("activar", confirmado=True)

    def mover(self, accion, **datos):
        def ejecutar():
            if accion == "mover":
                datos["velocidad"] = numero(self.datos["velocidad"].get())
            self.delta.manual(accion, datos)
        self.accion(ejecutar)

    def usar_inicio(self):
        posicion = self.delta.estado()["posicion_manual"]
        if posicion is not None:
            self.datos["anclaje"].set("Punto de inicio")
            for eje, valor in zip("xyz", posicion):
                self.datos[eje].set(f"{valor:.4f}")

    def trazar_xy(self):
        self.xy.mostrar(("Referencia", [p[:2] for p in self.referencia]),
                        ("Encoders", [p[1:3] for p in self.fk]))

    @staticmethod
    def aceleraciones(grafica, imu):
        grafica.mostrar(*[(eje, [(p[0], p[i]) for p in imu]) for i, eje in enumerate("XYZ", 1)])

    def actualizar(self):
        if self.cerrando:
            return
        try:
            estado = self.delta.estado()
            actual = estado["actual"]
            ocupado, manual = estado["ocupado"], estado["manual"]
            libre = not ocupado and not manual and not self.en_serie()
            self.estado.set(actual.get("mensaje", ""))
            self.imu_estado.set("IMU simulada" if self.delta.simulacion else
                                f"BNO055 · {'En línea' if estado['imu']['ok'] else 'Sin datos'}")
            for boton, habilitado in ((self.inicio, libre and self.clave is not None),
                                       (self.prev, not ocupado), (self.ajustes, not ocupado), (self.home, libre), (self.activar, libre),
                                       (self.paro, ocupado or manual or self.en_serie()), (self.terminar, manual and not ocupado),
                                       (self.usar, manual and not ocupado and estado["posicion_manual"] is not None),
                                       *((b, manual and not ocupado) for b in self.movimientos)):
                boton.state(["!disabled" if habilitado else "disabled"])
            self.leer_telemetria(estado)
            if self.id_grabacion and not ocupado:
                carpeta = self.delta.salida / self.id_grabacion
                self.camara.finalizar_grabacion(carpeta if carpeta.is_dir() else None)
                self.id_grabacion = None
            if getattr(self, "estaba_ocupado", False) and not ocupado:
                self.actualizar_historial()
            self.estaba_ocupado = ocupado
            while not self.tareas.empty():
                self.tareas.get_nowait()()
        finally:
            self.root.after(180, self.actualizar)

    def leer_telemetria(self, estado):
        lote = self.delta.telemetria(self.id, self.pos, self.indice_imu)
        if lote["id"] and lote["id"] != self.id:
            self.id = lote["id"]
            self.referencia = lote["referencia"]
            self.fk.clear()
            self.imu.clear()
            self.lateral.clear()
            self.trazar_xy()
        self.pos, self.indice_imu = lote["siguiente_pos"], lote["siguiente_imu"]
        if lote["posicion"]:
            self.fk.extend(lote["posicion"])
            self.trazar_xy()
        if lote["imu"]:
            self.imu.extend(lote["imu"])
            self.lateral.extend(lote.get("exceso_perpendicular", ()))
            limite = self.imu[-1][0] - 8
            self.aceleraciones(self.aceleracion, [p for p in self.imu if p[0] >= limite])
            self.exceso.mostrar(("Magnitud", [p for p in self.lateral if p[0] >= limite]))
        p = estado["posicion_manual"] if estado["manual"] else self.fk[-1][1:] if self.fk else None
        if p is not None:
            self.xyz.set("   ".join(f"{eje} {valor:.2f} mm" for eje, valor in zip("XYZ", p)))
        else:
            self.xyz.set("Posición XYZ · —")

    def historial(self):
        vista = ttk.Frame(self.tabs, padding=10)
        self.tabs.add(vista, text="Resultados")
        barra = ttk.Frame(vista)
        barra.pack(fill="x", pady=(0, 8))
        ttk.Button(barra, text="Actualizar", command=self.actualizar_historial).pack(side="left")
        ttk.Button(barra, text="Abrir carpeta", command=self.abrir_carpeta).pack(side="left", padx=5)
        ttk.Button(barra, text="Adjuntar video", command=self.archivar_video).pack(side="left")
        ttk.Button(barra, text="Analizar video", command=self.analizar_video).pack(side="left", padx=5)
        ttk.Button(barra, text="Exportar posición IMU", command=self.exportar_imu).pack(side="right")
        lista = ttk.Frame(vista)
        lista.pack(fill="x")
        columnas = ("nombre", "modo", "figura", "estado", "rms", "vibracion", "comparacion")
        self.tabla = ttk.Treeview(lista, columns=columnas, show="headings", height=5, selectmode="browse")
        for k, titulo, ancho in zip(columnas, ("Nombre", "Controlador", "Figura", "Estado", "RMS FK (mm)",
                                               "IMU 4–35 Hz (m/s²)", "Referencia"),
                                     (170, 150, 90, 85, 95, 135, 125)):
            self.tabla.heading(k, text=titulo)
            self.tabla.column(k, width=ancho)
        self.tabla.tag_configure("misma", background="#dfedfa")
        scroll = ttk.Scrollbar(lista, command=self.tabla.yview)
        self.tabla.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        self.tabla.pack(fill="x", expand=True)
        self.tabla.bind("<<TreeviewSelect>>", self.cargar_detalle)
        self.descripcion = tk.StringVar()
        ttk.Label(vista, textvariable=self.descripcion, wraplength=900).pack(anchor="w", pady=4)
        graficas = ttk.Notebook(vista)
        graficas.pack(fill="both", expand=True)
        xy = ttk.Frame(graficas, padding=6)
        graficas.add(xy, text="Trayectoria")
        self.xy_resultado = Grafica(xy, "X (mm)", "Y (mm)", igual=True)
        self.xy_resultado.pack(fill="both", expand=True)
        imu = ttk.Frame(graficas, padding=6)
        graficas.add(imu, text="Aceleración")
        self.imu_resultado = Grafica(imu, "t (s)", "IMU (m/s²)")
        self.imu_resultado.pack(fill="both", expand=True)
        self.exceso_resultado = Grafica(imu, "t (s)", "Exceso perpendicular (m/s²)")
        self.exceso_resultado.pack(fill="both", expand=True)
        inercial = ttk.Frame(graficas, padding=6)
        graficas.add(inercial, text="IMU, encoders y video")
        self.modos_imu = {"Pasa-bajos y paradas": "filtrada", "Kalman original": "kalman",
                          "Fusión IMU + encoders": "fusion"}
        self.modo_imu = ttk.Combobox(inercial, values=tuple(self.modos_imu), state="readonly", width=25)
        self.modo_imu.current(0)
        self.modo_imu.pack(anchor="w")
        self.modo_imu.bind("<<ComboboxSelected>>", lambda _: self.trazar_inercial())
        self.xy_imu = Grafica(inercial, "X relativo (mm)", "Y relativo (mm)", igual=True)
        self.xy_imu.pack(fill="both", expand=True)
        self.comparacion_imu = tk.StringVar()
        self.muestra_imu = tk.StringVar()
        ttk.Label(inercial, textvariable=self.comparacion_imu).pack(anchor="w")
        self.deslizador = ttk.Scale(inercial, from_=0, to=0, command=self.ver_muestra)
        self.deslizador.pack(fill="x")
        ttk.Label(inercial, textvariable=self.muestra_imu).pack(anchor="w")
        video = ttk.Frame(graficas, padding=6)
        graficas.add(video, text="Trayectoria por video")
        self.xy_video = Grafica(video, "X relativo (mm)", "Y relativo (mm)", igual=True)
        self.xy_video.pack(fill="both", expand=True)
        self.resumen_video = tk.StringVar()
        ttk.Label(video, textvariable=self.resumen_video).pack(anchor="w")
        alineadas = ttk.Frame(graficas, padding=6)
        graficas.add(alineadas, text="Superponer contornos")
        alineadas.columnconfigure(0, weight=1)
        alineadas.columnconfigure(1, weight=1)
        alineadas.rowconfigure(1, weight=1)
        controles = ttk.Frame(alineadas)
        controles.grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 5))
        self.corregir_giro = tk.BooleanVar(value=False)
        ttk.Checkbutton(controles, text="Corregir giro", variable=self.corregir_giro,
                        command=self.trazar_angulos).pack(side="left", padx=(0, 14))
        self.contornos_visibles = {}
        for nombre in ("Referencia", "Encoders", "Video", "Óptica"):
            variable = self.contornos_visibles[nombre] = tk.BooleanVar(value=True)
            ttk.Checkbutton(controles, text=nombre, variable=variable,
                            command=self.trazar_angulos).pack(side="left", padx=(0, 10))
        self.xy_alineada = Grafica(
            alineadas, "X centrado (mm)", "Y centrado (mm)", igual=True, centrada=True,
            estilos=({}, {"dash": (7, 5)}, {"dash": (2, 3)}, {"dash": (9, 3, 2, 3)}))
        self.xy_alineada.grid(row=1, column=0, sticky="nsew", padx=(0, 4))
        self.error_alineado = Grafica(alineadas, "Tiempo de referencia (s)", "Error de contorno (mm)")
        self.error_alineado.grid(row=1, column=1, sticky="nsew", padx=(4, 0))
        ttk.Label(alineadas, text="Cada contorno se centra en (0, 0). El error mide la distancia al segmento "
                  "más cercano de la referencia.").grid(row=2, column=0, columnspan=2, sticky="w", pady=(5, 0))
        self.detalle = {}

    def id_seleccionado(self):
        seleccion = self.tabla.selection()
        return seleccion[0] if seleccion else None

    def carpeta_elegida(self):
        return ruta_pasada(self.delta.salida, self.id_seleccionado() or "")

    def actualizar_historial(self):
        try:
            datos = self.delta.historial()
        except (ValueError, OSError) as error:
            self.descripcion.set(str(error))
            return
        seleccionado = self.id_seleccionado()
        self.tabla.delete(*self.tabla.get_children())
        self.resultados = {r["id"]: r for r in datos}
        for r in datos:
            rms = r.get("seguimiento_fk", {}).get("rms_mm")
            vib = r.get("vibracion", {}).get("rms_4_35_m_s2")
            self.tabla.insert("", "end", iid=r["id"], values=(
                r.get("nombre", r["id"]), r["etiqueta"], r["trayectoria"]["figura"], r["estado"],
                f"{rms:.3f}" if rms is not None else "", f"{vib:.3f}" if vib is not None else "",
                r["comparacion"]))
        if seleccionado in self.resultados:
            self.tabla.selection_set(seleccionado)

    def en_segundo_plano(self, trabajo, entregar, fallar):
        def ejecutar():
            try:
                resultado = trabajo()
            except Exception as error:
                self.tareas.put(lambda e=str(error): fallar(e))
            else:
                self.tareas.put(lambda: entregar(resultado))
        threading.Thread(target=ejecutar, daemon=True).start()

    def cargar_detalle(self, _=None):
        ident = self.id_seleccionado()
        if not ident:
            return
        r = self.resultados[ident]
        for iid, resumen in self.resultados.items():
            misma = r["comparacion"] == resumen["comparacion"] and resumen["estado"] == "completo"
            self.tabla.item(iid, tags=("misma",) if misma else ())
        self.revision += 1
        revision = self.revision
        self.mostrar_detalle({})
        mensaje = r.get("error_cierre") or r.get("error") or r.get("inicio_referencia_utc", "")
        self.descripcion.set(f"{ident}  ·  {mensaje}")
        carpeta = self.delta.salida / ident

        def mostrar(datos):
            if revision == self.revision and self.id_seleccionado() == ident:
                self.mostrar_detalle(datos)

        self.en_segundo_plano(lambda: detalle_pasada(carpeta, incluir_angulos=True), mostrar,
                              lambda error: self.descripcion.set(error) if revision == self.revision else None)

    def mostrar_detalle(self, datos):
        self.detalle = datos
        self.xy_resultado.mostrar(("Referencia", [p[:2] for p in datos.get("ref", [])]),
                                  ("Encoders", [p[:2] for p in datos.get("fk", [])]),
                                  ("Óptica", datos.get("opt", [])))
        self.aceleraciones(self.imu_resultado, datos.get("imu", []))
        self.exceso_resultado.mostrar(("Magnitud", datos.get("exceso_perpendicular", [])))
        video = datos.get("video") or {}
        self.xy_video.mostrar(("Referencia", datos.get("video_ref", [])),
                              ("Encoders", datos.get("video_fk", [])),
                              ("Video", [p[1:3] for p in datos.get("video_xy", [])]))
        mediana = video.get("calibracion", {}).get("mediana_mm_por_pixel")
        texto = f"{video['muestras']} detecciones" if "muestras" in video else ""
        if mediana is not None:
            texto += f"  ·  Escala mediana {mediana:.4g} mm/px"
        self.resumen_video.set(texto)
        self.trazar_angulos()
        self.trazar_inercial()

    def trazar_angulos(self):
        datos = self.detalle.get("angulos") or {}
        series = datos.get("series", {})
        corregir = self.corregir_giro.get()
        referencia = datos.get("referencia", []) if self.contornos_visibles["Referencia"].get() else []
        curvas, distancias = [("Referencia", referencia)], [("", [])]
        notas_xy, notas_error = [], []
        for nombre, color in zip(("Encoders", "Video", "Óptica"), COLORES[1:]):
            serie = series.get(nombre) if self.contornos_visibles[nombre].get() else None
            curvas.append((nombre, serie["xy" if corregir else "xy_centrado"] if serie else []))
            distancias.append((nombre, serie["distancia" if corregir else "distancia_centrada"] if serie else []))
            if not serie:
                continue
            error = serie["error" if corregir else "error_centrado"]
            if corregir:
                notas_xy.append((f"{nombre}  ·  Giro {serie['angulo_deg']:+.2f}°"
                                 f"  ·  RMS antes del giro {serie['error_centrado']['rms_mm']:.3f} mm", color))
            notas_error.append((f"{nombre}  ·  RMS {error['rms_mm']:.3f}  ·  Pico {error['pico_mm']:.3f}"
                                f"  ·  P95 {error['p95_mm']:.3f} mm", color))
        self.xy_alineada.mostrar(*curvas, anotaciones=notas_xy)
        self.error_alineado.mostrar(*distancias, anotaciones=notas_error)

    def trazar_inercial(self):
        datos = self.detalle.get("inercial", {})
        modo = self.modos_imu[self.modo_imu.get()]
        self.muestras = datos.get("modos", {}).get(modo, [])
        self.xy_imu.mostrar(("Referencia", datos.get("referencia", [])), ("Encoders", datos.get("encoders", [])),
                            ("Video", datos.get("video", [])), ("IMU", [p[1:3] for p in self.muestras]))
        diferencias = datos.get("diferencias", {}).get(modo, {})
        self.comparacion_imu.set("  ·  ".join(
            f"{nombre} RMS {v['rms_mm']:.3f} / pico {v['pico_mm']:.3f} mm"
            for nombre, v in diferencias.items() if v) or datos.get("aviso", ""))
        self.deslizador.configure(to=max(0, len(self.muestras) - 1))
        self.deslizador.set(0)
        self.ver_muestra(0)

    def ver_muestra(self, indice):
        if self.muestras:
            t, x, y, z = self.muestras[round(float(indice))]
            self.muestra_imu.set(f"t {t:.3f} s  ·  X {x:.2f}  Y {y:.2f}  Z {z:.2f} mm")
        else:
            self.muestra_imu.set("")

    def abrir_carpeta(self):
        self.accion(lambda: subprocess.Popen(["xdg-open", str(self.carpeta_elegida())]))

    def archivar_video(self):
        def archivar():
            carpeta = self.carpeta_elegida()
            archivo = filedialog.askopenfilename(parent=self.root, title="Seleccionar el video de la pasada")
            if archivo:
                self.en_segundo_plano(lambda: adjuntar_video(carpeta, Path(archivo)),
                                     lambda ruta: self.descripcion.set(f"Video guardado en {ruta.name}"),
                                     lambda error: messagebox.showerror("Adjuntar video", error, parent=self.root))
        self.accion(archivar)

    def analizar_video(self):
        self.accion(lambda: AnalisisVideo(self.root, self.carpeta_elegida(), self.cargar_detalle))

    def exportar_imu(self):
        modos = self.detalle.get("inercial", {}).get("modos", {})
        if not modos:
            messagebox.showinfo("Exportar posición IMU", "Selecciona una pasada con datos de IMU.", parent=self.root)
            return
        archivo = filedialog.asksaveasfilename(parent=self.root, initialfile="posicion_imu.csv", defaultextension=".csv")
        if not archivo:
            return

        def exportar():
            with open(archivo, "w", newline="") as f:
                salida = csv.writer(f)
                salida.writerow(["t_s", *(f"{m}_{e}_rel_mm" for m in modos for e in "xyz")])
                salida.writerows([filas[0][0], *(v for fila in filas for v in fila[1:])]
                                 for filas in zip(*modos.values()))
        self.accion(exportar)

    def cerrar(self):
        if self.cerrando:
            return
        self.cerrando = True
        self.paro.state(["disabled"])
        self.cierre_listo = False
        self.estado.set("Deteniendo y cerrando el banco…")

        def terminar():
            try:
                self.delta.cerrar()
            finally:
                self.tareas.put(self.salir)

        def esperar():
            try:
                self.tareas.get_nowait()()
            except queue.Empty:
                pass
            if not self.cierre_listo:
                self.root.after(100, esperar)

        threading.Thread(target=terminar).start()
        self.root.after(100, esperar)

    def salir(self):
        carpeta = self.delta.salida / self.id_grabacion if self.id_grabacion else None
        self.camara.finalizar_grabacion(carpeta if carpeta and carpeta.is_dir() else None)
        self.camara.cerrar()
        self.cierre_listo = True
        self.root.quit()


def main(clase_banco=Banco, carpeta_paper=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--puerto", default="sim", help="sim o /dev/delta_stm32")
    args = parser.parse_args()
    try:
        root = tk.Tk()
    except tk.TclError as error:
        parser.exit(1, f"No se pudo abrir la pantalla de Tkinter. {error}\n")
    banco = delta = None
    try:
        if args.puerto != "sim":
            real = Path(args.puerto).resolve(strict=True)
            if subprocess.run(["fuser", str(real)], capture_output=True).returncode != 1:
                raise ValueError(f"{real} está ocupado o no se pudo confirmar el acceso exclusivo.")
        salida = carpeta_paper
        if salida is not None and args.puerto == "sim":
            salida = salida / "Simulacion"
        delta = Comparador(args.puerto, salida)
        banco = clase_banco(root, delta)
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: root.after_idle(banco.cerrar))
        root.mainloop()
    except (ValueError, OSError) as error:
        parser.exit(1, f"{error}\n")
    finally:
        if delta is not None and (banco is None or not banco.cerrando):
            delta.cerrar()
        root.destroy()


if __name__ == "__main__":
    main()
