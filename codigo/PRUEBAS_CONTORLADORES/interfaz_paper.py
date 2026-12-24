"""Banco de escritorio para los ensayos del artículo Delta."""

from collections import defaultdict, deque
import csv
from itertools import product
import json
import math
from pathlib import Path
import random
from statistics import median
import tkinter as tk
from tkinter import ttk

from interfaz_tk import Banco, FIGURAS, MODOS, ajustes_controlador, campos_controlador, main
from resultados import json_atomico


SALIDA = Path(__file__).resolve().parents[1] / "Resultados_paper"
DIAGNOSTICOS = (
    "Calibración óptica y sincronización",
    "Geometría, HOME y verificación cinemática",
    "Masas, inercias, motores y drivers",
    "Encoders, IMU y tiempos de ejecución",
    "Escalón y barrido articular",
    "Impacto y vibración estructural",
    "Carga, perturbación y robustez",
    "MuJoCo y validación reservada",
)


def matriz(controladores, figuras, velocidades, replicas, semilla):
    rng = random.Random(semilla)
    filas = []
    for sesion in (1, 2):
        bloque = list(product(controladores, figuras, velocidades, range(1, replicas + 1)))
        rng.shuffle(bloque)
        for orden, (control, figura, velocidad, replica) in enumerate(bloque, 1):
            filas.append(dict(id=f"S{sesion}-{orden:03}", sesion=sesion, controlador=control,
                              figura=figura, velocidad=velocidad,
                              replica=(sesion - 1) * replicas + replica))
    return filas


class BancoPaper(Banco):
    titulo = "Banco de pruebas Paper"

    def __init__(self, root, comparador):
        super().__init__(root, comparador)
        self.ruta_plan = self.delta.salida / "protocolo_paper.json"
        self.plan = json.loads(self.ruta_plan.read_text()) if self.ruta_plan.is_file() else None
        self.corrida = None
        self.lote = None
        self.en_curso = None
        self.crear_plan()
        self.crear_bitacora()
        self.crear_clasificacion()

    def crear_plan(self):
        pagina = ttk.Frame(self.tabs, padding=12)
        self.tabs.insert(0, pagina, text="Protocolo")
        self.tabs.select(pagina)
        formulario = ttk.LabelFrame(pagina, text="Diseño factorial · dos sesiones", padding=8)
        formulario.pack(fill="x")
        self.controles = {}
        for columna, (clave, titulo) in enumerate(MODOS.items()):
            valor = tk.BooleanVar(value=clave in ("pd_pi", "mpc"))
            self.controles[clave] = valor
            ttk.Checkbutton(formulario, text=titulo, variable=valor).grid(row=0, column=columna, sticky="w")
        self.velocidades = self.entrada(formulario, 1, 0, "Velocidades mm/s", "90, 150, 300")
        self.replicas = self.entrada(formulario, 2, 0, "Réplicas por sesión", "2")
        self.semilla = self.entrada(formulario, 3, 0, "Semilla", "20261209")
        self.criterios = self.entrada(formulario, 4, 0, "Criterios de aceptación y exclusión", "")
        self.campo_criterios = formulario.grid_slaves(row=4, column=1)[0]
        self.campo_criterios.grid_configure(columnspan=4)
        ttk.Label(formulario, wraplength=650, text=(
            "Obligatorio. Ejemplo: aceptar pasadas completas con video sincronizado. "
            "Registrar y repetir las pasadas con fallo de Home, sin cobertura óptica suficiente "
            "o con pérdida de sincronización."
        )).grid(row=5, column=1, columnspan=4, sticky="w", padx=4)
        self.tamanos = {
            figura: self.entrada(formulario, fila, 0, f"{figura} · {unidad.lower()} (mm)", "100")
            for fila, (figura, (_, unidad)) in enumerate(FIGURAS.items(), 6)
        }
        self.boton_plan = ttk.Button(formulario, text="Guardar e iniciar", command=lambda: self.accion(self.enviar_plan))
        self.boton_plan.grid(row=9, column=0, sticky="w", pady=5)
        self.formulario_plan = formulario

        barra = ttk.Frame(pagina)
        barra.pack(fill="x", pady=6)
        self.etiqueta_plan = tk.StringVar()
        ttk.Label(barra, textvariable=self.etiqueta_plan).pack(side="left")
        self.boton_lote = ttk.Button(barra, text="Iniciar / reanudar", command=lambda: self.accion(self.iniciar_lote))
        self.boton_lote.pack(side="right")
        self.alcance = tk.StringVar(value="Ambas sesiones")
        ttk.Combobox(barra, textvariable=self.alcance, width=16, state="readonly",
                     values=("Ambas sesiones", "Sesión 1", "Sesión 2")).pack(side="right", padx=5)
        ttk.Button(barra, text="Cargar corrida", command=lambda: self.accion(self.cargar_corrida)).pack(side="right")
        ttk.Button(barra, text="Preparar piloto", command=lambda: self.accion(self.piloto)).pack(side="right", padx=5)
        self.avance = tk.StringVar()
        ttk.Label(pagina, textvariable=self.avance, wraplength=920).pack(fill="x")
        columnas = ("sesion", "control", "figura", "velocidad", "replica", "estado")
        self.tabla_plan = ttk.Treeview(pagina, columns=columnas, show="tree headings", height=11)
        titulos = ("Sesión", "Controlador", "Figura", "mm/s", "Réplica", "Pasada")
        self.tabla_plan.heading("#0", text="Corrida")
        self.tabla_plan.column("#0", width=85, stretch=False)
        for clave, titulo, ancho in zip(columnas, titulos, (65, 150, 90, 70, 70, 200)):
            self.tabla_plan.heading(clave, text=titulo)
            self.tabla_plan.column(clave, width=ancho)
        scroll = ttk.Scrollbar(pagina, command=self.tabla_plan.yview)
        self.tabla_plan.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        self.tabla_plan.pack(fill="both", expand=True)
        self.tabla_plan.bind("<Double-1>", lambda _: self.accion(self.cargar_corrida))
        self.tabs.bind("<<NotebookTabChanged>>", lambda _: self.mostrar_plan(), add="+")
        self.mostrar_plan()

    def guardar_plan(self):
        if self.plan is not None:
            return
        controles = [clave for clave, valor in self.controles.items() if valor.get()]
        criterios = self.criterios.get().strip()
        if not criterios:
            self.campo_criterios.focus_set()
            raise ValueError("Falta «Criterios de aceptación y exclusión». Escribe cuándo se acepta, "
                             "repite o excluye una corrida. Tienes un ejemplo debajo del campo.")
        if len(controles) < 2:
            raise ValueError("Selecciona al menos dos controladores.")
        try:
            velocidades = sorted({float(v.strip()) for v in self.velocidades.get().split(",")})
        except ValueError as error:
            raise ValueError("Escribe las velocidades separadas por comas, por ejemplo 90, 150, 300.") from error
        if len(velocidades) > 10 or not all(math.isfinite(v) and v > 0 for v in velocidades):
            raise ValueError("Indica hasta diez velocidades positivas en mm/s.")
        try:
            replicas = int(self.replicas.get())
        except ValueError as error:
            raise ValueError("Escribe un número entero de réplicas por sesión.") from error
        if not 1 <= replicas <= 10:
            raise ValueError("Indica de 1 a 10 réplicas por sesión.")
        try:
            semilla = int(self.semilla.get())
        except ValueError as error:
            raise ValueError("Escribe un número entero en «Semilla».") from error
        base = {clave: self.datos[clave].get() for clave in ("x", "y", "z", "anclaje")}
        tamanos = {figura: float(valor.get()) for figura, valor in self.tamanos.items()}
        if not all(math.isfinite(v) and v > 0 for v in tamanos.values()):
            raise ValueError("Indica un tamaño válido para cada figura.")
        parametros = {}
        for control in controles:
            efectivos = ajustes_controlador(control, self.parametros.get(control, {}))
            parametros[control] = {clave: efectivos[clave] for clave in campos_controlador(control)}
        filas = matriz(controles, FIGURAS, velocidades, replicas, semilla)
        protocolo = dict(semilla=semilla, criterios=criterios, base=base, tamanos=tamanos,
                         parametros=parametros, corridas=filas)
        json_atomico(self.ruta_plan, protocolo)
        self.plan = protocolo
        self.mostrar_plan()

    def mostrar_plan(self):
        if self.plan is None:
            self.etiqueta_plan.set("Define los criterios y guarda el protocolo antes de la serie.")
            return
        self.formulario_plan.pack_forget()
        self.etiqueta_plan.set(f"{len(self.plan['corridas'])} corridas programadas · semilla {self.plan['semilla']}")
        ultimas = {}
        for resumen in self.delta.historial():
            paper = resumen.get("paper", {})
            if paper.get("tipo") == "factorial":
                ultimas.setdefault(paper["corrida"], resumen)
        seleccion = self.tabla_plan.selection()
        self.tabla_plan.delete(*self.tabla_plan.get_children())
        for fila in self.plan["corridas"]:
            clave = fila["id"]
            resumen = ultimas.get(clave, {})
            estado = resumen.get("estado", "Pendiente")
            if resumen and (self.delta.salida / resumen["id"] / "optica.json").is_file():
                estado += " · óptica"
            self.tabla_plan.insert("", "end", iid=clave, text=clave,
                              values=(fila["sesion"], MODOS[fila["controlador"]], fila["figura"],
                                      fila["velocidad"], fila["replica"], estado))
        if seleccion:
            self.tabla_plan.selection_set(seleccion)

    def cargar_corrida(self):
        seleccion = self.tabla_plan.selection()
        if not self.plan or not seleccion:
            raise ValueError("Selecciona una corrida de la matriz.")
        if self.delta.estado()["ocupado"] or self.en_serie():
            raise ValueError("Espera a que termine la pasada actual.")
        fila = next(f for f in self.plan["corridas"] if f["id"] == seleccion[0])
        self.configurar_corrida(fila)
        self.tabs.select(1)
        self.previsualizar()

    def configurar_corrida(self, fila):
        self.corrida = fila
        for clave, valor in self.plan["base"].items():
            self.datos[clave].set(valor)
        self.datos["controlador"].set(MODOS[fila["controlador"]])
        self.datos["figura"].set(fila["figura"])
        self.datos["tamano"].set(self.plan["tamanos"][fila["figura"]])
        self.datos["velocidad"].set(str(fila["velocidad"]))
        self.datos["nombre"].set(fila["id"])
        self.parametros[fila["controlador"]] = self.plan["parametros"][fila["controlador"]].copy()
        self.config_factorial = self.configuracion()
        self.config_factorial.pop("nombre")

    def piloto(self):
        if self.en_serie() or self.delta.estado()["ocupado"]:
            raise ValueError("Espera a que termine la pasada actual.")
        self.corrida = None
        self.datos["nombre"].set("Piloto")
        self.tabs.select(1)

    def lanzar_pasada(self, datos):
        contexto = dict(tipo="piloto")
        if self.corrida is not None:
            actual = {clave: datos[clave] for clave in self.config_factorial}
            if actual != self.config_factorial:
                raise ValueError("La configuración cambió. Recarga la corrida o prepara un piloto.")
            contexto = dict(tipo="factorial", corrida=self.corrida["id"],
                            sesion=self.corrida["sesion"], replica=self.corrida["replica"])
        return self.delta.iniciar(datos, contexto_paper=contexto)

    def enviar_plan(self):
        self.guardar_plan()
        self.iniciar_lote()

    def en_serie(self):
        return getattr(self, "lote", None) is not None

    def pasadas_completas(self):
        excluidas = {r["evidencia"] for r in self.registros if r["prueba"] == "Exclusión o incidencia"}
        completas = {}
        for resumen in self.delta.historial():
            paper = resumen.get("paper", {})
            if (paper.get("tipo") == "factorial" and resumen["estado"] == "completo"
                    and not resumen.get("huecos_cola") and resumen["id"] not in excluidas
                    and (self.delta.simulacion or
                         (self.delta.salida / resumen["id"] / "video_camara.avi").is_file())):
                completas.setdefault(paper["corrida"], resumen)
        return completas

    def iniciar_lote(self):
        if self.plan is None:
            raise ValueError("Guarda el protocolo primero.")
        estado = self.delta.estado()
        if self.en_serie() or estado["ocupado"] or estado["manual"] or self.id_grabacion:
            raise ValueError("Termina la operación actual antes de iniciar la serie.")
        sesion = {"Ambas sesiones": None, "Sesión 1": 1, "Sesión 2": 2}[self.alcance.get()]
        hechas = self.pasadas_completas()
        pendientes = deque(f for f in self.plan["corridas"]
                           if f["id"] not in hechas and sesion in (None, f["sesion"]))
        if not pendientes:
            self.actualizar_clasificacion()
            self.tabs.select(self.pagina_clasificacion)
            self.avance.set("Todas las corridas seleccionadas están completas.")
            return
        if not self.delta.simulacion and self.camara.cuadro is None:
            raise ValueError("El protocolo quedó guardado. Activa la cámara y pulsa «Iniciar / reanudar».")
        if not self.confirmar(f"¿Iniciar {len(pendientes)} corridas consecutivas? "
                             "Mantén el área despejada, permanece junto al robot y ten el paro físico a mano. "
                             "Puedes detener la serie con Parar."):
            return
        self.lote = pendientes
        self.en_curso = None
        self.boton_lote.state(["disabled"])
        self.paso_lote()

    def paso_lote(self):
        if self.cerrando or not self.en_serie():
            return
        try:
            estado = self.delta.estado()
            if not estado["ocupado"] and not self.id_grabacion:
                if self.en_curso:
                    ident, fila = self.en_curso
                    self.en_curso = None
                    ruta = self.delta.salida / ident
                    resumen = json.loads((ruta / "resumen.json").read_text())
                    if resumen["estado"] != "completo" or resumen.get("huecos_cola"):
                        raise ValueError(f"{fila['id']} quedó incompleta o tuvo huecos de cola. "
                                         f"{estado['actual'].get('mensaje', '')}")
                    if not self.delta.simulacion and not (ruta / "video_camara.avi").is_file():
                        raise ValueError(f"{fila['id']} terminó sin grabación guardada.")
                    self.mostrar_plan()
                if not self.lote:
                    self.terminar_lote("Serie terminada.", mostrar=True)
                    return
                fila = self.lote.popleft()
                self.configurar_corrida(fila)
                datos = self.configuracion()
                vista = self.delta.previsualizar(datos)
                self.clave = vista["clave"]
                datos.update(clave=self.clave, confirmado=True)
                self.avance.set(f"Ejecutando {fila['id']} · {len(self.lote)} pendientes después de esta")
                ident = self.ejecutar_pasada(datos, requiere_camara=not self.delta.simulacion)
                self.en_curso = ident, fila
        except (ValueError, OSError, RuntimeError) as error:
            self.terminar_lote(f"Serie detenida. {error}")
            return
        self.root.after(200, self.paso_lote)

    def parar(self):
        super().parar()
        if self.en_serie():
            self.terminar_lote("Serie detenida por el operador.")

    def terminar_lote(self, texto, *, mostrar=False):
        self.lote = self.en_curso = None
        self.boton_lote.state(["!disabled"])
        self.avance.set(texto)
        self.accion(self.actualizar_clasificacion)
        if mostrar:
            self.tabs.select(self.pagina_clasificacion)

    def crear_clasificacion(self):
        pagina = self.pagina_clasificacion = ttk.Frame(self.tabs, padding=12)
        self.tabs.add(pagina, text="Comparación Paper")
        ttk.Label(pagina, wraplength=900, text=(
            "Orden por menor mediana RMS de encoders dentro de cada figura y velocidad. "
            "La columna óptica usa marcas fijas cuando están disponibles. "
            "La columna de video usa el marcador móvil."
        )).pack(fill="x")
        ttk.Button(pagina, text="Actualizar y exportar CSV",
                   command=lambda: self.accion(self.actualizar_clasificacion)).pack(anchor="w", pady=6)
        titulos = ("Figura", "mm/s", "Controlador", "Réplicas", "RMS FK (mm)",
                   "RMS óptico (mm)", "RMS video (mm)", "Vibración (m/s²)")
        self.tabla_clasificacion = ttk.Treeview(pagina, columns=titulos, show="headings")
        for titulo in titulos:
            self.tabla_clasificacion.heading(titulo, text=titulo)
            self.tabla_clasificacion.column(titulo, width=105)
        scroll = ttk.Scrollbar(pagina, command=self.tabla_clasificacion.yview)
        self.tabla_clasificacion.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        self.tabla_clasificacion.pack(fill="both", expand=True)

    def actualizar_clasificacion(self):
        if self.plan is None:
            return
        grupos = defaultdict(list)
        completas = self.pasadas_completas()
        for fila in self.plan["corridas"]:
            grupos[fila["figura"], fila["velocidad"], fila["controlador"]].append(completas.get(fila["id"]))
        filas = []
        for (figura, velocidad, control), resultados in grupos.items():
            datos = [r for r in resultados if r is not None]
            if not datos:
                continue
            series = [[], [], [], []]
            for resumen in datos:
                carpeta = self.delta.salida / resumen["id"]
                optica, video = (carpeta / n for n in ("optica.json", "video_xy.json"))
                for serie, valor in zip(series, (
                    (resumen.get("seguimiento_fk") or {}).get("rms_mm"),
                    json.loads(optica.read_text()).get("rms_mm") if optica.is_file() else None,
                    json.loads(video.read_text()).get("comparacion", {}).get("rms_mm") if video.is_file() else None,
                    (resumen.get("vibracion") or {}).get("rms_4_35_m_s2"),
                )):
                    if valor is not None:
                        serie.append(valor)
            medidas = [median(serie) if serie else None for serie in series]
            filas.append((figura, velocidad, MODOS[control], len(datos), len(resultados),
                          *medidas, len(series[1]), len(series[2])))
        filas.sort(key=lambda f: (f[0], f[1], f[5] if f[5] is not None else math.inf))
        self.tabla_clasificacion.delete(*self.tabla_clasificacion.get_children())
        for figura, velocidad, control, n, total, fk, optica, video, imu, n_opt, n_vid in filas:
            valores = [f"{v:.3f}" if v is not None else "—" for v in (fk, optica, video, imu)]
            for i, cantidad in ((1, n_opt), (2, n_vid)):
                if cantidad:
                    valores[i] += f" ({cantidad}/{n})"
            self.tabla_clasificacion.insert("", "end", values=(figura, velocidad, control, f"{n}/{total}", *valores))
        with (self.delta.salida / "comparacion_paper.csv").open("w", newline="") as archivo:
            salida = csv.writer(archivo)
            salida.writerow(("figura", "velocidad_mm_s", "controlador", "replicas_validas", "replicas_plan",
                             "mediana_rms_fk_mm", "mediana_rms_optico_mm", "mediana_rms_video_mm",
                             "mediana_vibracion_m_s2", "replicas_opticas", "replicas_video"))
            salida.writerows(filas)

    def crear_bitacora(self):
        pagina = ttk.Frame(self.tabs, padding=12)
        self.tabs.add(pagina, text="Diagnósticos y exclusiones")
        self.ruta_bitacora = self.delta.salida / "bitacora_paper.json"
        self.registros = json.loads(self.ruta_bitacora.read_text()) if self.ruta_bitacora.is_file() else []
        self.tipo_nota = self.entrada(pagina, 0, 0, "Prueba", DIAGNOSTICOS[0],
                                      DIAGNOSTICOS + ("Exclusión o incidencia",))
        pagina.grid_slaves(row=0, column=1)[0].configure(width=40)
        self.id_nota = self.entrada(pagina, 1, 0, "ID de pasada o archivo", "")
        self.nota = self.entrada(pagina, 2, 0, "Resultado o motivo", "")
        pagina.grid_slaves(row=2, column=1)[0].configure(width=75)
        ttk.Button(pagina, text="Registrar", command=lambda: self.accion(self.registrar_nota)).grid(row=3, column=1, sticky="w")
        self.lista_notas = tk.Listbox(pagina, width=110)
        self.lista_notas.grid(row=4, column=0, columnspan=2, sticky="nsew", pady=10)
        pagina.columnconfigure(1, weight=1)
        pagina.rowconfigure(4, weight=1)
        for registro in self.registros:
            self.mostrar_nota(registro)

    def registrar_nota(self):
        registro = dict(prueba=self.tipo_nota.get(), evidencia=self.id_nota.get().strip(), nota=self.nota.get().strip())
        if not registro["nota"]:
            raise ValueError("Describe el resultado o el motivo de exclusión.")
        if registro["prueba"] == "Exclusión o incidencia" and not registro["evidencia"]:
            raise ValueError("Indica el ID de la pasada o el archivo asociado.")
        registros = self.registros + [registro]
        json_atomico(self.ruta_bitacora, registros)
        self.registros = registros
        self.mostrar_nota(registro)
        self.nota.set("")

    def mostrar_nota(self, registro):
        self.lista_notas.insert("end", "  ·  ".join(filter(None, registro.values())))


if __name__ == "__main__":
    main(BancoPaper, SALIDA)
