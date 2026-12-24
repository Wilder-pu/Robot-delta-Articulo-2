"""Interfaz del Artículo 1 (lazo abierto frente a cerrado). Solo las pruebas que el artículo necesita.
Cada prueba se guarda en Articulo_1/resultados/Prueba#.

Uso:  python3 app.py [--puerto /dev/delta_stm32 | --puerto sim]
Antes de mover el robot: detener el visor (sudo systemctl stop delta-rpi5) y dejar el área despejada con el paro a mano.
"""
import argparse
import json
from pathlib import Path
import queue
import subprocess
import sys
import threading
import tkinter as tk
from tkinter import messagebox, ttk

sys.path.insert(0, str(Path(__file__).resolve().parent))
import almacen  # noqa: E402
import pruebas as P  # noqa: E402
import vision as V  # noqa: E402

VISTA_ANCHO = 800


class Contexto:
    """Lo que las pruebas necesitan de la interfaz."""

    def __init__(self, app, puerto):
        self.app, self.puerto = app, puerto
        self.camara = V.Camara()
        self.parar = threading.Event()
        self.ses = None
        self.exp = dict(auto=True, valor=None)

    def log(self, msg):
        self.app.cola.put(("log", str(msg)))

    def fila(self, d):
        self.app.cola.put(("fila", d))

    def exposicion(self):
        return dict(self.exp, ancho=V.ANCHO, alto=V.ALTO, fps_medido=round(self.camara.fps, 1))

    def parar_si(self):
        if self.parar.is_set():
            raise P.Detenido()
        if self.ses is not None:
            self.ses.comp._comprobar_paro()

    def sesion(self, salida):
        from robot import SesionRobot
        if self.ses is None:
            self.ses = SesionRobot(self.puerto, salida, self.log)
        self.ses.comp.salida = Path(salida)
        self.ses.reanudar()
        if not self.ses.listo:
            self.log("Conectando con la STM32 y haciendo homing ...")
            self.ses.abrir()
            self.app.cola.put(("robot", True))
        return self.ses

    def liberar(self):
        if self.ses is not None:
            self.ses.cerrar()
            self.ses = None
        self.app.cola.put(("robot", False))


class App(tk.Tk):
    def __init__(self, puerto):
        super().__init__()
        self.title("Artículo 1 · Lazo abierto frente a cerrado")
        self.geometry("1280x900")
        self.cola = queue.Queue()
        self.ctx = Contexto(self, puerto)
        self.ocupado = False
        self.calib = None           # Prueba de calibración intrínseca en curso
        self.imagen = None
        self.n_det = 0
        self.ultima_det = None
        self._barra()
        self.nb = ttk.Notebook(self)
        self.nb.pack(fill="both", expand=True, padx=6)
        self._tab_camara()
        self._tab_homing()
        self._tab_ppr()
        self._tab_velocidad()
        self._tab_resultados()
        self.log = tk.Text(self, height=9, state="disabled", background="#101820", foreground="#d8e2ea")
        self.log.pack(fill="x", padx=6, pady=6)
        self.after(50, self._bucle)
        self.protocol("WM_DELETE_WINDOW", self._salir)
        self._estado()

    # ------------------------------------------------------------------ barra superior
    def _barra(self):
        b = ttk.Frame(self)
        b.pack(fill="x", padx=6, pady=6)
        self.lbl_sig = ttk.Label(b, font=("TkDefaultFont", 12, "bold"))
        self.lbl_sig.pack(side="left")
        self.lbl_cam = ttk.Label(b, text="Cámara: cerrada")
        self.lbl_cam.pack(side="left", padx=20)
        self.lbl_rob = ttk.Label(b, text="Robot: sin conectar")
        self.lbl_rob.pack(side="left")
        tk.Button(b, text="PARO", bg="#c62828", fg="white", font=("TkDefaultFont", 14, "bold"), width=8,
                  command=self._paro).pack(side="right")
        ttk.Button(b, text="Liberar robot (cerrar puerto)", command=self._liberar).pack(side="right", padx=10)

    def _estado(self):
        self.lbl_sig.config(text=f"Siguiente prueba: Prueba{almacen.siguiente_numero()}")

    # ------------------------------------------------------------------ utilidades
    def _escribir(self, msg):
        self.log.config(state="normal")
        self.log.insert("end", msg + "\n")
        self.log.see("end")
        self.log.config(state="disabled")

    def _paro(self):
        self.ctx.parar.set()
        if self.ctx.ses is not None:
            self.ctx.ses.parar()
        self._escribir("PARO solicitado")

    def _liberar(self):
        if self.ocupado:
            messagebox.showinfo("Ocupado", "Hay una prueba en curso. Usa PARO primero.")
            return
        self.ctx.liberar()
        self._escribir("Puerto del robot cerrado (los drivers siguen sujetando).")

    def _lanzar(self, fn, *args, robot=False, **kw):
        if self.ocupado:
            messagebox.showinfo("Ocupado", "Ya hay una prueba en curso.")
            return
        if robot and not messagebox.askokcancel(
                "Antes de mover el robot",
                "El robot se va a mover (homing incluido).\n\n- ¿El visor delta-rpi5 está detenido?\n- ¿El área está despejada?\n"
                "- ¿Tienes el paro a mano?"):
            return
        self.ocupado = True
        self.ctx.parar.clear()
        if self.ctx.ses is not None:
            self.ctx.ses.reanudar()

        def correr():
            try:
                fn(self.ctx, *args, **kw)
            except P.Detenido:
                self.ctx.log("Prueba detenida por el operador.")
            except Exception as e:
                self.ctx.log(f"ERROR: {type(e).__name__}: {e}")
            finally:
                self.cola.put(("fin", None))

        threading.Thread(target=correr, daemon=True).start()

    def _num(self, var, tipo=float):
        return tipo(str(var.get()).replace(",", "."))

    def _campo(self, padre, texto, valor, ancho=8):
        f = ttk.Frame(padre)
        f.pack(side="left", padx=6)
        ttk.Label(f, text=texto).pack(anchor="w")
        v = tk.StringVar(value=str(valor))
        ttk.Entry(f, textvariable=v, width=ancho).pack()
        return v

    # ------------------------------------------------------------------ pestaña Cámara
    def _tab_camara(self):
        t = ttk.Frame(self.nb)
        self.nb.add(t, text="Cámara")
        fila = ttk.Frame(t)
        fila.pack(fill="x", pady=4)
        ttk.Button(fila, text="Activar cámara (1080p, 30 fps)", command=self._abrir_camara).pack(side="left")
        ttk.Button(fila, text="Cerrar cámara", command=self._cerrar_camara).pack(side="left", padx=6)
        self.exp_auto = tk.BooleanVar(value=True)
        ttk.Checkbutton(fila, text="Exposición automática", variable=self.exp_auto, command=self._aplicar_exp).pack(side="left", padx=12)
        self.exp_val = tk.IntVar(value=60)
        ttk.Scale(fila, from_=3, to=400, variable=self.exp_val, length=220, command=lambda _: self.lbl_exp.config(
            text=f"{self.exp_val.get() / 10:.1f} ms")).pack(side="left")
        self.lbl_exp = ttk.Label(fila, text="6.0 ms", width=8)
        self.lbl_exp.pack(side="left")
        ttk.Button(fila, text="Aplicar", command=self._aplicar_exp).pack(side="left")
        self.lbl_det = ttk.Label(t, text="Marcador: —")
        self.lbl_det.pack(anchor="w")
        self.vista = ttk.Label(t)
        self.vista.pack()
        marco = ttk.LabelFrame(t, text="Calibración intrínseca (tablero de ajedrez)")
        marco.pack(fill="x", pady=4)
        f = ttk.Frame(marco)
        f.pack(fill="x")
        self.v_cols = self._campo(f, "Esquinas internas X", 12, 5)
        self.v_filas = self._campo(f, "Esquinas internas Y", 8, 5)
        self.v_lado = self._campo(f, "Lado del cuadro (mm)", 23, 6)
        ttk.Button(f, text="Generar tablero PDF", command=self._tablero).pack(side="left", padx=8)
        ttk.Button(f, text="Nueva calibración", command=self._nueva_calib).pack(side="left", padx=8)
        ttk.Button(f, text="Capturar foto", command=self._foto).pack(side="left")
        ttk.Button(f, text="Calcular", command=self._calcular).pack(side="left", padx=8)
        self.lbl_calib = ttk.Label(marco, text="Sin calibración en curso. Hacen falta al menos 15 fotos con el tablero en posiciones e inclinaciones distintas.")
        self.lbl_calib.pack(anchor="w")
        self.lbl_guia = ttk.Label(marco, text="", justify="left", foreground="#8a4b00")
        self.lbl_guia.pack(anchor="w")
        m2 = ttk.LabelFrame(t, text="Pruebas de la cámara")
        m2.pack(fill="x", pady=4)
        f2 = ttk.Frame(m2)
        f2.pack(fill="x")
        self.v_ruido = self._campo(f2, "Segundos en reposo", 10, 5)
        ttk.Button(f2, text="Ruido en reposo (sin mover)", command=lambda: self._lanzar(
            P.prueba_ruido_camara, self._num(self.v_ruido, int))).pack(side="left", padx=8)
        self.v_z = self._campo(f2, "z (mm)", -350, 6)
        self.v_paso = self._campo(f2, "Paso rejilla (mm)", 35, 6)
        self.v_rej = self._campo(f2, "Rejilla n×n", 4, 4)
        ttk.Button(f2, text="Escala y plano (mueve el robot)", command=lambda: self._lanzar(
            P.prueba_escala, self._num(self.v_z), self._num(self.v_paso), self._num(self.v_rej, int), robot=True)).pack(side="left", padx=8)

    def _abrir_camara(self):
        try:
            info = self.ctx.camara.abrir()
            self._escribir(f"Cámara activa: {info}")
            self._aplicar_exp()
        except Exception as e:
            messagebox.showerror("Cámara", str(e))

    def _cerrar_camara(self):
        self.ctx.camara.exposicion(True) if self.ctx.camara.abierta else None
        self.ctx.camara.cerrar()
        self.vista.config(image="")

    def _aplicar_exp(self):
        if not self.ctx.camara.abierta:
            return
        auto, val = self.exp_auto.get(), self.exp_val.get()
        self.ctx.camara.exposicion(auto, val)
        self.ctx.exp = dict(auto=auto, valor_100us=None if auto else val)

    def _tablero(self):
        ruta = almacen.ARTICULO / "00_base_comun" / "calibracion_camara" / "tablero_ajedrez.pdf"
        ruta.parent.mkdir(parents=True, exist_ok=True)
        c, f, l = self._num(self.v_cols, int) + 1, self._num(self.v_filas, int) + 1, self._num(self.v_lado)
        V.generar_tablero_pdf(ruta, c, f, l)
        self._escribir(f"Tablero guardado en {ruta}. Imprímelo al 100 % y pégalo sobre una superficie plana y rígida.")

    def _nueva_calib(self):
        self.calib = almacen.Prueba("calibracion_intrinseca", dict(
            esquinas_internas=[self._num(self.v_cols, int), self._num(self.v_filas, int)], lado_mm=self._num(self.v_lado)))
        (self.calib.dir / "fotos").mkdir()
        self.n_fotos = 0
        self.rasgos = []
        self.lbl_calib.config(text=f"{self.calib.nombre}: 0 fotos")
        self._guia()
        self._estado()

    def _foto(self):
        if self.calib is None:
            return messagebox.showinfo("Calibración", "Pulsa «Nueva calibración» primero.")
        f, _ = self.ctx.camara.ultimo()
        if f is None:
            return messagebox.showinfo("Calibración", "Activa la cámara.")
        patron = (self._num(self.v_cols, int), self._num(self.v_filas, int))
        esq = V.buscar_tablero(V.cv2.cvtColor(f, V.cv2.COLOR_BGR2GRAY), patron)
        if esq is None:
            self._escribir("No se ve el tablero completo en este cuadro; no se guarda.")
            return messagebox.showwarning("Calibración", f"No se detectaron las {patron[0]}×{patron[1]} esquinas internas en este cuadro, así que no se guardó la foto.\n\n"
                                          "Causas típicas: el tablero se sale del encuadre (hay que ver TODAS las esquinas), reflejos, o el número de esquinas no coincide con el tablero.")
        self.rasgos.append(V.rasgos_pose(esq, patron, f.shape))
        self._guia()
        self.n_fotos += 1
        V.cv2.imwrite(str(self.calib.dir / "fotos" / f"foto_{self.n_fotos:02d}.png"), f)
        self.lbl_calib.config(text=f"{self.calib.nombre}: {self.n_fotos} fotos con el tablero detectado")

    def _guia(self):
        """Guía temporal: solo se muestra mientras hay una calibración en curso."""
        if self.calib is None:
            self.lbl_guia.config(text="")
            return
        falta = V.guia_faltantes(self.rasgos)
        self.lbl_guia.config(text=("Para variar las poses:\n- " + "\n- ".join(falta)) if falta else
                             "Variedad suficiente: puedes pulsar «Calcular».")

    def _calcular(self):
        if self.calib is None:
            return messagebox.showinfo("Calibración", "No hay calibración en curso: pulsa «Nueva calibración» y captura fotos.")
        try:
            r = V.calibrar_intrinseca(self.calib.dir / "fotos", (self._num(self.v_cols, int), self._num(self.v_filas, int)), self._num(self.v_lado))
        except Exception as e:
            return messagebox.showerror("Calibración", str(e))
        almacen.json_atomico(self.calib.dir / "intrinseca.json", r)
        almacen.json_atomico(P.CALIB / "intrinseca.json", dict(r, prueba=self.calib.nombre))
        self.calib.cerrar("completa", resultado=dict(rms_reproyeccion_px=r["rms_reproyeccion_px"], fotos=len(r["fotos_usadas"])))
        self._escribir(f"{self.calib.nombre}: RMS de reproyección {r['rms_reproyeccion_px']:.3f} px con {len(r['fotos_usadas'])} fotos. Guardada en 00_base_comun/calibracion_camara.")
        self.calib = None
        self._guia()
        self.lbl_calib.config(text="Calibración guardada.")
        self._estado()

    # ------------------------------------------------------------------ pestañas de pruebas con robot
    def _tab_homing(self):
        t = ttk.Frame(self.nb)
        self.nb.add(t, text="Homing ×N")
        ttk.Label(t, wraplength=900, justify="left", text=(
            "Repetibilidad del homing. Se repite: ir a z = −350 → homing. En cada homing se guardan las cuentas de los encoders justo "
            "antes de fijar el cero y la posición del marcador en la cámara (si está activa). Es la prueba que más urge: 66 de los 85 "
            "fallos históricos fueron de M3.")).pack(anchor="w", pady=6)
        f = ttk.Frame(t)
        f.pack(anchor="w")
        self.v_nh = self._campo(f, "Número de homings", 10, 5)
        ttk.Button(f, text="Iniciar", command=lambda: self._lanzar(P.prueba_homing, self._num(self.v_nh, int), robot=True)).pack(side="left", padx=10)

    def _tab_ppr(self):
        t = ttk.Frame(self.nb)
        self.nb.add(t, text="PPR del encoder")
        ttk.Label(t, wraplength=900, justify="left", text=(
            "Los tres motores bajan a la vez N pasos en lazo abierto y se cuentan las cuentas del encoder. Esperado con 2000 PPR (×4): "
            "8000 cuentas por vuelta, es decir 0,32 cuentas por paso. Con 600 PPR serían 2400. 3125 pasos son 1/8 de vuelta (45°): "
            "el efector solo desciende en vertical, sin forzar las rótulas.")).pack(anchor="w", pady=6)
        f = ttk.Frame(t)
        f.pack(anchor="w")
        self.v_pasos = self._campo(f, "Pasos por motor", 3125, 7)
        self.v_rep = self._campo(f, "Repeticiones", 3, 4)
        ttk.Button(f, text="Iniciar", command=lambda: self._lanzar(
            P.prueba_ppr, self._num(self.v_pasos, int), self._num(self.v_rep, int), robot=True)).pack(side="left", padx=10)

    def _tab_velocidad(self):
        t = ttk.Frame(self.nb)
        self.nb.add(t, text="Velocidad máxima")
        ttk.Label(t, wraplength=1000, justify="left", text=(
            "Círculo en z = −350 a velocidades crecientes, con la cámara grabando. Para cada modo se sube la velocidad hasta que falla. "
            "Motores: pasada incompleta, error de seguimiento sobre el umbral o deriva final (pasos perdidos). Cámara: el marcador se detecta "
            "en al menos 95 % de los cuadros y sin más de 2 perdidos seguidos. El límite útil es el menor de los dos. "
            "Se igualan los límites de velocidad y aceleración de ambos modos (pendiente 🔴 del informe).")).pack(anchor="w", pady=6)
        f = ttk.Frame(t)
        f.pack(anchor="w")
        self.v_vels = self._campo(f, "Velocidades (mm/s)", "30 60 90 120 150 180 240 300", 28)
        self.v_diam = self._campo(f, "Diámetro (mm)", 100, 6)
        self.v_zv = self._campo(f, "z (mm)", -350, 6)
        f2 = ttk.Frame(t)
        f2.pack(anchor="w", pady=4)
        self.m_cerr, self.m_abi = tk.BooleanVar(value=True), tk.BooleanVar(value=True)
        ttk.Checkbutton(f2, text="Lazo cerrado (PD→PI)", variable=self.m_cerr).pack(side="left", padx=6)
        ttk.Checkbutton(f2, text="Lazo abierto", variable=self.m_abi).pack(side="left", padx=6)
        self.v_ua = self._campo(f2, "Umbral lazo abierto (cuentas)", 100, 6)
        self.v_uc = self._campo(f2, "Umbral lazo cerrado", 40, 6)
        self.v_dr = self._campo(f2, "Deriva final máx.", 60, 6)
        f3 = ttk.Frame(t)
        f3.pack(anchor="w", pady=4)
        self.grab = tk.BooleanVar(value=True)
        self.conserva = tk.BooleanVar(value=False)
        ttk.Checkbutton(f3, text="Grabar con la cámara", variable=self.grab).pack(side="left", padx=6)
        ttk.Checkbutton(f3, text="Conservar el video (≈100 MB por pasada)", variable=self.conserva).pack(side="left", padx=6)
        ttk.Button(f3, text="Iniciar", command=self._iniciar_velocidad).pack(side="left", padx=14)
        cols = ("velocidad_mm_s", "modo", "estado", "err_fk_rms_mm", "e_seg_max_cuentas", "deriva_final_cuentas", "pierde_pasos",
                "deteccion_pct", "huecos_max_cuadros", "camara_sigue")
        self.tabla = ttk.Treeview(t, columns=cols, show="headings", height=10)
        for c in cols:
            self.tabla.heading(c, text=c.replace("_", " "))
            self.tabla.column(c, width=100, anchor="center")
        self.tabla.pack(fill="x", pady=6)

    def _iniciar_velocidad(self):
        try:
            vels = [float(x.replace(",", ".")) for x in self.v_vels.get().split()]
            modos = (["pd_pi"] if self.m_cerr.get() else []) + (["cinematica"] if self.m_abi.get() else [])
            assert vels and modos
            umbral = dict(cinematica=self._num(self.v_ua), pd_pi=self._num(self.v_uc))
            args = (vels, modos, self._num(self.v_diam), self._num(self.v_zv), umbral, self._num(self.v_dr),
                    self.grab.get(), self.conserva.get())
        except Exception:
            return messagebox.showerror("Velocidad máxima", "Revisa las velocidades, los modos y los números.")
        self.tabla.delete(*self.tabla.get_children())
        self._lanzar(P.prueba_velocidad, *args, robot=True)

    # ------------------------------------------------------------------ pestaña Resultados
    def _tab_resultados(self):
        t = ttk.Frame(self.nb)
        self.nb.add(t, text="Resultados")
        ttk.Button(t, text="Actualizar", command=self._refrescar).pack(anchor="w", pady=4)
        self.res = tk.Text(t, state="disabled")
        self.res.pack(fill="both", expand=True)
        self._refrescar()

    def _refrescar(self):
        filas = []
        if almacen.RESULTADOS.exists():
            for d in sorted(almacen.RESULTADOS.glob("Prueba*"), key=lambda p: int(p.name[6:]) if p.name[6:].isdigit() else 0):
                try:
                    m = json.loads((d / "meta.json").read_text())
                    filas.append(f"{m['prueba']:<9} {m['tipo']:<36} {m['estado']:<11} {m.get('inicio_utc', '')[:19]}\n"
                                 f"          {json.dumps(m.get('resultado', m.get('error', '')), ensure_ascii=False)[:300]}")
                except Exception:
                    filas.append(f"{d.name}: sin meta.json")
        self.res.config(state="normal")
        self.res.delete("1.0", "end")
        self.res.insert("end", "\n".join(filas) or "Todavía no hay pruebas.")
        self.res.config(state="disabled")
        self._estado()

    # ------------------------------------------------------------------ bucle
    def _bucle(self):
        try:
            while True:
                tipo, dato = self.cola.get_nowait()
                if tipo == "log":
                    self._escribir(dato)
                elif tipo == "fila":
                    v = [dato.get(c, "") for c in self.tabla["columns"]]
                    self.tabla.insert("", "end", values=v)
                elif tipo == "robot":
                    self.lbl_rob.config(text="Robot: conectado y con homing" if dato else "Robot: sin conectar")
                elif tipo == "fin":
                    self.ocupado = False
                    self._refrescar()
        except queue.Empty:
            pass
        cam = self.ctx.camara
        if cam.abierta:
            self.lbl_cam.config(text=f"Cámara: {cam.fps:.1f} fps")
            if not self.ocupado or True:
                f, _ = cam.ultimo()
                if f is not None:
                    self.n_det += 1
                    if self.n_det % 4 == 0 and not (self.ocupado and self.ctx.ses is not None and self.grab.get()):
                        self.ultima_det = V.detectar(f)
                        d = self.ultima_det
                        self.lbl_det.config(text=f"Marcador: x={d['x']:.1f} y={d['y']:.1f} px, radio {d['radio']:.1f} px" if d else "Marcador: no detectado")
                    ov = V.dibujar(f, self.ultima_det)
                    if self.calib is not None:      # indicador en vivo mientras dura la calibración
                        if self.n_det % 6 == 0:
                            self.esq_vivo = V.tablero_visible_rapido(f, (self._num(self.v_cols, int), self._num(self.v_filas, int)))
                        if getattr(self, "esq_vivo", None) is not None:
                            V.cv2.drawChessboardCorners(ov, (self._num(self.v_cols, int), self._num(self.v_filas, int)),
                                                        self.esq_vivo.astype("float32"), True)
                        V.dibujar(ov, None, "TABLERO VISIBLE: captura" if getattr(self, "esq_vivo", None) is not None else "tablero no visible")
                    esc = VISTA_ANCHO / ov.shape[1]
                    peq = V.cv2.cvtColor(V.cv2.resize(ov, None, fx=esc, fy=esc), V.cv2.COLOR_BGR2RGB)
                    h, w = peq.shape[:2]
                    self.imagen = tk.PhotoImage(master=self, format="PPM", data=f"P6\n{w} {h}\n255\n".encode() + peq.tobytes())
                    self.vista.config(image=self.imagen)
        self.after(70, self._bucle)

    def _salir(self):
        self.ctx.parar.set()
        self.ctx.camara.cerrar()
        if self.ctx.ses is not None:
            self.ctx.ses.cerrar()
        self.destroy()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--puerto", default="/dev/delta_stm32")
    a = ap.parse_args()
    App(a.puerto).mainloop()


if __name__ == "__main__":
    main()
