"""Visor en vivo de la prueba de velocidad máxima: imagen de la cámara con el marcador detectado, trayectoria real (encoders)
frente a la que ve la cámara, y el resultado de cada pasada. Botón PARAR detiene el robot.
Uso: python3 visor_vivo.py CARPETA_VIVA     (la misma que se pasó a velocidad_maxima_camara.py --vivo)"""
import json
from pathlib import Path
import sys
import time
import tkinter as tk
from tkinter import ttk

ESC = 3.4          # píxeles por mm en el gráfico
LADO = 520


class Visor(tk.Tk):
    def __init__(self, carpeta):
        super().__init__()
        self.dir = Path(carpeta)
        self.title("Velocidad máxima · cámara frente a la trayectoria real")
        self.geometry("1240x720")
        sup = ttk.Frame(self)
        sup.pack(fill="x", padx=8, pady=6)
        self.lbl_fase = ttk.Label(sup, text="Esperando datos ...", font=("TkDefaultFont", 13, "bold"))
        self.lbl_fase.pack(side="left")
        tk.Button(sup, text="PARAR ROBOT", bg="#c62828", fg="white", font=("TkDefaultFont", 12, "bold"), command=self.parar).pack(side="right")
        self.lbl_msg = ttk.Label(self, text="", font=("TkDefaultFont", 11))
        self.lbl_msg.pack(fill="x", padx=8)
        centro = ttk.Frame(self)
        centro.pack(fill="both", expand=True, padx=8, pady=6)
        izq = ttk.LabelFrame(centro, text="Cámara (el círculo rojo es el marcador detectado)")
        izq.pack(side="left", padx=4)
        self.img = ttk.Label(izq)
        self.img.pack()
        self.lbl_det = ttk.Label(izq, text="Marcador: —", font=("TkDefaultFont", 12, "bold"))
        self.lbl_det.pack()
        tab = ttk.LabelFrame(izq, text="Resultado de cada pasada")
        tab.pack(fill="both", expand=True, pady=6)
        cols = ("v", "motor", "det", "circ", "falsas", "ok")
        self.tv = ttk.Treeview(tab, columns=cols, show="headings", height=8)
        for c, t, w in zip(cols, ("v pico mm/s", "motor %", "detec. %", "error cámara (mm RMS)", "falsas %", "¿cámara sigue?"), (60, 70, 70, 110, 70, 110)):
            self.tv.heading(c, text=t)
            self.tv.column(c, width=w, anchor="center")
        self.tv.pack(fill="both", expand=True)
        der = ttk.LabelFrame(centro, text="Trayectoria en mm: azul = real (encoders) · rojo = lo que ve la cámara · gris = referencia")
        der.pack(side="left", padx=4)
        self.cv = tk.Canvas(der, width=LADO, height=LADO, bg="white")
        self.cv.pack()
        self.tick()

    def parar(self):
        (self.dir / "PARAR").write_text("parar")
        self.lbl_msg.config(text="PARO pedido ...", foreground="#c62828")

    def xy(self, x, y):
        return LADO / 2 + x * ESC, LADO / 2 - y * ESC

    def tick(self):
        try:
            e = json.loads((self.dir / "estado.json").read_text())
        except Exception:
            e = None
        if e:
            self.lbl_fase.config(text=f"{e.get('fase', '')}   ·   v = {e.get('v_mm_s', '—')} mm/s   ·   exposición {e.get('exposicion', '—')}")
            self.lbl_msg.config(text=e.get("mensaje", ""), foreground="black")
            det = e.get("detectado")
            self.lbl_det.config(text="Marcador DETECTADO" if det else "Marcador NO detectado", foreground="#2e7d32" if det else "#c62828")
            try:
                self.foto = tk.PhotoImage(file=str(self.dir / "frame.ppm"), format="PPM")
                self.img.config(image=self.foto)
            except Exception:
                pass
            c = self.cv
            c.delete("all")
            for k in range(-60, 61, 20):
                a, b = self.xy(k, -75), self.xy(k, 75)
                c.create_line(*a, *b, fill="#eeeeee")
                a, b = self.xy(-75, k), self.xy(75, k)
                c.create_line(*a, *b, fill="#eeeeee")
            r = e["referencia"]
            cx, cy = r["centro"]
            if r.get("poligono"):
                c.create_line(*[v for q in r["poligono"] for v in self.xy(*q)], fill="#9e9e9e", width=2)
            else:
                x0, y0 = self.xy(cx - r["radio"], cy + r["radio"])
                x1, y1 = self.xy(cx + r["radio"], cy - r["radio"])
                c.create_oval(x0, y0, x1, y1, outline="#9e9e9e", width=2)
            if len(e["encoders"]) > 1:
                c.create_line(*[v for p in e["encoders"] for v in self.xy(*p)], fill="#1565c0", width=2)
            for p in e["camara"]:
                x, y = self.xy(*p)
                c.create_oval(x - 3, y - 3, x + 3, y + 3, fill="#d32f2f", outline="")
            self.tv.delete(*self.tv.get_children())
            for p in e.get("pasadas", []):
                self.tv.insert("", "end", values=(f"{p['v']:g}", p.get("motor_pct"), p.get("deteccion_pct"), p.get("circ_cam"),
                                                  p.get("falsas_pct"), "SÍ" if p.get("ok") else "NO"))
        self.after(100, self.tick)


if __name__ == "__main__":
    Visor(sys.argv[1]).mainloop()
