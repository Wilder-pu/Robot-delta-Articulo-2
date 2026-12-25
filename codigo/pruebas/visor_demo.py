"""Visor de demo_vivo.py: cámara, trayectoria de referencia y por encoders, error instantáneo, IMU y botón PARAR."""
import csv, json, math, sys, tkinter as tk
from pathlib import Path

VIVO = Path("/dev/shm/demo_vivo"); SALIDA = Path(sys.argv[1])
NOMBRES = {"DEMO_1_cascada": ("Cascada PD/PI", "#1565c0"), "DEMO_2_mpc_sin_imu": ("MPC sin IMU", "#ef6c00"), "DEMO_3_mpc_imu": ("MPC con IMU", "#2e7d32")}
W = tk.Tk(); W.title("Cascada, MPC e IMU en vivo"); W.geometry("1200x690+80+0")
titulo = tk.Label(W, text="Preparando (homing y verificación XY) ...", font=("TkDefaultFont", 15, "bold")); titulo.grid(row=0, column=0, sticky="w", padx=8)
tk.Button(W, text="PARAR ROBOT", bg="#c62828", fg="white", font=("TkDefaultFont", 13, "bold"),
          command=lambda: (VIVO / "PARAR").write_text("x")).grid(row=0, column=1, sticky="e", padx=8, pady=4)
izq = tk.Frame(W); izq.grid(row=1, column=0, sticky="n", padx=6)
img = tk.Label(izq); img.pack()
tabla = tk.Label(izq, text="", font=("TkFixedFont", 11), justify="left"); tabla.pack(anchor="w", pady=8)
cv = tk.Canvas(W, width=560, height=370, bg="white"); cv.grid(row=1, column=1, padx=6)
ci = tk.Canvas(W, width=1180, height=170, bg="white"); ci.grid(row=2, column=0, columnspan=2, pady=6)
trazas, errores, foto = {}, {}, [None]

def xy(p): return 280 + p[0] * 3.3, 188 - p[1] * 3.3

def linea(c, pts, color, ancho=2):
    if len(pts) > 1: c.create_line(*[v for p in pts for v in p], fill=color, width=ancho)

def tick():
    try:
        foto[0] = tk.PhotoImage(file=str(VIVO / "frame.ppm")); img.config(image=foto[0])
    except Exception: pass
    try: e = json.loads((VIVO / "estado.json").read_text())
    except Exception: e = None
    if e and e["id"] in NOMBRES:
        k = e["id"]; nombre, color = NOMBRES[k]
        dur = max(e["t"], default=0)
        if e["enc"]:
            trazas[k] = e["enc"]
            d = [math.dist(a, b) for a, b, t in zip(e["ref"], e["enc"], e["t"]) if t >= 0]
            if d:
                errores[k] = math.sqrt(sum(x * x for x in d) / len(d))
                titulo.config(text=f"{nombre}   t = {dur:4.1f} s   error instantáneo {d[-1]:.2f} mm", fg=color)
        cv.delete("all")
        cv.create_text(8, 8, anchor="nw", text="XY en mm: gris = referencia, color = posición por encoders")
        linea(cv, [xy(p) for p in e["ref"]], "#9e9e9e", 5)
        for n, t in trazas.items(): linea(cv, [xy(p) for p in t], NOMBRES[n][1])
        ci.delete("all")
        ci.create_text(8, 6, anchor="nw", text="IMU del efector, aceleración lineal en m/s² (últimos 4 s): rojo X, verde Y, azul Z")
        if e["imu"]:
            fin = e["imu"][-1][0]; v = [s for s in e["imu"] if s[0] > fin - 4]
            tope = max(1.0, max(abs(a) for s in v for a in s[1:]))
            for j, col in enumerate(("#c62828", "#2e7d32", "#1565c0"), 1):
                linea(ci, [(1180 - (fin - s[0]) * 295, 92 - s[j] / tope * 65) for s in v], col, 1)
            ci.create_line(0, 92, 1180, 92, fill="#cccccc"); ci.create_text(1172, 6, anchor="ne", text=f"escala ±{tope:.1f}")
    txt = "Error RMS temporal (encoders)\n"
    for k, (n, _) in NOMBRES.items():
        txt += f"{n:15s} " + (f"{errores[k]:.3f} mm" if k in errores else "  —") + "\n"
    if (VIVO / "FIN").exists():
        titulo.config(text="Terminada: las tres superpuestas", fg="black")
    tabla.config(text=txt)
    W.after(100, tick)

for k in NOMBRES:                                         # corridas ya guardadas
    f = SALIDA / k / "seguimiento.csv"
    if f.exists():
        s = [r for r in csv.DictReader(open(f))]
        trazas[k] = [(float(r["enc_x_mm"]), float(r["enc_y_mm"])) for r in s]
        d = [math.dist((float(r["ref_x_mm"]), float(r["ref_y_mm"])), (float(r["enc_x_mm"]), float(r["enc_y_mm"])))
             for r in s if float(r["t_s"]) >= 0]
        errores[k] = math.sqrt(sum(x * x for x in d) / len(d))

tick(); W.mainloop()
