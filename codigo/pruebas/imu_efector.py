"""Artículo 2 · ruido de la IMU y vibración del efector.
Fases: reposo (motores sueltos / lazo abierto / lazo cerrado), senos escalonados del efector en X, Y, Z alrededor de (0,0,-350)
y golpes cortos (ida rápida y quietud) para ver el decaimiento. Se guarda la IMU cruda y los encoders con el mismo reloj.
Uso: python3 imu_efector.py --salida DIR [--puerto sim --rapido]"""
import argparse, json, threading, time
from pathlib import Path
import numpy as np

import identificar_art2 as A2          # aproximación en lazo abierto
import identificar_motor as I

DT = 0.01
CENTRO = np.array([0.0, 0.0, -350.0])
A_PICO, AMP_MAX = 2000.0, 4.0          # mm/s², mm
FRECUENCIAS = [2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 18, 20, 22, 25, 28, 32]

ap = argparse.ArgumentParser()
ap.add_argument("--salida", required=True)
ap.add_argument("--puerto", default="/dev/delta_stm32")
ap.add_argument("--rapido", action="store_true")
a = ap.parse_args()
salida = Path(a.salida).resolve(); salida.mkdir(parents=True, exist_ok=True)
T_REPOSO = 2 if a.rapido else 30
if a.rapido:
    FRECUENCIAS = [5, 20]

ses = I.SesionRobot(a.puerto, salida / "_banco")
imu = ses.comp.imu
imu_m, enc_m, marcas, fin = [], [], [], threading.Event()


def recoger():
    cursor = time.time()
    while not fin.is_set():
        lote = getattr(imu, "muestras_despues", lambda t: [])(cursor)
        if lote:
            cursor = lote[-1][0]; imu_m.extend((t, *v) for t, v in lote)
        time.sleep(0.05)


def marca(nombre, t0, **kw):
    marcas.append(dict(nombre=nombre, t0=t0, t1=time.time(), **kw))


def reposo(nombre):
    time.sleep(3); t0 = time.time(); time.sleep(T_REPOSO); marca(nombre, t0)
    q = np.array([v[1:] for v in imu_m if v[0] >= t0])
    print(f"{nombre}: {len(q)} muestras, std {q.std(0).round(3) if len(q) else '-'} m/s²", flush=True)


hilo = threading.Thread(target=recoger); hilo.start()
ganancias_previas = None
try:
    time.sleep(1)
    print("calibración IMU:", getattr(imu, "calib", None), flush=True)
    reposo("reposo_sueltos")
    info = dict(homing=ses.abrir()["cero"], calib=list(getattr(imu, "calib", [])))
    hw = ses.hw
    hw.configurar_encoders(ventana=600, parar=True)
    ses.ir_a(CENTRO)
    reposo("reposo_abierto")
    ganancias_previas = hw.ganancias()
    hw.ganancias(I.json.loads((Path(__file__).resolve().parents[2] / "00_base_comun/controlador_art2/ganancias_art2.json").read_text()))
    hw.lazo_cerrado(True)
    reposo("reposo_cerrado")
    hw.lazo_cerrado(False); hw.ganancias(ganancias_previas)
    ses.ir_a(CENTRO)
    time.sleep(1)
    b = I.Banco(ses, None, None, salida)
    b.sincronizar()
    c0 = ses.cuentas_de(CENTRO); p0 = b.pasos()
    off = b.cuentas() - b.cpp * p0

    def leer():
        c = hw.encoders()["c"]; enc_m.append((time.time(), *c)); return c

    def mover(puntos):
        """Envía las posiciones cartesianas (mm) como segmentos de DT y registra encoders hasta que se vacía la cola."""
        objetivos = [p0 + (ses.cuentas_de(p) - c0) / b.cpp for p in puntos]
        for o in objetivos:
            b.segmento(o, int(DT * 1000)); leer()
        while True:
            leer(); hw.estado()
            if hw.paro_seg:
                raise RuntimeError("Alarma de seguimiento de la STM32.")
            if not hw.activo and hw.libres >= hw.qn - 1:
                break
        if np.abs(leer() - b.cpp * b.pasos() - off).max() > 150:
            raise RuntimeError("El desfase pasos-encoder cambió más de 150 cuentas.")

    for k, eje in enumerate("xyz"):
        for f in FRECUENCIAS:
            A = min(AMP_MAX, A_PICO / (2 * np.pi * f) ** 2)
            T = max(12, round(2.0 * f)) / f
            n = int(round(T / DT))
            t = np.arange(1, n + 1) * DT
            rampa = np.clip(np.minimum(t, T - t) * f / 2, 0, 1)          # entra y sale en 2 ciclos
            s = A * rampa * np.sin(2 * np.pi * f * t); s[-1] = 0
            t0 = time.time(); mover(CENTRO + np.outer(s, np.eye(3)[k])); marca("seno", t0, eje=k, f=f, amp_mm=round(A, 3))
            time.sleep(0.3)
        print(f"senos {eje} listos", flush=True)

    for rep in range(1 if a.rapido else 4):
        for k in range(3):
            sg = 1 if rep % 2 == 0 else -1
            u = np.linspace(0, 1, 7)[1:]                                  # 3 mm en 60 ms
            ida = CENTRO + np.outer(sg * 3.0 * (3 * u ** 2 - 2 * u ** 3), np.eye(3)[k])
            for tramo in (ida, ida[::-1][1:].tolist() + [CENTRO]):
                t0 = time.time(); mover(np.asarray(tramo)); t_fin = time.time()
                while time.time() - t_fin < 1.5:
                    leer(); time.sleep(0.005)
                marca("golpe", t0, eje=k, t_fin=t_fin)
    print("golpes listos", flush=True)
finally:
    fin.set(); hilo.join()
    np.savetxt(salida / "imu.csv", np.array(imu_m).reshape(-1, 4), delimiter=",", header="t,ax,ay,az", comments="", fmt="%.6f")
    np.savetxt(salida / "encoders.csv", np.array(enc_m).reshape(-1, 4), delimiter=",", header="t,c1,c2,c3", comments="", fmt="%.6f")
    if enc_m:
        fk = np.array([ses.comp.sensor.fk(np.array(q[1:])) * 1000 for q in enc_m])
        np.savetxt(salida / "fk.csv", np.c_[[q[0] for q in enc_m], fk], delimiter=",", header="t,x_mm,y_mm,z_mm", comments="", fmt="%.6f")
    (salida / "marcas.json").write_text(json.dumps(marcas, indent=1))
    try:
        ses.hw.parar()
        if ses.hw.lazo:
            ses.hw.lazo_cerrado(False)
        if ganancias_previas is not None:
            ses.hw.ganancias(ganancias_previas)
        ses.hw.habilitar(False)
        ses.cerrar()
    except Exception as e:
        print("AVISO al cerrar:", e)
