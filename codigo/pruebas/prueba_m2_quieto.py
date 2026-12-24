"""M2 quieto mientras vibra otro motor (seno a 12 Hz): registra las cuentas de los tres. Uso: --salida DIR"""
import argparse, csv, time
from pathlib import Path
import numpy as np
import identificar_art2 as A2
import identificar_motor as I

ap = argparse.ArgumentParser(); ap.add_argument("--salida", required=True); ap.add_argument("--puerto", default="/dev/delta_stm32")
a = ap.parse_args(); salida = Path(a.salida).resolve(); salida.mkdir(parents=True, exist_ok=True)
F, V, DT, T = 12.0, 2500.0, 0.005, 6.0
ses = I.SesionRobot(a.puerto, salida / "_banco"); ses.igualar_limites_lazo_abierto(True)
fl = open(salida / "muestras.csv", "w", newline=""); w = csv.writer(fl); w.writerow(("bloque", "excitado", "t_s", "c1", "c2", "c3"))
try:
    ses.abrir(); hw = ses.hw; hw.configurar_encoders(ventana=3000, parar=False)
    ses.ir_a([0, 0, -350]); time.sleep(3)
    b = I.Banco(ses, None, None, salida)
    for bloque, k in enumerate((None, 0, 2, 0, 2, 0, 2)):       # None = 20 s en reposo
        b.sincronizar(); p0 = b.pasos(); ini = b.cuentas() - b.cpp * hw.pos
        t0 = time.perf_counter()
        if k is None:
            while time.perf_counter() - t0 < 20:
                w.writerow((bloque, 0, round(time.perf_counter() - t0, 3), *ses.hw.encoders()["c"])); time.sleep(0.05)
        else:
            n = int(T / DT)
            for i in range(1, n + 1):
                o = p0.copy()
                if i < n:
                    o[k] += V / (2 * np.pi * F) * min(1.0, i * DT * F / 2, (n - i) * DT * F / 2) * np.sin(2 * np.pi * F * i * DT)
                b.segmento(o, 5)
                w.writerow((bloque, k + 1, round(time.perf_counter() - t0, 3), *hw.encoders()["c"]))
            b.esperar_fin()
        time.sleep(0.8); hw.estado()
        d = b.cuentas() - b.cpp * hw.pos
        print(f"bloque {bloque} excitado {'ninguno' if k is None else 'M%d' % (k + 1)}: desfase {d.round(1).tolist()} cambio {(d - ini).round(1).tolist()}", flush=True)
finally:
    fl.close()
    try:
        ses.hw.parar(); ses.hw.habilitar(False); ses.cerrar()
    except Exception as e:
        print("AVISO al cerrar:", e)
