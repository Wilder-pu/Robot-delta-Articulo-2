"""Artículo 2 · primera prueba en el robot de la cascada diseñada: reposo y escalones articulares de 60 cuentas
con kpp al 50 %, 75 % y 100 %. Para si en reposo oscila más de 8 cuentas pico a pico. Uso: --salida DIR [--puerto sim]"""
import argparse, csv, json, time
from pathlib import Path
import numpy as np
import identificar_art2 as A2
import identificar_motor as I

ap = argparse.ArgumentParser(); ap.add_argument("--salida", required=True); ap.add_argument("--puerto", default="/dev/delta_stm32")
a = ap.parse_args(); salida = Path(a.salida).resolve(); salida.mkdir(parents=True, exist_ok=True)
G = json.loads((Path(__file__).resolve().parents[2] / "00_base_comun/controlador_art2/diseno.json").read_text())["ganancias"]
ses = I.SesionRobot(a.puerto, salida / "_banco"); ses.igualar_limites_lazo_abierto(True)
res = []; fl = open(salida / "muestras.csv", "w", newline=""); w = csv.writer(fl)
w.writerow(("escala", "tramo", "t_s", "ref", "c1", "c2", "c3"))
try:
    ses.abrir(); hw = ses.hw; hw.configurar_encoders(ventana=200, parar=True)
    ses.ir_a([0, 0, -350]); time.sleep(3)
    base = hw.encoders()["c"].copy()
    for esc in (0.5, 0.75, 1.0):
        g = dict(G, kpp=G["kpp"] * esc)
        hw.ganancias(g); hw._cmd("D 1 2")
        if not hw.lazo_cerrado(True):
            raise RuntimeError("no activó el lazo cerrado")

        def tramo(nombre, ref, mover):
            t0 = time.perf_counter(); reg = []
            if mover:
                hw.enviar_ref(base + ref, np.zeros(3), 100)
            while time.perf_counter() - t0 < 2.0:
                q = hw.encoders(); t = time.perf_counter() - t0
                reg.append((t, *q["c"])); w.writerow((esc, nombre, round(t, 4), ref, *q["c"]))
                if np.abs(q["c"] - base).max() > 160:
                    hw.parar(); raise RuntimeError("se alejó demasiado")
            r = np.array(reg); fin = r[r[:, 0] > 1.2, 1:]; err = fin.mean(0) - (base + ref); ptp = np.ptp(fin, axis=0)
            sobre = ((r[:, 1:] - base - ref) * np.sign(ref if ref else 1)).max(0) if mover and ref else np.zeros(3)
            d = dict(escala=esc, tramo=nombre, error_final=err.round(2).tolist(), oscilacion_pp=ptp.tolist(), sobreimpulso=np.maximum(sobre, 0).tolist())
            res.append(d); print(d, flush=True)
            if ptp.max() > 8:
                hw.parar(); raise RuntimeError("oscila en reposo: se detiene")

        hw.enviar_ref(base, np.zeros(3), 100)
        tramo("reposo", 0, False); tramo("sube60", 60, True); tramo("baja0", 0, False if False else True)
        hw.parar(); hw.lazo_cerrado(False); time.sleep(1)
finally:
    fl.close(); (salida / "resultado.json").write_text(json.dumps(res, indent=1))
    try:
        ses.hw.parar()
        if ses.hw.lazo: ses.hw.lazo_cerrado(False)
        ses.hw.habilitar(False); ses.cerrar()
    except Exception as e:
        print("AVISO al cerrar:", e)
