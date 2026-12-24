"""Artículo 1 · Fase 2: prueba articular del lazo cerrado (un motor a la vez, los otros sujetos) con las ganancias de `disenar_controlador.py`.
Por motor: escalones suaves (cúbico de 0,3 s) de ±150 y ±50 cuentas, y un seno p0 + A(1−cos) de 2 Hz y A = 100 cuentas (3 ciclos; velocidad pico 1260 cuentas/s y aceleración 15800 cuentas/s², la de un círculo R50 a 300 mm/s; amplitud pequeña porque un solo brazo se mueve con los otros fijos).
Registra (t, cuentas, error de seguimiento, orden de velocidad) a ~700 Hz y calcula sobreimpulso, tiempo de asentamiento (±3 cuentas), error final y RMS/máx del seno.
Uso: python3 probar_lazo_cerrado.py --salida DIR [--kpp 60 --kdp 0 --kpv 0 --kiv 0 --alfa 0.4 --beta 0.1 --slew 40000 --vmax 2500] [--puerto sim]"""
import argparse, csv, json, sys, time
from datetime import datetime, timezone
from pathlib import Path
import numpy as np
CODIGO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(CODIGO / "interfaz_articulo1"), str(CODIGO), str(CODIGO / "PRUEBAS_CONTORLADORES")]
from robot import SesionRobot  # noqa: E402


def hermite(p0, p1, T, t):
    u = np.clip(t / T, 0, 1); return p0 + (p1 - p0) * (3 * u ** 2 - 2 * u ** 3)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--puerto", default="/dev/delta_stm32"); ap.add_argument("--salida", required=True); ap.add_argument("--z", type=float, default=-350.0)
    for k, d in dict(kpp=60., kdp=0., kpv=0., kiv=0., alfa=0.4, beta=0.1, slew=40000., vmax=2500.).items():
        ap.add_argument(f"--{k}", type=float, default=d)
    ap.add_argument("--motores", default="1,2,3"); ap.add_argument("--amp-seno", type=float, default=100.); ap.add_argument("--f-seno", type=float, default=2.0)
    a = ap.parse_args()
    out = Path(a.salida).resolve(); out.mkdir(parents=True, exist_ok=True)
    g = dict(kpp=a.kpp, kdp=a.kdp, kpv=a.kpv, kiv=a.kiv, alfa=a.alfa, beta=a.beta, slew=a.slew, vmax=a.vmax)
    ses = SesionRobot(a.puerto, out / "_banco"); ses.igualar_limites_lazo_abierto(True)
    meta = dict(creado_utc=datetime.now(timezone.utc).isoformat(), ganancias=g, args=vars(a)); res = {}
    fm = open(out / "muestras.csv", "w", newline=""); w = csv.writer(fm); w.writerow(("prueba", "motor", "t_s", "ref", "c", "e", "u_sps"))
    try:
        ses.abrir(); hw = ses.hw
        ses.ir_a([0, 0, a.z]); time.sleep(5)
        hw.ganancias(g); meta["ganancias_leidas"] = hw.ganancias()
        hw.configurar_encoders(ventana=400, parar=True)
        if not hw.lazo_cerrado(True): raise RuntimeError("no entró en lazo cerrado")
        for k in [int(x) for x in a.motores.split(",")]:
            i = k - 1; c0 = hw.encoders()["c"].copy(); hold = c0.copy()
            def enviar(ref_i, vel_i, ms):
                p = hold.copy(); p[i] = ref_i; v = np.zeros(3); v[i] = vel_i; hw.enviar_ref(p, v, ms)
            def correr(nombre, f_ref, dur, paso_ms=50):
                """f_ref(t) -> (pos, vel). Alimenta segmentos de paso_ms y lee Q mientras tanto."""
                reg = []; t0 = time.perf_counter(); tn = 0.0
                enviar(*([f_ref(0.0)[0], f_ref(0.0)[1]]), paso_ms)
                while True:
                    t = time.perf_counter() - t0
                    q = hw.encoders(); reg.append((t, f_ref(t)[0], q["c"][i], q["e"][i], q["u"][i]))
                    while t > tn - 0.2 and tn < dur + 0.5:                       # mantiene ~0,2 s de referencia por delante
                        tn += paso_ms / 1000; enviar(*f_ref(tn), paso_ms)
                    if t > dur + 0.5 and hw.ref_pendientes <= 0: break
                    if t > dur + 3: break
                for r in reg: w.writerow((nombre, k, *np.round(r, 4)))
                return np.array(reg)
            for A in (150, -150, 50, -50):
                p0 = hold[i]; T = 0.3
                reg = correr(f"escalon{A:+d}", lambda t, A=A, p0=p0: (hermite(p0, p0 + A, T, t), 6 * A * np.clip(t / T, 0, 1) * (1 - np.clip(t / T, 0, 1)) / T if t < T else 0.0), 1.5)
                y = reg[:, 2] - p0; fin = np.where(np.abs(y - A) > 3)[0]
                res[f"M{k}_escalon{A:+d}"] = dict(sobreimpulso_cuentas=round(float(max(0, np.sign(A) * (y.max() if A > 0 else -y.min()) - abs(A))), 1),
                                                  t_asent_s=round(float(reg[fin[-1], 0]) if len(fin) else 0.0, 3), error_final=round(float(y[-1] - A), 1),
                                                  error_seg_max=round(float(np.abs(reg[:, 3]).max()), 1))
                print(f"  M{k} escalón {A:+4d}: {res[f'M{k}_escalon{A:+d}']}", flush=True)
                time.sleep(0.5); hold[i] = hw.encoders()["c"][i]
            p0 = hold[i]; f = a.f_seno; Am = a.amp_seno
            reg = correr("seno", lambda t: (p0 + Am * (1 - np.cos(2 * np.pi * f * t)), Am * 2 * np.pi * f * np.sin(2 * np.pi * f * t)), 3 / f, 40)
            s = reg[reg[:, 0] > 0.5]; err = s[:, 3]          # error de seguimiento de la STM32 (referencia − medida filtrada): el reloj de la referencia es el del firmware
            res[f"M{k}_seno"] = dict(rms=round(float(np.sqrt(np.mean(err ** 2))), 2), max=round(float(np.abs(err).max()), 1), err_seg_max=round(float(np.abs(s[:, 3]).max()), 1),
                                    u_max_sps=round(float(np.abs(s[:, 4]).max()), 0))
            print(f"  M{k} seno: {res[f'M{k}_seno']}", flush=True)
            time.sleep(0.5)
    finally:
        fm.close()
        meta["resultado"] = res; meta["terminado_utc"] = datetime.now(timezone.utc).isoformat()
        (out / "resultado.json").write_text(json.dumps(meta, indent=1, default=str))
        try:
            ses.hw.parar(); ses.hw.lazo_cerrado(False)
        except Exception: pass
        try: ses.cerrar()
        except Exception: pass


if __name__ == "__main__":
    main()
