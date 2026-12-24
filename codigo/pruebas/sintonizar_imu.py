"""Sintonía de la cascada EN EL ROBOT con dos criterios sobre los mismos datos:
  enc: error de seguimiento RMS según encoders [mm]
  imu: ese error + PESO_VIB × vibración medida por la IMU (8–49 Hz) [m/s²]
Exploración común (hipercubo latino) y después refinamiento del mismo tamaño para cada criterio. Sin cámara (la validación va aparte).
Uso: python3 sintonizar_imu.py --salida DIR [--explora 70 --refina 30] [--puerto sim]"""
import argparse, json, threading, time
from pathlib import Path
import numpy as np

import identificar_art2 as A2
import identificar_motor as I
from trayectoria import Trayectoria

DT, LAT, PESO_VIB = 0.02, 0.06, 0.1
BASE = json.loads((Path(__file__).resolve().parents[2] / "00_base_comun/controlador_art2/ganancias_art2.json").read_text())
RANGOS = dict(kpp=(4, 30, "log"), kdp=(0, 0.25, "lin"), kpv=(0.012, 0.15, "log"), kiv=(0, 1.0, "lin"), alfa=(0.35, 1.0, "lin"),
              beta=(0.02, 0.2, "log"), slew=(20000, 60000, "lin"))
PRUEBAS = [("cuadrado", 300), ("circulo", 200)]


def valor(k, u):
    a, b, tipo = RANGOS[k]
    u = float(np.clip(u, 0, 1))
    return float(f"{a * (b / a) ** u if tipo == 'log' else a + (b - a) * u:.4g}")


def unidad(k, v):
    a, b, tipo = RANGOS[k]
    return float(np.log(v / a) / np.log(b / a) if tipo == "log" else (v - a) / (b - a))


class Robot:
    def __init__(self, puerto, salida):
        self.ses = I.SesionRobot(puerto, salida / "_banco")
        self.comp, self.imu = self.ses.comp, self.ses.comp.imu
        self.ses.abrir()
        self.muestras, self.fin = [], threading.Event()
        self.hilo = threading.Thread(target=self._imu); self.hilo.start()
        self.trs = []
        for fig, v in PRUEBAS:
            tr = Trayectoria(dict(figura=fig, velocidad=v, tamano=100, x=0, y=0, z=-350))
            t = np.arange(int(np.ceil((tr.duracion + 0.3) / DT)) + 1) * DT
            p, vel = tr.evaluar(t)
            self.trs.append((tr, t, p, self.comp._tray_articular(p, vel, 3500, 60000)))
        self.cerrar_lazo()

    def _imu(self):
        cursor = time.time()
        while not self.fin.is_set():
            lote = getattr(self.imu, "muestras_despues", lambda t: [])(cursor)
            if lote:
                cursor = lote[-1][0]; self.muestras.extend((t, *a) for t, a in lote)
            time.sleep(0.02)

    def cerrar_lazo(self):
        hw = self.ses.hw
        self.ses.ir_a([0, 0, -350])
        hw.ganancias(BASE)
        if not hw.lazo_cerrado():
            raise RuntimeError("no se activó el lazo cerrado")
        self.ref = np.array([0.0, 0.0, -350.0])

    def enviar(self, art, registrar=None):
        """Manda la referencia articular con horario fijo; vigila error y vibración. -> motivo de corte o ''."""
        hw = self.ses.hw
        antes = time.monotonic(); hw.enviar_ref(art[0, 0], np.zeros(3), round(LAT * 1000)); t_cola = time.monotonic()
        origen = (antes + t_cola) / 2 + LAT
        epoch = time.time() + (origen - time.monotonic())
        for j in range(1, len(art) + 1):
            self.comp._esperar(t_cola + (j - 1) * DT - time.monotonic())
            if j < len(art):
                hw.enviar_ref(art[j, 0], art[j, 1], 20)
            c0 = time.monotonic(); enc = hw.encoders(); ahora = (c0 + time.monotonic()) / 2 - origen
            if registrar is not None:
                registrar.append((ahora, *enc["c"]))
            if np.max(np.abs(enc["e"])) > 40:
                return "error > 40 cuentas"
            if j % 10 == 0:
                ult = np.array([m[1:] for m in self.muestras[-60:]])
                if len(ult) > 30 and np.sqrt(ult.var(0).sum()) > 25:
                    return "vibración > 25 m/s²"
        return epoch

    def mover(self, destino, dur=0.6):
        u = np.linspace(0, 1, int(dur / DT))
        s = u ** 3 * (10 - 15 * u + 6 * u * u)
        p = self.ref + np.outer(s, destino - self.ref)
        v = np.gradient(p, DT, axis=0); v[0] = v[-1] = 0
        r = self.enviar(self.comp._tray_articular(p, v, 3500, 60000))
        self.ref = np.asarray(destino, float)
        return r

    def evaluar(self, g):
        """-> dict(err, vib) o dict(corte=motivo)."""
        hw = self.ses.hw
        errs, vibs = [], []
        hw.ganancias(dict(BASE, **g))
        huecos = hw.rvacios
        for tr, t, p, art in self.trs:
            r = self.mover(p[0])
            if isinstance(r, str):
                return self.recuperar(r)
            time.sleep(0.25)
            reg = []
            r = self.enviar(art, reg)
            if isinstance(r, str):
                return self.recuperar(r)
            self.ref = p[-1].copy()
            time.sleep(0.15)
            reg = np.array(reg)
            fk = np.array([self.comp.sensor.fk(q) * 1000 for q in reg[:, 1:]])
            ref = tr.evaluar(reg[:, 0])[0]
            m = (reg[:, 0] >= 0) & (reg[:, 0] <= tr.duracion)
            errs.append(float(np.sqrt(np.mean(np.sum((fk - ref)[m] ** 2, 1)))))
            q = np.array([x for x in self.muestras if r <= x[0] <= r + tr.duracion + 0.1])
            if len(q) > 50:
                tt = np.arange(q[0, 0], q[-1, 0], 0.01)
                y = np.stack([np.interp(tt, q[:, 0], q[:, k]) for k in (1, 2, 3)], 1)
                Y = np.fft.rfft(y - y.mean(0), axis=0); Y[np.fft.rfftfreq(len(y), 0.01) < 8] = 0
                vibs.append(float(np.sqrt(np.mean(np.sum(np.fft.irfft(Y, len(y), axis=0) ** 2, 1)))))
        return dict(err=float(np.mean(errs)), vib=float(np.mean(vibs)) if vibs else 0.0, huecos=int(hw.rvacios - huecos))

    def recuperar(self, motivo):
        hw = self.ses.hw
        hw.parar()
        if hw.lazo:
            hw.lazo_cerrado(False)
        hw.ganancias(BASE)
        hw.estado()
        if hw.paro_seg or not hw.homed:
            info, _, err = self.ses.rehoming()
            if info is None:
                raise RuntimeError(f"homing tras corte: {err}")
        time.sleep(1.0)
        self.cerrar_lazo()
        return dict(corte=motivo)

    def cerrar(self):
        self.fin.set(); self.hilo.join()
        hw = self.ses.hw
        hw.parar()
        if hw.lazo:
            hw.lazo_cerrado(False)
        hw.ganancias(BASE)
        hw.habilitar(False)
        self.ses.cerrar()


def costo(r, criterio):
    if "corte" in r:
        return 10.0
    return r["err"] + (PESO_VIB * r["vib"] if criterio == "imu" else 0.0)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--salida", required=True); ap.add_argument("--puerto", default="/dev/delta_stm32")
    ap.add_argument("--explora", type=int, default=70); ap.add_argument("--refina", type=int, default=30)
    a = ap.parse_args()
    out = Path(a.salida).resolve(); out.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(20261223)
    robot = Robot(a.puerto, out)
    hechos = []
    f = open(out / "evaluaciones.jsonl", "a")

    def probar(g, fase):
        r = robot.evaluar(g)
        hechos.append(dict(fase=fase, g=g, r=r)); f.write(json.dumps(hechos[-1]) + "\n"); f.flush()
        print(f"{len(hechos):3d} {fase:8s} " + (f"corte: {r['corte']}" if "corte" in r else f"err {r['err']:.3f} mm  vib {r['vib']:.2f}"), flush=True)
        return r

    base = {k: BASE[k] for k in RANGOS}
    try:
        for _ in range(3):
            probar(base, "base")
        n = a.explora
        lhs = {k: (rng.permutation(n) + rng.random(n)) / n for k in RANGOS}
        for i in range(n):
            probar({k: valor(k, lhs[k][i]) for k in RANGOS}, "explora")
        comun = list(hechos)
        propios = dict(enc=[], imu=[])
        for i in range(a.refina):                                   # alternados, para que la deriva térmica afecte igual
            for crit in (("enc", "imu") if i % 2 == 0 else ("imu", "enc")):
                pool = sorted(comun + propios[crit], key=lambda h: costo(h["r"], crit))[:5]
                padre = pool[rng.integers(len(pool))]["g"]
                g = {k: valor(k, unidad(k, padre[k]) + rng.normal(0, 0.10)) for k in RANGOS}
                probar(g, "ref_" + crit); propios[crit].append(hechos[-1])
        finales = {}
        for crit in ("enc", "imu"):                                 # los 4 mejores de cada criterio se repiten 3 veces
            pool = sorted(comun + propios[crit], key=lambda h: costo(h["r"], crit))[:4]
            rep = []
            for h in pool:
                rs = [probar(h["g"], "rep_" + crit) for _ in range(3)]
                rep.append((float(np.median([costo(r, crit) for r in rs])), h["g"], rs))
            mejor = min(rep, key=lambda x: x[0])
            finales[crit] = dict(costo=mejor[0], ganancias=dict(BASE, **mejor[1]), repeticiones=mejor[2])
            (out / f"ganancias_{crit}.json").write_text(json.dumps(finales[crit]["ganancias"]))
        (out / "resultado.json").write_text(json.dumps(finales, indent=1))
        print(json.dumps(finales, indent=1))
    finally:
        f.close()
        robot.cerrar()
