"""Artículo 1 · Fase 1: identificación del sistema en LAZO ABIERTO (paso → encoder), por motor.

Bloques (--fases, separados por coma):
  escalones  escalones de velocidad de pasos (G de un solo segmento) a varias velocidades y en ambos sentidos →
             retardo, constante de tiempo, ganancia cuentas/paso (confirma 0,32). Un motor a la vez.
  histeresis ir a un mismo punto desde abajo y desde arriba (--n-hist veces, con amplitud grande y pequeña):
             diferencia en el encoder (lado motor) y en la cámara (lado efector).
  mapa       rejilla de posturas (x, y, z) recorrida en lazo abierto, ida y vuelta: error pasos–encoder por motor.
  limite     oscilaciones con perfil trapezoidal a distintas aceleraciones y velocidades: cuentas perdidas netas
             y error de seguimiento máximo. Se detiene en cuanto un motor pierde más de --tol-perdida cuentas.
Parte de (0, 0, z) tras el homing. Cada bloque guarda su CSV en --salida; el análisis es analizar_identificacion.py.
Uso: python3 identificar_motor.py --salida DIR [--fases escalones,histeresis,mapa,limite] [--puerto /dev/delta_stm32|sim]
"""
import argparse
import csv
import json
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

CODIGO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(CODIGO / "interfaz_articulo1"), str(CODIGO), str(CODIGO / "PRUEBAS_CONTORLADORES")]
import vision as V  # noqa: E402
from robot import SesionRobot  # noqa: E402
from repetibilidad_homing import marcador, H_en_z, a_mm  # noqa: E402

MAX_SPS = 7800.0          # el firmware rechaza > 0,98·8000 pasos/s
DT_SEG = 0.010            # duración de los segmentos de los perfiles trapezoidales [s]


class Banco:
    def __init__(self, ses, cam, H, salida, log=print):
        self.ses, self.hw, self.cam, self.H, self.salida, self.log = ses, ses.hw, cam, H, Path(salida), log
        self.cpp = float(self.hw.cfg.cpp)
        self.paro = False
        self.cmd = None

    # ---- utilidades de bajo nivel
    def pasos(self):
        """Posición ORDENADA (último objetivo enviado); si aún no hay, la que informa la STM32."""
        if self.cmd is None:
            self.cmd = self.hw.estado().copy()
        return self.cmd.copy()

    def sincronizar(self):
        self.cmd = None
        return self.pasos()

    def cuentas(self):
        return self.hw.encoders()["c"].copy()

    def esperar_fin(self, registro=None, t0=None, tmax=15.0):
        """Espera a que la cola de la STM32 se vacíe y el generador pare; si `registro` es una lista, anota (t, c1..c3, e1..e3)."""
        hw, fin = self.hw, time.perf_counter() + tmax
        while time.perf_counter() < fin:
            q = hw.encoders()
            if registro is not None:
                registro.append((time.perf_counter() - t0, *q["c"], *q["e"]))
            hw.estado()
            if hw.paro_seg:
                raise RuntimeError("alarma de seguimiento de la STM32 (paro_seg)")
            if not hw.activo and hw.libres >= hw.qn - 1:
                return
        raise RuntimeError("la cola de movimiento no termina")

    def reposo(self, s=1.0):
        time.sleep(s)
        return self.cuentas()

    def segmento(self, obj, ms):
        self.hw.mover_pasos(np.asarray(obj, float), int(ms))
        self.cmd = np.asarray(obj, float).copy()

    def tramo(self, obj, v_sps):
        """Un solo segmento a velocidad constante hasta `obj` (pasos): escalón de velocidad. -> ms usados."""
        d = np.abs(np.asarray(obj, float) - self.pasos())
        ms = int(np.clip(np.ceil(1000 * d.max() / v_sps), 5, 2000))
        self.segmento(obj, ms)
        return ms

    def trapecio(self, obj, v_max, acel, registro=None, t0=None):
        """Mueve las 3 articulaciones a `obj` (pasos) con perfil trapezoidal de velocidad, en segmentos de 10 ms."""
        p0 = self.pasos()
        d = np.asarray(obj, float) - p0
        D = float(np.abs(d).max())
        if D < 1:
            return
        t_a = min(v_max / acel, np.sqrt(D / acel))
        v_pico = acel * t_a
        T = D / v_pico + t_a if D > acel * t_a ** 2 else 2 * t_a
        n = max(1, int(np.ceil(T / DT_SEG)))
        dt = T / n

        def s(t):           # fracción del recorrido en el instante t
            if t <= t_a:
                return 0.5 * acel * t * t / D
            if t <= T - t_a:
                return (0.5 * acel * t_a ** 2 + v_pico * (t - t_a)) / D
            r = T - t
            return 1 - 0.5 * acel * r * r / D
        for i in range(1, n + 1):
            f = min(1.0, s(i * dt)) if i < n else 1.0
            self.segmento(p0 + d * f, max(5, int(round(dt * 1000))))
            if registro is not None:
                q = self.hw.encoders()
                registro.append((time.perf_counter() - t0, *q["c"], *q["e"]))

    def marca(self, n=15):
        if self.cam is None:
            return (np.nan,) * 4
        mk = marcador(self.cam, n, 5.0)
        if not mk:
            return (np.nan,) * 4
        xm = a_mm(self.H, mk[0], mk[1])
        return (float(mk[0]), float(mk[1]), float(xm[0]), float(xm[1]))

    # ---- 1) escalones de velocidad
    def escalones(self, velocidades, recorrido=400, reposo=1.2, tol=15):
        fl = open(self.salida / "escalones_legs.csv", "w", newline="")
        fm = open(self.salida / "escalones_muestras.csv", "w", newline="")
        wl, wm = csv.writer(fl), csv.writer(fm)
        wl.writerow(("leg", "motor", "v_sps", "pasos_cmd", "ms", "c0_1", "c0_2", "c0_3", "c_fin_1", "c_fin_2", "c_fin_3", "perdida_cuentas"))
        wm.writerow(("leg", "t_s", "c1", "c2", "c3", "e1", "e2", "e3"))
        leg = 0
        try:
            for k in range(3):
                for v in velocidades:
                    perdido = False
                    for sentido in (+1, -1):
                        # ida y vuelta: cada pierna es un escalón de velocidad desde reposo
                        for orden in (sentido, -sentido):
                            p0 = self.pasos()
                            obj = p0.copy()
                            obj[k] += orden * recorrido
                            c0 = self.cuentas()
                            ms = self.tramo(obj, v)
                            t0 = time.perf_counter()
                            reg = []
                            # lecturas previas al escalón no existen (el G ya salió): t=0 es el envío
                            self.esperar_fin(reg, t0)
                            t_fin = time.perf_counter() - t0
                            while time.perf_counter() - t0 < t_fin + 0.6:      # cola de la respuesta
                                q = self.hw.encoders()
                                reg.append((time.perf_counter() - t0, *q["c"], *q["e"]))
                            cf = self.reposo(reposo)
                            esperado = orden * recorrido * self.cpp
                            perdida = float((cf[k] - c0[k]) - esperado)
                            wl.writerow((leg, k + 1, v, orden * recorrido, ms, *c0.astype(int), *cf.astype(int), round(perdida, 2)))
                            for r in reg:
                                wm.writerow((leg, *np.round(r, 4)))
                            fl.flush()
                            fm.flush()
                            self.log(f"  escalón {leg:3d}  M{k + 1}  {orden * v:+6.0f} sps  Δ={cf[k] - c0[k]:+7.1f} cuentas (esperado {esperado:+.1f}, dif {perdida:+.1f})")
                            leg += 1
                            if abs(perdida) > tol and abs(orden) > 0:
                                perdido = True
                    if perdido:
                        self.log(f"  M{k + 1}: pérdida > {tol} cuentas a {v} sps; no se sigue subiendo la velocidad en este motor")
                        break
        finally:
            fl.close()
            fm.close()

    # ---- 2) histéresis
    def histeresis(self, n=6, amplitudes=(300, 40), v=2000.0):
        base = self.pasos()
        c_base = self.cuentas()
        filas = []
        for k in range(3):
            for A in amplitudes:
                for rep in range(n):
                    for desde in (-1, +1):                       # -1: llega desde abajo (pasos crecientes), +1: desde arriba
                        o = base.copy()
                        o[k] += desde * A
                        self.tramo(o, v)
                        self.esperar_fin()
                        self.tramo(base, v)
                        self.esperar_fin()
                        c = self.reposo(1.2)
                        m = self.marca(12)
                        filas.append((k + 1, A, rep, -desde, *c.round(2), *np.round(m, 4)))
                        self.log(f"  hist M{k + 1} A={A:3d} rep {rep} llega {'desde abajo' if desde == -1 else 'desde arriba':12s} cuentas {np.round(c - c_base, 1).tolist()}")
        with (self.salida / "histeresis.csv").open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(("motor", "amplitud_pasos", "rep", "llega_sentido", "c1", "c2", "c3", "u_px", "v_px", "x_cam_mm", "y_cam_mm"))
            w.writerows(filas)
        np.savetxt(self.salida / "histeresis_base.txt", np.r_[base, c_base])

    # ---- 3) mapa de error pasos–encoder en una rejilla de posturas (lazo abierto)
    def mapa(self, zs=(-300.0, -350.0, -400.0), xy=((0, 0), (50, 50), (-50, 50), (-50, -50), (50, -50)), v=2000.0):
        puntos = []
        for z in zs:
            for (x, y) in xy:
                try:
                    c = self.ses.cuentas_de([x, y, z])
                except Exception as e:
                    self.log(f"  punto ({x},{y},{z}) fuera de alcance: {e}")
                    continue
                puntos.append(((x, y, z), np.asarray(c, float)))
        orden = list(range(len(puntos))) + list(range(len(puntos) - 1, -1, -1))
        base_p, base_c = self.pasos(), self.cuentas()
        filas = []
        for it, i in enumerate(orden):
            (x, y, z), c_obj = puntos[i]
            # pasos absolutos que corresponden a esas cuentas, relativos al punto de partida de este bloque
            obj = base_p + (c_obj - base_c) / self.cpp
            c_ant, p_ant = self.cuentas(), self.pasos()
            ms = self.tramo(obj, v)
            self.esperar_fin()
            c = self.reposo(1.5)
            m = self.marca(15)
            pf = self.pasos()
            fk = self.ses.comp.sensor.fk(c) * 1000
            filas.append((it, "ida" if it < len(puntos) else "vuelta", i, x, y, z, *p_ant.round(2), *pf.round(2), *c_ant.round(2), *c.round(2), *np.round(fk, 3), *np.round(m, 4)))
            self.log(f"  mapa {it:2d} ({x:+4.0f},{y:+4.0f},{z:.0f}) err abs [cuentas] {np.round(c - (base_c + (pf - base_p) * self.cpp), 1).tolist()}")
        with (self.salida / "mapa.csv").open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(("it", "sentido", "punto", "x_cmd", "y_cmd", "z_cmd", "p0_1", "p0_2", "p0_3", "p1_1", "p1_2", "p1_3", "c0_1", "c0_2", "c0_3",
                        "c1_1", "c1_2", "c1_3", "fk_x", "fk_y", "fk_z", "u_px", "v_px", "x_cam_mm", "y_cam_mm"))
            w.writerows(filas)
        np.savetxt(self.salida / "mapa_base.txt", np.r_[base_p, base_c])
        # vuelve al origen del bloque con el lazo de aproximación (cerrado) para dejar el robot en una postura conocida
        self.ses.ir_a([0, 0, self.z])
        self.sincronizar()

    # ---- 4) límite de pérdida de pasos
    def limite(self, velocidades=(3000, 5000, 7000), aceleraciones=(2e4, 5e4, 1e5, 2e5, 4e5), recorrido=600, ciclos=5, tol=12):
        fl = open(self.salida / "limite.csv", "w", newline="")
        w = csv.writer(fl)
        w.writerow(("motor", "v_max_sps", "acel_sps2", "ciclos", "perdida_neta_cuentas", "err_seg_max_cuentas", "c_ini", "c_fin", "estado"))
        try:
            for k in range(3):
                bloqueado = False
                for a in aceleraciones:
                    for v in velocidades:
                        if bloqueado:
                            break
                        p0 = self.pasos()
                        c0 = self.cuentas()
                        reg, t0 = [], time.perf_counter()
                        estado = "ok"
                        try:
                            for _ in range(ciclos):
                                o = p0.copy()
                                o[k] += recorrido
                                self.trapecio(o, v, a, reg, t0)
                                self.trapecio(p0, v, a, reg, t0)
                            self.esperar_fin(reg, t0)
                        except Exception as e:
                            estado = f"error: {e}"
                            try:
                                self.hw.parar()
                            except Exception:
                                pass
                            self.sincronizar()
                        cf = self.reposo(1.0)
                        pf = self.pasos()
                        perdida = float((cf[k] - c0[k]) - (pf[k] - p0[k]) * self.cpp)
                        emax = float(np.max(np.abs(np.array(reg)[:, 4 + k]))) if reg else np.nan
                        w.writerow((k + 1, v, a, ciclos, round(perdida, 2), round(emax, 2), int(c0[k]), int(cf[k]), estado))
                        fl.flush()
                        self.log(f"  límite M{k + 1} v={v:5.0f} a={a:8.0f}  pérdida {perdida:+6.1f} cuentas, error seg. máx {emax:6.1f}  {estado}")
                        if abs(perdida) > tol or estado != "ok":
                            bloqueado = True
                    if bloqueado:
                        break
                if self.paro:
                    break
        finally:
            fl.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--puerto", default="/dev/delta_stm32")
    ap.add_argument("--salida", required=True)
    ap.add_argument("--fases", default="escalones,histeresis,mapa,limite")
    ap.add_argument("--z", type=float, default=-350.0)
    ap.add_argument("--sin-camara", action="store_true")
    ap.add_argument("--velocidades", default="500,1000,2000,3500,5000")
    ap.add_argument("--recorrido", type=int, default=400)
    ap.add_argument("--n-hist", type=int, default=6)
    ap.add_argument("--tol-perdida", type=float, default=15.0)
    a = ap.parse_args()
    salida = Path(a.salida).resolve()
    salida.mkdir(parents=True, exist_ok=True)
    fases = [f.strip() for f in a.fases.split(",") if f.strip()]
    cam = None
    if not a.sin_camara:
        cam = V.Camara()
        cam.abrir()
        cam.exposicion(True)
    ses = SesionRobot(a.puerto, salida / "_banco")
    ses.igualar_limites_lazo_abierto(True)
    meta = dict(creado_utc=datetime.now(timezone.utc).isoformat(), fases=fases, z=a.z, args=vars(a))
    try:
        ses.abrir()
        meta["cero"] = ses.homing_info
        ses.hw.configurar_encoders(ventana=3000, parar=False)       # no cortar el movimiento por error de seguimiento mientras se mide
        ses.ir_a([0, 0, a.z])
        time.sleep(8)
        b = Banco(ses, cam, H_en_z(a.z), salida)
        b.z = a.z
        b.sincronizar()
        ses.hw.estado()
        meta["pasos_inicio"] = ses.hw.pos.tolist()
        meta["cuentas_inicio"] = b.cuentas().tolist()
        for fase in fases:
            print(f"== {fase} ==", flush=True)
            t0 = time.time()
            if fase == "escalones":
                b.escalones([float(x) for x in a.velocidades.split(",")], a.recorrido, tol=a.tol_perdida)
            elif fase == "histeresis":
                b.histeresis(a.n_hist)
            elif fase == "mapa":
                b.mapa()
            elif fase == "limite":
                b.limite(tol=a.tol_perdida)
            else:
                print("fase desconocida:", fase)
            meta[f"dur_{fase}_s"] = round(time.time() - t0, 1)
            ses.ir_a([0, 0, a.z]); b.sincronizar()         # entre bloques se vuelve a la postura de partida con el lazo de aproximación
            time.sleep(3)
    finally:
        meta["terminado_utc"] = datetime.now(timezone.utc).isoformat()
        (salida / "meta.json").write_text(json.dumps(meta, indent=1, default=str))
        if cam is not None:
            cam.cerrar()
        try:
            ses.hw.parar()
            ses.cerrar()
        except Exception:
            pass


if __name__ == "__main__":
    main()
