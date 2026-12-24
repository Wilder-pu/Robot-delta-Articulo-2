#!/usr/bin/env python3
"""Prueba de la CASCADA completa sobre la STM32 emulada (sin hardware):
     MPC cartesiano (estimador encoders + IMU)  ->  consignas C  ->  PD de posicion + PI de velocidad por motor (emu_fw4, igual que el firmware)

Reloj virtual: el emulador avanza solo cuando se le pide, asi la prueba es reproducible y rapida.   python3 pruebas/probar_cascada.py
"""
import os
import sys
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import delta_fisico as fis
import enlace as EN
import cinematica as ds
import limites as LIM
import imu_bno055 as I
import cascada as C
import trayectorias as T

OK = [0, 0]


def chk(cond, txt):
    OK[0 if cond else 1] += 1
    print(("  ok   " if cond else "  FALLA ") + txt)


class Banco:
    """STM32 emulada + Fisico + Cascada, con reloj virtual."""
    def __init__(self, imu=True, params=None, **fisica):
        D = fis.robot_defaults(); ds.montaje(bool(D.get("espejo_y", False)))
        self.cfg = fis.Config(pasos_rev=fis.pasos_rev_de(), signo=(-1, -1, -1)); self.lim = LIM.construir_lim(self.cfg)
        self.en = EN.EnlaceEmulado(tiempo_real=False, **fisica); self.hw = fis.Fisico(self.en, self.cfg); self.hw.consultar_version()
        self.hw.configurar_encoders(busca_z=0); self.hw.homing()
        lo, hi, _ = ds.rango_articular(self.lim); self.hw.iniciar(lo, hi)
        self.imu = I.ImuSimulada(fn_hz=6.0, zeta=0.15) if imu else None
        self.sen = C.Sensores(self.cfg, ds, self.imu)
        self.emu = self.en._emu; self.dt = 0.02
        self.cas = C.Cascada(self.cfg, ds, LIM, self.lim, self.sen, params=params, reloj=lambda: self.emu.t)
        self.P0 = self.cas.arrancar(self.hw) * 1e3; self.N = self.cas.mpc.N

    def correr(self, refgen, T_s, log=None):
        """refgen(t) -> (p, v, a) (N,3) mm. Manda un segmento cuando la cola lo pide."""
        t0 = self.emu.t
        while self.emu.t - t0 < T_s:
            t = self.emu.t - t0
            if self.cas.toca_enviar():
                rp, rv, ra = refgen(t); r = self.cas.paso(self.hw, rp, rv, ra)
                if log is not None: log.append((t, rp[0].copy(), r["p_est"].copy(), r["P_enc"].copy(), r["c"].copy()))
            self.emu._avanzar(self.dt * 0.5)

    def punto(self, p, v=(0, 0, 0), a=(0, 0, 0)):
        N = self.N
        return lambda t: (np.tile(np.asarray(p, float), (N, 1)), np.tile(np.asarray(v, float), (N, 1)), np.tile(np.asarray(a, float), (N, 1)))

    def tray(self, tr, margen=1.0):
        self.correr(self.punto(tr.inicio()), 3.0)
        L = []; t0 = self.emu.t
        while True:
            t = self.emu.t - t0; k = int(t / self.dt)
            if k >= tr.K + int(margen / self.dt): break
            if self.cas.toca_enviar():
                kk = int(round(t / self.dt)); rp, rv, ra = tr.ref(kk, self.N); r = self.cas.paso(self.hw, rp, rv, ra)
                L.append((t, tr.punto(kk)[0], r["p_est"].copy(), r["P_enc"].copy()))
            self.emu._avanzar(self.dt * 0.5)
        ref = np.array([x[1] for x in L]); est = np.array([x[2] for x in L]); enc = np.array([x[3] for x in L]); sl = slice(int(0.3 / self.dt), None)
        return dict(rms=float(np.sqrt(np.mean(np.linalg.norm(est - ref, axis=1)[sl] ** 2))), mx=float(np.linalg.norm(est - ref, axis=1)[sl].max()),
                    rms_enc=float(np.sqrt(np.mean(np.linalg.norm(enc - ref, axis=1)[sl] ** 2))), n=len(L))

    def sano(self):
        return (not self.hw.paro_seg) and self.hw.rvacios == 0


def prueba_setpoint_posicion():
    print("[1] setpoint de posicion (escalon en z, x, y) con IMU")
    b = Banco(); P0 = b.P0
    chk(np.all(np.abs(P0[:2]) < 3.0), f"arranque: el MPC se sincroniza con los encoders, P0 = {np.round(P0, 1)} mm")
    for obj in ((0, 0, -250.0), (30.0, -20.0, -250.0), (-30.0, 25.0, -230.0)):
        assert LIM.razon(np.array(obj) * 1e-3, b.lim) is None, obj
        L = []; b.correr(b.punto(obj), 3.0, L); fin = L[-1]
        e_est = np.linalg.norm(fin[2] - obj); e_enc = np.linalg.norm(fin[3] - obj)
        chk(e_est < 0.6 and e_enc < 0.6, f"setpoint {obj}: error estimado {e_est:.2f} mm, por encoders {e_enc:.2f} mm")
    chk(b.sano(), f"sin paro por error de seguimiento ni cola vacia (rvacios {b.hw.rvacios})")


def prueba_setpoint_velocidad_aceleracion():
    print("[2] setpoint con velocidad y aceleracion  (r(t) = p + v t + 1/2 a t^2)")
    b = Banco(); b.correr(b.punto((0, 0, -250.0)), 2.0)
    p0 = np.array([-30.0, 0.0, -250.0]); v0 = np.array([60.0, 0.0, 0.0]); a0 = np.array([0.0, 0.0, 0.0])
    import mpc_efector as ME
    b.correr(b.punto(p0), 2.0)
    L = []; t_i = b.emu.t

    def gen(t):
        return ME.referencia_setpoint(p0, v0, a0, b.N, b.dt, t_desde=t, t_fin=1.0)
    b.correr(gen, 1.6, L)
    k = int(1.4 / b.dt); real = np.array([x[2] for x in L]); t = np.array([x[0] for x in L])
    v_med = (real[-1] - real[len(real) // 2]) / (t[-1] - t[len(t) // 2])
    chk(abs(real[-1][0] - (p0[0] + 60.0 * 1.0)) < 2.5, f"v = 60 mm/s durante 1 s: x final {real[-1][0]:.1f} mm (esperado {p0[0] + 60:.1f})")
    # aceleracion constante
    b2 = Banco(); b2.correr(b2.punto((-30.0, 0.0, -250.0)), 2.0)
    a2 = np.array([100.0, 0.0, 0.0]); L2 = []

    def gen2(t): return ME.referencia_setpoint(np.array([-30.0, 0, -250.0]), np.zeros(3), a2, b2.N, b2.dt, t_desde=t, t_fin=1.0)
    b2.correr(gen2, 1.8, L2)
    x_fin = 0.5 * 100.0 * 1.0 ** 2 + 0.0 - 30.0 + (0.0)                               # tras t_fin la referencia queda en el ultimo valor con v = a = 0
    chk(abs(L2[-1][2][0] - x_fin) < 3.0, f"a = 100 mm/s^2 durante 1 s: x final {L2[-1][2][0]:.1f} mm (esperado {x_fin:.1f})")
    chk(b.sano() and b2.sano(), "sin paro ni cola vacia")


def prueba_circulos():
    print("[3] trayectorias: circulo lento y rapido (estimado = encoders + IMU)")
    b = Banco()
    r = b.tray(T.desde_nombre("circulo_lento", (0, 0), -250.0)); print(f"      circulo_lento  rms {r['rms']:.2f} max {r['mx']:.2f} mm   (encoders rms {r['rms_enc']:.2f})")
    chk(r["rms"] < 1.5, f"circulo lento (80 mm/s) rms {r['rms']:.2f} mm < 1.5")
    r = b.tray(T.desde_nombre("circulo_rapido", (0, 0), -250.0)); print(f"      circulo_rapido rms {r['rms']:.2f} max {r['mx']:.2f} mm   (encoders rms {r['rms_enc']:.2f})")
    chk(r["rms"] < 4.0, f"circulo rapido (250 mm/s) rms {r['rms']:.2f} mm < 4")
    chk(b.sano(), f"sin paro por error de seguimiento ni cola vacia (rvacios {b.hw.rvacios})")


def prueba_otras_trayectorias():
    print("[4] estrella, corazon, infinito (1 repeticion)")
    b = Banco()
    for nom in ("estrella", "corazon", "infinito"):
        tr = T.desde_nombre(nom, (0, 0), -250.0, reps=1)
        pts = tr.muestras(0.05); ok = all(LIM.razon(p * 1e-3, b.lim) is None for p in pts)
        chk(ok, f"{nom}: todo el camino esta dentro del espacio de trabajo")
        r = b.tray(tr); print(f"      {nom:9s} rms {r['rms']:.2f} max {r['mx']:.2f} mm")
        chk(r["rms"] < 4.0 and b.sano(), f"{nom}: rms {r['rms']:.2f} mm, sin paro")


def prueba_sin_imu():
    print("[5] sin IMU (o IMU caida) la cascada sigue funcionando solo con los encoders")
    b = Banco(imu=False)
    r = b.tray(T.desde_nombre("circulo_lento", (0, 0), -250.0))
    chk(r["rms"] < 2.5 and b.sano(), f"circulo lento sin IMU: rms {r['rms']:.2f} mm")
    b2 = Banco(); b2.cas.configurar(usar_imu=False)
    r = b2.tray(T.desde_nombre("circulo_lento", (0, 0), -250.0))
    chk(r["rms"] < 2.5 and b2.sano(), f"usar_imu = False: rms {r['rms']:.2f} mm")


def prueba_zona_prohibida():
    print("[6] consigna fuera del espacio de trabajo: la cascada frena y no se sale")
    b = Banco(); b.correr(b.punto((0, 0, -250.0)), 2.0)
    fuera = (0.0, 0.0, -800.0); chk(LIM.razon(np.array(fuera) * 1e-3, b.lim) is not None, "el punto de prueba esta fuera del espacio de trabajo")
    L = []; b.correr(b.punto(fuera), 3.0, L)
    zs = np.array([x[4][2] for x in L]); permitidos = all(LIM.razon(x[4] * 1e-3, b.lim) is None for x in L)
    chk(permitidos, f"todas las consignas enviadas quedaron dentro del espacio permitido (z minimo {zs.min():.0f} mm)")
    chk(b.cas.alarma != "", f"la cascada avisa: «{b.cas.alarma}»"); chk(b.sano(), "sin paro por error de seguimiento")


def prueba_encoder_ruidoso_y_slip():
    print("[7] con holgura, ruido en los encoders y un poco de deslizamiento")
    b = Banco(ruido=1.5, holgura=1.0, slip=0.002)
    r = b.tray(T.desde_nombre("circulo_lento", (0, 0), -250.0))
    chk(r["rms"] < 2.5 and b.sano(), f"circulo lento con ruido de encoder de +-1.5 cuentas, holgura de 1 paso y 0.2 % de pasos perdidos: rms {r['rms']:.2f} mm")
    print(f"      pasos perdidos por motor: {list(b.emu.perdidos)}")


if __name__ == "__main__":
    for f in (prueba_setpoint_posicion, prueba_setpoint_velocidad_aceleracion, prueba_circulos, prueba_otras_trayectorias, prueba_sin_imu, prueba_zona_prohibida, prueba_encoder_ruidoso_y_slip):
        f()
    print(f"\n{OK[0]} bien, {OK[1]} fallas")
    sys.exit(1 if OK[1] else 0)
