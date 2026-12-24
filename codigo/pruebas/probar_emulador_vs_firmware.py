#!/usr/bin/env python3
"""Compara el emulador en Python (emu_fw4.py, el que usa --puerto sim) con el firmware REAL compilado (delta_stm32f4ve.ino en un simulador de placa).
Mismas ordenes, misma fisica: las trazas de encoder deben coincidir.  Necesita g++ y la carpeta delta_stm32f4ve/pruebas_stm32f4ve (junto a delta_rpi5).
    python3 pruebas/probar_emulador_vs_firmware.py
"""
import os
import sys
import shutil
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(AQUI, ".."))
for c in (os.path.join(AQUI, "..", "..", "delta_stm32f4ve", "pruebas_stm32f4ve"), os.path.join(AQUI, "..", "..", "pruebas_stm32f4ve")):
    if os.path.isdir(c): sys.path.insert(0, c); break
N = dict(ok=0, mal=0)
OFF = np.array([200, 250, 300])  # cuentas del encoder real cuando el brazo está sobre el final


def ok(c, m):
    N['ok' if c else 'mal'] += 1
    print(("  ok    " if c else "  FALLA ") + m)


def rampa(io, avanzar, leer, destino, T, ini, seg_ms=20, pend=3):
    """Envia una rampa Hermite como lo hace la Raspberry y devuelve la traza (t, cuentas[3]) cada 10 ms."""
    n = int(round(T * 1000 / seg_ms)); k = 0; t = 0.0; traza = []; t0 = None; ult = -1
    while True:
        while k < n and (t0 is None or t >= t0 + max(0, k + 1 - pend) * seg_ms / 1000.0):
            u = (k + 1) / n; sh = 3 * u * u - 2 * u ** 3; dsh = (6 * u - 6 * u * u) / T
            p = ini + (destino - ini) * sh; v = (destino - ini) * dsh
            r = io("C %d %d %d %d %d %d %d" % (*[round(x * 16) for x in p], *[round(x) for x in v], seg_ms))
            if r.startswith("ok"):
                if t0 is None: t0 = t
                k += 1
            elif r.startswith("busy"): break
            else: return None
        if t0 is not None and t - t0 >= T + 0.2: break
        avanzar(0.001); t += 0.001
        if t - ult >= 0.01: ult = t; traza.append((t, leer()))
    return traza


def main():
    try:
        from host_fw import FirmwareHost
    except ImportError:
        print("No encuentro host_fw.py (carpeta delta_stm32f4ve/pruebas_stm32f4ve): se omite la comparacion."); return 0
    if shutil.which("g++") is None:
        print("No hay g++: se omite la comparacion contra el firmware compilado."); return 0
    from emu_fw4 import Stm32Emulado

    for nombre, fis_kw, fw_slip, fw_hol in (("sin perturbaciones", {}, 0.0, 0.0), ("con holgura de 6 pasos", dict(holgura=6.0), 0.0, 6.0)):
        print(f"\n== {nombre}")
        em = Stm32Emulado(**fis_kw)
        fw = FirmwareHost()
        for k in range(3):
            fw.motor(k, em.joint[k], em.cpp_real, 1, enc_off=OFF[k], sw=0.0, stop=em.tope[k])
            fw.holgura(k, fw_hol)
        for io in (fw.io, em.io):
            io("E 1"); io(f"J {round(em.pasos_rev / 8)}")
        rf, re_ = fw.io("H", 150), em.io("H")
        ok(rf == re_ == "ok", f"H: firmware '{rf}', emulador '{re_}'")
        xf, xe = fw.io("X").split(), em.io("X").split()
        ok(xf[0] == xe[0] and all(abs(int(a) - int(b)) <= 6 for a, b in zip(xf[1:], xe[1:])), f"X (indice Z): firmware {xf[1:]}  emulador {xe[1:]}")
        ok(fw.io("F") == em.io("F"), "F (finales) igual")
        for io in (fw.io, em.io): io("L " + " ".join("-3000 0" for _ in range(3))); io("M 1")
        ok(fw.io("V").split()[:3] == em.io("V").split()[:3] and fw.io("V").split()[-4:] == em.io("V").split()[-4:], "V (version y opciones) igual")
        # rampa de ida y vuelta, igual en ambos
        dest = np.array([-750.0, -400.0, -200.0]); ini = np.zeros(3)
        tf = rampa(fw.io, fw.esperar, lambda: np.array([fw.encoder_real(k) for k in range(3)]) - OFF, dest, 1.5, ini)
        te = rampa(em.io, em._avanzar, lambda: em.encoder_real(), dest, 1.5, ini)
        n = min(len(tf), len(te)); A = np.array([x[1] for x in tf[:n]]); B = np.array([x[1] for x in te[:n]])
        dif = np.abs(A - B).max(axis=0)
        ok(np.all(dif <= 8.0), f"ida: diferencia maxima de encoder entre firmware y emulador {np.round(dif, 1)} cuentas (<= 8)")
        ok(np.all(np.abs(A[-1] - dest) <= 3) and np.all(np.abs(B[-1] - dest) <= 3), f"ambos llegan al destino: firmware {A[-1]}, emulador {B[-1]}")
        tf2 = rampa(fw.io, fw.esperar, lambda: np.array([fw.encoder_real(k) for k in range(3)]) - OFF, np.zeros(3), 1.0, dest)
        te2 = rampa(em.io, em._avanzar, lambda: em.encoder_real(), np.zeros(3), 1.0, dest)
        n = min(len(tf2), len(te2)); A = np.array([x[1] for x in tf2[:n]]); B = np.array([x[1] for x in te2[:n]])
        dif = np.abs(A - B).max(axis=0)
        ok(np.all(dif <= 8.0), f"vuelta: diferencia maxima {np.round(dif, 1)} cuentas (<= 8)")
        qf, qe = [int(x) for x in fw.io("?").split()[1:4]], [int(x) for x in em.io("?").split()[1:4]]
        ok(all(abs(a - b) * em.cpp <= 5 for a, b in zip(qf, qe)), f"pasos contados: firmware {qf}, emulador {qe}")
        for c in ("C 0 0 0 99999 0 0 20", "C 0 0 0 0 0 0 4", "T 25 0.02 0.5 5 0.4 0.06 40000 2500", "T", "W 100 1", "W 0 1", "K 100 1 1 1", "N 1 2", "N", "J 7000"):
            a, b = fw.io(c), em.io(c)
            ok(a == b or (a.startswith("tun") and b.startswith("tun") and a.split()[:5] == b.split()[:5]) or (a.startswith("err") and b.startswith("err") and a == b), f"{c!r}: firmware '{a}', emulador '{b}'")
    print(f"\n{N['ok']} comprobaciones correctas, {N['mal']} fallas")
    return 1 if N['mal'] else 0


if __name__ == "__main__":
    sys.exit(main())
