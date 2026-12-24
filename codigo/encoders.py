"""Encoders GHST58-6G2000BMP526 (2000 PPR, x4 = 8000 cuentas/vuelta, con indice Z): posicion de homing y calibracion.

El HOMING sigue siendo contra los finales de carrera (eso es el cero mecanico).  Pero la posicion de disparo del final de carrera puede variar; el indice Z de cada
encoder es una marca de la vuelta del eje que repite a 1 cuenta.  Por eso el firmware, en la fase 3 del homing, aleja los brazos poco a poco hasta
que cada encoder da su indice Z y GUARDA su cuenta (orden X) respecto al cero que dieron los finales.  Aqui:

  * la primera vez (o cuando tu lo pidas con «Guardar este homing») esa cuenta se guarda en datos/homing.json: es la POSICION DE HOMING DE REFERENCIA;
  * en los homings siguientes se compara: delta = Z de ahora - Z de referencia = lo que se equivoco el final de carrera esta vez;
  * si delta es razonable (<= tol cuentas) el cero del encoder se corrige con la orden N: las cuentas quedan referidas al indice Z (repetible a ~1 cuenta
    = 0.045 grados) y no al final de carrera;  si es absurdo (otra vuelta del eje, pasos perdidos) NO se corrige y se avisa.

calibrar() mide el SIGNO de cada encoder (cuentas que suben o bajan al dar pasos) y las cuentas por paso reales, y avisa si no cuadran con el microstepping.
"""
import os
import json
import time
import math
import numpy as np


class Homing:
    """datos/homing.json:  ref = {z_rel[3], cpp, fecha}  +  hist = ultimos homings [{t, z_rel, delta, aplicado}]."""
    HIST = 30

    def __init__(self, ruta, tol=60, auto_ref=True, refinar=True):
        self.ruta = ruta; self.tol = int(tol); self.auto_ref = bool(auto_ref); self.refinar = bool(refinar)
        self.ref = None; self.hist = []; self.ultimo = None
        self.cargar()

    # ---- disco
    def cargar(self):
        try:
            with open(self.ruta, encoding="utf-8") as f: d = json.load(f)
            r = d.get("ref")
            if r and len(r.get("z_rel", [])) == 3: self.ref = dict(z_rel=[int(x) for x in r["z_rel"]], cpp=float(r.get("cpp", 0.0)), fecha=r.get("fecha", ""))
            self.hist = list(d.get("hist", []))[-self.HIST:]
        except (OSError, ValueError, TypeError): pass

    def guardar(self):
        try:
            os.makedirs(os.path.dirname(self.ruta) or ".", exist_ok=True)
            with open(self.ruta, "w", encoding="utf-8") as f: json.dump(dict(ref=self.ref, hist=self.hist[-self.HIST:]), f, indent=1)
            return True
        except OSError: return False

    # ---- logica
    def registrar(self, vistos, z_rel, cpp=0.0):
        """Procesa el resultado de un homing (X). -> dict(estado, delta[3]|None, correccion[3]|None, texto).
        estado: 'sin_z' (no se vio el indice en los 3) | 'ref_nueva' | 'ok' (se corrige) | 'fuera' (delta demasiado grande: no se corrige) | 'sin_ref' (hay Z pero no se guarda referencia)"""
        vistos = [bool(v) for v in vistos]; z_rel = [int(x) for x in z_rel]
        res = dict(estado="sin_z", delta=None, correccion=None, texto="", z_rel=z_rel, vistos=vistos)
        if not all(vistos):
            falta = [i + 1 for i, v in enumerate(vistos) if not v]
            res["texto"] = (f"No se vio el indice Z del encoder {', '.join(map(str, falta))}: el homing queda referido al final de carrera. "
                            "Revisa el cable Z, que el indice caiga dentro de los pasos de busqueda (J) o sube esos pasos.")
            self.ultimo = res; return res
        if self.ref is None:
            if self.auto_ref:
                self.ref = dict(z_rel=z_rel, cpp=float(cpp), fecha=time.strftime("%Y-%m-%d %H:%M:%S"))
                res.update(estado="ref_nueva", delta=[0, 0, 0], correccion=[0, 0, 0],
                           texto=f"Primer homing con indice Z: guardado como posicion de homing de REFERENCIA (Z a {z_rel} cuentas del final de carrera).")
                self.hist.append(dict(t=time.time(), z_rel=z_rel, delta=[0, 0, 0], aplicado=False)); self.guardar(); self.ultimo = res; return res
            res.update(estado="sin_ref", texto="Indice Z visto en los 3 encoders; aun no hay referencia: pulsa «Guardar este homing».")
            self.ultimo = res; return res
        delta = [z - r for z, r in zip(z_rel, self.ref["z_rel"])]
        res["delta"] = delta
        if max(abs(d) for d in delta) > self.tol:
            res.update(estado="fuera", texto=(f"El indice Z aparecio {delta} cuentas respecto a la referencia (>{self.tol}): NO se corrige el cero. Puede ser otra vuelta del encoder, "
                                              "pasos perdidos en el homing o un encoder movido en su eje. Si lo cambiaste a proposito pulsa «Guardar este homing»."))
            self.hist.append(dict(t=time.time(), z_rel=z_rel, delta=delta, aplicado=False)); self.guardar(); self.ultimo = res; return res
        corr = [-d for d in delta]
        res.update(estado="ok", correccion=corr if self.refinar else None,
                   texto=(f"Indice Z: {delta} cuentas respecto a la referencia " + ("-> el cero de los encoders se corrige con el indice Z (repetible a ~1 cuenta)."
                                                                                    if self.refinar else "(correccion desactivada: el cero sigue siendo el final de carrera).")))
        self.hist.append(dict(t=time.time(), z_rel=z_rel, delta=delta, aplicado=bool(self.refinar))); self.guardar(); self.ultimo = res
        return res

    def guardar_ref(self, z_rel, cpp=0.0):
        self.ref = dict(z_rel=[int(x) for x in z_rel], cpp=float(cpp), fecha=time.strftime("%Y-%m-%d %H:%M:%S")); self.guardar()

    def borrar_ref(self):
        self.ref = None; self.guardar()

    def resumen(self):
        d = [h["delta"] for h in self.hist if h.get("delta") is not None]
        std = np.std(np.array(d, float), axis=0).round(1).tolist() if len(d) >= 3 else None
        return dict(ref=self.ref, n=len(self.hist), ultimo=self.ultimo, desviacion=std, tol=self.tol, refinar=self.refinar,
                    delta_hist=[h.get("delta") for h in self.hist[-12:]])


def aplicar_correccion(hw, res):
    """Tras el homing: si el indice Z da una correccion, se la manda a la STM32 con N (las cuentas pasan a valer -delta en el final de carrera)."""
    if res.get("estado") in ("ok",) and res.get("correccion") is not None and any(res["correccion"]):
        hw.poner_cero_enc(res["correccion"]); hw.estado(); return True
    return False


# --------------------------------------------------------------------------- calibracion del signo y de las cuentas por paso
def calibrar(hw, pasos=None, v_sps=None, seg_ms=20, tol_cpp=0.05, parar=lambda: False):
    """Mueve cada motor `pasos` pasos (hacia ABAJO: pasos negativos) en lazo abierto y mira las cuentas de su encoder.
    Devuelve dict(signo[3], cpp[3], cpp_nominal, ok, texto): `signo` es el signo que debe quedar en cada encoder del firmware (orden K): el que tiene
    ahora si las cuentas BAJAN al dar pasos negativos (como espera el firmware), el contrario si suben.  Las cuentas que lee ya llevan el signo puesto."""
    if pasos is None: pasos = round(hw.cfg.pasos_rev / 32)       # 11.25° del eje
    if v_sps is None: v_sps = hw.cfg.pasos_rev * 5 / 32         # completa la ida en 0.2 s
    cpp0 = hw.cfg.cpp; out = dict(signo=list(hw.cfg.enc_signo), cpp=[cpp0] * 3, cpp_nominal=cpp0, ok=True, texto="", mov=[0.0, 0.0, 0.0])
    if hw.lazo: hw.lazo_cerrado(False)
    hw._cmd("W 100000 0")                      # con un encoder al reves el vigilante del error de seguimiento pararia el robot (bien): aqui solo avisa
    try: return _calibrar(hw, pasos, v_sps, seg_ms, tol_cpp, parar, out, cpp0)
    finally: hw._cmd("W %d %d" % (hw.W, 1 if hw.W_para else 0))


def _calibrar(hw, pasos, v_sps, seg_ms, tol_cpp, parar, out, cpp0):
    ant = np.array(hw.cfg.enc_signo, float); avisos = []
    n = max(2, int(round(abs(pasos) / (v_sps * seg_ms / 1000.0))))
    for i in range(3):
        c0 = hw.encoders()["c"].copy(); p0 = hw.estado().copy()
        for k in range(1, n + 1):
            if parar(): break
            obj = p0.copy(); obj[i] = p0[i] - abs(pasos) * k / n
            hw.mover_pasos(obj, seg_ms); hw.esperar(seg_ms / 1000.0)
        hw.esperar(0.3); p1 = hw.estado().copy(); c1 = hw.encoders()["c"].copy()
        dp = float(p1[i] - p0[i]); dc = float(c1[i] - c0[i])
        out["mov"][i] = dc
        if abs(dp) < 5: avisos.append(f"el motor {i + 1} no se movio ({dp:.0f} pasos): revisa el driver"); out["ok"] = False; continue
        if abs(dc) < 3: avisos.append(f"el encoder {i + 1} no conto ({dc:.0f} cuentas con {dp:.0f} pasos): revisa A/B y la alimentacion de 5 V"); out["ok"] = False; continue
        s = 1 if dc * dp > 0 else -1                                # cuentas con el signo de fabrica del firmware
        out["signo"][i] = int(ant[i] * s)                           # signo que debe quedar en el firmware
        out["cpp"][i] = abs(dc) / abs(dp)
        if abs(out["cpp"][i] / cpp0 - 1) > tol_cpp:
            avisos.append(f"encoder {i + 1}: {out['cpp'][i]:.2f} cuentas/paso medidas y se esperaban {cpp0:.2f}: revisa los micropasos del DM556, la reduccion y las cuentas por vuelta (cpr)"); out["ok"] = False
        # vuelta suave al punto de partida
        for k in range(1, n + 1):
            obj = p1.copy(); obj[i] = p1[i] + (p0[i] - p1[i]) * k / n
            hw.mover_pasos(obj, seg_ms); hw.esperar(seg_ms / 1000.0)
        hw.esperar(0.3); hw.estado()
    hw.q = hw.pos.copy(); hw.v[:] = 0
    cambia = [int(a) != int(b) for a, b in zip(out["signo"], ant)]
    out["texto"] = (("Signos de los encoders: " + str(out["signo"]) + (" (cambian: " + ", ".join(str(i + 1) for i, c in enumerate(cambia) if c) + ")" if any(cambia) else " (bien)")) +
                    f". Cuentas por paso medidas: {[round(x, 2) for x in out['cpp']]} (nominal {cpp0:.2f})." + ("  AVISOS: " + " | ".join(avisos) if avisos else ""))
    return out


def guardar_calibracion(ruta, signo, cpp=None):
    try:
        os.makedirs(os.path.dirname(ruta) or ".", exist_ok=True)
        with open(ruta, "w", encoding="utf-8") as f: json.dump(dict(signo=[int(x) for x in signo], cpp_medido=cpp, fecha=time.strftime("%Y-%m-%d %H:%M:%S")), f, indent=1)
    except OSError: pass


def cargar_calibracion(ruta):
    try:
        with open(ruta, encoding="utf-8") as f: d = json.load(f)
        s = [int(x) for x in d.get("signo", [])]
        if len(s) == 3 and all(x in (1, -1) for x in s): return s
    except (OSError, ValueError, TypeError): pass
    return None
