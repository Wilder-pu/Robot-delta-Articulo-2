#!/usr/bin/env python3
"""Prueba de punta a punta del CONTROLADOR (Delta, el mismo que usa la tableta) con la STM32 emulada en tiempo real:
homing + indice Z guardado, cascada, setpoint p/v/a, trayectorias con los 3 controles, PARO, calibracion de encoders, paro por error de seguimiento.
python3 pruebas/probar_controlador.py   (~2 min)"""
import os
import sys
import json
import time
import shutil
import tempfile
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import controlador as C

OK = [0, 0]


def chk(cond, txt):
    OK[0 if cond else 1] += 1
    print(("  ok   " if cond else "  FALLA ") + txt)


class Banco:
    def __init__(self, **sim):
        self.tmp = tempfile.mkdtemp(prefix="delta_prueba_")
        self.d = C.Delta("sim", carpeta=self.tmp, tiempo_real=True, auto_homing=False)
        self.d.fisica_sim = dict(sim); self.d.iniciar()
        self.esperar(lambda: self.e().get("conectado"), 10, "conexion")

    def e(self): return self.d.estado()

    def esperar(self, cond, t=60.0, txt=""):
        t0 = time.time()
        while time.time() - t0 < t:
            try:
                if cond(): return True
            except (KeyError, TypeError): pass
            time.sleep(0.05)
        print(f"      (tiempo agotado esperando: {txt}; nota: {self.e().get('nota')})")
        return False

    def homing(self):
        self.d.accion("ena", "1"); time.sleep(0.3); self.d.accion("homing", "si")
        ok = self.esperar(lambda: self.e()["homed"] and not self.e()["ocupado"], 120, "homing"); time.sleep(0.2); return ok

    def sp(self, **kw):
        self.d.accion("sp_set", json.dumps(kw)); time.sleep(0.15)
        return self.esperar(lambda: self.e()["sp"] is not None and not self.e()["sp"]["activo"], 40, "setpoint")

    def tray(self, **kw):
        n0 = len(self.d.ensayos); self.d.accion("tray_iniciar", json.dumps(kw))
        self.esperar(lambda: self.e()["tray"]["estado"] in ("yendo", "corriendo"), 10, "inicio de la trayectoria")
        self.esperar(lambda: self.e()["tray"]["estado"] in ("fin", "cancelada"), 90, "fin de la trayectoria")
        time.sleep(0.2); return self.d.ensayos[-1] if len(self.d.ensayos) > n0 else None

    def cerrar(self):
        try: self.d.detener()
        finally: shutil.rmtree(self.tmp, ignore_errors=True)


def prueba_arranque_y_homing_z():
    print("[1] homing: el indice Z de los encoders se guarda como posicion de homing y se compara en los siguientes")
    b = Banco()
    try:
        b.d.enc_cfg["busca_z_pasos"] = round(b.d.cfg.pasos_rev / 8)
        b.d.homing_enc.refinar = True
        chk(b.homing(), "homing completado")
        e = b.e()
        chk(e["ctrl"] == "cascada" and e["cas"]["on"], f"control por defecto = CASCADA (activa: {e['cas']['on']})")
        chk(all(e["enc"]["z_vistos"]), f"vio el indice Z de los 3 encoders: z_rel = {e['enc']['z_rel']}")
        chk(e["enc"]["ref"] is not None and e["enc"]["ref"]["z_rel"] == e["enc"]["z_rel"], "la primera vez guarda la referencia de homing")
        chk(os.path.exists(os.path.join(b.tmp, "homing.json")), "datos/homing.json escrito")
        chk(e["imu"] is not None and e["imu"]["ok"], "IMU (simulada) lista")
        # segundo homing: se compara con la referencia
        b.d.accion("homing", "si"); b.esperar(lambda: not b.e()["homed"], 5, "inicio del 2o homing"); b.esperar(lambda: b.e()["homed"], 120, "2o homing"); time.sleep(0.2)
        h = b.d.homing_enc.ultimo
        chk(h is not None and h["estado"] == "ok" and max(abs(x) for x in h["delta"]) <= 3, f"2o homing: Z coincide con la referencia (delta = {h['delta']}) y se corrige el cero")
        chk(len(b.d.homing_enc.hist) == 2, "el historial guarda los dos homings")
        # una referencia absurda: no se corrige y se avisa
        b.d.homing_enc.ref["z_rel"] = [x + 500 for x in b.d.homing_enc.ref["z_rel"]]
        b.d.accion("homing", "si"); b.esperar(lambda: not b.e()["homed"], 5, "inicio del 3er homing"); b.esperar(lambda: b.e()["homed"], 120, "3er homing"); time.sleep(0.2)
        h = b.d.homing_enc.ultimo
        chk(h["estado"] == "fuera", "si el Z aparece muy lejos de la referencia NO corrige el cero y avisa: «" + h["texto"][:70] + "...»")
        b.d.accion("homing_guardar"); time.sleep(0.3)
        chk(b.d.homing_enc.ref["z_rel"] == list(b.d.hw.z_rel), "«Guardar este homing» reemplaza la referencia")
    finally:
        b.cerrar()


def prueba_setpoint():
    print("[2] setpoint del MPC: posicion, velocidad y aceleracion")
    b = Banco()
    try:
        b.homing()
        P = [0.0, 0.0, -250.0]
        chk(b.sp(p=P) and b.e()["sp"]["estado"] == "listo", f"ir al punto {P}: llega; error del efector {b.e()['sp']['err']} mm")
        chk(b.e()["sp"]["err"] is not None and b.e()["sp"]["err"] < 1.0, f"error final < 1 mm ({b.e()['sp']['err']})")
        # velocidad: x desde -30 a +30 con 60 mm/s durante 1 s
        b.sp(p=[-30.0, 0.0, -250.0]); b.sp(p=[-30.0, 0.0, -250.0], v=[60.0, 0.0, 0.0], dur=1.0)
        e = b.e(); real = e["cas"]["est"]
        chk(abs(real[0] - 30.0) < 2.5, f"v = 60 mm/s durante 1 s: la punta termina en x = {real[0]:.1f} mm (esperado +30)")
        # aceleracion: 100 mm/s2 durante 1 s -> 50 mm
        b.sp(p=[-30.0, 0.0, -250.0]); b.sp(p=[-30.0, 0.0, -250.0], a=[100.0, 0.0, 0.0], dur=1.0)
        real = b.e()["cas"]["est"]
        chk(abs(real[0] - 20.0) < 3.0, f"a = 100 mm/s2 durante 1 s: la punta termina en x = {real[0]:.1f} mm (esperado +20)")
        # setpoint indefinido con velocidad + Parar
        b.sp(p=[-30.0, 0.0, -250.0]); b.d.accion("sp_set", json.dumps(dict(p=[-30.0, 0.0, -250.0], v=[40.0, 0.0, 0.0]))); time.sleep(1.5)
        chk(b.e()["modo"] == "SETPOINT", "con velocidad sin duracion sigue en marcha (modo SETPOINT)")
        b.d.accion("sp_parar"); b.esperar(lambda: not b.e()["sp"]["activo"], 15, "parar")
        x_par = b.e()["cas"]["est"][0]
        chk(-30 < x_par < 60 and b.e()["cas"]["reposo"], f"«Parar» frena y se queda quieto en x = {x_par:.1f} mm")
        # fuera del espacio de trabajo: se rechaza y no se mueve
        antes = list(b.e()["cas"]["est"]); b.d.accion("sp_set", json.dumps(dict(p=[0, 0, -900.0]))); time.sleep(0.5)
        chk("espacio de trabajo" in b.e()["nota"] and np.allclose(antes, b.e()["cas"]["est"], atol=2.0), "un punto fuera del espacio de trabajo se rechaza («" + b.e()["nota"][:60] + "...»)")
        chk(b.e()["homed"] and not b.d.hw.paro_seg, "sin paro por error de seguimiento")
    finally:
        b.cerrar()


def prueba_trayectorias_y_comparacion():
    print("[3] trayectoria (circulo lento, 1 vuelta) con los TRES controles y la misma metrica")
    b = Banco()
    try:
        b.homing(); b.sp(p=[0, 0, -250.0])
        res = {}
        for ctrl in ("cascada", "mpc", "limitador"):
            b.d.accion("ctrl", ctrl); time.sleep(0.4)
            chk(b.e()["ctrl"] == ctrl, f"control = {ctrl}")
            b.sp(p=[0, 0, -250.0])
            r = b.tray(nombre="circulo_lento", reps=1)
            chk(r is not None and r["completo"], f"{ctrl}: circulo_lento completo ({r['n'] if r else 0} muestras)")
            if r: res[ctrl] = r; print(f"      {ctrl:10s} error del efector rms {r['rms_mm']:.2f} mm  max {r['max_mm']:.2f} mm  vibracion {r.get('vib_rms')}")
        chk(len(res) == 3, "los tres ensayos quedaron registrados")
        if len(res) == 3:
            chk(res["cascada"]["rms_mm"] < 2.0, f"cascada: rms {res['cascada']['rms_mm']:.2f} mm < 2")
            chk(all(np.isfinite([res[k]["rms_mm"] for k in res])), "las metricas de los tres son numeros validos")
        arch = [f for f in os.listdir(os.path.join(b.tmp, "ensayos"))]
        chk(sum(f.endswith(".csv") for f in arch) == 3 and sum(f.endswith(".json") for f in arch) == 3, f"CSV y JSON de cada ensayo en datos/ensayos ({len(arch)} archivos)")
        with open(os.path.join(b.tmp, "ensayos", sorted(f for f in arch if f.endswith(".csv"))[0]), encoding="utf-8") as f: cab = f.readline().strip().split(",")
        chk("err_mm" in cab and "est_x" in cab and "aimu_x" in cab, "el CSV trae referencia, encoders, estimado, aceleracion de la IMU y error")
        chk(b.d.lista_ensayos()["ensayos"][-1].get("plot") is not None, "el resultado trae los datos para graficar")
    finally:
        b.cerrar()


def prueba_paro_y_continuar():
    print("[4] PARO en plena trayectoria y despues el modo manual sigue funcionando")
    b = Banco()
    try:
        b.homing(); b.sp(p=[0, 0, -250.0])
        b.d.accion("tray_iniciar", json.dumps(dict(nombre="circulo_rapido", reps=1)))
        b.esperar(lambda: b.e()["tray"] and b.e()["tray"]["estado"] == "corriendo", 30, "empieza")
        time.sleep(1.0); b.d.accion("paro")
        b.esperar(lambda: b.e()["tray"]["estado"] == "cancelada", 5, "cancelada")
        time.sleep(0.6)
        e = b.e()
        chk(e["tray"]["estado"] == "cancelada" and e["modo"] != "TRAYECTORIA", f"el PARO cancela la trayectoria ({e['modo']})")
        chk(e["homed"] and not b.d.hw.paro_seg, "el robot sigue con homing y sin paro de seguridad")
        P0 = list(e["cas"]["est"]); b.d.accion("x+"); b.d.accion("x+"); time.sleep(1.5)
        P1 = b.e()["cas"]["est"]
        chk(P1[0] - P0[0] > 5.0, f"las flechas funcionan despues del PARO: x {P0[0]:.1f} -> {P1[0]:.1f} mm")
        chk(len(b.d.ensayos) >= 1 and not b.d.ensayos[-1]["completo"], "la pasada interrumpida se guarda como incompleta")
    finally:
        b.cerrar()


def prueba_calibrar_encoders():
    print("[5] calibrar encoders: encoder 2 montado al reves")
    b = Banco(esign=(1, -1, 1))
    try:
        b.d.cfg.enc_signo = (1, 1, 1)
        b.d.accion("ena", "1"); time.sleep(0.3)
        # con el signo equivocado el homing/Z se hace igual (lazo abierto); la calibracion lo corrige
        b.d.accion("homing", "si"); b.esperar(lambda: b.e()["homed"], 120, "homing"); time.sleep(0.2)
        b.d.accion("cal_enc"); b.esperar(lambda: not b.e()["ocupado"] and "signo" in b.e()["nota"].lower(), 60, "calibracion")
        time.sleep(0.3)
        chk(tuple(b.d.cfg.enc_signo) == (1, -1, 1), f"detecta el signo: {b.d.cfg.enc_signo}")
        chk(os.path.exists(os.path.join(b.tmp, "encoder.json")), "datos/encoder.json guardado")
        chk(not b.e()["homed"], "tras cambiar un signo pide repetir el homing")
        b.d.accion("homing", "si"); b.esperar(lambda: b.e()["homed"], 120, "2o homing"); time.sleep(0.3)
        r = b.sp(p=[10.0, -10.0, -250.0])
        chk(b.e()["sp"]["err"] is not None and b.e()["sp"]["err"] < 1.0, f"con el signo calibrado la cascada funciona: error {b.e()['sp']['err']} mm")
    finally:
        b.cerrar()


def prueba_paro_por_seguimiento():
    print("[6] un motor se atasca: paro por error de seguimiento y se recupera con otro homing")
    b = Banco()
    try:
        b.homing(); b.sp(p=[0, 0, -250.0])
        emu = b.d.enlace._emu; emu.bloqueo[0] = emu.motor[0] - 3                       # el motor 1 se atasca: no puede bajar mas
        b.d.accion("sp_set", json.dumps(dict(p=[0.0, 0.0, -300.0])))                   # ... y la punta tiene que bajar
        b.esperar(lambda: not b.e()["homed"], 15, "paro por seguimiento")
        e = b.e()
        chk(not e["homed"] and "SEGUIMIENTO" in e["nota"].upper(), f"se detiene y avisa: «{e['nota'][:70]}...»")
        emu.bloqueo[0] = -1e18                                                        # se libera
        chk(b.homing(), "tras liberar el motor, el homing vuelve a funcionar")
        chk(b.sp(p=[0, 0, -250.0]) and b.e()["sp"]["err"] < 1.0, "y la cascada vuelve a seguir el setpoint")
    finally:
        b.cerrar()


def prueba_parametros():
    print("[7] cambiar pesos del MPC y ganancias de los lazos de los motores")
    b = Banco()
    try:
        b.homing()
        b.d.accion("cas_set", json.dumps(dict(wv=4.0, vmax=250, amax=2000, usar_imu=False))); time.sleep(0.3)
        c = b.e()["cas"]["par"]
        chk(c["wv"] == 4.0 and c["vmax"] == 250 and c["amax"] == 2000 and c["usar_imu"] is False, f"parametros del MPC aplicados: wv {c['wv']}, vmax {c['vmax']}, amax {c['amax']}, usar_imu {c['usar_imu']}")
        b.d.accion("cas_set", json.dumps(dict(vmax=99999))); time.sleep(0.3)
        chk(b.e()["cas"]["par"]["vmax"] <= 800, "un valor absurdo se recorta al rango permitido")
        b.d.accion("ganancias", json.dumps(dict(kpp=30, kpv=0.6, kiv=6))); time.sleep(0.4)
        g = b.e()["enc"]["gan"]
        chk(abs(g["kpp"] - 30) < 1e-6 and abs(g["kpv"] - 0.6) < 1e-6 and abs(g["kiv"] - 6) < 1e-6, f"ganancias de los lazos en la STM32: kpp {g['kpp']}, kpv {g['kpv']}, kiv {g['kiv']}")
        chk(os.path.exists(os.path.join(b.tmp, "cascada.json")), "datos/cascada.json guardado (sobrevive al reinicio)")
        b.sp(p=[0, 0, -250.0]); chk(b.e()["sp"]["err"] < 1.0, "sigue funcionando con los nuevos valores")
    finally:
        b.cerrar()


def prueba_pick_and_place_con_cascada():
    print("[8] el pick & place (ventosa) sigue funcionando con la cascada como control")
    b = Banco()
    try:
        b.homing(); b.sp(p=[30.0, 20.0, -270.0]); b.d.accion("pp_guardar", "recoge"); time.sleep(0.3)
        chk(b.d.pp.listo("recoge"), "punto de recogida enseñado con la punta quieta (la cascada informa que esta en reposo)")
        b.sp(p=[-30.0, -20.0, -270.0]); b.d.accion("pp_guardar", "deja"); time.sleep(0.3)
        chk(b.d.pp.listo("deja"), "punto de deposito enseñado")
        b.d.accion("pp_set", json.dumps(dict(ciclos=2, todas=False))); time.sleep(0.2)
        b.d.accion("pp_iniciar"); t0 = time.time()
        b.esperar(lambda: b.e()["pp"]["estado"] in ("fin", "error"), 120, "pick & place")
        pp = b.e()["pp"]; print(f"      pick & place: estado {pp['estado']}, {pp['hechos']} ciclo(s) en {time.time() - t0:.1f} s; mensaje: {pp['msg']}")
        chk(pp["estado"] == "fin" and pp["hechos"] == 2, f"2 ciclos completos (estado {pp['estado']}, hechos {pp['hechos']})")
        chk(not b.e()["vent"]["sujeta"] and not b.d.hw.paro_seg, "termina con la ventosa suelta y sin paro de seguridad")
        P = b.e()["cas"]["est"]; print(f"      punta al final: {P}")
    finally:
        b.cerrar()


if __name__ == "__main__":
    for f in (prueba_arranque_y_homing_z, prueba_setpoint, prueba_trayectorias_y_comparacion, prueba_paro_y_continuar, prueba_calibrar_encoders, prueba_paro_por_seguimiento, prueba_parametros, prueba_pick_and_place_con_cascada):
        try: f()
        except Exception:
            import traceback; traceback.print_exc(); OK[1] += 1; print("  FALLA (excepcion en la prueba)")
    print(f"\n{OK[0]} bien, {OK[1]} fallas")
    sys.exit(1 if OK[1] else 0)
