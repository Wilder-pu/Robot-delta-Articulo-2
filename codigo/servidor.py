#!/usr/bin/env python3
"""Delta · Raspberry Pi 5 + STM32:  servidor del visor web para la tableta.

  python3 servidor.py                          # busca la placa STM32 sola (/dev/ttyACM0), escucha solo en este equipo (127.0.0.1:8765)
  python3 servidor.py --red                    # escucha en la red local (la tableta abre http://IP-de-la-Pi:8765/?t=CLAVE)
  python3 servidor.py --puerto sim             # STM32 EMULADO: todo funciona sin hardware (para probar la pantalla)
  python3 servidor.py --puerto /dev/ttyACM0 --lapiz 45 --ctrl cascada

La primera línea que imprime es la dirección (con la clave) que hay que abrir en el navegador de la tableta.
CON HOMING AUTOMÁTICO ACTIVADO: al conectar con la STM32 (sus pines ya configurados; los drivers DM556 siguen DESHABILITADOS por el pin ENA) espera unos segundos
para que energices los DM556, los habilita y hace el homing SOLO (los brazos suben hasta los finales de carrera: zona despejada). PARO lo cancela.
En esta configuración el homing automático está desactivado y el robot no se mueve hasta que pulses «Hacer homing» en la pestaña Mover.
Tu configuración de hardware está en robot_config.json (pasos/rev, signo, velocidades, arranque ...); las opciones de abajo mandan sobre él.
"""
import os
import sys
import time
import signal
import argparse

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)


def leer_args(argv=None):
    p = argparse.ArgumentParser(description="Visor web del Delta para la tableta (Raspberry Pi 5 + STM32).", epilog=__doc__.split("La primera")[0],
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--puerto", default="auto", help="puerto serie de la STM32: auto | /dev/ttyACM0 | /dev/delta_stm32 | sim (emulado). Def.: auto")
    p.add_argument("--red", action="store_true", help="escuchar en toda la red local (tableta por Wi-Fi). Sin esto solo este equipo / túnel SSH")
    p.add_argument("--web-puerto", type=int, default=8765, help="puerto del servidor web (def. 8765)")
    p.add_argument("--clave", help="clave de acceso (def.: se genera una y se guarda en datos/token.txt)")
    p.add_argument("--datos", help="carpeta de datos (ajustes, pick & place enseñado, clave). Def.: ./datos")
    p.add_argument("--sin-homing-auto", action="store_true", help="NO hacer el homing solo al conectar (opción de robot_config.json → «arranque»)")
    p.add_argument("--espera-potencia", type=float, help="segundos de espera para que energices los DM556 antes del homing automático (def.: robot_config.json, 20)")
    g = p.add_argument_group("robot (mandan sobre robot_config.json)")
    g.add_argument("--lapiz", type=float, help="longitud de la herramienta (lápiz o ventosa) desde el TCP hasta la punta [mm]")
    g.add_argument("--ctrl", choices=["cascada", "mpc", "limitador"], help="control: cascada (MPC del efector con encoders + IMU -> PD/PI de los motores; def.), mpc (articular) o limitador")
    g.add_argument("--micropaso", type=float, help="factor de micropasos (para este robot usa 25000 pasos/rev en los DM556)")
    g.add_argument("--pasos-rev", type=int, help="pasos por vuelta del driver")
    g.add_argument("--reduccion", type=float); g.add_argument("--signo", type=int, nargs=3); g.add_argument("--home-deg", type=float)
    g.add_argument("--vmax", type=float, help="velocidad articular máx. [deg/s]"); g.add_argument("--amax", type=float, help="aceleración articular máx. [deg/s^2]")
    g.add_argument("--sin-tope", action="store_true", help="el sensor no es tope mecánico (no limita el ángulo máximo hacia arriba)")
    p.add_argument("--abrir", action="store_true", help="abrir el navegador de esta máquina con la página")
    return p.parse_args(argv)


def main(argv=None):
    a = leer_args(argv)
    carpeta = os.path.abspath(a.datos) if a.datos else os.path.join(AQUI, "datos")
    os.makedirs(carpeta, exist_ok=True)
    import delta_fisico as fis
    import controlador as C
    import web
    D = fis.robot_defaults()
    cfg = fis.Config(pasos_rev=fis.pasos_rev_de(a.micropaso, a.pasos_rev, D), reduccion=a.reduccion if a.reduccion else D.get("reduccion", 1.0),
                     signo=tuple(a.signo) if a.signo else tuple(D.get("signo", (-1, -1, -1))), vmax_dps=a.vmax if a.vmax else D.get("vmax", 90.0),
                     amax_dps2=a.amax if a.amax else D.get("amax", 400.0), home_deg=a.home_deg if a.home_deg is not None else D.get("home_deg", 0.0), tope=not a.sin_tope)
    ajustes = C.Ajustes(); ajustes.lapiz = float(D.get("lapiz_mm", 0.0))
    try:
        import json
        with open(os.path.join(carpeta, "ajustes.json"), encoding="utf-8") as f: ajustes.de_dict(json.load(f))
    except (OSError, ValueError):
        pass
    if a.lapiz is not None: ajustes.lapiz = a.lapiz
    if a.ctrl: ajustes.ctrl = a.ctrl
    arr = D.get("arranque", {}) or {}
    auto = bool(arr.get("homing_auto", False)) and not a.sin_homing_auto
    d = C.Delta(a.puerto, carpeta=carpeta, ajustes=ajustes, cfg=cfg, tiempo_real=True, auto_homing=auto,
                arranque=({"espera_potencia_s": a.espera_potencia} if a.espera_potencia is not None else None))
    srv = web.ServidorWeb(d, puerto=a.web_puerto, red=a.red, token=a.clave)
    d.iniciar()
    print("\n" + "=" * 78)
    print(f"Delta · visor web {C.VERSION}   robot: {a.puerto}   pasos/rev {cfg.pasos_rev}   control {ajustes.ctrl.upper()}   lápiz {ajustes.lapiz:g} mm")
    print("ABRE EN LA TABLETA (una de estas):")
    for u in srv.urls(): print("    " + u)
    if not a.red:
        print("    (solo este equipo: desde la tableta por SSH usa  ssh -L %d:127.0.0.1:%d usuario@IP-de-la-Pi  y abre la dirección de arriba en la tableta)" % (srv.puerto, srv.puerto))
    else:
        print("    OJO: escucha en toda la red; quien tenga la dirección (lleva una clave) puede mover el robot. Úsalo en una red de confianza.")
    if auto: print(f"HOMING AUTOMÁTICO: al conectar con la STM32 espera {d.arr_cfg['espera']:g} s (energiza los DM556) y los brazos suben solos a los finales de carrera.")
    else: print("Homing automático DESACTIVADO: el robot no se mueve hasta que pulses «Hacer homing» (pestaña Mover).")
    print("Ctrl+C para salir (los motores se paran al cerrar).")
    print("=" * 78 + "\n", flush=True)
    if a.abrir:
        try:
            import webbrowser; webbrowser.open(srv.urls()[0])
        except Exception:
            pass
    parar = {"v": False}
    signal.signal(signal.SIGTERM, lambda *x: parar.__setitem__("v", True))
    try:
        while not parar["v"]: time.sleep(0.3)
    except KeyboardInterrupt:
        pass
    print("\nCerrando ...")
    srv.cerrar(); d.detener()
    return 0


if __name__ == "__main__":
    sys.exit(main())
