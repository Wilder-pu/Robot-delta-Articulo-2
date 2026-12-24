#!/usr/bin/env python3
"""Diagnóstico de la instalación en la Raspberry Pi 5 (NO mueve el robot).

  python3 diagnostico.py                 # revisa Python, numpy, pyserial, permisos del puerto, red y velocidad de cálculo
  python3 diagnostico.py --puerto auto   # además habla con la STM32: banner, versión, opciones (ENA, ventosa) y estado de los finales de carrera (solo lecturas)
  python3 diagnostico.py --puerto /dev/ttyACM0 --sin-velocidad

Cada línea empieza con  ok  /  AVISO  /  FALLA  y dice qué hacer cuando algo no está bien.
"""
import os
import sys
import time
import shutil
import tempfile
import platform
import argparse
AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)

N = dict(ok=0, aviso=0, falla=0)


def r(nivel, txt, ayuda=""):
    N[nivel] += 1
    print(f"  {nivel.upper() if nivel != 'ok' else 'ok':<6} {txt}" + (f"\n         -> {ayuda}" if ayuda and nivel != "ok" else ""))


def main():
    ap = argparse.ArgumentParser(description="Diagnóstico de la instalación (no mueve el robot).")
    ap.add_argument("--puerto", help="auto | /dev/ttyACM0 | ...: también prueba la comunicación con la STM32 (solo lecturas)")
    ap.add_argument("--sin-velocidad", action="store_true", help="no medir la velocidad de cálculo (tarda unos 10 s)")
    ap.add_argument("--web-puerto", type=int, default=8765)
    a = ap.parse_args()

    print("== sistema ==")
    v = sys.version_info
    print(f"  {platform.system()} {platform.machine()}  ·  Python {v.major}.{v.minor}.{v.micro}  ·  {platform.node()}")
    try:
        with open("/proc/device-tree/model", "rb") as f: print("  " + f.read().decode(errors="ignore").strip("\x00 \n"))
    except OSError:
        pass
    r("ok" if v >= (3, 9) else "falla", f"Python {v.major}.{v.minor}", "hace falta Python 3.9 o más (Raspberry Pi OS Bookworm trae 3.11)")
    try:
        import numpy
        r("ok", f"numpy {numpy.__version__}")
    except ImportError:
        r("falla", "falta numpy", "sudo apt install python3-numpy")
    try:
        import serial
        r("ok", f"pyserial {serial.__version__}")
    except ImportError:
        r("falla", "falta pyserial", "sudo apt install python3-serial")
    faltan = [n for n in ("visor.html", "robot_config.json", "controlador.py", "web.py", "servidor.py", "cinematica.py", "delta_fisico.py", "mpc_delta.py",
                          "limites.py", "enlace.py", "pickplace.py", "cascada.py", "mpc_efector.py", "estimador.py", "encoders.py", "imu_bno055.py",
                          "trayectorias.py", "emu_fw4.py") if not os.path.isfile(os.path.join(AQUI, n))]
    r("ok" if not faltan else "falla", "archivos del programa completos" if not faltan else "faltan archivos: " + ", ".join(faltan), "vuelve a copiar la carpeta completa a la Raspberry")

    print("== permisos y puerto serie ==")
    if platform.system() == "Linux":
        try:
            import grp
            gid = grp.getgrnam("dialout").gr_gid
            ok_g = gid in os.getgroups() or os.geteuid() == 0
            r("ok" if ok_g else "falla", "el usuario puede usar los puertos serie (grupo dialout)" if ok_g else "el usuario NO está en el grupo dialout",
              "sudo usermod -aG dialout $USER   y cierra la sesión / reinicia (el cambio no vale hasta volver a entrar)")
        except (ImportError, KeyError):
            r("aviso", "no pude comprobar el grupo dialout")
    from enlace import listar_puertos, puerto_auto
    ps = listar_puertos()
    for q in ps: print(f"  puerto: {q['dispositivo']:<16} {q['vid_pid'] or '-':<10} {q['descripcion']}")
    if not ps: print("  (ningún puerto serie visible)")
    p_auto = puerto_auto()
    r("ok" if p_auto else "aviso", f"placa STM32 encontrada: {p_auto}" if p_auto else "no veo ninguna placa STM32",
      "conecta el cable USB de la STM32 a la Raspberry (USB-C de la placa); si ya está, mira «lsusb» (debe aparecer 0483:5740 STMicroelectronics)")
    if p_auto and p_auto != "/dev/delta_stm32" and os.path.exists("/dev") and not os.path.exists("/dev/delta_stm32") and platform.system() == "Linux":
        r("aviso", "no está la regla udev (/dev/delta_stm32)", "es opcional; con instalacion/instalar.sh se instala y evita que ModemManager moleste a la placa")
    if platform.system() == "Linux":
        mm = shutil.which("systemctl") and os.popen("systemctl is-active ModemManager 2>/dev/null").read().strip()
        if mm == "active": r("aviso", "ModemManager está activo y puede mandar comandos AT a la STM32 al conectarla", "instalacion/instalar.sh añade la regla udev que lo evita (ID_MM_DEVICE_IGNORE)")

    print("== IMU BNO055 (I2C, solo lectura) ==")
    if platform.system() == "Linux":
        import json
        try:
            with open(os.path.join(AQUI, "robot_config.json"), encoding="utf-8") as f: ic = (json.load(f).get("imu", {}) or {})
        except (OSError, ValueError): ic = {}
        if not ic.get("activa", True): r("ok", "IMU desactivada en robot_config.json (la cascada usa solo los encoders)")
        else:
            bus = int(ic.get("bus", 1)); dev = f"/dev/i2c-{bus}"
            if not os.path.exists(dev): r("aviso", f"no existe {dev}: el I2C no está activado", "sudo raspi-config -> Interface Options -> I2C -> Yes, y en /boot/firmware/config.txt:  dtparam=i2c_arm=on,i2c_arm_baudrate=50000  (reinicia)")
            else:
                try:
                    import imu_bno055 as IMU
                    d0 = ic.get("direccion", "0x28"); d0 = int(d0, 0) if isinstance(d0, str) else int(d0)
                    chip = IMU.BusI2C(bus, d0).leer(0x00, 1)[0]
                    r("ok" if chip == 0xA0 else "aviso", f"BNO055 responde en {dev}, dirección 0x{d0:02X} (CHIP_ID 0x{chip:02X})" if chip == 0xA0 else f"algo responde en 0x{d0:02X} pero el CHIP_ID es 0x{chip:02X} (el del BNO055 es 0xA0)",
                      "revisa el cableado SDA/SCL y que PS0/PS1 estén a GND (modo I2C)")
                except Exception as ex:
                    r("aviso", f"el BNO055 no responde ({ex})", "VIN al pin 1 (3V3), GND al pin 6, SDA al pin 3, SCL al pin 5; ADR a GND = 0x28 (a 3V3 = 0x29); baja el reloj del bus: i2c_arm_baudrate=50000. Sin IMU la cascada funciona con los encoders solos.")
    else: print("  (no es Linux: se omite)")

    print("== red ==")
    import socket
    from web import direcciones_lan
    ips = direcciones_lan()
    r("ok" if ips else "aviso", ("direcciones de la Raspberry: " + ", ".join(ips)) if ips else "no tiene dirección de red (solo se podrá usar la pantalla de la propia Raspberry)",
      "la tableta se conecta al Wi-Fi propio de la Raspberry (red DELTA-ROBOT, 10.42.0.1): mira  ./instalacion/punto_acceso.sh estado  (si aún no reiniciaste tras instalar, el Wi-Fi todavía no es punto de acceso)")
    s = socket.socket(); s.settimeout(0.5)
    try:
        libre = s.connect_ex(("127.0.0.1", a.web_puerto)) != 0
    finally:
        s.close()
    r("ok" if libre else "aviso", f"el puerto web {a.web_puerto} está libre" if libre else f"el puerto {a.web_puerto} ya está en uso", "¿ya hay un servidor Delta corriendo? (systemctl status delta-rpi5) — el nuevo usaría el siguiente puerto libre")

    if not a.sin_velocidad:
        print("== velocidad de cálculo (STM32 emulada; el ciclo de control es de 20 ms) ==")
        try:
            tmp = tempfile.mkdtemp(prefix="delta_diag_")
            import numpy as np
            import controlador as C
            t0 = time.time(); d = C.Delta("sim", carpeta=tmp, tiempo_real=False); d.a.lapiz = 0.0; d._conectar("sim")
            d.accion("ena", "1"); d.accion("homing", "si")                   # la STM32 (también la emulada) arranca con los drivers DESHABILITADOS: primero ENA, luego el homing
            for _ in range(3): d._ciclo()
            if not d.homed: raise RuntimeError("el homing de la STM32 emulada no terminó; no se puede medir el ciclo de control")
            print(f"  homing + espacio de trabajo: {time.time() - t0:.1f} s")
            d.accion("paso", "5")
            for _ in range(8):
                d.accion("z-")
                for _ in range(120):
                    if d._ciclo(): d.hw.esperar(C.DTC)
            tiempos = []
            for i in range(300):                                              # la punta recorre un cuadrado con las flechas (modo manual, MPC)
                if i % 15 == 0: d.accion(("x+", "y+", "x-", "y-")[(i // 15) % 4])
                t = time.perf_counter(); dormir = d._ciclo(); tiempos.append(1e3 * (time.perf_counter() - t))
                if dormir: d.hw.esperar(C.DTC)
            tm = np.array(tiempos)
            print(f"  ciclo de control con MPC (IK + MPC + paso): media {tm.mean():.1f} ms, p95 {np.percentile(tm, 95):.1f} ms, máx {tm.max():.1f} ms  ({len(tm)} ciclos)")
            if np.percentile(tm, 95) < 12: r("ok", "sobra velocidad: el MPC cabe holgado en los 20 ms")
            elif np.percentile(tm, 95) < 18: r("aviso", "el MPC va justo en los 20 ms", "cierra otros programas o usa --ctrl limitador")
            else: r("falla", "el MPC no llega a los 20 ms", "usa --ctrl limitador (sin MPC) o baja la velocidad")
            d.detener(); shutil.rmtree(tmp, ignore_errors=True)
        except Exception as e:
            import traceback
            r("falla", f"no pude medir la velocidad: {e}", traceback.format_exc(limit=3))

    if a.puerto:
        print("== comunicación con la STM32 (solo lecturas: V, ?, F, I) ==")
        puerto = p_auto if a.puerto == "auto" else a.puerto
        if not puerto: r("falla", "no hay puerto que probar");
        else:
            from enlace import EnlaceSerie, ErrorEnlace
            try:
                ev = []
                e = EnlaceSerie(puerto, al_evento=ev.append)
                r("ok" if e.banner else "aviso", f"banner: «{e.banner}»" if e.banner else "la placa no mandó el banner «listo ...» al abrir el puerto",
                  "¿firmware cargado? Mira el LEEME de la STM32 (comprueba en V que aparezca DELTA-FW 4 y spr=25000)")
                for cmd in ("V", "?", "F", "I"):
                    try: print(f"  {cmd:<2} -> {e.io(cmd, 1.0)}")
                    except TimeoutError: print(f"  {cmd:<2} -> (sin respuesta)")
                resp = e.io("V", 1.0)
                r("ok" if resp.startswith("DELTA-FW") else "falla", f"V: {resp}", "el firmware no es el del Delta o el protocolo es otro")
                toks = resp.split()
                r("ok" if "ena=1" in toks else "aviso", "el firmware maneja el pin ENA de los 3 drivers" if "ena=1" in toks else "este firmware NO maneja el pin ENA",
                  "en delta_stm32f4ve.ino pon USE_ENABLE_PIN 1 y vuelve a cargarlo (sin ENA los drivers quedan siempre habilitados)")
                r("ok" if "vent=1" in toks else "aviso", "el firmware maneja la ventosa (bomba + electroválvula)" if "vent=1" in toks else "este firmware NO trae la ventosa",
                  "en delta_stm32f4ve.ino pon USE_VENTOSA 1 y vuelve a cargarlo (sin eso no hay pick & place)")
                r("ok" if "enc=1" in toks else "aviso", "el firmware lee los 3 encoders (GHST58-6G2000BMP526) y trae el lazo cerrado" if "enc=1" in toks else "este firmware NO tiene encoders / lazo cerrado: la cascada no estará disponible (se usa el MPC articular)",
                  "carga delta_stm32f4ve.ino 4 con USE_ENCODER 1 (cableado en CABLEADO_ENCODERS.md)")
                if "enc=1" in toks:
                    try:
                        q = e.io("Q", 1.0).split()                                  # Q: cuentas de los 3 encoders (solo lectura)
                        print("  Q  -> " + " ".join(q) + "   (cuentas de los encoders; giran el eje del motor con la mano y deben cambiar; con los motores quietos no)")
                    except TimeoutError: print("  Q  -> (sin respuesta)")
                if "vent=1" in toks:
                    est = e.io("?", 1.0).split()                  # st x y z libres activo homed vacios ena bomba valvula
                    if len(est) > 10 and (est[9] == "1" or est[10] == "1"):
                        r("aviso", f"la bomba o la válvula están ACTIVAS al conectar (bomba={est[9]} válvula={est[10]})",
                          "debería arrancar con la bomba apagada y la válvula cerrada: revisa BOMBA_ACTIVO / VALVULA_ACTIVO y la resistencia de pull-down de la compuerta del MOSFET (ver CABLEADO)")
                    elif len(est) > 10: r("ok", "al conectar: bomba apagada y válvula cerrada (estado seguro)")
                if "ena=1" in toks:
                    est = e.io("?", 1.0).split()
                    if len(est) > 8: r("ok" if est[8] == "1" else "aviso", "al conectar: drivers habilitados (motores sujetando)" if est[8] == "1" else "al conectar los drivers están DESHABILITADOS (motores libres)",
                                       "pulsa «Sujetar motores» en la tableta (o E 1) antes del homing")
                print("  (Para probar de verdad ENA y la ventosa, con los motores sin carga:  python3 delta_fisico.py --puerto auto --ena   y   --ventosa)")
                fc = e.io("F", 1.0)
                print("  Finales de carrera (F): " + fc + "   (1 = presionado; en reposo deben ser 0 0 0; si alguno sale 1 con el brazo libre, revisa el cableado / la lógica NC-NA)")
                e.cerrar()
            except (ErrorEnlace, OSError) as ex:
                r("falla", f"no pude abrir {puerto}: {ex}")
    print(f"\nRESUMEN: {N['ok']} ok, {N['aviso']} avisos, {N['falla']} fallas")
    return 0 if N["falla"] == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
