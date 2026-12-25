"""Demostración: corre corrida_art2 con los mismos argumentos y publica ~10 veces por segundo encoders, IMU y cámara
para visor_demo.py (proceso aparte). No es parte del experimento: la publicación añade carga a la Pi."""
import json, os, sys, threading, time
from pathlib import Path
import cv2
import corrida_art2
import corrida, robot, vision as V

VIVO = Path("/dev/shm/demo_vivo"); VIVO.mkdir(exist_ok=True)
for f in VIVO.iterdir(): f.unlink()
obj = {}

def capturar(clase, nombre):
    original = clase.__init__
    def init(self, *a, **k):
        original(self, *a, **k); obj[nombre] = self
    clase.__init__ = init

capturar(robot.SesionRobot, "ses"); capturar(V.Camara, "cam")

def publicar():
    while True:
        time.sleep(0.1)
        try:
            if (VIVO / "PARAR").exists() and "ses" in obj:
                obj["ses"].parar(); (VIVO / "PARAR").unlink()
            cam = obj.get("cam")
            if cam is not None:
                f, _ = cam.ultimo()
                if f is not None:
                    cv2.imwrite(str(VIVO / "tmp.ppm"), cv2.resize(f, (480, 270))); os.replace(VIVO / "tmp.ppm", VIVO / "frame.ppm")
            r = getattr(getattr(obj.get("ses"), "comp", None), "_registro", None)
            if r is None: continue
            seg = list(r.seguimiento); imu = list(r.imu_cruda)[-600:]
            e = dict(id=r.id, ref=[s[1:3] for s in seg], enc=[s[4:6] for s in seg], t=[s[0] for s in seg],
                     imu=[[t, *map(float, a)] for t, a in imu])
            (VIVO / "tmp.json").write_text(json.dumps(e, default=float)); os.replace(VIVO / "tmp.json", VIVO / "estado.json")
        except Exception as ex:
            print("visor:", ex, flush=True)

threading.Thread(target=publicar, daemon=True).start()
corrida.main()
