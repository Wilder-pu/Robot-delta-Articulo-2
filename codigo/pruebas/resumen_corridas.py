"""Tabla de corridas: contorno (encoders y cámara), vibración de la IMU (std XYZ), retraso y error máximo de motor. Uso: resumen_corridas.py DIR..."""
import glob, json, sys
import numpy as np
for base in sys.argv[1:]:
    for d in sorted(glob.glob(base + "/*/resumen.json")):
        d = d[:-len("/resumen.json")]
        r = json.load(open(d + "/resumen.json"))
        m = np.genfromtxt(d + "/imu.csv", delimiter=",", names=True); s = np.genfromtxt(d + "/seguimiento.csv", delimiter=",", names=True)
        ref = np.genfromtxt(d + "/referencia.csv", delimiter=",", names=True); dur = r["trayectoria"]["duracion_s"]
        k = (m["t_s"] > 0) & (m["t_s"] < dur); q = (s["t_s"] > 0.1) & (s["t_s"] < dur)
        t = s["t_s"][q]
        e = lambda l: np.sqrt(np.mean(sum((np.interp(t - l, ref["t_s"], ref[f"{x}_mm"]) - s[f"enc_{x}_mm"][q]) ** 2 for x in "xy")))
        ls = np.arange(-0.1, 0.101, 0.002); l = ls[int(np.argmin([e(x) for x in ls]))]
        x = json.load(open(d + "/metricas.json")) if __import__("os").path.exists(d + "/metricas.json") else r
        cam = (x.get("contorno_camara_mm") or {}).get("rms"); fk = (x.get("contorno_fk_mm") or {}).get("rms")
        vib = np.sqrt(sum(m[f"a{c}_m_s2"][k].std() ** 2 for c in "xyz"))
        print(f"{d.split('/')[-1]:7s} {r['controlador']:12s} {r['trayectoria']['figura']:10s} {r['trayectoria']['velocidad_mm_s']:4.0f} {r['estado']:10s} contorno enc {fk} cam {cam}  temporal {e(0):.3f}  retraso {l*1000:+.0f}ms  vib {vib:.2f}  emax {max(np.abs(s[f'e{i}'][q]).max() for i in (1,2,3)):.0f}")
