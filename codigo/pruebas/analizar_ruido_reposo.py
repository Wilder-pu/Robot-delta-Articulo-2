"""Analiza una carpeta de `ruido_reposo.py`: ruido de la cámara (px y mm) y de los encoders (cuentas y grados) por repetición.
Salida: DIR/resultado.json y DIR/ruido_reposo.png (si hay matplotlib). Usar con el venv de análisis:
    ~/.local/share/delta-analisis/venv/bin/python -I analizar_ruido_reposo.py DIR
Conversión px→mm: homografía de `00_base_comun/calibracion_camara/xy/modelo_xy.json` a la altura de `z_cmd` (escala local: jacobiano en el punto medio).
"""
import csv
import json
from pathlib import Path
import sys

import numpy as np

RAIZ = Path(__file__).resolve().parents[2]
MODELO = RAIZ / "00_base_comun/calibracion_camara/xy/modelo_xy.json"


def interpolar_H(modelo, z):
    zs = np.array(modelo["z_tcp_fk"], float)
    Hs = [np.array(modelo["H_px_a_mm_fk"][f"{k:g}"]) for k in zs]
    j = int(np.clip(np.searchsorted(zs, z) - 1, 0, len(zs) - 2))
    u = (z - zs[j]) / (zs[j + 1] - zs[j])
    return (1 - u) * Hs[j] + u * Hs[j + 1]


def px_a_mm(H, uv):
    p = np.c_[uv, np.ones(len(uv))] @ H.T
    return p[:, :2] / p[:, 2:3]


def allan(y, dt, taus):
    """Desviación de Allan (de la media de bloques) de una serie muestreada a dt."""
    out = []
    for tau in taus:
        m = int(round(tau / dt))
        n = len(y) // m
        if n < 4:
            continue
        b = y[:n * m].reshape(n, m).mean(1)
        out.append((m * dt, float(np.sqrt(0.5 * np.mean(np.diff(b) ** 2)))))
    return out


def leer(ruta):
    with ruta.open() as f:
        return list(csv.DictReader(f))


def main():
    d = Path(sys.argv[1]).resolve()
    meta = json.loads((d / "meta.json").read_text())
    H = interpolar_H(json.loads(MODELO.read_text()), meta.get("z_cmd", -350.0))
    res, curvas = [], {}
    for rep in sorted(d.glob("rep_*")):
        r = {"rep": rep.name}
        fc = leer(rep / "camara.csv")
        t = np.array([float(x["t_unix_s"]) for x in fc])
        ok = np.array([x["u_px"] != "" for x in fc])
        r.update(cuadros=len(fc), deteccion_pct=round(100 * ok.mean(), 2), fps=round((len(t) - 1) / (t[-1] - t[0]), 2),
                 jitter_dt_ms=round(1000 * float(np.std(np.diff(t))), 2))
        if ok.sum() > 10:
            uv = np.array([[float(x["u_px"]), float(x["v_px"])] for x, o in zip(fc, ok) if o])
            tt = t[ok]
            mm = px_a_mm(H, uv)
            c = uv - uv.mean(0)
            cm = mm - mm.mean(0)
            r.update(std_u_px=float(uv[:, 0].std()), std_v_px=float(uv[:, 1].std()),
                     std_x_mm=float(cm[:, 0].std()), std_y_mm=float(cm[:, 1].std()),
                     rms_2d_mm=float(np.sqrt((cm ** 2).sum(1).mean())), p95_2d_mm=float(np.percentile(np.hypot(*cm.T), 95)),
                     max_2d_mm=float(np.hypot(*cm.T).max()),
                     deriva_mm_por_min=[float(np.polyfit(tt - tt[0], cm[:, k], 1)[0] * 60) for k in (0, 1)],
                     allan_x_mm=allan(cm[:, 0], float(np.median(np.diff(tt))), [.1, .3, 1, 3, 10]))
            curvas[rep.name + "_cam"] = (tt - tt[0], cm)
        if (rep / "encoders.csv").exists():
            fe = leer(rep / "encoders.csv")
            te = np.array([float(x["t_unix_s"]) for x in fe])
            c = np.array([[float(x[k]) for k in ("c1", "c2", "c3")] for x in fe])
            r.update(hz_enc=round((len(te) - 1) / (te[-1] - te[0]), 1), media_cuentas=c.mean(0).round(2).tolist(),
                     std_cuentas=c.std(0).round(3).tolist(), pico_a_pico_cuentas=(c.max(0) - c.min(0)).tolist(),
                     std_grados=(c.std(0) * 360 / 8000).round(4).tolist(),
                     valores_distintos=[int(len(np.unique(c[:, k]))) for k in range(3)],
                     deriva_cuentas_por_min=[float(np.polyfit(te - te[0], c[:, k], 1)[0] * 60) for k in range(3)])
            curvas[rep.name + "_enc"] = (te - te[0], c - c.mean(0))
        res.append(r)
    out = dict(meta=meta, repeticiones=res)
    (d / "resultado.json").write_text(json.dumps(out, indent=1))
    for r in res:
        print(json.dumps({k: v for k, v in r.items() if k != "allan_x_mm"}))
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
        for k, (t, y) in curvas.items():
            if k.endswith("_cam"):
                ax[0].plot(t, y[:, 0], lw=.7, label=k[:5] + " x")
            else:
                ax[1].plot(t, y[:, 0], lw=.7, label=k[:5] + " c1")
        ax[0].set_ylabel("cámara x − media [mm]")
        ax[1].set_ylabel("encoder 1 − media [cuentas]")
        ax[1].set_xlabel("t [s]")
        for a_ in ax:
            a_.legend(fontsize=7)
        fig.tight_layout()
        fig.savefig(d / "ruido_reposo.png", dpi=130)
    except ImportError:
        pass


if __name__ == "__main__":
    main()
