"""Análisis de la Fase 1 (identificar_motor.py). Uso: python -I analizar_identificacion.py DIR  -> DIR/resultado.json"""
import json, sys
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares

D = Path(sys.argv[1]); CPP = 8000 / 25000
R = {}

# ---- escalones: ganancia, retardo, constante de tiempo
legs = np.genfromtxt(D / "escalones_legs.csv", delimiter=",", names=True)
mu = np.genfromtxt(D / "escalones_muestras.csv", delimiter=",", names=True)
esc = {}
for k in (1, 2, 3):
    L = legs[legs["motor"] == k]
    gan = [(L[f"c_fin_{k}"][i] - L[f"c0_{k}"][i]) / L["pasos_cmd"][i] for i in range(len(L))]
    por_v = {}
    for i, l in enumerate(L):
        t = mu["t_s"][mu["leg"] == l["leg"]]; c = mu[f"c{k}"][mu["leg"] == l["leg"]]
        c = c - c[0]
        v, ms, sg = l["v_sps"], l["ms"] / 1000, np.sign(l["pasos_cmd"])
        tot = l["pasos_cmd"] * CPP
        def modelo(p, t=t):
            td, tau = p
            u = np.clip((t - td), 0, ms) * v * CPP * sg           # rampa retardada
            y = np.zeros_like(t); a = 0.0
            for j in range(1, len(t)):                             # 1.er orden discreto sobre la rampa
                dt = t[j] - t[j - 1]; a = a + (u[j] - a) * (1 - np.exp(-dt / max(tau, 1e-4))); y[j] = a
            return y
        try:
            s = least_squares(lambda p: modelo(p) - c, [0.01, 0.01], bounds=([0, 1e-4], [0.2, 0.5]))
            por_v.setdefault(int(v), []).append((s.x[0], s.x[1], float(np.sqrt(np.mean(s.fun ** 2)))))
        except Exception:
            pass
    esc[f"M{k}"] = dict(
        ganancia_cuentas_por_paso=dict(media=round(float(np.mean(gan)), 5), std=round(float(np.std(gan, ddof=1)), 5), n=len(gan)),
        por_velocidad={str(v): dict(retardo_ms=round(1000 * float(np.median([a[0] for a in x])), 1), tau_ms=round(1000 * float(np.median([a[1] for a in x])), 1),
                                   rms_ajuste_cuentas=round(float(np.median([a[2] for a in x])), 2), n=len(x)) for v, x in sorted(por_v.items())},
        diferencia_max_cuentas=round(float(np.max(np.abs(L["perdida_cuentas"]))), 1))
R["escalones"] = esc

# ---- histéresis
H = np.genfromtxt(D / "histeresis.csv", delimiter=",", names=True)
base = np.loadtxt(D / "histeresis_base.txt")[3:]
hist = {}
for k in (1, 2, 3):
    for A in (300, 40):
        m = (H["motor"] == k) & (H["amplitud_pasos"] == A)
        ab = H[f"c{k}"][m & (H["llega_sentido"] == -1)]; ar = H[f"c{k}"][m & (H["llega_sentido"] == 1)]
        cam = {}
        for nm in ("x_cam_mm", "y_cam_mm"):
            a1, a2 = H[nm][m & (H["llega_sentido"] == -1)], H[nm][m & (H["llega_sentido"] == 1)]
            if np.isfinite(a1).any() and np.isfinite(a2).any():
                cam[nm] = round(float(np.nanmean(a2) - np.nanmean(a1)), 3)
        hist[f"M{k}_A{A}"] = dict(dif_desde_arriba_menos_abajo_cuentas=round(float(ab.mean() - ar.mean()) * -1, 2),
                                  rep_abajo_std=round(float(ab.std(ddof=1)), 2), rep_arriba_std=round(float(ar.std(ddof=1)), 2),
                                  desvio_vs_base_cuentas=round(float(np.mean(np.r_[ab, ar]) - base[k - 1]), 2), camara_arriba_menos_abajo_mm=cam)
R["histeresis"] = hist

# ---- mapa
M = np.genfromtxt(D / "mapa.csv", delimiter=",", names=True)
bp = np.loadtxt(D / "mapa_base.txt"); pb, cb = bp[:3], bp[3:]
mapa = {}
err = np.stack([M[f"c1_{k}"] - (cb[k - 1] + (M[f"p1_{k}"] - pb[k - 1]) * CPP) for k in (1, 2, 3)], 1)
paso = np.stack([(M[f"c1_{k}"] - M[f"c0_{k}"]) - (M[f"p1_{k}"] - M[f"p0_{k}"]) * CPP for k in (1, 2, 3)], 1)
for k in (1, 2, 3):
    dp = M[f"p1_{k}"] - M[f"p0_{k}"]; dc = M[f"c1_{k}"] - M[f"c0_{k}"]; m = np.abs(dp) > 50
    pend = float(np.sum(dc[m] * dp[m]) / np.sum(dp[m] ** 2))
    mapa[f"M{k}"] = dict(err_abs_rms=round(float(np.sqrt(np.mean(err[:, k - 1] ** 2))), 2), err_abs_max=round(float(np.abs(err[:, k - 1]).max()), 1),
                         err_por_movimiento_rms=round(float(np.sqrt(np.mean(paso[:, k - 1] ** 2))), 2),
                         err_por_movimiento_media=round(float(paso[:, k - 1].mean()), 2), ganancia_global_cuentas_por_paso=round(pend, 5),
                         sesgo_ida_vuelta_cuentas=round(float(err[M["sentido"] == 0 if False else slice(None), k - 1][len(err) // 2:].mean() - err[:len(err) // 2, k - 1].mean()), 2))
cam_ok = np.isfinite(M["x_cam_mm"])
if cam_ok.any():
    mod = json.loads((D.resolve().parents[1] / "calibracion_camara/xy/modelo_xy.json").read_text()); zs = np.array(mod["z_tcp_fk"], float)
    def Hz(z):
        Hs = [np.array(mod["H_px_a_mm_fk"][f"{k:g}"]) for k in zs]
        j = int(np.clip(np.searchsorted(zs, z) - 1, 0, len(zs) - 2)); u = (z - zs[j]) / (zs[j + 1] - zs[j]); return (1 - u) * Hs[j] + u * Hs[j + 1]
    dif = []
    for r in M[cam_ok]:
        p = Hz(r["fk_z"]) @ np.array([r["u_px"], r["v_px"], 1.0]); p = p[:2] / p[2]; dif.append(p - [r["fk_x"], r["fk_y"]])
    dif = np.array(dif); d = np.hypot(*dif.T)
    mapa["camara_menos_fk_mm"] = dict(media=round(float(d.mean()), 3), max=round(float(d.max()), 3), n=int(cam_ok.sum()),
                                      dx_media=round(float(dif[:, 0].mean()), 3), dy_media=round(float(dif[:, 1].mean()), 3))
R["mapa"] = mapa

# ---- límite
Lm = np.genfromtxt(D / "limite.csv", delimiter=",", names=True, dtype=None, encoding=None)
lim = {}
for k in (1, 2, 3):
    m = Lm["motor"] == k
    lim[f"M{k}"] = dict(combinaciones=int(m.sum()), perdida_abs_max_cuentas=round(float(np.abs(Lm["perdida_neta_cuentas"][m]).max()), 1),
                        err_seguimiento_max_cuentas=float(Lm["err_seg_max_cuentas"][m].max()),
                        err_seguimiento_max_a_v7000_a4e5=float(Lm["err_seg_max_cuentas"][m & (Lm["v_max_sps"] == 7000) & (Lm["acel_sps2"] == 4e5)].max()),
                        estados_no_ok=int((Lm["estado"][m] != "ok").sum()))
R["limite"] = lim
(D / "resultado.json").write_text(json.dumps(R, indent=1, ensure_ascii=False))
print(json.dumps(R, indent=1, ensure_ascii=False))
