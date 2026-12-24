"""Artículo 1 · Fase 2: diseño del controlador (cascada PD posición → PI velocidad con prealimentación) desde el modelo identificado en la Fase 1.

Planta por motor (Fase 1, ident_01 + lc_01): velocidad de pasos mandada → retardo Nd ms → integrador → RESONANCIA rotor‑brazo (≈17 Hz, ζ ≈ 0,1: el ringing tras un escalón y la oscilación de 15,6 Hz del lazo de la primera prueba lc_01) → cuentas (cpp_real) → zona muerta ±2 cuentas → cuantización de 1 cuenta.
El lazo reproduce lazoControl() del firmware a 1 kHz (observador alfa-beta, PD, PI con anti-windup, slew y límite de velocidad).
1) Márgenes del lazo lineal (sin zona muerta ni saturaciones) para Nd = 1..4 ms.
2) Simulación temporal: escalón de 400 cuentas y seguimiento de un seno equivalente a la figura más exigida (círculo R50 a 300 mm/s ≈ 2400 cuentas/s pico).
Uso: python3 disenar_controlador.py [--salida DIR]
"""
import argparse, json, itertools
from pathlib import Path
import numpy as np

DT = 1e-3
CPP = 0.32
VMAX_CPS = 0.98 * 8000 * CPP          # techo del firmware ≈ 2509 cuentas/s


def observador(alfa, beta):
    F = np.array([[1, DT], [0, 1]]); K = np.array([[alfa], [beta / DT]]); C = np.array([[1.0, 0.0]])
    return (np.eye(2) - K @ C) @ F, K          # x+ = A x + K m ;  qh = x+[0], vh = x+[1]


WN, ZETA = 2 * np.pi * 17.0, 0.10          # resonancia medida en el ringing de la Fase 1 (17 Hz, ζ 0,09–0,12)


def margenes(kpp, kdp, kpv, kiv, alfa, beta, Nd, wn=WN, zeta=ZETA):
    A, K = observador(alfa, beta)
    w = np.logspace(0, np.log10(np.pi / DT * 0.999), 4000); z = np.exp(1j * w * DT)
    M = z[:, None, None] * np.eye(2) - A
    X = np.linalg.solve(M, np.broadcast_to(K, (len(z), 2, 1)))[:, :, 0]          # (qh, vh)/m
    w_ = -kpp * X[:, 0] - kdp * X[:, 1]
    I = (kiv * DT / (z - 1)) * (w_ - X[:, 1])
    u = (1 + kpv) * w_ - kpv * X[:, 1] + I
    s_ = 1j * w
    zoh = (1 - np.exp(-s_ * DT)) / (s_ * DT)
    Pc = np.exp(-s_ * Nd * DT) / s_ * wn ** 2 / (wn ** 2 - w ** 2 + 2j * zeta * wn * w) * zoh * np.exp(-s_ * DT)
    L = -u * Pc
    mag, fase = np.abs(L), np.unwrap(np.angle(L))
    ic = np.where((mag[:-1] >= 1) & (mag[1:] < 1))[0]
    pm = np.nan if len(ic) == 0 else ((180 + np.degrees(fase[ic[-1]]) + 180) % 360 - 180)
    wc = np.nan if len(ic) == 0 else w[ic[-1]]
    # margen de ganancia: menor factor de ganancia que desestabiliza = 1/|L| donde la fase cruza −180 (módulo 360)
    f180 = np.degrees(fase) + 180
    cr = np.where(np.floor((f180[:-1] + 180) / 360) != np.floor((f180[1:] + 180) / 360))[0]
    gm = min([-20 * np.log10(mag[i]) for i in cr] + [99.0])
    return wc, pm, gm


def simular(kpp, kdp, kpv, kiv, alfa, beta, Nd, ref, vref, cpp_real=CPP, slew=4e5, vmax=VMAX_CPS, zona=2.0, wn=WN, zeta=ZETA, sub=10):
    n = len(ref); y = np.zeros(n); q = 0.0; v = 0.0; I = 0.0; vcmd = 0.0
    buf = [0.0] * (Nd + 1); pos = 0.0; salida = 0.0; enc = 0.0; u_hist = np.zeros(n)
    x = 0.0; xd = 0.0; h = DT / sub                              # estado de la resonancia (x = cuentas del rotor, xd su velocidad)
    for k in range(n):
        m = enc
        qp = q + v * DT; r = m - qp; q = qp + alfa * r; v += beta / DT * r
        e = ref[k] - q
        w = vref[k] + kpp * e + kdp * (vref[k] - v)
        w = min(max(w, -vmax), vmax)
        ev = w - v; vc = w + kpv * ev + I
        dv = min(max(vc - vcmd, -slew * DT), slew * DT); vcmd += dv
        sat = abs(vcmd) >= vmax
        vcmd_c = min(max(vcmd, -vmax), vmax)
        if not sat:
            I = min(max(I + kiv * ev * DT, -0.25 * vmax), 0.25 * vmax)
        buf.append(vcmd_c); u = buf.pop(0)
        for _ in range(sub):
            pos += u * (cpp_real / CPP) * h                      # cuentas ordenadas por los pulsos
            xd += h * (wn ** 2 * (pos - x) - 2 * zeta * wn * xd); x += h * xd
        hh = zona / 2                                            # zona muerta del encoder
        if x - salida > hh: salida = x - hh
        elif x - salida < -hh: salida = x + hh
        enc = np.floor(salida + 0.5)
        y[k] = salida; u_hist[k] = vcmd_c
    return y, u_hist


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--salida", default=None); a = ap.parse_args()
    t = np.arange(0, 3.0, DT)
    # escalón 400 cuentas a t = 0,2 s (referencia con perfil cúbico de 0,3 s para no pedir velocidad infinita)
    ref_e = np.zeros_like(t); vref_e = np.zeros_like(t)
    tt = np.clip((t - 0.2) / 0.3, 0, 1); ref_e = 400 * (3 * tt ** 2 - 2 * tt ** 3); vref_e = 400 * (6 * tt - 6 * tt ** 2) / 0.3 * ((t > 0.2) & (t < 0.5))
    # seno: círculo R50 a 300 mm/s ≈ 0,95 Hz con 400 cuentas de amplitud (v pico 2400 cuentas/s)
    f = 0.95; A = 400.0; ref_s = A * np.sin(2 * np.pi * f * t); vref_s = A * 2 * np.pi * f * np.cos(2 * np.pi * f * t)
    res = []
    kpps = (10, 15, 20, 30, 40, 60)
    kdps = (0.0, 0.5, 1.0, 2.0)
    pv = ((0.0, 0.0), (0.3, 0.0))
    obs = ((0.4, 0.1), (0.6, 0.23))
    inciertos = [(wn, ze, Nd) for wn in (WN * 0.85, WN, WN * 1.15) for ze in (0.07, 0.10, 0.14) for Nd in (1, 2, 3)]
    for kpp, kdp, (kpv, kiv), (al, be) in itertools.product(kpps, kdps, pv, obs):
        m = [margenes(kpp, kdp, kpv, kiv, al, be, Nd, wn, ze) for wn, ze, Nd in inciertos]
        peor_pm = float(np.nanmin([x[1] for x in m])) if not any(np.isnan(x[1]) for x in m) else float(np.nanmin([x[1] for x in m]))
        peor_gm = min(x[2] for x in m)
        res.append(dict(kpp=kpp, kdp=kdp, kpv=kpv, kiv=kiv, alfa=al, beta=be, pm_peor_deg=round(peor_pm, 1), gm_peor_db=round(float(peor_gm), 1),
                        wc_nominal=round(float(margenes(kpp, kdp, kpv, kiv, al, be, 2)[0]), 1)))
    cand = [r for r in res if r["pm_peor_deg"] >= 40 and r["gm_peor_db"] >= 6]
    print(f"{len(res)} combinaciones; {len(cand)} con PM≥40° y GM≥6 dB en toda la incertidumbre (ωn ±15 %, ζ 0,07–0,14, Nd 1–3 ms).")
    ok = []
    for r in cand:
        args = (r["kpp"], r["kdp"], r["kpv"], r["kiv"], r["alfa"], r["beta"], 2)
        y, u = simular(*args, ref_e, vref_e)
        r["sobreimpulso_pct"] = round(float(max(0.0, y[t > 0.5].max() - 400)) / 400 * 100, 1)
        ys, us = simular(*args, ref_s, vref_s)
        err = (ref_s - ys)[t > 0.5]; r["seno_rms"] = round(float(np.sqrt(np.mean(err ** 2))), 2); r["seno_max"] = round(float(np.abs(err).max()), 1)
        y2, _ = simular(*args, ref_s, vref_s, cpp_real=CPP * 1.01)
        r["seno_rms_M2"] = round(float(np.sqrt(np.mean(((ref_s - y2)[t > 0.5]) ** 2))), 2)
        r["ruido_u"] = round(float(np.std(np.diff(us[t > 2.5]))), 1)
        if r["sobreimpulso_pct"] < 5:
            ok.append(r)
    ok.sort(key=lambda r: (r["seno_rms"], r["ruido_u"]))
    for r in ok[:12]:
        print(r)
    if a.salida:
        d = Path(a.salida); d.mkdir(parents=True, exist_ok=True)
        (d / "barrido_disenio.json").write_text(json.dumps(dict(todas=res, validas=ok, resonancia=dict(wn_rad_s=WN, zeta=ZETA)), indent=1))


if __name__ == "__main__":
    main()
