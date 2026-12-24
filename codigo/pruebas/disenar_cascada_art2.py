"""Artículo 2 · cascada diseñada de cero sobre la respuesta medida (vib_03).
Reproduce el lazo del firmware a 1 kHz (observador alfa-beta, PD de posición, PI de velocidad, integrador de pulsos)
y la planta medida H(f) = encoder/pulsos. Busca las ganancias que minimizan el error RMS previsto en las 4 figuras
(100-450 mm/s) con márgenes de estabilidad en los tres motores. Sin ganancias anteriores. Uso: python3 -> DIR salida"""
import json, sys
from pathlib import Path
import numpy as np

AQUI = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(AQUI), str(AQUI / "PRUEBAS_CONTORLADORES"), str(AQUI / "interfaz_articulo1")]
from comparador import Comparador, DT          # noqa: E402
from trayectoria import Trayectoria           # noqa: E402

T = 1e-3
RAIZ = AQUI.parent
FRF = np.genfromtxt(RAIZ / "00_base_comun/identificacion/vib_03_art2/respuesta_compleja.csv", delimiter=",", names=True)

# ---- referencias articulares de las figuras
comp = Comparador("sim", salida=Path("/tmp/claude-1000/s/694656383212/scratchpad/dis"))
refs, vpico, apico = [], 0.0, 0.0
for fig, tam in (("circulo", 100), ("cuadrado", 100), ("hexagono", 100), ("estrella", 100)):
    for v in (100, 200, 300, 450):
        tr = Trayectoria(dict(figura=fig, velocidad=v, tamano=tam, x=0, y=0, z=-350))
        t = np.arange(0, tr.duracion + 0.5, DT)
        pv = tr.evaluar(np.minimum(t, tr.duracion))
        art = comp._tray_articular(pv[0], pv[1], 1e9, 1e12)
        c, dc = art[:, 0], art[:, 1]
        vpico = max(vpico, np.abs(dc).max()); apico = max(apico, np.abs(np.diff(dc, axis=0)).max() / DT)
        tf = np.arange(0, t[-1], T)
        refs.append(np.stack([np.interp(tf, t, c[:, k] - c[0, k]) for k in range(3)], 1))
N = 1 << 15
R2 = sum(np.abs(np.fft.rfft(r, N, axis=0)) ** 2 / len(r) for r in refs) / len(refs)      # potencia media por frecuencia y motor
f = np.fft.rfftfreq(N, T)
R2 = R2.copy(); R2[f > 0, :] *= 2; R2 /= N

# ---- planta medida interpolada (1 por debajo de 2 Hz; sin medida por encima de 45 Hz)
H = []
for k in (1, 2, 3):
    s = FRF[FRF["motor"] == k]
    fm = np.r_[0.0, s["f_hz"]]; mo = np.r_[1.0, s["modulo"]]; fa = np.r_[0.0, np.radians(s["fase_deg"])]
    H.append(np.interp(f, fm, mo) * np.exp(1j * np.interp(f, fm, fa)))
H = np.stack(H, 1)

z = np.exp(2j * np.pi * f * T); zi = 1 / z
medida = f <= 45
ff = f >= 0.05


def lazo(g):
    kpp, kdp, kpv, kiv, al, be = g
    A = np.array([[1, T], [0, 1.0]]); K = np.array([al, be / T]); M = (np.eye(2) - np.outer(K, [1, 0])) @ A
    m00, m01, m10, m11 = M[0, 0] * zi, M[0, 1] * zi, M[1, 0] * zi, M[1, 1] * zi
    det = (1 - m00) * (1 - m11) - m01 * m10
    Oq = ((1 - m11) * K[0] + m01 * K[1]) / det
    Ov = (m10 * K[0] + (1 - m00) * K[1]) / det
    with np.errstate(divide="ignore", invalid="ignore"):
        Ci = kiv * T * zi / (1 - zi)                 # integral (usa el error del tick anterior)
        P = T * zi / (1 - zi)                        # integrador de pulsos
    Cw = 1 + kpv + Ci; Cv = kpv + Ci
    ret = Cw * (kpp * Oq + kdp * Ov) + Cv * Ov       # medida -> velocidad mandada (signo cambiado)
    # referencia -> velocidad mandada: w = vref + kpp e + kdp (vref - vh); vref = derivada de la referencia
    s = (1 - zi) / T
    dir_ = Cw * (kpp + (1 + kdp) * s)
    return ret, dir_, P


def evaluar(g, detalle=False):
    ret, dir_, P = lazo(g)
    ms, gm_alta, ruido, err = 0.0, 0.0, 0.0, []
    for k in range(3):
        L = H[:, k] * P * ret
        S = 1 / (1 + L)
        ms = max(ms, np.abs(S[ff & medida]).max())
        gm_alta = max(gm_alta, (1.4 * np.abs(P * ret))[~medida].max())       # planta desconocida: se supone |H| <= 1,4 y fase cualquiera
        # cruces del eje real negativo (Nyquist): ninguno a la izquierda de -0,5
        Lm = L[ff & medida]
        cr = np.where(np.diff(np.sign(Lm.imag)) != 0)[0]
        izq = [Lm.real[i] for i in cr if Lm.real[i] < 0]
        if izq and min(izq) < -0.5:
            ms = max(ms, 99)
        E = 1 - H[:, k] * P * dir_ * S
        E[0] = 0
        err.append(np.sqrt(np.sum(np.abs(E) ** 2 * R2[:, k])))
        ruido = max(ruido, np.abs(ret * S)[ff].max())  # cuentas de ruido del encoder -> cuentas/s de orden
    return (float(np.mean(err)), ms, gm_alta, ruido) if not detalle else dict(error_rms_cuentas=[round(float(x), 2) for x in err], ms=round(float(ms), 3), lazo_alta_frecuencia=round(float(gm_alta), 3), ruido_max=round(float(ruido), 1))


def coste(g):
    e, ms, ga, ru = evaluar(g)
    return e + 1e3 * max(0, ms - 1.6) + 1e3 * max(0, ga - 0.5) + 0.05 * max(0, ru - 400)


if __name__ == "__main__":
    rng = np.random.default_rng(2)
    lim = np.array([[2, 80], [0, 0.6], [0, 1.5], [0, 20], [0.1, 0.9], [0.01, 0.4]], float)
    mejor, gm = 1e18, None
    for i in range(2500):
        g = lim[:, 0] + rng.random(6) * (lim[:, 1] - lim[:, 0])
        c = coste(g)
        if c < mejor: mejor, gm = c, g
    paso = (lim[:, 1] - lim[:, 0]) * 0.15
    for i in range(2500):
        g = np.clip(gm + rng.standard_normal(6) * paso * (0.99 ** (i // 20)), lim[:, 0], lim[:, 1])
        c = coste(g)
        if c < mejor: mejor, gm = c, g
    nombres = ("kpp", "kdp", "kpv", "kiv", "alfa", "beta")
    gan = {n: round(float(x), 4) for n, x in zip(nombres, gm)}
    gan.update(vmax=float(np.ceil(1.5 * vpico / 500) * 500), slew=float(np.ceil(2 * apico / 10000) * 10000))
    res = dict(ganancias=gan, **evaluar(gm, True), v_pico_ref_cps=round(float(vpico)), a_pico_ref_cps2=round(float(apico)))
    # comparación: solo prealimentación (lazo abierto con H) como referencia del problema
    e0 = [float(np.sqrt(np.sum(np.abs(np.where(f > 0, 1 - H[:, k], 0)) ** 2 * R2[:, k]))) for k in range(3)]
    res["error_rms_sin_correccion_cuentas"] = [round(x, 2) for x in e0]
    d = Path(sys.argv[1]); d.mkdir(parents=True, exist_ok=True)
    (d / "diseno.json").write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))
