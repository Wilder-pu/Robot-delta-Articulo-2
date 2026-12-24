"""
Mide la trayectoria del efector final a partir de un video.

Marcador: cuadrado negro de 10 x 10 mm (rombo) con un punto de 1 mm en el centro,
sobre un disco amarillo. La escala se calibra con el BORDE EXTERIOR del cuadrado
(10 mm = lado exterior del trazo negro).

Uso:
  python3 analisis_trayectoria.py VIDEO.mp4 SALIDA_PREFIJO [UP] [DARK] [R_MIN] [R_MAX] [T_MAX]

  UP     factor de escala para videos con marcador pequeño (video 1: 1, video 2: 3)
  DARK   umbral de negro para el contorno del rombo (video 1: 110, video 2: 130)
  R_MIN, R_MAX  rango válido del radio del disco en píxeles (filtra detecciones erróneas)
  T_MAX  último instante válido en segundos (opcional)

Salida: SALIDA_PREFIJO_mm.csv (t, x, y, ángulo) y SALIDA_PREFIJO.png (gráfica).
"""
import sys

import cv2
import numpy as np
import pandas as pd
from scipy.ndimage import median_filter
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def detectar_contorno(dark, centro, radio):
    n, etiquetas, stats, _ = cv2.connectedComponentsWithStats(dark)
    for i in np.argsort(stats[1:n, cv2.CC_STAT_AREA])[::-1]+1:
        if stats[i, cv2.CC_STAT_AREA] < 4:
            break
        contornos, _ = cv2.findContours((etiquetas == i).astype(np.uint8),
                                      cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        contorno = max(contornos, key=cv2.contourArea)
        momentos = cv2.moments(contorno)
        if momentos["m00"] < 1:
            continue
        cx = momentos["m10"]/momentos["m00"]
        cy = momentos["m01"]/momentos["m00"]
        (_, _), (w, h), ang = cv2.minAreaRect(contorno)
        lado = (w+h)/2
        if (.55*radio <= lado <= 1.10*radio and min(w,h) >= .6*max(w,h)
                and np.hypot(cx-centro[0],cy-centro[1]) <= .25*radio):
            return cx, cy, lado, ang
    return None


def measure_frame(im, dark_thr):
    """Devuelve [cx, cy, lado_exterior_px, angulo_deg, radio_disco_px] o NaN."""
    hsv = cv2.cvtColor(im, cv2.COLOR_BGR2HSV)
    yellow = cv2.inRange(hsv, (18, 90, 120), (38, 255, 255))
    yellow = cv2.morphologyEx(yellow, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(yellow)
    nan5 = [np.nan] * 5
    if n < 2:
        return nan5
    k = 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])
    x, y, w, h = stats[k, :4]
    disk = (lab[y:y+h, x:x+w] == k).astype(np.uint8)
    cnts, _ = cv2.findContours(disk, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    hull = cv2.convexHull(max(cnts, key=cv2.contourArea))
    filled = np.zeros(disk.shape, np.uint8)
    cv2.fillPoly(filled, [hull], 1)
    (ccx, ccy), r = cv2.minEnclosingCircle(hull)

    # píxeles negros dentro del disco = contorno del rombo + punto central
    inner = cv2.erode(filled, np.ones((3, 3), np.uint8))
    valor = hsv[y:y+h, x:x+w, 2]
    centro = (ccx, ccy)
    dark = ((valor < dark_thr) & (inner > 0)).astype(np.uint8)
    cuadrado = detectar_contorno(dark, centro, r)
    if cuadrado is None:
        # Estima la iluminación a ambos lados del borde oscuro. Una zona
        # brillante puede conservar contraste aunque supere el umbral fijo.
        lado_kernel = max(5, 2*round(.16*r)+1)
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (lado_kernel, lado_kernel))
        contraste = cv2.morphologyEx(valor, cv2.MORPH_BLACKHAT, kernel)
        for umbral in (32, 20):
            dark = ((contraste >= umbral) & (inner > 0)).astype(np.uint8)
            dark = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
            cuadrado = detectar_contorno(dark, centro, r)
            if cuadrado is not None:
                break
    if cuadrado is None:
        return [ccx+x, ccy+y, np.nan, np.nan, r]
    cx, cy, lado, ang = cuadrado
    return [cx+x, cy+y, lado, ang, r]


def track(video, up, dark_thr):
    cap = cv2.VideoCapture(video)
    fps = cap.get(cv2.CAP_PROP_FPS)
    rows, i = [], 0
    while True:
        ok, im = cap.read()
        if not ok:
            break
        if up != 1.0:
            im = cv2.resize(im, None, fx=up, fy=up, interpolation=cv2.INTER_CUBIC)
        cx, cy, side, ang, r = measure_frame(im, dark_thr)
        rows.append([i / fps, cx / up, cy / up, side / up, ang, r / up])
        i += 1
    cap.release()
    return pd.DataFrame(rows, columns=["t_s", "cx_px", "cy_px", "side_px", "angle_deg", "disc_r_px"])


def main():
    video, prefix = sys.argv[1], sys.argv[2]
    up = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
    dark_thr = int(sys.argv[4]) if len(sys.argv) > 4 else 110
    r_min = float(sys.argv[5]) if len(sys.argv) > 5 else 30
    r_max = float(sys.argv[6]) if len(sys.argv) > 6 else 36
    t_max = float(sys.argv[7]) if len(sys.argv) > 7 else None

    d = track(video, up, dark_thr)
    d.to_csv(prefix + "_raw.csv", index=False)

    # 1) escala: mediana del lado exterior (10 mm), descartando valores atípicos
    s = d.side_px.dropna()
    s = s[s.between(s.median() * 0.9, s.median() * 1.1)]
    px_per_mm = s.median() / 10.0

    # 2) filtrado: radio del disco válido, centro detectado, tiempo máximo
    g = d[d.disc_r_px.between(r_min, r_max) & d.cx_px.notna()].copy()
    if t_max is not None:
        g = g[g.t_s <= t_max]

    # 3) origen = posición de reposo (mediana de la primera medio segundo)
    rest = g[g.t_s <= 1.0]
    x0, y0 = rest.cx_px.median(), rest.cy_px.median()
    g["x_mm"] = (g.cx_px - x0) / px_per_mm
    g["y_mm"] = -(g.cy_px - y0) / px_per_mm   # eje y hacia arriba en la imagen

    # 4) descartar saltos espurios (> 3 mm entre fotogramas vecinos)
    xs = median_filter(g.x_mm.values, size=5)
    ys = median_filter(g.y_mm.values, size=5)
    keep = (np.abs(g.x_mm.values - xs) < 3) & (np.abs(g.y_mm.values - ys) < 3)
    g = g[keep]

    g[["t_s", "x_mm", "y_mm", "angle_deg"]].to_csv(prefix + "_mm.csv", index=False, float_format="%.3f")

    print(f"escala: {px_per_mm:.3f} px/mm (lado exterior de 10 mm)")
    print(f"muestras válidas: {len(g)}")
    print(f"alcance x: {g.x_mm.max() - g.x_mm.min():.1f} mm   alcance y: {g.y_mm.max() - g.y_mm.min():.1f} mm")

    fig, ax = plt.subplots(figsize=(6, 6))
    sc = ax.scatter(g.x_mm, g.y_mm, c=g.t_s, cmap="viridis", s=6)
    ax.plot(g.x_mm, g.y_mm, color="0.7", lw=0.6, zorder=0)
    ax.plot(g.x_mm.iloc[0], g.y_mm.iloc[0], "ko", ms=6, label="inicio")
    ax.set_aspect("equal")
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")
    ax.grid(alpha=0.3)
    ax.legend(loc="lower right")
    fig.colorbar(sc, ax=ax, label="tiempo (s)")
    fig.tight_layout()
    fig.savefig(prefix + ".png", dpi=150)


if __name__ == "__main__":
    main()
