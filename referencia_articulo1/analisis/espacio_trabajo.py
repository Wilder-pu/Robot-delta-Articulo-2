"""Artículo 1 · Espacio de trabajo real a partir de los encoders (cinemática directa).

Entrada: carpeta con encoders_crudos.csv y resumen.json (de codigo/pruebas/medir_espacio_trabajo.py).
Salida en la misma carpeta:
  puntos_fk.csv          cada muestra distinta: cuentas, ángulos, XYZ del TCP y ángulos de las rótulas
  cortes_z.csv           por corte de 10 mm en Z: radio máximo por sector angular, radio inscrito, área, radio del modelo
  espacio_trabajo.json   rangos articulares, rango Z, volumen de pruebas propuesto, cubo ISO 9283 y sus 5 puntos
  fig_*.png, informe.md

Uso:  ~/.local/share/delta-analisis/venv/bin/python -I analisis/espacio_trabajo.py CARPETA [--margen 10]
"""
import argparse
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np

ARTICULO = Path(__file__).resolve().parents[1]
CODIGO = ARTICULO / "codigo"
sys.path.insert(0, str(CODIGO))

import cinematica as ds  # noqa: E402
from delta_fisico import Config, pasos_rev_de  # noqa: E402
import limites as LIM  # noqa: E402

DZ = 10.0          # mm, espesor de cada corte
NSECT = 36         # sectores angulares de 10°
MIN_PUNTOS = 30    # puntos mínimos en un corte para evaluarlo
HUECO_MAX = 90.0   # grados: hueco angular máximo admitido entre vértices de la envolvente
LIM_ROTULA_OBS = 34.0  # grados: límite lateral de las rótulas observado en la exploración (el modelo usa 30)
Z_FIGURAS = -255.94
RADIOS_FIGURAS = {"círculo Ø100": 50.0, "hexágono 100 entre caras": 100 / math.sqrt(3), "cuadrado 100": 50 * math.sqrt(2)}


def configurar(robot):
    cfg = Config(pasos_rev=pasos_rev_de(defaults=robot), reduccion=robot["reduccion"], signo=robot["signo"],
                 home_deg=robot["home_deg"], vmax_dps=robot["vmax"], amax_dps2=robot["amax"])
    for k, v in robot.get("geometria", {}).items():
        if k in ("Rb", "L1", "L2", "Re"):
            setattr(ds.p, k, float(v))
    ds.montaje(robot["espejo_y"])
    cfg.enc_cpr = int(robot["encoder"]["cpr"])
    cfg.enc_montaje = robot["encoder"]["montaje"]
    return cfg


def leer(carpeta):
    resumen = json.loads((carpeta / "resumen.json").read_text())
    with (carpeta / "encoders_crudos.csv").open() as f:
        filas = list(csv.DictReader(f))
    t = np.array([float(r["t_s"]) for r in filas])
    c = np.array([[int(r[k]) for k in ("c1", "c2", "c3")] for r in filas], float)
    return resumen, t, c


def sectores(xy):
    """Por sector angular: radio máximo y el punto XY donde se alcanzó."""
    ang = np.arctan2(xy[:, 1], xy[:, 0])
    k = ((ang + math.pi) / (2 * math.pi) * NSECT).astype(int) % NSECT
    r = np.hypot(xy[:, 0], xy[:, 1])
    rmax = np.full(NSECT, np.nan)
    pts = np.full((NSECT, 2), np.nan)
    for i in range(NSECT):
        m = np.flatnonzero(k == i)
        if m.size:
            j = m[np.argmax(r[m])]
            rmax[i], pts[i] = r[j], xy[j]
    return rmax, pts


def envolvente(xy):
    """Envolvente convexa de los puntos del corte (vértices en orden). Si el corte del espacio de trabajo es convexo, todo
    punto dentro de ella es alcanzable. Devuelve None si el eje queda fuera o si hay un hueco angular > HUECO_MAX entre
    vértices vistos desde el eje (borde no explorado)."""
    from scipy.spatial import ConvexHull
    if len(xy) < 10:
        return None
    v = xy[ConvexHull(xy).vertices]
    a = np.sort(np.arctan2(v[:, 1], v[:, 0]))
    if np.diff(np.r_[a, a[0] + 2 * math.pi]).max() > math.radians(HUECO_MAX):
        return None
    return v


def radio_poligono(v):
    """Distancia mínima del origen a los lados del polígono v (radio del círculo centrado en el eje que cabe dentro)."""
    if v is None:
        return None
    d = []
    for p, q in zip(v, np.roll(v, -1, axis=0)):
        u = q - p
        t = np.clip(-(p @ u) / (u @ u), 0, 1) if u @ u > 0 else 0
        d.append(np.linalg.norm(p + t * u))
    return float(min(d))


def leer_varias(carpetas, vmax):
    """Une varias sesiones (todas con el cero en los finales de carrera). Descarta muestras con velocidad > vmax mm/s
    (y 3 vecinas a cada lado): corresponden a caídas o golpes, no a posiciones sostenidas."""
    resumenes, cs, ts, ses = [], [], [], []
    for i, carpeta in enumerate(carpetas):
        r, t, c = leer(carpeta)
        resumenes.append(r); cs.append(c); ts.append(t); ses.append(np.full(len(t), i))
    return resumenes, np.concatenate(ts), np.concatenate(cs), np.concatenate(ses)


def radio_modelo(lim, z_mm):
    e = LIM.Espacio(lim, z_mm / 1000, nang=72)
    return float(e.r.min() * 1000) if e.centro_ok else 0.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("carpetas", nargs="+")
    ap.add_argument("--salida", help="carpeta de resultados (por defecto, la primera)")
    ap.add_argument("--margen", type=float, default=10.0, help="margen de seguridad en mm")
    ap.add_argument("--vmax", type=float, default=500.0, help="mm/s; más rápido se considera caída y se descarta")
    ap.add_argument("--cuentas-max", type=float, default=None,
                    help="solo posiciones con las tres cuentas <= este valor (p. ej. -115, el margen del banco bajo el final)")
    a = ap.parse_args()
    carpetas = [Path(x).resolve() for x in a.carpetas]
    carpeta = Path(a.salida).resolve() if a.salida else carpetas[0]
    carpeta.mkdir(parents=True, exist_ok=True)
    resumenes, t, c, ses = leer_varias(carpetas, a.vmax)
    resumen = resumenes[0]
    robot = resumen["configuracion"]["robot"]
    cfg = configurar(robot)
    lim = LIM.construir_lim(cfg)
    lim34 = dict(lim, codo_vert_lim=[-LIM_ROTULA_OBS, LIM_ROTULA_OBS], efector_vert_lim=[-LIM_ROTULA_OBS, LIM_ROTULA_OBS])

    # muestras distintas (el registro a 100 Hz repite cuentas cuando el efector está quieto)
    cambio = np.r_[True, np.any(np.diff(c, axis=0) != 0, axis=1) | (np.diff(ses) != 0)]
    t, c, ses = t[cambio], c[cambio], ses[cambio]
    th_mj = np.array([cfg.de_cuentas(x) for x in c])
    P, rot = [], []
    for th in th_mj:
        p = ds.fk_mj(th)
        if p is None or not np.all(np.isfinite(p)):
            P.append([np.nan] * 3); rot.append([np.nan] * 6)
            continue
        psi, beta, *_ = ds.codo_delta(p, th + ds.THETA0, ds.p)
        P.append(np.asarray(p) * 1000); rot.append([*psi, *beta])
    P, rot = np.array(P), np.array(rot)
    ok = np.isfinite(P).all(axis=1)
    # velocidad entre muestras distintas de la misma sesión; las rápidas (caídas) y sus vecinas se excluyen de la envolvente
    vel = np.zeros(len(t))
    misma = (np.diff(ses) == 0) & (np.diff(t) > 0)
    dv = np.linalg.norm(np.diff(P, axis=0), axis=1) / np.where(np.diff(t) > 0, np.diff(t), np.inf)
    vel[1:] = np.where(misma, dv, 0)
    rapido = np.convolve(np.nan_to_num(vel) > a.vmax, np.ones(7), "same") > 0
    excluidas = int((rapido & ok).sum())
    ok &= ~rapido
    fuera_cuentas = 0
    if a.cuentas_max is not None:
        arriba = np.any(c > a.cuentas_max, axis=1)
        fuera_cuentas = int((arriba & ok).sum())
        ok &= ~arriba
    th_geo = np.degrees(th_mj + ds.THETA0)

    with (carpeta / "puntos_fk.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["sesion", "t_s", "excluida", "c1", "c2", "c3", "theta1_deg", "theta2_deg", "theta3_deg", "x_mm", "y_mm", "z_mm",
                    "psi1_deg", "psi2_deg", "psi3_deg", "beta1_deg", "beta2_deg", "beta3_deg"])
        for i in range(len(t)):
            w.writerow([int(ses[i]), f"{t[i]:.3f}", int(not ok[i]), *c[i].astype(int), *np.round(th_geo[i], 3), *np.round(P[i], 3), *np.round(rot[i], 2)])

    Pv = P[ok]
    z0, z1 = float(np.nanmin(Pv[:, 2])), float(np.nanmax(Pv[:, 2]))
    bordes = np.arange(math.floor(z0 / DZ) * DZ, z1 + DZ, DZ)
    cortes = []
    for lo, hi in zip(bordes[:-1], bordes[1:]):
        m = (Pv[:, 2] >= lo) & (Pv[:, 2] < hi)
        zc = (lo + hi) / 2
        fila = dict(z_centro_mm=zc, puntos=int(m.sum()), radio_inscrito_mm=None, sectores_vacios=None,
                    radio_max_mm=None, radio_modelo_mm=round(radio_modelo(lim, zc), 1),
                    radio_modelo_rotulas_obs_mm=round(radio_modelo(lim34, zc), 1))
        if m.sum() >= MIN_PUNTOS:
            rmax, pts = sectores(Pv[m, :2])
            fila["sectores_vacios"] = int(np.isnan(rmax).sum())
            fila["radio_max_mm"] = round(float(np.nanmax(rmax)), 1)
            hull = envolvente(Pv[m, :2])
            fila["_hull"] = hull
            ri = radio_poligono(hull)
            if ri is not None:
                fila["radio_inscrito_mm"] = round(ri, 1)
            fila["_rmax"], fila["_pts"] = rmax, pts
        cortes.append(fila)

    with (carpeta / "cortes_z.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["z_centro_mm", "puntos", "sectores_vacios", "radio_inscrito_mm", "radio_max_mm", "radio_modelo_mm",
                    "radio_modelo_rotulas_obs_mm",
                    *[f"rmax_sector_{i*10-180}_deg" for i in range(NSECT)]])
        for k in cortes:
            rm = k.get("_rmax", np.full(NSECT, np.nan))
            w.writerow([k["z_centro_mm"], k["puntos"], k["sectores_vacios"], k["radio_inscrito_mm"], k["radio_max_mm"],
                        k["radio_modelo_mm"], k["radio_modelo_rotulas_obs_mm"], *["" if np.isnan(x) else round(float(x), 1) for x in rm]])

    # volumen de pruebas: radio útil por corte = inscrito - margen
    util = {k["z_centro_mm"]: k["radio_inscrito_mm"] - a.margen for k in cortes if k["radio_inscrito_mm"] is not None}
    zs = sorted(util)

    def radio_en(zlo, zhi):
        sel = [util[z] for z in zs if zlo - DZ / 2 <= z <= zhi + DZ / 2]
        cubiertos = [z for z in zs if zlo - DZ / 2 <= z <= zhi + DZ / 2]
        esperados = int(round((zhi - zlo) / DZ)) + 1
        return min(sel) if sel and len(cubiertos) >= esperados else None

    # cubo ISO 9283 más grande centrado en el eje: requiere radio útil >= a/sqrt(2) en todo [zc - a/2, zc + a/2]
    mejor = None
    for zc in np.arange(zs[0], zs[-1] + .1, 1.0) if zs else []:
        for lado in np.arange(10, 400, 1.0):
            r = radio_en(zc - lado / 2, zc + lado / 2)
            if r is None or r < lado / math.sqrt(2):
                break
            if mejor is None or lado > mejor[1]:
                mejor = (float(zc), float(lado))
    iso = None
    if mejor:
        zc, lado = mejor
        h = lado / 2
        # plano diagonal C1-C2-C7-C8 (ISO 9283, 6.2): contiene las aristas (-h,-h,±h) y (h,h,±h)
        esquinas = np.array([[-h, -h, -h], [h, h, -h], [h, h, h], [-h, -h, h]]) + [0, 0, zc]
        p1 = np.array([0, 0, zc])
        pts = [p1] + [p1 + .8 * (e - p1) for e in esquinas]  # P2–P5 a 10 % de la diagonal desde cada esquina
        iso = dict(centro_mm=[0, 0, round(zc, 2)], lado_mm=lado, esquinas_plano_diagonal_mm=np.round(esquinas, 2).tolist(),
                   puntos_mm={f"P{i+1}": np.round(p, 2).tolist() for i, p in enumerate(pts)})

    figuras = {}
    r_fig = radio_en(Z_FIGURAS, Z_FIGURAS)
    for nombre, r in RADIOS_FIGURAS.items():
        figuras[nombre] = dict(radio_necesario_mm=round(r, 2),
                               radio_util_en_z_mm=None if r_fig is None else round(r_fig, 1),
                               cabe=None if r_fig is None else bool(r_fig >= r))

    cierre = [dict(sesion=i, carpeta=x.name, **r.get("cierre", {})) for i, (x, r) in enumerate(zip(carpetas, resumenes))]
    salida = dict(
        prueba=resumen.get("prueba"), sesiones=[x.name for x in carpetas],
        muestras_totales=int(cambio.size), muestras_distintas=int(len(t)),
        excluidas_por_velocidad=excluidas, vmax_mm_s=a.vmax,
        cuentas_max=a.cuentas_max, excluidas_por_cuentas=fuera_cuentas, margen_mm=a.margen, rotula_obs_deg=LIM_ROTULA_OBS,
        rango_articular={f"M{i+1}": dict(cuentas=[int(c[:, i].min()), int(c[:, i].max())],
                                          theta_geom_deg=[round(float(th_geo[:, i].min()), 2), round(float(th_geo[:, i].max()), 2)])
                         for i in range(3)},
        rotulas_max_abs_deg=dict(psi=np.round(np.nanmax(np.abs(rot[ok, :3]), axis=0), 2).tolist(),
                                 beta=np.round(np.nanmax(np.abs(rot[ok, 3:]), axis=0), 2).tolist(),
                                 beta_p99_5=np.round(np.nanpercentile(np.abs(rot[ok, 3:]), 99.5, axis=0), 2).tolist()),
        z_rango_mm=[round(z0, 2), round(z1, 2)], r_xy_max_mm=round(float(np.hypot(Pv[:, 0], Pv[:, 1]).max()), 2),
        cortes_completos=len(zs), z_cortes_completos_mm=[zs[0], zs[-1]] if zs else None,
        figuras_en_z_mm={str(Z_FIGURAS): figuras}, cubo_iso9283=iso,
        cierre_en_finales=cierre, geometria_mm=dict(Rb=ds.p.Rb * 1000, Re=ds.p.Re * 1000, L1=ds.p.L1 * 1000, L2=ds.p.L2 * 1000),
    )
    (carpeta / "espacio_trabajo.json").write_text(json.dumps(salida, indent=2, ensure_ascii=False))
    graficar(carpeta, Pv, cortes, util, iso, a.margen, lim)
    informe(carpeta, salida, cortes)
    print(json.dumps({k: salida[k] for k in ("muestras_distintas", "z_rango_mm", "r_xy_max_mm", "rango_articular",
                                             "figuras_en_z_mm", "cubo_iso9283")}, indent=1, ensure_ascii=False))


def graficar(carpeta, P, cortes, util, iso, margen, lim):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(7, 6))
    ax = fig.add_subplot(projection="3d")
    s = ax.scatter(P[::3, 0], P[::3, 1], P[::3, 2], c=P[::3, 2], s=1, cmap="viridis")
    ax.set_xlabel("X (mm)"); ax.set_ylabel("Y (mm)"); ax.set_zlabel("Z (mm)")
    fig.colorbar(s, label="Z (mm)", shrink=.6)
    ax.set_title("Posiciones del TCP alcanzadas (FK de encoders)")
    fig.savefig(carpeta / "fig_nube_3d.png", dpi=150, bbox_inches="tight"); plt.close(fig)

    fig, axs = plt.subplots(1, 2, figsize=(11, 5))
    for ax, (i, nom) in zip(axs, ((0, "X"), (1, "Y"))):
        ax.scatter(P[:, i], P[:, 2], s=.5, alpha=.3)
        ax.axhline(Z_FIGURAS, color="k", lw=.8, ls="--")
        ax.set_xlabel(f"{nom} (mm)"); ax.set_ylabel("Z (mm)"); ax.set_aspect("equal"); ax.grid(alpha=.3)
    axs[0].set_title("Proyección XZ"); axs[1].set_title("Proyección YZ")
    fig.savefig(carpeta / "fig_proyecciones.png", dpi=150, bbox_inches="tight"); plt.close(fig)

    validos = [k for k in cortes if "_rmax" in k]
    sel = validos[::max(1, len(validos) // 6)][:6]
    if sel:
        fig, axs = plt.subplots(2, 3, figsize=(13, 8.5))
        ang = -math.pi + (np.arange(NSECT) + .5) * 2 * math.pi / NSECT
        for ax, k in zip(axs.ravel(), sel):
            m = (P[:, 2] >= k["z_centro_mm"] - DZ / 2) & (P[:, 2] < k["z_centro_mm"] + DZ / 2)
            ax.scatter(P[m, 0], P[m, 1], s=.5, alpha=.4, label="medido")
            q = k["_hull"]
            if q is not None:
                ax.plot(*np.r_[q, q[:1]].T, "r-", lw=.9, label="envolvente medida")
            e = LIM.Espacio(lim, k["z_centro_mm"] / 1000)
            if e.centro_ok:
                ax.plot(*(np.r_[e.poly, e.poly[:1]] * 1000).T, "g--", lw=.8, label="modelo")
            if k["radio_inscrito_mm"]:
                u = np.linspace(0, 2 * math.pi, 100)
                r = k["radio_inscrito_mm"] - margen
                ax.plot(r * np.cos(u), r * np.sin(u), "k-", lw=1, label=f"útil r={r:.0f} mm")
            ax.set_title(f"z = {k['z_centro_mm']:.0f} mm"); ax.set_aspect("equal"); ax.grid(alpha=.3)
        axs.ravel()[0].legend(fontsize=7, loc="lower left")
        fig.suptitle("Cortes horizontales del espacio de trabajo")
        fig.savefig(carpeta / "fig_cortes_xy.png", dpi=150, bbox_inches="tight"); plt.close(fig)

    fig, ax = plt.subplots(figsize=(7, 5))
    z = [k["z_centro_mm"] for k in cortes]
    ax.plot([k["radio_inscrito_mm"] for k in cortes], z, "o-", label="inscrito medido")
    ax.plot([k["radio_modelo_mm"] for k in cortes], z, "s--", label="inscrito del modelo (rótulas ±30°)")
    ax.plot([k["radio_modelo_rotulas_obs_mm"] for k in cortes], z, "^--", label=f"modelo con rótulas ±{LIM_ROTULA_OBS:g}°")
    ax.plot([util.get(x) for x in z], z, "k:", label=f"útil (medido − {margen:g} mm)")
    for nombre, r in RADIOS_FIGURAS.items():
        ax.plot(r, Z_FIGURAS, "x", ms=9, label=f"necesario: {nombre}")
    if iso:
        h, zc = iso["lado_mm"] / 2, iso["centro_mm"][2]
        ax.add_patch(plt.Rectangle((0, zc - h), h * math.sqrt(2), 2 * h, fill=False, ec="m", label="cubo ISO 9283"))
    ax.set_xlabel("Radio (mm)"); ax.set_ylabel("Z (mm)"); ax.grid(alpha=.3); ax.legend(fontsize=7)
    ax.set_title("Radio alcanzable en todas las direcciones por altura")
    fig.savefig(carpeta / "fig_radio_vs_z.png", dpi=150, bbox_inches="tight"); plt.close(fig)


def informe(carpeta, s, cortes):
    L = ["# Espacio de trabajo real (FK de encoders)", "",
         f"- Sesiones: {', '.join(s['sesiones'])}.",
         f"- Muestras distintas: {s['muestras_distintas']} de {s['muestras_totales']}; excluidas por velocidad > {s['vmax_mm_s']:g} mm/s (caídas): {s['excluidas_por_velocidad']}.",
         f"- Límite de cuentas: {s['cuentas_max']} (excluidas: {s['excluidas_por_cuentas']}).",
         f"- Rango Z alcanzado: {s['z_rango_mm'][0]} a {s['z_rango_mm'][1]} mm. Radio XY máximo: {s['r_xy_max_mm']} mm.",
         f"- Margen de seguridad aplicado: {s['margen_mm']} mm.", "", "## Rango articular", "",
         "| Motor | Cuentas | θ geométrico (°) |", "|---|---|---|"]
    for m, v in s["rango_articular"].items():
        L.append(f"| {m} | {v['cuentas'][0]} a {v['cuentas'][1]} | {v['theta_geom_deg'][0]} a {v['theta_geom_deg'][1]} |")
    L += ["", f"Ángulo máximo de las rótulas: ψ {s['rotulas_max_abs_deg']['psi']}°, β {s['rotulas_max_abs_deg']['beta']}° (percentil 99,5: {s['rotulas_max_abs_deg']['beta_p99_5']}°).", "",
          "## Cortes en Z", "", "| z (mm) | Puntos | Sectores vacíos | Inscrito medido (mm) | Modelo ±30° (mm) | Modelo ±34° (mm) |", "|---:|---:|---:|---:|---:|---:|"]
    for k in cortes:
        L.append(f"| {k['z_centro_mm']:.0f} | {k['puntos']} | {k['sectores_vacios'] if k['sectores_vacios'] is not None else '—'} | "
                 f"{k['radio_inscrito_mm'] if k['radio_inscrito_mm'] is not None else '—'} | {k['radio_modelo_mm']} | {k['radio_modelo_rotulas_obs_mm']} |")
    L += ["", f"## Figuras en z = {Z_FIGURAS} mm", ""]
    for n, f in next(iter(s["figuras_en_z_mm"].values())).items():
        L.append(f"- {n}: necesita {f['radio_necesario_mm']} mm; útil {f['radio_util_en_z_mm']} mm → "
                 f"{'cabe' if f['cabe'] else 'NO cabe' if f['cabe'] is False else 'sin cobertura'}.")
    iso = s["cubo_iso9283"]
    L += ["", "## Cubo ISO 9283", ""]
    if iso:
        L.append(f"Lado {iso['lado_mm']} mm, centro {iso['centro_mm']} mm.")
        L += [f"- {k}: {v}" for k, v in iso["puntos_mm"].items()]
    else:
        L.append("No hay cobertura suficiente para inscribir un cubo.")
    L += ["", "## Cierre en los finales de carrera", ""] + [f"- {x}" for x in s["cierre_en_finales"]] + ["",
          "![Nube 3D](fig_nube_3d.png)", "![Proyecciones](fig_proyecciones.png)", "![Cortes](fig_cortes_xy.png)",
          "![Radio vs Z](fig_radio_vs_z.png)"]
    (carpeta / "informe.md").write_text("\n".join(L) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
