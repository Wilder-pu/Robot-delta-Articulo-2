# Resultados de la Fase 4 y figuras adicionales (generado por fase4_estadistica.py)

## Prueba 02 — 20 vueltas seguidas (círculo R50)

| modo    |   n |   deriva_M2_media | deriva_M2_IC95   |   desp_FK_mm |   desp_cam_mm | desp_cam_IC95   |
|:--------|----:|------------------:|:-----------------|-------------:|--------------:|:----------------|
| abierto |   6 |          -0.34    | [-0.42, -0.25]   |       1.8    |          2.12 | [1.94, 2.37]    |
| cerrado |   6 |          -0.00747 | [-0.02, 0.00]    |       0.0997 |          1.13 | [0.96, 1.25]    |

- Mann–Whitney abierto vs cerrado, deriva del M2 (cuentas/vuelta): U = 0, p = 0.005 (n = 6 + 6; r biserial = +1.00).
- Mann–Whitney abierto vs cerrado, desplazamiento de la cámara en 20 vueltas (mm): U = 36, p = 0.00216 (n = 6 + 6; r biserial = -1.00).
- Mann–Whitney abierto vs cerrado, desplazamiento por encoders en 20 vueltas (mm): U = 36, p = 0.00434 (n = 6 + 6; r biserial = -1.00).
- Efecto de la velocidad (300 vs 450 mm/s), deriva del M2 en abierto: p = 0.1 (n = 3 + 3).
- Efecto de la velocidad (300 vs 450 mm/s), deriva del M2 en cerrado: p = 0.0765 (n = 3 + 3).

Con n = 3 por celda el contraste mínimo posible de Mann–Whitney es p = 0,10 (dos colas): las comparaciones entre velocidades son solo descriptivas.


## Prueba 03 — estrés de velocidad (círculo R50, 5 vueltas)

| modo    |   v |   n |   emax_media |   emax_max |   M2_max |   deteccion_min |
|:--------|----:|----:|-------------:|-----------:|---------:|----------------:|
| abierto | 500 |   3 |        27    |         33 |       33 |           0.859 |
| abierto | 550 |   3 |        26.7  |         29 |       29 |           0.978 |
| abierto | 600 |   3 |        26.3  |         27 |       27 |           0.942 |
| abierto | 650 |   3 |        26    |         26 |       26 |           0.963 |
| abierto | 700 |   3 |        25.3  |         26 |       26 |           0.968 |
| abierto | 750 |   3 |        27    |         28 |       28 |           0.942 |
| abierto | 800 |   3 |        25.7  |         26 |       26 |           0.943 |
| abierto | 850 |   3 |        26    |         26 |       26 |           0.949 |
| abierto | 900 |   3 |        27    |         27 |       27 |           0.948 |
| cerrado | 500 |   3 |         7    |          7 |        7 |           0.905 |
| cerrado | 550 |   3 |         7.33 |          8 |        8 |           0.972 |
| cerrado | 600 |   3 |         8    |          8 |        8 |           0.957 |
| cerrado | 650 |   3 |         8    |          8 |        8 |           0.954 |
| cerrado | 700 |   3 |         8.33 |          9 |        9 |           0.964 |
| cerrado | 750 |   3 |         9    |          9 |        9 |           0.946 |
| cerrado | 800 |   3 |         9.33 |         10 |       10 |           0.939 |
| cerrado | 850 |   3 |        11    |         11 |       11 |           0.952 |
| cerrado | 900 |   3 |        12    |         12 |       12 |           0.947 |

- abierto: Spearman error máximo vs velocidad ρ = +0.21 (p = 0.283); pendiente de la recta = -0.08 ± 0.54 cuentas por cada 100 mm/s (IC95; n = 27).
- cerrado: Spearman error máximo vs velocidad ρ = +0.97 (p = 3.77e-16); pendiente de la recta = +1.16 ± 0.18 cuentas por cada 100 mm/s (IC95; n = 27).
- Error máximo, abierto vs cerrado: Mann–Whitney p = 1.9e-10; medianas 26 vs 8 cuentas.
- Ninguna de las 54 corridas superó el umbral de 200 cuentas (máximo 33): **no se alcanzó el límite de pérdida de pasos hasta 900 mm/s (13 800 pasos/s)**. Seis corridas a 950 mm/s no se ejecutaron (referencia fuera del margen del controlador).

## Prueba 04 — ISO 9283 punto a punto (5 puntos × 30 llegadas)

AP y RP (mm) promediados sobre 5 puntos × 2 velocidades (IC95 por remuestreo de las llegadas en `fase4_iso9283_ic.csv`):

| fuente   | modo    |   AP_media |   AP_min |   AP_max |   RP_media |   RP_min |   RP_max |
|:---------|:--------|-----------:|---------:|---------:|-----------:|---------:|---------:|
| cámara   | abierto |     2.23   |   1.49   |   3.33   |     0.102  | 0.0488   |   0.17   |
| cámara   | cerrado |     0.258  |   0.0685 |   0.522  |     0.317  | 0.181    |   0.588  |
| encoders | abierto |     2.48   |   1.83   |   3.24   |     0.353  | 0.245    |   0.431  |
| encoders | cerrado |     0.0202 |   0.01   |   0.0298 |     0.0146 | 1.21e-13 |   0.0413 |

- Error de llegada por encoders, abierto vs cerrado: medianas 2.34 vs 0.02 mm; Mann–Whitney p = 1.17e-100 (n = 300 + 300 llegadas; las llegadas no son independientes del todo, por bloque).
- Error de llegada por cámara, abierto vs cerrado: medianas 2.19 vs 0.23 mm; Mann–Whitney p = 2.24e-99 (n = 298 + 300 llegadas; las llegadas no son independientes del todo, por bloque).
- Efecto de la velocidad (100 vs 300 mm/s), abierto, encoders: medianas 2.45 vs 2.32 mm, p = 0.0993.
- Efecto de la velocidad (100 vs 300 mm/s), abierto, cámara: medianas 2.19 vs 2.20 mm, p = 0.604.
- Efecto de la velocidad (100 vs 300 mm/s), cerrado, encoders: medianas 0.02 vs 0.02 mm, p = 0.731.
- Efecto de la velocidad (100 vs 300 mm/s), cerrado, cámara: medianas 0.26 vs 0.20 mm, p = 0.0621.

## Fase 3 — figuras adicionales

Presupuesto de error del contorno (media por modo y velocidad, mm RMS; ruido en reposo de la cámara 0,016 mm):

| modo    |   v_mm_s |    fk |   brecha |   cam |   cam_vs_fk |
|:--------|---------:|------:|---------:|------:|------------:|
| abierto |      100 | 1.42  |    0.247 | 1.66  |        1.12 |
| abierto |      150 | 1.42  |    0.179 | 1.59  |        1.53 |
| abierto |      200 | 1.39  |    0.521 | 1.91  |        1.88 |
| abierto |      250 | 1.38  |    0.732 | 2.11  |        2.29 |
| abierto |      300 | 1.41  |    0.866 | 2.27  |        2.77 |
| abierto |      350 | 1.37  |    0.908 | 2.28  |        2.92 |
| abierto |      400 | 1.38  |    1.03  | 2.41  |        3.24 |
| abierto |      450 | 1.42  |    1.18  | 2.61  |        3.53 |
| cerrado |      100 | 0.103 |    0.466 | 0.569 |        1.13 |
| cerrado |      150 | 0.129 |    0.747 | 0.876 |        1.51 |
| cerrado |      200 | 0.156 |    0.977 | 1.13  |        1.93 |
| cerrado |      250 | 0.187 |    1.27  | 1.46  |        2.3  |
| cerrado |      300 | 0.22  |    1.37  | 1.59  |        2.71 |
| cerrado |      350 | 0.25  |    1.47  | 1.72  |        3.19 |
| cerrado |      400 | 0.278 |    1.52  | 1.8   |        3.98 |
| cerrado |      450 | 0.301 |    1.59  | 1.9   |        3.46 |

Figuras: `fig1_trayectorias_superpuestas.png`, `fig2_error_vs_tiempo.png`, `fig6_iso9283_nubes.png`, `fig6b_iso9283_AP_RP.png`, `fig8_presupuesto_error.png`, `fig_02_pasos_perdidos_vs_vueltas.png`, `fig_03_estres_velocidad.png`.