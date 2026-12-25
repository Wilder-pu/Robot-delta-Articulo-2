# Resultados del experimento (PARCIALES: 240 de 384 corridas)

Generado por `analisis/analisis.py`. Son provisionales: el plan de 384 corridas no cambia según lo que se vea aquí.

## Medias por condición

| Métrica | PD/PI | MPC + PD/PI | MPC + PD/PI + IMU |
|---|---|---|---|
| Error temporal RMS (mm) | 0.242 | 0.640 | 0.630 |
| Error de contorno, encoders (mm) | 0.128 | 0.218 | 0.224 |
| Error de contorno, cámara (mm) | 0.405 | 0.474 | 0.488 |
| Vibración 8-45 Hz (m/s²) | 1.770 | 1.800 | 1.745 |
| Vibración 4-35 Hz (m/s²) | 1.806 | 1.862 | 1.816 |

## Error temporal RMS (mm) por velocidad

| mm/s | PD/PI | MPC + PD/PI | MPC + PD/PI + IMU |
|---|---|---|---|
| 100 | 0.127 | 0.220 | 0.223 |
| 200 | 0.197 | 0.452 | 0.445 |
| 300 | 0.242 | 0.734 | 0.728 |
| 450 | 0.401 | 1.155 | 1.122 |

## Vibración 8-45 Hz (m/s²) por velocidad

| mm/s | PD/PI | MPC + PD/PI | MPC + PD/PI + IMU |
|---|---|---|---|
| 100 | 1.174 | 1.204 | 1.217 |
| 200 | 1.333 | 1.350 | 1.297 |
| 300 | 2.252 | 2.234 | 2.136 |
| 450 | 2.321 | 2.412 | 2.328 |

## Comparaciones pareadas

Unidad: celda figura × velocidad (réplicas promediadas). Diferencia media con IC 95 % por bootstrap; Wilcoxon de rangos con signo, corrección de Holm.

| Métrica | Comparación | n | Diferencia [IC 95 %] | % | p (Holm) |
|---|---|---|---|---|---|
| Error temporal RMS (mm) | MPC + PD/PI − PD/PI | 16 | +0.398 [+0.278, +0.524] | +165 | 0.00046 |
| Error temporal RMS (mm) | MPC + PD/PI + IMU − PD/PI | 16 | +0.388 [+0.273, +0.510] | +160 | 0.00046 |
| Error temporal RMS (mm) | MPC + PD/PI + IMU − MPC + PD/PI | 16 | -0.011 [-0.030, +0.006] | -2 | 1 |
| Error de contorno, encoders (mm) | MPC + PD/PI − PD/PI | 16 | +0.090 [+0.036, +0.152] | +70 | 0.0012 |
| Error de contorno, encoders (mm) | MPC + PD/PI + IMU − PD/PI | 16 | +0.096 [+0.041, +0.161] | +75 | 0.0018 |
| Error de contorno, encoders (mm) | MPC + PD/PI + IMU − MPC + PD/PI | 16 | +0.006 [+0.002, +0.011] | +3 | 0.084 |
| Error de contorno, cámara (mm) | MPC + PD/PI − PD/PI | 16 | +0.069 [+0.015, +0.132] | +17 | 0.82 |
| Error de contorno, cámara (mm) | MPC + PD/PI + IMU − PD/PI | 16 | +0.083 [+0.022, +0.153] | +21 | 0.52 |
| Error de contorno, cámara (mm) | MPC + PD/PI + IMU − MPC + PD/PI | 16 | +0.014 [-0.000, +0.028] | +3 | 0.52 |
| Vibración 8-45 Hz (m/s²) | MPC + PD/PI − PD/PI | 16 | +0.030 [-0.019, +0.080] | +2 | 1 |
| Vibración 8-45 Hz (m/s²) | MPC + PD/PI + IMU − PD/PI | 16 | -0.026 [-0.115, +0.053] | -1 | 1 |
| Vibración 8-45 Hz (m/s²) | MPC + PD/PI + IMU − MPC + PD/PI | 16 | -0.055 [-0.111, -0.005] | -3 | 0.82 |
| Vibración 4-35 Hz (m/s²) | MPC + PD/PI − PD/PI | 16 | +0.056 [-0.011, +0.112] | +3 | 0.25 |
| Vibración 4-35 Hz (m/s²) | MPC + PD/PI + IMU − PD/PI | 16 | +0.009 [-0.098, +0.098] | +1 | 1 |
| Vibración 4-35 Hz (m/s²) | MPC + PD/PI + IMU − MPC + PD/PI | 16 | -0.046 [-0.099, +0.003] | -2 | 0.82 |

## Cómputo del MPC

Corridas con MPC: 160. Con algún ciclo > 20 ms: 32. Máximo observado: 34.4 ms.

![error](error_vs_velocidad.png)
![contorno](contorno_vs_velocidad.png)
![vibración](vibracion_vs_velocidad.png)
