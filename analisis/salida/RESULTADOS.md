# Resultados del experimento (PARCIALES: 288 de 384 corridas)

Generado por `analisis/analisis.py`. Son provisionales: el plan de 384 corridas no cambia según lo que se vea aquí.

## Medias por condición

| Métrica | PD/PI | MPC + PD/PI | MPC + PD/PI + IMU |
|---|---|---|---|
| Error temporal RMS (mm) | 0.242 | 0.636 | 0.630 |
| Error de contorno, encoders (mm) | 0.128 | 0.218 | 0.225 |
| Error de contorno, cámara (mm) | 0.405 | 0.471 | 0.486 |
| Vibración 8-45 Hz (m/s²) | 1.752 | 1.784 | 1.736 |
| Vibración 4-35 Hz (m/s²) | 1.794 | 1.848 | 1.808 |

## Error temporal RMS (mm) por velocidad

| mm/s | PD/PI | MPC + PD/PI | MPC + PD/PI + IMU |
|---|---|---|---|
| 100 | 0.127 | 0.221 | 0.222 |
| 200 | 0.195 | 0.446 | 0.447 |
| 300 | 0.242 | 0.730 | 0.725 |
| 450 | 0.404 | 1.146 | 1.126 |

## Vibración 8-45 Hz (m/s²) por velocidad

| mm/s | PD/PI | MPC + PD/PI | MPC + PD/PI + IMU |
|---|---|---|---|
| 100 | 1.151 | 1.189 | 1.206 |
| 200 | 1.315 | 1.333 | 1.292 |
| 300 | 2.225 | 2.226 | 2.131 |
| 450 | 2.315 | 2.389 | 2.315 |

## Comparaciones pareadas

Unidad: celda figura × velocidad (réplicas promediadas). Diferencia media con IC 95 % por bootstrap; Wilcoxon de rangos con signo, corrección de Holm.

| Métrica | Comparación | n | Diferencia [IC 95 %] | % | p (Holm) |
|---|---|---|---|---|---|
| Error temporal RMS (mm) | MPC + PD/PI − PD/PI | 16 | +0.394 [+0.276, +0.516] | +163 | 0.00046 |
| Error temporal RMS (mm) | MPC + PD/PI + IMU − PD/PI | 16 | +0.388 [+0.274, +0.511] | +161 | 0.00046 |
| Error temporal RMS (mm) | MPC + PD/PI + IMU − MPC + PD/PI | 16 | -0.005 [-0.029, +0.014] | -1 | 1 |
| Error de contorno, encoders (mm) | MPC + PD/PI − PD/PI | 16 | +0.090 [+0.036, +0.151] | +70 | 0.00079 |
| Error de contorno, encoders (mm) | MPC + PD/PI + IMU − PD/PI | 16 | +0.096 [+0.041, +0.162] | +75 | 0.0018 |
| Error de contorno, encoders (mm) | MPC + PD/PI + IMU − MPC + PD/PI | 16 | +0.007 [+0.002, +0.013] | +3 | 0.13 |
| Error de contorno, cámara (mm) | MPC + PD/PI − PD/PI | 16 | +0.066 [+0.012, +0.128] | +16 | 1 |
| Error de contorno, cámara (mm) | MPC + PD/PI + IMU − PD/PI | 16 | +0.081 [+0.022, +0.150] | +20 | 0.46 |
| Error de contorno, cámara (mm) | MPC + PD/PI + IMU − MPC + PD/PI | 16 | +0.015 [-0.000, +0.031] | +3 | 1 |
| Vibración 8-45 Hz (m/s²) | MPC + PD/PI − PD/PI | 16 | +0.033 [-0.014, +0.084] | +2 | 1 |
| Vibración 8-45 Hz (m/s²) | MPC + PD/PI + IMU − PD/PI | 16 | -0.016 [-0.104, +0.062] | -1 | 1 |
| Vibración 8-45 Hz (m/s²) | MPC + PD/PI + IMU − MPC + PD/PI | 16 | -0.048 [-0.110, +0.007] | -3 | 1 |
| Vibración 4-35 Hz (m/s²) | MPC + PD/PI − PD/PI | 16 | +0.054 [-0.012, +0.109] | +3 | 0.1 |
| Vibración 4-35 Hz (m/s²) | MPC + PD/PI + IMU − PD/PI | 16 | +0.014 [-0.097, +0.103] | +1 | 1 |
| Vibración 4-35 Hz (m/s²) | MPC + PD/PI + IMU − MPC + PD/PI | 16 | -0.040 [-0.099, +0.016] | -2 | 1 |

## Cómputo del MPC

Corridas con MPC: 192. Con algún ciclo > 20 ms: 36. Máximo observado: 34.4 ms.

![error](error_vs_velocidad.png)
![contorno](contorno_vs_velocidad.png)
![vibración](vibracion_vs_velocidad.png)
