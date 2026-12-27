# Resultados del experimento (completos: 384 de 384 corridas)

Generado por `analisis/analisis.py`. 

## Medias por condición

| Métrica | PD/PI | MPC + PD/PI | MPC + PD/PI + IMU |
|---|---|---|---|
| Error temporal RMS (mm) | 0.245 | 0.634 | 0.632 |
| Error de contorno, encoders (mm) | 0.129 | 0.218 | 0.224 |
| Error de contorno, cámara (mm) | 0.416 | 0.484 | 0.500 |
| Vibración 8-45 Hz (m/s²) | 1.675 | 1.702 | 1.654 |
| Vibración 4-35 Hz (m/s²) | 1.719 | 1.768 | 1.735 |

## Error temporal RMS (mm) por velocidad

| mm/s | PD/PI | MPC + PD/PI | MPC + PD/PI + IMU |
|---|---|---|---|
| 100 | 0.126 | 0.221 | 0.223 |
| 200 | 0.191 | 0.449 | 0.449 |
| 300 | 0.255 | 0.718 | 0.722 |
| 450 | 0.408 | 1.149 | 1.136 |

## Vibración 8-45 Hz (m/s²) por velocidad

| mm/s | PD/PI | MPC + PD/PI | MPC + PD/PI + IMU |
|---|---|---|---|
| 100 | 1.080 | 1.116 | 1.122 |
| 200 | 1.251 | 1.278 | 1.243 |
| 300 | 2.097 | 2.081 | 2.021 |
| 450 | 2.269 | 2.332 | 2.229 |

## Comparaciones pareadas

Unidad: celda figura × velocidad (réplicas promediadas). Diferencia media con IC 95 % por bootstrap; Wilcoxon de rangos con signo, corrección de Holm.

| Métrica | Comparación | n | Diferencia [IC 95 %] | % | p (Holm) |
|---|---|---|---|---|---|
| Error temporal RMS (mm) | MPC + PD/PI − PD/PI | 16 | +0.389 [+0.273, +0.510] | +159 | 0.00046 |
| Error temporal RMS (mm) | MPC + PD/PI + IMU − PD/PI | 16 | +0.387 [+0.274, +0.510] | +158 | 0.00046 |
| Error temporal RMS (mm) | MPC + PD/PI + IMU − MPC + PD/PI | 16 | -0.002 [-0.021, +0.015] | -0 | 1 |
| Error de contorno, encoders (mm) | MPC + PD/PI − PD/PI | 16 | +0.089 [+0.036, +0.151] | +69 | 0.0012 |
| Error de contorno, encoders (mm) | MPC + PD/PI + IMU − PD/PI | 16 | +0.096 [+0.040, +0.161] | +74 | 0.0018 |
| Error de contorno, encoders (mm) | MPC + PD/PI + IMU − MPC + PD/PI | 16 | +0.006 [+0.002, +0.013] | +3 | 0.19 |
| Error de contorno, cámara (mm) | MPC + PD/PI − PD/PI | 16 | +0.068 [+0.018, +0.125] | +16 | 0.35 |
| Error de contorno, cámara (mm) | MPC + PD/PI + IMU − PD/PI | 16 | +0.084 [+0.029, +0.148] | +20 | 0.16 |
| Error de contorno, cámara (mm) | MPC + PD/PI + IMU − MPC + PD/PI | 16 | +0.016 [+0.001, +0.032] | +3 | 0.7 |
| Vibración 8-45 Hz (m/s²) | MPC + PD/PI − PD/PI | 16 | +0.027 [-0.015, +0.070] | +2 | 0.7 |
| Vibración 8-45 Hz (m/s²) | MPC + PD/PI + IMU − PD/PI | 16 | -0.021 [-0.106, +0.047] | -1 | 1 |
| Vibración 8-45 Hz (m/s²) | MPC + PD/PI + IMU − MPC + PD/PI | 16 | -0.048 [-0.106, +0.002] | -3 | 0.92 |
| Vibración 4-35 Hz (m/s²) | MPC + PD/PI − PD/PI | 16 | +0.050 [-0.017, +0.101] | +3 | 0.084 |
| Vibración 4-35 Hz (m/s²) | MPC + PD/PI + IMU − PD/PI | 16 | +0.016 [-0.088, +0.094] | +1 | 0.65 |
| Vibración 4-35 Hz (m/s²) | MPC + PD/PI + IMU − MPC + PD/PI | 16 | -0.034 [-0.081, +0.012] | -2 | 0.92 |

## Cómputo del MPC

Corridas con MPC: 256. Con algún ciclo > 20 ms: 41. Máximo observado: 34.4 ms.

![error](error_vs_velocidad.png)
![contorno](contorno_vs_velocidad.png)
![vibración](vibracion_vs_velocidad.png)
