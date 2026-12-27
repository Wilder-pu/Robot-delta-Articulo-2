# ¿La IMU mejora la estimación de la posición del efector?

384 corridas del experimento. Error = distancia perpendicular entre lo que ve la cámara y la estimación, RMS en mm (media de las corridas).
Retraso de cámara ajustado: mediana 206 ms. Comprobación de ejes: correlación IMU frente a aceleración de encoders = 0.58 (mediana).

## A) Estimadores físicos

| Estimador | 100 mm/s | 200 mm/s | 300 mm/s | 450 mm/s | Todas |
|---|---|---|---|---|---|
| encoders | 0.277 | 0.378 | 0.590 | 1.079 | 0.581 |
| Kalman sin IMU | 0.276 | 0.378 | 0.595 | 1.096 | 0.586 |
| Kalman con IMU (sigma 3,83) | 0.276 | 0.379 | 0.594 | 1.095 | 0.586 |
| Kalman con IMU (sigma 0,6) | 0.276 | 0.379 | 0.594 | 1.096 | 0.586 |
| encoders + doble integral IMU > 1 Hz (no causal) | 0.701 | 0.809 | 1.182 | 2.873 | 1.391 |
| encoders + doble integral IMU > 2 Hz (no causal) | 0.341 | 0.453 | 0.690 | 1.378 | 0.716 |
| encoders + doble integral IMU > 4 Hz (no causal) | 0.285 | 0.386 | 0.604 | 1.128 | 0.601 |

## B) Modelo lineal aprendido en una sesión y probado en la otra

| Modelo | 100 mm/s | 200 mm/s | 300 mm/s | 450 mm/s | Todas |
|---|---|---|---|---|---|
| sin modelo (encoders) | 0.277 | 0.378 | 0.590 | 1.079 | 0.581 |
| modelo con solo encoders | 0.308 | 0.289 | 0.408 | 0.790 | 0.449 |
| modelo con encoders + IMU | 0.308 | 0.292 | 0.412 | 0.782 | 0.449 |

Mejora por añadir la IMU: +0.0003 mm [IC 95 % -0.0009, +0.0016]; mejora en 44% de las corridas.

## Alcance
- La cámara da 30 cuadros/s: no ve lo que ocurre por encima de 15 Hz, incluido el modo de 19,5 Hz.
- Solo X e Y, y solo la desviación perpendicular a la trayectoria (no el retraso a lo largo de ella).

## C) Origen de la mejora y prueba con figuras no vistas

| Modelo | 100 mm/s | 200 mm/s | 300 mm/s | 450 mm/s | Todas |
|---|---|---|---|---|---|
| solo posición (calibración/geometría), otra sesión | 0.312 | 0.289 | 0.414 | 0.853 | 0.467 |
| solo velocidad, aceleración y jerk, otra sesión | 0.277 | 0.377 | 0.575 | 0.999 | 0.557 |
| encoders, figura no vista | 0.318 | 0.292 | 0.408 | 0.863 | 0.470 |
| encoders + IMU, figura no vista | 0.317 | 0.294 | 0.410 | 0.860 | 0.470 |
