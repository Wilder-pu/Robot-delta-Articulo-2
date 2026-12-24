# Validación de la sintonía con IMU (cascada PD/PI)
12 corridas por juego de ganancias (4 figuras x 100/300/450 mm/s, 1 réplica). Todas completas, detección de cámara 100 %, IMU válida.
Medias (error mm RMS; vibración 4-35 Hz, m/s2 RMS):

| Ganancias | Temporal (enc) | Contorno (enc) | Cámara | Vibración |
|---|---|---|---|---|
| Anteriores | 0,336 | 0,195 | 0,414 | 1,85 |
| v2 | 0,330 | 0,205 | 0,418 | 1,67 |
| Solo encoders | 0,261 | 0,128 | 0,429 | 2,33 |
| Con IMU | 0,295 | 0,154 | 0,383 | 1,71 |

- Con IMU frente a solo encoders: menos vibración en 11/12 (-27 % en la media), sobre todo a 100 y 300 mm/s; a 450 no hay diferencia (2,63 y 2,64). Error por encoders peor (contorno peor en 12/12).
- Con IMU frente a v2: contorno por encoders mejor en 12/12 y temporal en 9/12; vibración equivalente (menor en 5/12).
- Cámara: no separa los juegos con claridad (con IMU menor que solo encoders en 7/12 y que v2 en 6/12).

Límites: una réplica; la tanda con IMU se corrió horas después de las otras (tras apagar la Pi), así que hay temperatura y traslación XY distintas
(verificación XY con residuo 0,52 mm; límite 0,7). Nada congelado.

Incidencia: una carpeta G_001 a medias hizo que la corrida no se ejecutara y se leyera su resumen viejo. Apartada como
`validacion/imu/G_001_interrumpida_apagado`; `codigo/pruebas/corrida.py` ahora renombra esas carpetas antes de correr.
