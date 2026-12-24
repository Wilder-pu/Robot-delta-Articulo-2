# Prueba 06 — exposición automática frente a fija (círculo R50, cerrado, 2 vueltas, misma sesión)

|                       |   n |   redondez_cam |   redondez_enc |   sin_det_pct |     dx |     dy |     dR |
|:----------------------|----:|---------------:|---------------:|--------------:|-------:|-------:|-------:|
| (100.0, 'automática') |   3 |          0.181 |          0.086 |         3.404 | -0.071 | -0.167 | -0.014 |
| (100.0, 'fija 6 ms')  |   3 |          0.247 |          0.084 |         0     | -0.056 | -0.109 | -0.034 |
| (200.0, 'automática') |   3 |          0.923 |          0.1   |         0.26  | -0.56  | -0.423 |  0.418 |
| (200.0, 'fija 6 ms')  |   3 |          0.214 |          0.101 |         0     |  0.027 | -0.094 |  0.022 |
| (300.0, 'automática') |   3 |          1.216 |          0.119 |         2.273 | -0.425 | -0.255 |  0.079 |
| (300.0, 'fija 6 ms')  |   3 |          0.262 |          0.116 |         0     | -0.035 |  0.055 |  0.004 |
| (450.0, 'automática') |   3 |          1.486 |          0.133 |        11.29  | -1.262 |  0.142 |  1.018 |
| (450.0, 'fija 6 ms')  |   3 |          0.464 |          0.134 |         0     | -0.529 | -0.247 |  0.374 |

dx, dy: diferencia entre el centro del círculo visto por la cámara y por los encoders (traslación cámara–robot, mm); dR: diferencia de radio.

- 100 mm/s: redondez por cámara automática 0.18 mm, fija 0.25 mm (n = 3 + 3; Mann–Whitney p = 0.40; con n = 3 el mínimo es 0,10).
- 200 mm/s: redondez por cámara automática 0.92 mm, fija 0.21 mm (n = 3 + 3; Mann–Whitney p = 0.10; con n = 3 el mínimo es 0,10).
- 300 mm/s: redondez por cámara automática 1.22 mm, fija 0.26 mm (n = 3 + 3; Mann–Whitney p = 0.10; con n = 3 el mínimo es 0,10).
- 450 mm/s: redondez por cámara automática 1.49 mm, fija 0.46 mm (n = 3 + 3; Mann–Whitney p = 0.10; con n = 3 el mínimo es 0,10).
- Todas las velocidades juntas: automática 0.95 mm (n = 12), fija 0.30 mm (n = 12); Mann–Whitney p = 0.0194.
- Traslación dx: automática -0.58 mm, fija -0.15 mm (diferencia +0.43 mm).
- Traslación dy: automática -0.18 mm, fija -0.10 mm (diferencia +0.08 mm).