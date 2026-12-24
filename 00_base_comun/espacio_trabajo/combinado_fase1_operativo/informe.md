# Espacio de trabajo real (FK de encoders)

- Sesiones: fase1_20261214_183736, fase1_20261214_184619.
- Muestras distintas: 22060 de 25236; excluidas por velocidad > 500 mm/s (caídas): 195.
- Límite de cuentas: -115.0 (excluidas: 2994).
- Rango Z alcanzado: -455.99 a -217.99 mm. Radio XY máximo: 221.6 mm.
- Margen de seguridad aplicado: 10.0 mm.

## Rango articular

| Motor | Cuentas | θ geométrico (°) |
|---|---|---|
| M1 | -3363 a 19 | -35.63 a 116.56 |
| M2 | -3605 a 32 | -36.21 a 127.45 |
| M3 | -3073 a 21 | -35.72 a 103.51 |

Ángulo máximo de las rótulas: ψ [67.16, 74.39, 69.99]°, β [38.89, 35.42, 34.34]° (percentil 99,5: [37.77, 34.92, 33.58]°).

## Cortes en Z

| z (mm) | Puntos | Sectores vacíos | Inscrito medido (mm) | Modelo ±30° (mm) | Modelo ±34° (mm) |
|---:|---:|---:|---:|---:|---:|
| -455 | 123 | 32 | — | 85.1 | 85.1 |
| -445 | 163 | 30 | — | 113.3 | 113.3 |
| -435 | 400 | 26 | — | 137.0 | 137.0 |
| -425 | 277 | 27 | — | 157.6 | 157.6 |
| -415 | 1810 | 11 | — | 170.0 | 175.4 |
| -405 | 1920 | 3 | 150.1 | 170.0 | 190.1 |
| -395 | 1768 | 2 | 141.7 | 170.0 | 190.1 |
| -385 | 1157 | 16 | 138.4 | 170.0 | 190.1 |
| -375 | 563 | 12 | 121.1 | 170.0 | 190.1 |
| -365 | 813 | 8 | 130.3 | 170.0 | 190.1 |
| -355 | 448 | 17 | — | 170.0 | 190.1 |
| -345 | 1287 | 2 | 133.1 | 170.0 | 190.1 |
| -335 | 1391 | 3 | 136.5 | 170.0 | 190.1 |
| -325 | 1537 | 4 | 159.2 | 170.0 | 190.1 |
| -315 | 631 | 16 | — | 170.0 | 190.1 |
| -305 | 1026 | 11 | 139.3 | 170.0 | 190.1 |
| -295 | 607 | 9 | — | 170.0 | 190.1 |
| -285 | 772 | 6 | 149.6 | 170.0 | 190.1 |
| -275 | 713 | 14 | — | 170.0 | 190.1 |
| -265 | 987 | 4 | 155.5 | 170.0 | 190.1 |
| -255 | 279 | 15 | — | 110.4 | 110.4 |
| -245 | 43 | 33 | — | 70.6 | 70.6 |
| -235 | 36 | 33 | — | 43.2 | 43.2 |
| -225 | 110 | 31 | — | 21.3 | 21.3 |
| -215 | 10 | — | — | 2.7 | 2.7 |

## Figuras en z = -255.94 mm

- círculo Ø100: necesita 50.0 mm; útil None mm → sin cobertura.
- hexágono 100 entre caras: necesita 57.74 mm; útil None mm → sin cobertura.
- cuadrado 100: necesita 70.71 mm; útil None mm → sin cobertura.

## Cubo ISO 9283

Lado 45.0 mm, centro [0, 0, -387.0] mm.
- P1: [0.0, 0.0, -387.0]
- P2: [-18.0, -18.0, -405.0]
- P3: [18.0, 18.0, -405.0]
- P4: [18.0, 18.0, -369.0]
- P5: [-18.0, -18.0, -369.0]

## Cierre en los finales de carrera

- {'sesion': 0, 'carpeta': 'fase1_20261214_183736', 'finales': [1, 1, 1], 'cuentas': [10.0, -4.0, 1.0], 'nota': 'Si los tres finales están activos, las cuentas deben estar cerca de 0.'}
- {'sesion': 1, 'carpeta': 'fase1_20261214_184619', 'finales': [1, 1, 1], 'cuentas': [17.0, 31.0, 21.0], 'nota': 'Si los tres finales están activos, las cuentas deben estar cerca de 0.'}

![Nube 3D](fig_nube_3d.png)
![Proyecciones](fig_proyecciones.png)
![Cortes](fig_cortes_xy.png)
![Radio vs Z](fig_radio_vs_z.png)
