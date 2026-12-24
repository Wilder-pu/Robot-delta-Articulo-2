# Tanda de entrenamiento 1 (23/12/2026): cascada v2, MPC sin IMU, MPC con IMU
36 corridas, 4 figuras x 100/300/450 mm/s, 1 repetición. Todas completas, detección de cámara 100 %. Tabla por corrida: `tabla.txt`. Controladores sin congelar.

Medias por velocidad (contorno en mm; vib = std de la IMU, m/s2):

| mm/s | Cascada enc/cam/temporal | MPC sin IMU | MPC con IMU |
|---|---|---|---|
| 100 | 0,10 / 0,30 / 0,18 | 0,11 / 0,30 / 0,26 | 0,11 / 0,28 / 0,24 |
| 300 | 0,22 / 0,41 / 0,36 | 0,30 / 0,45 / 0,82 | 0,31 / 0,45 / 0,83 |
| 450 | 0,31 / 0,60 / 0,53 | 1,12 / 1,42 / 2,64 | 1,13 / 1,51 / 2,58 |

- IMU menos sin IMU (12 pares): encoders 0,001 ± 0,005 mm; cámara 0,02 ± 0,13 mm; vibración 0,02 ± 0,09 m/s2. No se distingue.
- Vibración: igual en los tres controladores.
- MPC en hexágono a 450: contorno 2,9 mm (cascada 0,30). Probable causa: ese tramo pide ~250 000 mm/s3 de jerk y el MPC está limitado a 49 000 (ese caso no estaba en la sintonía).
