# S1-035

- Controlador: MPC articular
- ID: `20261209_101128_460530_mpc`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 300 mm/s
- Identificador de trayectoria: `f096d60be5d20b8c`
- Duración de referencia: 2.500 s
- Huecos de cola: 0
- Parámetros de la pasada: horizonte=25, jerk_deg_s3=5000, wq=1, wj=0.002, wa=0.001, w_lateral=1, wN=5.
- Error temporal por cinemática directa: 2.001 mm RMS, 6.793 mm pico y 5.418 mm P95.
- Vibración 4–35 Hz: 2.769 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
