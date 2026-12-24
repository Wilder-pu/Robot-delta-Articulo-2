# S1-002

- Controlador: MPC articular
- ID: `20261209_101838_247340_mpc`
- Estado: completo
- Entorno: robot físico
- Trayectoria: circulo · 300 mm/s
- Identificador de trayectoria: `595185c0f53e2e69`
- Duración de referencia: 1.963 s
- Huecos de cola: 0
- Parámetros de la pasada: horizonte=25, jerk_deg_s3=5000, wq=1, wj=0.002, wa=0.001, w_lateral=1, wN=5.
- Error temporal por cinemática directa: 2.388 mm RMS, 7.224 mm pico y 6.038 mm P95.
- Vibración 4–35 Hz: 3.749 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
