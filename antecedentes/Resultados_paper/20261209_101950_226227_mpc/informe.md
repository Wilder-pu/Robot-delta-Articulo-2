# S1-005

- Controlador: MPC articular
- ID: `20261209_101950_226227_mpc`
- Estado: completo
- Entorno: robot físico
- Trayectoria: hexagono · 300 mm/s
- Identificador de trayectoria: `9f30c00ef59320dd`
- Duración de referencia: 2.400 s
- Huecos de cola: 0
- Parámetros de la pasada: horizonte=25, jerk_deg_s3=5000, wq=1, wj=0.002, wa=0.001, w_lateral=1, wN=5.
- Error temporal por cinemática directa: 3.581 mm RMS, 11.866 mm pico y 9.171 mm P95.
- Vibración 4–35 Hz: 2.638 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
