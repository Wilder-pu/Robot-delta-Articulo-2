# S1-001

- Controlador: MPC articular
- ID: `20261209_100937_159612_mpc`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 150 mm/s
- Identificador de trayectoria: `fa90c4882e1230b4`
- Duración de referencia: 5.000 s
- Huecos de cola: 0
- Parámetros de la pasada: horizonte=25, jerk_deg_s3=5000, wq=1, wj=0.002, wa=0.001, w_lateral=1, wN=5.
- Error temporal por cinemática directa: 0.592 mm RMS, 1.100 mm pico y 0.972 mm P95.
- Vibración 4–35 Hz: 1.436 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
