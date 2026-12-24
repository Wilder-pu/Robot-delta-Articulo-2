# T\_030 mpc\_sin\_imu estrella\_R50 450

- Controlador: MPC del efector sin IMU + cascada
- ID: `T_030`
- Estado: completo
- Entorno: robot físico
- Trayectoria: estrella · 450 mm/s
- Identificador de trayectoria: `5d4f95d8a1da0d5d`
- Duración de referencia: 1.981 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=8, kdp=0, kpv=0.027, kiv=0, alfa=0.8807, beta=0.0737, slew=60000, vmax=3500.
- Error temporal por cinemática directa: 1.357 mm RMS, 2.505 mm pico y 2.307 mm P95.
- Vibración 4–35 Hz: 2.130 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
