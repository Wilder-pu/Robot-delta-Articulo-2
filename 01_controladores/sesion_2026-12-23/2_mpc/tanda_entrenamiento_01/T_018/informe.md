# T\_018 mpc\_imu hexagono\_100 100

- Controlador: MPC del efector con IMU + cascada
- ID: `T_018`
- Estado: completo
- Entorno: robot físico
- Trayectoria: hexagono · 100 mm/s
- Identificador de trayectoria: `42bcd7fcfbf4a6b5`
- Duración de referencia: 6.495 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=8, kdp=0, kpv=0.027, kiv=0, alfa=0.8807, beta=0.0737, slew=60000, vmax=3500.
- Error temporal por cinemática directa: 0.246 mm RMS, 0.523 mm pico y 0.431 mm P95.
- Vibración 4–35 Hz: 0.698 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
