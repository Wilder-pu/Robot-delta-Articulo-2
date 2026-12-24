# T\_032 mpc\_sin\_imu hexagono\_100 450

- Controlador: MPC del efector sin IMU + cascada
- ID: `T_032`
- Estado: completo
- Entorno: robot físico
- Trayectoria: hexagono · 450 mm/s
- Identificador de trayectoria: `d6d62306c43935ae`
- Duración de referencia: 1.443 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=8, kdp=0, kpv=0.027, kiv=0, alfa=0.8807, beta=0.0737, slew=60000, vmax=3500.
- Error temporal por cinemática directa: 6.040 mm RMS, 13.652 mm pico y 11.089 mm P95.
- Vibración 4–35 Hz: 2.636 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
