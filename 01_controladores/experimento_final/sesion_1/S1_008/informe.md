# S1\_008 mpc\_sin\_imu hexagono\_100 450

- Controlador: MPC del efector sin IMU + cascada
- ID: `S1_008`
- Estado: completo
- Entorno: robot físico
- Trayectoria: hexagono · 450 mm/s
- Identificador de trayectoria: `d6d62306c43935ae`
- Duración de referencia: 1.443 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=17.79, kdp=0, kpv=0.0372, kiv=0.1354, alfa=0.9465, beta=0.1132, slew=48240, vmax=3500.
- Error temporal por cinemática directa: 1.143 mm RMS, 1.832 mm pico y 1.707 mm P95.
- Vibración 4–35 Hz: 4.010 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
