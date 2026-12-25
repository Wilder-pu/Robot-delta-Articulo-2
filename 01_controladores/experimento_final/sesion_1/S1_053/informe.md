# S1\_053 mpc\_sin\_imu cuadrado\_100 450

- Controlador: MPC del efector sin IMU + cascada
- ID: `S1_053`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 450 mm/s
- Identificador de trayectoria: `996db821cc0b1b0c`
- Duración de referencia: 1.667 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=17.79, kdp=0, kpv=0.0372, kiv=0.1354, alfa=0.9465, beta=0.1132, slew=48240, vmax=3500.
- Error temporal por cinemática directa: 1.017 mm RMS, 2.446 mm pico y 1.674 mm P95.
- Vibración 4–35 Hz: 2.122 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
