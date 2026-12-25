# S1\_104 mpc\_sin\_imu hexagono\_100 300

- Controlador: MPC del efector sin IMU + cascada
- ID: `S1_104`
- Estado: completo
- Entorno: robot físico
- Trayectoria: hexagono · 300 mm/s
- Identificador de trayectoria: `8ade8ee8c6fea309`
- Duración de referencia: 2.165 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=17.79, kdp=0, kpv=0.0372, kiv=0.1354, alfa=0.9465, beta=0.1132, slew=48240, vmax=3500.
- Error temporal por cinemática directa: 0.784 mm RMS, 1.507 mm pico y 1.306 mm P95.
- Vibración 4–35 Hz: 2.894 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
