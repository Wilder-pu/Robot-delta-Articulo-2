# S1\_102 mpc\_sin\_imu cuadrado\_100 200

- Controlador: MPC del efector sin IMU + cascada
- ID: `S1_102`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 200 mm/s
- Identificador de trayectoria: `b75f0b69f9367417`
- Duración de referencia: 3.750 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=17.79, kdp=0, kpv=0.0372, kiv=0.1354, alfa=0.9465, beta=0.1132, slew=48240, vmax=3500.
- Error temporal por cinemática directa: 0.446 mm RMS, 1.111 mm pico y 0.765 mm P95.
- Vibración 4–35 Hz: 1.309 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
