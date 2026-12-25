# S1\_081 mpc\_sin\_imu estrella\_R50 450

- Controlador: MPC del efector sin IMU + cascada
- ID: `S1_081`
- Estado: completo
- Entorno: robot físico
- Trayectoria: estrella · 450 mm/s
- Identificador de trayectoria: `5d4f95d8a1da0d5d`
- Duración de referencia: 1.981 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=17.79, kdp=0, kpv=0.0372, kiv=0.1354, alfa=0.9465, beta=0.1132, slew=48240, vmax=3500.
- Error temporal por cinemática directa: 1.133 mm RMS, 1.954 mm pico y 1.771 mm P95.
- Vibración 4–35 Hz: 2.563 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
