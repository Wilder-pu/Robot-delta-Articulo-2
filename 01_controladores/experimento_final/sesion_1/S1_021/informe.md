# S1\_021 mpc\_imu circulo\_R50 300

- Controlador: MPC del efector con IMU + cascada
- ID: `S1_021`
- Estado: completo
- Entorno: robot físico
- Trayectoria: circulo · 300 mm/s
- Identificador de trayectoria: `6178231cbda6e172`
- Duración de referencia: 1.963 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=17.79, kdp=0, kpv=0.0372, kiv=0.1354, alfa=0.9465, beta=0.1132, slew=48240, vmax=3500.
- Error temporal por cinemática directa: 0.792 mm RMS, 1.625 mm pico y 1.325 mm P95.
- Vibración 4–35 Hz: 2.373 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
