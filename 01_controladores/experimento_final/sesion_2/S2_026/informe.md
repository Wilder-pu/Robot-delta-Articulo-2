# S2\_026 mpc\_sin\_imu circulo\_R50 300

- Controlador: MPC del efector sin IMU + cascada
- ID: `S2_026`
- Estado: completo
- Entorno: robot físico
- Trayectoria: circulo · 300 mm/s
- Identificador de trayectoria: `6178231cbda6e172`
- Duración de referencia: 1.963 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=17.79, kdp=0, kpv=0.0372, kiv=0.1354, alfa=0.9465, beta=0.1132, slew=48240, vmax=3500.
- Error temporal por cinemática directa: 0.575 mm RMS, 1.218 mm pico y 1.011 mm P95.
- Vibración 4–35 Hz: 2.647 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
