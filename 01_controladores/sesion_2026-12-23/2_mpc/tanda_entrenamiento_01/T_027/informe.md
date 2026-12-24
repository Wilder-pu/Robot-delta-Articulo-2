# T\_027 mpc\_sin\_imu circulo\_R50 300

- Controlador: MPC del efector sin IMU + cascada
- ID: `T_027`
- Estado: completo
- Entorno: robot físico
- Trayectoria: circulo · 300 mm/s
- Identificador de trayectoria: `6178231cbda6e172`
- Duración de referencia: 1.963 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=8, kdp=0, kpv=0.027, kiv=0, alfa=0.8807, beta=0.0737, slew=60000, vmax=3500.
- Error temporal por cinemática directa: 0.833 mm RMS, 1.581 mm pico y 1.373 mm P95.
- Vibración 4–35 Hz: 3.463 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
