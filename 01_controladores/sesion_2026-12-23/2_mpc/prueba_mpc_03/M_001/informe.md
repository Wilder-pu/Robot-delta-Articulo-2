# M\_001 mpc\_sin\_imu circulo\_R50 100

- Controlador: MPC del efector sin IMU + cascada
- ID: `M_001`
- Estado: completo
- Entorno: robot físico
- Trayectoria: circulo · 100 mm/s
- Identificador de trayectoria: `162f3d9e617c1d51`
- Duración de referencia: 5.890 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=8, kdp=0, kpv=0.027, kiv=0, alfa=0.8807, beta=0.0737, slew=60000, vmax=3500.
- Error temporal por cinemática directa: 1.084 mm RMS, 2.033 mm pico y 1.752 mm P95.
- Vibración 4–35 Hz: 1.073 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
