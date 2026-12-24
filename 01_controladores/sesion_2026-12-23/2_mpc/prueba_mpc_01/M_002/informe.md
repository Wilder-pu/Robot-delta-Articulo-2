# M\_002 mpc\_imu circulo\_R50 100

- Controlador: MPC del efector con IMU + cascada
- ID: `M_002`
- Estado: incompleto
- Entorno: robot físico
- Trayectoria: circulo · 100 mm/s
- Identificador de trayectoria: `162f3d9e617c1d51`
- Duración de referencia: 5.890 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=28.8458, kdp=0.2916, kpv=0.054, kiv=0, alfa=0.8807, beta=0.0737, slew=60000, vmax=3500.
- Error temporal por cinemática directa: 2.645 mm RMS, 7.502 mm pico y 6.233 mm P95.
- Vibración 4–35 Hz sin valor: cobertura insuficiente.
- Encoders fuera del margen de la pasada.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
