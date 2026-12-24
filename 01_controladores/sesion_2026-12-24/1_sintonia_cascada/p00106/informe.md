# p00106 cuadrado 300

- Controlador: PD → PI en cascada
- ID: `p00106`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 300 mm/s
- Identificador de trayectoria: `b403e612042acff3`
- Duración de referencia: 2.500 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=16.5, kdp=0.0154, kpv=0.0439, kiv=0.1692, alfa=0.9723, beta=0.2, slew=45420, vmax=3500.
- Error temporal por cinemática directa: 0.254 mm RMS, 0.535 mm pico y 0.403 mm P95.
- Vibración 4–35 Hz: 1.640 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
