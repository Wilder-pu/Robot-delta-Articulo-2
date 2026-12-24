# p00043 cuadrado 300

- Controlador: PD → PI en cascada
- ID: `p00043`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 300 mm/s
- Identificador de trayectoria: `b403e612042acff3`
- Duración de referencia: 2.500 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=11.92, kdp=0.0044, kpv=0.021, kiv=0.0551, alfa=0.6922, beta=0.0221, slew=37950, vmax=3500.
- Error temporal por cinemática directa: 0.291 mm RMS, 0.641 mm pico y 0.466 mm P95.
- Vibración 4–35 Hz: 1.688 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
