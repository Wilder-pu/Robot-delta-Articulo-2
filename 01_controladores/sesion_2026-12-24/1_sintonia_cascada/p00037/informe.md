# p00037 cuadrado 300

- Controlador: PD → PI en cascada
- ID: `p00037`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 300 mm/s
- Identificador de trayectoria: `b403e612042acff3`
- Duración de referencia: 2.500 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=13.32, kdp=0.037, kpv=0.0251, kiv=0.1749, alfa=0.6943, beta=0.02, slew=35380, vmax=3500.
- Error temporal por cinemática directa: 0.388 mm RMS, 0.873 mm pico y 0.674 mm P95.
- Vibración 4–35 Hz: 1.639 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
