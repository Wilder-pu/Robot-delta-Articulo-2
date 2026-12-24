# p00085 cuadrado 300

- Controlador: PD → PI en cascada
- ID: `p00085`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 300 mm/s
- Identificador de trayectoria: `b403e612042acff3`
- Duración de referencia: 2.500 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=10.66, kdp=0.038, kpv=0.0297, kiv=0, alfa=0.5105, beta=0.0263, slew=36030, vmax=3500.
- Error temporal por cinemática directa: 0.301 mm RMS, 0.654 mm pico y 0.518 mm P95.
- Vibración 4–35 Hz: 1.677 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
