# p00010 cuadrado 300

- Controlador: PD → PI en cascada
- ID: `p00010`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 300 mm/s
- Identificador de trayectoria: `b403e612042acff3`
- Duración de referencia: 2.500 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=11.52, kdp=0.0254, kpv=0.027, kiv=0.0715, alfa=0.6465, beta=0.02, slew=41700, vmax=3500.
- Error temporal por cinemática directa: 0.311 mm RMS, 0.676 mm pico y 0.560 mm P95.
- Vibración 4–35 Hz: 1.792 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
