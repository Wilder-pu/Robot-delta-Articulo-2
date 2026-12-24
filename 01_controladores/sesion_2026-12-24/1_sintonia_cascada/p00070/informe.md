# p00070 cuadrado 300

- Controlador: PD → PI en cascada
- ID: `p00070`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 300 mm/s
- Identificador de trayectoria: `b403e612042acff3`
- Duración de referencia: 2.500 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=19.23, kdp=0.0021, kpv=0.0403, kiv=0.0686, alfa=0.9765, beta=0.1705, slew=44180, vmax=3500.
- Error temporal por cinemática directa: 0.281 mm RMS, 0.655 mm pico y 0.482 mm P95.
- Vibración 4–35 Hz: 1.892 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
