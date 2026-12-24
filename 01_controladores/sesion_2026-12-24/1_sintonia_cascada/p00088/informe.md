# p00088 cuadrado 300

- Controlador: PD → PI en cascada
- ID: `p00088`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 300 mm/s
- Identificador de trayectoria: `b403e612042acff3`
- Duración de referencia: 2.500 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=7.843, kdp=0.0319, kpv=0.0199, kiv=0.0001, alfa=0.5656, beta=0.0384, slew=37040, vmax=3500.
- Error temporal por cinemática directa: 0.302 mm RMS, 0.665 mm pico y 0.476 mm P95.
- Vibración 4–35 Hz: 1.507 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
