# p00121 cuadrado 300

- Controlador: PD → PI en cascada
- ID: `p00121`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 300 mm/s
- Identificador de trayectoria: `b403e612042acff3`
- Duración de referencia: 2.500 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=16.13, kdp=0.0132, kpv=0.048, kiv=0.1101, alfa=0.9478, beta=0.091, slew=48170, vmax=3500.
- Error temporal por cinemática directa: 0.269 mm RMS, 0.609 mm pico y 0.459 mm P95.
- Vibración 4–35 Hz: 1.761 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
